use super::{
    AccelDiagnosticsProvider, DynamicsContext, ManeuverForceSpec, PropagationDynamics,
    catalog::{ModelFactory, ModelSpec},
    perturbations::{Perturbation, build_many, compose_dynamics, thrust::ThrustPerturbation},
    providers::ResolvedEnvironment,
    request::DynamicsRequest,
    state::{DynamicsState, TranslationalMassState7},
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    jit::JitSystem,
    observability::run_observed,
    state_layout::StateLayout,
    validation::Validated,
};

pub struct DynamicsBuilder;

pub(crate) struct PreparedDynamics {
    pub model: Box<dyn PropagationDynamics>,
    pub environment: ResolvedEnvironment,
}

struct MassAugmentedDynamics {
    base: Box<dyn PropagationDynamics>,
    context: DynamicsContext,
}

struct DeclaredLayoutDynamics {
    base: Box<dyn PropagationDynamics>,
    context: DynamicsContext,
}

impl MassAugmentedDynamics {
    fn new(base: Box<dyn PropagationDynamics>) -> LeibnizResult<Self> {
        let base_context = base.context();
        if base_context.state_layout != StateLayout::Translational6 || base.dim() != 6 {
            return Err(LeibnizError::validation(
                "mass augmentation requires a translational 6-state base dynamics model",
            ));
        }

        Ok(Self {
            base,
            context: DynamicsContext {
                state_layout: StateLayout::TranslationalMass7,
                ..base_context
            },
        })
    }
}

impl DeclaredLayoutDynamics {
    fn new(base: Box<dyn PropagationDynamics>, state_layout: StateLayout) -> Self {
        Self {
            context: DynamicsContext {
                state_layout,
                ..base.context()
            },
            base,
        }
    }
}

impl super::DynamicsModel for MassAugmentedDynamics {
    fn name(&self) -> &'static str {
        self.base.name()
    }

    fn dim(&self) -> usize {
        7
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        let state = TranslationalMassState7::decode(y)?;
        if dy.len() != TranslationalMassState7::DIM {
            return Err(LeibnizError::validation(
                "mass-augmented dynamics requires a 7-element derivative buffer",
            ));
        }
        dy.fill(0.0);
        let base_state = [
            state.translational.position[0],
            state.translational.position[1],
            state.translational.position[2],
            state.translational.velocity[0],
            state.translational.velocity[1],
            state.translational.velocity[2],
        ];
        let mut translational_dy = [0.0; 6];
        self.base.rhs(t, &base_state, &mut translational_dy)?;
        dy[..6].copy_from_slice(&translational_dy);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        self.context
    }
}

impl AccelDiagnosticsProvider for MassAugmentedDynamics {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        self.base.declare_accel_terms(out);
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<super::perturbations::AccelTermSample>) {
        let Ok(state) = TranslationalMassState7::decode(y) else {
            return;
        };
        let base_state = [
            state.translational.position[0],
            state.translational.position[1],
            state.translational.position[2],
            state.translational.velocity[0],
            state.translational.velocity[1],
            state.translational.velocity[2],
        ];
        self.base.accel_terms(t, &base_state, out);
    }
}

impl super::DynamicsModel for DeclaredLayoutDynamics {
    fn name(&self) -> &'static str {
        self.base.name()
    }

    fn dim(&self) -> usize {
        self.base.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.base.rhs(t, y, dy)
    }

    fn context(&self) -> DynamicsContext {
        self.context
    }
}

impl AccelDiagnosticsProvider for DeclaredLayoutDynamics {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        self.base.declare_accel_terms(out);
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<super::perturbations::AccelTermSample>) {
        self.base.accel_terms(t, y, out);
    }
}

impl DynamicsBuilder {
    pub(crate) fn prepare(
        validated: Validated<DynamicsRequest>,
    ) -> LeibnizResult<PreparedDynamics> {
        run_observed("dynamics.prepare", || {
            let DynamicsRequest {
                model,
                environment,
                perturbations,
                maneuver_forces,
                state_layout,
            } = validated.into_inner();
            let base = Self::align_state_layout(Self::build_model(&model)?, state_layout)?;
            let mut perturbations = build_many(&perturbations, &environment)?;
            perturbations.extend(Self::build_maneuver_force_perturbations(maneuver_forces)?);
            let model = compose_dynamics(base, perturbations)?;
            Ok(PreparedDynamics { model, environment })
        })
    }

    fn align_state_layout(
        model: Box<dyn PropagationDynamics>,
        state_layout: StateLayout,
    ) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match (model.context().state_layout, state_layout) {
            (current, requested) if current == requested => Ok(model),
            (StateLayout::Translational6, StateLayout::TranslationalMass7) => {
                Ok(Box::new(MassAugmentedDynamics::new(model)?))
            }
            (StateLayout::Arbitrary, requested)
                if !matches!(
                    requested,
                    StateLayout::Arbitrary | StateLayout::TranslationalMass7
                ) =>
            {
                Ok(Box::new(DeclaredLayoutDynamics::new(model, requested)))
            }
            (_, StateLayout::Arbitrary) => Ok(model),
            (current, requested) => Err(LeibnizError::validation(format!(
                "requested state layout {:?} is incompatible with model layout {:?}",
                requested, current
            ))),
        }
    }

    fn build_maneuver_force_perturbations(
        maneuver_forces: Vec<ManeuverForceSpec>,
    ) -> LeibnizResult<Vec<Box<dyn Perturbation>>> {
        maneuver_forces
            .into_iter()
            .map(|force| {
                Ok(Box::new(ThrustPerturbation::from_maneuver_force(force)?)
                    as Box<dyn Perturbation>)
            })
            .collect()
    }

    pub(crate) fn build_model(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match spec {
            ModelSpec::Custom {
                equations,
                constants,
            } => {
                let expr_refs = equations.iter().map(String::as_str).collect::<Vec<_>>();
                Ok(Box::new(JitSystem::compile(&expr_refs, constants)?))
            }
            _ => ModelFactory::build(spec),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, sync::Arc};

    use super::DynamicsBuilder;
    use crate::{
        bodies::{BodyRegistry, CelestialBody},
        dynamics::{
            Cr3bpScaling, DynamicsRequest, ManeuverForceSpec, ModelSpec, NBodyEphemerisData,
            PropagationDynamics,
            context::StateFrame,
            perturbations::{PerturbationConfig, ephemeris::EphemerisProvider},
            providers::{ResolvedDynamicsData, ResolvedEnvironment},
        },
        maneuvers::FixedGuidance,
        scenario::BodyId,
        spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        state_layout::StateLayout,
        units::{AngleDeg, BodyRadiusKm, GravParam},
        validation::Validatable,
    };

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    fn zonal_perturbation() -> PerturbationConfig {
        PerturbationConfig::ZonalHarmonics {
            body: BodyId::new("earth").expect("body id should build"),
            body_mu: GravParam::new(398600.4418),
            body_radius: BodyRadiusKm::new(6378.137),
            j_coeffs: vec![1.08262668e-3],
            pole_ra: AngleDeg::new(0.0),
            pole_dec: AngleDeg::new(90.0),
        }
    }

    fn zero_body_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0, 60.0]),
            )
            .expect("test provider should build"),
        )
    }

    fn earth_environment_with_provider(dynamics: ResolvedDynamicsData) -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            dynamics,
            Some(earth_body()),
            Vec::new(),
            None,
            Some(zero_body_provider()),
            None,
        )
    }

    fn nbody_model_spec() -> ModelSpec {
        ModelSpec::NBody {
            central_mu: 398600.4418,
            mus: vec![4902.800066],
            positions: Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0]),
            sample_times: Arc::<[f64]>::from(vec![0.0, 60.0]),
        }
    }

    fn nbody_environment() -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            ResolvedDynamicsData::NBody(NBodyEphemerisData {
                central_mu: 398600.4418,
                third_body_mus: vec![4902.800066],
                third_body_positions_flat: vec![384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0],
                sample_times_rel: vec![0.0, 60.0],
                n_third_bodies: 1,
                all_positions_flat: vec![
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0,
                ],
                all_n_bodies: 2,
                body_ids: vec!["earth".into(), "moon".into()],
                body_radii: vec![6378.1363, 1737.4],
                soi_radii: vec![924645.0, 66100.0],
                sun_body_index: None,
                central_body_index: Some(0),
            }),
            Some(earth_body()),
            Vec::new(),
            None,
            Some(zero_body_provider()),
            None,
        )
    }

    fn propulsion_system(fuel_mass_kg: f64, max_thrust_n: f64, isp_s: f64) -> PropulsionSystem {
        PropulsionSystem {
            tanks: vec![FuelTank {
                name: "main".into(),
                fuel_mass_kg,
            }],
            thrusters: vec![ThrusterSpec {
                name: "main".into(),
                position_b: [0.0, 0.0, 0.0],
                direction_b: [1.0, 0.0, 0.0],
                max_thrust_n,
                isp_s,
            }],
            thruster_tank_map: vec![0],
        }
    }

    fn prepare(
        model: ModelSpec,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
    ) -> super::PreparedDynamics {
        let validated = Validatable::validate(DynamicsRequest::new(
            model,
            environment,
            perturbations,
            maneuver_forces,
            state_layout,
        ))
        .expect("dynamics request should validate");
        DynamicsBuilder::prepare(validated).expect("dynamics request should prepare")
    }

    fn rhs(model: &dyn PropagationDynamics, t: f64, state: &[f64]) -> Vec<f64> {
        let mut dy = vec![0.0; model.dim()];
        model.rhs(t, state, &mut dy).expect("rhs should succeed");
        dy
    }

    #[test]
    fn prepares_two_body_without_perturbations_and_keeps_environment() {
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
                Some(earth_body()),
                Vec::new(),
                None,
                None,
                None,
            ),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );

        let dy = rhs(
            prepared.model.as_ref(),
            0.0,
            &[7000.0, 120.0, 20.0, 0.0, 7.5, 1.0],
        );

        assert_eq!(prepared.model.dim(), 6);
        assert!(dy.iter().all(|value| value.is_finite()));
        assert_eq!(
            prepared
                .environment
                .central_body()
                .map(|body| body.key.as_str()),
            Some("earth")
        );
        assert!(matches!(
            prepared.environment.dynamics(),
            ResolvedDynamicsData::TwoBody { mu } if (*mu - 398600.4418).abs() < 1.0e-9
        ));
    }

    #[test]
    fn prepares_two_body_with_perturbations() {
        let base = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            earth_environment_with_provider(ResolvedDynamicsData::TwoBody { mu: 398600.4418 }),
            vec![zonal_perturbation()],
            Vec::new(),
            StateLayout::Translational6,
        );

        let state = [7000.0, 500.0, 300.0, -0.2, 7.4, 1.1];
        let base_dy = rhs(base.model.as_ref(), 0.0, &state);
        let perturbed_dy = rhs(prepared.model.as_ref(), 0.0, &state);

        assert!(
            (perturbed_dy[3] - base_dy[3]).abs() > 1.0e-12
                || (perturbed_dy[4] - base_dy[4]).abs() > 1.0e-12
                || (perturbed_dy[5] - base_dy[5]).abs() > 1.0e-12
        );
    }

    #[test]
    fn prepares_cr3bp_without_perturbations() {
        let prepared = prepare(
            ModelSpec::Cr3bp {
                mu: GravParam::new(0.0121505856),
                scaling: None,
            },
            ResolvedEnvironment::new(
                ResolvedDynamicsData::Cr3bp {
                    mass_ratio: 0.0121505856,
                    scaling: None,
                },
                None,
                Vec::new(),
                None,
                None,
                None,
            ),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );

        let dy = rhs(
            prepared.model.as_ref(),
            0.0,
            &[0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        );

        assert!(dy.iter().all(|value| value.is_finite()));
        assert!(matches!(
            prepared.model.context().frame,
            StateFrame::Cr3bpRotating
        ));
    }

    #[test]
    fn prepares_cr3bp_with_perturbations_when_scaling_is_available() {
        let base = prepare(
            ModelSpec::Cr3bp {
                mu: GravParam::new(0.0121505856),
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            ModelSpec::Cr3bp {
                mu: GravParam::new(0.0121505856),
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            earth_environment_with_provider(ResolvedDynamicsData::Cr3bp {
                mass_ratio: 0.0121505856,
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            }),
            vec![zonal_perturbation()],
            Vec::new(),
            StateLayout::Translational6,
        );

        let state = [0.8, 0.02, 0.05, 0.0, 0.2, 0.01];
        let base_dy = rhs(base.model.as_ref(), 0.25, &state);
        let perturbed_dy = rhs(prepared.model.as_ref(), 0.25, &state);

        assert!(
            (perturbed_dy[3] - base_dy[3]).abs() > 1.0e-12
                || (perturbed_dy[4] - base_dy[4]).abs() > 1.0e-12
                || (perturbed_dy[5] - base_dy[5]).abs() > 1.0e-12
        );
    }

    #[test]
    fn prepares_nbody_without_perturbations_and_exposes_environment_data() {
        let prepared = prepare(
            nbody_model_spec(),
            nbody_environment(),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );

        let dy = rhs(
            prepared.model.as_ref(),
            0.0,
            &[6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        );
        let nbody = prepared
            .environment
            .nbody_ephemeris()
            .expect("n-body preparation should keep ephemeris data");

        assert!(dy.iter().all(|value| value.is_finite()));
        assert_eq!(nbody.n_third_bodies, 1);
        assert_eq!(nbody.sample_times_rel, vec![0.0, 60.0]);
    }

    #[test]
    fn prepares_nbody_with_perturbations() {
        let base = prepare(
            nbody_model_spec(),
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            nbody_model_spec(),
            nbody_environment(),
            vec![zonal_perturbation()],
            Vec::new(),
            StateLayout::Translational6,
        );

        let state = [6678.0, 20.0, 50.0, -0.05, 7.7, 0.1];
        let base_dy = rhs(base.model.as_ref(), 10.0, &state);
        let perturbed_dy = rhs(prepared.model.as_ref(), 10.0, &state);

        assert!(
            (perturbed_dy[3] - base_dy[3]).abs() > 1.0e-12
                || (perturbed_dy[4] - base_dy[4]).abs() > 1.0e-12
                || (perturbed_dy[5] - base_dy[5]).abs() > 1.0e-12
        );
    }

    #[test]
    fn prepares_custom_model_spec_without_bypassing_builder() {
        let prepared = prepare(
            ModelSpec::Custom {
                equations: vec!["y[2]".into(), "y[3]".into(), "-y[0]".into(), "-y[1]".into()],
                constants: HashMap::new(),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::Arbitrary,
        );

        let dy = rhs(prepared.model.as_ref(), 0.0, &[1.0, 0.0, 0.0, 1.0]);

        assert_eq!(prepared.model.dim(), 4);
        assert_eq!(dy, vec![0.0, 1.0, -1.0, -0.0]);
        assert!(matches!(
            prepared.environment.dynamics(),
            ResolvedDynamicsData::None
        ));
    }

    #[test]
    fn maneuver_force_rejects_arbitrary_layout_models() {
        let validated = Validatable::validate(DynamicsRequest::new(
            ModelSpec::Custom {
                equations: vec!["y[1]".into(), "-y[0]".into()],
                constants: HashMap::new(),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            vec![ManeuverForceSpec::Thrust(
                super::super::request::ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 200.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(FixedGuidance {
                        direction: [0.0, 1.0, 0.0],
                        throttle: 1.0,
                    }),
                    reference_mass_kg: 100.0,
                },
            )],
            StateLayout::Arbitrary,
        ))
        .expect("dynamics request should validate");

        let err = match DynamicsBuilder::prepare(validated) {
            Ok(_) => panic!("arbitrary-layout maneuver force should be rejected"),
            Err(err) => err,
        };

        assert!(
            err.to_string()
                .contains("translational 6-state or translational-mass 7-state model"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn prepares_translational_mass_state_with_thrust_force_and_mass_flow() {
        let thrust_force = ManeuverForceSpec::Thrust(super::super::request::ThrustForceConfig {
            propulsion: propulsion_system(10.0, 2000.0, 200.0),
            throttles: vec![1.0],
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
            reference_mass_kg: 100.0,
        });
        let base = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::TranslationalMass7,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            vec![thrust_force],
            StateLayout::TranslationalMass7,
        );

        let state = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0];
        let base_dy = rhs(base.model.as_ref(), 0.0, &state);
        let dy = rhs(prepared.model.as_ref(), 0.0, &state);
        let expected_accel_y = (2000.0 / 95.0) * 1.0e-3;
        let expected_mass_flow = -(2000.0 / (200.0 * 9.80665));

        assert_eq!(prepared.model.dim(), 7);
        assert_eq!(
            prepared.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert!(
            (dy[4] - base_dy[4] - expected_accel_y).abs() < 1.0e-12,
            "base_dy={base_dy:?}, dy={dy:?}, expected_accel_y={expected_accel_y}"
        );
        assert!(
            (dy[6] - expected_mass_flow).abs() < 1.0e-12,
            "dy={dy:?}, expected_mass_flow={expected_mass_flow}"
        );
    }

    #[test]
    fn translational6_thrust_force_uses_reference_mass_without_mass_depletion() {
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            vec![ManeuverForceSpec::Thrust(
                super::super::request::ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 200.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(FixedGuidance {
                        direction: [0.0, 1.0, 0.0],
                        throttle: 1.0,
                    }),
                    reference_mass_kg: 100.0,
                },
            )],
            StateLayout::Translational6,
        );

        let dy = rhs(
            prepared.model.as_ref(),
            0.0,
            &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
        );

        assert_eq!(prepared.model.dim(), 6);
        assert!((dy[4] - 0.02).abs() < 1.0e-12);
    }

    #[test]
    fn thrust_force_cuts_off_when_available_fuel_is_depleted() {
        let thrust_force = ManeuverForceSpec::Thrust(super::super::request::ThrustForceConfig {
            propulsion: propulsion_system(10.0, 2000.0, 200.0),
            throttles: vec![1.0],
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
            reference_mass_kg: 100.0,
        });
        let base = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            Vec::new(),
            StateLayout::TranslationalMass7,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            vec![thrust_force],
            StateLayout::TranslationalMass7,
        );

        let state = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 90.0];
        let base_dy = rhs(base.model.as_ref(), 0.0, &state);
        let dy = rhs(prepared.model.as_ref(), 0.0, &state);

        assert_eq!(dy, base_dy);
        assert!(dy[6].abs() < 1.0e-12);
    }
}
