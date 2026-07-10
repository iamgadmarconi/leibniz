use super::{
    AccelDiagnosticsProvider, DynamicsContext, ManeuverForceSpec, PropagationDynamics,
    catalog::{ModelFactory, ModelSpec},
    perturbations::{Perturbation, build_many, compose_dynamics, thrust::ThrustPerturbation},
    providers::{DynamicsQuery, ProviderWorldQuery, ResolvedDynamicsData},
    request::DynamicsRequest,
    state::{DynamicsState, TranslationalMassState7},
};
use crate::{
    dynamics::attitude::{ActuatorCommandSource, RigidBodySpec},
    environment::frames::InertialAxes,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        state_layout::StateLayout,
        validation::Validated,
    },
};

pub(crate) struct PreparedDynamics<'a> {
    pub model: Box<dyn PropagationDynamics + 'a>,
}

struct MassAugmentedDynamics {
    base: Box<dyn PropagationDynamics>,
    context: DynamicsContext,
}

/// Transparent decorator binding an axis-invariant dimensional force model to
/// the exact inertial axes selected by the propagation request.
///
/// The model equations remain unchanged; only their coordinate contract is
/// specialized. `as_any` delegates to the wrapped model so runtime services
/// can still reach concrete decorators such as `RigidBodyDynamics`.
struct AxesBoundDynamics {
    base: Box<dyn PropagationDynamics>,
    context: DynamicsContext,
}

impl AxesBoundDynamics {
    fn new(base: Box<dyn PropagationDynamics>, axes: InertialAxes) -> LeibnizResult<Self> {
        let mut context = base.context();
        match (context.frame, context.units) {
            (
                super::context::StateFrame::InertialCartesian(_),
                super::context::UnitSystem::DimensionalKm,
            ) => {
                context.frame = super::context::StateFrame::InertialCartesian(axes);
                Ok(Self { base, context })
            }
            (frame, units) => Err(LeibnizError::validation(format!(
                "exact inertial axes can only bind an inertial Cartesian model in \
                 dimensional km/km/s units (got frame {frame:?}, units {units:?})",
            ))),
        }
    }
}

impl super::DynamicsModel for AxesBoundDynamics {
    fn as_any(&self) -> &dyn std::any::Any {
        self.base.as_any()
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self.base.as_any_mut()
    }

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

    fn model_spec(&self) -> Option<ModelSpec> {
        self.base.model_spec()
    }
}

impl AccelDiagnosticsProvider for AxesBoundDynamics {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        self.base.declared_accel_terms()
    }

    fn accel_terms(
        &self,
        t: f64,
        y: &[f64],
    ) -> LeibnizResult<Vec<super::perturbations::AccelTermSample>> {
        self.base.accel_terms(t, y)
    }
}

fn bind_inertial_axes(
    model: Box<dyn PropagationDynamics>,
    axes: Option<InertialAxes>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    match axes {
        Some(axes) => Ok(Box::new(AxesBoundDynamics::new(model, axes)?)),
        None => Ok(model),
    }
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

impl super::DynamicsModel for MassAugmentedDynamics {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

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
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        self.base.declared_accel_terms()
    }

    fn accel_terms(
        &self,
        t: f64,
        y: &[f64],
    ) -> LeibnizResult<Vec<super::perturbations::AccelTermSample>> {
        super::perturbations::diagnostics::validate_diagnostic_query(
            "mass-augmented acceleration",
            t,
            y,
            TranslationalMassState7::DIM,
        )?;
        let state = TranslationalMassState7::decode(y)?;
        let base_state = [
            state.translational.position[0],
            state.translational.position[1],
            state.translational.position[2],
            state.translational.velocity[0],
            state.translational.velocity[1],
            state.translational.velocity[2],
        ];
        self.base.accel_terms(t, &base_state)
    }
}

pub(crate) fn validate_model_environment<E>(model: &ModelSpec, environment: &E) -> LeibnizResult<()>
where
    E: DynamicsQuery + ?Sized,
{
    if model_matches_resolved_dynamics(model, environment.dynamics())? {
        return Ok(());
    }
    Err(LeibnizError::validation(format!(
        "requested model '{}' is incompatible with resolved environment dynamics '{}' or carries different parameters",
        model_family_name(model),
        resolved_dynamics_family_name(environment.dynamics()),
    )))
}

fn model_matches_resolved_dynamics(
    model: &ModelSpec,
    dynamics: &ResolvedDynamicsData,
) -> LeibnizResult<bool> {
    match (model, dynamics) {
        (ModelSpec::TwoBody { mu }, ResolvedDynamicsData::TwoBody { mu: resolved }) => {
            Ok(mu == resolved)
        }
        (
            ModelSpec::Cr3bp { mu, scaling },
            ResolvedDynamicsData::Cr3bp {
                mass_ratio,
                scaling: resolved_scaling,
            },
        ) => Ok(mu == mass_ratio && scaling == resolved_scaling),
        (ModelSpec::Cr3bpVariational { mu }, ResolvedDynamicsData::Cr3bp { mass_ratio, .. }) => {
            Ok(mu == mass_ratio)
        }
        (ModelSpec::NBody { .. }, ResolvedDynamicsData::NBody(_)) => {
            Ok(model == &dynamics.to_model_spec()?)
        }
        (
            ModelSpec::Hamiltonian { jac_h, clmo },
            ResolvedDynamicsData::Hamiltonian {
                jac_h: resolved_jac_h,
                clmo: resolved_clmo,
            },
        ) => Ok(jac_h == resolved_jac_h && clmo == resolved_clmo),
        _ => Ok(false),
    }
}

pub(crate) fn model_family_name(model: &ModelSpec) -> &'static str {
    match model {
        ModelSpec::TwoBody { .. } => "two_body",
        ModelSpec::Cr3bp { .. } => "cr3bp",
        ModelSpec::Cr3bpVariational { .. } => "cr3bp_variational",
        ModelSpec::NBody { .. } => "n_body",
        ModelSpec::Hamiltonian { .. } => "hamiltonian",
    }
}

fn resolved_dynamics_family_name(dynamics: &ResolvedDynamicsData) -> &'static str {
    match dynamics {
        ResolvedDynamicsData::TwoBody { .. } => "two_body",
        ResolvedDynamicsData::Cr3bp { .. } => "cr3bp",
        ResolvedDynamicsData::NBody(_) => "n_body",
        ResolvedDynamicsData::Hamiltonian { .. } => "hamiltonian",
    }
}

pub(crate) fn prepare_dynamics(
    validated: Validated<DynamicsRequest>,
) -> LeibnizResult<PreparedDynamics<'static>> {
    run_observed("dynamics.prepare", || {
        let DynamicsRequest {
            model,
            environment,
            provider_world,
            perturbations,
            maneuver_forces,
            state_layout,
            inertial_axes,
            rigid_body,
            attitude_commands,
        } = validated.into_inner();
        let provider_world = provider_world.or_else(|| {
            environment
                .as_ref()
                .map(|world| std::sync::Arc::clone(world) as std::sync::Arc<dyn ProviderWorldQuery>)
        });
        if let Some(spec) = rigid_body.as_ref()
            && !spec.layout.coupled()
        {
            return prepare_attitude_only_dynamics(
                spec,
                provider_world,
                inertial_axes,
                attitude_commands.clone(),
            );
        }
        let base_layout = match rigid_body.as_ref() {
            Some(spec) if spec.layout.has_mass() => StateLayout::TranslationalMass7,
            Some(_) => StateLayout::Translational6,
            None => state_layout,
        };
        let base = align_state_layout(build_model(&model)?, base_layout)?;
        let base = bind_inertial_axes(base, inertial_axes)?;
        let mut perturbations = match (&perturbations[..], environment.as_deref()) {
            ([], _) => Vec::new(),
            (_, Some(environment)) => build_many(&perturbations, environment)?,
            (_, None) => {
                return Err(LeibnizError::validation(
                    "symbolic perturbation preparation requires a resolved environment",
                ));
            }
        };
        perturbations.extend(build_maneuver_force_perturbations(maneuver_forces)?);
        let model = compose_dynamics(base, perturbations)?;
        let model = match rigid_body.as_ref() {
            Some(spec) => crate::dynamics::attitude::composition::compose_rigid_body(
                model,
                spec,
                provider_world.as_deref(),
                attitude_commands.clone(),
            )?,
            None => model,
        };
        Ok(PreparedDynamics { model })
    })
}

/// Prepare attitude-only rigid-body truth without inventing a translational
/// model. The reference orbit carried by `spec` is the sole translational
/// source; `environment` supplies only torque/actuator provider facets.
pub(crate) fn prepare_attitude_only_dynamics(
    spec: &RigidBodySpec,
    provider_world: Option<std::sync::Arc<dyn ProviderWorldQuery>>,
    inertial_axes: Option<InertialAxes>,
    attitude_commands: Option<std::sync::Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<PreparedDynamics<'static>> {
    let model = crate::dynamics::attitude::composition::build_attitude_only(
        spec,
        provider_world.as_deref(),
        attitude_commands,
    )?;
    let model = bind_inertial_axes(model, inertial_axes)?;
    Ok(PreparedDynamics { model })
}

/// Align a freshly built model to the requested state layout (the ONLY
/// auto-promotion is `Translational6` to `TranslationalMass7` via
/// `MassAugmentedDynamics`). `pub(crate)` so the M6 coupled AOCS component
/// service (`adcs/simulation/service.rs`) reuses the same single promotion
/// seam when building its mass-carrying two-body truth base.
pub(crate) fn align_state_layout(
    model: Box<dyn PropagationDynamics>,
    state_layout: StateLayout,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    match (model.context().state_layout, state_layout) {
        (current, requested) if current == requested => Ok(model),
        (StateLayout::Translational6, StateLayout::TranslationalMass7) => {
            Ok(Box::new(MassAugmentedDynamics::new(model)?))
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
            Ok(Box::new(ThrustPerturbation::from_maneuver_force(force)?) as Box<dyn Perturbation>)
        })
        .collect()
}

fn build_model(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    ModelFactory::build(spec)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::prepare_dynamics;
    use crate::{
        dynamics::{
            dynamics::{
                Cr3bpScaling, DynamicsRequest, ManeuverForceSpec, ModelSpec, NBodyEphemerisData,
                PropagationDynamics,
                context::StateFrame,
                perturbations::{
                    PerturbationConfig, ephemeris::EphemerisProvider, rotation::RotationProvider,
                },
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::{IntegratorConfig, IntegratorMethod, dispatch},
            maneuvers::FixedGuidance,
            propagation::EventOptions,
        },
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::{
            scenario::BodyRegistryKey,
            spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        },
        runtime::{
            state_layout::StateLayout,
            units::{BodyRadiusKm, Cr3bpMassRatio, GravitationalParameterKm3S2},
            validation::Validatable,
        },
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    fn zonal_perturbation() -> PerturbationConfig {
        PerturbationConfig::ZonalHarmonics {
            body: BodyRegistryKey::new("earth").expect("body id should build"),
            body_mu: grav(398600.4418),
            body_radius: BodyRadiusKm::new(6378.137),
            j_coeffs: vec![1.08262668e-3],
            pole_unit_inertial: Some([0.0, 0.0, 1.0]),
        }
    }

    fn identity_rotation_provider() -> Arc<RotationProvider> {
        Arc::new(
            RotationProvider::new_constant([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
                .expect("identity is a proper SO(3) rotation"),
        )
    }

    fn zero_body_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0; 6]),
                Arc::<[f64]>::from(vec![0.0, 1_000_000.0]),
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
            Some(identity_rotation_provider()),
        )
    }

    fn nbody_model_spec() -> ModelSpec {
        ModelSpec::NBody {
            central_mu: 398600.4418,
            mus: vec![4902.800066],
            positions: Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0]),
            velocities: Arc::<[f64]>::from(vec![
                1.0 / 6.0,
                1.0 / 6.0,
                0.0,
                1.0 / 6.0,
                1.0 / 6.0,
                0.0,
            ]),
            sample_times: Arc::<[f64]>::from(vec![0.0, 60.0]),
        }
    }

    fn nbody_environment() -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            ResolvedDynamicsData::NBody(NBodyEphemerisData {
                reference_frame: crate::environment::frames::Frame::body_j2000("earth"),
                central_mu: 398600.4418,
                third_body_mus: vec![4902.800066],
                third_body_positions_flat: [384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0]
                    .into_iter()
                    .collect(),
                third_body_velocities_flat: Arc::<[f64]>::from(vec![
                    1.0 / 6.0,
                    1.0 / 6.0,
                    0.0,
                    1.0 / 6.0,
                    1.0 / 6.0,
                    0.0,
                ]),
                sample_times_rel: [0.0, 60.0].into_iter().collect(),
                n_third_bodies: 1,
                all_positions_flat: vec![
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0,
                ],
                all_velocities_flat: vec![
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    1.0 / 6.0,
                    1.0 / 6.0,
                    0.0,
                    1.0 / 6.0,
                    1.0 / 6.0,
                    0.0,
                ],
                all_n_bodies: 2,
                body_ids: vec!["earth".into(), "moon".into()],
                body_radii: vec![6378.1363, 1737.4],
                soi_radii: vec![Some(924645.0), Some(66100.0)],
                sun_body_index: None,
                central_body_index: Some(0),
            }),
            Some(earth_body()),
            Vec::new(),
            None,
            Some(zero_body_provider()),
            Some(identity_rotation_provider()),
        )
    }

    fn propulsion_system(fuel_mass_kg: f64, max_thrust_n: f64, isp_s: f64) -> PropulsionSystem {
        PropulsionSystem::new(
            vec![FuelTank::new("main", fuel_mass_kg).expect("fuel tank should build")],
            vec![
                ThrusterSpec::new(
                    "main",
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    max_thrust_n,
                    isp_s,
                )
                .expect("thruster should build"),
            ],
            vec![0],
        )
        .expect("propulsion system should build")
    }

    fn prepare(
        model: ModelSpec,
        environment: Option<ResolvedEnvironment>,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
    ) -> super::PreparedDynamics<'static> {
        let inertial_axes = matches!(&model, ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. })
            .then_some(crate::environment::frames::InertialAxes::J2000);
        let validated = Validatable::validate(DynamicsRequest::new(
            model,
            environment.map(|e| std::sync::Arc::new(e) as std::sync::Arc<dyn EnvironmentQuery>),
            perturbations,
            maneuver_forces,
            state_layout,
            inertial_axes,
        ))
        .expect("dynamics request should validate");
        prepare_dynamics(validated).expect("dynamics request should prepare")
    }

    fn rhs(model: &dyn PropagationDynamics, t: f64, state: &[f64]) -> Vec<f64> {
        let mut dy = vec![0.0; model.dim()];
        model.rhs(t, state, &mut dy).expect("rhs should succeed");
        dy
    }

    #[test]
    fn prepares_two_body_without_perturbations() {
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            Some(ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody {
                    mu: grav(398600.4418),
                },
                Some(earth_body()),
                Vec::new(),
                None,
                None,
                None,
            )),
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
        assert!(matches!(
            prepared.model.model_spec(),
            Some(ModelSpec::TwoBody { mu }) if (mu.raw() - 398600.4418).abs() < 1.0e-9
        ));
    }

    #[test]
    fn dynamics_request_rejects_same_family_environment_with_different_parameters() {
        let environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_body()),
            Vec::new(),
            None,
            None,
            None,
        );
        let request = DynamicsRequest::new(
            ModelSpec::TwoBody { mu: grav(42.0) },
            Some(std::sync::Arc::new(environment)),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
            Some(crate::environment::frames::InertialAxes::J2000),
        );

        let error = match Validatable::validate(request) {
            Ok(_) => panic!("same-family force worlds with different parameters must not compose"),
            Err(error) => error,
        };
        assert!(
            error.to_string().contains("different parameters"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn prepares_two_body_with_perturbations() {
        let base = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_environment_with_provider(
                ResolvedDynamicsData::TwoBody {
                    mu: grav(398600.4418),
                },
            )),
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
                mu: ratio(0.0121505856),
                scaling: None,
            },
            Some(ResolvedEnvironment::new(
                ResolvedDynamicsData::Cr3bp {
                    mass_ratio: ratio(0.0121505856),
                    scaling: None,
                },
                None,
                Vec::new(),
                None,
                None,
                None,
            )),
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
                mu: ratio(0.0121505856),
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            ModelSpec::Cr3bp {
                mu: ratio(0.0121505856),
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            Some(earth_environment_with_provider(
                ResolvedDynamicsData::Cr3bp {
                    mass_ratio: ratio(0.0121505856),
                    scaling: Some(Cr3bpScaling {
                        l_star: 384400.0,
                        t_star: 375200.0,
                    }),
                },
            )),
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
    fn prepares_nbody_without_perturbations() {
        let prepared = prepare(
            nbody_model_spec(),
            Some(nbody_environment()),
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );

        let dy = rhs(
            prepared.model.as_ref(),
            0.0,
            &[6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        );
        assert!(dy.iter().all(|value| value.is_finite()));
        assert!(matches!(
            prepared.model.model_spec(),
            Some(ModelSpec::NBody { .. })
        ));
    }

    #[test]
    fn prepares_nbody_with_perturbations() {
        let base = prepare(
            nbody_model_spec(),
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
        );
        let prepared = prepare(
            nbody_model_spec(),
            Some(nbody_environment()),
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
    fn prepares_registered_variational_model_spec_through_builder() {
        let prepared = prepare(
            ModelSpec::Cr3bpVariational {
                mu: ratio(0.0121505856),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::Variational42,
        );

        assert_eq!(prepared.model.dim(), 42);
        assert_eq!(
            prepared.model.context().state_layout,
            StateLayout::Variational42
        );
    }

    #[test]
    fn rejects_declaring_translational_layout_for_variational_family() {
        let validated = Validatable::validate(DynamicsRequest::new(
            ModelSpec::Cr3bpVariational {
                mu: ratio(0.0121505856),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::Translational6,
            None,
        ))
        .expect("dynamics request should validate");

        let err = match prepare_dynamics(validated) {
            Ok(_) => panic!("variational family should not relabel into Translational6"),
            Err(err) => err,
        };

        assert!(
            err.to_string()
                .contains("requested state layout Translational6 is incompatible"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn maneuver_force_rejects_variational_layout_models() {
        let validated = Validatable::validate(DynamicsRequest::new(
            ModelSpec::Cr3bpVariational {
                mu: ratio(0.0121505856),
            },
            None,
            Vec::new(),
            vec![ManeuverForceSpec::Thrust(
                super::super::request::ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 200.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(
                        FixedGuidance::new([0.0, 1.0, 0.0], 1.0)
                            .expect("fixed guidance should build"),
                    ),
                    reference_mass_kg: 100.0,
                },
            )],
            StateLayout::Arbitrary,
            None,
        ))
        .expect("dynamics request should validate");

        let err = match prepare_dynamics(validated) {
            Ok(_) => panic!("variational-layout maneuver force should be rejected"),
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
            guidance: Arc::new(
                FixedGuidance::new([0.0, 1.0, 0.0], 1.0).expect("fixed guidance should build"),
            ),
            reference_mass_kg: 100.0,
        });
        let base = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::TranslationalMass7,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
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
    fn translational_mass_integration_propagates_mass_flow_failure_without_output() {
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            Vec::new(),
            vec![ManeuverForceSpec::Thrust(
                super::super::request::ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 0.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(
                        FixedGuidance::new([0.0, 1.0, 0.0], 1.0)
                            .expect("fixed guidance should build"),
                    ),
                    reference_mass_kg: 100.0,
                },
            )],
            StateLayout::TranslationalMass7,
        );
        let initial_state = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0];
        let config = IntegratorConfig {
            method: IntegratorMethod::Rk4,
            order: 4,
            rtol: 1.0e-9,
            atol: 1.0e-12,
            max_step: 1.0,
            min_step: 1.0e-12,
            max_steps: 100,
        };

        let error = dispatch(
            config,
            &mut |t, state, derivative| prepared.model.rhs(t, state, derivative),
            &initial_state,
            &[0.0, 1.0],
            false,
            None,
            &EventOptions::default(),
        )
        .expect_err("mass-flow failure must prevent an integration result");

        assert!(
            error.to_string().contains("total mass flow"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn translational6_thrust_force_uses_reference_mass_without_mass_depletion() {
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            Vec::new(),
            vec![ManeuverForceSpec::Thrust(
                super::super::request::ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 200.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(
                        FixedGuidance::new([0.0, 1.0, 0.0], 1.0)
                            .expect("fixed guidance should build"),
                    ),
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
            guidance: Arc::new(
                FixedGuidance::new([0.0, 1.0, 0.0], 1.0).expect("fixed guidance should build"),
            ),
            reference_mass_kg: 100.0,
        });
        let base = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::TranslationalMass7,
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            None,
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

    #[test]
    fn production_surface_uses_dynamics_facet_for_model_environment_compatibility() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("DynamicsQuery + ?Sized"),
            "dynamics preparation should validate model/environment compatibility through the dynamics facet"
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "dynamics preparation production surface should not depend on ResolvedEnvironment"
        );
    }

    /// M1 rigid-body preparation-path tests (attitude-composition package).
    mod rigid_body_prepare {
        use std::f64::consts::PI;

        use super::*;
        use crate::{
            dynamics::{
                attitude::{
                    ReferenceOrbit, RigidBodyDynamics, RigidBodySpec,
                    torques::{
                        BodyAttitudeSnapshot, TorqueModel, TorqueModelConfig, build_torque_models,
                        collect_torque_diagnostics, gravity_gradient::GravityGradientTorque,
                    },
                },
                dynamics::{
                    perturbations::PerturbationStepContext, providers::EnvironmentQuery,
                    request::ThrustForceConfig,
                },
                integrators::{IntegrationResult, IntegratorConfig, IntegratorMethod, dispatch},
                propagation::EventOptions,
            },
            math::numerics::quaternion::{
                Quat, quat_error, quat_from_axis_angle, quat_from_dcm, quat_mul, quat_norm,
                quat_normalize, quat_rotate_inv, quat_rotation_vector,
            },
            mission::attitude::MassProperties,
            runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
        };

        const MU_EARTH_KM3_S2: f64 = 398600.4418;
        const A_KM: f64 = 7000.0;

        fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
            [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
        }

        /// J = diag(120, 100, 80) kg*m^2: body x = along-track (roll),
        /// body y = negative orbit normal (pitch), body z = nadir (yaw).
        fn mass_properties() -> MassProperties {
            MassProperties::new(diag(120.0, 100.0, 80.0), [0.0; 3])
                .expect("SPD inertia should build")
        }

        fn rigid_layout(coupled: bool) -> RigidBodyLayout {
            RigidBodyLayout::new(coupled, false, 0, 0).expect("layout should build")
        }

        fn two_body_spec() -> ModelSpec {
            ModelSpec::TwoBody {
                mu: grav(MU_EARTH_KM3_S2),
            }
        }

        /// Circular LEO in the inertial xy-plane (the libration test orbit).
        fn circular_kepler() -> ReferenceOrbit {
            ReferenceOrbit::Kepler {
                mu_km3_s2: MU_EARTH_KM3_S2,
                r0_km: [A_KM, 0.0, 0.0],
                v0_km_s: [0.0, (MU_EARTH_KM3_S2 / A_KM).sqrt(), 0.0],
            }
        }

        /// Mean motion of the circular test orbit (rad/s).
        fn mean_motion() -> f64 {
            (MU_EARTH_KM3_S2 / (A_KM * A_KM * A_KM)).sqrt()
        }

        fn coupled_spec() -> RigidBodySpec {
            RigidBodySpec {
                mass_properties: mass_properties(),
                layout: rigid_layout(true),
                torques: Vec::new(),
                reference_orbit: None,
                actuators: None,
            }
        }

        fn attitude_only_spec(torques: Vec<TorqueModelConfig>) -> RigidBodySpec {
            RigidBodySpec {
                mass_properties: mass_properties(),
                layout: rigid_layout(false),
                torques,
                reference_orbit: Some(circular_kepler()),
                actuators: None,
            }
        }

        fn prepare_rigid(
            model: ModelSpec,
            environment: Option<ResolvedEnvironment>,
            perturbations: Vec<PerturbationConfig>,
            spec: RigidBodySpec,
        ) -> super::super::PreparedDynamics<'static> {
            let state_layout = StateLayout::RigidBody(spec.layout);
            let inertial_axes =
                matches!(&model, ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. })
                    .then_some(crate::environment::frames::InertialAxes::J2000);
            let validated = Validatable::validate(
                DynamicsRequest::new(
                    model,
                    environment.map(|e| Arc::new(e) as Arc<dyn EnvironmentQuery>),
                    perturbations,
                    Vec::new(),
                    state_layout,
                    inertial_axes,
                )
                .with_rigid_body(spec),
            )
            .expect("rigid-body dynamics request should validate");
            prepare_dynamics(validated).expect("rigid-body dynamics request should prepare")
        }

        fn integrate(
            model: &dyn PropagationDynamics,
            y0: &[f64],
            t_eval: &[f64],
            method: IntegratorMethod,
            rtol: f64,
            atol: f64,
        ) -> IntegrationResult {
            let config = IntegratorConfig {
                method,
                order: 8,
                rtol,
                atol,
                max_step: t_eval[t_eval.len() - 1] - t_eval[0],
                min_step: 1.0e-12,
                max_steps: 10_000_000,
            };
            dispatch(
                config,
                &mut |t, y, dy| model.rhs(t, y, dy),
                y0,
                t_eval,
                false,
                None,
                &EventOptions::default(),
            )
            .expect("integration should succeed")
        }

        fn time_grid(samples: usize, step_s: f64) -> Vec<f64> {
            (0..=samples).map(|i| i as f64 * step_s).collect()
        }

        fn quat_row(states_flat: &[f64], dim: usize, index: usize) -> Quat {
            states_flat[index * dim..index * dim + 4]
                .try_into()
                .expect("quaternion block")
        }

        /// Assert the leading translational block of a rigid-body run matches
        /// a plain translational run componentwise at every shared sample.
        fn assert_translational_passthrough(
            rigid_run: &IntegrationResult,
            plain_run: &IntegrationResult,
            t_eval: &[f64],
            label: &str,
        ) {
            for (i, t) in t_eval.iter().enumerate() {
                for k in 0..6 {
                    let rigid = rigid_run.states_flat[i * 13 + k];
                    let plain = plain_run.states_flat[i * 6 + k];
                    let err = (rigid - plain).abs();
                    assert!(
                        err <= 1.0e-12,
                        "{label}: sample {i} (t = {t}), component {k}: \
                         |{rigid} - {plain}| = {err:e} > 1e-12",
                    );
                }
            }
        }

        /// y0 for the coupled passthrough runs:
        /// [r, v] ++ [1,0,0,0] ++ [0, 1e-3, 2e-2].
        const Y0_COUPLED_13: [f64; 13] = [
            7000.0,
            0.0,
            0.0,
            0.0,
            7.546053287267,
            0.0,
            1.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0e-3,
            2.0e-2,
        ];

        #[test]
        fn prepared_rigid_body_two_body_passthrough_preserves_translational_state() {
            let rigid = prepare_rigid(two_body_spec(), None, Vec::new(), coupled_spec());
            assert_eq!(rigid.model.dim(), 13);
            assert_eq!(
                rigid.model.context().state_layout,
                StateLayout::RigidBody(rigid_layout(true)),
            );
            let plain = prepare(
                two_body_spec(),
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::Translational6,
            );

            // Fixed-step RK8, h implied by the shared 10 s t_eval grid;
            // attitude cannot feed back in torque-free M1 dynamics.
            let t_eval = time_grid(360, 10.0); // 0..=3600 s
            let rigid_run = integrate(
                rigid.model.as_ref(),
                &Y0_COUPLED_13,
                &t_eval,
                IntegratorMethod::Rk8,
                1.0e-12,
                1.0e-12,
            );
            let plain_run = integrate(
                plain.model.as_ref(),
                &Y0_COUPLED_13[..6],
                &t_eval,
                IntegratorMethod::Rk8,
                1.0e-12,
                1.0e-12,
            );
            assert_translational_passthrough(&rigid_run, &plain_run, &t_eval, "two-body");
        }

        #[test]
        fn rigid_body_wraps_perturbed_base_with_perturbations_inside() {
            let environment = || {
                earth_environment_with_provider(ResolvedDynamicsData::TwoBody {
                    mu: grav(MU_EARTH_KM3_S2),
                })
            };
            let rigid = prepare_rigid(
                two_body_spec(),
                Some(environment()),
                vec![zonal_perturbation()],
                coupled_spec(),
            );
            let plain = prepare(
                two_body_spec(),
                Some(environment()),
                vec![zonal_perturbation()],
                Vec::new(),
                StateLayout::Translational6,
            );

            // Diagnostics delegation through the wrapper: the prepared
            // rigid-body model declares the composed pert.* term.
            let terms = rigid
                .model
                .declared_accel_terms()
                .expect("acceleration diagnostic terms should declare");
            assert!(
                terms.iter().any(|term| term.starts_with("pert.")),
                "declared accel terms {terms:?} must include a pert.* term",
            );

            let t_eval = time_grid(360, 10.0); // 0..=3600 s
            let rigid_run = integrate(
                rigid.model.as_ref(),
                &Y0_COUPLED_13,
                &t_eval,
                IntegratorMethod::Rk8,
                1.0e-12,
                1.0e-12,
            );
            let plain_run = integrate(
                plain.model.as_ref(),
                &Y0_COUPLED_13[..6],
                &t_eval,
                IntegratorMethod::Rk8,
                1.0e-12,
                1.0e-12,
            );
            assert_translational_passthrough(&rigid_run, &plain_run, &t_eval, "J2-perturbed");
        }

        #[test]
        fn attitude_only_request_routes_through_prepare_dynamics() {
            let prepared = prepare_rigid(
                two_body_spec(),
                None,
                Vec::new(),
                attitude_only_spec(Vec::new()),
            );
            assert_eq!(prepared.model.dim(), 7);
            assert_eq!(
                prepared.model.context().state_layout,
                StateLayout::RigidBody(rigid_layout(false)),
            );

            // Short torque-free propagation preserves the quaternion norm.
            let q0 = quat_from_axis_angle([1.0, -2.0, 0.5], 0.9).expect("axis should normalize");
            let y0 = [q0[0], q0[1], q0[2], q0[3], 0.01, -0.02, 0.005];
            let t_eval = time_grid(60, 10.0); // 0..=600 s
            let run = integrate(
                prepared.model.as_ref(),
                &y0,
                &t_eval,
                IntegratorMethod::Dop853,
                1.0e-11,
                1.0e-12,
            );
            for (i, t) in t_eval.iter().enumerate() {
                let drift = (quat_norm(quat_row(&run.states_flat, 7, i)) - 1.0).abs();
                assert!(
                    drift <= 1.0e-9,
                    "sample {i} (t = {t}): quaternion norm drift {drift:e} > 1e-9",
                );
            }
        }

        /// Nominal LVLH-aligned attitude at t = 0: the columns of C_BI are
        /// the body axes in inertial coordinates: x_B = [0,1,0] (along-track),
        /// y_B = [0,0,-1] (negative orbit normal), z_B = [-1,0,0] (nadir).
        fn lvlh_alignment_quat() -> Quat {
            quat_from_dcm([[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
                .expect("LVLH alignment DCM is a proper rotation")
        }

        /// LVLH reference attitude along the circular xy-plane orbit at orbit
        /// phase `nt`: x_B = s_hat = [-sin, cos, 0], y_B = -w_hat = [0,0,-1],
        /// z_B = -r_hat = [-cos, -sin, 0] (columns of C_BI).
        fn lvlh_reference_quat(nt: f64) -> Quat {
            let (s, c) = nt.sin_cos();
            quat_from_dcm([[-s, 0.0, -c], [c, 0.0, -s], [0.0, -1.0, 0.0]])
                .expect("LVLH reference DCM is a proper rotation")
        }

        /// Pitch angle from the body-frame nadir direction
        /// n_B = C_BI(q)^T (-r_hat_I). Under the frozen body-to-inertial
        /// convention a +theta pitch offset about +y_B maps the nadir to
        /// [-sin(theta), 0, cos(theta)] in body axes, so the raw
        /// atan2(n_B_x, n_B_z) reads -theta; the x argument is negated to
        /// make theta(0) = +0.5 deg.
        fn pitch_angle(q: Quat, nt: f64) -> f64 {
            let (s, c) = nt.sin_cos();
            let n_b = quat_rotate_inv(q, [-c, -s, 0.0]);
            (-n_b[0]).atan2(n_b[2])
        }

        /// Libration initial state: LVLH-aligned attitude with a +0.5 deg
        /// pitch offset, body rotating with LVLH (pitch axis = -orbit normal).
        fn libration_initial_state(theta0: f64) -> [f64; 7] {
            let q0 = quat_mul(
                lvlh_alignment_quat(),
                quat_from_axis_angle([0.0, 1.0, 0.0], theta0).expect("pitch offset quat"),
            );
            let n = mean_motion();
            [q0[0], q0[1], q0[2], q0[3], 0.0, -n, 0.0]
        }

        /// MILESTONE KEY TEST (plan tolerance 1e-3 relative): gravity-gradient
        /// pitch libration frequency vs the linearized analytic
        /// w_ref = n * sqrt(3 (I_x - I_z) / I_y) = n * sqrt(1.2).
        #[test]
        fn gravity_gradient_libration_frequency_matches_linearized_analytic() {
            let n = mean_motion();
            let w_ref = n * (3.0 * (120.0 - 80.0) / 100.0_f64).sqrt();
            let theta0 = 0.5_f64.to_radians();

            let prepared = prepare_rigid(
                two_body_spec(),
                None,
                Vec::new(),
                attitude_only_spec(vec![TorqueModelConfig::GravityGradient {
                    mu_km3_s2: MU_EARTH_KM3_S2,
                }]),
            );
            let y0 = libration_initial_state(theta0);

            // ~4 libration periods (T_lib = 2 pi / w_ref ~ 5320 s), 1 s samples.
            let t_eval = time_grid(22_000, 1.0);
            let run = integrate(
                prepared.model.as_ref(),
                &y0,
                &t_eval,
                IntegratorMethod::Dop853,
                1.0e-11,
                1.0e-12,
            );

            let mut theta = Vec::with_capacity(t_eval.len());
            for (i, &t) in t_eval.iter().enumerate() {
                let q = quat_normalize(quat_row(&run.states_flat, 7, i))
                    .expect("propagated quaternion should normalize");
                theta.push(pitch_angle(q, n * t));

                // Planar invariant-subspace check: out-of-plane roll/yaw
                // components of the LVLH attitude error stay <= 1e-6 rad.
                let err_vec = quat_rotation_vector(quat_error(lvlh_reference_quat(n * t), q));
                assert!(
                    err_vec[0].abs() <= 1.0e-6 && err_vec[2].abs() <= 1.0e-6,
                    "sample {i} (t = {t}): out-of-plane attitude error \
                     roll = {:e} rad, yaw = {:e} rad > 1e-6",
                    err_vec[0],
                    err_vec[2],
                );
            }

            assert!(
                (theta[0] - theta0).abs() <= 1.0e-12,
                "theta(0) = {} rad must equal +{theta0} rad",
                theta[0],
            );

            // Stability sanity: amplitude bounded by twice the initial offset.
            let max_theta = theta.iter().fold(0.0_f64, |max, &v| max.max(v.abs()));
            assert!(
                max_theta <= 2.0 * theta0,
                "max |theta| = {max_theta} rad > {} rad",
                2.0 * theta0,
            );

            // Zero crossings via linear interpolation between the bracketing
            // 1 s samples; w_est = pi / mean(half-periods).
            let mut crossings = Vec::new();
            for i in 1..theta.len() {
                let (prev, curr) = (theta[i - 1], theta[i]);
                if prev * curr < 0.0 {
                    let fraction = prev / (prev - curr);
                    crossings.push(t_eval[i - 1] + fraction * (t_eval[i] - t_eval[i - 1]));
                }
            }
            assert!(
                crossings.len() >= 7,
                "need >= 7 crossings (6 consecutive half-periods), got {}",
                crossings.len(),
            );
            let half_periods: Vec<f64> = crossings.windows(2).map(|w| w[1] - w[0]).collect();
            let mean_half_period = half_periods.iter().sum::<f64>() / half_periods.len() as f64;
            let w_est = PI / mean_half_period;
            let rel_err = (w_est - w_ref).abs() / w_ref;
            assert!(
                rel_err <= 1.0e-3,
                "libration frequency w_est = {w_est} rad/s vs w_ref = {w_ref} rad/s: \
                 relative error {rel_err:e} > 1e-3",
            );
        }

        #[test]
        fn torque_diagnostics_report_gravity_gradient_term_along_trajectory() {
            let props = mass_properties();
            let torques = build_torque_models(
                &[TorqueModelConfig::GravityGradient {
                    mu_km3_s2: MU_EARTH_KM3_S2,
                }],
                &props,
                None,
            )
            .expect("torque models should build");
            // Directly constructed (same configuration prepare_dynamics
            // produces) so the concrete TorqueDiagnosticsProvider surface is
            // available without downcasting.
            let model = RigidBodyDynamics::attitude_only(
                &props,
                rigid_layout(false),
                torques,
                circular_kepler(),
                None,
                None,
            )
            .expect("attitude-only model should build");

            let theta0 = 0.5_f64.to_radians();
            let y0 = libration_initial_state(theta0);
            // Shortened libration arc (identical dynamics to the key test).
            let t_eval = time_grid(200, 10.0); // 0..=2000 s
            let run = integrate(
                &model,
                &y0,
                &t_eval,
                IntegratorMethod::Dop853,
                1.0e-11,
                1.0e-12,
            );

            let diagnostics = collect_torque_diagnostics(
                &model,
                &run.times,
                &run.states_flat,
                7,
                run.times.len(),
            )
            .expect("torque diagnostics should collect");
            assert_eq!(
                diagnostics.term_ids(),
                &["torque.gravity_gradient.0".to_string()],
            );
            assert_eq!(diagnostics.sample_times().len(), run.times.len());
            assert!(
                diagnostics
                    .values_flat()
                    .iter()
                    .all(|value| value.is_finite()),
                "every torque diagnostics sample must be finite",
            );

            // The t = 0 sample matches a direct GravityGradientTorque
            // evaluation within 1e-12 relative.
            let direct = GravityGradientTorque::new(MU_EARTH_KM3_S2, props.inertia_b_kg_m2())
                .expect("direct torque model should build");
            let snapshot = BodyAttitudeSnapshot {
                position_i_km: [A_KM, 0.0, 0.0],
                velocity_i_km_s: [0.0, (MU_EARTH_KM3_S2 / A_KM).sqrt(), 0.0],
                q_bi: quat_normalize([y0[0], y0[1], y0[2], y0[3]]).expect("q0 should normalize"),
                omega_b_rad_s: [y0[4], y0[5], y0[6]],
            };
            let mut step = PerturbationStepContext::default();
            let expected = direct
                .torque_b_nm(0.0, &snapshot, &mut step)
                .expect("direct torque should evaluate")
                .torque_b_nm;
            assert!(
                expected.iter().any(|&component| component != 0.0),
                "test geometry must produce a nonzero torque",
            );
            for (k, &reference) in expected.iter().enumerate() {
                let actual = diagnostics.values_flat()[k];
                let err = (actual - reference).abs();
                assert!(
                    err <= 1.0e-12 * reference.abs().max(1.0e-30),
                    "t = 0 torque component {k}: actual {actual:e} vs \
                     direct {reference:e} (err {err:e})",
                );
            }
        }

        fn rigid_request_validation_err(
            model: ModelSpec,
            environment: Option<ResolvedEnvironment>,
            perturbations: Vec<PerturbationConfig>,
            maneuver_forces: Vec<ManeuverForceSpec>,
            state_layout: StateLayout,
            spec: RigidBodySpec,
        ) -> LeibnizError {
            let inertial_axes =
                matches!(&model, ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. })
                    .then_some(crate::environment::frames::InertialAxes::J2000);
            let request = DynamicsRequest::new(
                model,
                environment.map(|e| Arc::new(e) as Arc<dyn EnvironmentQuery>),
                perturbations,
                maneuver_forces,
                state_layout,
                inertial_axes,
            )
            .with_rigid_body(spec);
            match Validatable::validate(request) {
                Ok(_) => panic!("rigid-body request must fail validation"),
                Err(err) => err,
            }
        }

        #[test]
        fn rigid_body_request_validation_rejects_unsupported_combinations() {
            // Request state layout disagrees with the spec layout (both named).
            let err = rigid_request_validation_err(
                two_body_spec(),
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::RigidBody(rigid_layout(false)),
                coupled_spec(),
            );
            assert!(
                err.to_string().contains("state_layout")
                    && err.to_string().contains("coupled: true")
                    && err.to_string().contains("coupled: false"),
                "unexpected error: {err}",
            );

            // Non-RigidBody request state layout.
            let err = rigid_request_validation_err(
                two_body_spec(),
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::Translational6,
                coupled_spec(),
            );
            assert!(
                err.to_string().contains("Translational6"),
                "unexpected error: {err}",
            );

            // Maneuver forces alongside a rigid body (M1).
            let err = rigid_request_validation_err(
                two_body_spec(),
                None,
                Vec::new(),
                vec![ManeuverForceSpec::Thrust(ThrustForceConfig {
                    propulsion: propulsion_system(10.0, 2000.0, 200.0),
                    throttles: vec![1.0],
                    guidance: Arc::new(
                        FixedGuidance::new([0.0, 1.0, 0.0], 1.0)
                            .expect("fixed guidance should build"),
                    ),
                    reference_mass_kg: 100.0,
                })],
                StateLayout::RigidBody(rigid_layout(true)),
                coupled_spec(),
            );
            assert!(
                err.to_string().contains("maneuver_forces"),
                "unexpected error: {err}",
            );

            // Perturbations on the attitude-only path.
            let err = rigid_request_validation_err(
                two_body_spec(),
                Some(earth_environment_with_provider(
                    ResolvedDynamicsData::TwoBody {
                        mu: grav(MU_EARTH_KM3_S2),
                    },
                )),
                vec![zonal_perturbation()],
                Vec::new(),
                StateLayout::RigidBody(rigid_layout(false)),
                attitude_only_spec(Vec::new()),
            );
            assert!(
                err.to_string().contains("perturbations")
                    && err.to_string().contains("attitude-only"),
                "unexpected error: {err}",
            );

            // Rotating/nondimensional model family under a coupled rigid body.
            let err = rigid_request_validation_err(
                ModelSpec::Cr3bp {
                    mu: ratio(0.0121505856),
                    scaling: None,
                },
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::RigidBody(rigid_layout(true)),
                coupled_spec(),
            );
            assert!(err.to_string().contains("cr3bp"), "unexpected error: {err}",);
        }
    }
}
