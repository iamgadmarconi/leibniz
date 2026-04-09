use super::{
    ManeuverForceSpec, PropagationDynamics,
    catalog::{ModelFactory, ModelSpec},
    perturbations::{build_many, compose_dynamics},
    providers::ResolvedEnvironment,
    request::DynamicsRequest,
};
use crate::{
    errors::LeibnizResult, jit::JitSystem, observability::run_observed, validation::Validated,
};

pub struct DynamicsBuilder;

pub(crate) struct PreparedDynamics {
    pub model: Box<dyn PropagationDynamics>,
    pub environment: ResolvedEnvironment,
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
            } = validated.into_inner();
            let base = Self::build_model(&model)?;
            let perturbations = build_many(&perturbations, &environment)?;
            let model = compose_dynamics(base, perturbations)?;
            // Future finite-thrust commands lower into maneuver force contributors
            // here so they share the same runtime force path as drag and SRP.
            let model = Self::compose_maneuver_forces(model, maneuver_forces)?;
            Ok(PreparedDynamics { model, environment })
        })
    }

    fn compose_maneuver_forces(
        model: Box<dyn PropagationDynamics>,
        maneuver_forces: Vec<ManeuverForceSpec>,
    ) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        let _ = maneuver_forces;
        Ok(model)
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
            Cr3bpScaling, DynamicsRequest, ModelSpec, NBodyEphemerisData, PropagationDynamics,
            context::StateFrame,
            perturbations::PerturbationConfig,
            providers::{ResolvedDynamicsData, ResolvedEnvironment},
        },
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
            body_mu: GravParam::new(398600.4418),
            body_radius: BodyRadiusKm::new(6378.137),
            j_coeffs: vec![1.08262668e-3],
            pole_ra: AngleDeg::new(0.0),
            pole_dec: AngleDeg::new(90.0),
        }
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
                sun_body_index: None,
                central_body_index: Some(0),
            }),
            Some(earth_body()),
            Vec::new(),
            None,
            None,
            None,
        )
    }

    fn prepare(
        model: ModelSpec,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
    ) -> super::PreparedDynamics {
        let validated = Validatable::validate(DynamicsRequest::new(
            model,
            environment,
            perturbations,
            Vec::new(),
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
        );
        let prepared = prepare(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ResolvedEnvironment::unresolved(),
            vec![zonal_perturbation()],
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
                },
                None,
                Vec::new(),
                None,
                None,
                None,
            ),
            Vec::new(),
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
        );
        let prepared = prepare(
            ModelSpec::Cr3bp {
                mu: GravParam::new(0.0121505856),
                scaling: Some(Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            ResolvedEnvironment::unresolved(),
            vec![zonal_perturbation()],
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
        let prepared = prepare(nbody_model_spec(), nbody_environment(), Vec::new());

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
        );
        let prepared = prepare(
            nbody_model_spec(),
            ResolvedEnvironment::unresolved(),
            vec![zonal_perturbation()],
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
        );

        let dy = rhs(prepared.model.as_ref(), 0.0, &[1.0, 0.0, 0.0, 1.0]);

        assert_eq!(prepared.model.dim(), 4);
        assert_eq!(dy, vec![0.0, 1.0, -1.0, -0.0]);
        assert!(matches!(
            prepared.environment.dynamics(),
            ResolvedDynamicsData::None
        ));
    }
}
