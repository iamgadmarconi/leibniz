use super::{
    resolution::{
        EnvironmentResolutionRequirements, ResolvedDynamicsData, ResolvedEnvironment,
        ResolvedPerturbationSpec, ResolvedProviderWorld, SPICE_PROVIDER_SAMPLES,
        rotation_sample_count,
    },
    world::ProviderWorldSpec,
};
use crate::{
    dynamics::dynamics::{perturbations::config::PerturbationConfig, providers::ProviderQuery},
    mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec, ScenarioWorkBudget},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) fn validate_provider_world_work(spec: &ProviderWorldSpec) -> LeibnizResult<usize> {
    let requirements = spec.requirements();
    ScenarioWorkBudget.validate_declaration(requirements.metadata_bodies().len(), 0, 0)?;

    if !requirements.vector_bodies().is_empty() && spec.central_body_id().is_none() {
        return Err(LeibnizError::validation(
            "provider world vector requirements need a central body",
        ));
    }

    let needs_epoch = !requirements.rotation_bodies().is_empty()
        || requirements
            .vector_bodies()
            .iter()
            .any(|body_id| Some(body_id) != spec.central_body_id());
    if needs_epoch && spec.epoch_et().is_none() {
        return Err(LeibnizError::validation(
            "provider world epoch_et is required for non-central vectors or rotations",
        ));
    }

    let rotation_samples = if requirements.rotation_bodies().is_empty() {
        0
    } else {
        let first_time = spec.sample_grid().first().copied().unwrap_or(0.0);
        let last_time = spec.sample_grid().last().copied().unwrap_or(first_time);
        rotation_sample_count(first_time, last_time)?
    };
    ScenarioWorkBudget.validate_body_sample_work([
        (
            requirements.vector_bodies().len(),
            SPICE_PROVIDER_SAMPLES,
            1,
        ),
        (requirements.rotation_bodies().len(), rotation_samples, 1),
    ])
}

pub(super) fn validate_complete_provider_world(
    spec: &ProviderWorldSpec,
    env: &ResolvedProviderWorld,
) -> LeibnizResult<()> {
    for body_id in spec.requirements().metadata_bodies() {
        validate_resolved_body_metadata(env, body_id, "provider world metadata body")?;
    }
    for body_id in spec.requirements().vector_bodies() {
        validate_addressable_body(env, body_id, "provider world vector body")?;
    }
    for body_id in spec.requirements().rotation_bodies() {
        validate_resolved_body_metadata(env, body_id, "provider world rotation body")?;
        if env.rotation_provider(body_id).is_none() {
            return Err(LeibnizError::validation(format!(
                "provider world rotation body '{}' is missing a resolved rotation provider",
                body_id.as_str()
            )));
        }
    }
    Ok(())
}

fn validate_resolved_body_metadata<E>(
    env: &E,
    body_id: &BodyRegistryKey,
    label: &str,
) -> LeibnizResult<()>
where
    E: super::ProviderWorldQuery + ?Sized,
{
    if env.resolved_body(body_id).is_none() {
        return Err(LeibnizError::validation(format!(
            "{label} '{}' is missing resolved body metadata",
            body_id.as_str()
        )));
    }
    Ok(())
}

fn validate_addressable_body<E>(
    env: &E,
    body_id: &BodyRegistryKey,
    label: &str,
) -> LeibnizResult<()>
where
    E: super::ProviderWorldQuery + ?Sized,
{
    validate_resolved_body_metadata(env, body_id, label)?;
    if env.body_provider(body_id).is_none() {
        return Err(LeibnizError::validation(format!(
            "{label} '{}' is missing a resolved ephemeris provider",
            body_id.as_str()
        )));
    }
    Ok(())
}

/// Validate that every body in body_order has resolved metadata and a provider.
pub(crate) fn validate_body_order(
    _scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for body_id in env.body_order() {
        validate_addressable_body(env, body_id, "prepared environment body_order entry")?;
    }
    Ok(())
}

/// Validate that every scenario body has the appropriate resolved data for the dynamics type.
pub(crate) fn validate_scenario_bodies(
    scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for body_id in scenario.body_ids() {
        match scenario.dynamics() {
            DynamicsSpec::TwoBody | DynamicsSpec::NBody => {
                validate_addressable_body(env, body_id, "scenario body")?;
            }
            DynamicsSpec::Cr3bp { .. } => {
                validate_resolved_body_metadata(env, body_id, "scenario body")?;
            }
            DynamicsSpec::Hamiltonian { .. } => {}
        }
    }
    Ok(())
}

/// Validate that all resolution requirements (vector/rotation bodies) are met.
pub(crate) fn validate_requirements(
    requirements: &EnvironmentResolutionRequirements,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for body_id in requirements.metadata_bodies() {
        validate_resolved_body_metadata(env, body_id, "environment metadata body")?;
    }
    for body_id in requirements.vector_bodies() {
        validate_addressable_body(env, body_id, "environment resolution body")?;
    }

    for body_id in requirements.rotation_bodies() {
        validate_resolved_body_metadata(env, body_id, "environment rotation body")?;
        if env.rotation_provider(body_id).is_none() {
            return Err(LeibnizError::validation(format!(
                "environment rotation body '{}' is missing a resolved rotation provider",
                body_id.as_str()
            )));
        }
    }
    Ok(())
}

/// Validate dynamics-specific invariants (e.g. CR3BP mass-ratio present).
pub(crate) fn validate_dynamics(
    dynamics: &ResolvedDynamicsData,
    _scenario: &ScenarioSpec,
) -> LeibnizResult<()> {
    match dynamics {
        ResolvedDynamicsData::Cr3bp { .. } | ResolvedDynamicsData::TwoBody { .. } => Ok(()),
        ResolvedDynamicsData::NBody(data) => {
            if !data.central_mu.is_finite() || data.central_mu <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "N-body central_mu must be positive and finite, got {}",
                    data.central_mu
                )));
            }
            data.validate_reference_frame()
        }
        ResolvedDynamicsData::Hamiltonian { .. } => Ok(()),
    }
}

/// Compose the scenario-time validation steps for a resolved environment.
pub(crate) fn validate_complete_for_scenario(
    scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
    requirements: &EnvironmentResolutionRequirements,
) -> LeibnizResult<()> {
    validate_body_order(scenario, env)?;
    validate_scenario_bodies(scenario, env)?;
    validate_requirements(requirements, env)?;
    validate_perturbations(env.resolved_perturbation_specs(), env)?;
    validate_dynamics(env.dynamics(), scenario)?;
    Ok(())
}

/// Validate that requested perturbation configs have the provider facet data they need.
pub(crate) fn validate_requested_perturbations<Q>(
    env: &Q,
    configs: &[PerturbationConfig],
) -> LeibnizResult<()>
where
    Q: ProviderQuery + ?Sized,
{
    for config in configs {
        match config {
            PerturbationConfig::Srp { .. } if env.sun_provider().is_none() => {
                return Err(LeibnizError::validation(
                    "perturbations require a resolved sun provider",
                ));
            }
            PerturbationConfig::ZonalHarmonics { body, .. }
            | PerturbationConfig::Drag { body, .. }
            | PerturbationConfig::SphericalHarmonics { body, .. }
                if env.body_provider(body).is_none() =>
            {
                return Err(LeibnizError::validation(format!(
                    "perturbations require a resolved provider for body '{}'",
                    body.as_str()
                )));
            }
            PerturbationConfig::ZonalHarmonics { body, .. }
            | PerturbationConfig::Drag { body, .. }
            | PerturbationConfig::SphericalHarmonics { body, .. }
                if env.rotation_provider(body).is_none() =>
            {
                return Err(LeibnizError::validation(format!(
                    "perturbation for body '{}' requires a resolved \
                     scenario-to-body-fixed rotation provider",
                    body.as_str()
                )));
            }
            PerturbationConfig::Srp { occulting_body, .. }
                if env.body_provider(occulting_body).is_none() =>
            {
                return Err(LeibnizError::validation(format!(
                    "perturbations require a resolved provider for occulting body '{}'",
                    occulting_body.as_str()
                )));
            }
            _ => {}
        }
    }
    Ok(())
}

/// Validate that all perturbation bodies have necessary providers.
pub(crate) fn validate_perturbations(
    perturbations: &[ResolvedPerturbationSpec],
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for perturbation in perturbations {
        match perturbation {
            ResolvedPerturbationSpec::Gravity(spec) => {
                validate_addressable_body(env, spec.body_id(), "gravity perturbation body")?;
                if env.rotation_provider(spec.body_id()).is_none() {
                    return Err(LeibnizError::validation(format!(
                        "gravity perturbation body '{}' is missing a resolved \
                         scenario-to-body-fixed rotation provider",
                        spec.body_id().as_str()
                    )));
                }
            }
            ResolvedPerturbationSpec::Drag(spec) => {
                validate_addressable_body(env, spec.body_id(), "drag perturbation body")?;
                if env.rotation_provider(spec.body_id()).is_none() {
                    return Err(LeibnizError::validation(format!(
                        "drag perturbation body '{}' is missing a resolved rotation provider",
                        spec.body_id().as_str()
                    )));
                }
            }
            ResolvedPerturbationSpec::Srp(spec) => {
                validate_addressable_body(env, spec.body_id(), "srp occulting body")?;
                let sun =
                    BodyRegistryKey::new("sun").expect("static body ids should always be valid");
                validate_addressable_body(env, &sun, "srp sun body")?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::dynamics::{
            perturbations::{
                config::PerturbationConfig, ephemeris::EphemerisProvider,
                rotation::RotationProvider, srp::EclipseModel,
            },
            providers::ProviderRequirements,
        },
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::scenario::BodyRegistryKey,
        runtime::units::{AreaM2, BodyRadiusKm, Cr3bpMassRatio, GravitationalParameterKm3S2},
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    fn zero_provider() -> crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider {
        crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            Arc::<[f64]>::from(vec![0.0, 60.0]),
        )
        .expect("test provider should build")
    }

    struct MockProviderEnv {
        earth: Arc<EphemerisProvider>,
        sun: Option<Arc<EphemerisProvider>>,
    }

    impl ProviderQuery for MockProviderEnv {
        fn body_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>> {
            if id.as_str() == "earth" {
                Some(&self.earth)
            } else {
                None
            }
        }

        fn rotation_provider(&self, _id: &BodyRegistryKey) -> Option<&Arc<RotationProvider>> {
            None
        }

        fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            self.sun.as_ref()
        }

        fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            Some(&self.earth)
        }
    }

    fn srp_config() -> PerturbationConfig {
        PerturbationConfig::Srp {
            occulting_body: BodyRegistryKey::new("earth").expect("body id"),
            cr: 1.2,
            area_m2: AreaM2::new(12.0),
            occulting_body_radius_km: BodyRadiusKm::new(6378.137),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Cylindrical,
        }
    }

    fn zonal_config() -> PerturbationConfig {
        PerturbationConfig::ZonalHarmonics {
            body: BodyRegistryKey::new("earth").expect("body id"),
            body_mu: grav(398600.4418),
            body_radius: BodyRadiusKm::new(6378.137),
            j_coeffs: vec![1.08262668e-3],
            pole_unit_inertial: Some([0.0, 0.0, 1.0]),
        }
    }

    fn two_body_scenario() -> ScenarioSpec {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id")),
            vec![BodyRegistryKey::new("earth").expect("body id")],
            vec![],
        )
        .expect("test scenario")
        .into_inner()
    }

    #[test]
    fn validate_body_order_accepts_resolved_body_order() {
        let scenario = two_body_scenario();
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_body()),
            vec![],
            None,
            Some(Arc::new(zero_provider())),
            None,
        );

        assert!(validate_body_order(&scenario, &env).is_ok());
    }

    #[test]
    fn validate_scenario_bodies_rejects_missing_scenario_body() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id")),
            vec![
                BodyRegistryKey::new("earth").expect("body id"),
                BodyRegistryKey::new("moon").expect("body id"),
            ],
            vec![],
        )
        .expect("test scenario")
        .into_inner();
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_body()),
            vec![],
            None,
            Some(Arc::new(zero_provider())),
            None,
        );

        let err = validate_scenario_bodies(&scenario, &env).expect_err("missing moon should fail");
        assert!(err.to_string().contains("scenario body 'moon'"));
    }

    #[test]
    fn validate_requirements_rejects_missing_rotation_provider() {
        let earth = BodyRegistryKey::new("earth").expect("body id");
        let requirements = EnvironmentResolutionRequirements::default().with_rotation_body(&earth);
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_body()),
            vec![],
            None,
            Some(Arc::new(zero_provider())),
            None,
        );

        let err = validate_requirements(&requirements, &env)
            .expect_err("missing rotation provider should fail");
        assert!(
            err.to_string()
                .contains("missing a resolved rotation provider")
        );
    }

    #[test]
    fn resolved_dynamics_cannot_represent_invalid_cr3bp_mass_ratio() {
        assert!(Cr3bpMassRatio::new(-0.1).is_err());
    }

    #[test]
    fn validate_dynamics_accepts_valid_two_body() {
        let scenario = two_body_scenario();
        let dynamics = ResolvedDynamicsData::TwoBody {
            mu: grav(398600.4418),
        };
        assert!(validate_dynamics(&dynamics, &scenario).is_ok());
    }

    #[test]
    fn resolved_dynamics_cannot_represent_zero_gravitational_parameter() {
        assert!(GravitationalParameterKm3S2::new(0.0).is_err());
    }

    #[test]
    fn validate_dynamics_accepts_valid_hamiltonian() {
        let scenario = two_body_scenario();
        let dynamics = ResolvedDynamicsData::Hamiltonian {
            jac_h: Vec::new(),
            clmo: Vec::new(),
        };
        assert!(validate_dynamics(&dynamics, &scenario).is_ok());
    }

    #[test]
    fn validate_perturbations_accepts_empty_list() {
        let perturbations: &[ResolvedPerturbationSpec] = &[];
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            None,
            vec![],
            None,
            None,
            None,
        );
        assert!(validate_perturbations(perturbations, &env).is_ok());
    }

    #[test]
    fn validate_requested_perturbations_rejects_missing_sun_provider() {
        let env = MockProviderEnv {
            earth: Arc::new(zero_provider()),
            sun: None,
        };

        let err = validate_requested_perturbations(&env, &[srp_config()])
            .expect_err("missing sun provider should fail");
        assert!(err.to_string().contains("resolved sun provider"));
    }

    #[test]
    fn validate_requested_perturbations_accepts_empty_list() {
        let env = MockProviderEnv {
            earth: Arc::new(zero_provider()),
            sun: Some(Arc::new(zero_provider())),
        };

        assert!(validate_requested_perturbations(&env, &[]).is_ok());
    }

    #[test]
    fn provider_free_long_span_does_not_consume_rotation_sampling_budget() {
        let span = 1.0e12;
        let spec = ProviderWorldSpec::from_scenario(
            &two_body_scenario(),
            Arc::from([0.0, span]),
            ProviderRequirements::default(),
        )
        .expect("provider-free world should accept a sparse long-span grid");

        let work = validate_provider_world_work(&spec)
            .expect("empty requirements must not derive a rotation grid");

        assert_eq!(work, 0);
    }

    #[test]
    fn validate_requested_zonal_gravity_rejects_missing_rotation_provider() {
        let env = MockProviderEnv {
            earth: Arc::new(zero_provider()),
            sun: None,
        };

        let error = validate_requested_perturbations(&env, &[zonal_config()])
            .expect_err("resolved zonal gravity requires the body-fixed rotation authority");

        assert!(
            error
                .to_string()
                .contains("scenario-to-body-fixed rotation provider")
        );
    }

    #[test]
    fn validate_dynamics_rejects_nbody_zero_central_mu() {
        let scenario = two_body_scenario();
        let dynamics = ResolvedDynamicsData::NBody(crate::dynamics::dynamics::NBodyEphemerisData {
            reference_frame: crate::environment::frames::Frame::body_j2000("earth"),
            central_mu: 0.0,
            third_body_mus: vec![],
            third_body_positions_flat: [].into_iter().collect(),
            third_body_velocities_flat: [].into_iter().collect(),
            sample_times_rel: [0.0, 60.0].into_iter().collect(),
            n_third_bodies: 0,
            all_positions_flat: vec![],
            all_velocities_flat: vec![],
            all_n_bodies: 1,
            body_ids: vec!["earth".into()],
            body_radii: vec![6378.137],
            soi_radii: vec![Some(924645.0)],
            sun_body_index: None,
            central_body_index: Some(0),
        });
        assert!(validate_dynamics(&dynamics, &scenario).is_err());
    }

    #[test]
    fn validate_dynamics_accepts_valid_nbody() {
        let scenario = two_body_scenario();
        let dynamics = ResolvedDynamicsData::NBody(crate::dynamics::dynamics::NBodyEphemerisData {
            reference_frame: crate::environment::frames::Frame::body_j2000("earth"),
            central_mu: 398600.4418,
            third_body_mus: vec![4902.800066],
            third_body_positions_flat: vec![0.0; 6].into_iter().collect(),
            third_body_velocities_flat: vec![0.0; 6].into_iter().collect(),
            sample_times_rel: [0.0, 60.0].into_iter().collect(),
            n_third_bodies: 1,
            all_positions_flat: vec![0.0; 12],
            all_velocities_flat: vec![0.0; 12],
            all_n_bodies: 2,
            body_ids: vec!["earth".into(), "moon".into()],
            body_radii: vec![6378.137, 1737.4],
            soi_radii: vec![Some(924645.0), Some(66100.0)],
            sun_body_index: None,
            central_body_index: Some(0),
        });
        assert!(validate_dynamics(&dynamics, &scenario).is_ok());
    }

    #[test]
    fn resolved_dynamics_cannot_represent_cr3bp_mass_ratio_one() {
        assert!(Cr3bpMassRatio::new(1.0).is_err());
    }

    #[test]
    fn validate_complete_for_scenario_passes_valid_environment() {
        let scenario = two_body_scenario();
        let requirements = EnvironmentResolutionRequirements::default();
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            },
            Some(earth_body()),
            vec![],
            None,
            Some(Arc::new(zero_provider())),
            None,
        );
        assert!(validate_complete_for_scenario(&scenario, &env, &requirements).is_ok());
    }

    #[test]
    fn construction_time_validators_stay_bound_to_resolved_environment() {
        let source = include_str!("validation.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("fn validate_body_order("),
            "validation module should expose a concrete body-order validator"
        );
        assert!(
            production_surface.contains("env: &ResolvedEnvironment"),
            "construction-time validators should run on the concrete resolved environment"
        );
        assert!(
            !production_surface.contains("fn validate_body_order<E>("),
            "body-order validation should not widen to generic query facets"
        );
        assert!(
            !production_surface.contains("fn validate_requirements<E>("),
            "requirement validation should stay on the concrete resolved environment"
        );
    }

    #[test]
    fn validate_dynamics_signature_accepts_scenario() {
        let source = include_str!("validation.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("fn validate_dynamics("),
            "validation module should expose a validate_dynamics function"
        );
        assert!(
            production_surface.contains("_scenario: &ScenarioSpec"),
            "validate_dynamics should accept a scenario parameter"
        );
    }
}
