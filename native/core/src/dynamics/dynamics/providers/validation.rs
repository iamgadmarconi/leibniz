use super::resolution::{
    EnvironmentResolutionRequirements, ResolvedDynamicsData, ResolvedEnvironment,
    ResolvedPerturbationSpec,
};
use crate::{
    mission::scenario::{BodyId, DynamicsSpec, ScenarioSpec},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Validate that every body in body_order has resolved metadata and a provider.
pub(crate) fn validate_body_order(
    _scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for body_id in env.body_order() {
        env.validate_addressable_body(body_id, "prepared environment body_order entry")?;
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
                env.validate_addressable_body(body_id, "scenario body")?;
            }
            DynamicsSpec::Cr3bp { .. } => {
                env.validate_resolved_body_metadata(body_id, "scenario body")?;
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
    for body_id in requirements.vector_bodies() {
        env.validate_addressable_body(body_id, "environment resolution body")?;
    }

    for body_id in requirements.rotation_bodies() {
        env.validate_addressable_body(body_id, "environment rotation body")?;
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
        ResolvedDynamicsData::Cr3bp { mass_ratio, .. } => {
            if !mass_ratio.is_finite() || *mass_ratio <= 0.0 || *mass_ratio >= 1.0 {
                return Err(LeibnizError::validation(format!(
                    "CR3BP mass-ratio must be in (0, 1), got {mass_ratio}"
                )));
            }
            Ok(())
        }
        ResolvedDynamicsData::TwoBody { mu } => {
            if !mu.is_finite() || *mu <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "two-body mu must be positive and finite, got {mu}"
                )));
            }
            Ok(())
        }
        ResolvedDynamicsData::NBody(data) => {
            if !data.central_mu.is_finite() || data.central_mu <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "N-body central_mu must be positive and finite, got {}",
                    data.central_mu
                )));
            }
            Ok(())
        }
        ResolvedDynamicsData::None => Ok(()),
    }
}

/// Validate that all perturbation bodies have necessary providers.
pub(crate) fn validate_perturbations(
    perturbations: &[ResolvedPerturbationSpec],
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for perturbation in perturbations {
        match perturbation {
            ResolvedPerturbationSpec::Gravity(spec) => {
                env.validate_addressable_body(spec.body_id(), "gravity perturbation body")?;
            }
            ResolvedPerturbationSpec::Drag(spec) => {
                env.validate_addressable_body(spec.body_id(), "drag perturbation body")?;
                if env.rotation_provider(spec.body_id()).is_none() {
                    return Err(LeibnizError::validation(format!(
                        "drag perturbation body '{}' is missing a resolved rotation provider",
                        spec.body_id().as_str()
                    )));
                }
            }
            ResolvedPerturbationSpec::Srp(spec) => {
                env.validate_addressable_body(spec.body_id(), "srp occulting body")?;
                let sun = BodyId::new("sun").expect("static body ids should always be valid");
                env.validate_addressable_body(&sun, "srp sun body")?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::scenario::BodyId,
    };

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    fn two_body_scenario() -> ScenarioSpec {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id")),
            vec![BodyId::new("earth").expect("body id")],
            vec![],
        )
        .expect("test scenario")
        .into_inner()
    }

    #[test]
    fn validate_body_order_accepts_resolved_body_order() {
        let scenario = two_body_scenario();
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
            Some(earth_body()),
            vec![],
            None,
            None,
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
            Some(BodyId::new("earth").expect("body id")),
            vec![
                BodyId::new("earth").expect("body id"),
                BodyId::new("moon").expect("body id"),
            ],
            vec![],
        )
        .expect("test scenario")
        .into_inner();
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
            Some(earth_body()),
            vec![],
            None,
            None,
            None,
        );

        let err = validate_scenario_bodies(&scenario, &env).expect_err("missing moon should fail");
        assert!(err.to_string().contains("scenario body 'moon'"));
    }

    #[test]
    fn validate_requirements_rejects_missing_rotation_provider() {
        let earth = BodyId::new("earth").expect("body id");
        let requirements = EnvironmentResolutionRequirements::default().with_rotation_body(&earth);
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
            Some(earth_body()),
            vec![],
            None,
            None,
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
    fn validate_dynamics_rejects_invalid_cr3bp_mass_ratio() {
        let dynamics = ResolvedDynamicsData::Cr3bp {
            mass_ratio: -0.1,
            scaling: None,
        };
        let scenario = two_body_scenario();
        assert!(validate_dynamics(&dynamics, &scenario).is_err());
    }

    #[test]
    fn validate_dynamics_accepts_valid_two_body() {
        let dynamics = ResolvedDynamicsData::TwoBody { mu: 398600.4418 };
        let scenario = two_body_scenario();
        assert!(validate_dynamics(&dynamics, &scenario).is_ok());
    }

    #[test]
    fn validate_dynamics_rejects_zero_mu() {
        let dynamics = ResolvedDynamicsData::TwoBody { mu: 0.0 };
        let scenario = two_body_scenario();
        assert!(validate_dynamics(&dynamics, &scenario).is_err());
    }

    #[test]
    fn validate_dynamics_passes_none_variant() {
        let dynamics = ResolvedDynamicsData::None;
        let scenario = two_body_scenario();
        assert!(validate_dynamics(&dynamics, &scenario).is_ok());
    }

    #[test]
    fn validate_perturbations_accepts_empty_list() {
        let perturbations: &[ResolvedPerturbationSpec] = &[];
        let env = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
            None,
            vec![],
            None,
            None,
            None,
        );
        assert!(validate_perturbations(perturbations, &env).is_ok());
    }
}
