use super::resolution::{
    EnvironmentResolutionRequirements, ResolvedEnvironment, ResolvedPerturbationSpec,
};
use crate::{
    mission::scenario::{BodyId, DynamicsSpec, ScenarioSpec},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Validate that every body in body_order has resolved metadata and a provider.
pub(crate) fn validate_body_order(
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

/// Validate that all perturbation bodies have necessary providers.
pub(crate) fn validate_perturbation_bodies(
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    for perturbation in env.resolved_perturbation_specs() {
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
