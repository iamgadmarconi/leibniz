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

/// Validate dynamics-specific invariants (e.g. CR3BP mass-ratio present).
pub(crate) fn validate_dynamics(
    env: &ResolvedEnvironment,
) -> LeibnizResult<()> {
    use super::resolution::ResolvedDynamicsData;
    match env.dynamics() {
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
