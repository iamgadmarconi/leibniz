use std::sync::Arc;

use super::{
    catalog::ModelSpec, hamiltonian, n_body, perturbations::PerturbationConfig,
    providers::ResolvedEnvironment,
};
use crate::{
    errors::LeibnizResult,
    validation::{Validatable, Validated},
};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManeuverForceSpec {
    Placeholder,
}

pub(crate) struct DynamicsRequest {
    pub model: ModelSpec,
    pub environment: ResolvedEnvironment,
    pub perturbations: Vec<PerturbationConfig>,
    pub maneuver_forces: Vec<ManeuverForceSpec>,
}

impl DynamicsRequest {
    pub(crate) fn new(
        model: ModelSpec,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
    ) -> Self {
        Self {
            model,
            environment,
            perturbations,
            maneuver_forces,
        }
    }
}

impl Validatable for DynamicsRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.environment
            .validate_perturbations(&self.perturbations)?;
        Ok(Validated::new(self))
    }
}

pub(crate) fn build_n_body_model_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    n_body::build_spec(central_mu, mus, positions, sample_times)
}

pub(crate) fn build_hamiltonian_model_spec(
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
) -> LeibnizResult<ModelSpec> {
    hamiltonian::build_spec(jac_h, clmo)
}

#[cfg(test)]
mod tests {
    use super::DynamicsRequest;
    use crate::{
        bodies::{BodyRegistry, CelestialBody},
        dynamics::{
            DynamicsBuilder, ModelSpec,
            providers::{ResolvedDynamicsData, ResolvedEnvironment},
        },
        units::GravParam,
        validation::Validatable,
    };

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    #[test]
    fn empty_maneuver_forces_validate_and_prepare_successfully() {
        let validated = Validatable::validate(DynamicsRequest::new(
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
        ))
        .expect("dynamics request should validate");

        let prepared =
            DynamicsBuilder::prepare(validated).expect("dynamics request should prepare");

        assert_eq!(prepared.model.dim(), 6);
    }
}
