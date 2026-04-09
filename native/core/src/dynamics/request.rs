use std::sync::Arc;

use super::{
    catalog::ModelSpec, hamiltonian, n_body, perturbations::PerturbationConfig,
    providers::ResolvedEnvironment,
};
use crate::{
    errors::LeibnizResult,
    validation::{Validatable, Validated},
};

pub(crate) struct DynamicsRequest {
    pub model: ModelSpec,
    pub environment: ResolvedEnvironment,
    pub perturbations: Vec<PerturbationConfig>,
}

impl DynamicsRequest {
    pub(crate) fn new(
        model: ModelSpec,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
    ) -> Self {
        Self {
            model,
            environment,
            perturbations,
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
