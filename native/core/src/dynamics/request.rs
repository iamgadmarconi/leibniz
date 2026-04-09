use std::{collections::HashMap, sync::Arc};

use super::{
    catalog::{ModelFactory, ModelId, ModelSpec},
    hamiltonian, n_body,
    perturbations::PerturbationConfig,
    providers::ResolvedEnvironment,
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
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

    pub(crate) fn from_scalar_params(
        model_id: &str,
        params: &HashMap<String, f64>,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            parse_model_spec(model_id, params)?,
            environment,
            perturbations,
        ))
    }

    pub(crate) fn from_n_body_inputs(
        central_mu: f64,
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            build_n_body_model_spec(central_mu, mus, positions, sample_times)?,
            environment,
            perturbations,
        ))
    }

    pub(crate) fn from_hamiltonian_inputs(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
        environment: ResolvedEnvironment,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            build_hamiltonian_model_spec(jac_h, clmo)?,
            environment,
            perturbations,
        ))
    }

    pub(crate) fn validate(&self) -> LeibnizResult<()> {
        self.environment
            .validate_perturbations(&self.perturbations)?;
        Ok(())
    }
}

impl Validatable for DynamicsRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.environment
            .validate_perturbations(&self.perturbations)?;
        Ok(Validated::new(self))
    }
}

pub fn parse_model_spec(model_id: &str, params: &HashMap<String, f64>) -> LeibnizResult<ModelSpec> {
    let model_id = ModelId::parse(model_id)
        .ok_or_else(|| LeibnizError::model_config(format!("unknown model id: '{model_id}'")))?;
    (ModelFactory::descriptor(model_id).parse_scalar_params)(params)
}

pub fn build_n_body_model_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    n_body::build_spec(central_mu, mus, positions, sample_times)
}

pub fn build_hamiltonian_model_spec(
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
) -> LeibnizResult<ModelSpec> {
    hamiltonian::build_spec(jac_h, clmo)
}
