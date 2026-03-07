use std::collections::HashMap;
use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};

use super::catalog::{ModelId, ModelSpec};
use super::context::Cr3bpScaling;
use super::perturbations::{PerturbationConfig, required_providers};
use super::providers::ProviderBundleSpec;

pub struct DynamicsRequest {
    pub model: ModelSpec,
    pub providers: ProviderBundleSpec,
    pub perturbations: Vec<PerturbationConfig>,
}

impl DynamicsRequest {
    pub fn new(
        model: ModelSpec,
        providers: ProviderBundleSpec,
        perturbations: Vec<PerturbationConfig>,
    ) -> Self {
        Self {
            model,
            providers,
            perturbations,
        }
    }

    pub fn from_scalar_params(
        model_id: &str,
        params: &HashMap<String, f64>,
        providers: ProviderBundleSpec,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            parse_model_spec(model_id, params)?,
            providers,
            perturbations,
        ))
    }

    pub fn from_n_body_inputs(
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
        providers: ProviderBundleSpec,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            build_n_body_model_spec(mus, positions, sample_times)?,
            providers,
            perturbations,
        ))
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.providers.validate()?;
        for key in required_providers(&self.perturbations) {
            if !self.providers.contains(key) {
                return Err(LeibnizError::validation(format!(
                    "perturbations require '{}' provider",
                    key.as_str()
                )));
            }
        }
        Ok(())
    }
}

pub fn parse_model_spec(model_id: &str, params: &HashMap<String, f64>) -> LeibnizResult<ModelSpec> {
    match ModelId::parse(model_id) {
        Some(ModelId::TwoBody) => {
            let mu = *params
                .get("mu")
                .ok_or_else(|| LeibnizError::model_config("missing required parameter 'mu'"))?;
            Ok(ModelSpec::TwoBody { mu })
        }
        Some(ModelId::Cr3bp) => {
            let mu = *params
                .get("mu")
                .ok_or_else(|| LeibnizError::model_config("missing required parameter 'mu'"))?;
            let scaling = match (params.get("l_star"), params.get("t_star")) {
                (Some(&l_star), Some(&t_star)) => Some(Cr3bpScaling { l_star, t_star }.validate()?),
                (None, None) => None,
                _ => {
                    return Err(LeibnizError::model_config(
                        "cr3bp scaling requires both 'l_star' and 't_star' when provided",
                    ));
                }
            };
            Ok(ModelSpec::Cr3bp { mu, scaling })
        }
        Some(ModelId::NBody) => Err(LeibnizError::model_config(
            "n_body requires sampled ephemeris arrays and must be constructed from typed inputs",
        )),
        None => Err(LeibnizError::model_config(format!(
            "unknown model id: '{model_id}'"
        ))),
    }
}

pub fn build_n_body_model_spec(
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    if mus.is_empty() {
        return Err(LeibnizError::model_config(
            "n_body requires at least one body mass parameter",
        ));
    }
    if sample_times.is_empty() {
        return Err(LeibnizError::model_config(
            "n_body sample_times must be non-empty",
        ));
    }
    let expected_len = mus.len() * sample_times.len() * 3;
    if positions.len() != expected_len {
        return Err(LeibnizError::model_config(format!(
            "n_body positions length ({}) != n_bodies * n_samples * 3 ({expected_len})",
            positions.len()
        )));
    }
    Ok(ModelSpec::NBody {
        mus,
        positions,
        sample_times,
    })
}
