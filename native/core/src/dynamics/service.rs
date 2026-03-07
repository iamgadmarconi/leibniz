use crate::errors::LeibnizResult;
use crate::observability::run_observed;
use tracing::{debug, info_span};

use super::PropagationDynamics;
use super::catalog::{ModelFactory, ModelSpec};
use super::perturbations::{build_many, compose_dynamics};
use super::providers::ProviderRuntimeSet;
use super::request::DynamicsRequest;

pub struct DynamicsService;

pub struct PreparedDynamics {
    pub model: Box<dyn PropagationDynamics>,
    pub providers: ProviderRuntimeSet,
}

impl DynamicsService {
    pub fn prepare(request: DynamicsRequest) -> LeibnizResult<PreparedDynamics> {
        let model_id = request.model.id().as_str();
        run_observed(
            info_span!(
                "dynamics.prepare",
                model_id,
                provider_count = request.providers.len(),
                perturbation_count = request.perturbations.len(),
            ),
            "dynamics.prepare",
            || {
                request.validate()?;
                let providers = ProviderRuntimeSet::from_bundle(&request.providers)?;
                let base = Self::build_model(&request.model)?;
                let perturbations = build_many(&request.perturbations, &providers)?;
                let model = compose_dynamics(base, perturbations)?;
                Ok(PreparedDynamics { model, providers })
            },
            |elapsed_ms, prepared| {
                debug!(
                    elapsed_ms,
                    prepared_provider_count = prepared.providers.cache_registry().snapshots().len(),
                    model_dim = prepared.model.dim(),
                    "dynamics prepared"
                );
            },
        )
    }

    pub fn build_model(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        ModelFactory::build(spec)
    }
}
