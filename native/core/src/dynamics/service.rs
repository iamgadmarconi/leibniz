use crate::errors::{LeibnizError, LeibnizResult};
use crate::observability::run_observed;
use tracing::{debug, info_span};

use super::PropagationDynamics;
use super::catalog::ModelSpec;
use super::cr3bp;
use super::n_body;
use super::perturbations::{build_many, compose_dynamics};
use super::providers::ProviderRuntimeSet;
use super::request::DynamicsRequest;
use super::two_body;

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
        match spec {
            ModelSpec::TwoBody { mu } => {
                if !mu.is_finite() || *mu <= 0.0 {
                    return Err(LeibnizError::ValueError(
                        "mu must be finite and positive".into(),
                    ));
                }
                Ok(Box::new(two_body::TwoBody::new(*mu)))
            }
            ModelSpec::Cr3bp { mu, scaling } => {
                if !mu.is_finite() || *mu <= 0.0 || *mu >= 1.0 {
                    return Err(LeibnizError::ValueError(
                        "mu must be in the open interval (0, 1)".into(),
                    ));
                }
                let scaling = scaling.map(super::Cr3bpScaling::validate).transpose()?;
                Ok(Box::new(cr3bp::Cr3bp::new(*mu, scaling)))
            }
            ModelSpec::NBody {
                mus,
                positions,
                sample_times,
            } => Ok(Box::new(n_body::NBody::new(
                mus.clone(),
                positions.clone(),
                sample_times.clone(),
            )?)),
        }
    }
}
