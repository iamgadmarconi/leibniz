use crate::dynamics::PropagationDynamics;
use crate::dynamics::cache::CacheStats;
use crate::dynamics::perturbations::egm_loader::egm_cache_stats;
use crate::dynamics::perturbations::registry;
use crate::dynamics::perturbations::{AccelDiagnostics, PerturbationConfig, compose_dynamics};
use crate::dynamics::providers::{ProviderCacheStats, ProviderRuntimeSet};
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegrationResult};
use crate::observability::run_timed;
use tracing::{debug, info_span};

use super::diagnostics::collect_requested_accel_diagnostics;
use super::request::PropagationRequest;

pub struct PropagationResponse {
    pub result: IntegrationResult,
    pub accel_diagnostics: Option<AccelDiagnostics>,
    pub provider_cache_stats: ProviderCacheStats,
    pub egm_cache_stats: CacheStats,
}

pub struct PropagationService;

impl PropagationService {
    pub fn run(request: PropagationRequest) -> LeibnizResult<PropagationResponse> {
        let model_dim = request.model.expected_dim();
        run_timed(
            info_span!(
                "propagation.run",
                model_dim,
                t_eval_len = request.t_eval.len(),
                perturbation_count = request.perturbations.len(),
                vector_provider_count = request.providers.vector_count(),
                has_rotation_provider = request.providers.has_rotation(),
                accel_diagnostics = request.diagnostics.return_accel_diagnostics,
            ),
            || -> LeibnizResult<PropagationResponse> {
                let mut prepared = Self::prepare(request)?;
                let result = Self::run_integration(&mut prepared)?;
                let accel_diagnostics = collect_requested_accel_diagnostics(
                    prepared.diagnostics,
                    &result,
                    prepared.model.as_ref(),
                );
                let provider_cache_stats = prepared.providers.cache_stats();
                Ok(PropagationResponse {
                    result,
                    accel_diagnostics,
                    provider_cache_stats,
                    egm_cache_stats: egm_cache_stats(),
                })
            },
            |elapsed_ms, outcome| {
                if let Ok(response) = outcome {
                    debug!(
                        elapsed_ms,
                        accepted_steps = response.result.accepted_steps,
                        rejected_steps = response.result.rejected_steps,
                        event_hit = response.result.event_hit,
                        sun_cache_hits = response
                            .provider_cache_stats
                            .sun
                            .map(|stats| stats.hits)
                            .unwrap_or(0),
                        central_body_cache_hits = response
                            .provider_cache_stats
                            .central_body
                            .map(|stats| stats.hits)
                            .unwrap_or(0),
                        rotation_cache_hits = response
                            .provider_cache_stats
                            .rotation
                            .map(|stats| stats.hits)
                            .unwrap_or(0),
                        egm_cache_hits = response.egm_cache_stats.hits,
                        "propagation completed"
                    );
                }
            },
        )
    }

    pub fn prepare(request: PropagationRequest) -> LeibnizResult<PreparedPropagation> {
        PreparedPropagation::from_request(request)
    }

    fn run_integration(prepared: &mut PreparedPropagation) -> LeibnizResult<IntegrationResult> {
        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
        integrators::dispatch(
            prepared.integrator,
            &mut rhs_cb,
            &prepared.y0,
            &prepared.t_eval,
            prepared.diagnostics.return_accel_diagnostics,
            prepared.event.as_mut(),
            prepared.event_options.direction,
            prepared.event_options.terminal,
            prepared.event_options.xtol,
            prepared.event_options.gtol,
        )
    }

    fn compose_model(
        base: Box<dyn PropagationDynamics>,
        providers: &ProviderRuntimeSet,
        perturbations: &[PerturbationConfig],
    ) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        if perturbations.is_empty() {
            return Ok(base);
        }

        let perturbations = perturbations
            .iter()
            .cloned()
            .map(|config| registry::build(config, providers))
            .collect::<LeibnizResult<Vec<_>>>()?;
        compose_dynamics(base, perturbations)
    }
}

pub struct PreparedPropagation {
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: crate::integrators::IntegratorConfig,
    event: Option<crate::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    model: Box<dyn PropagationDynamics>,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    providers: ProviderRuntimeSet,
}

impl PreparedPropagation {
    fn from_request(request: PropagationRequest) -> LeibnizResult<Self> {
        request.validate()?;
        let event = request.build_event_fn()?;
        let super::request::PropagationRequest {
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event: _,
            event_options,
            diagnostics,
        } = request;
        let providers = providers.build_runtime()?;
        let model = PropagationService::compose_model(model.build()?, &providers, &perturbations)?;
        Ok(Self {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            model,
            diagnostics,
            providers,
        })
    }
}
