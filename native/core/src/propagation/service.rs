use crate::dynamics::PropagationDynamics;
use crate::dynamics::cache::CacheStats;
use crate::dynamics::perturbations::AccelDiagnostics;
use crate::dynamics::perturbations::egm_service::egm_cache_snapshot;
use crate::dynamics::providers::{ProviderCacheStats, ProviderRuntimeSet};
use crate::dynamics::{DynamicsRequest, DynamicsService};
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegrationResult};
use crate::observability::run_observed;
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
        run_observed(
            info_span!(
                "propagation.run",
                model_dim,
                t_eval_len = request.t_eval.len(),
                perturbation_count = request.perturbations.len(),
                vector_provider_count = request.providers.vector_count(),
                has_rotation_provider = request.providers.has_rotation(),
                accel_diagnostics = request.diagnostics.return_accel_diagnostics,
            ),
            "propagation.run",
            || -> LeibnizResult<PropagationResponse> {
                let mut prepared = Self::prepare(request)?;
                let result = Self::run_integration(&mut prepared)?;
                let accel_diagnostics = collect_requested_accel_diagnostics(
                    prepared.diagnostics,
                    &result,
                    prepared.model.as_ref(),
                );
                let provider_cache_stats = prepared.providers.cache_stats();
                let egm_cache_stats = egm_cache_snapshot().stats;
                Ok(PropagationResponse {
                    result,
                    accel_diagnostics,
                    provider_cache_stats,
                    egm_cache_stats,
                })
            },
            |elapsed_ms, response| {
                let provider_cache_hits = [
                    response.provider_cache_stats.sun,
                    response.provider_cache_stats.central_body,
                    response.provider_cache_stats.rotation,
                ]
                .into_iter()
                .flatten()
                .map(|stats| stats.hits)
                .sum::<usize>();
                debug!(
                    elapsed_ms,
                    accepted_steps = response.result.accepted_steps,
                    rejected_steps = response.result.rejected_steps,
                    event_hit = response.result.event_hit,
                    provider_cache_hits,
                    egm_cache_hits = response.egm_cache_stats.hits,
                    "propagation completed"
                );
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
        let (model, providers) = match model {
            super::request::PropagationModel::Spec(model_spec) => {
                let prepared = DynamicsService::prepare(DynamicsRequest::new(
                    model_spec,
                    providers,
                    perturbations,
                ))?;
                (prepared.model, prepared.providers)
            }
            super::request::PropagationModel::Custom(model) => {
                (model, ProviderRuntimeSet::default())
            }
        };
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

#[cfg(test)]
mod tests {
    use super::PropagationService;
    use crate::dynamics::HamiltonianModel;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};
    use crate::polynomial::algebra::C64;
    use crate::polynomial::{IndexTables, PolynomialSystem, ops};
    use crate::propagation::diagnostics::DiagnosticsOptions;
    use crate::propagation::events::EventOptions;
    use crate::propagation::request::{PropagationModel, PropagationRequest};

    fn harmonic_oscillator_model() -> HamiltonianModel {
        HamiltonianModel::from_polynomial_system(harmonic_oscillator_system())
    }

    fn harmonic_oscillator_system() -> PolynomialSystem {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        PolynomialSystem::from_poly(&h, &tables, 1e-12).expect("model should build")
    }

    fn integrator_config() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 4,
            rtol: 1e-10,
            atol: 1e-10,
            max_step: 0.1,
            min_step: 1e-12,
            max_steps: 1000,
        }
    }

    fn final_q0_p0(response: &super::PropagationResponse) -> (f64, f64) {
        let tail = &response.result.states_flat[response.result.states_flat.len() - 6..];
        (tail[0], tail[3])
    }

    #[test]
    fn runs_custom_hamiltonian_model_through_propagation_service() {
        let request = PropagationRequest {
            model: PropagationModel::Custom(Box::new(harmonic_oscillator_model())),
            y0: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            t_eval: vec![0.0, 0.1],
            integrator: integrator_config(),
            perturbations: Vec::new(),
            providers: crate::dynamics::providers::ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
        };

        let response = PropagationService::run(request)
            .expect("custom Hamiltonian propagation should succeed");
        let (q0, p0) = final_q0_p0(&response);

        assert!((q0 - 0.9950041652780258).abs() < 1e-6);
        assert!((p0 + 0.09983341664682815).abs() < 1e-6);
        assert_eq!(response.result.dim, 6);
    }

    #[test]
    fn spec_hamiltonian_path_matches_custom_path() {
        let system = harmonic_oscillator_system();
        let custom_response = PropagationService::run(PropagationRequest {
            model: PropagationModel::Custom(Box::new(HamiltonianModel::from_polynomial_system(
                system.clone(),
            ))),
            y0: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            t_eval: vec![0.0, 0.1],
            integrator: integrator_config(),
            perturbations: Vec::new(),
            providers: crate::dynamics::providers::ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
        })
        .expect("custom Hamiltonian propagation should succeed");

        let spec_request = PropagationRequest::from_hamiltonian_inputs(
            system.jac_h,
            system.clmo,
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![0.0, 0.1],
            integrator_config(),
            Vec::new(),
            crate::dynamics::providers::ProviderBundleSpec::default(),
            crate::propagation::request::NativeEventConfig::from_parts(
                None,
                0,
                0.0,
                EventOptions::default(),
            ),
            DiagnosticsOptions::default(),
        )
        .expect("descriptor-backed Hamiltonian request should build");
        let spec_response = PropagationService::run(spec_request)
            .expect("spec Hamiltonian propagation should succeed");

        let (custom_q0, custom_p0) = final_q0_p0(&custom_response);
        let (spec_q0, spec_p0) = final_q0_p0(&spec_response);
        assert!((custom_q0 - spec_q0).abs() < 1e-12);
        assert!((custom_p0 - spec_p0).abs() < 1e-12);
    }
}
