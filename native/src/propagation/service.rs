use std::time::Instant;

use crate::dynamics::PropagationDynamics;
use crate::dynamics::perturbations::factory::{self, PerturbationProviders};
use crate::dynamics::perturbations::{AccelDiagnostics, compose_dynamics};
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegrationResult};
use tracing::{debug, info_span};

use super::diagnostics::collect_requested_accel_diagnostics;
use super::request::PropagationRequest;

pub struct PropagationResponse {
    pub result: IntegrationResult,
    pub accel_diagnostics: Option<AccelDiagnostics>,
}

pub struct PropagationService;

impl PropagationService {
    pub fn run(request: PropagationRequest) -> LeibnizResult<PropagationResponse> {
        let started = Instant::now();
        let model_dim = request.model.expected_dim();
        let span = info_span!(
            "propagation.run",
            model_dim,
            t_eval_len = request.t_eval.len(),
            perturbation_count = request.perturbations.len(),
            vector_provider_count = request.providers.vectors.len(),
            has_rotation_provider = request.providers.rotation.is_some(),
            accel_diagnostics = request.diagnostics.return_accel_diagnostics,
        );
        let _guard = span.enter();
        let mut prepared = Self::prepare(request)?;
        let result = Self::run_integration(&mut prepared)?;
        let accel_diagnostics =
            collect_requested_accel_diagnostics(prepared.diagnostics, &result, prepared.model.as_ref());

        debug!(
            elapsed_ms = started.elapsed().as_millis() as u64,
            accepted_steps = result.accepted_steps,
            rejected_steps = result.rejected_steps,
            event_hit = result.event_hit,
            "propagation completed"
        );

        Ok(PropagationResponse {
            result,
            accel_diagnostics,
        })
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
        providers: PerturbationProviders,
        perturbations: &[factory::PerturbationConfig],
    ) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        if perturbations.is_empty() {
            return Ok(base);
        }

        let perturbations = perturbations
            .iter()
            .cloned()
            .map(|config| factory::build(config, &providers))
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
        let providers = providers.materialize()?;
        let model = PropagationService::compose_model(model.build()?, providers, &perturbations)?;
        Ok(Self {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            model,
            diagnostics,
        })
    }
}
