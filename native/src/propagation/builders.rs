use std::sync::Arc;

use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::{ModelSpec, PropagationDynamics};
use crate::errors::LeibnizResult;
use crate::integrators::IntegratorConfig;

use super::{
    DiagnosticsOptions, EventOptions, PropagationRequest, PropagationRequestBuilder, ProviderBundleSpec,
};

pub const MAX_NBODY_SAMPLE_POINTS: usize = super::providers::MAX_PROVIDER_SAMPLE_POINTS;

#[derive(Debug, Clone)]
pub struct NativeEventConfig {
    pub event_type: Option<String>,
    pub event_component: usize,
    pub event_value: f64,
    pub options: EventOptions,
}

impl NativeEventConfig {
    pub fn from_parts(
        event_type: Option<&str>,
        event_component: usize,
        event_value: f64,
        options: EventOptions,
    ) -> Self {
        Self {
            event_type: event_type.map(str::to_string),
            event_component,
            event_value,
            options,
        }
    }
}

fn finalize_request(
    builder: PropagationRequestBuilder,
    event: NativeEventConfig,
    diagnostics: DiagnosticsOptions,
) -> LeibnizResult<PropagationRequest> {
    builder
        .with_native_event_config(
            event.event_type.as_deref(),
            event.event_component,
            event.event_value,
            event.options,
        )?
        .with_diagnostics(diagnostics)
        .build()
}

pub fn build_request_from_model_spec(
    model_spec: ModelSpec,
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: IntegratorConfig,
    perturbations: Vec<PerturbationConfig>,
    providers: ProviderBundleSpec,
    event: NativeEventConfig,
    diagnostics: DiagnosticsOptions,
) -> LeibnizResult<PropagationRequest> {
    finalize_request(
        PropagationRequestBuilder::from_model_spec(model_spec, y0, t_eval, integrator)
            .with_perturbations(perturbations)
            .with_providers(providers),
        event,
        diagnostics,
    )
}

pub fn build_request_from_custom_model(
    model: Box<dyn PropagationDynamics>,
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: IntegratorConfig,
    event: NativeEventConfig,
) -> LeibnizResult<PropagationRequest> {
    finalize_request(
        PropagationRequestBuilder::from_custom_model(model, y0, t_eval, integrator),
        event,
        DiagnosticsOptions::default(),
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_request_from_nbody(
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: IntegratorConfig,
    perturbations: Vec<PerturbationConfig>,
    mut providers: ProviderBundleSpec,
    event: NativeEventConfig,
    diagnostics: DiagnosticsOptions,
) -> LeibnizResult<PropagationRequest> {
    if sample_times.len() > MAX_NBODY_SAMPLE_POINTS {
        return Err(crate::errors::LeibnizError::validation(format!(
            "n-body sample_times length ({}) exceeds the supported limit of {}",
            sample_times.len(),
            MAX_NBODY_SAMPLE_POINTS
        )));
    }
    let model_spec = ModelSpec::from_n_body_inputs(mus, positions, sample_times)?;
    finalize_request(
        PropagationRequestBuilder::from_model_spec(model_spec, y0, t_eval, integrator)
            .with_perturbations(perturbations)
            .with_providers(std::mem::take(&mut providers)),
        event,
        diagnostics,
    )
}
