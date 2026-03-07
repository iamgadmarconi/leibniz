use std::sync::Arc;

use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::providers::ProviderBundleSpec;
use crate::dynamics::{ModelSpec, PropagationDynamics};
use crate::errors::LeibnizResult;
use crate::integrators::IntegratorConfig;

use super::{
    DiagnosticsOptions, NativeEventConfig, PropagationRequest, build_request_from_custom_model,
    build_request_from_model_spec, build_request_from_nbody,
};

pub enum PropagationCommand {
    Native(NativePropagationCommand),
    Jit(JitPropagationCommand),
    NBody(NBodyPropagationCommand),
}

impl PropagationCommand {
    pub fn into_request(self) -> LeibnizResult<PropagationRequest> {
        match self {
            Self::Native(command) => command.into_request(),
            Self::Jit(command) => command.into_request(),
            Self::NBody(command) => command.into_request(),
        }
    }
}

pub struct NativePropagationCommand {
    pub model_spec: ModelSpec,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub providers: ProviderBundleSpec,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
}

impl NativePropagationCommand {
    pub fn into_request(self) -> LeibnizResult<PropagationRequest> {
        build_request_from_model_spec(
            self.model_spec,
            self.y0,
            self.t_eval,
            self.integrator,
            self.perturbations,
            self.providers,
            self.event,
            self.diagnostics,
        )
    }
}

pub struct JitPropagationCommand {
    pub model: Box<dyn PropagationDynamics>,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: NativeEventConfig,
}

impl JitPropagationCommand {
    pub fn into_request(self) -> LeibnizResult<PropagationRequest> {
        build_request_from_custom_model(self.model, self.y0, self.t_eval, self.integrator, self.event)
    }
}

pub struct NBodyPropagationCommand {
    pub mus: Vec<f64>,
    pub positions: Arc<[f64]>,
    pub sample_times: Arc<[f64]>,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub providers: ProviderBundleSpec,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
}

impl NBodyPropagationCommand {
    pub fn into_request(self) -> LeibnizResult<PropagationRequest> {
        build_request_from_nbody(
            self.mus,
            self.positions,
            self.sample_times,
            self.y0,
            self.t_eval,
            self.integrator,
            self.perturbations,
            self.providers,
            self.event,
            self.diagnostics,
        )
    }
}
