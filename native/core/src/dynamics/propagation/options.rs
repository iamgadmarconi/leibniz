use super::{DiagnosticsOptions, NativeEventConfig, request::validate_t_eval};
use crate::{dynamics::integrators::IntegratorConfig, runtime::errors::LeibnizResult};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OutputSampling {
    #[default]
    RequestedGrid,
    RuntimeAcceptedSteps,
}

#[derive(Debug, Clone)]
pub struct PropagationOptions {
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
    pub output_sampling: OutputSampling,
}

impl PropagationOptions {
    pub fn new(
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        let options = Self {
            t_eval,
            integrator,
            event,
            diagnostics,
            output_sampling: OutputSampling::RequestedGrid,
        };
        options.validate()?;
        Ok(options)
    }

    pub fn with_output_sampling(mut self, output_sampling: OutputSampling) -> Self {
        self.output_sampling = output_sampling;
        self
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_t_eval(&self.t_eval)?;
        self.event.options.validate()?;
        self.diagnostics.validate()?;
        Ok(())
    }
}
