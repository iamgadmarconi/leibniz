use super::{DiagnosticsOptions, NativeEventConfig, request::validate_t_eval};
use crate::{errors::LeibnizResult, integrators::IntegratorConfig};

#[derive(Debug, Clone)]
pub struct PropagationOptions {
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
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
        };
        options.validate()?;
        Ok(options)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_t_eval(&self.t_eval)?;
        self.event.options.validate()?;
        self.diagnostics.validate()?;
        Ok(())
    }
}
