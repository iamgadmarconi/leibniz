use std::sync::Arc;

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
    pub t_eval: Arc<[f64]>,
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
            t_eval: Arc::from(t_eval),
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
        self.integrator.validate()?;
        self.event.options.validate()?;
        self.diagnostics.validate()?;
        Ok(())
    }

    /// Share the validated requested-output grid without copying its samples.
    pub(crate) fn shared_t_eval(&self) -> Arc<[f64]> {
        Arc::clone(&self.t_eval)
    }

    /// Mutably borrow the requested-output grid using copy-on-write isolation.
    ///
    /// Request normalization is the only production path that mutates a grid;
    /// a grid already shared with another request remains unchanged.
    pub(crate) fn t_eval_mut(&mut self) -> &mut [f64] {
        Arc::make_mut(&mut self.t_eval)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::dynamics::{integrators::IntegratorMethod, propagation::EventOptions};

    fn options() -> PropagationOptions {
        PropagationOptions::new(
            vec![0.0, 1.0, 2.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 8,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 1.0,
                min_step: 1.0e-6,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should validate")
    }

    #[test]
    fn cloned_options_share_grid_until_mutation_then_isolate_with_cow() {
        let mut changed = options();
        let original = changed.clone();
        assert!(Arc::ptr_eq(&changed.t_eval, &original.t_eval));

        changed.t_eval_mut()[1] = 1.5;

        assert!(!Arc::ptr_eq(&changed.t_eval, &original.t_eval));
        assert_eq!(original.t_eval.as_ref(), &[0.0, 1.0, 2.0]);
        assert_eq!(changed.t_eval.as_ref(), &[0.0, 1.5, 2.0]);
    }
}
