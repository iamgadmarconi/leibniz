use native_core::dynamics::propagation::{
    DiagnosticsOptions as CoreDiagnosticsOptions, EventOptions, NativeEventConfig,
    OutputSampling as CoreOutputSampling, PropagationOptions as CorePropagationOptions,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::types::dynamics::integrator::Integrator;

// ---------------------------------------------------------------------------
// DiagnosticsConfig
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct DiagnosticsConfig {
    pub(crate) enabled: bool,
    pub(crate) return_torque_diagnostics: bool,
    pub(crate) max_points: usize,
}

#[pymethods]
impl DiagnosticsConfig {
    #[new]
    #[pyo3(signature = (enabled = false, max_points = 4000, return_torque_diagnostics = false))]
    pub(crate) fn new(enabled: bool, max_points: usize, return_torque_diagnostics: bool) -> Self {
        Self {
            enabled,
            return_torque_diagnostics,
            max_points,
        }
    }

    #[getter]
    pub(crate) fn enabled(&self) -> bool {
        self.enabled
    }

    #[getter]
    pub(crate) fn max_points(&self) -> usize {
        self.max_points
    }

    #[getter]
    pub(crate) fn return_torque_diagnostics(&self) -> bool {
        self.return_torque_diagnostics
    }

    fn __repr__(&self) -> String {
        format!(
            "DiagnosticsConfig(enabled={}, return_torque_diagnostics={}, max_points={})",
            self.enabled, self.return_torque_diagnostics, self.max_points
        )
    }
}

impl DiagnosticsConfig {
    pub(crate) fn to_options(&self) -> CoreDiagnosticsOptions {
        CoreDiagnosticsOptions {
            return_accel_diagnostics: self.enabled,
            return_torque_diagnostics: self.return_torque_diagnostics,
            max_points: self.max_points,
        }
    }
}

// ---------------------------------------------------------------------------
// PyPropagationOptions
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PyPropagationOptions {
    pub(crate) t_eval: Vec<f64>,
    pub(crate) integrator: Integrator,
    pub(crate) diagnostics: DiagnosticsConfig,
    pub(crate) event_type: Option<String>,
    pub(crate) event_component: usize,
    pub(crate) event_value: f64,
    pub(crate) direction: i32,
    pub(crate) terminal: bool,
    pub(crate) xtol: f64,
    pub(crate) gtol: f64,
    pub(crate) output_sampling: CoreOutputSampling,
}

fn parse_output_sampling(value: &str) -> PyResult<CoreOutputSampling> {
    match value.trim().to_ascii_lowercase().as_str() {
        "requested_grid" => Ok(CoreOutputSampling::RequestedGrid),
        "runtime_accepted_steps" => Ok(CoreOutputSampling::RuntimeAcceptedSteps),
        other => Err(PyValueError::new_err(format!(
            "output_sampling must be 'requested_grid' or 'runtime_accepted_steps', got '{other}'"
        ))),
    }
}

#[pymethods]
impl PyPropagationOptions {
    #[new]
    #[pyo3(signature = (
        t_eval,
        integrator = None,
        diagnostics = None,
        event_type = None,
        event_component = 0,
        event_value = 0.0,
        direction = 0,
        terminal = true,
        xtol = 1e-12,
        gtol = 1e-12,
        output_sampling = "requested_grid",
    ))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    pub(crate) fn new(
        t_eval: Vec<f64>,
        integrator: Option<Integrator>,
        diagnostics: Option<DiagnosticsConfig>,
        event_type: Option<String>,
        event_component: usize,
        event_value: f64,
        direction: i32,
        terminal: bool,
        xtol: f64,
        gtol: f64,
        output_sampling: &str,
    ) -> PyResult<Self> {
        Ok(Self {
            t_eval,
            integrator: integrator.unwrap_or_else(|| Integrator {
                config: native_core::dynamics::integrators::IntegratorConfig::default(),
            }),
            diagnostics: diagnostics.unwrap_or_else(|| DiagnosticsConfig::new(false, 4000, false)),
            event_type,
            event_component,
            event_value,
            direction,
            terminal,
            xtol,
            gtol,
            output_sampling: parse_output_sampling(output_sampling)?,
        })
    }

    #[getter]
    fn output_sampling(&self) -> &'static str {
        match self.output_sampling {
            CoreOutputSampling::RequestedGrid => "requested_grid",
            CoreOutputSampling::RuntimeAcceptedSteps => "runtime_accepted_steps",
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "PyPropagationOptions(t_eval_len={}, event_type={:?})",
            self.t_eval.len(),
            self.event_type
        )
    }
}

impl PyPropagationOptions {
    pub(crate) fn to_core(&self) -> PyResult<CorePropagationOptions> {
        CorePropagationOptions::new(
            self.t_eval.clone(),
            self.integrator.config,
            NativeEventConfig::from_parts(
                self.event_type.as_deref(),
                self.event_component,
                self.event_value,
                EventOptions {
                    direction: self.direction,
                    terminal: self.terminal,
                    xtol: self.xtol,
                    gtol: self.gtol,
                },
            ),
            self.diagnostics.to_options(),
        )
        .map(|options| options.with_output_sampling(self.output_sampling))
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn output_sampling_transport_preserves_both_versioned_values() {
        for (value, expected) in [
            ("requested_grid", CoreOutputSampling::RequestedGrid),
            (
                "runtime_accepted_steps",
                CoreOutputSampling::RuntimeAcceptedSteps,
            ),
        ] {
            assert_eq!(
                parse_output_sampling(value).expect("value should parse"),
                expected
            );
        }
    }

    #[test]
    fn output_sampling_transport_rejects_unknown_values() {
        Python::initialize();
        let error = parse_output_sampling("adaptive_magic")
            .expect_err("unknown output sampling must fail closed");
        assert!(error.to_string().contains("output_sampling must be"));
    }

    #[test]
    fn torque_diagnostic_request_is_independent_from_acceleration_request() {
        let options = DiagnosticsConfig::new(false, 17, true).to_options();

        assert!(!options.return_accel_diagnostics);
        assert!(options.return_torque_diagnostics);
        assert_eq!(options.max_points, 17);
    }

    #[test]
    fn omitted_integrator_uses_strict_public_defaults() {
        let options = PyPropagationOptions::new(
            vec![0.0, 1.0],
            None,
            None,
            None,
            0,
            0.0,
            0,
            true,
            1.0e-12,
            1.0e-12,
            "requested_grid",
        )
        .expect("default propagation options should construct");

        assert_eq!(options.integrator.config.rtol, 1.0e-12);
        assert_eq!(options.integrator.config.atol, 1.0e-12);
        assert_eq!(options.integrator.config.min_step, 1.0e-15);
        assert_eq!(options.integrator.config.max_steps, 10_000_000);
    }
}
