use native_core::dynamics::propagation::{
    DiagnosticsOptions as CoreDiagnosticsOptions, EventOptions, NativeEventConfig,
    PropagationOptions as CorePropagationOptions,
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
    pub(crate) max_points: usize,
}

#[pymethods]
impl DiagnosticsConfig {
    #[new]
    #[pyo3(signature = (enabled = false, max_points = 4000))]
    pub(crate) fn new(enabled: bool, max_points: usize) -> Self {
        Self {
            enabled,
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

    fn __repr__(&self) -> String {
        format!(
            "DiagnosticsConfig(enabled={}, max_points={})",
            self.enabled, self.max_points
        )
    }
}

impl DiagnosticsConfig {
    pub(crate) fn to_options(&self) -> CoreDiagnosticsOptions {
        CoreDiagnosticsOptions {
            return_accel_diagnostics: self.enabled,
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
    ))]
    #[expect(clippy::too_many_arguments)]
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
    ) -> PyResult<Self> {
        Ok(Self {
            t_eval,
            integrator: integrator.unwrap_or_else(|| Integrator {
                config: native_core::dynamics::integrators::IntegratorConfig::from_method_str(
                    "dop853", 4, 1e-9, 1e-9, 1e300, 1e-12, 1_000_000,
                )
                .expect("default integrator config should always be valid"),
            }),
            diagnostics: diagnostics.unwrap_or_else(|| DiagnosticsConfig::new(false, 4000)),
            event_type,
            event_component,
            event_value,
            direction,
            terminal,
            xtol,
            gtol,
        })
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
    pub(crate) fn to_core_options(&self) -> PyResult<CorePropagationOptions> {
        CorePropagationOptions::new(
            self.t_eval.clone(),
            self.integrator.config.clone(),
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
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}
