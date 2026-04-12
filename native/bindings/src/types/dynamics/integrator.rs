use native_core::dynamics::integrators::{IntegratorConfig, IntegratorMethod};
use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntegrationMethod {
    Fixed = 0,
    RK4 = 1,
    RK45 = 2,
    RK78 = 3,
    DOP853 = 4,
}

#[pymethods]
impl IntegrationMethod {
    #[staticmethod]
    fn from_str(s: &str) -> PyResult<Self> {
        match s.to_ascii_lowercase().as_str() {
            "fixed" => Ok(Self::Fixed),
            "rk4" => Ok(Self::RK4),
            "rk45" => Ok(Self::RK45),
            "rk78" => Ok(Self::RK78),
            "dop853" => Ok(Self::DOP853),
            _ => Err(PyValueError::new_err(format!(
                "unknown integration method '{s}'"
            ))),
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Integrator {
    pub(crate) config: IntegratorConfig,
}

#[pymethods]
impl Integrator {
    #[new]
    #[pyo3(signature = (method="dop853", rtol=1e-9, atol=1e-9, max_step=1e300, min_step=1e-12, max_steps=1_000_000, order=4))]
    fn new(
        method: &str,
        rtol: f64,
        atol: f64,
        max_step: f64,
        min_step: f64,
        max_steps: usize,
        order: u8,
    ) -> PyResult<Self> {
        let config = IntegratorConfig::from_method_str(
            method, order, rtol, atol, max_step, min_step, max_steps,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Self { config })
    }

    #[getter]
    fn method(&self) -> &str {
        match self.config.method {
            IntegratorMethod::Fixed => "fixed",
            IntegratorMethod::Rk4 => "rk4",
            IntegratorMethod::Rk6 => "rk6",
            IntegratorMethod::Rk8 => "rk8",
            IntegratorMethod::Rk45 => "rk45",
            IntegratorMethod::Dop853 => "dop853",
        }
    }

    #[getter]
    fn rtol(&self) -> f64 {
        self.config.rtol
    }
    #[getter]
    fn atol(&self) -> f64 {
        self.config.atol
    }
    #[getter]
    fn max_step(&self) -> f64 {
        self.config.max_step
    }
    #[getter]
    fn min_step(&self) -> f64 {
        self.config.min_step
    }
    #[getter]
    fn max_steps(&self) -> usize {
        self.config.max_steps
    }
    #[getter]
    fn order(&self) -> u8 {
        self.config.order
    }

    fn __repr__(&self) -> String {
        format!(
            "Integrator(method='{}', rtol={}, atol={})",
            self.method(),
            self.config.rtol,
            self.config.atol
        )
    }
}
