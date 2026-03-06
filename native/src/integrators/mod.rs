use pyo3::PyResult;

pub mod dop853;
pub mod fixed;
pub mod rk45;
pub mod symplectic;

pub type RhsCallback<'a> = dyn FnMut(f64, &[f64], &mut [f64]) -> PyResult<()> + 'a;
pub type EventCallback<'a> = dyn FnMut(f64, &[f64]) -> PyResult<f64> + 'a;

#[derive(Debug, Clone)]
pub struct IntegrationResult {
    pub dim: usize,
    pub times: Vec<f64>,
    pub states_flat: Vec<f64>,
    pub derivatives_flat: Vec<f64>,
    pub internal_times: Vec<f64>,
    pub internal_states_flat: Vec<f64>,
    pub accepted_steps: usize,
    pub rejected_steps: usize,
    pub event_hit: bool,
    pub event_time: Option<f64>,
    pub event_state: Option<Vec<f64>>,
}
