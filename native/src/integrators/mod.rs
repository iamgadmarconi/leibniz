use pyo3::PyResult;

mod coefficients;
pub mod dop853;
pub mod fixed;
pub mod rk45;
pub mod symplectic;

pub type RhsCallback<'a> = dyn FnMut(f64, &[f64], &mut [f64]) -> PyResult<()> + 'a;

pub enum EventFn<'a> {
    PlaneCrossing { component: usize, value: f64 },
    SphereCrossing { radius: f64 },
    Custom(&'a mut dyn FnMut(f64, &[f64]) -> PyResult<f64>),
}

impl EventFn<'_> {
    #[inline]
    pub fn eval(&mut self, _t: f64, y: &[f64]) -> PyResult<f64> {
        match self {
            EventFn::PlaneCrossing { component, value } => Ok(y[*component] - *value),
            EventFn::SphereCrossing { radius } => {
                let r = (y[0] * y[0] + y[1] * y[1] + y[2] * y[2]).sqrt();
                Ok(r - *radius)
            }
            EventFn::Custom(f) => f(_t, y),
        }
    }
}

#[derive(Debug, Clone)]
pub struct IntegrationResult {
    pub dim: usize,
    pub times: Vec<f64>,
    pub states_flat: Vec<f64>,
    pub derivatives_flat: Vec<f64>,
    pub internal_times: Option<Vec<f64>>,
    pub internal_states_flat: Option<Vec<f64>>,
    pub accepted_steps: usize,
    pub rejected_steps: usize,
    pub event_hit: bool,
    pub event_time: Option<f64>,
    pub event_state: Option<Vec<f64>>,
}
