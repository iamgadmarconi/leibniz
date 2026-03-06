use crate::errors::LeibnizResult;

pub(crate) mod coefficients;
pub mod dop853;
pub mod fixed;
pub mod rk45;
pub mod symplectic;
pub(crate) mod utils;

pub type RhsCallback<'a> = dyn FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a;

pub enum EventFn<'a> {
    /// Pure-Rust surface event (plane or sphere crossing).
    Surface(crate::events::SurfaceEvent),
    /// Callback event function (e.g. from Python). Returns a scalar whose zero-crossings
    /// define events.
    Custom(&'a mut dyn FnMut(f64, &[f64]) -> LeibnizResult<f64>),
}

impl EventFn<'_> {
    #[inline]
    pub fn eval(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        match self {
            EventFn::Surface(ev) => Ok(ev.eval(t, y)),
            EventFn::Custom(f) => f(t, y),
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
