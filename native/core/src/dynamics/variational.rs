use crate::{
    errors::LeibnizResult,
    integrators::fixed_step::{FixedStepMethod, FixedStepOptions, propagate_fixed},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StmPropagationOptions {
    pub method: FixedStepMethod,
    pub steps: usize,
}

impl Default for StmPropagationOptions {
    fn default() -> Self {
        Self {
            method: FixedStepMethod::Rk4,
            steps: 2000,
        }
    }
}

#[derive(Debug, Clone)]
pub struct StmPropagationResult {
    pub state_dim: usize,
    pub state: Vec<f64>,
    pub stm: Vec<f64>,
}

pub trait VariationalDynamics: Send {
    fn name(&self) -> &'static str;
    fn state_dim(&self) -> usize;
    fn augmented_dim(&self) -> usize;
    fn initialize_augmented_state(&self, state: &[f64]) -> LeibnizResult<Vec<f64>>;
    fn augmented_rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn split_augmented_state(&self, augmented_state: &[f64])
    -> LeibnizResult<StmPropagationResult>;
}

pub fn propagate_stm(
    dynamics: &dyn VariationalDynamics,
    state0: &[f64],
    tf: f64,
    options: StmPropagationOptions,
) -> LeibnizResult<StmPropagationResult> {
    let augmented0 = dynamics.initialize_augmented_state(state0)?;
    let mut rhs = |t: f64, y: &[f64], dy: &mut [f64]| dynamics.augmented_rhs(t, y, dy);
    let propagated = propagate_fixed(
        &mut rhs,
        &augmented0,
        0.0,
        tf,
        FixedStepOptions {
            method: options.method,
            steps: options.steps,
        },
    )?;
    dynamics.split_augmented_state(&propagated)
}
