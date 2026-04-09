use super::state::{DynamicsState, TranslationalState6, TypedDynamics, VariationalState42};
use crate::{
    errors::{LeibnizError, LeibnizResult},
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

impl StmPropagationResult {
    pub fn from_variational_state(state: &VariationalState42) -> Self {
        let (base, stm_flat) = state.split();
        Self {
            state_dim: TranslationalState6::DIM,
            state: base.encode(),
            stm: stm_flat.to_vec(),
        }
    }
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

pub(crate) fn initialize_variational_state42(state: &[f64]) -> LeibnizResult<Vec<f64>> {
    let base = TranslationalState6::decode(state)?;
    Ok(VariationalState42::with_identity_stm(base).encode())
}

pub(crate) fn augmented_rhs_from_typed<T>(
    dynamics: &T,
    t: f64,
    y: &[f64],
    dy: &mut [f64],
) -> LeibnizResult<()>
where
    T: TypedDynamics<State = VariationalState42>,
{
    validate_len(
        "typed variational derivative buffer",
        dy.len(),
        VariationalState42::DIM,
    )?;
    dy.fill(0.0);
    let state = VariationalState42::decode(y)?;
    dynamics.rhs_typed(t, &state, dy)
}

pub(crate) fn split_variational_state42(
    augmented_state: &[f64],
) -> LeibnizResult<StmPropagationResult> {
    let state = VariationalState42::decode(augmented_state)?;
    Ok(StmPropagationResult::from_variational_state(&state))
}

pub fn propagate_stm(
    dynamics: &dyn VariationalDynamics,
    state0: &[f64],
    tf: f64,
    options: StmPropagationOptions,
) -> LeibnizResult<StmPropagationResult> {
    let augmented0 = dynamics.initialize_augmented_state(state0)?;
    validate_len(
        "variational augmented initial state",
        augmented0.len(),
        dynamics.augmented_dim(),
    )?;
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

fn validate_len(label: &str, actual: usize, expected: usize) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::validation(format!(
            "{label} must have length {expected}, got {actual}",
        )));
    }
    Ok(())
}
