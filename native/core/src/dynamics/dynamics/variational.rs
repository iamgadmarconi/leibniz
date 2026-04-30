use super::state::{DynamicsState, TranslationalState6, TypedDynamics, VariationalState42};
use crate::{
    dynamics::integrators::fixed_step::{FixedStepMethod, FixedStepOptions, propagate_fixed},
    runtime::errors::{LeibnizError, LeibnizResult},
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

pub(crate) fn propagate_variational_state42<T>(
    dynamics: &T,
    state0: &[f64],
    tf: f64,
    options: StmPropagationOptions,
) -> LeibnizResult<StmPropagationResult>
where
    T: TypedDynamics<State = VariationalState42>,
{
    let augmented0 = initialize_variational_state42(state0)?;
    let mut rhs = |t: f64, y: &[f64], dy: &mut [f64]| augmented_rhs_from_typed(dynamics, t, y, dy);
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
    split_variational_state42(&propagated)
}

fn validate_len(label: &str, actual: usize, expected: usize) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::validation(format!(
            "{label} must have length {expected}, got {actual}",
        )));
    }
    Ok(())
}
