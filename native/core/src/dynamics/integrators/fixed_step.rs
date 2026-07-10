//! Single fixed-step advancement helpers shared by the fixed-step integrators.

use super::{RhsCallback, fixed};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixedStepMethod {
    Rk4,
    Rk6,
    Rk8,
}

impl FixedStepMethod {
    pub fn order(self) -> u8 {
        match self {
            Self::Rk4 => 4,
            Self::Rk6 => 6,
            Self::Rk8 => 8,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedStepOptions {
    pub method: FixedStepMethod,
    pub steps: usize,
}

pub fn propagate_fixed(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t0: f64,
    tf: f64,
    options: FixedStepOptions,
) -> LeibnizResult<Vec<f64>> {
    if options.steps == 0 {
        return Err(LeibnizError::ValueError(
            "fixed-step propagation requires steps > 0".into(),
        ));
    }

    let dim = y0.len();
    let h = (tf - t0) / options.steps as f64;
    if !h.is_finite() {
        return Err(LeibnizError::ValueError(
            "fixed-step propagation requires finite t0/tf".into(),
        ));
    }

    let max_stages = match options.method {
        FixedStepMethod::Rk4 => 4,
        FixedStepMethod::Rk6 => 7,
        FixedStepMethod::Rk8 => 13,
    };
    super::budget::IntegrationWorkBudget.validate_shape(
        y0.len(),
        1,
        options.steps,
        max_stages,
        false,
        false,
    )?;
    if y0.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "fixed-step initial state must contain only finite values",
        ));
    }
    let mut state = y0.to_vec();
    let mut k_flat = vec![0.0; max_stages * dim];
    let mut y_stage = vec![0.0; dim];
    let mut y_out = vec![0.0; dim];

    for step in 0..options.steps {
        let t = t0 + step as f64 * h;
        fixed::advance_fixed_step(
            rhs,
            t,
            &state,
            h,
            options.method.order(),
            &mut k_flat,
            &mut y_stage,
            &mut y_out,
        )?;
        state.copy_from_slice(&y_out);
    }
    Ok(state)
}
