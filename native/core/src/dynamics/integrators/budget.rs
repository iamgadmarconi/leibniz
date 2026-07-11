//! Shared shape and execution budget for every numerical integrator surface.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub const MAX_INTEGRATION_DIMENSION: usize = 4_096;
pub const MAX_INTEGRATION_OUTPUT_POINTS: usize = 250_000;
pub const MAX_INTEGRATION_STEPS: usize = 10_000_000;
pub const MAX_INTEGRATION_OUTPUT_SCALARS: usize = 100_000_000;
pub const MAX_INTEGRATION_STAGE_WORK: usize = 10_000_000_000;
/// Maximum per-step stage expansion supported by any integrator family.
///
/// The order-12 Tao symplectic splitting expands to 3^5 = 243 base stages;
/// fixed and adaptive Runge-Kutta methods remain below this shared ceiling.
pub const MAX_INTEGRATION_STAGES: usize = 243;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IntegrationWorkBudget;

impl IntegrationWorkBudget {
    /// Validate allocation and execution shape without materializing buffers.
    pub fn validate_shape(
        self,
        dimension: usize,
        requested_points: usize,
        maximum_steps: usize,
        stages_per_step: usize,
        stores_each_step: bool,
        retain_internal_history: bool,
    ) -> LeibnizResult<()> {
        validate_bounded_nonzero(
            "integration state dimension",
            dimension,
            MAX_INTEGRATION_DIMENSION,
        )?;
        validate_bounded_nonzero(
            "integration output point count",
            requested_points,
            MAX_INTEGRATION_OUTPUT_POINTS,
        )?;
        validate_bounded_nonzero(
            "integration maximum step count",
            maximum_steps,
            MAX_INTEGRATION_STEPS,
        )?;
        validate_bounded_nonzero(
            "integration stages per step",
            stages_per_step,
            MAX_INTEGRATION_STAGES,
        )?;

        // Event and internal-history paths grow with accepted runtime steps.
        // `maximum_steps` is an execution ceiling, not a preallocation. Charge
        // only rows guaranteed at request time here; the adaptive sinks guard
        // every actual retained-row append below the same scalar ceiling.
        let retained_rows = if stores_each_step {
            1
        } else {
            requested_points
        };
        let state_and_derivative_scalars = retained_rows
            .checked_mul(dimension)
            .and_then(|value| value.checked_mul(2))
            .ok_or_else(|| {
                LeibnizError::validation("integration output-scalar arithmetic overflowed")
            })?;
        let internal_history_scalars = if retain_internal_history {
            dimension
        } else {
            0
        };
        let retained_scalars = state_and_derivative_scalars
            .checked_add(internal_history_scalars)
            .ok_or_else(|| {
                LeibnizError::validation("integration retained-scalar arithmetic overflowed")
            })?;
        if retained_scalars > MAX_INTEGRATION_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "integration retained output has {retained_scalars} scalars, exceeding ceiling {MAX_INTEGRATION_OUTPUT_SCALARS}"
            )));
        }

        let stage_work = maximum_steps
            .checked_mul(stages_per_step)
            .and_then(|value| value.checked_mul(dimension))
            .ok_or_else(|| {
                LeibnizError::validation("integration stage-work arithmetic overflowed")
            })?;
        if stage_work > MAX_INTEGRATION_STAGE_WORK {
            return Err(LeibnizError::validation(format!(
                "integration stage work {stage_work} exceeds ceiling {MAX_INTEGRATION_STAGE_WORK}"
            )));
        }
        Ok(())
    }

    pub(crate) fn validate_retained_scalar_growth(
        self,
        retained_scalars: usize,
        additional_scalars: usize,
    ) -> LeibnizResult<usize> {
        let total = retained_scalars
            .checked_add(additional_scalars)
            .ok_or_else(|| {
                LeibnizError::validation("integration retained-output scalar count overflowed")
            })?;
        if total > MAX_INTEGRATION_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "integration retained output has {total} scalars, exceeding ceiling {MAX_INTEGRATION_OUTPUT_SCALARS}"
            )));
        }
        Ok(total)
    }

    /// Validate numeric state/grid invariants plus the aggregate work shape.
    pub fn validate_request(
        self,
        initial_state: &[f64],
        sample_times: &[f64],
        maximum_steps: usize,
        stages_per_step: usize,
        stores_each_step: bool,
        retain_internal_history: bool,
    ) -> LeibnizResult<()> {
        self.validate_shape(
            initial_state.len(),
            sample_times.len(),
            maximum_steps,
            stages_per_step,
            stores_each_step,
            retain_internal_history,
        )?;
        if initial_state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "integration initial state must contain only finite values",
            ));
        }
        if sample_times.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "integration sample times must contain only finite values",
            ));
        }
        if sample_times.windows(2).any(|window| window[1] <= window[0]) {
            return Err(LeibnizError::validation(
                "integration sample times must be strictly increasing",
            ));
        }
        Ok(())
    }
}

fn validate_bounded_nonzero(label: &str, value: usize, maximum: usize) -> LeibnizResult<()> {
    if value == 0 || value > maximum {
        return Err(LeibnizError::validation(format!(
            "{label} must be in 1..={maximum}, got {value}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integration_budget_rejects_empty_and_multiplicatively_oversized_requests() {
        let empty = IntegrationWorkBudget
            .validate_request(&[0.0], &[], 1, 4, false, false)
            .expect_err("empty time grids must fail before an integrator indexes them");
        assert!(empty.to_string().contains("point count"));

        let oversized = IntegrationWorkBudget
            .validate_shape(
                MAX_INTEGRATION_DIMENSION,
                MAX_INTEGRATION_OUTPUT_POINTS,
                1,
                4,
                false,
                false,
            )
            .expect_err("individually valid dimensions must still obey the product ceiling");
        assert!(oversized.to_string().contains("retained output"));

        let excessive_steps = IntegrationWorkBudget
            .validate_shape(1, 2, MAX_INTEGRATION_STEPS + 1, 4, false, false)
            .expect_err("step ceilings must be authoritative at the core boundary");
        assert!(excessive_steps.to_string().contains("maximum step count"));

        IntegrationWorkBudget
            .validate_shape(1, 2, 1, MAX_INTEGRATION_STAGES, false, false)
            .expect("the shared maximum per-step expansion should remain valid");
        let excessive_stages = IntegrationWorkBudget
            .validate_shape(1, 2, 1, MAX_INTEGRATION_STAGES + 1, false, false)
            .expect_err("per-step stage expansion must obey the shared ceiling");
        assert!(excessive_stages.to_string().contains("stages per step"));
    }

    #[test]
    fn default_event_and_rigid_body_history_shapes_defer_actual_growth_to_runtime() {
        IntegrationWorkBudget
            .validate_shape(6, 2, MAX_INTEGRATION_STEPS, 16, true, false)
            .expect("default six-state terminal event must pass preflight");
        IntegrationWorkBudget
            .validate_shape(20, 10, MAX_INTEGRATION_STEPS, 16, false, true)
            .expect("default rigid-body event-search history must pass preflight");
    }

    #[test]
    fn retained_scalar_growth_accepts_exact_ceiling_and_rejects_next_row() {
        IntegrationWorkBudget
            .validate_retained_scalar_growth(MAX_INTEGRATION_OUTPUT_SCALARS - 20, 20)
            .expect("exact runtime retained-scalar ceiling must validate");
        let error = IntegrationWorkBudget
            .validate_retained_scalar_growth(MAX_INTEGRATION_OUTPUT_SCALARS - 20, 21)
            .expect_err("runtime growth above the retained-scalar ceiling must reject");
        assert!(error.to_string().contains("retained output"));
    }

    #[test]
    fn fixed_event_requested_grid_remains_preflight_bounded() {
        let error = IntegrationWorkBudget
            .validate_shape(
                MAX_INTEGRATION_DIMENSION,
                MAX_INTEGRATION_OUTPUT_POINTS,
                1,
                4,
                false,
                false,
            )
            .expect_err("fixed-event output retains the requested grid and must stay bounded");
        assert!(error.to_string().contains("retained output"));
    }
}
