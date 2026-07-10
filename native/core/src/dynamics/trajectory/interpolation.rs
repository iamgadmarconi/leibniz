//! Checked trajectory-matrix interpolation.
//!
//! Matrix interpolation is intentionally private to the trajectory domain.
//! Callers must construct one [`InterpolationPlan`] that validates both time
//! grids, exact state/derivative cardinality, and the complete temporary and
//! output allocation shape before brackets or result buffers are allocated.

use super::{MAX_TRAJECTORY_OUTPUT_SCALARS, TrajectorySampleBudget};
use crate::{
    dynamics::integrators::budget::{
        IntegrationWorkBudget, MAX_INTEGRATION_OUTPUT_SCALARS, MAX_INTEGRATION_STEPS,
    },
    math::numerics::interpolation::{hermite_basis, hermite_basis_derivative},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum aggregate values retained or materialized by one interpolation.
///
/// The count includes both time grids, source states, optional source
/// derivatives, bracket pairs, output states, and optional output
/// derivatives. For the largest supported fixed state layout this remains
/// above the exact maximum-grid requirement while preventing multiple
/// individually-valid buffers from multiplying into an unbounded request.
const MAX_TRAJECTORY_INTERPOLATION_VALUES: usize = MAX_TRAJECTORY_OUTPUT_SCALARS;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum InterpolationOutputKind {
    StatesOnly,
    StatesAndDerivatives,
}

#[derive(Debug)]
pub(super) struct InterpolatedTrajectory {
    pub(super) states_flat: Vec<f64>,
    pub(super) derivatives_flat: Option<Vec<f64>>,
}

/// Fully checked trajectory interpolation ready for execution.
pub(super) struct InterpolationPlan<'a> {
    source_times: &'a [f64],
    source_states_flat: &'a [f64],
    source_derivatives_flat: Option<&'a [f64]>,
    state_dim: usize,
    brackets: Vec<(usize, f64)>,
    output_scalars: usize,
    output_kind: InterpolationOutputKind,
}

impl<'a> InterpolationPlan<'a> {
    pub(super) fn prepare(
        source_times: &'a [f64],
        source_states_flat: &'a [f64],
        source_derivatives_flat: Option<&'a [f64]>,
        state_dim: usize,
        target_times: &'a [f64],
        output_kind: InterpolationOutputKind,
    ) -> LeibnizResult<Self> {
        Self::prepare_with_source_policy(
            source_times,
            source_states_flat,
            source_derivatives_flat,
            state_dim,
            target_times,
            output_kind,
            SourceHistoryPolicy::PublicTrajectory,
        )
    }

    /// Prepare interpolation over transient adaptive-integrator history.
    ///
    /// The source was already bounded while it grew by
    /// [`IntegrationWorkBudget`], so its accepted-step cardinality is not a
    /// public trajectory sample count. The target keeps every ordinary
    /// trajectory sampling limit.
    pub(super) fn prepare_internal_history(
        source_times: &'a [f64],
        source_states_flat: &'a [f64],
        source_derivatives_flat: &'a [f64],
        state_dim: usize,
        target_times: &'a [f64],
    ) -> LeibnizResult<Self> {
        Self::prepare_with_source_policy(
            source_times,
            source_states_flat,
            Some(source_derivatives_flat),
            state_dim,
            target_times,
            InterpolationOutputKind::StatesAndDerivatives,
            SourceHistoryPolicy::IntegrationWorkBudget,
        )
    }

    fn prepare_with_source_policy(
        source_times: &'a [f64],
        source_states_flat: &'a [f64],
        source_derivatives_flat: Option<&'a [f64]>,
        state_dim: usize,
        target_times: &'a [f64],
        output_kind: InterpolationOutputKind,
        source_policy: SourceHistoryPolicy,
    ) -> LeibnizResult<Self> {
        let source_output_scalars = match source_policy {
            SourceHistoryPolicy::PublicTrajectory => {
                TrajectorySampleBudget::for_history(source_times.len(), state_dim)?.output_scalars()
            }
            SourceHistoryPolicy::IntegrationWorkBudget => {
                validate_internal_history_shape(source_times.len(), state_dim)?
            }
        };
        let target_shape = TrajectorySampleBudget::new(target_times.len(), state_dim)?;

        validate_ordered_grid("trajectory source times", source_times)?;
        validate_ordered_grid("trajectory target times", target_times)?;
        validate_exact_finite_buffer(
            "trajectory source states",
            source_states_flat,
            source_output_scalars,
        )?;
        if let Some(derivatives) = source_derivatives_flat {
            validate_exact_finite_buffer(
                "trajectory source derivatives",
                derivatives,
                source_output_scalars,
            )?;
        }
        if output_kind == InterpolationOutputKind::StatesAndDerivatives
            && source_derivatives_flat.is_none()
        {
            return Err(LeibnizError::validation(
                "trajectory derivative output requires source derivatives",
            ));
        }

        let bracket_values = target_times.len().checked_mul(2).ok_or_else(|| {
            LeibnizError::validation("trajectory interpolation bracket-count overflow")
        })?;
        let output_derivative_values =
            if output_kind == InterpolationOutputKind::StatesAndDerivatives {
                target_shape.output_scalars()
            } else {
                0
            };
        let source_derivative_values = source_derivatives_flat.map_or(0, |_| source_output_scalars);
        let source_values = match source_policy {
            SourceHistoryPolicy::PublicTrajectory => source_times
                .len()
                .checked_add(source_output_scalars)
                .and_then(|value| value.checked_add(source_derivative_values))
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "trajectory interpolation source aggregate-count overflow",
                    )
                })?,
            SourceHistoryPolicy::IntegrationWorkBudget => 0,
        };
        let total_values = [
            source_values,
            target_times.len(),
            bracket_values,
            target_shape.output_scalars(),
            output_derivative_values,
        ]
        .into_iter()
        .try_fold(0usize, |total, count| {
            total.checked_add(count).ok_or_else(|| {
                LeibnizError::validation("trajectory interpolation aggregate-count overflow")
            })
        })?;
        if total_values > MAX_TRAJECTORY_INTERPOLATION_VALUES {
            return Err(LeibnizError::validation(format!(
                "trajectory interpolation aggregate work {total_values} exceeds the supported limit of {MAX_TRAJECTORY_INTERPOLATION_VALUES} values"
            )));
        }

        // This is the first allocation in the path. Every count and input
        // invariant above has already been accepted.
        let brackets = precompute_brackets(source_times, target_times);
        Ok(Self {
            source_times,
            source_states_flat,
            source_derivatives_flat,
            state_dim,
            brackets,
            output_scalars: target_shape.output_scalars(),
            output_kind,
        })
    }

    pub(super) fn execute(self) -> LeibnizResult<InterpolatedTrajectory> {
        let mut states_flat = Vec::with_capacity(self.output_scalars);
        let mut derivatives_flat = (self.output_kind
            == InterpolationOutputKind::StatesAndDerivatives)
            .then(|| Vec::with_capacity(self.output_scalars));

        for (target_index, &(lo, fraction)) in self.brackets.iter().enumerate() {
            let hi = (lo + 1).min(self.source_times.len() - 1);
            match self.source_derivatives_flat {
                Some(source_derivatives) => self.interpolate_hermite_row(
                    target_index,
                    lo,
                    hi,
                    fraction,
                    source_derivatives,
                    &mut states_flat,
                    derivatives_flat.as_mut(),
                )?,
                None => {
                    self.interpolate_linear_row(target_index, lo, hi, fraction, &mut states_flat)?
                }
            }
        }

        debug_assert_eq!(states_flat.len(), self.output_scalars);
        debug_assert!(
            derivatives_flat
                .as_ref()
                .is_none_or(|values| values.len() == self.output_scalars)
        );
        Ok(InterpolatedTrajectory {
            states_flat,
            derivatives_flat,
        })
    }

    fn interpolate_linear_row(
        &self,
        target_index: usize,
        lo: usize,
        hi: usize,
        fraction: f64,
        output: &mut Vec<f64>,
    ) -> LeibnizResult<()> {
        let inverse = 1.0 - fraction;
        for component in 0..self.state_dim {
            let value = self.source_states_flat[lo * self.state_dim + component] * inverse
                + self.source_states_flat[hi * self.state_dim + component] * fraction;
            push_finite_output(output, value, target_index, component, "state")?;
        }
        Ok(())
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "private checked interpolation keeps explicit row and output buffers"
    )]
    fn interpolate_hermite_row(
        &self,
        target_index: usize,
        lo: usize,
        hi: usize,
        fraction: f64,
        source_derivatives: &[f64],
        states_output: &mut Vec<f64>,
        mut derivatives_output: Option<&mut Vec<f64>>,
    ) -> LeibnizResult<()> {
        let dt = self.source_times[hi] - self.source_times[lo];
        if dt == 0.0 {
            for component in 0..self.state_dim {
                let offset = lo * self.state_dim + component;
                push_finite_output(
                    states_output,
                    self.source_states_flat[offset],
                    target_index,
                    component,
                    "state",
                )?;
                if let Some(output) = derivatives_output.as_deref_mut() {
                    push_finite_output(
                        output,
                        source_derivatives[offset],
                        target_index,
                        component,
                        "derivative",
                    )?;
                }
            }
            return Ok(());
        }

        let (h00, h10, h01, h11) = hermite_basis(fraction);
        let derivative_basis = derivatives_output
            .is_some()
            .then(|| hermite_basis_derivative(fraction));
        for component in 0..self.state_dim {
            let lo_offset = lo * self.state_dim + component;
            let hi_offset = hi * self.state_dim + component;
            let y0 = self.source_states_flat[lo_offset];
            let y1 = self.source_states_flat[hi_offset];
            let dy0 = source_derivatives[lo_offset];
            let dy1 = source_derivatives[hi_offset];
            let state = h00 * y0 + h10 * dy0 * dt + h01 * y1 + h11 * dy1 * dt;
            push_finite_output(states_output, state, target_index, component, "state")?;

            if let (Some(output), Some((dh00, dh10, dh01, dh11))) =
                (derivatives_output.as_deref_mut(), derivative_basis)
            {
                let derivative = (dh00 * y0 + dh01 * y1) / dt + dh10 * dy0 + dh11 * dy1;
                push_finite_output(output, derivative, target_index, component, "derivative")?;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum SourceHistoryPolicy {
    PublicTrajectory,
    IntegrationWorkBudget,
}

fn validate_internal_history_shape(sample_count: usize, state_dim: usize) -> LeibnizResult<usize> {
    if sample_count == 0 || sample_count > MAX_INTEGRATION_STEPS.saturating_add(1) {
        return Err(LeibnizError::validation(format!(
            "integration event history sample count must be in 1..={}, got {sample_count}",
            MAX_INTEGRATION_STEPS.saturating_add(1)
        )));
    }
    if state_dim == 0 {
        return Err(LeibnizError::validation(
            "integration event history state dimension must be greater than zero",
        ));
    }
    let state_scalars = sample_count.checked_mul(state_dim).ok_or_else(|| {
        LeibnizError::validation("integration event-history scalar arithmetic overflowed")
    })?;
    let retained_scalars = state_scalars.checked_mul(2).ok_or_else(|| {
        LeibnizError::validation("integration event-history retained-scalar arithmetic overflowed")
    })?;
    IntegrationWorkBudget.validate_retained_scalar_growth(0, retained_scalars)?;
    debug_assert!(retained_scalars <= MAX_INTEGRATION_OUTPUT_SCALARS);
    Ok(state_scalars)
}

fn validate_ordered_grid(label: &str, values: &[f64]) -> LeibnizResult<()> {
    if values.is_empty() {
        return Err(LeibnizError::validation(format!(
            "{label} must contain at least one value"
        )));
    }
    if let Some((index, value)) = values
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "{label}[{index}] must be finite, got {value}"
        )));
    }
    if let Some((index, pair)) = values
        .windows(2)
        .enumerate()
        .find(|(_, pair)| pair[1] <= pair[0])
    {
        return Err(LeibnizError::validation(format!(
            "{label} must be strictly increasing; indices {index} and {} contain {} then {}",
            index + 1,
            pair[0],
            pair[1],
        )));
    }
    Ok(())
}

fn validate_exact_finite_buffer(label: &str, values: &[f64], expected: usize) -> LeibnizResult<()> {
    if values.len() != expected {
        return Err(LeibnizError::dimension_mismatch(
            label,
            expected,
            values.len(),
        ));
    }
    if let Some((index, value)) = values
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "{label}[{index}] must be finite, got {value}"
        )));
    }
    Ok(())
}

fn push_finite_output(
    output: &mut Vec<f64>,
    value: f64,
    target_index: usize,
    component: usize,
    channel: &str,
) -> LeibnizResult<()> {
    if !value.is_finite() {
        return Err(LeibnizError::validation(format!(
            "trajectory interpolation produced non-finite {channel} at target {target_index}, component {component}"
        )));
    }
    output.push(value);
    Ok(())
}

/// Precompute brackets after both grids have passed the plan's ordering and
/// cardinality checks. Out-of-range targets deliberately clamp to endpoints.
fn precompute_brackets(source_times: &[f64], target_times: &[f64]) -> Vec<(usize, f64)> {
    let last = source_times.len() - 1;
    let mut brackets = Vec::with_capacity(target_times.len());
    let mut cursor = 0usize;

    for &target in target_times {
        if target <= source_times[0] {
            brackets.push((0, 0.0));
            continue;
        }
        if target >= source_times[last] {
            brackets.push((last.saturating_sub(1), 1.0));
            continue;
        }
        while cursor + 1 < last && source_times[cursor + 1] <= target {
            cursor += 1;
        }
        let t0 = source_times[cursor];
        let t1 = source_times[cursor + 1];
        brackets.push((cursor, (target - t0) / (t1 - t0)));
    }
    brackets
}

#[cfg(test)]
mod tests {
    use super::*;

    fn execute(
        times: &[f64],
        states: &[f64],
        derivatives: Option<&[f64]>,
        dim: usize,
        targets: &[f64],
        output_kind: InterpolationOutputKind,
    ) -> LeibnizResult<InterpolatedTrajectory> {
        InterpolationPlan::prepare(times, states, derivatives, dim, targets, output_kind)?.execute()
    }

    #[test]
    fn checked_plan_rejects_unordered_grids_and_mismatched_buffers() {
        assert!(
            execute(
                &[1.0, 0.0],
                &[1.0, 2.0],
                None,
                1,
                &[0.5],
                InterpolationOutputKind::StatesOnly
            )
            .is_err()
        );
        assert!(
            execute(
                &[0.0, 1.0],
                &[1.0, 2.0],
                None,
                1,
                &[0.5, 0.25],
                InterpolationOutputKind::StatesOnly
            )
            .is_err()
        );
        assert!(
            execute(
                &[0.0, 1.0],
                &[1.0],
                None,
                1,
                &[0.5],
                InterpolationOutputKind::StatesOnly
            )
            .is_err()
        );
        assert!(
            execute(
                &[0.0, 1.0],
                &[1.0, 2.0],
                Some(&[1.0]),
                1,
                &[0.5],
                InterpolationOutputKind::StatesOnly
            )
            .is_err()
        );
    }

    #[test]
    fn hermite_plan_reproduces_cubic_states_and_derivatives() {
        let times = [0.0, 1.0, 2.0];
        let states: Vec<f64> = times.iter().map(|time| time * time * time).collect();
        let derivatives: Vec<f64> = times.iter().map(|time| 3.0 * time * time).collect();
        let targets = [0.25, 0.5, 0.75, 1.25, 1.5, 1.75];
        let result = execute(
            &times,
            &states,
            Some(&derivatives),
            1,
            &targets,
            InterpolationOutputKind::StatesAndDerivatives,
        )
        .expect("valid Hermite plan should execute");
        let result_derivatives = result.derivatives_flat.expect("derivatives requested");
        for (index, target) in targets.iter().copied().enumerate() {
            assert!((result.states_flat[index] - target.powi(3)).abs() < 1.0e-12);
            assert!((result_derivatives[index] - 3.0 * target.powi(2)).abs() < 1.0e-12);
        }
    }

    #[test]
    fn state_only_and_derivative_carrying_plans_share_identical_states() {
        let times: [f64; 4] = [0.0, 1.0, 2.0, 3.5];
        let states: Vec<f64> = times.iter().map(|time| (0.7 * time).sin()).collect();
        let derivatives: Vec<f64> = times.iter().map(|time| 0.7 * (0.7 * time).cos()).collect();
        let targets = [0.1, 0.9, 1.3, 2.2, 3.4];
        let states_only = execute(
            &times,
            &states,
            Some(&derivatives),
            1,
            &targets,
            InterpolationOutputKind::StatesOnly,
        )
        .unwrap();
        let carrying = execute(
            &times,
            &states,
            Some(&derivatives),
            1,
            &targets,
            InterpolationOutputKind::StatesAndDerivatives,
        )
        .unwrap();
        assert_eq!(states_only.states_flat, carrying.states_flat);
    }

    #[test]
    fn linear_plan_clamps_out_of_range_targets() {
        let result = execute(
            &[0.0, 1.0],
            &[10.0, 20.0],
            None,
            1,
            &[-1.0, 0.5, 2.0],
            InterpolationOutputKind::StatesOnly,
        )
        .unwrap();
        assert_eq!(result.states_flat, vec![10.0, 15.0, 20.0]);
    }
}
