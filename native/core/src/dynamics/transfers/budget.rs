use std::{collections::HashMap, hash::Hash};

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Maximum samples accepted on any one transfer grid or propagation axis.
pub const MAX_TRANSFER_AXIS_SAMPLES: usize = 250_000;
/// Maximum cells materialized by one transfer operation.
pub const MAX_TRANSFER_GRID_CELLS: usize = 1_000_000;
/// Maximum layer-weighted solver work requested by one transfer operation.
///
/// A work unit is one invocation of the bounded primitive named by a call
/// site's factors (for example a Lambert solve, objective evaluation, root
/// probe, or retained integration step). It is intentionally not an estimate
/// of RHS calls or wall-clock cost: nested propagators enforce their own
/// `max_steps` limits, while transfer-level preflight bounds multiplicative
/// operation shape before any work or allocation begins.
pub const MAX_TRANSFER_SOLVER_WORK_UNITS: usize = 50_000_000;
/// Maximum recursive flyby or Lambert-family assignment depth.
pub const MAX_TRANSFER_RECURSION_DEPTH: usize = 16;
/// Maximum sequences or family assignments materialized by one operation.
pub const MAX_TRANSFER_RESULTS: usize = 100_000;
/// Maximum Lambert revolution count accepted by transfer search surfaces.
pub const MAX_TRANSFER_REVOLUTIONS: usize = 64;

/// Allocation-free resource policy shared by every transfer entry point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TransferWorkBudget {
    max_axis_samples: usize,
    max_grid_cells: usize,
    max_solver_work_units: usize,
    max_recursion_depth: usize,
    max_results: usize,
    max_revolutions: usize,
}

impl TransferWorkBudget {
    pub const fn max_axis_samples(self) -> usize {
        self.max_axis_samples
    }

    pub const fn max_grid_cells(self) -> usize {
        self.max_grid_cells
    }

    pub const fn max_solver_work_units(self) -> usize {
        self.max_solver_work_units
    }

    pub const fn max_recursion_depth(self) -> usize {
        self.max_recursion_depth
    }

    pub const fn max_results(self) -> usize {
        self.max_results
    }

    pub const fn max_revolutions(self) -> usize {
        self.max_revolutions
    }

    pub fn validate_axis_count(
        self,
        label: &str,
        count: usize,
        minimum: usize,
    ) -> LeibnizResult<()> {
        validate_bounded_count(label, count, minimum, self.max_axis_samples)
    }

    pub fn validate_revolutions(self, revolutions: usize) -> LeibnizResult<()> {
        validate_bounded_count("Lambert revolutions", revolutions, 0, self.max_revolutions)
    }

    pub fn validate_recursion_depth(self, label: &str, depth: usize) -> LeibnizResult<()> {
        validate_bounded_count(label, depth, 0, self.max_recursion_depth)
    }

    pub fn validate_result_count(self, label: &str, count: usize) -> LeibnizResult<()> {
        validate_bounded_count(label, count, 0, self.max_results)
    }

    /// Validate every axis, multiply with checked arithmetic, and enforce the
    /// materialized-cell ceiling.
    pub fn checked_grid_cells(
        self,
        label: &str,
        axes: &[(&str, usize, usize)],
    ) -> LeibnizResult<usize> {
        let mut cells = 1usize;
        for &(axis_label, count, minimum) in axes {
            self.validate_axis_count(axis_label, count, minimum)?;
            cells = cells.checked_mul(count).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "{label} cell-count arithmetic overflow while multiplying {axis_label}={count}"
                ))
            })?;
        }
        if cells > self.max_grid_cells {
            return Err(LeibnizError::validation(format!(
                "{label} cell count {cells} exceeds the supported limit of {}",
                self.max_grid_cells
            )));
        }
        Ok(cells)
    }

    /// Multiply named logical-work factors with checked arithmetic and enforce
    /// the transfer-level solver-work ceiling.
    ///
    /// Callers must name the bounded primitive represented by each factor.
    /// These weighted units protect operation shape; they do not claim to
    /// count nested RHS evaluations.
    pub fn checked_solver_work(
        self,
        label: &str,
        factors: &[(&str, usize)],
    ) -> LeibnizResult<usize> {
        let mut work_units = 1usize;
        for &(factor_label, factor) in factors {
            work_units = work_units.checked_mul(factor).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "{label} work-unit arithmetic overflow while multiplying {factor_label}={factor}"
                ))
            })?;
        }
        if work_units > self.max_solver_work_units {
            return Err(LeibnizError::validation(format!(
                "{label} work-unit count {work_units} exceeds the supported limit of {}",
                self.max_solver_work_units
            )));
        }
        Ok(work_units)
    }

    /// Compute the exact retained sequence count before recursive enumeration.
    ///
    /// Candidate multiplicity is preserved to match the enumerator. Arrival
    /// candidates are always pruned, departure is pruned only at the first
    /// non-resonant level, and later non-resonant levels exclude the previous
    /// identity. Frequency-counted dynamic programming keeps preflight linear
    /// in candidate count and bounded by recursion depth thereafter.
    pub fn checked_sequence_result_upper_bound<T: Eq + Hash>(
        self,
        departure: &T,
        arrival: &T,
        candidates: &[T],
        max_flybys: usize,
        allow_resonant: bool,
    ) -> LeibnizResult<usize> {
        self.validate_axis_count("MGA flyby candidate count", candidates.len(), 0)?;
        self.validate_recursion_depth("MGA flyby recursion depth", max_flybys)?;

        let mut frequencies = HashMap::<&T, usize>::new();
        for candidate in candidates.iter().filter(|candidate| *candidate != arrival) {
            let count = frequencies.entry(candidate).or_default();
            *count = count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("MGA candidate multiplicity arithmetic overflowed")
            })?;
        }
        let classes = frequencies.into_iter().collect::<Vec<_>>();
        let mut ways = classes
            .iter()
            .map(|(candidate, multiplicity)| {
                if !allow_resonant && *candidate == departure {
                    0
                } else {
                    *multiplicity
                }
            })
            .collect::<Vec<_>>();
        let mut total = 1usize;
        self.validate_result_count("MGA sequence result count", total)?;
        for depth in 0..max_flybys {
            if depth > 0 {
                let previous_total = ways.iter().try_fold(0usize, |sum, count| {
                    sum.checked_add(*count).ok_or_else(|| {
                        LeibnizError::validation(
                            "MGA sequence level-count arithmetic overflow during preflight",
                        )
                    })
                })?;
                ways = classes
                    .iter()
                    .enumerate()
                    .map(|(index, (_, multiplicity))| {
                        let predecessor_count = if allow_resonant {
                            previous_total
                        } else {
                            previous_total.checked_sub(ways[index]).ok_or_else(|| {
                                LeibnizError::runtime(
                                    "MGA sequence dynamic-programming count underflowed",
                                )
                            })?
                        };
                        multiplicity.checked_mul(predecessor_count).ok_or_else(|| {
                            LeibnizError::validation(
                                "MGA sequence result-count arithmetic overflow during preflight",
                            )
                        })
                    })
                    .collect::<LeibnizResult<Vec<_>>>()?;
            }
            let level = ways.iter().try_fold(0usize, |sum, count| {
                sum.checked_add(*count).ok_or_else(|| {
                    LeibnizError::validation(
                        "MGA sequence level-count arithmetic overflow during preflight",
                    )
                })
            })?;
            total = total.checked_add(level).ok_or_else(|| {
                LeibnizError::validation(
                    "MGA sequence result-count arithmetic overflow during preflight",
                )
            })?;
            self.validate_result_count("MGA sequence result count", total)?;
        }
        Ok(total)
    }

    /// Validate the bounded work performed while materializing capped family
    /// assignments.
    pub fn checked_family_assignment_work(
        self,
        n_legs: usize,
        family_count: usize,
        max_assignments: usize,
    ) -> LeibnizResult<usize> {
        let assignment_count =
            self.checked_family_assignment_count(n_legs, family_count, max_assignments)?;
        if assignment_count == 0 {
            return Ok(0);
        }
        self.checked_solver_work(
            "MGA family assignment",
            &[
                ("assignment count", assignment_count),
                ("leg count", n_legs),
            ],
        )
    }

    /// Compute the exact materialized assignment count, capped by the caller's
    /// validated result limit, without exponentiating past that limit.
    pub fn checked_family_assignment_count(
        self,
        n_legs: usize,
        family_count: usize,
        max_assignments: usize,
    ) -> LeibnizResult<usize> {
        self.validate_recursion_depth("MGA family recursion depth", n_legs)?;
        self.validate_axis_count("MGA Lambert family count", family_count, 0)?;
        self.validate_result_count("MGA family assignment limit", max_assignments)?;
        if max_assignments == 0 {
            return Ok(0);
        }
        if n_legs == 0 {
            return Ok(1);
        }
        if family_count == 0 {
            return Ok(0);
        }
        let mut assignment_count = 1usize;
        for _ in 0..n_legs {
            if assignment_count > max_assignments / family_count {
                return Ok(max_assignments);
            }
            assignment_count *= family_count;
        }
        Ok(assignment_count.min(max_assignments))
    }

    /// Compute the exact number of enabled Lambert families without entering
    /// the revolution loop.
    pub fn checked_lambert_family_count(
        self,
        max_revolutions: usize,
        enabled_path_count: usize,
        enabled_branch_count: usize,
    ) -> LeibnizResult<usize> {
        self.validate_revolutions(max_revolutions)?;
        let multi_revolution_families = max_revolutions
            .checked_mul(enabled_path_count)
            .and_then(|count| count.checked_mul(enabled_branch_count))
            .ok_or_else(|| {
                LeibnizError::validation(
                    "MGA Lambert family-count arithmetic overflow during preflight",
                )
            })?;
        let family_count = enabled_path_count
            .checked_add(multi_revolution_families)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "MGA Lambert family-count arithmetic overflow during preflight",
                )
            })?;
        self.validate_axis_count("MGA Lambert family count", family_count, 0)?;
        Ok(family_count)
    }
}

impl Default for TransferWorkBudget {
    fn default() -> Self {
        Self {
            max_axis_samples: MAX_TRANSFER_AXIS_SAMPLES,
            max_grid_cells: MAX_TRANSFER_GRID_CELLS,
            max_solver_work_units: MAX_TRANSFER_SOLVER_WORK_UNITS,
            max_recursion_depth: MAX_TRANSFER_RECURSION_DEPTH,
            max_results: MAX_TRANSFER_RESULTS,
            max_revolutions: MAX_TRANSFER_REVOLUTIONS,
        }
    }
}

fn validate_bounded_count(
    label: &str,
    count: usize,
    minimum: usize,
    maximum: usize,
) -> LeibnizResult<()> {
    if count < minimum {
        return Err(LeibnizError::validation(format!(
            "{label} must be at least {minimum}, got {count}"
        )));
    }
    if count > maximum {
        return Err(LeibnizError::validation(format!(
            "{label} {count} exceeds the supported limit of {maximum}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_limit_plus_one_and_overflow_before_work() {
        let budget = TransferWorkBudget::default();
        assert!(
            budget
                .validate_axis_count("axis", budget.max_axis_samples(), 1)
                .is_ok()
        );
        assert_eq!(
            budget
                .checked_grid_cells("grid", &[("rows", 1_000, 1), ("columns", 1_000, 1)],)
                .expect("the exact cell cap must remain supported"),
            budget.max_grid_cells()
        );
        assert_eq!(
            budget
                .checked_solver_work("solver", &[("rows", 1_000_000), ("iterations", 50)],)
                .expect("the exact work-unit cap must remain supported"),
            budget.max_solver_work_units()
        );
        assert!(
            budget
                .validate_recursion_depth("depth", budget.max_recursion_depth())
                .is_ok()
        );
        assert!(
            budget
                .validate_result_count("results", budget.max_results())
                .is_ok()
        );
        assert!(
            budget
                .validate_axis_count("axis", budget.max_axis_samples() + 1, 1,)
                .is_err()
        );
        assert!(
            budget
                .checked_grid_cells("grid", &[("rows", usize::MAX, 1), ("columns", 2, 1)],)
                .is_err()
        );
        assert!(
            budget
                .checked_solver_work("solver", &[("rows", usize::MAX), ("columns", 2)],)
                .is_err()
        );
        assert!(
            budget
                .validate_recursion_depth("depth", budget.max_recursion_depth() + 1,)
                .is_err()
        );
        assert!(
            budget
                .validate_result_count("results", budget.max_results() + 1)
                .is_err()
        );
    }

    #[test]
    fn sequence_preflight_checks_raw_axis_before_arrival_pruning() {
        let candidates = vec![1usize; MAX_TRANSFER_AXIS_SAMPLES + 1];

        let error = TransferWorkBudget::default()
            .checked_sequence_result_upper_bound(&0, &1, &candidates, 16, false)
            .expect_err("an oversized raw candidate axis must not disappear through pruning");

        assert!(error.to_string().contains("flyby candidate count"));
    }
}
