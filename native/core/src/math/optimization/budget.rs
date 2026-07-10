//! Shared allocation and evaluation limits for nonlinear optimization.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub const MAX_OPTIMIZATION_VARIABLES: usize = 2_048;
pub const MAX_OPTIMIZATION_CONSTRAINTS: usize = 100_000;
pub const MAX_OPTIMIZATION_DENSE_CELLS: usize = 4_000_000;
pub const MAX_OPTIMIZATION_POPULATION_SCALARS: usize = 10_000_000;
pub const MAX_OPTIMIZATION_EVALUATIONS: usize = 100_000_000;
pub const MAX_OPTIMIZATION_ITERATIONS: usize = 1_000_000;
pub const MAX_OPTIMIZATION_LINE_SEARCH_STEPS: usize = 10_000;
pub const MAX_OPTIMIZATION_HOPS: usize = 10_000;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OptimizationWorkBudget;

/// A validated upper bound for one optimizer invocation.
///
/// Meta-optimizers compose these values instead of treating their own restart
/// count as a substitute for the work performed by the wrapped solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OptimizationWork {
    iterations: usize,
    evaluations: usize,
}

impl OptimizationWork {
    pub const fn iterations(self) -> usize {
        self.iterations
    }

    pub const fn evaluations(self) -> usize {
        self.evaluations
    }
}

impl OptimizationWorkBudget {
    pub fn validate_problem(
        self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<usize> {
        if variables == 0 || variables > MAX_OPTIMIZATION_VARIABLES {
            return Err(LeibnizError::validation(format!(
                "optimization variable count must be in 1..={MAX_OPTIMIZATION_VARIABLES}, got {variables}"
            )));
        }
        let constraints = equality_constraints
            .checked_add(inequality_constraints)
            .ok_or_else(|| LeibnizError::validation("optimization constraint count overflowed"))?;
        if constraints > MAX_OPTIMIZATION_CONSTRAINTS {
            return Err(LeibnizError::validation(format!(
                "optimization constraint count {constraints} exceeds ceiling {MAX_OPTIMIZATION_CONSTRAINTS}"
            )));
        }
        let hessian_cells = variables.checked_mul(variables).ok_or_else(|| {
            LeibnizError::validation("optimization Hessian shape arithmetic overflowed")
        })?;
        let jacobian_cells = variables.checked_mul(constraints).ok_or_else(|| {
            LeibnizError::validation("optimization Jacobian shape arithmetic overflowed")
        })?;
        let dense_cells = hessian_cells.checked_add(jacobian_cells).ok_or_else(|| {
            LeibnizError::validation("optimization dense-work arithmetic overflowed")
        })?;
        if dense_cells > MAX_OPTIMIZATION_DENSE_CELLS {
            return Err(LeibnizError::validation(format!(
                "optimization dense work {dense_cells} exceeds ceiling {MAX_OPTIMIZATION_DENSE_CELLS}"
            )));
        }
        Ok(constraints)
    }

    pub fn validate_sqp(
        self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
        iterations: usize,
        line_search_steps: usize,
    ) -> LeibnizResult<()> {
        self.sqp_work(
            variables,
            equality_constraints,
            inequality_constraints,
            iterations,
            line_search_steps,
        )
        .map(|_| ())
    }

    pub fn sqp_work(
        self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
        iterations: usize,
        line_search_steps: usize,
    ) -> LeibnizResult<OptimizationWork> {
        let constraints =
            self.validate_problem(variables, equality_constraints, inequality_constraints)?;
        if iterations == 0 || iterations > MAX_OPTIMIZATION_ITERATIONS {
            return Err(LeibnizError::validation(format!(
                "SQP iteration count must be in 1..={MAX_OPTIMIZATION_ITERATIONS}, got {iterations}"
            )));
        }
        if line_search_steps == 0 || line_search_steps > MAX_OPTIMIZATION_LINE_SEARCH_STEPS {
            return Err(LeibnizError::validation(format!(
                "SQP line-search step count must be in 1..={MAX_OPTIMIZATION_LINE_SEARCH_STEPS}, got {line_search_steps}"
            )));
        }
        let finite_difference_evaluations = variables
            .checked_mul(constraints.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("SQP evaluation-count arithmetic overflowed")
            })?)
            .and_then(|value| value.checked_mul(2))
            .ok_or_else(|| {
                LeibnizError::validation("SQP finite-difference work arithmetic overflowed")
            })?;
        let accepted_equality_jacobian_evaluations = variables
            .checked_mul(equality_constraints)
            .and_then(|value| value.checked_mul(2))
            .ok_or_else(|| {
                LeibnizError::validation(
                    "SQP accepted equality-Jacobian work arithmetic overflowed",
                )
            })?;
        let evaluations_per_iteration = finite_difference_evaluations
            .checked_add(line_search_steps)
            // One accepted-candidate evaluation precedes the new objective
            // gradient and the equality-Jacobian pass used by BFGS.
            .and_then(|value| value.checked_add(1))
            .and_then(|value| value.checked_add(accepted_equality_jacobian_evaluations))
            .ok_or_else(|| {
                LeibnizError::validation("SQP per-iteration work arithmetic overflowed")
            })?;
        let initial_evaluations = variables
            .checked_mul(2)
            .and_then(|value| value.checked_add(1))
            .ok_or_else(|| {
                LeibnizError::validation("SQP initial evaluation work arithmetic overflowed")
            })?;
        let evaluations = evaluations_per_iteration
            .checked_mul(iterations)
            .and_then(|value| value.checked_add(initial_evaluations))
            .ok_or_else(|| LeibnizError::validation("SQP evaluation work overflowed"))?;
        self.validate_solver_work("SQP", iterations, evaluations)
    }

    pub fn validate_de(
        self,
        variables: usize,
        population: usize,
        generations: usize,
    ) -> LeibnizResult<()> {
        self.de_work(variables, population, generations).map(|_| ())
    }

    pub fn de_work(
        self,
        variables: usize,
        population: usize,
        generations: usize,
    ) -> LeibnizResult<OptimizationWork> {
        self.validate_problem(variables, 0, 0)?;
        let population_scalars = variables.checked_mul(population).ok_or_else(|| {
            LeibnizError::validation("differential evolution population shape overflowed")
        })?;
        if population_scalars > MAX_OPTIMIZATION_POPULATION_SCALARS {
            return Err(LeibnizError::validation(format!(
                "differential evolution population work {population_scalars} exceeds ceiling {MAX_OPTIMIZATION_POPULATION_SCALARS}"
            )));
        }
        let evaluations = generations
            .checked_add(1)
            .and_then(|rounds| population.checked_mul(rounds))
            .ok_or_else(|| {
                LeibnizError::validation("differential evolution evaluation work overflowed")
            })?;
        // Preserve the most specific aggregate-work diagnostic when both the
        // generation and evaluation ceilings are exceeded.
        validate_evaluations("differential evolution", evaluations)?;
        self.validate_solver_work("differential evolution", generations, evaluations)
    }

    pub fn mbh_work(
        self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
        hops: usize,
        inner: OptimizationWork,
    ) -> LeibnizResult<OptimizationWork> {
        self.validate_problem(variables, equality_constraints, inequality_constraints)?;
        if hops == 0 || hops > MAX_OPTIMIZATION_HOPS {
            return Err(LeibnizError::validation(format!(
                "monotonic basin hopping max_hops must be in 1..={MAX_OPTIMIZATION_HOPS}, got {hops}"
            )));
        }
        let perturbation_work = variables.checked_mul(hops).ok_or_else(|| {
            LeibnizError::validation("monotonic basin hopping work arithmetic overflowed")
        })?;
        validate_evaluations("monotonic basin hopping perturbation", perturbation_work)?;

        let iterations = inner.iterations.checked_mul(hops).ok_or_else(|| {
            LeibnizError::validation(
                "monotonic basin hopping inner-iteration work arithmetic overflowed",
            )
        })?;
        let evaluations = inner.evaluations.checked_mul(hops).ok_or_else(|| {
            LeibnizError::validation(
                "monotonic basin hopping inner-evaluation work arithmetic overflowed",
            )
        })?;
        self.validate_solver_work(
            "monotonic basin hopping inner-solver aggregate",
            iterations,
            evaluations,
        )
    }

    /// Validate a solver-declared work bound before it is composed by a
    /// meta-optimizer.
    pub fn validate_solver_work(
        self,
        label: &str,
        iterations: usize,
        evaluations: usize,
    ) -> LeibnizResult<OptimizationWork> {
        if iterations == 0 || iterations > MAX_OPTIMIZATION_ITERATIONS {
            return Err(LeibnizError::validation(format!(
                "{label} iteration work must be in 1..={MAX_OPTIMIZATION_ITERATIONS}, got {iterations}"
            )));
        }
        if evaluations == 0 {
            return Err(LeibnizError::validation(format!(
                "{label} evaluation work must be positive"
            )));
        }
        validate_evaluations(label, evaluations)?;
        Ok(OptimizationWork {
            iterations,
            evaluations,
        })
    }
}

fn validate_evaluations(label: &str, evaluations: usize) -> LeibnizResult<()> {
    if evaluations > MAX_OPTIMIZATION_EVALUATIONS {
        return Err(LeibnizError::validation(format!(
            "{label} evaluation work {evaluations} exceeds ceiling {MAX_OPTIMIZATION_EVALUATIONS}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sqp_work_charges_accepted_equality_jacobian_pass() {
        let work = OptimizationWorkBudget
            .sqp_work(1, 1, 0, 1, 1)
            .expect("bounded one-iteration SQP work should validate");

        assert_eq!(work.evaluations(), 11);
    }
}
