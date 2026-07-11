/// Solver traits (PaGMO UDA equivalent).
///
/// All optimization algorithms implement `NlpSolver`, providing a unified
/// interface regardless of whether the underlying method is local (SQP),
/// global (DE), or a meta-algorithm (MBH). This mirrors PaGMO's single
/// `evolve(population)` interface for all UDAs.
use super::de::{self, DeOptions};
use super::{
    budget::{OptimizationWork, OptimizationWorkBudget},
    mbh::{self, MbhOptions},
    sqp::{self, NlpProblem},
    types::{OptimizationResult, SqpOptions},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Unified optimization algorithm interface (PaGMO UDA equivalent).
///
/// Both local and global solvers implement this trait, mirroring PaGMO's single
/// `evolve(population)` interface for all UDAs. The name is intent-neutral on
/// purpose: `x0` is only a *hint*. Local methods (SQP) start from it, whereas
/// global methods (DE) legitimately ignore it and initialize from the problem
/// bounds — so the interface does not promise that `x0` is honored.
pub trait NlpSolver {
    /// Solve `problem`. `x0` is a starting-point hint; global solvers may
    /// disregard it (see the impl for `DeSolver`).
    ///
    /// Validation, work-budget, and adapter failures are returned as errors;
    /// an `OptimizationResult` represents an executed numerical solve only.
    fn solve_local(
        &self,
        problem: &mut NlpProblem<'_>,
        x0: &[f64],
    ) -> LeibnizResult<OptimizationResult>;

    /// Declare a validated upper bound for one invocation on this problem
    /// shape. MBH requires this contract before it can multiply the wrapped
    /// solver's work by its hop count.
    fn work_for_problem(
        &self,
        _variables: usize,
        _equality_constraints: usize,
        _inequality_constraints: usize,
    ) -> LeibnizResult<OptimizationWork> {
        Err(LeibnizError::validation(
            "NLP solver must declare bounded iteration and evaluation work before use inside a meta-optimizer",
        ))
    }
}

/// SQP wrapped as an [`NlpSolver`].
pub struct SqpSolver {
    pub options: SqpOptions,
}

impl NlpSolver for SqpSolver {
    fn solve_local(
        &self,
        problem: &mut NlpProblem<'_>,
        x0: &[f64],
    ) -> LeibnizResult<OptimizationResult> {
        if x0.len() != problem.n {
            return Err(LeibnizError::dimension_mismatch(
                "SQP initial guess",
                problem.n,
                x0.len(),
            ));
        }
        if let Some((index, value)) = x0
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "SQP initial guess component {index} must be finite, got {value}"
            )));
        }
        self.options
            .validate_for_problem(problem.n, problem.m_eq, problem.m_ineq)?;
        Ok(sqp::solve(problem, x0, &self.options))
    }

    fn work_for_problem(
        &self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<OptimizationWork> {
        self.options
            .work_for_problem(variables, equality_constraints, inequality_constraints)
    }
}

/// MBH wrapped as an [`NlpSolver`], composing an inner [`NlpSolver`] with
/// basin-hopping restarts. This lets callers that accept `&dyn NlpSolver`
/// transparently use global search.
pub struct MbhSolver<'a> {
    pub options: MbhOptions,
    pub inner: &'a dyn NlpSolver,
}

impl NlpSolver for MbhSolver<'_> {
    fn solve_local(
        &self,
        problem: &mut NlpProblem<'_>,
        x0: &[f64],
    ) -> LeibnizResult<OptimizationResult> {
        let result = mbh::solve_mbh(self.inner, problem, x0, &self.options)?;
        // Evaluate constraints at the best solution so callers can inspect them
        let constraints = {
            let mut c = (problem.c_eq)(&result.x);
            c.extend((problem.c_ineq)(&result.x));
            c
        };
        Ok(OptimizationResult {
            x: result.x,
            f: result.f,
            constraints,
            iterations: result.iterations,
            f_evals: result.f_evals,
            termination: result.termination,
        })
    }

    fn work_for_problem(
        &self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<OptimizationWork> {
        self.options.work_for_problem(
            self.inner,
            variables,
            equality_constraints,
            inequality_constraints,
        )
    }
}

/// DE wrapped as an [`NlpSolver`]. The `x0` parameter is ignored — DE
/// initializes a random population within the problem bounds, matching
/// PaGMO's unified `evolve` interface where global solvers simply
/// disregard the starting point.
pub struct DeSolver {
    pub options: DeOptions,
}

impl NlpSolver for DeSolver {
    fn solve_local(
        &self,
        problem: &mut NlpProblem<'_>,
        _x0: &[f64],
    ) -> LeibnizResult<OptimizationResult> {
        let result = de::solve_de(&mut *problem.f, &problem.bounds, &self.options)?;
        let mut constraints = (problem.c_eq)(&result.x);
        constraints.extend((problem.c_ineq)(&result.x));
        Ok(OptimizationResult {
            x: result.x,
            f: result.f,
            constraints,
            iterations: result.generations,
            f_evals: result.f_evals,
            termination: result.termination,
        })
    }

    fn work_for_problem(
        &self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<OptimizationWork> {
        if equality_constraints != 0 || inequality_constraints != 0 {
            return Err(LeibnizError::validation(
                "differential evolution's raw objective solver cannot declare constrained NLP work",
            ));
        }
        let population = self
            .options
            .validated_population_size_for_dimension(variables)?;
        OptimizationWorkBudget.de_work(variables, population, self.options.generations)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::optimization::Bounds;

    fn scalar_problem() -> NlpProblem<'static> {
        NlpProblem::new(
            1,
            Box::new(|x| x[0] * x[0]),
            Box::new(|_| Vec::new()),
            0,
            Box::new(|_| Vec::new()),
            0,
            vec![Bounds {
                lower: -1.0,
                upper: 1.0,
            }],
        )
        .expect("scalar test problem should validate")
    }

    #[test]
    fn sqp_adapter_returns_initial_guess_dimension_error() {
        let mut problem = scalar_problem();
        let solver = SqpSolver {
            options: SqpOptions::default(),
        };

        let Err(error) = solver.solve_local(&mut problem, &[]) else {
            panic!("an invalid SQP initial-guess shape must fail");
        };

        assert!(error.to_string().contains("SQP initial guess"));
    }

    #[test]
    fn de_adapter_propagates_option_validation_error() {
        let mut problem = scalar_problem();
        let solver = DeSolver {
            options: DeOptions {
                generations: 0,
                ..DeOptions::default()
            },
        };

        let Err(error) = solver.solve_local(&mut problem, &[0.0]) else {
            panic!("invalid DE options must fail at the adapter boundary");
        };

        assert!(error.to_string().contains("generations must be positive"));
    }

    #[test]
    fn mbh_adapter_propagates_work_budget_validation_error() {
        let mut problem = scalar_problem();
        let inner = SqpSolver {
            options: SqpOptions::default(),
        };
        let solver = MbhSolver {
            options: MbhOptions {
                max_hops: 0,
                ..MbhOptions::default()
            },
            inner: &inner,
        };

        let Err(error) = solver.solve_local(&mut problem, &[0.0]) else {
            panic!("invalid MBH work options must fail at the adapter boundary");
        };

        assert!(error.to_string().contains("max_hops must be positive"));
    }
}
