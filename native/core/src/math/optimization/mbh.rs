/// Monotonic Basin Hopping -- a meta-algorithm that wraps a local optimizer
/// with random perturbation restarts.
///
/// Based on PaGMO's generalized MBH (pagmo::mbh):
///   1. Perturb the current best solution within a neighborhood.
///   2. Run the inner optimizer from the perturbed point.
///   3. Keep the result only if it improves on the current best
///      (using feasibility-first comparison for constrained problems).
///   4. Stop after `stop` consecutive non-improvements.
use super::rng::Rng;
use super::{
    budget::{OptimizationWork, OptimizationWorkBudget},
    solver::NlpSolver,
    sqp::NlpProblem,
    types::{OptimizationResult, TerminationReason, validate_result_payload},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Default xorshift64 seed used when `MbhOptions::seed == 0`.
const MBH_DEFAULT_SEED: u64 = 0xa076_1d64_78bd_642f;

/// Configuration for Monotonic Basin Hopping.
#[derive(Debug, Clone)]
pub struct MbhOptions {
    /// Number of consecutive inner-optimizer runs with no improvement
    /// before stopping (PaGMO default: 5).
    pub stop: usize,
    /// Absolute number of inner solves, including the initial solve.
    pub max_hops: usize,
    /// Perturbation fraction relative to bounds width (0, 1].
    /// Each component is perturbed by `perturb * (ub - lb)`.
    pub perturb: f64,
    /// Constraint violation tolerance for feasibility comparison.
    pub constraint_tolerance: f64,
    /// Random seed. 0 = use default.
    pub seed: u64,
}

impl Default for MbhOptions {
    fn default() -> Self {
        Self {
            stop: 5,
            max_hops: 1_000,
            perturb: 0.01,
            constraint_tolerance: 1.0e-6,
            seed: 0,
        }
    }
}

impl MbhOptions {
    pub(crate) fn validate_values(&self) -> LeibnizResult<()> {
        if self.stop == 0 {
            return Err(LeibnizError::validation(
                "monotonic basin hopping stop count must be positive",
            ));
        }
        if self.max_hops == 0 {
            return Err(LeibnizError::validation(
                "monotonic basin hopping max_hops must be positive",
            ));
        }
        if !self.perturb.is_finite() || self.perturb <= 0.0 || self.perturb > 1.0 {
            return Err(LeibnizError::validation(format!(
                "monotonic basin hopping perturbation must be finite and in (0, 1], got {}",
                self.perturb
            )));
        }
        if !self.constraint_tolerance.is_finite() || self.constraint_tolerance < 0.0 {
            return Err(LeibnizError::validation(format!(
                "monotonic basin hopping constraint tolerance must be finite and nonnegative, \
                 got {}",
                self.constraint_tolerance
            )));
        }
        Ok(())
    }

    pub(crate) fn work_for_problem(
        &self,
        inner: &dyn NlpSolver,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<OptimizationWork> {
        self.validate_values()?;
        let inner_work =
            inner.work_for_problem(variables, equality_constraints, inequality_constraints)?;
        OptimizationWorkBudget.mbh_work(
            variables,
            equality_constraints,
            inequality_constraints,
            self.max_hops,
            inner_work,
        )
    }

    fn validate(
        &self,
        inner: &dyn NlpSolver,
        problem: &NlpProblem<'_>,
        x0: &[f64],
    ) -> LeibnizResult<OptimizationWork> {
        self.validate_values()?;
        let inner_work = inner.work_for_problem(problem.n, problem.m_eq, problem.m_ineq)?;
        OptimizationWorkBudget.mbh_work(
            problem.n,
            problem.m_eq,
            problem.m_ineq,
            self.max_hops,
            inner_work,
        )?;
        if problem.n == 0 {
            return Err(LeibnizError::validation(
                "monotonic basin hopping requires at least one decision variable",
            ));
        }
        if x0.len() != problem.n {
            return Err(LeibnizError::dimension_mismatch(
                "monotonic basin hopping initial guess",
                problem.n,
                x0.len(),
            ));
        }
        if problem.bounds.len() != problem.n {
            return Err(LeibnizError::dimension_mismatch(
                "monotonic basin hopping bounds",
                problem.n,
                problem.bounds.len(),
            ));
        }
        problem.m_eq.checked_add(problem.m_ineq).ok_or_else(|| {
            LeibnizError::validation("monotonic basin hopping declared constraint count overflows")
        })?;
        for (index, (value, bound)) in x0
            .iter()
            .copied()
            .zip(problem.bounds.iter().copied())
            .enumerate()
        {
            if !bound.lower.is_finite() || !bound.upper.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "monotonic basin hopping bound {index} must be finite"
                )));
            }
            if bound.lower > bound.upper || !(bound.upper - bound.lower).is_finite() {
                return Err(LeibnizError::validation(format!(
                    "monotonic basin hopping bound {index} must have finite ordered width"
                )));
            }
            if !value.is_finite() || value < bound.lower || value > bound.upper {
                return Err(LeibnizError::validation(format!(
                    "monotonic basin hopping initial decision {index}={value} must be finite and \
                     inside [{}, {}]",
                    bound.lower, bound.upper
                )));
            }
        }
        Ok(inner_work)
    }
}

/// Result of an MBH run.
#[derive(Debug, Clone)]
pub struct MbhResult {
    /// Best decision variables found.
    pub x: Vec<f64>,
    /// Objective value at best solution.
    pub f: f64,
    /// Constraint violation norm at best solution (0.0 = feasible).
    pub constraint_violation: f64,
    /// Total number of inner optimizer calls (hops).
    pub hops: usize,
    /// Total inner-solver iterations across all hops.
    pub iterations: usize,
    /// Total objective function evaluations across all hops.
    pub f_evals: usize,
    /// Outer basin-search termination reason.
    pub termination: TerminationReason,
    /// Termination of the inner solve that produced the retained incumbent.
    /// This is independent of the outer MBH termination reason.
    pub incumbent_termination: TerminationReason,
}

/// Compute total constraint violation from an inner solver result.
///
/// Equality constraints (first `m_eq`) use absolute value; inequality
/// constraints use max(0, c_i).  Values within `c_tol` are treated as
/// satisfied.
fn constraint_violation(
    result: &OptimizationResult,
    m_eq: usize,
    c_tol: f64,
) -> LeibnizResult<f64> {
    let mut cv = 0.0;
    for (i, &c) in result.constraints.iter().enumerate() {
        let v = if i < m_eq { c.abs() } else { c.max(0.0) };
        if v > c_tol {
            cv += v;
            if !cv.is_finite() {
                return Err(LeibnizError::runtime(
                    "monotonic basin hopping constraint violation overflowed",
                ));
            }
        }
    }
    Ok(cv)
}

/// PaGMO-style feasibility-first comparison (`compare_fc`).
///
/// Returns `true` if the candidate is strictly better than the incumbent:
///   - feasible beats infeasible regardless of objective
///   - both feasible: lower objective wins
///   - both infeasible: lower total constraint violation wins
fn is_improvement(
    candidate_f: f64,
    candidate_cv: f64,
    incumbent_f: f64,
    incumbent_cv: f64,
) -> bool {
    let cand_feas = candidate_cv == 0.0;
    let inc_feas = incumbent_cv == 0.0;
    match (cand_feas, inc_feas) {
        (true, false) => true,
        (false, true) => false,
        (true, true) => candidate_f < incumbent_f,
        (false, false) => candidate_cv < incumbent_cv,
    }
}

/// Run Monotonic Basin Hopping with a pluggable inner optimizer.
///
/// `inner`:   local solver used at each hop (e.g. `SqpSolver`).
/// `problem`: NLP problem definition (objective, constraints, bounds).
///            The problem is mutably borrowed because closures may carry state.
/// `x0`:      initial guess for the first hop.
/// `options`:  MBH configuration.
pub fn solve_mbh(
    inner: &dyn NlpSolver,
    problem: &mut NlpProblem<'_>,
    x0: &[f64],
    options: &MbhOptions,
) -> LeibnizResult<MbhResult> {
    let n = problem.n;
    let inner_work = options.validate(inner, problem, x0)?;

    let c_tol = options.constraint_tolerance;
    let mut rng = Rng::new_with_default(options.seed, MBH_DEFAULT_SEED);

    // Run the first local solve from x0
    let first = inner.solve_local(problem, x0)?;
    validate_result_payload(
        &first,
        n,
        problem.m_eq,
        problem.m_ineq,
        &problem.bounds,
        "monotonic basin hopping initial inner solve",
    )?;
    validate_inner_work(
        &first,
        inner_work,
        "monotonic basin hopping initial inner solve",
    )?;
    let mut best_x = first.x.clone();
    let mut best_f = first.f;
    let mut best_cv = constraint_violation(&first, problem.m_eq, c_tol)?;
    let mut incumbent_termination = first.termination;
    let mut total_iterations = first.iterations;
    let mut total_f_evals = first.f_evals;
    let mut hops = 1usize;
    let mut consecutive_failures = 0usize;

    while consecutive_failures < options.stop && hops < options.max_hops {
        // Perturb the current best within bounds
        let mut perturbed = vec![0.0; n];
        for d in 0..n {
            let lb = problem.bounds[d].lower;
            let ub = problem.bounds[d].upper;
            let width = ub - lb;
            let half = options.perturb * width;
            let lo = (best_x[d] - half).max(lb);
            let hi = (best_x[d] + half).min(ub);
            perturbed[d] = rng.uniform_range(lo, hi);
            if !perturbed[d].is_finite() {
                return Err(LeibnizError::runtime(format!(
                    "monotonic basin hopping produced non-finite perturbed decision {d}"
                )));
            }
        }

        let result = inner.solve_local(problem, &perturbed)?;
        validate_result_payload(
            &result,
            n,
            problem.m_eq,
            problem.m_ineq,
            &problem.bounds,
            "monotonic basin hopping inner solve",
        )?;
        validate_inner_work(&result, inner_work, "monotonic basin hopping inner solve")?;
        total_iterations = total_iterations
            .checked_add(result.iterations)
            .ok_or_else(|| {
                LeibnizError::runtime("monotonic basin hopping iteration count overflowed")
            })?;
        total_f_evals = total_f_evals.checked_add(result.f_evals).ok_or_else(|| {
            LeibnizError::runtime("monotonic basin hopping evaluation count overflowed")
        })?;
        hops = hops
            .checked_add(1)
            .ok_or_else(|| LeibnizError::runtime("monotonic basin hopping hop count overflowed"))?;

        let candidate_cv = constraint_violation(&result, problem.m_eq, c_tol)?;
        if is_improvement(result.f, candidate_cv, best_f, best_cv) {
            best_f = result.f;
            best_cv = candidate_cv;
            best_x = result.x;
            incumbent_termination = result.termination;
            consecutive_failures = 0;
        } else {
            consecutive_failures = consecutive_failures.checked_add(1).ok_or_else(|| {
                LeibnizError::runtime("monotonic basin hopping failure count overflowed")
            })?;
        }
    }

    let termination = if consecutive_failures >= options.stop {
        TerminationReason::Stagnated
    } else {
        TerminationReason::MaxIterations
    };
    Ok(MbhResult {
        x: best_x,
        f: best_f,
        constraint_violation: best_cv,
        hops,
        iterations: total_iterations,
        f_evals: total_f_evals,
        termination,
        incumbent_termination,
    })
}

fn validate_inner_work(
    result: &OptimizationResult,
    budget: OptimizationWork,
    label: &str,
) -> LeibnizResult<()> {
    if result.iterations > budget.iterations() || result.f_evals > budget.evaluations() {
        return Err(LeibnizError::runtime(format!(
            "{label} exceeded its declared work bound: iterations {}/{}, evaluations {}/{}",
            result.iterations,
            budget.iterations(),
            result.f_evals,
            budget.evaluations(),
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::{
        cell::{Cell, RefCell},
        collections::VecDeque,
    };

    use super::*;
    use crate::math::optimization::{
        solver::SqpSolver,
        types::{Bounds, SqpOptions},
    };

    struct ScriptedSolver {
        results: RefCell<VecDeque<OptimizationResult>>,
    }

    struct AlwaysImprovingSolver {
        calls: Cell<usize>,
    }

    struct MaximumIterationSolver {
        calls: Cell<usize>,
    }

    impl NlpSolver for MaximumIterationSolver {
        fn solve_local(
            &self,
            _problem: &mut NlpProblem<'_>,
            _x0: &[f64],
        ) -> LeibnizResult<OptimizationResult> {
            self.calls.set(self.calls.get() + 1);
            Ok(scripted_result(
                vec![0.0],
                0.0,
                vec![],
                TerminationReason::Converged,
            ))
        }

        fn work_for_problem(
            &self,
            _variables: usize,
            _equality_constraints: usize,
            _inequality_constraints: usize,
        ) -> LeibnizResult<OptimizationWork> {
            OptimizationWorkBudget.validate_solver_work(
                "maximum-iteration test solver",
                crate::math::optimization::budget::MAX_OPTIMIZATION_ITERATIONS,
                1,
            )
        }
    }

    impl NlpSolver for AlwaysImprovingSolver {
        fn solve_local(
            &self,
            _problem: &mut NlpProblem<'_>,
            _x0: &[f64],
        ) -> LeibnizResult<OptimizationResult> {
            let call = self.calls.get();
            self.calls.set(call + 1);
            Ok(scripted_result(
                vec![0.0],
                -(call as f64),
                vec![],
                TerminationReason::Converged,
            ))
        }

        fn work_for_problem(
            &self,
            _variables: usize,
            _equality_constraints: usize,
            _inequality_constraints: usize,
        ) -> LeibnizResult<OptimizationWork> {
            OptimizationWorkBudget.validate_solver_work("scripted improving solver", 1, 1)
        }
    }

    impl ScriptedSolver {
        fn new(results: impl IntoIterator<Item = OptimizationResult>) -> Self {
            Self {
                results: RefCell::new(results.into_iter().collect()),
            }
        }
    }

    impl NlpSolver for ScriptedSolver {
        fn solve_local(
            &self,
            _problem: &mut NlpProblem<'_>,
            _x0: &[f64],
        ) -> LeibnizResult<OptimizationResult> {
            Ok(self
                .results
                .borrow_mut()
                .pop_front()
                .expect("test solver script must cover every requested hop"))
        }

        fn work_for_problem(
            &self,
            _variables: usize,
            _equality_constraints: usize,
            _inequality_constraints: usize,
        ) -> LeibnizResult<OptimizationWork> {
            OptimizationWorkBudget.validate_solver_work("scripted solver", 1, 1)
        }
    }

    fn scripted_result(
        x: Vec<f64>,
        f: f64,
        constraints: Vec<f64>,
        termination: TerminationReason,
    ) -> OptimizationResult {
        OptimizationResult {
            x,
            f,
            constraints,
            iterations: 1,
            f_evals: 1,
            termination,
        }
    }

    fn constrained_problem() -> NlpProblem<'static> {
        NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0] * x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|x: &[f64]| vec![x[0] - 0.5]),
            m_ineq: 1,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        }
    }

    #[test]
    fn mbh_sphere_function() {
        let n = 3;
        let bounds = vec![Bounds::new(-5.0, 5.0); n];

        let mut problem = NlpProblem {
            n,
            f: Box::new(|x: &[f64]| x.iter().map(|v| v * v).sum()),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: bounds.clone(),
        };

        let sqp = SqpSolver {
            options: SqpOptions {
                max_iterations: 50,
                ..SqpOptions::default()
            },
        };
        let x0 = vec![3.0, -4.0, 2.0];
        let opts = MbhOptions {
            stop: 3,
            perturb: 0.1,
            seed: 42,
            ..Default::default()
        };

        let result =
            solve_mbh(&sqp, &mut problem, &x0, &opts).expect("valid MBH problem should solve");
        assert!(result.f < 0.01, "MBH sphere f={}", result.f);
        assert!(result.hops >= 2, "should have done multiple hops");
    }

    #[test]
    fn mbh_retains_finite_step_too_small_incumbent_without_promoting_convergence() {
        let solver = ScriptedSolver::new([scripted_result(
            vec![0.0],
            0.0,
            vec![-0.5],
            TerminationReason::StepTooSmall,
        )]);
        let result = solve_mbh(
            &solver,
            &mut constrained_problem(),
            &[0.0],
            &MbhOptions {
                stop: 1,
                max_hops: 1,
                ..MbhOptions::default()
            },
        )
        .expect("a finite nonconverged incumbent should remain reportable");
        assert_eq!(result.x, vec![0.0]);
        assert_eq!(
            result.incumbent_termination,
            TerminationReason::StepTooSmall
        );
        assert_eq!(result.termination, TerminationReason::MaxIterations);
    }

    #[test]
    fn mbh_retains_finite_max_iteration_incumbent_without_promoting_convergence() {
        let solver = ScriptedSolver::new([scripted_result(
            vec![0.25],
            0.0625,
            vec![-0.25],
            TerminationReason::MaxIterations,
        )]);
        let result = solve_mbh(
            &solver,
            &mut constrained_problem(),
            &[0.25],
            &MbhOptions {
                stop: 1,
                max_hops: 1,
                ..MbhOptions::default()
            },
        )
        .expect("a finite iteration-exhausted incumbent should remain reportable");

        assert_eq!(result.x, vec![0.25]);
        assert_eq!(result.f, 0.0625);
        assert_eq!(
            result.incumbent_termination,
            TerminationReason::MaxIterations
        );
        assert_eq!(result.termination, TerminationReason::MaxIterations);
    }

    #[test]
    fn h071_rejects_invalid_input_and_initial_inner_results() {
        let options = MbhOptions {
            stop: 1,
            ..Default::default()
        };
        for first in [
            scripted_result(vec![], 0.0, vec![0.0], TerminationReason::Converged),
            scripted_result(vec![0.0], f64::NAN, vec![0.0], TerminationReason::Converged),
            scripted_result(vec![0.0], 0.0, vec![], TerminationReason::Converged),
            scripted_result(vec![0.0], 0.0, vec![f64::NAN], TerminationReason::Converged),
        ] {
            let solver = ScriptedSolver::new([first]);
            assert!(
                solve_mbh(&solver, &mut constrained_problem(), &[0.0], &options).is_err(),
                "MBH must reject a malformed initial inner result"
            );
        }

        let solver = ScriptedSolver::new([]);
        for (x0, options) in [
            (
                vec![],
                MbhOptions {
                    stop: 1,
                    ..Default::default()
                },
            ),
            (
                vec![0.0],
                MbhOptions {
                    stop: 0,
                    ..Default::default()
                },
            ),
            (
                vec![0.0],
                MbhOptions {
                    perturb: f64::NAN,
                    ..Default::default()
                },
            ),
        ] {
            assert!(solve_mbh(&solver, &mut constrained_problem(), &x0, &options).is_err());
        }
    }

    #[test]
    fn better_nonconverged_later_hop_replaces_incumbent_without_claiming_convergence() {
        let incumbent =
            scripted_result(vec![0.25], 10.0, vec![-0.25], TerminationReason::Converged);
        let better_nonconverged =
            scripted_result(vec![0.0], 1.0, vec![-0.5], TerminationReason::MaxIterations);
        let solver = ScriptedSolver::new([incumbent, better_nonconverged]);
        let result = solve_mbh(
            &solver,
            &mut constrained_problem(),
            &[0.25],
            &MbhOptions {
                stop: 1,
                max_hops: 2,
                seed: 7,
                ..Default::default()
            },
        )
        .expect("a finite better nonconverged hop should remain reportable");
        assert_eq!(result.x, vec![0.0]);
        assert_eq!(result.f, 1.0);
        assert_eq!(
            result.incumbent_termination,
            TerminationReason::MaxIterations
        );
        assert_eq!(result.termination, TerminationReason::MaxIterations);
    }

    #[test]
    fn mbh_always_terminates_at_explicit_hop_budget() {
        let solver = AlwaysImprovingSolver {
            calls: Cell::new(0),
        };
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };
        let result = solve_mbh(
            &solver,
            &mut problem,
            &[0.0],
            &MbhOptions {
                stop: 1,
                max_hops: 4,
                perturb: 0.1,
                constraint_tolerance: 0.0,
                seed: 7,
            },
        )
        .expect("an always-improving solver must stop at the absolute hop budget");

        assert_eq!(result.hops, 4);
        assert_eq!(result.iterations, 4);
        assert_eq!(solver.calls.get(), 4);
        assert_eq!(result.f, -3.0);
        assert_eq!(result.termination, TerminationReason::MaxIterations);
        assert_eq!(result.incumbent_termination, TerminationReason::Converged);
    }

    #[test]
    fn mbh_rejects_hop_count_above_shared_budget_before_inner_solve() {
        let solver = AlwaysImprovingSolver {
            calls: Cell::new(0),
        };
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };
        let options = MbhOptions {
            max_hops: crate::math::optimization::budget::MAX_OPTIMIZATION_HOPS + 1,
            ..Default::default()
        };

        let error = solve_mbh(&solver, &mut problem, &[0.0], &options)
            .expect_err("oversized hop work must fail before the first inner solve");

        assert!(error.to_string().contains("max_hops"));
        assert_eq!(solver.calls.get(), 0);
    }

    #[test]
    fn mbh_charges_declared_inner_iteration_work_before_the_first_hop() {
        let solver = MaximumIterationSolver {
            calls: Cell::new(0),
        };
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };

        let error = solve_mbh(
            &solver,
            &mut problem,
            &[0.0],
            &MbhOptions {
                stop: 1,
                max_hops: 2,
                ..MbhOptions::default()
            },
        )
        .expect_err("two maximum-sized inner solves must exceed the aggregate iteration budget");

        assert!(error.to_string().contains("inner-solver aggregate"));
        assert_eq!(solver.calls.get(), 0);
    }

    #[test]
    fn mbh_rejects_inner_results_that_exceed_the_declared_work_bound() {
        let mut oversized =
            scripted_result(vec![0.0], 0.0, vec![-0.5], TerminationReason::Converged);
        oversized.iterations = 2;
        let solver = ScriptedSolver::new([oversized]);

        let error = solve_mbh(
            &solver,
            &mut constrained_problem(),
            &[0.0],
            &MbhOptions {
                stop: 1,
                max_hops: 1,
                ..MbhOptions::default()
            },
        )
        .expect_err("an inner solver must honor the work bound it declared");

        assert!(
            error
                .to_string()
                .contains("exceeded its declared work bound")
        );
    }
}
