/// Solver traits (PaGMO UDA equivalent).
///
/// All optimization algorithms implement `LocalSolver`, providing a unified
/// interface regardless of whether the underlying method is local (SQP),
/// global (DE), or a meta-algorithm (MBH). This mirrors PaGMO's single
/// `evolve(population)` interface for all UDAs.
use super::de::{self, DeOptions};
use super::mbh::{self, MbhOptions};
use super::sqp::{self, NlpProblem};
use super::types::{OptimizationResult, SqpOptions, TerminationReason};

/// Unified optimization algorithm interface (PaGMO UDA equivalent).
///
/// Both local and global solvers implement this trait. Global solvers
/// may ignore `x0` and initialize from the problem bounds instead.
pub trait LocalSolver {
    fn solve_local(&self, problem: &mut NlpProblem<'_>, x0: &[f64]) -> OptimizationResult;
}

/// SQP wrapped as a `LocalSolver`.
pub struct SqpSolver {
    pub options: SqpOptions,
}

impl LocalSolver for SqpSolver {
    fn solve_local(&self, problem: &mut NlpProblem<'_>, x0: &[f64]) -> OptimizationResult {
        sqp::solve(problem, x0, &self.options)
    }
}

/// MBH wrapped as a `LocalSolver`, composing an inner `LocalSolver` with
/// basin-hopping restarts. This lets callers that accept `&dyn LocalSolver`
/// transparently use global search.
pub struct MbhSolver<'a> {
    pub options: MbhOptions,
    pub inner: &'a dyn LocalSolver,
}

impl LocalSolver for MbhSolver<'_> {
    fn solve_local(&self, problem: &mut NlpProblem<'_>, x0: &[f64]) -> OptimizationResult {
        let result = mbh::solve_mbh(self.inner, problem, x0, &self.options);
        // Evaluate constraints at the best solution so callers can inspect them
        let constraints = {
            let mut c = (problem.c_eq)(&result.x);
            c.extend((problem.c_ineq)(&result.x));
            c
        };
        OptimizationResult {
            x: result.x,
            f: result.f,
            constraints,
            iterations: result.hops,
            f_evals: result.f_evals,
            termination: result.termination,
        }
    }
}

/// DE wrapped as a `LocalSolver`. The `x0` parameter is ignored — DE
/// initializes a random population within the problem bounds, matching
/// PaGMO's unified `evolve` interface where global solvers simply
/// disregard the starting point.
pub struct DeSolver {
    pub options: DeOptions,
}

impl LocalSolver for DeSolver {
    fn solve_local(&self, problem: &mut NlpProblem<'_>, _x0: &[f64]) -> OptimizationResult {
        let result = de::solve_de(&mut *problem.f, &problem.bounds, &self.options);
        OptimizationResult {
            x: result.x,
            f: result.f,
            constraints: vec![],
            iterations: result.generations,
            f_evals: result.f_evals,
            termination: result.termination,
        }
    }
}
