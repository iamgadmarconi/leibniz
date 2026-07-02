/// Solver traits (PaGMO UDA equivalent).
///
/// All optimization algorithms implement `LocalSolver`, providing a unified
/// interface regardless of whether the underlying method is local (SQP),
/// global (DE), or a meta-algorithm (MBH). This mirrors PaGMO's single
/// `evolve(population)` interface for all UDAs.
use super::de::{self, DeOptions};
use super::{
    mbh::{self, MbhOptions},
    sqp::{self, NlpProblem},
    types::{OptimizationResult, SqpOptions},
};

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
    fn solve_local(&self, problem: &mut NlpProblem<'_>, x0: &[f64]) -> OptimizationResult;
}

/// Backward-compatible alias for [`NlpSolver`].
///
/// The trait was originally named `LocalSolver`, which misleadingly implied a
/// local-only contract even though global solvers (`DeSolver`) implement it.
/// The alias keeps existing `&dyn LocalSolver` call sites compiling while new
/// code should prefer [`NlpSolver`].
pub use self::NlpSolver as LocalSolver;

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
