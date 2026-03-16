/// Solver traits (PaGMO UDA equivalent).
///
/// `LocalSolver` abstracts any algorithm that refines a single starting point
/// toward a local minimum. This lets meta-algorithms like MBH accept pluggable
/// inner solvers rather than being hardcoded to a specific one.
use super::sqp::{self, NlpProblem};
use super::types::{OptimizationResult, SqpOptions};

/// A local optimization algorithm that refines a starting point `x0` on an NLP.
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
