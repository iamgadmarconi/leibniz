use super::de::{DeOptions, DeResult, solve_de};
use super::mbh::{MbhOptions, MbhResult, solve_mbh};
use super::solver::LocalSolver;
use super::sqp::{NlpProblem, solve};
use super::types::{Bounds, OptimizationResult, SqpOptions};

pub trait OptimizationProblem: Clone + Send + Sync + 'static {
    fn dimension(&self) -> usize;
    fn bounds(&self) -> Vec<Bounds>;
    fn initial_guess(&self) -> Vec<f64>;
    fn objective(&self, x: &[f64]) -> f64;
    fn n_equality_constraints(&self) -> usize {
        0
    }
    fn equality_constraints(&self, _x: &[f64]) -> Vec<f64> {
        vec![]
    }
    fn n_inequality_constraints(&self) -> usize {
        0
    }
    fn inequality_constraints(&self, _x: &[f64]) -> Vec<f64> {
        vec![]
    }
}

/// Build an `NlpProblem` from an `OptimizationProblem` by cloning the problem
/// into boxed closures.
fn build_nlp<P: OptimizationProblem>(problem: &P) -> NlpProblem<'static> {
    let obj = problem.clone();
    let eq = problem.clone();
    let ineq = problem.clone();
    NlpProblem {
        n: problem.dimension(),
        f: Box::new(move |x: &[f64]| obj.objective(x)),
        c_eq: Box::new(move |x: &[f64]| eq.equality_constraints(x)),
        m_eq: problem.n_equality_constraints(),
        c_ineq: Box::new(move |x: &[f64]| ineq.inequality_constraints(x)),
        m_ineq: problem.n_inequality_constraints(),
        bounds: problem.bounds(),
    }
}

pub fn solve_problem_sqp<P: OptimizationProblem>(
    problem: &P,
    options: &SqpOptions,
    x0: Option<&[f64]>,
) -> OptimizationResult {
    let initial_guess = x0.map_or_else(|| problem.initial_guess(), |x| x.to_vec());
    let mut nlp = build_nlp(problem);
    solve(&mut nlp, &initial_guess, options)
}

pub fn solve_problem_mbh<P: OptimizationProblem>(
    problem: &P,
    inner: &dyn LocalSolver,
    options: &MbhOptions,
    x0: Option<&[f64]>,
) -> MbhResult {
    let initial_guess = x0.map_or_else(|| problem.initial_guess(), |x| x.to_vec());
    let mut nlp = build_nlp(problem);
    solve_mbh(inner, &mut nlp, &initial_guess, options)
}

pub fn solve_problem_de<P: OptimizationProblem>(problem: &P, options: &DeOptions) -> DeResult {
    let owned = problem.clone();
    solve_de(
        move |x: &[f64]| owned.objective(x),
        &problem.bounds(),
        options,
    )
}
