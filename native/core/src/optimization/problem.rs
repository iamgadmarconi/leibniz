use super::de::{DeOptions, DeResult, solve_de};
use super::mbh::{MbhOptions, MbhResult, solve_mbh};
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

pub fn solve_problem_sqp<P: OptimizationProblem>(
    problem: &P,
    options: &SqpOptions,
    x0: Option<&[f64]>,
) -> OptimizationResult {
    let owned = problem.clone();
    let owned_eq = problem.clone();
    let owned_ineq = problem.clone();
    let initial_guess = x0.map_or_else(|| problem.initial_guess(), |x| x.to_vec());
    let mut nlp = NlpProblem {
        n: problem.dimension(),
        f: Box::new(move |x: &[f64]| owned.objective(x)),
        c_eq: Box::new(move |x: &[f64]| owned_eq.equality_constraints(x)),
        m_eq: problem.n_equality_constraints(),
        c_ineq: Box::new(move |x: &[f64]| owned_ineq.inequality_constraints(x)),
        m_ineq: problem.n_inequality_constraints(),
        bounds: problem.bounds(),
    };
    solve(&mut nlp, &initial_guess, options)
}

pub fn solve_problem_mbh<P: OptimizationProblem>(
    problem: &P,
    options: &MbhOptions,
    x0: Option<&[f64]>,
) -> MbhResult {
    let owned = problem.clone();
    let owned_eq = problem.clone();
    let owned_ineq = problem.clone();
    let initial_guess = x0.map_or_else(|| problem.initial_guess(), |x| x.to_vec());
    let mut nlp = NlpProblem {
        n: problem.dimension(),
        f: Box::new(move |x: &[f64]| owned.objective(x)),
        c_eq: Box::new(move |x: &[f64]| owned_eq.equality_constraints(x)),
        m_eq: problem.n_equality_constraints(),
        c_ineq: Box::new(move |x: &[f64]| owned_ineq.inequality_constraints(x)),
        m_ineq: problem.n_inequality_constraints(),
        bounds: problem.bounds(),
    };
    solve_mbh(&mut nlp, &initial_guess, options)
}

pub fn solve_problem_de<P: OptimizationProblem>(problem: &P, options: &DeOptions) -> DeResult {
    let owned = problem.clone();
    solve_de(
        move |x: &[f64]| owned.objective(x),
        &problem.bounds(),
        options,
    )
}
