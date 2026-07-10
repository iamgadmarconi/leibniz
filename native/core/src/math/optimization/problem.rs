use super::{
    de::{DeOptions, DeResult, solve_de},
    mbh::{MbhOptions, MbhResult, solve_mbh},
    solver::{NlpSolver, SqpSolver},
    sqp::NlpProblem,
    types::{Bounds, OptimizationResult, SqpOptions},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub trait OptimizationProblem: Send + Sync {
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

#[derive(Debug, Clone, Copy)]
struct ProblemShape {
    variables: usize,
    equality_constraints: usize,
    inequality_constraints: usize,
}

impl ProblemShape {
    fn of<P: OptimizationProblem>(problem: &P) -> Self {
        Self {
            variables: problem.dimension(),
            equality_constraints: problem.n_equality_constraints(),
            inequality_constraints: problem.n_inequality_constraints(),
        }
    }
}

/// Build an `NlpProblem` by borrowing the domain problem. Generic adapters do
/// not need three owned clones merely to populate callback closures.
fn build_nlp<'a, P: OptimizationProblem>(
    problem: &'a P,
    shape: ProblemShape,
    bounds: Vec<Bounds>,
) -> LeibnizResult<NlpProblem<'a>> {
    NlpProblem::new(
        shape.variables,
        Box::new(move |x: &[f64]| problem.objective(x)),
        Box::new(move |x: &[f64]| problem.equality_constraints(x)),
        shape.equality_constraints,
        Box::new(move |x: &[f64]| problem.inequality_constraints(x)),
        shape.inequality_constraints,
        bounds,
    )
}

fn initial_guess<P: OptimizationProblem>(
    problem: &P,
    variables: usize,
    supplied: Option<&[f64]>,
) -> LeibnizResult<Vec<f64>> {
    let values = supplied.map_or_else(|| problem.initial_guess(), <[f64]>::to_vec);
    if values.len() != variables {
        return Err(LeibnizError::dimension_mismatch(
            "optimization initial guess",
            variables,
            values.len(),
        ));
    }
    Ok(values)
}

pub fn solve_problem_sqp<P: OptimizationProblem>(
    problem: &P,
    options: &SqpOptions,
    x0: Option<&[f64]>,
) -> LeibnizResult<OptimizationResult> {
    let shape = ProblemShape::of(problem);
    options.validate_for_problem(
        shape.variables,
        shape.equality_constraints,
        shape.inequality_constraints,
    )?;
    let initial_guess = initial_guess(problem, shape.variables, x0)?;
    let mut nlp = build_nlp(problem, shape, problem.bounds())?;
    SqpSolver {
        options: options.clone(),
    }
    .solve_local(&mut nlp, &initial_guess)
}

pub fn solve_problem_mbh<P: OptimizationProblem>(
    problem: &P,
    inner: &dyn NlpSolver,
    options: &MbhOptions,
    x0: Option<&[f64]>,
) -> LeibnizResult<MbhResult> {
    let shape = ProblemShape::of(problem);
    options.work_for_problem(
        inner,
        shape.variables,
        shape.equality_constraints,
        shape.inequality_constraints,
    )?;
    let initial_guess = x0.map_or_else(|| problem.initial_guess(), <[f64]>::to_vec);
    if initial_guess.len() != shape.variables {
        return Err(crate::runtime::errors::LeibnizError::dimension_mismatch(
            "optimization initial guess",
            shape.variables,
            initial_guess.len(),
        ));
    }
    let mut nlp = build_nlp(problem, shape, problem.bounds())?;
    solve_mbh(inner, &mut nlp, &initial_guess, options)
}

pub fn solve_problem_de<P: OptimizationProblem>(
    problem: &P,
    options: &DeOptions,
) -> LeibnizResult<DeResult> {
    let shape = ProblemShape::of(problem);
    if shape.equality_constraints != 0 || shape.inequality_constraints != 0 {
        return Err(LeibnizError::validation(
            "differential evolution's raw objective solver cannot solve a constrained optimization problem",
        ));
    }
    options.validated_population_size_for_dimension(shape.variables)?;
    let bounds = problem.bounds();
    if bounds.len() != shape.variables {
        return Err(LeibnizError::dimension_mismatch(
            "differential evolution problem bounds",
            shape.variables,
            bounds.len(),
        ));
    }
    solve_de(|x: &[f64]| problem.objective(x), &bounds, options)
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;
    use crate::math::optimization::budget::MAX_OPTIMIZATION_VARIABLES;

    /// Intentionally not `Clone`: generic adapters borrow the domain problem.
    struct OversizedProblem {
        materializations: AtomicUsize,
    }

    impl OversizedProblem {
        fn new() -> Self {
            Self {
                materializations: AtomicUsize::new(0),
            }
        }

        fn materialization_count(&self) -> usize {
            self.materializations.load(Ordering::SeqCst)
        }

        fn unexpected_materialization<T>(&self, name: &str) -> T {
            self.materializations.fetch_add(1, Ordering::SeqCst);
            panic!("{name} must not be materialized before the declared shape is budgeted")
        }
    }

    impl OptimizationProblem for OversizedProblem {
        fn dimension(&self) -> usize {
            MAX_OPTIMIZATION_VARIABLES + 1
        }

        fn bounds(&self) -> Vec<Bounds> {
            self.unexpected_materialization("bounds")
        }

        fn initial_guess(&self) -> Vec<f64> {
            self.unexpected_materialization("initial guess")
        }

        fn objective(&self, _x: &[f64]) -> f64 {
            self.unexpected_materialization("objective")
        }
    }

    #[test]
    fn generic_adapters_budget_declared_shape_before_materialization() {
        let sqp_problem = OversizedProblem::new();
        let sqp_error = solve_problem_sqp(&sqp_problem, &SqpOptions::default(), None)
            .expect_err("oversized SQP shape must fail before materialization");
        assert!(sqp_error.to_string().contains("variable count"));
        assert_eq!(sqp_problem.materialization_count(), 0);

        let mbh_problem = OversizedProblem::new();
        let inner = SqpSolver {
            options: SqpOptions::default(),
        };
        let mbh_error = solve_problem_mbh(
            &mbh_problem,
            &inner,
            &MbhOptions {
                max_hops: 1,
                ..MbhOptions::default()
            },
            None,
        )
        .expect_err("oversized MBH shape must fail before materialization");
        assert!(mbh_error.to_string().contains("variable count"));
        assert_eq!(mbh_problem.materialization_count(), 0);

        let de_problem = OversizedProblem::new();
        let de_error = solve_problem_de(&de_problem, &DeOptions::default())
            .expect_err("oversized DE shape must fail before materialization");
        assert!(de_error.to_string().contains("variable count"));
        assert_eq!(de_problem.materialization_count(), 0);
    }

    struct ConstrainedDeProblem {
        materializations: AtomicUsize,
    }

    impl OptimizationProblem for ConstrainedDeProblem {
        fn dimension(&self) -> usize {
            1
        }

        fn bounds(&self) -> Vec<Bounds> {
            self.materializations.fetch_add(1, Ordering::SeqCst);
            panic!("bounds must not be materialized for unsupported constrained DE")
        }

        fn initial_guess(&self) -> Vec<f64> {
            vec![0.0]
        }

        fn objective(&self, x: &[f64]) -> f64 {
            x[0] * x[0]
        }

        fn n_inequality_constraints(&self) -> usize {
            1
        }

        fn inequality_constraints(&self, x: &[f64]) -> Vec<f64> {
            vec![1.0 - x[0]]
        }
    }

    #[test]
    fn generic_de_rejects_constraints_before_bounds_or_objective_work() {
        let problem = ConstrainedDeProblem {
            materializations: AtomicUsize::new(0),
        };
        let error = solve_problem_de(&problem, &DeOptions::default())
            .expect_err("raw-objective DE must not claim success for constrained problems");
        assert!(error.to_string().contains("cannot solve a constrained"));
        assert_eq!(problem.materializations.load(Ordering::SeqCst), 0);
    }
}
