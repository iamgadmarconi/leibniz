use super::{
    bfgs::BfgsHessian,
    finite_diff, line_search, qp,
    types::{Bounds, OptimizationResult, SqpOptions, TerminationReason},
};
/// Sequential Quadratic Programming (SQP) solver.
///
/// Solves:  min  f(x)
///          s.t. c_eq(x)   = 0       (m_eq equality constraints)
///               c_ineq(x) <= 0      (m_ineq inequality constraints)
///               lb <= x <= ub       (box bounds)
///
/// Uses a damped BFGS Hessian approximation, L1 exact penalty merit function,
/// and backtracking line search.
use crate::math::numerics::math::norm;
use crate::{
    math::optimization::budget::OptimizationWorkBudget,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Nonlinear optimization problem definition.
pub struct NlpProblem<'a> {
    /// Number of decision variables.
    pub(crate) n: usize,
    /// Objective function.
    pub(crate) f: Box<dyn FnMut(&[f64]) -> f64 + 'a>,
    /// Equality constraints (return vector of length m_eq, should be zero at feasibility).
    pub(crate) c_eq: Box<dyn FnMut(&[f64]) -> Vec<f64> + 'a>,
    /// Number of equality constraints.
    pub(crate) m_eq: usize,
    /// Inequality constraints (return vector of length m_ineq, should be <= 0 at feasibility).
    pub(crate) c_ineq: Box<dyn FnMut(&[f64]) -> Vec<f64> + 'a>,
    /// Number of inequality constraints.
    pub(crate) m_ineq: usize,
    /// Box bounds on each variable.
    pub(crate) bounds: Vec<Bounds>,
}

impl<'a> NlpProblem<'a> {
    pub fn new(
        n: usize,
        f: Box<dyn FnMut(&[f64]) -> f64 + 'a>,
        c_eq: Box<dyn FnMut(&[f64]) -> Vec<f64> + 'a>,
        m_eq: usize,
        c_ineq: Box<dyn FnMut(&[f64]) -> Vec<f64> + 'a>,
        m_ineq: usize,
        bounds: Vec<Bounds>,
    ) -> LeibnizResult<Self> {
        OptimizationWorkBudget.validate_problem(n, m_eq, m_ineq)?;
        if bounds.len() != n {
            return Err(LeibnizError::dimension_mismatch(
                "optimization bounds",
                n,
                bounds.len(),
            ));
        }
        for (index, bound) in bounds.iter().copied().enumerate() {
            bound.validate(&format!("optimization bound {index}"))?;
        }
        Ok(Self {
            n,
            f,
            c_eq,
            m_eq,
            c_ineq,
            m_ineq,
            bounds,
        })
    }

    pub const fn dimension(&self) -> usize {
        self.n
    }

    pub const fn equality_constraint_count(&self) -> usize {
        self.m_eq
    }

    pub const fn inequality_constraint_count(&self) -> usize {
        self.m_ineq
    }

    pub fn bounds(&self) -> &[Bounds] {
        &self.bounds
    }
}

fn evaluate_problem(problem: &mut NlpProblem<'_>, x: &[f64]) -> Option<(f64, Vec<f64>, Vec<f64>)> {
    let objective = (problem.f)(x);
    let equality = (problem.c_eq)(x);
    let inequality = (problem.c_ineq)(x);
    (objective.is_finite()
        && equality.len() == problem.m_eq
        && inequality.len() == problem.m_ineq
        && equality
            .iter()
            .chain(&inequality)
            .all(|value| value.is_finite()))
    .then_some((objective, equality, inequality))
}

fn numerical_failure(x: &[f64], iterations: usize, f_evals: usize) -> OptimizationResult {
    OptimizationResult {
        x: x.to_vec(),
        f: f64::INFINITY,
        constraints: Vec::new(),
        iterations,
        f_evals,
        termination: TerminationReason::NumericalFailure,
    }
}

/// Run the SQP solver.
///
/// If the dimensions are inconsistent (`x0.len() != problem.n` or
/// `problem.bounds.len() != problem.n`), the solver does not panic; it returns
/// an [`OptimizationResult`] with [`TerminationReason::NumericalFailure`] and no
/// iterations performed, so a caller-supplied dimension mismatch surfaces as an
/// error result rather than aborting the process.
pub fn solve(problem: &mut NlpProblem<'_>, x0: &[f64], options: &SqpOptions) -> OptimizationResult {
    let n = problem.n;
    if x0.len() != n
        || problem.bounds.len() != n
        || options
            .validate_for_problem(n, problem.m_eq, problem.m_ineq)
            .is_err()
        || x0.iter().any(|value| !value.is_finite())
        || problem
            .bounds
            .iter()
            .copied()
            .any(|bound| bound.validate("SQP bound").is_err())
    {
        return numerical_failure(x0, 0, 0);
    }

    let lb: Vec<f64> = problem.bounds.iter().map(|b| b.lower).collect();
    let ub: Vec<f64> = problem.bounds.iter().map(|b| b.upper).collect();

    // Project initial point onto bounds
    let mut x: Vec<f64> = x0
        .iter()
        .enumerate()
        .map(|(i, &xi)| problem.bounds[i].clamp(xi))
        .collect();

    let Ok(mut hessian) = BfgsHessian::identity(n, 1.0) else {
        return numerical_failure(&x, 0, 0);
    };
    let mut sigma = options.initial_penalty;
    let mut f_evals = 0usize;

    // Evaluate at initial point
    let Some((mut f_val, mut c_eq_val, mut c_ineq_val)) = evaluate_problem(problem, &x) else {
        return numerical_failure(&x, 0, 1);
    };
    f_evals += 1;

    let Ok(mut grad_f) = finite_diff::gradient(
        &mut *problem.f,
        &x,
        options.finite_diff_step,
        Some(&problem.bounds),
    ) else {
        return numerical_failure(&x, 0, f_evals + 2 * n);
    };
    f_evals += 2 * n;

    let mut termination = TerminationReason::MaxIterations;
    let mut iterations = 0usize;

    for _iter in 0..options.max_iterations {
        iterations = _iter + 1;
        // Compute constraint Jacobians
        let jac_eq = if problem.m_eq > 0 {
            match finite_diff::jacobian(
                &mut *problem.c_eq,
                &x,
                problem.m_eq,
                options.finite_diff_step,
                Some(&problem.bounds),
            ) {
                Ok(jacobian) => jacobian,
                Err(_) => {
                    termination = TerminationReason::NumericalFailure;
                    break;
                }
            }
        } else {
            vec![]
        };
        let jac_ineq = if problem.m_ineq > 0 {
            match finite_diff::jacobian(
                &mut *problem.c_ineq,
                &x,
                problem.m_ineq,
                options.finite_diff_step,
                Some(&problem.bounds),
            ) {
                Ok(jacobian) => jacobian,
                Err(_) => {
                    termination = TerminationReason::NumericalFailure;
                    break;
                }
            }
        } else {
            vec![]
        };
        f_evals += 2 * n * (problem.m_eq + problem.m_ineq);

        // Solve QP subproblem
        let qp_sol = qp::solve_qp(
            &hessian.data,
            &grad_f,
            &jac_eq,
            &c_eq_val,
            &jac_ineq,
            &c_ineq_val,
            &x,
            &lb,
            &ub,
        );
        let qp_sol = match qp_sol {
            Ok(solution) => solution,
            Err(_) => {
                termination = TerminationReason::NumericalFailure;
                break;
            }
        };

        let p = &qp_sol.p;
        let step_norm: f64 = norm(p);

        if step_norm < options.step_tolerance {
            termination = TerminationReason::StepTooSmall;
            break;
        }

        // Update penalty parameter so that p is a descent direction for the
        // merit function.  Ensure sigma >= max(|lambda_eq|, |lambda_ineq|) + delta.
        let max_mult = qp_sol
            .lambda_eq
            .iter()
            .chain(qp_sol.lambda_ineq.iter())
            .map(|m| m.abs())
            .fold(0.0_f64, f64::max);
        if max_mult + 0.1 > sigma {
            sigma = max_mult + 0.5;
        }

        // Compute merit function and directional derivative
        let merit_current = line_search::l1_merit(f_val, &c_eq_val, &c_ineq_val, sigma);
        let merit_dd = line_search::l1_merit_directional_derivative(
            &grad_f,
            &c_eq_val,
            &c_ineq_val,
            &jac_eq,
            &jac_ineq,
            p,
            sigma,
        );

        // Line search
        let (alpha, ls_evals) = line_search::backtracking_line_search(
            &x,
            p,
            merit_current,
            merit_dd,
            sigma,
            options.armijo_c1,
            options.max_line_search_steps,
            Some(&problem.bounds),
            problem.m_eq,
            problem.m_ineq,
            &mut *problem.f,
            &mut *problem.c_eq,
            &mut *problem.c_ineq,
        );
        f_evals += ls_evals;
        let Some(alpha) = alpha else {
            termination = TerminationReason::NumericalFailure;
            break;
        };

        // Validate the complete candidate before mutating the accepted iterate.
        let mut x_candidate = x.clone();
        for i in 0..n {
            x_candidate[i] = problem.bounds[i].clamp(x[i] + alpha * p[i]);
        }
        let Some((next_f, next_eq, next_ineq)) = evaluate_problem(problem, &x_candidate) else {
            termination = TerminationReason::NumericalFailure;
            break;
        };
        f_evals += 1;
        let Ok(next_grad) = finite_diff::gradient(
            &mut *problem.f,
            &x_candidate,
            options.finite_diff_step,
            Some(&problem.bounds),
        ) else {
            termination = TerminationReason::NumericalFailure;
            break;
        };
        f_evals += 2 * n;

        let x_prev = x.clone();
        let f_prev = f_val;
        let grad_f_prev = grad_f.clone();
        x = x_candidate;
        f_val = next_f;
        c_eq_val = next_eq;
        c_ineq_val = next_ineq;
        grad_f = next_grad;

        // BFGS update
        let s: Vec<f64> = x.iter().zip(x_prev.iter()).map(|(a, b)| a - b).collect();
        let s_norm: f64 = norm(&s);

        if s_norm > 1.0e-15 {
            // y = grad_L(x_{k+1}) - grad_L(x_k) where grad_L includes
            // constraint contributions
            let mut y: Vec<f64> = grad_f
                .iter()
                .zip(grad_f_prev.iter())
                .map(|(a, b)| a - b)
                .collect();

            // Add constraint Jacobian contributions to make y the Lagrangian
            // gradient difference
            let jac_eq_new = if problem.m_eq > 0 {
                match finite_diff::jacobian(
                    &mut *problem.c_eq,
                    &x,
                    problem.m_eq,
                    options.finite_diff_step,
                    Some(&problem.bounds),
                ) {
                    Ok(jacobian) => jacobian,
                    Err(_) => {
                        termination = TerminationReason::NumericalFailure;
                        break;
                    }
                }
            } else {
                vec![]
            };
            f_evals += 2 * n * problem.m_eq;

            for i in 0..n {
                for k in 0..problem.m_eq {
                    let lambda_k = qp_sol.lambda_eq[k];
                    let new_val = if !jac_eq_new.is_empty() {
                        jac_eq_new[k * n + i]
                    } else {
                        0.0
                    };
                    let old_val = if !jac_eq.is_empty() {
                        jac_eq[k * n + i]
                    } else {
                        0.0
                    };
                    y[i] += lambda_k * (new_val - old_val);
                }
            }

            hessian.update(&s, &y, options.bfgs_damping_threshold);
        }

        // Check convergence: KKT residual
        let constraint_violation: f64 = c_eq_val
            .iter()
            .map(|ci| ci.abs())
            .chain(c_ineq_val.iter().map(|ci| ci.max(0.0)))
            .sum();

        let grad_lag_norm: f64 = {
            let mut gl = grad_f.clone();
            for k in 0..problem.m_eq {
                let lk = qp_sol.lambda_eq[k];
                if !jac_eq.is_empty() {
                    for i in 0..n {
                        gl[i] += lk * jac_eq[k * n + i];
                    }
                }
            }
            for k in 0..problem.m_ineq {
                let lk = qp_sol.lambda_ineq[k];
                if !jac_ineq.is_empty() {
                    for i in 0..n {
                        gl[i] += lk * jac_ineq[k * n + i];
                    }
                }
            }
            norm(&gl)
        };

        let objective_change = (f_val - f_prev).abs();
        if constraint_violation < options.constraint_tolerance
            && (grad_lag_norm < options.kkt_tolerance || objective_change <= options.f_tolerance)
        {
            termination = TerminationReason::Converged;
            break;
        }
    }

    OptimizationResult {
        x,
        f: f_val,
        constraints: [c_eq_val, c_ineq_val].concat(),
        iterations,
        f_evals,
        termination,
    }
}

#[cfg(test)]
mod tests {
    use std::{cell::Cell, rc::Rc};

    use super::*;

    #[test]
    fn unconstrained_rosenbrock() {
        let mut problem = NlpProblem {
            n: 2,
            f: Box::new(|x: &[f64]| 100.0 * (x[1] - x[0] * x[0]).powi(2) + (1.0 - x[0]).powi(2)),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::unbounded(); 2],
        };
        let x0 = [-1.0, 1.0];
        let result = solve(&mut problem, &x0, &SqpOptions::default());
        assert!((result.x[0] - 1.0).abs() < 0.01, "x0 = {}", result.x[0]);
        assert!((result.x[1] - 1.0).abs() < 0.01, "x1 = {}", result.x[1]);
    }

    #[test]
    fn equality_constrained_quadratic() {
        // min x0^2 + x1^2  s.t. x0 + x1 = 1
        let mut problem = NlpProblem {
            n: 2,
            f: Box::new(|x: &[f64]| x[0] * x[0] + x[1] * x[1]),
            c_eq: Box::new(|x: &[f64]| vec![x[0] + x[1] - 1.0]),
            m_eq: 1,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::unbounded(); 2],
        };
        let x0 = [0.0, 0.0];
        let result = solve(&mut problem, &x0, &SqpOptions::default());
        assert!((result.x[0] - 0.5).abs() < 0.01, "x0 = {}", result.x[0]);
        assert!((result.x[1] - 0.5).abs() < 0.01, "x1 = {}", result.x[1]);
    }

    #[test]
    fn bound_constrained() {
        // min (x-3)^2 with x in [0, 2]
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| (x[0] - 3.0).powi(2)),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(0.0, 2.0)],
        };
        let x0 = [1.0];
        let result = solve(&mut problem, &x0, &SqpOptions::default());
        assert!((result.x[0] - 2.0).abs() < 0.01, "x = {}", result.x[0]);
    }

    #[test]
    fn sqp_stops_when_qp_subproblem_fails() {
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0] * x[0]),
            c_eq: Box::new(|x: &[f64]| vec![x[0], x[0] + 1.0]),
            m_eq: 2,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::unbounded()],
        };
        let result = solve(&mut problem, &[0.0], &SqpOptions::default());
        assert_eq!(result.termination, TerminationReason::NumericalFailure);
        assert_eq!(result.iterations, 1);
        assert_eq!(result.x, vec![0.0]);
    }

    #[test]
    fn sqp_rejects_callback_cardinality_and_nonfinite_drift_without_panic() {
        let mut short = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0] * x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 1,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };
        let result = solve(&mut short, &[0.25], &SqpOptions::default());
        assert_eq!(result.termination, TerminationReason::NumericalFailure);
        assert_eq!(result.iterations, 0);
        assert_eq!(result.x, vec![0.25]);

        let calls = Rc::new(Cell::new(0_usize));
        let callback_calls = Rc::clone(&calls);
        let mut changing = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0] * x[0]),
            c_eq: Box::new(move |x: &[f64]| {
                let call = callback_calls.get();
                callback_calls.set(call + 1);
                if call == 0 { vec![x[0]] } else { vec![] }
            }),
            m_eq: 1,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };
        let result = solve(&mut changing, &[0.25], &SqpOptions::default());
        assert_eq!(result.termination, TerminationReason::NumericalFailure);
        assert_eq!(result.x, vec![0.25]);
        assert!(calls.get() >= 2);

        let mut nonfinite = NlpProblem {
            n: 1,
            f: Box::new(|_: &[f64]| f64::NAN),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-1.0, 1.0)],
        };
        let result = solve(&mut nonfinite, &[0.25], &SqpOptions::default());
        assert_eq!(result.termination, TerminationReason::NumericalFailure);
        assert_eq!(result.x, vec![0.25]);
    }

    #[test]
    fn sqp_f_tolerance_controls_objective_change_convergence() {
        let mut problem = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| (x[0] - 3.0).powi(2)),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(-10.0, 10.0)],
        };
        let options = SqpOptions {
            max_iterations: 1,
            kkt_tolerance: 0.0,
            step_tolerance: 0.0,
            f_tolerance: f64::MAX,
            ..SqpOptions::default()
        };

        let result = solve(&mut problem, &[0.0], &options);

        assert_eq!(result.termination, TerminationReason::Converged);
        assert_eq!(result.iterations, 1);
    }

    #[test]
    fn sqp_rejects_invalid_bounds_and_unbounded_dense_work_before_allocation() {
        assert!(Bounds::try_new(f64::NAN, 1.0).is_err());
        assert!(Bounds::try_new(2.0, 1.0).is_err());

        let mut invalid_bounds = NlpProblem {
            n: 1,
            f: Box::new(|x: &[f64]| x[0]),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::new(f64::NAN, 1.0)],
        };
        let invalid = solve(&mut invalid_bounds, &[0.0], &SqpOptions::default());
        assert_eq!(invalid.termination, TerminationReason::NumericalFailure);
        assert_eq!(invalid.iterations, 0);

        let dimension = crate::math::optimization::budget::MAX_OPTIMIZATION_VARIABLES + 1;
        let mut oversized = NlpProblem {
            n: dimension,
            f: Box::new(|_: &[f64]| 0.0),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: vec![Bounds::unbounded(); dimension],
        };
        let result = solve(
            &mut oversized,
            &vec![0.0; dimension],
            &SqpOptions::default(),
        );
        assert_eq!(result.termination, TerminationReason::NumericalFailure);
        assert_eq!(result.iterations, 0);

        let Err(constructor_error) = NlpProblem::new(
            dimension,
            Box::new(|_: &[f64]| 0.0),
            Box::new(|_: &[f64]| vec![]),
            0,
            Box::new(|_: &[f64]| vec![]),
            0,
            vec![Bounds::unbounded(); dimension],
        ) else {
            panic!("public problem construction must enforce the shared dense-work budget");
        };
        assert!(constructor_error.to_string().contains("variable count"));
    }
}
