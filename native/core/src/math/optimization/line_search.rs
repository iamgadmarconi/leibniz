use super::types::Bounds;
/// Backtracking line search with Armijo condition on an L1 merit function.
use crate::math::numerics::math::dot;

/// L1 exact penalty merit function:
///   phi(x, sigma) = f(x) + sigma * sum(|c_eq_i(x)|) + sigma * sum(max(0, c_ineq_i(x)))
///
/// `f_val`: objective value
/// `c_eq`: equality constraint values (should be zero at feasibility)
/// `c_ineq`: inequality constraint values (should be <= 0 at feasibility)
/// `sigma`: penalty parameter
pub(crate) fn l1_merit(f_val: f64, c_eq: &[f64], c_ineq: &[f64], sigma: f64) -> f64 {
    let eq_penalty: f64 = c_eq.iter().map(|ci| ci.abs()).sum();
    let ineq_penalty: f64 = c_ineq.iter().map(|ci| ci.max(0.0)).sum();
    f_val + sigma * (eq_penalty + ineq_penalty)
}

/// Directional derivative of the L1 merit function along the search
/// direction `p`.
///
/// `grad_f`: gradient of the objective
/// `c_eq`: equality constraint values
/// `c_ineq`: inequality constraint values
/// `jac_eq`: equality Jacobian (row-major, m_eq x n)
/// `jac_ineq`: inequality Jacobian (row-major, m_ineq x n)
/// `p`: search direction
/// `sigma`: penalty parameter
pub(crate) fn l1_merit_directional_derivative(
    grad_f: &[f64],
    c_eq: &[f64],
    c_ineq: &[f64],
    jac_eq: &[f64],
    jac_ineq: &[f64],
    p: &[f64],
    sigma: f64,
) -> f64 {
    let n = p.len();
    let m_eq = c_eq.len();
    let m_ineq = c_ineq.len();

    // grad_f^T p
    let df_dp: f64 = dot(grad_f, p);

    // Directional derivative of |c_eq_i|: sign(c_eq_i) * (Jac_i . p), or |Jac_i . p| if c_eq_i ≈ 0
    let mut eq_dd = 0.0;
    for i in 0..m_eq {
        let jac_dot_p: f64 = dot(&jac_eq[i * n..(i + 1) * n], p);
        if c_eq[i].abs() < 1.0e-15 {
            eq_dd += jac_dot_p.abs();
        } else {
            eq_dd += c_eq[i].signum() * jac_dot_p;
        }
    }

    // Directional derivative of max(0, c_ineq_i)
    let mut ineq_dd = 0.0;
    for i in 0..m_ineq {
        if c_ineq[i] > 0.0 {
            let jac_dot_p: f64 = dot(&jac_ineq[i * n..(i + 1) * n], p);
            ineq_dd += jac_dot_p;
        }
    }

    df_dp + sigma * (eq_dd + ineq_dd)
}

/// Backtracking line search on the L1 merit function.
///
/// Returns the accepted step length `alpha` and the number of trial evaluations.
///
/// `x`: current point
/// `p`: search direction
/// `f_current`: current objective value
/// `c_eq_current` / `c_ineq_current`: current constraint values
/// `merit_dd`: directional derivative of the merit function at alpha=0
/// `sigma`: penalty parameter
/// `c1`: Armijo parameter (typically 1e-4)
/// `max_steps`: maximum backtracking steps
/// `bounds`: optional box bounds
/// `f_fn`: objective function
/// `c_eq_fn`: equality constraint function
/// `c_ineq_fn`: inequality constraint function
///
/// Returns `(Some(alpha), evals)` if a step satisfies Armijo, otherwise
/// `(None, evals)` when the search exhausts all backtracking attempts.
#[expect(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
pub(crate) fn backtracking_line_search(
    x: &[f64],
    p: &[f64],
    merit_current: f64,
    merit_dd: f64,
    sigma: f64,
    c1: f64,
    max_steps: usize,
    bounds: Option<&[Bounds]>,
    expected_eq: usize,
    expected_ineq: usize,
    f_fn: &mut (impl FnMut(&[f64]) -> f64 + ?Sized),
    c_eq_fn: &mut (impl FnMut(&[f64]) -> Vec<f64> + ?Sized),
    c_ineq_fn: &mut (impl FnMut(&[f64]) -> Vec<f64> + ?Sized),
) -> (Option<f64>, usize) {
    let n = x.len();
    let mut alpha = max_step_to_bounds(x, p, bounds);
    let mut x_trial = vec![0.0; n];
    let mut f_evals = 0;

    for _ in 0..max_steps {
        for i in 0..n {
            x_trial[i] = x[i] + alpha * p[i];
        }
        if let Some(b) = bounds {
            for i in 0..n {
                x_trial[i] = b[i].clamp(x_trial[i]);
            }
        }

        let f_trial = f_fn(&x_trial);
        let c_eq_trial = c_eq_fn(&x_trial);
        let c_ineq_trial = c_ineq_fn(&x_trial);
        f_evals += 1;

        if c_eq_trial.len() != expected_eq || c_ineq_trial.len() != expected_ineq {
            return (None, f_evals);
        }
        if !f_trial.is_finite()
            || c_eq_trial
                .iter()
                .chain(&c_ineq_trial)
                .any(|value| !value.is_finite())
        {
            alpha *= 0.5;
            continue;
        }

        let merit_trial = l1_merit(f_trial, &c_eq_trial, &c_ineq_trial, sigma);

        if merit_trial <= merit_current + c1 * alpha * merit_dd {
            return (Some(alpha), f_evals);
        }

        alpha *= 0.5;
    }

    (None, f_evals)
}

/// Compute the maximum step length before hitting a box bound.
fn max_step_to_bounds(x: &[f64], p: &[f64], bounds: Option<&[Bounds]>) -> f64 {
    let Some(b) = bounds else { return 1.0 };
    let n = x.len().min(b.len());
    let mut alpha_max = 1.0;

    for i in 0..n {
        if p[i] > 1.0e-15 && b[i].is_bounded_above() {
            let a = (b[i].upper - x[i]) / p[i];
            if a < alpha_max {
                alpha_max = a;
            }
        } else if p[i] < -1.0e-15 && b[i].is_bounded_below() {
            let a = (b[i].lower - x[i]) / p[i];
            if a < alpha_max {
                alpha_max = a;
            }
        }
    }
    alpha_max.max(1.0e-15)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn l1_merit_unconstrained() {
        let m = l1_merit(5.0, &[], &[], 10.0);
        assert!((m - 5.0).abs() < 1.0e-15);
    }

    #[test]
    fn l1_merit_with_eq_violation() {
        let m = l1_merit(5.0, &[0.1, -0.2], &[], 10.0);
        assert!((m - (5.0 + 10.0 * 0.3)).abs() < 1.0e-14);
    }

    #[test]
    fn l1_merit_with_ineq_violation() {
        let m = l1_merit(5.0, &[], &[0.1, -0.2], 10.0);
        // max(0, 0.1) + max(0, -0.2) = 0.1
        assert!((m - (5.0 + 10.0 * 0.1)).abs() < 1.0e-14);
    }

    #[test]
    fn backtracking_finds_decrease() {
        // f(x) = x^2, unconstrained
        let mut f = |x: &[f64]| x[0] * x[0];
        let mut c_eq = |_: &[f64]| Vec::<f64>::new();
        let mut c_ineq = |_: &[f64]| Vec::<f64>::new();
        let x = [2.0];
        let p = [-1.0]; // descent direction
        let merit_current = l1_merit(f(&x), &[], &[], 1.0);
        let merit_dd = -4.0; // grad_f . p = 2*2*(-1) = -4
        let (alpha, _) = backtracking_line_search(
            &x,
            &p,
            merit_current,
            merit_dd,
            1.0,
            1.0e-4,
            30,
            None,
            0,
            0,
            &mut f,
            &mut c_eq,
            &mut c_ineq,
        );
        let alpha = alpha.expect("expected a productive step");
        assert!(alpha > 0.0);
        let x_new = x[0] + alpha * p[0];
        assert!(x_new * x_new < x[0] * x[0]);
    }

    #[test]
    fn merit_directional_derivative_matches_equality_abs_term() {
        let grad_f = [0.0];
        let c_eq = [2.0];
        let c_ineq: [f64; 0] = [];
        let jac_eq = [3.0];
        let jac_ineq: [f64; 0] = [];
        let p = [4.0];

        let dd =
            l1_merit_directional_derivative(&grad_f, &c_eq, &c_ineq, &jac_eq, &jac_ineq, &p, 1.0);

        assert!((dd - 12.0).abs() < 1.0e-12);
    }

    #[test]
    fn backtracking_reports_failure_when_armijo_never_holds() {
        let mut f = |x: &[f64]| x[0] * x[0];
        let mut c_eq = |_: &[f64]| Vec::<f64>::new();
        let mut c_ineq = |_: &[f64]| Vec::<f64>::new();
        let x = [1.0];
        let p = [1.0]; // ascent direction
        let merit_current = l1_merit(f(&x), &[], &[], 1.0);
        let merit_dd = 2.0;

        let (alpha, evals) = backtracking_line_search(
            &x,
            &p,
            merit_current,
            merit_dd,
            1.0,
            1.0e-4,
            5,
            None,
            0,
            0,
            &mut f,
            &mut c_eq,
            &mut c_ineq,
        );

        assert!(alpha.is_none());
        assert_eq!(evals, 5);
    }

    #[test]
    fn backtracking_recovers_after_non_finite_trial_leaves_objective_domain() {
        let mut f = |x: &[f64]| if x[0] >= -0.1 { x[0] * x[0] } else { f64::NAN };
        let mut c_eq = |_: &[f64]| Vec::<f64>::new();
        let mut c_ineq = |_: &[f64]| Vec::<f64>::new();

        let (alpha, evals) = backtracking_line_search(
            &[1.0],
            &[-2.0],
            1.0,
            -4.0,
            1.0,
            1.0e-4,
            5,
            None,
            0,
            0,
            &mut f,
            &mut c_eq,
            &mut c_ineq,
        );

        assert_eq!((alpha, evals), (Some(0.5), 2));
    }
}
