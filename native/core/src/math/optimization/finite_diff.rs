/// Central finite-difference gradient and Jacobian computation.
///
/// When a variable is at or near its bounds, the evaluation points are
/// clamped to the feasible region and the denominator is adjusted
/// accordingly (falling back to forward or backward differences).
use super::types::Bounds;
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Compute the gradient of a scalar function via central finite differences.
///
/// `f` is the objective function, `x` is the evaluation point, `h` is the
/// base step size, and `bounds` (if provided) are used to scale the step
/// by each variable's range and to clamp evaluation points.
pub(crate) fn gradient(
    f: &mut (impl FnMut(&[f64]) -> f64 + ?Sized),
    x: &[f64],
    h: f64,
    bounds: Option<&[Bounds]>,
) -> LeibnizResult<Vec<f64>> {
    if !h.is_finite() || h <= 0.0 {
        return Err(LeibnizError::validation(
            "finite-difference step must be finite and positive",
        ));
    }
    let n = x.len();
    let mut grad = vec![0.0; n];
    let mut x_fwd = x.to_vec();
    let mut x_bwd = x.to_vec();

    for i in 0..n {
        let hi = scaled_step(x[i], h, i, bounds);
        let fwd = x[i] + hi;
        let bwd = x[i] - hi;
        // Clamp to bounds so we never evaluate outside the feasible region
        let (fwd_c, bwd_c) = clamp_pair(fwd, bwd, i, bounds);
        let actual = fwd_c - bwd_c;
        if actual.abs() < 1.0e-30 {
            grad[i] = 0.0;
            continue;
        }
        x_fwd[i] = fwd_c;
        x_bwd[i] = bwd_c;
        let f_fwd = f(&x_fwd);
        let f_bwd = f(&x_bwd);
        if !f_fwd.is_finite() || !f_bwd.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "finite-difference objective returned a non-finite value for decision {i}"
            )));
        }
        grad[i] = (f_fwd - f_bwd) / actual;
        x_fwd[i] = x[i];
        x_bwd[i] = x[i];
    }
    Ok(grad)
}

/// Compute the Jacobian of a vector function via central finite differences.
///
/// Returns a row-major matrix of shape (m, n) where m is the number of
/// constraint outputs and n is the number of decision variables.
pub(crate) fn jacobian(
    c: &mut (impl FnMut(&[f64]) -> Vec<f64> + ?Sized),
    x: &[f64],
    m: usize,
    h: f64,
    bounds: Option<&[Bounds]>,
) -> LeibnizResult<Vec<f64>> {
    if !h.is_finite() || h <= 0.0 {
        return Err(LeibnizError::validation(
            "finite-difference step must be finite and positive",
        ));
    }
    let matrix_len = m.checked_mul(x.len()).ok_or_else(|| {
        LeibnizError::validation("finite-difference Jacobian dimensions overflow")
    })?;
    let n = x.len();
    let mut jac = vec![0.0; matrix_len];
    let mut x_fwd = x.to_vec();
    let mut x_bwd = x.to_vec();

    for j in 0..n {
        let hj = scaled_step(x[j], h, j, bounds);
        let fwd = x[j] + hj;
        let bwd = x[j] - hj;
        let (fwd_c, bwd_c) = clamp_pair(fwd, bwd, j, bounds);
        let actual = fwd_c - bwd_c;
        if actual.abs() < 1.0e-30 {
            continue; // zero column
        }
        x_fwd[j] = fwd_c;
        x_bwd[j] = bwd_c;
        let c_fwd = c(&x_fwd);
        let c_bwd = c(&x_bwd);
        if c_fwd.len() != m || c_bwd.len() != m {
            let actual = if c_fwd.len() != m {
                c_fwd.len()
            } else {
                c_bwd.len()
            };
            return Err(LeibnizError::dimension_mismatch(
                "finite-difference constraint callback",
                m,
                actual,
            ));
        }
        if c_fwd.iter().chain(&c_bwd).any(|value| !value.is_finite()) {
            return Err(LeibnizError::runtime(
                "finite-difference constraint callback returned a non-finite value",
            ));
        }
        let inv = 1.0 / actual;
        for i in 0..m {
            jac[i * n + j] = (c_fwd[i] - c_bwd[i]) * inv;
        }
        x_fwd[j] = x[j];
        x_bwd[j] = x[j];
    }
    Ok(jac)
}

/// Scale the base step `h` by the variable's bound range so that the
/// relative perturbation is consistent across variables with different
/// scales (e.g. burn time in [0, 16000] s vs delta-v in [-20, 20] km/s).
fn scaled_step(_xi: f64, h: f64, i: usize, bounds: Option<&[Bounds]>) -> f64 {
    let Some(bounds) = bounds else { return h };
    if i >= bounds.len() {
        return h;
    }
    let b = &bounds[i];
    let range = if b.is_bounded_below() && b.is_bounded_above() {
        (b.upper - b.lower).abs()
    } else {
        1.0
    };
    h * range.max(1.0)
}

/// Clamp a forward/backward evaluation pair to the feasible region.
/// Returns `(fwd_clamped, bwd_clamped)`.
fn clamp_pair(fwd: f64, bwd: f64, i: usize, bounds: Option<&[Bounds]>) -> (f64, f64) {
    let Some(bounds) = bounds else {
        return (fwd, bwd);
    };
    if i >= bounds.len() {
        return (fwd, bwd);
    }
    (bounds[i].clamp(fwd), bounds[i].clamp(bwd))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gradient_of_quadratic() {
        // f(x) = x0^2 + 2*x1^2
        let mut f = |x: &[f64]| x[0] * x[0] + 2.0 * x[1] * x[1];
        let x = [3.0, 4.0];
        let grad = gradient(&mut f, &x, 1.0e-7, None).unwrap();
        assert!((grad[0] - 6.0).abs() < 1.0e-5);
        assert!((grad[1] - 16.0).abs() < 1.0e-5);
    }

    #[test]
    fn jacobian_of_linear() {
        // c(x) = [2*x0 + 3*x1, x0 - x1]
        let mut c = |x: &[f64]| vec![2.0 * x[0] + 3.0 * x[1], x[0] - x[1]];
        let x = [1.0, 1.0];
        let jac = jacobian(&mut c, &x, 2, 1.0e-7, None).unwrap();
        // Expected: [[2, 3], [1, -1]]
        assert!((jac[0] - 2.0).abs() < 1.0e-5);
        assert!((jac[1] - 3.0).abs() < 1.0e-5);
        assert!((jac[2] - 1.0).abs() < 1.0e-5);
        assert!((jac[3] - (-1.0)).abs() < 1.0e-5);
    }

    #[test]
    fn gradient_at_lower_bound_uses_forward_diff() {
        // f(x) = x^2, with x in [0, 10]
        let mut f = |x: &[f64]| x[0] * x[0];
        let bounds = [Bounds::new(0.0, 10.0)];
        let x = [0.0]; // at lower bound
        let grad = gradient(&mut f, &x, 1.0e-4, Some(&bounds)).unwrap();
        // At x=0, grad(x^2) = 0
        assert!(grad[0].abs() < 0.1, "grad = {}", grad[0]);
    }

    #[test]
    fn gradient_at_upper_bound_uses_backward_diff() {
        // f(x) = x^2, with x in [0, 10]
        let mut f = |x: &[f64]| x[0] * x[0];
        let bounds = [Bounds::new(0.0, 10.0)];
        let x = [10.0]; // at upper bound
        let grad = gradient(&mut f, &x, 1.0e-4, Some(&bounds)).unwrap();
        // At x=10, grad(x^2) = 20
        assert!((grad[0] - 20.0).abs() < 0.1, "grad = {}", grad[0]);
    }
}
