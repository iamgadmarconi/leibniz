/// Central finite-difference gradient and Jacobian computation.
use super::types::Bounds;

/// Compute the gradient of a scalar function via central finite differences.
///
/// `f` is the objective function, `x` is the evaluation point, `h` is the
/// step size, and `bounds` (if provided) are used to adjust steps near
/// boundaries.
pub fn gradient(
    f: &mut (impl FnMut(&[f64]) -> f64 + ?Sized),
    x: &[f64],
    h: f64,
    bounds: Option<&[Bounds]>,
) -> Vec<f64> {
    let n = x.len();
    let mut grad = vec![0.0; n];
    let mut x_fwd = x.to_vec();
    let mut x_bwd = x.to_vec();

    for i in 0..n {
        let hi = adjusted_step(x[i], h, i, bounds);
        x_fwd[i] = x[i] + hi;
        x_bwd[i] = x[i] - hi;
        let f_fwd = f(&x_fwd);
        let f_bwd = f(&x_bwd);
        grad[i] = (f_fwd - f_bwd) / (2.0 * hi);
        x_fwd[i] = x[i];
        x_bwd[i] = x[i];
    }
    grad
}

/// Compute the Jacobian of a vector function via central finite differences.
///
/// Returns a row-major matrix of shape (m, n) where m is the number of
/// constraint outputs and n is the number of decision variables.
pub fn jacobian(
    c: &mut (impl FnMut(&[f64]) -> Vec<f64> + ?Sized),
    x: &[f64],
    m: usize,
    h: f64,
    bounds: Option<&[Bounds]>,
) -> Vec<f64> {
    let n = x.len();
    let mut jac = vec![0.0; m * n];
    let mut x_fwd = x.to_vec();
    let mut x_bwd = x.to_vec();

    for j in 0..n {
        let hj = adjusted_step(x[j], h, j, bounds);
        x_fwd[j] = x[j] + hj;
        x_bwd[j] = x[j] - hj;
        let c_fwd = c(&x_fwd);
        let c_bwd = c(&x_bwd);
        let inv_2h = 1.0 / (2.0 * hj);
        for i in 0..m {
            jac[i * n + j] = (c_fwd[i] - c_bwd[i]) * inv_2h;
        }
        x_fwd[j] = x[j];
        x_bwd[j] = x[j];
    }
    jac
}

/// Adjust step size near bounds to avoid stepping outside the feasible region.
fn adjusted_step(xi: f64, h: f64, i: usize, bounds: Option<&[Bounds]>) -> f64 {
    let Some(bounds) = bounds else { return h };
    if i >= bounds.len() {
        return h;
    }
    let b = &bounds[i];
    let mut step = h;
    if b.is_bounded_above() && xi + step > b.upper {
        step = (b.upper - xi).abs().max(h * 0.01);
    }
    if b.is_bounded_below() && xi - step < b.lower {
        step = (xi - b.lower).abs().max(h * 0.01);
    }
    step.max(h * 0.01)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gradient_of_quadratic() {
        // f(x) = x0^2 + 2*x1^2
        let mut f = |x: &[f64]| x[0] * x[0] + 2.0 * x[1] * x[1];
        let x = [3.0, 4.0];
        let grad = gradient(&mut f, &x, 1.0e-7, None);
        assert!((grad[0] - 6.0).abs() < 1.0e-6);
        assert!((grad[1] - 16.0).abs() < 1.0e-6);
    }

    #[test]
    fn jacobian_of_linear() {
        // c(x) = [2*x0 + 3*x1, x0 - x1]
        let mut c = |x: &[f64]| vec![2.0 * x[0] + 3.0 * x[1], x[0] - x[1]];
        let x = [1.0, 1.0];
        let jac = jacobian(&mut c, &x, 2, 1.0e-7, None);
        // Expected: [[2, 3], [1, -1]]
        assert!((jac[0] - 2.0).abs() < 1.0e-6);
        assert!((jac[1] - 3.0).abs() < 1.0e-6);
        assert!((jac[2] - 1.0).abs() < 1.0e-6);
        assert!((jac[3] - (-1.0)).abs() < 1.0e-6);
    }
}
