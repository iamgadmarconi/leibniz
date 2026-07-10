/// Shared interpolation primitives used across numerical algorithms.
///
/// This module intentionally contains transport-neutral, algorithm-agnostic
/// interpolation helpers that can be reused by integrators, Poincare-map
/// algorithms, frame transforms, and any future sampled-trajectory utilities.

// ---------------------------------------------------------------------------
// Hermite interpolation
// ---------------------------------------------------------------------------

/// Hermite basis functions `(h00, h10, h01, h11)` at normalized parameter `s`.
#[inline]
pub(crate) fn hermite_basis(s: f64) -> (f64, f64, f64, f64) {
    let one_minus_s = 1.0 - s;
    let s2 = s * s;
    let om2 = one_minus_s * one_minus_s;
    let h00 = (1.0 + 2.0 * s) * om2;
    let h10 = s * om2;
    let h01 = s2 * (3.0 - 2.0 * s);
    let h11 = s2 * (s - 1.0);
    (h00, h10, h01, h11)
}

/// Derivatives of the Hermite basis functions with respect to `s`.
#[inline]
pub(crate) fn hermite_basis_derivative(s: f64) -> (f64, f64, f64, f64) {
    let s2 = s * s;
    let dh00 = 6.0 * s2 - 6.0 * s;
    let dh10 = 3.0 * s2 - 4.0 * s + 1.0;
    let dh01 = -6.0 * s2 + 6.0 * s;
    let dh11 = 3.0 * s2 - 2.0 * s;
    (dh00, dh10, dh01, dh11)
}

/// Cubic Hermite interpolation for a scalar quantity.
///
/// `dy0` and `dy1` are derivatives with respect to time, and `dt` is the
/// duration of the segment, so this evaluates the same interpolant used in the
/// integrator dense-output helpers.
#[inline]
pub fn hermite_scalar(s: f64, y0: f64, y1: f64, dy0: f64, dy1: f64, dt: f64) -> f64 {
    let (h00, h10, h01, h11) = hermite_basis(s);
    h00 * y0 + h10 * dy0 * dt + h01 * y1 + h11 * dy1 * dt
}

/// Derivative with respect to the normalized segment coordinate `s` of the
/// scalar Hermite interpolant returned by [`hermite_scalar`].
#[inline]
pub fn hermite_derivative_scalar(s: f64, y0: f64, y1: f64, dy0: f64, dy1: f64, dt: f64) -> f64 {
    let (dh00, dh10, dh01, dh11) = hermite_basis_derivative(s);
    dh00 * y0 + dh10 * dy0 * dt + dh01 * y1 + dh11 * dy1 * dt
}

// ---------------------------------------------------------------------------
// Linear interpolation primitives
// ---------------------------------------------------------------------------

/// Linearly interpolate two `[f64; 3]` vectors.
#[inline]
pub fn lerp_vec3(a: &[f64; 3], b: &[f64; 3], f: f64) -> [f64; 3] {
    let g = 1.0 - f;
    [
        a[0] * g + b[0] * f,
        a[1] * g + b[1] * f,
        a[2] * g + b[2] * f,
    ]
}

/// Linearly interpolate two 3×3 matrices element-wise.
#[inline]
pub fn lerp_mat3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3], f: f64) -> [[f64; 3]; 3] {
    let g = 1.0 - f;
    [
        [
            a[0][0] * g + b[0][0] * f,
            a[0][1] * g + b[0][1] * f,
            a[0][2] * g + b[0][2] * f,
        ],
        [
            a[1][0] * g + b[1][0] * f,
            a[1][1] * g + b[1][1] * f,
            a[1][2] * g + b[1][2] * f,
        ],
        [
            a[2][0] * g + b[2][0] * f,
            a[2][1] * g + b[2][1] * f,
            a[2][2] * g + b[2][2] * f,
        ],
    ]
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hermite_scalar_matches_endpoints() {
        let y0 = 2.0;
        let y1 = 5.0;
        let dy0 = -1.0;
        let dy1 = 3.0;
        let dt = 0.25;

        assert!((hermite_scalar(0.0, y0, y1, dy0, dy1, dt) - y0).abs() < 1e-14);
        assert!((hermite_scalar(1.0, y0, y1, dy0, dy1, dt) - y1).abs() < 1e-14);
    }

    #[test]
    fn hermite_derivative_matches_linear_case() {
        let d = hermite_derivative_scalar(0.37, 2.0, 5.0, 3.0, 3.0, 1.0);
        assert!((d - 3.0).abs() < 1e-12, "expected 3, got {d}");
    }

    #[test]
    fn lerp_vec3_endpoints() {
        let a = [1.0, 2.0, 3.0];
        let b = [5.0, 6.0, 7.0];
        let r0 = lerp_vec3(&a, &b, 0.0);
        let r1 = lerp_vec3(&a, &b, 1.0);
        assert_eq!(r0, a);
        assert_eq!(r1, b);
    }
}
