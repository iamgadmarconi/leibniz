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
// Bracket computation (merge-scan for sorted time arrays)
// ---------------------------------------------------------------------------

/// Precompute interpolation brackets for sorted target times against sorted source times.
///
/// Returns `(lo_index, fraction)` for each target time, enabling O(n+m) merge-scan
/// instead of O(n·log(m)) per-point binary searches.
pub fn precompute_brackets(source_times: &[f64], target_times: &[f64]) -> Vec<(usize, f64)> {
    let n_src = source_times.len();
    let last = n_src.saturating_sub(1);
    let mut brackets = Vec::with_capacity(target_times.len());
    let mut cursor = 0usize;

    for &t in target_times {
        if t <= source_times[0] {
            brackets.push((0, 0.0));
            continue;
        }
        if t >= source_times[last] {
            brackets.push((last.saturating_sub(1), 1.0));
            continue;
        }
        // Advance cursor until source_times[cursor+1] > t
        while cursor + 1 < last && source_times[cursor + 1] <= t {
            cursor += 1;
        }
        let t0 = source_times[cursor];
        let t1 = source_times[cursor + 1];
        let f = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        brackets.push((cursor, f));
    }
    brackets
}

// ---------------------------------------------------------------------------
// Binary-search interpolation (single-point lookups)
// ---------------------------------------------------------------------------

/// Interpolate a scalar time series at a single target time via binary search.
pub fn interp_scalar_at(values: &[f64], source_times: &[f64], target_time: f64) -> f64 {
    if values.is_empty() || source_times.is_empty() {
        return 0.0;
    }
    if target_time <= source_times[0] {
        return values[0];
    }
    let last = source_times.len() - 1;
    if target_time >= source_times[last] {
        return values[last];
    }
    let (lo, hi) = binary_bracket(source_times, target_time);
    let f = frac(source_times[lo], source_times[hi], target_time);
    values[lo] * (1.0 - f) + values[hi] * f
}

/// Interpolate a `[f64; 3]` time series at a single target time via binary search.
pub fn interp_vector_at(values: &[[f64; 3]], source_times: &[f64], target_time: f64) -> [f64; 3] {
    if values.is_empty() || source_times.is_empty() {
        return [0.0, 0.0, 0.0];
    }
    if target_time <= source_times[0] {
        return values[0];
    }
    let last = source_times.len() - 1;
    if target_time >= source_times[last] {
        return values[last];
    }
    let (lo, hi) = binary_bracket(source_times, target_time);
    let f = frac(source_times[lo], source_times[hi], target_time);
    lerp_vec3(&values[lo], &values[hi], f)
}

/// Interpolate a 3×3 matrix time series at a single target time via binary search.
pub fn interp_matrix3_at(
    matrices: &[[[f64; 3]; 3]],
    source_times: &[f64],
    target_time: f64,
) -> [[f64; 3]; 3] {
    if matrices.is_empty() || source_times.is_empty() {
        return [[0.0; 3]; 3];
    }
    if target_time <= source_times[0] {
        return matrices[0];
    }
    let last = source_times.len() - 1;
    if target_time >= source_times[last] {
        return matrices[last];
    }
    let (lo, hi) = binary_bracket(source_times, target_time);
    let f = frac(source_times[lo], source_times[hi], target_time);
    lerp_mat3(&matrices[lo], &matrices[hi], f)
}

/// Interpolate a `[f64; 3]` time series at multiple target times via binary search.
pub fn interp_vectors(
    values: &[[f64; 3]],
    source_times: &[f64],
    target_times: &[f64],
) -> Vec<[f64; 3]> {
    target_times
        .iter()
        .map(|&t| interp_vector_at(values, source_times, t))
        .collect()
}

/// Interpolate a scalar time series at multiple target times via binary search.
pub fn interp_scalars(values: &[f64], source_times: &[f64], target_times: &[f64]) -> Vec<f64> {
    target_times
        .iter()
        .map(|&t| interp_scalar_at(values, source_times, t))
        .collect()
}

/// Resample a trajectory matrix from source times to target times via linear interpolation.
///
/// `source_flat` is row-major: `n_source` rows × `dim` columns, i.e. row `i` column `j`
/// is at `source_flat[i * dim + j]`.
///
/// Returns a flat buffer of length `n_target * dim` (row-major).
pub fn resample_matrix(
    source_times: &[f64],
    source_flat: &[f64],
    dim: usize,
    target_times: &[f64],
) -> Vec<f64> {
    let n_src = source_times.len();
    let n_tgt = target_times.len();
    if n_src == 0 || dim == 0 || source_flat.len() < n_src * dim {
        return Vec::new();
    }

    let brackets = precompute_brackets(source_times, target_times);
    let mut out = Vec::with_capacity(n_tgt * dim);

    for &(lo, f) in &brackets {
        let hi = (lo + 1).min(n_src - 1);
        let g = 1.0 - f;
        for j in 0..dim {
            let v_lo = source_flat[lo * dim + j];
            let v_hi = source_flat[hi * dim + j];
            out.push(v_lo * g + v_hi * f);
        }
    }
    out
}

/// Resample a trajectory matrix using cubic Hermite interpolation.
///
/// Same layout conventions as [`resample_matrix`], but uses derivative data at
/// each knot point for higher-order accuracy.
///
/// `source_derivatives_flat` has the same row-major layout as `source_flat`:
/// row `i`, component `j` at `source_derivatives_flat[i * dim + j]`.
pub fn hermite_resample_matrix(
    source_times: &[f64],
    source_flat: &[f64],
    source_derivatives_flat: &[f64],
    dim: usize,
    target_times: &[f64],
) -> Vec<f64> {
    let n_src = source_times.len();
    let n_tgt = target_times.len();
    if n_src == 0
        || dim == 0
        || source_flat.len() < n_src * dim
        || source_derivatives_flat.len() < n_src * dim
    {
        return Vec::new();
    }

    let brackets = precompute_brackets(source_times, target_times);
    let mut out = Vec::with_capacity(n_tgt * dim);

    for &(lo, s) in &brackets {
        let hi = (lo + 1).min(n_src - 1);
        let dt = source_times[hi] - source_times[lo];

        if dt == 0.0 {
            // Degenerate segment — just copy the lo values.
            for j in 0..dim {
                out.push(source_flat[lo * dim + j]);
            }
            continue;
        }

        let (h00, h10, h01, h11) = hermite_basis(s);
        for j in 0..dim {
            let y0 = source_flat[lo * dim + j];
            let y1 = source_flat[hi * dim + j];
            let dy0 = source_derivatives_flat[lo * dim + j];
            let dy1 = source_derivatives_flat[hi * dim + j];
            out.push(h00 * y0 + h10 * dy0 * dt + h01 * y1 + h11 * dy1 * dt);
        }
    }
    out
}

/// Resample a trajectory matrix using cubic Hermite interpolation, emitting
/// the interpolant's first time derivative alongside the states.
///
/// Same layout and bracketing conventions as [`hermite_resample_matrix`];
/// returns `(states_flat, derivatives_flat)`, both `n_target * dim` row-major.
/// At target times that coincide with source knots the emitted rows reproduce
/// the stored state AND derivative rows exactly (the cubic Hermite interpolant
/// matches both endpoint values and endpoint derivatives), so resampling onto
/// a superset-consistent grid loses no derivative information.
pub fn hermite_resample_matrix_with_derivatives(
    source_times: &[f64],
    source_flat: &[f64],
    source_derivatives_flat: &[f64],
    dim: usize,
    target_times: &[f64],
) -> (Vec<f64>, Vec<f64>) {
    let n_src = source_times.len();
    let n_tgt = target_times.len();
    if n_src == 0
        || dim == 0
        || source_flat.len() < n_src * dim
        || source_derivatives_flat.len() < n_src * dim
    {
        return (Vec::new(), Vec::new());
    }

    let brackets = precompute_brackets(source_times, target_times);
    let mut states = Vec::with_capacity(n_tgt * dim);
    let mut derivatives = Vec::with_capacity(n_tgt * dim);

    for &(lo, s) in &brackets {
        let hi = (lo + 1).min(n_src - 1);
        let dt = source_times[hi] - source_times[lo];

        if dt == 0.0 {
            // Degenerate segment — copy the lo state and derivative rows.
            for j in 0..dim {
                states.push(source_flat[lo * dim + j]);
                derivatives.push(source_derivatives_flat[lo * dim + j]);
            }
            continue;
        }

        let (h00, h10, h01, h11) = hermite_basis(s);
        let (dh00, dh10, dh01, dh11) = hermite_basis_derivative(s);
        for j in 0..dim {
            let y0 = source_flat[lo * dim + j];
            let y1 = source_flat[hi * dim + j];
            let dy0 = source_derivatives_flat[lo * dim + j];
            let dy1 = source_derivatives_flat[hi * dim + j];
            states.push(h00 * y0 + h10 * dy0 * dt + h01 * y1 + h11 * dy1 * dt);
            // d/dt = (d/ds) / dt of the same interpolant.
            derivatives.push((dh00 * y0 + dh01 * y1) / dt + dh10 * dy0 + dh11 * dy1);
        }
    }
    (states, derivatives)
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

/// Binary search for the bracket `(lo, hi)` such that `source[lo] <= t < source[hi]`.
#[inline]
fn binary_bracket(source_times: &[f64], t: f64) -> (usize, usize) {
    let last = source_times.len() - 1;
    let mut lo = 0usize;
    let mut hi = last;
    while hi - lo > 1 {
        let mid = (lo + hi) >> 1;
        if source_times[mid] <= t {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (lo, hi)
}

/// Compute linear interpolation fraction.
#[inline]
fn frac(t0: f64, t1: f64, t: f64) -> f64 {
    if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) }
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
    fn precompute_brackets_matches_binary_search() {
        let src = vec![0.0, 1.0, 2.0, 3.0, 4.0];
        let tgt = vec![0.5, 1.5, 2.5, 3.5];
        let brackets = precompute_brackets(&src, &tgt);
        assert_eq!(brackets.len(), 4);
        assert_eq!(brackets[0].0, 0);
        assert!((brackets[0].1 - 0.5).abs() < 1e-14);
        assert_eq!(brackets[2].0, 2);
        assert!((brackets[2].1 - 0.5).abs() < 1e-14);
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

    #[test]
    fn hermite_resample_matrix_reproduces_endpoints() {
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![10.0, 20.0, 30.0]; // dim=1
        let derivs = vec![5.0, 5.0, 5.0];
        let result = hermite_resample_matrix(&times, &states, &derivs, 1, &times);
        assert_eq!(result.len(), 3);
        for (i, (&expected, &got)) in states.iter().zip(result.iter()).enumerate() {
            assert!(
                (expected - got).abs() < 1e-14,
                "endpoint {i}: expected {expected}, got {got}"
            );
        }
    }

    #[test]
    fn hermite_resample_matrix_linear_case() {
        // f(t) = 2t + 1, f'(t) = 2 (constant derivative)
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![1.0, 3.0, 5.0]; // dim=1
        let derivs = vec![2.0, 2.0, 2.0];
        let target = vec![0.25, 0.5, 1.5];
        let hermite = hermite_resample_matrix(&times, &states, &derivs, 1, &target);
        let linear = resample_matrix(&times, &states, 1, &target);
        for (i, (&h, &l)) in hermite.iter().zip(linear.iter()).enumerate() {
            assert!((h - l).abs() < 1e-13, "point {i}: hermite={h}, linear={l}");
        }
    }

    #[test]
    fn hermite_resample_matrix_cubic_exact() {
        // f(t) = t^3, f'(t) = 3*t^2 — Hermite should reproduce exactly.
        let times = vec![0.0, 1.0, 2.0];
        let states: Vec<f64> = times.iter().map(|&t| t * t * t).collect();
        let derivs: Vec<f64> = times.iter().map(|&t| 3.0 * t * t).collect();
        let targets = vec![0.25, 0.5, 0.75, 1.25, 1.5, 1.75];
        let result = hermite_resample_matrix(&times, &states, &derivs, 1, &targets);
        for (i, (&t, &val)) in targets.iter().zip(result.iter()).enumerate() {
            let expected = t * t * t;
            assert!(
                (val - expected).abs() < 1e-12,
                "t={t}: expected {expected}, got {val} (point {i})"
            );
        }
    }

    #[test]
    fn hermite_resample_with_derivatives_reproduces_knot_rows_exactly() {
        // Resampling AT the source knots must copy both the state and the
        // derivative rows exactly (this is what makes the run-surface
        // grid resample lossless when the grid times are stitched knots).
        let times = vec![0.0, 1.5, 4.0];
        let states = vec![10.0, -2.0, 20.0, 3.5, 30.0, 0.25]; // dim=2
        let derivs = vec![5.0, 1.0, -4.0, 2.0, 7.0, -0.5];
        let (s, d) =
            hermite_resample_matrix_with_derivatives(&times, &states, &derivs, 2, &times);
        assert_eq!(s.len(), 6);
        assert_eq!(d.len(), 6);
        for i in 0..6 {
            assert!(
                (s[i] - states[i]).abs() < 1e-14,
                "state {i}: expected {}, got {}",
                states[i],
                s[i]
            );
            assert!(
                (d[i] - derivs[i]).abs() < 1e-14,
                "derivative {i}: expected {}, got {}",
                derivs[i],
                d[i]
            );
        }
    }

    #[test]
    fn hermite_resample_with_derivatives_states_match_stateonly_resample() {
        // The state block must be bit-compatible with the existing
        // state-only resample (same interpolant, same bracketing).
        let times: Vec<f64> = vec![0.0, 1.0, 2.0, 3.5];
        let states: Vec<f64> = times.iter().map(|&t| (0.7 * t).sin()).collect();
        let derivs: Vec<f64> = times.iter().map(|&t| 0.7 * (0.7 * t).cos()).collect();
        let targets = vec![0.1, 0.9, 1.3, 2.2, 3.4];
        let (s, _) =
            hermite_resample_matrix_with_derivatives(&times, &states, &derivs, 1, &targets);
        let s_only = hermite_resample_matrix(&times, &states, &derivs, 1, &targets);
        assert_eq!(s, s_only, "state blocks must agree exactly");
    }

    #[test]
    fn hermite_resample_with_derivatives_cubic_derivative_exact() {
        // f(t) = t^3: the interpolant is exact, so the emitted derivative
        // rows must be f'(t) = 3 t^2 at every off-knot target.
        let times = vec![0.0, 1.0, 2.0];
        let states: Vec<f64> = times.iter().map(|&t| t * t * t).collect();
        let derivs: Vec<f64> = times.iter().map(|&t| 3.0 * t * t).collect();
        let targets = vec![0.25, 0.5, 0.75, 1.25, 1.5, 1.75];
        let (_, d) =
            hermite_resample_matrix_with_derivatives(&times, &states, &derivs, 1, &targets);
        for (i, (&t, &val)) in targets.iter().zip(d.iter()).enumerate() {
            let expected = 3.0 * t * t;
            assert!(
                (val - expected).abs() < 1e-12,
                "t={t}: expected derivative {expected}, got {val} (point {i})"
            );
        }
    }
}
