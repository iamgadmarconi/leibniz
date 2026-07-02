use nalgebra::{DMatrix, DVector, Matrix6};
use num_complex::Complex;

/// Linear algebra utilities for dynamical-systems analysis.
///
/// Provides eigenvalue decomposition, subspace classification, and Floquet
/// stability indices for 6×6 real matrices arising from CR3BP monodromy /
/// Jacobian computations.
///
/// All matrices are supplied as row-major flat `[f64; 36]` arrays.
use crate::runtime::errors::{LeibnizError, LeibnizResult};

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// Eigendecomposition result for a 6×6 real matrix.
///
/// Eigenvalues and eigenvectors are sorted by |λ| descending.
/// Eigenvectors are pivot-normalized and stored column-major as a flat
/// `Vec<Complex<f64>>` of length 36 (column 0 first, then column 1, …).
#[derive(Debug, Clone)]
pub struct EigenResult {
    /// Eigenvalues sorted by |λ| descending.
    pub eigenvalues: Vec<Complex<f64>>,
    /// Eigenvectors, column-major 6×6, pivot-normalized.
    pub eigenvectors: Vec<Complex<f64>>,
    /// Indices (into `eigenvalues`) classified as stable.
    pub stable_idx: Vec<usize>,
    /// Indices classified as unstable.
    pub unstable_idx: Vec<usize>,
    /// Indices classified as center (neutral).
    pub center_idx: Vec<usize>,
}

impl EigenResult {
    /// Validate that eigenvalues and eigenvectors have consistent dimensions
    /// and that the classification indices cover all eigenvalues exactly once.
    ///
    /// Returns `true` when:
    /// - There are exactly 6 eigenvalues (for a 6x6 system).
    /// - There are exactly 36 eigenvector components (6 columns of 6 elements).
    /// - The union of stable, unstable, and center indices covers [0..6)
    ///   with no duplicates and no out-of-bounds references.
    pub fn validate_correspondence(&self) -> bool {
        let n = self.eigenvalues.len();
        if n != 6 || self.eigenvectors.len() != 36 {
            return false;
        }
        let total = self.stable_idx.len() + self.unstable_idx.len() + self.center_idx.len();
        if total != n {
            return false;
        }
        let mut seen = [false; 6];
        for &idx in self
            .stable_idx
            .iter()
            .chain(self.unstable_idx.iter())
            .chain(self.center_idx.iter())
        {
            if idx >= n || seen[idx] {
                return false;
            }
            seen[idx] = true;
        }
        true
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DenseSolveOptions {
    pub condition_threshold: f64,
    pub regularization: f64,
}

impl Default for DenseSolveOptions {
    fn default() -> Self {
        Self {
            condition_threshold: 1.0e8,
            regularization: 1.0e-12,
        }
    }
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

/// Extract complex eigenvalues from the quasi-upper-triangular Schur T matrix.
///
/// Real eigenvalues appear as 1×1 diagonal blocks; complex conjugate pairs
/// appear as 2×2 blocks  [[a, b], [c, a]] with b·c < 0.
fn schur_eigenvalues(t: &Matrix6<f64>) -> Vec<Complex<f64>> {
    let mut eigs: Vec<Complex<f64>> = Vec::with_capacity(6);
    let mut i = 0usize;
    while i < 6 {
        if i + 1 < 6 && t[(i + 1, i)] != 0.0 {
            // 2×2 block → complex conjugate pair: eigenvalues = a ± sqrt(b*c)
            let a = t[(i, i)];
            let b = t[(i, i + 1)];
            let c = t[(i + 1, i)];
            let disc = b * c; // b*c < 0 for genuine complex pairs
            let im = (-disc).sqrt();
            eigs.push(Complex::new(a, im));
            eigs.push(Complex::new(a, -im));
            i += 2;
        } else {
            eigs.push(Complex::new(t[(i, i)], 0.0));
            i += 1;
        }
    }
    eigs
}

/// Remove small imaginary/real noise below `tol`.
#[inline]
fn clean_complex(z: Complex<f64>, tol: f64) -> Complex<f64> {
    let re = if z.re.abs() < tol { 0.0 } else { z.re };
    let im = if z.im.abs() < tol { 0.0 } else { z.im };
    Complex::new(re, im)
}

/// Sort eigenvalues by |λ| descending and return the sort permutation.
fn sort_by_magnitude_desc(eigs: &mut Vec<Complex<f64>>) -> Vec<usize> {
    let n = eigs.len();
    let mut perm: Vec<usize> = (0..n).collect();
    perm.sort_by(|&a, &b| {
        eigs[b]
            .norm()
            .partial_cmp(&eigs[a].norm())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let sorted: Vec<Complex<f64>> = perm.iter().map(|&i| eigs[i]).collect();
    *eigs = sorted;
    perm
}

/// Pivot-normalize a complex 6-vector (divide by its first non-negligible
/// component) and ensure a positive real pivot for effectively-real vectors.
/// Matches hiten's `_sort_eigenvalues` normalization step exactly.
fn pivot_normalize(v: &mut [Complex<f64>; 6]) {
    const TOL: f64 = 1e-14;
    // Find pivot index
    let pivot_idx = v.iter().position(|z| z.norm() > TOL);
    if let Some(p) = pivot_idx {
        let pivot = v[p];
        if pivot.norm() > TOL {
            for z in v.iter_mut() {
                *z /= pivot;
            }
        }
        // Zero out infinitesimals
        for z in v.iter_mut() {
            *z = clean_complex(*z, TOL);
        }
        // Deterministic sign for effectively-real vectors
        let max_imag = v.iter().map(|z| z.im.abs()).fold(0.0_f64, f64::max);
        if max_imag < TOL && v[p].re < 0.0 {
            for z in v.iter_mut() {
                z.re = -z.re;
                z.im = -z.im;
            }
        }
    }
}

/// Compute eigenvectors corresponding to a set of complex eigenvalues by
/// building the null space of (A - λI) via Gaussian elimination with partial
/// pivoting. For a 6×6 system this is fast enough without any crate.
fn null_vector(a: &Matrix6<f64>, lambda: Complex<f64>) -> [Complex<f64>; 6] {
    // Build complex (A - λI)
    let mut m = [[Complex::new(0.0, 0.0); 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            m[r][c] = Complex::new(a[(r, c)], 0.0);
        }
        m[r][r] -= lambda;
    }

    // Forward elimination with partial pivoting
    let n = 6usize;
    for col in 0..n {
        // Find pivot
        let pivot_row = (col..n).max_by(|&a, &b| {
            m[a][col]
                .norm()
                .partial_cmp(&m[b][col].norm())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        if let Some(pr) = pivot_row {
            m.swap(col, pr);
        }
        let diag = m[col][col];
        if diag.norm() < 1e-30 {
            continue;
        }
        for r in (col + 1)..n {
            let factor = m[r][col] / diag;
            for c in col..n {
                let sub = factor * m[col][c];
                m[r][c] -= sub;
            }
        }
    }

    // Back substitution: free variable at last position = 1
    let mut x = [Complex::new(0.0, 0.0); 6];
    x[n - 1] = Complex::new(1.0, 0.0);
    for row in (0..n - 1).rev() {
        let mut s = Complex::new(0.0, 0.0);
        for c in (row + 1)..n {
            s += m[row][c] * x[c];
        }
        let d = m[row][row];
        x[row] = if d.norm() > 1e-30 {
            -s / d
        } else {
            Complex::new(0.0, 0.0)
        };
    }
    x
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute the eigendecomposition of a 6×6 real matrix supplied as a
/// row-major `[f64; 36]` array.
///
/// Eigenvalues are sorted by |λ| descending. Eigenvectors are
/// pivot-normalized (matching hiten's `_sort_eigenvalues` convention).
///
/// Classification:
/// - `discrete = true`  (monodromy matrix): stable ↔ `|λ| < 1 − δ`,
///   unstable ↔ `|λ| > 1 + δ`, center otherwise.
/// - `discrete = false` (Jacobian / flow): stable ↔ `Re(λ) < −δ`,
///   unstable ↔ `Re(λ) > +δ`, center otherwise.
pub fn eigenvalue_decomposition(a: &[f64; 36], delta: f64, discrete: bool) -> EigenResult {
    let mat = Matrix6::from_row_slice(a);
    let (q, t) = mat.schur().unpack();

    let mut eigenvalues = schur_eigenvalues(&t);
    // Clean small noise
    for ev in eigenvalues.iter_mut() {
        *ev = clean_complex(*ev, 1e-12);
    }
    // Sort |λ| descending — makes output deterministic (hiten's
    // `_sort_eigenvalues` preserves numpy's arbitrary order; we do better)
    sort_by_magnitude_desc(&mut eigenvalues);

    // Compute and normalize eigenvectors
    let mut eigenvectors: Vec<Complex<f64>> = Vec::with_capacity(36);
    for &lambda in &eigenvalues {
        let mut v = null_vector(&mat, lambda);
        // Fall back to Schur Q columns for real eigenvalues (more numerically
        // stable than the null-space solver for near-degenerate cases)
        if lambda.im.abs() < 1e-12 {
            let col_idx = eigenvalues
                .iter()
                .position(|&ev| (ev - lambda).norm() < 1e-10)
                .unwrap_or(0);
            if col_idx < 6 {
                for row in 0..6 {
                    v[row] = Complex::new(q[(row, col_idx)], 0.0);
                }
            }
        }
        pivot_normalize(&mut v);
        eigenvectors.extend_from_slice(&v);
    }

    // Classify
    let mut stable_idx = Vec::new();
    let mut unstable_idx = Vec::new();
    let mut center_idx = Vec::new();
    for (i, &ev) in eigenvalues.iter().enumerate() {
        if discrete {
            let mag = ev.norm();
            if mag < 1.0 - delta {
                stable_idx.push(i);
            } else if mag > 1.0 + delta {
                unstable_idx.push(i);
            } else {
                center_idx.push(i);
            }
        } else {
            if ev.re < -delta {
                stable_idx.push(i);
            } else if ev.re > delta {
                unstable_idx.push(i);
            } else {
                center_idx.push(i);
            }
        }
    }

    EigenResult {
        eigenvalues,
        eigenvectors,
        stable_idx,
        unstable_idx,
        center_idx,
    }
}

/// Compute the three Floquet stability indices νᵢ = (λᵢ + 1/λᵢ) / 2 for a
/// 6×6 monodromy matrix supplied as a row-major `[f64; 36]` array.
///
/// Returns `(nu, eigenvalues)` where both slices have length 3 and 6
/// respectively, sorted by |λ| descending.  Missing indices are filled with
/// `Complex::new(NaN, NaN)`.
///
/// ## Ordering guarantee (differs from hiten's robust backend)
///
/// hiten's `_sort_eigenvalues` **preserves** numpy's arbitrary eigenvalue
/// order — making ν indices platform-dependent. This implementation sorts by
/// |λ| descending first (matching `rtbp.py`'s explicit sort), then applies
/// the same pair-finding strategy:
///
/// 1. Trivial pair (|λ| ≈ 1) → ν[0]
/// 2. First non-trivial reciprocal pair → ν[1]
/// 3. Second non-trivial reciprocal pair → ν[2]
pub fn stability_indices(m: &[f64; 36], tol: f64) -> ([Complex<f64>; 3], [Complex<f64>; 6]) {
    let mat = Matrix6::from_row_slice(m);
    let (_q, t) = mat.schur().unpack();

    let mut eigs = schur_eigenvalues(&t);
    for ev in eigs.iter_mut() {
        *ev = clean_complex(*ev, 1e-12);
    }
    // Deterministic: sort by |λ| descending
    sort_by_magnitude_desc(&mut eigs);

    let eigs6: [Complex<f64>; 6] = eigs
        .clone()
        .try_into()
        .unwrap_or_else(|_| [Complex::new(f64::NAN, f64::NAN); 6]);

    let n = eigs.len();
    let mut used = [false; 6];
    let mut nu_list: Vec<Complex<f64>> = Vec::with_capacity(3);

    // Step 1: trivial near-unit-magnitude pair first
    let unit_indices: Vec<usize> = (0..n)
        .filter(|&i| !used[i] && (eigs[i].norm() - 1.0).abs() <= tol)
        .collect();

    match unit_indices.len() {
        0 => {}
        1 => {
            let i0 = unit_indices[0];
            nu_list.push(stability_index(eigs[i0]));
            used[i0] = true;
        }
        _ => {
            let (i0, i1) = (unit_indices[0], unit_indices[1]);
            nu_list.push(stability_index(eigs[i0]));
            used[i0] = true;
            used[i1] = true;
        }
    }

    // Step 2: reciprocal pairs among the rest
    for i in 0..n {
        if used[i] {
            continue;
        }
        let ev = eigs[i];
        if ev.norm() < tol * tol {
            used[i] = true;
            continue;
        }
        let target = Complex::new(1.0, 0.0) / ev;
        let match_j = (i + 1..n).find(|&j| !used[j] && (eigs[j] - target).norm() <= tol);
        if let Some(j) = match_j {
            nu_list.push(stability_index(ev));
            used[i] = true;
            used[j] = true;
        } else {
            used[i] = true;
        }
        if nu_list.len() >= 3 {
            break;
        }
    }

    // Pad to length 3
    while nu_list.len() < 3 {
        nu_list.push(Complex::new(f64::NAN, f64::NAN));
    }

    let nu = [nu_list[0], nu_list[1], nu_list[2]];
    (nu, eigs6)
}

#[inline]
fn stability_index(lambda: Complex<f64>) -> Complex<f64> {
    (lambda + Complex::new(1.0, 0.0) / lambda) / Complex::new(2.0, 0.0)
}

fn dense_matrix_from_row_slice(
    values: &[f64],
    rows: usize,
    cols: usize,
) -> LeibnizResult<DMatrix<f64>> {
    if rows == 0 || cols == 0 {
        return Err(LeibnizError::validation(
            "dense matrix dimensions must be greater than zero",
        ));
    }
    if values.len() != rows * cols {
        return Err(LeibnizError::validation(format!(
            "dense matrix expected {} values for shape ({rows}, {cols}), got {}",
            rows * cols,
            values.len()
        )));
    }
    Ok(DMatrix::from_row_slice(rows, cols, values))
}

fn dense_vector_from_slice(values: &[f64], expected_len: usize) -> LeibnizResult<DVector<f64>> {
    if values.len() != expected_len {
        return Err(LeibnizError::validation(format!(
            "dense vector expected length {expected_len}, got {}",
            values.len()
        )));
    }
    Ok(DVector::from_column_slice(values))
}

pub fn estimate_condition_number(values: &[f64], rows: usize, cols: usize) -> LeibnizResult<f64> {
    let a = dense_matrix_from_row_slice(values, rows, cols)?;
    let svd = a.svd(false, false);
    let mut sigma_max = 0.0_f64;
    let mut sigma_min = f64::INFINITY;
    for sigma in svd.singular_values.iter().copied() {
        sigma_max = sigma_max.max(sigma);
        if sigma > 1.0e-15 {
            sigma_min = sigma_min.min(sigma);
        }
    }
    if sigma_max == 0.0 || !sigma_min.is_finite() {
        return Ok(f64::INFINITY);
    }
    Ok(sigma_max / sigma_min)
}

pub fn solve_square_system(values: &[f64], dim: usize, rhs: &[f64]) -> LeibnizResult<Vec<f64>> {
    let a = dense_matrix_from_row_slice(values, dim, dim)?;
    let b = dense_vector_from_slice(rhs, dim)?;

    if let Some(x) = a.clone().lu().solve(&b) {
        return Ok(x.as_slice().to_vec());
    }
    if let Some(x) = a.clone().qr().solve(&b) {
        return Ok(x.as_slice().to_vec());
    }
    let x = a
        .svd(true, true)
        .solve(&b, 1.0e-12)
        .map_err(|err| LeibnizError::Runtime(format!("dense square solve failed: {err}")))?;
    Ok(x.as_slice().to_vec())
}

pub fn solve_square_regularized(
    values: &[f64],
    dim: usize,
    rhs: &[f64],
    lambda_reg: f64,
) -> LeibnizResult<Vec<f64>> {
    let mut a = dense_matrix_from_row_slice(values, dim, dim)?;
    let b = dense_vector_from_slice(rhs, dim)?;
    for i in 0..dim {
        a[(i, i)] += lambda_reg;
    }

    if let Some(x) = a.clone().lu().solve(&b) {
        return Ok(x.as_slice().to_vec());
    }
    if let Some(x) = a.clone().qr().solve(&b) {
        return Ok(x.as_slice().to_vec());
    }
    let x = a
        .svd(true, true)
        .solve(&b, 1.0e-12)
        .map_err(|err| LeibnizError::Runtime(format!("regularized dense solve failed: {err}")))?;
    Ok(x.as_slice().to_vec())
}

pub fn solve_least_squares(
    values: &[f64],
    rows: usize,
    cols: usize,
    rhs: &[f64],
    lambda_reg: f64,
) -> LeibnizResult<Vec<f64>> {
    let a = dense_matrix_from_row_slice(values, rows, cols)?;
    let b = dense_vector_from_slice(rhs, rows)?;
    let at = a.transpose();

    if rows < cols {
        // Underdetermined system: the normal matrix AᵀA (cols×cols) has rank
        // at most `rows`, so the normal-equation path below would be singular
        // and LU could return a garbage "solution". Solve the minimum-norm
        // problem x = Aᵀ (A Aᵀ + λI)⁻¹ (−b) through the rows×rows Gram matrix
        // instead (the standard pseudo-inverse formulation for rows < cols).
        let mut gram = &a * &at;
        if lambda_reg > 0.0 {
            for i in 0..rows {
                gram[(i, i)] += lambda_reg;
            }
        }
        let neg_b = -&b;
        if let Some(y) = gram.clone().lu().solve(&neg_b) {
            return Ok((&at * y).as_slice().to_vec());
        }
        if let Some(y) = gram.qr().solve(&neg_b) {
            return Ok((&at * y).as_slice().to_vec());
        }
        let x = a.svd(true, true).solve(&neg_b, 1.0e-12).map_err(|err| {
            LeibnizError::Runtime(format!("minimum-norm least-squares solve failed: {err}"))
        })?;
        return Ok(x.as_slice().to_vec());
    }

    let mut normal = &at * &a;
    if lambda_reg > 0.0 {
        for i in 0..cols {
            normal[(i, i)] += lambda_reg;
        }
    }
    let rhs_normal = -(&at * &b);

    if let Some(x) = normal.clone().lu().solve(&rhs_normal) {
        return Ok(x.as_slice().to_vec());
    }
    if let Some(x) = normal.clone().qr().solve(&rhs_normal) {
        return Ok(x.as_slice().to_vec());
    }
    let x = a
        .svd(true, true)
        .solve(&(-b), 1.0e-12)
        .map_err(|err| LeibnizError::Runtime(format!("least-squares solve failed: {err}")))?;
    Ok(x.as_slice().to_vec())
}

pub fn solve_dense_update(
    jacobian: &[f64],
    rows: usize,
    cols: usize,
    residual: &[f64],
    options: DenseSolveOptions,
) -> LeibnizResult<Vec<f64>> {
    let cond = estimate_condition_number(jacobian, rows, cols)?;
    let lambda_reg = if !cond.is_finite() || cond > options.condition_threshold {
        options.regularization
    } else {
        0.0
    };

    if rows == cols {
        let neg_residual: Vec<f64> = residual.iter().map(|value| -*value).collect();
        if lambda_reg > 0.0 {
            solve_square_regularized(jacobian, rows, &neg_residual, lambda_reg)
        } else {
            solve_square_system(jacobian, rows, &neg_residual)
        }
    } else {
        solve_least_squares(jacobian, rows, cols, residual, lambda_reg)
    }
}

#[cfg(test)]
mod dense_solve_tests {
    use super::*;

    #[test]
    fn solves_square_system() {
        let a = [
            3.0, 1.0, //
            1.0, 2.0,
        ];
        let b = [9.0, 8.0];
        let x = solve_square_system(&a, 2, &b).unwrap();
        assert!((x[0] - 2.0).abs() < 1.0e-12);
        assert!((x[1] - 3.0).abs() < 1.0e-12);
    }

    #[test]
    fn solves_rectangular_least_squares_update() {
        let j = [
            1.0, 0.0, //
            0.0, 1.0, //
            1.0, 1.0,
        ];
        let r = [1.0, -2.0, 0.5];
        let delta = solve_dense_update(&j, 3, 2, &r, DenseSolveOptions::default()).unwrap();
        assert_eq!(delta.len(), 2);
        assert!(delta.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn solves_underdetermined_minimum_norm_update() {
        // 2x3 underdetermined system: AᵀA is singular, so the update must come
        // from the minimum-norm (Gram matrix) path and satisfy J·δ = −r exactly.
        let j = [
            1.0, 0.0, 2.0, //
            0.0, 1.0, -1.0,
        ];
        let r = [3.0, -4.0];
        let delta = solve_dense_update(&j, 2, 3, &r, DenseSolveOptions::default()).unwrap();
        assert_eq!(delta.len(), 3);
        let jd0 = j[0] * delta[0] + j[1] * delta[1] + j[2] * delta[2];
        let jd1 = j[3] * delta[0] + j[4] * delta[1] + j[5] * delta[2];
        assert!((jd0 + r[0]).abs() < 1.0e-10, "row 0 not solved: {jd0}");
        assert!((jd1 + r[1]).abs() < 1.0e-10, "row 1 not solved: {jd1}");
    }
}
