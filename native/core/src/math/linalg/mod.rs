use nalgebra::{DMatrix, DVector, Matrix6, linalg::SVD};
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
        if self
            .eigenvalues
            .iter()
            .chain(self.eigenvectors.iter())
            .any(|value| !complex_is_finite(*value))
        {
            return false;
        }
        if self.eigenvectors.chunks_exact(6).any(|column| {
            let norm = column
                .iter()
                .fold(0.0_f64, |norm, value| norm.hypot(value.norm()));
            !norm.is_finite() || norm <= EIGENVECTOR_ZERO_TOLERANCE
        }) {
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

const EIGENVECTOR_ZERO_TOLERANCE: f64 = 1.0e-14;
const EIGENPAIR_RELATIVE_RESIDUAL_TOLERANCE: f64 = 1.0e-8;

#[inline]
fn complex_is_finite(value: Complex<f64>) -> bool {
    value.re.is_finite() && value.im.is_finite()
}

/// Extract complex eigenvalues from the quasi-upper-triangular Schur T matrix.
///
/// Real eigenvalues appear as 1×1 diagonal blocks. Each 2×2 block is solved
/// from its trace and determinant and may yield a real or conjugate pair.
fn schur_eigenvalues(t: &Matrix6<f64>) -> LeibnizResult<Vec<Complex<f64>>> {
    let mut eigs: Vec<Complex<f64>> = Vec::with_capacity(6);
    let mut i = 0usize;
    while i < 6 {
        if i + 1 < 6 && t[(i + 1, i)] != 0.0 {
            let a = t[(i, i)];
            let b = t[(i, i + 1)];
            let c = t[(i + 1, i)];
            let d = t[(i + 1, i + 1)];
            let mean = 0.5 * (a + d);
            let radicand = (0.5 * (a - d)).powi(2) + b * c;
            if !mean.is_finite() || !radicand.is_finite() {
                return Err(LeibnizError::runtime(
                    "6x6 Schur block produced a non-finite eigenvalue",
                ));
            }
            if radicand >= 0.0 {
                let root = radicand.sqrt();
                eigs.push(Complex::new(mean + root, 0.0));
                eigs.push(Complex::new(mean - root, 0.0));
            } else {
                let imaginary = (-radicand).sqrt();
                eigs.push(Complex::new(mean, imaginary));
                eigs.push(Complex::new(mean, -imaginary));
            }
            i += 2;
        } else {
            eigs.push(Complex::new(t[(i, i)], 0.0));
            i += 1;
        }
    }
    if eigs.len() != 6 || eigs.iter().any(|value| !complex_is_finite(*value)) {
        return Err(LeibnizError::runtime(
            "6x6 Schur decomposition did not produce six finite eigenvalues",
        ));
    }
    Ok(eigs)
}

/// Remove small imaginary/real noise below `tol`.
#[inline]
fn clean_complex(z: Complex<f64>, tol: f64) -> Complex<f64> {
    let re = if z.re.abs() < tol { 0.0 } else { z.re };
    let im = if z.im.abs() < tol { 0.0 } else { z.im };
    Complex::new(re, im)
}

/// Return the permutation that sorts eigenvalues by |λ| descending.
fn magnitude_descending_permutation(eigs: &[Complex<f64>]) -> Vec<usize> {
    let n = eigs.len();
    let mut perm: Vec<usize> = (0..n).collect();
    perm.sort_by(|&a, &b| {
        eigs[b]
            .norm()
            .total_cmp(&eigs[a].norm())
            .then_with(|| a.cmp(&b))
    });
    perm
}

/// Pivot-normalize a complex 6-vector (divide by its first non-negligible
/// component) and ensure a positive real pivot for effectively-real vectors.
/// Matches hiten's `_sort_eigenvalues` normalization step exactly.
fn pivot_normalize(v: &mut [Complex<f64>; 6]) -> LeibnizResult<()> {
    if v.iter().any(|value| !complex_is_finite(*value)) {
        return Err(LeibnizError::runtime(
            "eigenvector contains a non-finite component",
        ));
    }
    let pivot_index = v
        .iter()
        .position(|value| value.norm() > EIGENVECTOR_ZERO_TOLERANCE)
        .ok_or_else(|| LeibnizError::runtime("eigenvector has zero magnitude"))?;
    let pivot = v[pivot_index];
    for value in v.iter_mut() {
        *value = clean_complex(*value / pivot, EIGENVECTOR_ZERO_TOLERANCE);
    }
    if v.iter().any(|value| !complex_is_finite(*value)) {
        return Err(LeibnizError::runtime(
            "eigenvector normalization produced a non-finite component",
        ));
    }
    Ok(())
}

/// Compute the right singular vector spanning the numerical null space of
/// `(A - λI)` and reject SVD non-convergence or a degenerate result.
fn null_vector(a: &Matrix6<f64>, lambda: Complex<f64>) -> LeibnizResult<[Complex<f64>; 6]> {
    let mut shifted = Matrix6::<Complex<f64>>::zeros();
    for r in 0..6 {
        for c in 0..6 {
            shifted[(r, c)] = Complex::new(a[(r, c)], 0.0);
        }
        shifted[(r, r)] -= lambda;
    }
    let decomposition = SVD::try_new(shifted, false, true, 1.0e-14, 10_000)
        .ok_or_else(|| LeibnizError::runtime("complex eigenvector SVD did not converge"))?;
    let v_t = decomposition
        .v_t
        .ok_or_else(|| LeibnizError::runtime("complex eigenvector SVD omitted V^H"))?;
    let minimum_index = decomposition
        .singular_values
        .iter()
        .enumerate()
        .min_by(|(_, left), (_, right)| left.total_cmp(right))
        .map(|(index, _)| index)
        .ok_or_else(|| LeibnizError::runtime("complex eigenvector SVD had no singular values"))?;
    let mut vector = [Complex::new(0.0, 0.0); 6];
    for column in 0..6 {
        vector[column] = v_t[(minimum_index, column)].conj();
    }
    pivot_normalize(&mut vector)?;
    Ok(vector)
}

fn eigenpair_residual(
    matrix: &Matrix6<f64>,
    lambda: Complex<f64>,
    vector: &[Complex<f64>; 6],
) -> LeibnizResult<(f64, f64)> {
    let mut residual_norm = 0.0_f64;
    let mut vector_norm = 0.0_f64;
    let mut matrix_norm = 0.0_f64;
    for row in 0..6 {
        let mut product = Complex::new(0.0, 0.0);
        for column in 0..6 {
            product += Complex::new(matrix[(row, column)], 0.0) * vector[column];
            matrix_norm = matrix_norm.hypot(matrix[(row, column)].abs());
        }
        residual_norm = residual_norm.hypot((product - lambda * vector[row]).norm());
        vector_norm = vector_norm.hypot(vector[row].norm());
    }
    let scale = (matrix_norm + lambda.norm()) * vector_norm;
    if !residual_norm.is_finite() || !scale.is_finite() || vector_norm <= EIGENVECTOR_ZERO_TOLERANCE
    {
        return Err(LeibnizError::runtime(
            "eigenpair residual evaluation was non-finite or degenerate",
        ));
    }
    Ok((residual_norm, scale))
}

fn validate_eigenpair(
    matrix: &Matrix6<f64>,
    lambda: Complex<f64>,
    vector: &[Complex<f64>; 6],
) -> LeibnizResult<()> {
    let (residual, scale) = eigenpair_residual(matrix, lambda, vector)?;
    let tolerance = EIGENPAIR_RELATIVE_RESIDUAL_TOLERANCE * scale.max(f64::MIN_POSITIVE);
    if residual > tolerance {
        return Err(LeibnizError::runtime(format!(
            "eigenpair residual {residual:.3e} exceeds scale-aware tolerance {tolerance:.3e}"
        )));
    }
    Ok(())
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
///
/// # Errors
///
/// Returns an error when the matrix or classification tolerance is non-finite,
/// an eigenvector is unavailable or degenerate, or any sorted eigenpair fails
/// its scale-aware residual check.
pub fn eigenvalue_decomposition(
    a: &[f64; 36],
    delta: f64,
    discrete: bool,
) -> LeibnizResult<EigenResult> {
    if a.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "eigendecomposition requires a finite 6x6 matrix",
        ));
    }
    if !delta.is_finite() || delta < 0.0 {
        return Err(LeibnizError::validation(
            "eigendecomposition classification tolerance must be finite and non-negative",
        ));
    }
    let mat = Matrix6::from_row_slice(a);
    let (_q, t) = mat.schur().unpack();
    let unsorted_eigenvalues = schur_eigenvalues(&t)?;
    let unsorted_eigenvectors = unsorted_eigenvalues
        .iter()
        .copied()
        .map(|lambda| {
            let vector = null_vector(&mat, lambda)?;
            validate_eigenpair(&mat, lambda, &vector)?;
            Ok(vector)
        })
        .collect::<LeibnizResult<Vec<_>>>()?;

    // One explicit permutation governs both halves of every eigenpair.
    let permutation = magnitude_descending_permutation(&unsorted_eigenvalues);
    let eigenvalues = permutation
        .iter()
        .map(|&source| unsorted_eigenvalues[source])
        .collect::<Vec<_>>();
    let mut eigenvectors: Vec<Complex<f64>> = Vec::with_capacity(36);
    for &source in &permutation {
        eigenvectors.extend_from_slice(&unsorted_eigenvectors[source]);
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

    let result = EigenResult {
        eigenvalues,
        eigenvectors,
        stable_idx,
        unstable_idx,
        center_idx,
    };
    if !result.validate_correspondence() {
        return Err(LeibnizError::runtime(
            "eigendecomposition produced an incomplete or non-finite correspondence",
        ));
    }
    Ok(result)
}

/// Compute the three Floquet stability indices νᵢ = (λᵢ + 1/λᵢ) / 2 for a
/// 6×6 monodromy matrix supplied as a row-major `[f64; 36]` array.
///
/// Returns `(nu, eigenvalues)` where both arrays have length 3 and 6
/// respectively, sorted by |λ| descending.
///
/// ## Ordering guarantee (differs from hiten's robust backend)
///
/// hiten's `_sort_eigenvalues` **preserves** numpy's arbitrary eigenvalue
/// order — making ν indices platform-dependent. This implementation sorts by
/// |λ| descending first (matching `rtbp.py`'s explicit sort), then applies
/// a deterministic complete pairing strategy:
///
/// 1. Reciprocal pairs whose members both have |λ| ≈ 1 come first.
/// 2. Remaining pairs are ordered by their larger magnitude, descending.
/// 3. Each ν uses the larger-magnitude member in the exact
///    `(λ + 1/λ) / 2` formula; its partner validates reciprocal completeness.
///
/// # Errors
///
/// Returns an error unless the tolerance is finite and in `(0, 1)`, the
/// residual-checked eigensystem is complete, and all six eigenvalues admit one
/// complete set of exactly three finite reciprocal pairs.
pub fn stability_indices(
    m: &[f64; 36],
    tol: f64,
) -> LeibnizResult<([Complex<f64>; 3], [Complex<f64>; 6])> {
    if !tol.is_finite() || tol <= 0.0 || tol >= 1.0 {
        return Err(LeibnizError::validation(
            "Floquet reciprocal-pair tolerance must be finite and in (0, 1)",
        ));
    }
    let decomposition = eigenvalue_decomposition(m, tol, true)?;
    let eigenvalues: [Complex<f64>; 6] = decomposition
        .eigenvalues
        .try_into()
        .map_err(|_| LeibnizError::runtime("Floquet analysis requires exactly six eigenvalues"))?;
    let pairs = reciprocal_eigenvalue_pairs(&eigenvalues, tol)?;
    let mut indices = [Complex::new(0.0, 0.0); 3];
    for (slot, (left, right)) in pairs.into_iter().enumerate() {
        let representative = if eigenvalues[left].norm() >= eigenvalues[right].norm() {
            eigenvalues[left]
        } else {
            eigenvalues[right]
        };
        if !complex_is_finite(representative) || representative.norm() <= EIGENVECTOR_ZERO_TOLERANCE
        {
            return Err(LeibnizError::runtime(
                "Floquet stability index requires a finite non-zero representative eigenvalue",
            ));
        }
        let reciprocal = Complex::new(1.0, 0.0) / representative;
        let index = (representative + reciprocal) / Complex::new(2.0, 0.0);
        if !complex_is_finite(index) {
            return Err(LeibnizError::runtime(
                "Floquet reciprocal pair produced a non-finite stability index",
            ));
        }
        indices[slot] = index;
    }
    Ok((indices, eigenvalues))
}

fn reciprocal_pair_residual(left: Complex<f64>, right: Complex<f64>) -> f64 {
    let product = left * right;
    (product - Complex::new(1.0, 0.0)).norm() / product.norm().max(1.0)
}

fn reciprocal_eigenvalue_pairs(
    eigenvalues: &[Complex<f64>; 6],
    tolerance: f64,
) -> LeibnizResult<[(usize, usize); 3]> {
    if eigenvalues
        .iter()
        .any(|value| !complex_is_finite(*value) || value.norm() <= EIGENVECTOR_ZERO_TOLERANCE)
    {
        return Err(LeibnizError::runtime(
            "Floquet reciprocal pairing requires six finite non-zero eigenvalues",
        ));
    }

    fn search(
        eigenvalues: &[Complex<f64>; 6],
        tolerance: f64,
        used: &mut [bool; 6],
        pairs: &mut Vec<(usize, usize)>,
        score: f64,
        best: &mut Option<(f64, Vec<(usize, usize)>)>,
    ) {
        let Some(left) = used.iter().position(|value| !*value) else {
            if pairs.len() == 3
                && best
                    .as_ref()
                    .is_none_or(|(best_score, _)| score < *best_score)
            {
                *best = Some((score, pairs.clone()));
            }
            return;
        };
        used[left] = true;
        for right in left + 1..6 {
            if used[right] {
                continue;
            }
            let residual = reciprocal_pair_residual(eigenvalues[left], eigenvalues[right]);
            if residual > tolerance {
                continue;
            }
            used[right] = true;
            pairs.push((left, right));
            search(eigenvalues, tolerance, used, pairs, score + residual, best);
            pairs.pop();
            used[right] = false;
        }
        used[left] = false;
    }

    let mut best = None;
    search(
        eigenvalues,
        tolerance,
        &mut [false; 6],
        &mut Vec::with_capacity(3),
        0.0,
        &mut best,
    );
    let (_, mut pairs) = best.ok_or_else(|| {
        LeibnizError::runtime(
            "Floquet analysis requires exactly three complete reciprocal eigenvalue pairs",
        )
    })?;
    pairs.sort_by(|&(left_a, right_a), &(left_b, right_b)| {
        let unit_a = (eigenvalues[left_a].norm() - 1.0)
            .abs()
            .max((eigenvalues[right_a].norm() - 1.0).abs())
            <= tolerance;
        let unit_b = (eigenvalues[left_b].norm() - 1.0)
            .abs()
            .max((eigenvalues[right_b].norm() - 1.0).abs())
            <= tolerance;
        unit_b.cmp(&unit_a).then_with(|| {
            eigenvalues[left_b]
                .norm()
                .max(eigenvalues[right_b].norm())
                .total_cmp(&eigenvalues[left_a].norm().max(eigenvalues[right_a].norm()))
        })
    });
    pairs.try_into().map_err(|_| {
        LeibnizError::runtime("Floquet analysis did not produce exactly three reciprocal pairs")
    })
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
mod eigensystem_tests {
    use super::*;

    fn diagonal6(values: [f64; 6]) -> [f64; 36] {
        let mut matrix = [0.0; 36];
        for (index, value) in values.into_iter().enumerate() {
            matrix[index * 6 + index] = value;
        }
        matrix
    }

    #[test]
    fn eigendecomposition_preserves_sorted_eigenpair_correspondence_and_residuals() {
        let matrix = diagonal6([0.5, 3.0, -2.0, 1.0, 0.25, 4.0]);
        let result = eigenvalue_decomposition(&matrix, 1.0e-9, true)
            .expect("finite diagonal eigensystem should decompose");
        let expected = [4.0, 3.0, -2.0, 1.0, 0.5, 0.25];

        assert!(result.validate_correspondence());
        for (index, expected_value) in expected.into_iter().enumerate() {
            assert!((result.eigenvalues[index].re - expected_value).abs() < 1.0e-12);
            let vector = std::array::from_fn(|row| result.eigenvectors[index * 6 + row]);
            let (residual, scale) = eigenpair_residual(
                &Matrix6::from_row_slice(&matrix),
                result.eigenvalues[index],
                &vector,
            )
            .expect("returned eigenpair residual should be finite");
            assert!(
                residual <= EIGENPAIR_RELATIVE_RESIDUAL_TOLERANCE * scale.max(f64::MIN_POSITIVE),
                "sorted pair {index} has residual {residual:.3e} at scale {scale:.3e}"
            );
        }
    }

    #[test]
    fn stability_indices_reject_missing_reciprocal_pairs_without_nan_padding() {
        let matrix = diagonal6([4.0, 3.0, 2.0, 0.5, 1.0 / 3.0, 0.2]);
        let error = stability_indices(&matrix, 1.0e-9)
            .expect_err("an incomplete reciprocal spectrum must not produce indices");

        assert!(
            error
                .to_string()
                .contains("exactly three complete reciprocal")
        );
    }

    #[test]
    fn stability_indices_return_three_finite_indices_for_complete_reciprocal_spectrum() {
        let matrix = diagonal6([4.0, 3.0, 2.0, 0.5, 1.0 / 3.0, 0.25]);
        let (indices, eigenvalues) = stability_indices(&matrix, 1.0e-9)
            .expect("three complete reciprocal pairs should be accepted");

        assert!(indices.iter().all(|value| complex_is_finite(*value)));
        assert!(eigenvalues.iter().all(|value| complex_is_finite(*value)));
    }

    #[test]
    fn stability_indices_use_exact_reciprocal_formula_not_pair_average() {
        let matrix = diagonal6([4.0, 3.0, 2.0, 0.5001, 1.0 / 3.0, 0.25]);
        let (indices, _) = stability_indices(&matrix, 1.0e-3)
            .expect("inexact reciprocal partner lies inside declared tolerance");
        let expected = (2.0 + 0.5) / 2.0;

        assert!(
            indices
                .iter()
                .any(|index| (index.re - expected).abs() < 1.0e-12),
            "indices {indices:?} must use lambda + 1/lambda, not pair averaging"
        );
    }

    #[test]
    fn stability_indices_accept_complex_unit_pair_and_two_real_reciprocal_pairs() {
        let angle = 0.4_f64;
        let (sin_angle, cos_angle) = angle.sin_cos();
        let mut matrix = [0.0; 36];
        matrix[0] = cos_angle;
        matrix[1] = -sin_angle;
        matrix[6] = sin_angle;
        matrix[7] = cos_angle;
        matrix[14] = 3.0;
        matrix[21] = 2.0;
        matrix[28] = 0.5;
        matrix[35] = 1.0 / 3.0;

        let (indices, eigenvalues) = stability_indices(&matrix, 1.0e-9)
            .expect("complex unit pair and real reciprocal pairs should be complete");
        assert!(indices.iter().all(|value| complex_is_finite(*value)));
        assert!(eigenvalues.iter().all(|value| complex_is_finite(*value)));
    }

    #[test]
    fn eigensystem_operations_reject_nonfinite_input_and_tolerance() {
        let mut matrix = diagonal6([4.0, 3.0, 2.0, 0.5, 1.0 / 3.0, 0.25]);
        matrix[7] = f64::NAN;

        assert!(eigenvalue_decomposition(&matrix, 1.0e-9, true).is_err());
        assert!(stability_indices(&diagonal6([1.0; 6]), f64::NAN).is_err());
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
