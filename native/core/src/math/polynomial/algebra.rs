/// Per-homogeneous-degree algebraic kernels.
///
/// Each function operates on a **single** homogeneous coefficient slice
/// `&[Complex<f64>]` plus its degree and the shared `IndexTables`.
/// This mirrors the `_poly_*` kernels in `hiten.algorithms.polynomial.algebra`.
///
/// Convention for the 6 canonical variables: [q0, q1, q2, p0, p1, p2].
/// Position variables are indices 0..2, momenta are indices 3..5.
/// The Poisson bracket sums over the 3 conjugate pairs (qi, pi).
use num_complex::Complex;

use super::base::{IndexTables, N_VARS, decode_multiindex, encode_multiindex};

pub type C64 = Complex<f64>;

// ---------------------------------------------------------------------------
// Element-wise primitives
// ---------------------------------------------------------------------------

/// Add two coefficient arrays element-wise into `out`.
/// Matches Python's `_poly_add`.
pub fn poly_add(p: &[C64], q: &[C64], out: &mut [C64]) {
    debug_assert_eq!(p.len(), q.len());
    debug_assert_eq!(p.len(), out.len());
    for i in 0..p.len() {
        out[i] = p[i] + q[i];
    }
}

/// Scale a coefficient array by a complex scalar into `out`.
/// Matches Python's `_poly_scale`.
pub fn poly_scale(p: &[C64], alpha: C64, out: &mut [C64]) {
    debug_assert_eq!(p.len(), out.len());
    for i in 0..p.len() {
        out[i] = alpha * p[i];
    }
}

/// Zero all coefficients whose absolute value is ≤ `tol` (in-place).
/// Matches Python's `_poly_clean_inplace`.
pub fn poly_clean_inplace(p: &mut Vec<C64>, tol: f64) {
    for c in p.iter_mut() {
        if c.norm() <= tol {
            *c = C64::new(0.0, 0.0);
        }
    }
}

/// Return a copy of `p` with coefficients |c| ≤ `tol` zeroed.
/// Matches Python's `_poly_clean`.
pub fn poly_clean(p: &[C64], tol: f64) -> Vec<C64> {
    p.iter()
        .map(|&c| {
            if c.norm() <= tol {
                C64::new(0.0, 0.0)
            } else {
                c
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Degree inference
// ---------------------------------------------------------------------------

/// Infer the homogeneous degree of a coefficient array by matching its length
/// against `tables.psi[N_VARS][d]`.
/// Returns `None` if no matching degree is found.
/// Matches Python's `_get_degree`.
pub fn get_degree(p: &[C64], tables: &IndexTables) -> Option<usize> {
    let n = p.len();
    if n == 0 {
        return None;
    }
    for d in 0..=tables.max_deg {
        if tables.psi[N_VARS][d] as usize == n {
            return Some(d);
        }
    }
    None
}

// ---------------------------------------------------------------------------
// Multiplication
// ---------------------------------------------------------------------------

/// Multiply two homogeneous polynomials of degrees `deg_p` and `deg_q`.
/// Returns a coefficient array for degree `deg_p + deg_q`.
/// Matches Python's `_poly_mul`.
pub fn poly_mul(
    p: &[C64],
    deg_p: usize,
    q: &[C64],
    deg_q: usize,
    tables: &IndexTables,
) -> Vec<C64> {
    let deg_r = deg_p + deg_q;
    let out_len = tables.monomial_count(deg_r);
    let mut r = vec![C64::new(0.0, 0.0); out_len];

    let mut ki = [0usize; N_VARS];
    let mut kj = [0usize; N_VARS];
    let mut ks = [0usize; N_VARS];

    for (i, &pi) in p.iter().enumerate() {
        if pi == C64::new(0.0, 0.0) {
            continue;
        }
        let ki_packed = tables.clmo[deg_p][i];
        let k = decode_multiindex(ki_packed, deg_p);
        ki.copy_from_slice(&k);

        for (j, &qj) in q.iter().enumerate() {
            if qj == C64::new(0.0, 0.0) {
                continue;
            }
            let kj_packed = tables.clmo[deg_q][j];
            let k2 = decode_multiindex(kj_packed, deg_q);
            kj.copy_from_slice(&k2);

            for m in 0..N_VARS {
                ks[m] = ki[m] + kj[m];
            }
            if let Some(idx) = encode_multiindex(&ks, deg_r, tables) {
                r[idx] += pi * qj;
            }
        }
    }
    r
}

// ---------------------------------------------------------------------------
// Differentiation
// ---------------------------------------------------------------------------

/// Partial derivative of a homogeneous degree-`degree` polynomial w.r.t.
/// variable `var` (0-based). Returns coefficients for degree `degree - 1`
/// (or degree 0 if `degree == 0`, which gives the zero polynomial).
/// Matches Python's `_poly_diff`.
pub fn poly_diff(p: &[C64], var: usize, degree: usize, tables: &IndexTables) -> Vec<C64> {
    if degree == 0 {
        return vec![C64::new(0.0, 0.0); tables.monomial_count(0)];
    }
    let out_deg = degree - 1;
    let out_len = tables.monomial_count(out_deg);
    let mut dp = vec![C64::new(0.0, 0.0); out_len];

    let mut k = [0usize; N_VARS];
    for (i, &coeff) in p.iter().enumerate() {
        if coeff == C64::new(0.0, 0.0) {
            continue;
        }
        let packed = tables.clmo[degree][i];
        let decoded = decode_multiindex(packed, degree);
        k.copy_from_slice(&decoded);

        let exp = k[var];
        if exp == 0 {
            continue;
        }
        k[var] = exp - 1;
        if let Some(idx) = encode_multiindex(&k, out_deg, tables) {
            dp[idx] += coeff * C64::new(exp as f64, 0.0);
        }
        k[var] = exp; // restore for next iteration
    }
    dp
}

// ---------------------------------------------------------------------------
// Integration
// ---------------------------------------------------------------------------

/// Antiderivative of a homogeneous degree-`degree` polynomial w.r.t. variable
/// `var`. Returns coefficients for degree `degree + 1`.  Integration constant = 0.
/// Matches Python's `_poly_integrate`.
pub fn poly_integrate(p: &[C64], var: usize, degree: usize, tables: &IndexTables) -> Vec<C64> {
    let out_deg = degree + 1;
    let out_len = tables.monomial_count(out_deg);
    let mut ip = vec![C64::new(0.0, 0.0); out_len];

    let mut k = [0usize; N_VARS];
    for (i, &coeff) in p.iter().enumerate() {
        if coeff == C64::new(0.0, 0.0) {
            continue;
        }
        let packed = tables.clmo[degree][i];
        let decoded = decode_multiindex(packed, degree);
        k.copy_from_slice(&decoded);

        let exp = k[var];
        k[var] = exp + 1;
        let new_coeff = coeff / C64::new((exp + 1) as f64, 0.0);
        if let Some(idx) = encode_multiindex(&k, out_deg, tables) {
            ip[idx] += new_coeff;
        }
        k[var] = exp; // restore
    }
    ip
}

// ---------------------------------------------------------------------------
// Poisson bracket
// ---------------------------------------------------------------------------

/// Poisson bracket {p, q} of two homogeneous polynomials.
///
/// {p, q} = Σ_{i=0}^{2} (∂p/∂q_i · ∂q/∂p_i − ∂p/∂p_i · ∂q/∂q_i)
///
/// Output degree = `deg_p + deg_q - 2`.  Returns the zero polynomial when
/// either input is degree 0 (constant).  Matches Python's `_poly_poisson`.
pub fn poly_poisson(
    p: &[C64],
    deg_p: usize,
    q: &[C64],
    deg_q: usize,
    tables: &IndexTables,
) -> Vec<C64> {
    // If either factor is degree 0, the Poisson bracket is identically zero.
    if deg_p == 0 || deg_q == 0 {
        return vec![C64::new(0.0, 0.0); tables.monomial_count(0)];
    }

    let deg_r = deg_p + deg_q - 2;
    let out_len = tables.monomial_count(deg_r);
    let mut r = vec![C64::new(0.0, 0.0); out_len];

    let deg_dp = deg_p - 1; // degree of ∂p/∂xi
    let deg_dq = deg_q - 1; // degree of ∂q/∂xi

    for coord in 0..3usize {
        // ∂p/∂q_coord and ∂q/∂p_coord
        let dpx = poly_diff(p, coord, deg_p, tables); // ∂p/∂q_i
        let dqp = poly_diff(q, coord + 3, deg_q, tables); // ∂q/∂p_i
        let term1 = poly_mul(&dpx, deg_dp, &dqp, deg_dq, tables);
        if term1.len() == out_len {
            for i in 0..out_len {
                r[i] += term1[i];
            }
        }

        // ∂p/∂p_coord and ∂q/∂q_coord
        let dpp = poly_diff(p, coord + 3, deg_p, tables); // ∂p/∂p_i
        let dqx = poly_diff(q, coord, deg_q, tables); // ∂q/∂q_i
        let term2 = poly_mul(&dpp, deg_dp, &dqx, deg_dq, tables);
        if term2.len() == out_len {
            for i in 0..out_len {
                r[i] -= term2[i];
            }
        }
    }
    r
}

// ---------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------

/// Maximum polynomial degree supported by [`poly_evaluate`]'s fixed power table.
///
/// The power table is `[[C64; POW_TABLE_LEN]; N_VARS]` and is indexed by
/// exponent `e` in `0..=degree`, so `degree` must be strictly less than this.
const POW_TABLE_LEN: usize = 64;

/// Evaluate a homogeneous degree-`degree` polynomial at a complex point.
/// Uses a pre-computed power table to avoid redundant exponentiation.
/// Matches Python's `_poly_evaluate`.
///
/// # Panics
/// Panics (in debug builds) if `degree >= 64`: the internal power table has a
/// fixed capacity of 64 exponents (`0..=63`), so a homogeneous degree of 64 or
/// more would index out of bounds. This mirrors the crate-wide `max_deg`
/// clamp of 63 (see `IndexTables`), so within-contract polynomials never hit
/// this bound.
pub fn poly_evaluate(p: &[C64], degree: usize, point: &[C64; N_VARS], tables: &IndexTables) -> C64 {
    if p.is_empty() {
        return C64::new(0.0, 0.0);
    }

    debug_assert!(
        degree < POW_TABLE_LEN,
        "poly_evaluate: degree {degree} exceeds power-table capacity {POW_TABLE_LEN}"
    );

    // Build power table: pow_table[v][e] = point[v]^e
    let mut pow_table = [[C64::new(0.0, 0.0); POW_TABLE_LEN]; N_VARS];
    for v in 0..N_VARS {
        pow_table[v][0] = C64::new(1.0, 0.0);
        for e in 1..=degree {
            pow_table[v][e] = pow_table[v][e - 1] * point[v];
        }
    }

    let mut total = C64::new(0.0, 0.0);
    for (i, &coeff) in p.iter().enumerate() {
        if coeff == C64::new(0.0, 0.0) {
            continue;
        }
        let exps = decode_multiindex(tables.clmo[degree][i], degree);
        let mut term = C64::new(1.0, 0.0);
        for v in 0..N_VARS {
            term *= pow_table[v][exps[v]];
        }
        total += coeff * term;
    }
    total
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::{super::base::IndexTables, *};

    fn tables() -> IndexTables {
        IndexTables::new(8)
    }

    // Helper: build the coefficient vector for x_var^1 at degree 1
    fn unit_variable(var: usize, tables: &IndexTables) -> Vec<C64> {
        let mut k = [0usize; N_VARS];
        k[var] = 1;
        let mut p = vec![C64::new(0.0, 0.0); tables.monomial_count(1)];
        if let Some(idx) = encode_multiindex(&k, 1, tables) {
            p[idx] = C64::new(1.0, 0.0);
        }
        p
    }

    #[test]
    fn poly_add_basic() {
        let t = tables();
        let a = vec![C64::new(1.0, 0.0); t.monomial_count(2)];
        let b = vec![C64::new(2.0, 0.0); t.monomial_count(2)];
        let mut out = vec![C64::new(0.0, 0.0); t.monomial_count(2)];
        poly_add(&a, &b, &mut out);
        assert!(out.iter().all(|&c| (c - C64::new(3.0, 0.0)).norm() < 1e-14));
    }

    #[test]
    fn poly_scale_basic() {
        let t = tables();
        let a = vec![C64::new(2.0, 0.0); t.monomial_count(2)];
        let mut out = vec![C64::new(0.0, 0.0); t.monomial_count(2)];
        poly_scale(&a, C64::new(3.0, 0.0), &mut out);
        assert!(out.iter().all(|&c| (c - C64::new(6.0, 0.0)).norm() < 1e-14));
    }

    #[test]
    fn mul_degree_adds() {
        let t = tables();
        let x0 = unit_variable(0, &t); // q0
        let x1 = unit_variable(1, &t); // q1
        // x0 * x1 should give a degree-2 polynomial with exactly one nonzero term
        let prod = poly_mul(&x0, 1, &x1, 1, &t);
        assert_eq!(prod.len(), t.monomial_count(2));
        let nonzero: Vec<_> = prod.iter().filter(|&&c| c.norm() > 1e-14).collect();
        assert_eq!(nonzero.len(), 1);
        assert!((nonzero[0] - C64::new(1.0, 0.0)).norm() < 1e-14);
    }

    #[test]
    fn diff_of_linear_is_constant() {
        let t = tables();
        let x0 = unit_variable(0, &t); // q0, degree 1
        let dp = poly_diff(&x0, 0, 1, &t); // ∂/∂q0 of q0 = 1
        assert_eq!(dp.len(), t.monomial_count(0)); // degree 0 has 1 term
        assert!((dp[0] - C64::new(1.0, 0.0)).norm() < 1e-14);
    }

    #[test]
    fn diff_of_wrong_variable_is_zero() {
        let t = tables();
        let x0 = unit_variable(0, &t); // q0
        let dp = poly_diff(&x0, 1, 1, &t); // ∂/∂q1 of q0 = 0
        assert!(dp.iter().all(|c| c.norm() < 1e-14));
    }

    #[test]
    fn integrate_diff_roundtrip() {
        // ∫ (∂p/∂x) dx  must give back p  (up to integration constant)
        let t = tables();
        // Build  x0^2  at degree 2
        let mut k = [0usize; N_VARS];
        k[0] = 2;
        let mut p = vec![C64::new(0.0, 0.0); t.monomial_count(2)];
        let idx = encode_multiindex(&k, 2, &t).unwrap();
        p[idx] = C64::new(1.0, 0.0);

        let dp = poly_diff(&p, 0, 2, &t); // 2*x0
        let ip = poly_integrate(&dp, 0, 1, &t); // x0^2  (integration constant=0)
        assert_eq!(ip.len(), p.len());
        for i in 0..p.len() {
            assert!((ip[i] - p[i]).norm() < 1e-12, "at i={i}");
        }
    }

    #[test]
    fn poisson_canonical_relation() {
        // {q0, p0} = 1  (the fundamental Poisson relation)
        let t = tables();
        let q0 = unit_variable(0, &t); // q0
        let p0 = unit_variable(3, &t); // p0
        let bracket = poly_poisson(&q0, 1, &p0, 1, &t); // degree 0 result
        assert_eq!(bracket.len(), t.monomial_count(0));
        assert!(
            (bracket[0] - C64::new(1.0, 0.0)).norm() < 1e-14,
            "{{q0,p0}} should be 1, got {:?}",
            bracket[0]
        );
    }

    #[test]
    fn poisson_antisymmetric() {
        // {p, q} = -{q, p}
        let t = tables();
        let q0 = unit_variable(0, &t);
        let p0 = unit_variable(3, &t);
        let pq = poly_poisson(&q0, 1, &p0, 1, &t);
        let qp = poly_poisson(&p0, 1, &q0, 1, &t);
        for (a, b) in pq.iter().zip(qp.iter()) {
            assert!((a + b).norm() < 1e-14, "{a} + {b} should be 0");
        }
    }

    #[test]
    fn evaluate_linear() {
        let t = tables();
        // q0 evaluated at (3, 0, 0, 0, 0, 0) should give 3
        let q0 = unit_variable(0, &t);
        let point = [
            C64::new(3.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let val = poly_evaluate(&q0, 1, &point, &t);
        assert!((val - C64::new(3.0, 0.0)).norm() < 1e-14);
    }

    #[test]
    fn clean_zeros() {
        let t = tables();
        let mut p = vec![C64::new(1e-16, 0.0); t.monomial_count(2)];
        p[0] = C64::new(1.0, 0.0);
        let cleaned = poly_clean(&p, 1e-14);
        assert!((cleaned[0] - C64::new(1.0, 0.0)).norm() < 1e-14);
        assert!(cleaned[1..].iter().all(|c| c.norm() < 1e-30));
    }
}
