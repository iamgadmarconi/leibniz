/// Full polynomial (list-of-homogeneous-parts) operations.
///
/// A `Poly` is `Vec<Vec<C64>>` where index = homogeneous degree.
/// `poly[d]` holds the coefficient array for the degree-d part.
///
/// Ports `hiten.algorithms.polynomial.operations` entirely.
/// All functions are pure (no mutation of inputs) unless noted otherwise.
use super::algebra::{
    C64, poly_clean, poly_diff, poly_evaluate as alg_poly_evaluate, poly_integrate, poly_mul,
    poly_poisson,
};
use super::base::{
    IndexTables, N_VARS, decode_multiindex, encode_multiindex, zero_list as base_zero_list,
};

/// A polynomial stored as a list of homogeneous coefficient arrays.
/// `poly[d]` = coefficients for degree `d`.
pub type Poly = Vec<Vec<C64>>;

// ---------------------------------------------------------------------------
// Allocation helpers
// ---------------------------------------------------------------------------

/// Zero polynomial with parts allocated for degrees 0..=max_deg.
/// Matches Python's `_polynomial_zero_list`.
pub fn zero_list(max_deg: usize, tables: &IndexTables) -> Poly {
    base_zero_list(max_deg, tables)
}

/// Polynomial representing the single variable `x_{var_idx}`.
/// Matches Python's `_polynomial_variable`.
pub fn poly_variable(var_idx: usize, max_deg: usize, tables: &IndexTables) -> Poly {
    let mut p = zero_list(max_deg, tables);
    if max_deg >= 1 {
        let mut k = [0usize; N_VARS];
        k[var_idx] = 1;
        if let Some(idx) = encode_multiindex(&k, 1, tables) {
            if idx < p[1].len() {
                p[1][idx] = C64::new(1.0, 0.0);
            }
        }
    }
    p
}

/// List of polynomials, one per variable.
/// Matches Python's `_polynomial_variables_list`.
pub fn poly_variables_list(max_deg: usize, tables: &IndexTables) -> Vec<Poly> {
    (0..N_VARS)
        .map(|v| poly_variable(v, max_deg, tables))
        .collect()
}

// ---------------------------------------------------------------------------
// In-place addition
// ---------------------------------------------------------------------------

/// `p += scale * q` for each homogeneous degree, in-place on `p`.
///
/// `max_deg` bounds how many degrees to touch; pass `None` to process all
/// degrees common to both polynomials.
/// Matches Python's `_polynomial_add_inplace`.
pub fn add_inplace(p: &mut Poly, q: &Poly, scale: C64, max_deg: Option<usize>) {
    let limit = match max_deg {
        Some(d) => (d + 1).min(p.len()).min(q.len()),
        None => p.len().min(q.len()),
    };
    for d in 0..limit {
        if q[d].is_empty() || p[d].is_empty() {
            continue;
        }
        if scale == C64::new(1.0, 0.0) {
            for i in 0..p[d].len() {
                p[d][i] += q[d][i];
            }
        } else if scale == C64::new(-1.0, 0.0) {
            for i in 0..p[d].len() {
                p[d][i] -= q[d][i];
            }
        } else {
            for i in 0..p[d].len() {
                p[d][i] += scale * q[d][i];
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Multiplication and exponentiation
// ---------------------------------------------------------------------------

/// Multiply two polynomials, truncating to degree `max_deg`.
/// Matches Python's `_polynomial_multiply`.
pub fn multiply(p: &Poly, q: &Poly, max_deg: usize, tables: &IndexTables) -> Poly {
    let mut r = zero_list(max_deg, tables);
    for d1 in 0..=max_deg {
        if d1 >= p.len() {
            continue;
        }
        if p[d1].iter().all(|c| c.norm() == 0.0) {
            continue;
        }
        for d2 in 0..=(max_deg - d1) {
            if d2 >= q.len() {
                continue;
            }
            if q[d2].iter().all(|c| c.norm() == 0.0) {
                continue;
            }
            let res_deg = d1 + d2;
            let prod = poly_mul(&p[d1], d1, &q[d2], d2, tables);
            debug_assert_eq!(prod.len(), r[res_deg].len());
            for i in 0..r[res_deg].len() {
                r[res_deg][i] += prod[i];
            }
        }
    }
    r
}

/// Raise polynomial `p` to integer power `k` via binary exponentiation,
/// truncating to degree `max_deg`.
/// Matches Python's `_polynomial_power`.
pub fn power(p: &Poly, k: usize, max_deg: usize, tables: &IndexTables) -> Poly {
    // p^0 = 1 (constant polynomial)
    let mut result = zero_list(max_deg, tables);
    if !result[0].is_empty() {
        result[0][0] = C64::new(1.0, 0.0);
    }
    if k == 0 {
        return result;
    }

    // Clone needed: p is borrowed and base is reassigned during exponentiation.
    let mut base: Poly = p.to_vec();
    let mut exp = k;
    while exp > 0 {
        if exp % 2 == 1 {
            result = multiply(&result, &base, max_deg, tables);
        }
        if exp > 1 {
            base = multiply(&base, &base, max_deg, tables);
        }
        exp /= 2;
    }
    result
}

// ---------------------------------------------------------------------------
// Poisson bracket
// ---------------------------------------------------------------------------

/// Poisson bracket {p, q} of two full polynomials, truncated to `max_deg`.
/// Matches Python's `_polynomial_poisson_bracket`.
pub fn poisson_bracket(p: &Poly, q: &Poly, max_deg: usize, tables: &IndexTables) -> Poly {
    let mut r = zero_list(max_deg, tables);
    for d1 in 0..p.len() {
        if p[d1].iter().all(|c| c.norm() == 0.0) {
            continue;
        }
        for d2 in 0..q.len() {
            if q[d2].iter().all(|c| c.norm() == 0.0) {
                continue;
            }
            if d1 + d2 < 2 {
                continue;
            } // result degree d1+d2-2 < 0
            let res_deg = d1 + d2 - 2;
            if res_deg > max_deg {
                continue;
            }
            let term = poly_poisson(&p[d1], d1, &q[d2], d2, tables);
            if term.len() == r[res_deg].len() {
                for i in 0..r[res_deg].len() {
                    r[res_deg][i] += term[i];
                }
            }
        }
    }
    r
}

// ---------------------------------------------------------------------------
// Cleaning and degree queries
// ---------------------------------------------------------------------------

/// Copy polynomial with coefficients |c| ≤ tol zeroed.
/// Matches Python's `_polynomial_clean`.
pub fn clean(p: &Poly, tol: f64) -> Poly {
    p.iter().map(|row| poly_clean(row, tol)).collect()
}

/// Highest degree `d` for which `p[d]` has any nonzero coefficient.
/// Returns `None` for the zero polynomial.
/// Matches Python's `_polynomial_degree`.
pub fn degree(p: &Poly) -> Option<usize> {
    for d in (0..p.len()).rev() {
        if p[d].iter().any(|c| c.norm() > 0.0) {
            return Some(d);
        }
    }
    None
}

// ---------------------------------------------------------------------------
// Calculus on full polynomials
// ---------------------------------------------------------------------------

/// Partial derivative of `p` w.r.t. variable `var_idx`.
/// Result is a polynomial with parts for degrees 0..=(max_deg - 1).
/// Matches Python's `_polynomial_differentiate`.
pub fn differentiate(p: &Poly, var_idx: usize, tables: &IndexTables) -> Poly {
    let max_deg = p.len().saturating_sub(1);
    let deriv_max = if max_deg == 0 { 0 } else { max_deg - 1 };
    let mut dp = zero_list(deriv_max, tables);
    for d_orig in 1..=max_deg {
        let d_res = d_orig - 1;
        if d_orig >= p.len() {
            continue;
        }
        if p[d_orig].iter().all(|c| c.norm() == 0.0) {
            continue;
        }
        let term = poly_diff(&p[d_orig], var_idx, d_orig, tables);
        if d_res < dp.len() && term.len() == dp[d_res].len() {
            dp[d_res] = term;
        }
    }
    dp
}

/// Jacobian: array of N_VARS partial derivatives of `p`.
/// Matches Python's `_polynomial_jacobian`.
pub fn jacobian(p: &Poly, tables: &IndexTables) -> Vec<Poly> {
    (0..N_VARS).map(|v| differentiate(p, v, tables)).collect()
}

/// Evaluate a full polynomial at a complex point.
/// Matches Python's `_polynomial_evaluate`.
pub fn evaluate(p: &Poly, point: &[C64; N_VARS], tables: &IndexTables) -> C64 {
    let mut total = C64::new(0.0, 0.0);
    for (d, coeffs) in p.iter().enumerate() {
        if !coeffs.is_empty() {
            total += alg_poly_evaluate(coeffs, d, point, tables);
        }
    }
    total
}

/// Antiderivative of `p` w.r.t. variable `var_idx`.
/// Result has parts for degrees 0..=(max_deg + 1).  Integration constant = 0.
/// Matches Python's `_polynomial_integrate`.
pub fn integrate(p: &Poly, var_idx: usize, tables: &IndexTables) -> Poly {
    let max_deg = p.len().saturating_sub(1);
    let int_max = max_deg + 1;
    let mut ip = zero_list(int_max, tables);
    for (d_orig, coeffs) in p.iter().enumerate() {
        if coeffs.iter().all(|c| c.norm() == 0.0) {
            continue;
        }
        let d_res = d_orig + 1;
        let term = poly_integrate(coeffs, var_idx, d_orig, tables);
        if d_res < ip.len() && term.len() == ip[d_res].len() {
            for i in 0..ip[d_res].len() {
                ip[d_res][i] += term[i];
            }
        }
    }
    ip
}

// ---------------------------------------------------------------------------
// Linear and affine variable substitution
// ---------------------------------------------------------------------------

/// Build the 6 polynomials L_i = Σ_j C[i,j] * x_j after a linear change of
/// variables.  C is a 6×6 complex matrix in row-major order.
/// Matches Python's `_linear_variable_polys`.
pub fn linear_variable_polys(
    c: &[[C64; N_VARS]; N_VARS],
    max_deg: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let basis: Vec<Poly> = (0..N_VARS)
        .map(|j| poly_variable(j, max_deg, tables))
        .collect();
    let mut result = Vec::with_capacity(N_VARS);
    for row in c.iter() {
        let mut li = zero_list(max_deg, tables);
        for (j, &cij) in row.iter().enumerate() {
            if cij == C64::new(0.0, 0.0) {
                continue;
            }
            add_inplace(&mut li, &basis[j], cij, Some(max_deg));
        }
        result.push(li);
    }
    result
}

/// Build the 6 affine polynomials L_i = Σ_j C[i,j]*x_j + shifts[i].
/// Matches Python's `_linear_affine_variable_polys`.
pub fn linear_affine_variable_polys(
    c: &[[C64; N_VARS]; N_VARS],
    shifts: &[C64; N_VARS],
    max_deg: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let mut var_polys = linear_variable_polys(c, max_deg, tables);
    for (i, poly) in var_polys.iter_mut().enumerate() {
        let delta = shifts[i];
        if delta == C64::new(0.0, 0.0) {
            continue;
        }
        if !poly[0].is_empty() {
            poly[0][0] += delta;
        }
    }
    var_polys
}

/// Substitute a linear change of variables into polynomial `p`.
///
/// Each old variable x_i is replaced by L_i = Σ_j C[i,j] * x_j.
/// Result is cleaned with threshold `tol`.
/// Matches Python's `_substitute_linear`.
pub fn substitute_linear(
    p: &Poly,
    c: &[[C64; N_VARS]; N_VARS],
    max_deg: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    let var_polys = linear_variable_polys(c, max_deg, tables);
    substitute_inner(p, &var_polys, max_deg, tol, tables)
}

/// Substitute an affine change of variables into polynomial `p`.
///
/// Each old variable x_i is replaced by Σ_j C[i,j]*x_j + shifts[i].
/// Matches Python's `_substitute_affine`.
pub fn substitute_affine(
    p: &Poly,
    c: &[[C64; N_VARS]; N_VARS],
    shifts: &[C64; N_VARS],
    max_deg: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    let var_polys = linear_affine_variable_polys(c, shifts, max_deg, tables);
    substitute_inner(p, &var_polys, max_deg, tol, tables)
}

/// Shared monomial-by-monomial substitution loop used by both `substitute_linear`
/// and `substitute_affine`.  For each monomial coeff * x^k in `p`, computes
/// coeff * Π_i var_polys[i]^{k_i} and accumulates into the result.
fn substitute_inner(
    p: &Poly,
    var_polys: &[Poly],
    max_deg: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    let mut poly_new = zero_list(max_deg, tables);

    for (deg, coeffs) in p.iter().enumerate() {
        if coeffs.iter().all(|c| c.norm() == 0.0) {
            continue;
        }
        for (pos, &coeff) in coeffs.iter().enumerate() {
            if coeff.norm() == 0.0 {
                continue;
            }
            let packed = tables.clmo[deg][pos];
            let k = decode_multiindex(packed, deg);

            // Start with the scalar coefficient as a constant polynomial
            let mut term = zero_list(max_deg, tables);
            if !term[0].is_empty() {
                term[0][0] = coeff;
            }

            // Multiply by var_polys[i]^{k[i]} for each variable
            for i in 0..N_VARS {
                if k[i] == 0 {
                    continue;
                }
                let pwr = power(&var_polys[i], k[i], max_deg, tables);
                term = multiply(&term, &pwr, max_deg, tables);
            }

            add_inplace(&mut poly_new, &term, C64::new(1.0, 0.0), Some(max_deg));
        }
    }

    clean(&poly_new, tol)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::super::base::IndexTables;
    use super::*;

    fn tables() -> IndexTables {
        IndexTables::new(8)
    }

    fn one_poly(max_deg: usize, tables: &IndexTables) -> Poly {
        // constant polynomial = 1
        let mut p = zero_list(max_deg, tables);
        p[0][0] = C64::new(1.0, 0.0);
        p
    }

    fn var_poly(v: usize, max_deg: usize, tables: &IndexTables) -> Poly {
        poly_variable(v, max_deg, tables)
    }

    #[test]
    fn degree_of_zero_is_none() {
        let t = tables();
        let p = zero_list(4, &t);
        assert_eq!(degree(&p), None);
    }

    #[test]
    fn degree_of_constant() {
        let t = tables();
        let p = one_poly(4, &t);
        assert_eq!(degree(&p), Some(0));
    }

    #[test]
    fn degree_of_variable() {
        let t = tables();
        let p = var_poly(0, 4, &t);
        assert_eq!(degree(&p), Some(1));
    }

    #[test]
    fn multiply_variables() {
        let t = tables();
        let q0 = var_poly(0, 4, &t);
        let q1 = var_poly(1, 4, &t);
        let prod = multiply(&q0, &q1, 4, &t);
        assert_eq!(degree(&prod), Some(2));
    }

    #[test]
    fn power_x0_cubed() {
        let t = tables();
        let x0 = var_poly(0, 6, &t);
        let p = power(&x0, 3, 6, &t);
        assert_eq!(degree(&p), Some(3));
        // Evaluate at (2, 0, 0, 0, 0, 0): should give 8
        let pt = [
            C64::new(2.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let val = evaluate(&p, &pt, &t);
        assert!((val - C64::new(8.0, 0.0)).norm() < 1e-12, "got {val}");
    }

    #[test]
    fn add_inplace_scale() {
        let t = tables();
        let mut p = zero_list(2, &t);
        p[0][0] = C64::new(1.0, 0.0);
        let mut q = zero_list(2, &t);
        q[0][0] = C64::new(3.0, 0.0);
        add_inplace(&mut p, &q, C64::new(2.0, 0.0), None);
        assert!((p[0][0] - C64::new(7.0, 0.0)).norm() < 1e-14);
    }

    #[test]
    fn differentiate_then_integrate() {
        // ∂/∂q0 (q0^2) = 2*q0  and  ∫ 2*q0 dq0 = q0^2
        let t = tables();
        let x0 = var_poly(0, 4, &t);
        // build x0^2
        let x0_sq = multiply(&x0, &x0, 4, &t);
        let dp = differentiate(&x0_sq, 0, &t);
        let ip = integrate(&dp, 0, &t);

        // evaluate both at a test point
        let pt = [
            C64::new(2.5, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let v_orig = evaluate(&x0_sq, &pt, &t);
        let v_roundtrip = evaluate(&ip, &pt, &t);
        assert!(
            (v_orig - v_roundtrip).norm() < 1e-12,
            "{v_orig} vs {v_roundtrip}"
        );
    }

    #[test]
    fn poisson_bracket_canonical() {
        // {q0, p0} = 1
        let t = tables();
        let q0 = var_poly(0, 4, &t);
        let p0 = var_poly(3, 4, &t);
        let bracket = poisson_bracket(&q0, &p0, 4, &t);
        assert_eq!(degree(&bracket), Some(0));
        assert!((bracket[0][0] - C64::new(1.0, 0.0)).norm() < 1e-14);
    }

    #[test]
    fn jacobian_length() {
        let t = tables();
        let x0 = var_poly(0, 4, &t);
        let jac = jacobian(&x0, &t);
        assert_eq!(jac.len(), N_VARS);
        // ∂x0/∂x0 = 1,  ∂x0/∂xi = 0 for i≠0
        let pt = [C64::new(1.0, 0.0); N_VARS];
        let v0 = evaluate(&jac[0], &pt, &t);
        assert!((v0 - C64::new(1.0, 0.0)).norm() < 1e-14);
        for i in 1..N_VARS {
            let vi = evaluate(&jac[i], &pt, &t);
            assert!(vi.norm() < 1e-14, "jac[{i}] should be 0, got {vi}");
        }
    }

    #[test]
    fn substitute_linear_identity() {
        // Substituting the identity matrix should leave the polynomial unchanged
        let t = tables();
        let x0 = var_poly(0, 4, &t);
        let x0_sq = multiply(&x0, &x0, 4, &t);

        let id = {
            let mut m = [[C64::new(0.0, 0.0); N_VARS]; N_VARS];
            for i in 0..N_VARS {
                m[i][i] = C64::new(1.0, 0.0);
            }
            m
        };
        let sub = substitute_linear(&x0_sq, &id, 4, 1e-14, &t);

        let pt = [
            C64::new(2.0, 0.0),
            C64::new(1.0, 0.0),
            C64::new(0.5, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let v_orig = evaluate(&x0_sq, &pt, &t);
        let v_sub = evaluate(&sub, &pt, &t);
        assert!((v_orig - v_sub).norm() < 1e-12, "{v_orig} vs {v_sub}");
    }

    #[test]
    fn substitute_linear_permutation() {
        // Swap x0 ↔ x1: p(x0, x1, ...) becomes p(x1, x0, ...)
        let t = tables();
        let x0 = var_poly(0, 4, &t);
        let x0_sq = multiply(&x0, &x0, 4, &t); // x0^2

        let mut perm = [[C64::new(0.0, 0.0); N_VARS]; N_VARS];
        for i in 0..N_VARS {
            perm[i][i] = C64::new(1.0, 0.0);
        }
        perm[0][0] = C64::new(0.0, 0.0);
        perm[0][1] = C64::new(1.0, 0.0); // x_old_0 = x_new_1
        perm[1][0] = C64::new(1.0, 0.0); // x_old_1 = x_new_0
        perm[1][1] = C64::new(0.0, 0.0);

        let sub = substitute_linear(&x0_sq, &perm, 4, 1e-14, &t);
        // Result should be x1^2
        let pt = [
            C64::new(3.0, 0.0),
            C64::new(5.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let v_sub = evaluate(&sub, &pt, &t); // should be 5^2 = 25
        assert!(
            (v_sub - C64::new(25.0, 0.0)).norm() < 1e-10,
            "expected 25, got {v_sub}"
        );
    }

    #[test]
    fn substitute_affine_shift() {
        // p(x0) = x0, substitute x0 = x0 + 3  =>  p becomes x0 + 3
        let t = tables();
        let x0 = var_poly(0, 4, &t); // polynomial: x0

        let id = {
            let mut m = [[C64::new(0.0, 0.0); N_VARS]; N_VARS];
            for i in 0..N_VARS {
                m[i][i] = C64::new(1.0, 0.0);
            }
            m
        };
        let mut shifts = [C64::new(0.0, 0.0); N_VARS];
        shifts[0] = C64::new(3.0, 0.0);

        let sub = substitute_affine(&x0, &id, &shifts, 4, 1e-14, &t);
        // evaluate at (1, 0, 0, 0, 0, 0): original x0=1, substituted should give 1+3=4
        let pt = [
            C64::new(1.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let v = evaluate(&sub, &pt, &t);
        assert!(
            (v - C64::new(4.0, 0.0)).norm() < 1e-12,
            "expected 4, got {v}"
        );
    }
}
