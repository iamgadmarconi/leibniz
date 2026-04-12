use super::{
    lie::{apply_poly_transform, solve_homological_equation},
    point::LibrationPoint,
};
/// Center-manifold Lie normalization for polynomial Hamiltonians.
///
/// Ports `hiten.algorithms.hamiltonian.center._lie`:
///  - `_select_terms_for_elimination`  →  `select_terms_for_elimination`
///  - `_get_homogeneous_terms`         →  `get_homogeneous_terms`
///  - `_lie_transform`                 →  `lie_transform_center`
///  - `_apply_coord_transform`         →  `apply_coord_transform`
///  - `_lie_expansion`                 →  `lie_expansion`
///  - `_evaluate_transform`            →  `evaluate_transform`
///  - `_zero_q1p1`                     →  `zero_q1p1`
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::{
    base::{IndexTables, N_VARS, decode_multiindex, make_poly},
    ops::{self, Poly},
};

// ---------------------------------------------------------------------------
// Term selection
// ---------------------------------------------------------------------------

/// Identify non-resonant terms at degree `n` for center-manifold normalization.
///
/// A term is resonant (kept) if k[0] == k[3]; non-resonant terms have
/// k[0] != k[3] and can be eliminated via Lie transforms.
pub fn select_terms_for_elimination(p_n: &[C64], n: usize, tables: &IndexTables) -> Vec<C64> {
    let mut elim = p_n.to_vec();
    for (i, c) in elim.iter_mut().enumerate() {
        if c.norm() == 0.0 {
            continue;
        }
        let k = decode_multiindex(tables.clmo[n][i], n);
        if k[0] == k[3] {
            *c = C64::new(0.0, 0.0);
        }
    }
    elim
}

/// Extract the degree-`n` homogeneous part from a polynomial.
pub fn get_homogeneous_terms(poly: &Poly, n: usize, tables: &IndexTables) -> Vec<C64> {
    if n < poly.len() {
        poly[n].clone()
    } else {
        make_poly(n, tables)
    }
}

// ---------------------------------------------------------------------------
// Center-manifold Lie transform
// ---------------------------------------------------------------------------

/// Partial normal-form reduction: eliminate non-resonant terms (k[0] != k[3])
/// degree by degree from degree 3 up to `degree`.
///
/// Returns (normalized_H, generating_function_G, eliminated_terms).
pub fn lie_transform_center(
    point: &LibrationPoint,
    poly_init: &Poly,
    degree: usize,
    tol: f64,
    tables: &IndexTables,
) -> (Poly, Poly, Poly) {
    let (lam, om1, om2) = point.linear_modes();
    let eta = [C64::new(lam, 0.0), C64::new(0.0, om1), C64::new(0.0, om2)];

    // Clone needed: poly_init is borrowed and poly_trans is mutated in the loop.
    let mut poly_trans: Poly = poly_init.to_vec();
    let mut poly_g_total = ops::zero_list(degree, tables);
    let mut poly_elim_total = ops::zero_list(degree, tables);

    for n in 3..=degree {
        if n >= poly_trans.len() {
            break;
        }

        let p_n = &poly_trans[n];
        if p_n.iter().all(|c| c.norm() == 0.0) {
            continue;
        }

        let p_elim = select_terms_for_elimination(p_n, n, tables);
        if p_elim.iter().all(|c| c.norm() == 0.0) {
            continue;
        }

        if n < poly_elim_total.len() && poly_elim_total[n].len() == p_elim.len() {
            poly_elim_total[n] = p_elim.clone();
        }

        let mut p_g_n = solve_homological_equation(&p_elim, n, &eta, tables);

        // Clean generating function
        for c in p_g_n.iter_mut() {
            if c.norm() <= tol {
                *c = C64::new(0.0, 0.0);
            }
        }

        poly_trans = apply_poly_transform(&poly_trans, &p_g_n, n, degree, tol, tables);

        if n < poly_g_total.len() && poly_g_total[n].len() == p_g_n.len() {
            for i in 0..p_g_n.len() {
                poly_g_total[n][i] += p_g_n[i];
            }
        }
    }

    poly_g_total = ops::clean(&poly_g_total, tol);
    poly_elim_total = ops::clean(&poly_elim_total, tol);
    (poly_trans, poly_g_total, poly_elim_total)
}

// ---------------------------------------------------------------------------
// Coordinate transformation via Lie expansion
// ---------------------------------------------------------------------------

/// Apply exp(L_G) to a single coordinate polynomial X.
///
/// X' = X + {X,G} + (1/2!){{X,G},G} + ...
pub fn apply_coord_transform(
    poly_x: &Poly,
    poly_g: &Poly,
    n_max: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    let mut result: Poly = Vec::with_capacity(n_max + 1);
    for i in 0..=n_max {
        if i < poly_x.len() {
            result.push(poly_x[i].clone());
        } else {
            result.push(make_poly(i, tables));
        }
    }

    // Infer effective degree of G
    let deg_g = ops::degree(poly_g).unwrap_or(0);
    let k_max = if deg_g > 2 {
        ((n_max as isize - 1) / (deg_g as isize - 2)).max(1) as usize + 1
    } else {
        1
    };

    // Clone needed: poly_x is borrowed and bracket is reassigned each iteration.
    let mut bracket: Poly = poly_x.to_vec();

    for k in 1..=k_max {
        bracket = ops::poisson_bracket(&bracket, poly_g, n_max, tables);
        bracket = ops::clean(&bracket, tol);

        let all_zero = bracket
            .iter()
            .all(|row| row.iter().all(|c| c.norm() == 0.0));
        if all_zero {
            break;
        }

        let coeff = C64::new(1.0 / super::factorial(k), 0.0);
        for d in 0..bracket.len().min(result.len()) {
            for i in 0..bracket[d].len().min(result[d].len()) {
                result[d][i] += coeff * bracket[d][i];
            }
        }
    }

    ops::clean(&result, tol)
}

/// Compute the 6 coordinate-expansion polynomials via iterated Lie transforms.
///
/// Each expansion starts as the identity for one variable and is transformed
/// by applying the generating functions in sequence.
///
/// `inverse = true`: apply generators in descending order with sign = -1
///   (inverse transformation, from original to normalized coordinates).
/// `inverse = false`: ascending order, sign = +1 (forward).
///
/// If `restrict = true`, the result is restricted to the center manifold
/// via [`zero_q1p1`].
pub fn lie_expansion(
    poly_g_total: &Poly,
    degree: usize,
    inverse: bool,
    restrict: bool,
    tol: f64,
    tables: &IndexTables,
) -> Vec<Poly> {
    // Start with identity: coord_i = x_i
    let mut coords: Vec<Poly> = Vec::with_capacity(N_VARS);
    for i in 0..N_VARS {
        let mut p = ops::zero_list(degree, tables);
        if degree >= 1 {
            let mut linear = vec![C64::new(0.0, 0.0); N_VARS];
            linear[i] = C64::new(1.0, 0.0);
            p[1] = linear;
        }
        coords.push(p);
    }

    let (start, stop, step, sign): (isize, isize, isize, f64) = if inverse {
        (degree as isize, 2, -1, -1.0)
    } else {
        (3, degree as isize + 1, 1, 1.0)
    };

    let mut n = start;
    while (step > 0 && n < stop) || (step < 0 && n > stop) {
        let nu = n as usize;
        if nu < poly_g_total.len() && poly_g_total[nu].iter().any(|c| c.norm() > 0.0) {
            let mut poly_g = ops::zero_list(degree, tables);
            poly_g[nu] = poly_g_total[nu]
                .iter()
                .map(|&c| C64::new(sign, 0.0) * c)
                .collect();

            let mut new_coords = Vec::with_capacity(N_VARS);
            for coord in &coords {
                let transformed = apply_coord_transform(coord, &poly_g, degree, tol, tables);
                new_coords.push(transformed);
            }
            coords = new_coords;
        }
        n += step;
    }

    if restrict {
        zero_q1p1(&mut coords, tol, tables);
    }

    coords
}

/// Evaluate 6 polynomial coordinate expansions at a center-manifold point.
pub fn evaluate_transform(
    expansions: &[Poly],
    coords: &[C64; N_VARS],
    tables: &IndexTables,
) -> [C64; N_VARS] {
    let mut result = [C64::new(0.0, 0.0); N_VARS];
    for (i, expansion) in expansions.iter().enumerate().take(N_VARS) {
        result[i] = ops::evaluate(expansion, coords, tables);
    }
    result
}

// ---------------------------------------------------------------------------
// Center-manifold restriction
// ---------------------------------------------------------------------------

/// Zero all terms in the expansions that depend on q1 (index 0) or p1 (index 3).
pub fn zero_q1p1(expansions: &mut Vec<Poly>, tol: f64, tables: &IndexTables) {
    for expansion in expansions.iter_mut() {
        for (deg, coeffs) in expansion.iter_mut().enumerate() {
            if coeffs.is_empty() || deg > tables.max_deg {
                continue;
            }
            for (pos, c) in coeffs.iter_mut().enumerate() {
                if c.norm() <= tol {
                    *c = C64::new(0.0, 0.0);
                    continue;
                }
                if pos < tables.clmo[deg].len() {
                    let k = decode_multiindex(tables.clmo[deg][pos], deg);
                    if k[0] != 0 || k[3] != 0 {
                        *c = C64::new(0.0, 0.0);
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::polynomial::{base::IndexTables, ops};

    #[test]
    fn select_terms_keeps_resonant() {
        let tables = IndexTables::new(4);
        // Build a degree-3 poly with a single term where k[0] == k[3] == 1
        // That term should NOT appear in the elimination set
        let mut p = vec![C64::new(0.0, 0.0); tables.monomial_count(3)];
        // Find the index for multi-index [1,1,0,1,0,0] (k0=1, k3=1 -> resonant)
        let k = [1, 1, 0, 1, 0, 0];
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k, 3, &tables) {
            p[idx] = C64::new(5.0, 0.0);
        }

        let elim = select_terms_for_elimination(&p, 3, &tables);
        // The resonant term should be zeroed in elimination set
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k, 3, &tables) {
            assert!(elim[idx].norm() < 1e-14);
        }
    }

    #[test]
    fn zero_q1p1_eliminates_hyperbolic() {
        let tables = IndexTables::new(4);
        let mut expansions = vec![ops::zero_list(4, &tables)];
        // Set a term with k[0] = 1 (q1 dependence)
        let k = [1, 1, 0, 0, 0, 0]; // k[0] = 1 -> should be zeroed
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k, 2, &tables) {
            expansions[0][2][idx] = C64::new(1.0, 0.0);
        }
        // Set a term with k[0] = 0, k[3] = 0 -> should survive
        let k2 = [0, 1, 1, 0, 0, 0];
        if let Some(idx2) = crate::math::polynomial::base::encode_multiindex(&k2, 2, &tables) {
            expansions[0][2][idx2] = C64::new(2.0, 0.0);
        }

        zero_q1p1(&mut expansions, 1e-30, &tables);

        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k, 2, &tables) {
            assert!(expansions[0][2][idx].norm() < 1e-14);
        }
        if let Some(idx2) = crate::math::polynomial::base::encode_multiindex(&k2, 2, &tables) {
            assert!((expansions[0][2][idx2] - C64::new(2.0, 0.0)).norm() < 1e-14);
        }
    }
}
