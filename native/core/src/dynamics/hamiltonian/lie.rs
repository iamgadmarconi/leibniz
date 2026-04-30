/// Core Lie series operations for polynomial normal-form computations.
///
/// Ports `hiten.algorithms.hamiltonian.lie`:
///  - `_solve_homological_equation`  →  `solve_homological_equation`
///  - `_apply_poly_transform`        →  `apply_poly_transform`
use super::SMALL_DIVISOR_TOL;
use crate::math::polynomial::{
    algebra::C64,
    base::{IndexTables, decode_multiindex, make_poly},
    ops::{self, Poly},
};

// ---------------------------------------------------------------------------
// Homological equation
// ---------------------------------------------------------------------------

/// Solve the homological equation for generating-function coefficients.
///
/// For each nonzero coefficient c_i in `p_elim` at degree `n`, the
/// generating-function coefficient is
///   g_i = -c_i / denom
/// where
///   denom = (k3 - k0)*eta[0] + (k4 - k1)*eta[1] + (k5 - k2)*eta[2]
///
/// Small-divisor terms (|denom| < SMALL_DIVISOR_TOL) are skipped.
pub fn solve_homological_equation(
    p_elim: &[C64],
    n: usize,
    eta: &[C64; 3],
    tables: &IndexTables,
) -> Vec<C64> {
    let mut g = vec![C64::new(0.0, 0.0); p_elim.len()];
    for (i, &c) in p_elim.iter().enumerate() {
        if c == C64::new(0.0, 0.0) {
            continue;
        }
        let k = decode_multiindex(tables.clmo[n][i], n);
        let denom = C64::new((k[3] as f64) - (k[0] as f64), 0.0) * eta[0]
            + C64::new((k[4] as f64) - (k[1] as f64), 0.0) * eta[1]
            + C64::new((k[5] as f64) - (k[2] as f64), 0.0) * eta[2];

        if denom.norm() < SMALL_DIVISOR_TOL {
            continue;
        }
        g[i] = -c / denom;
    }
    g
}

// ---------------------------------------------------------------------------
// Lie series transform
// ---------------------------------------------------------------------------

/// Apply exp(L_G) to a polynomial Hamiltonian via iterated Poisson brackets.
///
/// H' = H + {H, G} + (1/2!){{H,G},G} + ...
///
/// The generating function G is a single homogeneous part at degree `deg_g`,
/// with coefficients `p_g_n`.  The series is truncated so that no term
/// exceeds `n_max`.
pub fn apply_poly_transform(
    poly_h: &Poly,
    p_g_n: &[C64],
    deg_g: usize,
    n_max: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    let one = C64::new(1.0, 0.0);

    // Result: copy of H, extended to n_max
    let mut result: Poly = Vec::with_capacity(n_max + 1);
    for i in 0..=n_max {
        if i < poly_h.len() {
            result.push(poly_h[i].clone());
        } else {
            result.push(make_poly(i, tables));
        }
    }

    // Build complete generator polynomial from single degree
    let mut poly_g = ops::zero_list(n_max, tables);
    if deg_g < poly_g.len() && p_g_n.len() == poly_g[deg_g].len() {
        poly_g[deg_g] = p_g_n.to_vec();
    }

    // Number of Lie series terms
    let k_max = if deg_g > 2 {
        ((n_max as isize - deg_g as isize) / (deg_g as isize - 2)).max(1) as usize + 1
    } else {
        1
    };

    // Iterated Poisson brackets
    // Clone needed: poly_h is borrowed and bracket is reassigned each iteration.
    let mut bracket: Poly = poly_h.to_vec();

    for k in 1..=k_max {
        bracket = ops::poisson_bracket(&bracket, &poly_g, n_max, tables);
        bracket = ops::clean(&bracket, tol);

        // Check if bracket is all zero — early exit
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

    let _ = one;
    ops::clean(&result, tol)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::hamiltonian::SMALL_DIVISOR_TOL,
        math::polynomial::{
            base::{IndexTables, encode_multiindex},
            ops,
        },
    };

    #[test]
    fn homological_skips_small_divisor() {
        let tables = IndexTables::new(4);
        // All-zero eta means all denominators are zero -> g should be all zero
        let eta = [C64::new(0.0, 0.0); 3];
        let p = vec![C64::new(1.0, 0.0); tables.monomial_count(3)];
        let g = solve_homological_equation(&p, 3, &eta, &tables);
        assert!(g.iter().all(|c| c.norm() == 0.0));
    }

    #[test]
    fn homological_uses_small_divisor_threshold() {
        let tables = IndexTables::new(1);
        let idx = encode_multiindex(&[0, 0, 0, 1, 0, 0], 1, &tables).unwrap();
        let mut p = vec![C64::new(0.0, 0.0); tables.monomial_count(1)];
        p[idx] = C64::new(1.0, 0.0);

        let skipped = solve_homological_equation(
            &p,
            1,
            &[
                C64::new(SMALL_DIVISOR_TOL / 2.0, 0.0),
                C64::new(0.0, 0.0),
                C64::new(0.0, 0.0),
            ],
            &tables,
        );
        assert!(skipped[idx].norm() == 0.0);

        let kept = solve_homological_equation(
            &p,
            1,
            &[
                C64::new(SMALL_DIVISOR_TOL * 2.0, 0.0),
                C64::new(0.0, 0.0),
                C64::new(0.0, 0.0),
            ],
            &tables,
        );
        assert!(kept[idx].norm() > 0.0);
    }

    #[test]
    fn apply_transform_preserves_degree_structure() {
        let tables = IndexTables::new(4);
        let h = ops::zero_list(4, &tables);
        let g_coeffs = vec![C64::new(0.0, 0.0); tables.monomial_count(3)];
        let result = apply_poly_transform(&h, &g_coeffs, 3, 4, SMALL_DIVISOR_TOL, &tables);
        assert_eq!(result.len(), 5); // degrees 0..=4
    }
}
