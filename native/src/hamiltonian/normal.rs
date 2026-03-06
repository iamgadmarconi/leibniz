/// Full normal-form reduction via Lie series.
///
/// Ports `hiten.algorithms.hamiltonian.normal._lie`:
///  - `_select_nonresonant_terms`  →  `select_nonresonant_terms`
///  - `_lie_transform`             →  `lie_transform_normal`
///
/// The key difference from center.rs is term selection: here, non-resonant
/// terms are detected via the full frequency vector omega rather than
/// the simple k[0]==k[3] test.

use crate::polynomial::algebra::C64;
use crate::polynomial::base::{decode_multiindex, IndexTables};
use crate::polynomial::ops::{self, Poly};

use super::lie::{apply_poly_transform, solve_homological_equation};
use super::point::LibrationPoint;

// ---------------------------------------------------------------------------
// Term selection
// ---------------------------------------------------------------------------

/// Select non-resonant terms at degree `n` for full normal-form elimination.
///
/// A term is resonant (kept) when |<k_diff, eta>| < `resonance_tol`, where
///   k_diff = (k3 - k0, k4 - k1, k5 - k2)
/// and eta = (lambda, i*omega_1, i*omega_2) is the complex frequency vector.
///
/// Non-resonant terms (those *not* satisfying the resonance condition)
/// are returned; they will be eliminated by the generating function.
pub fn select_nonresonant_terms(
    p_n: &[C64],
    n: usize,
    eta: &[C64; 3],
    resonance_tol: f64,
    tables: &IndexTables,
) -> Vec<C64> {
    let mut elim = p_n.to_vec();
    for (i, c) in elim.iter_mut().enumerate() {
        if c.norm() == 0.0 {
            continue;
        }
        let k = decode_multiindex(tables.clmo[n][i], n);
        let resonance_value = C64::new((k[3] as f64) - (k[0] as f64), 0.0) * eta[0]
            + C64::new((k[4] as f64) - (k[1] as f64), 0.0) * eta[1]
            + C64::new((k[5] as f64) - (k[2] as f64), 0.0) * eta[2];

        if resonance_value.norm() < resonance_tol {
            // Resonant term — do NOT eliminate
            *c = C64::new(0.0, 0.0);
        }
    }
    elim
}

// ---------------------------------------------------------------------------
// Full normal-form Lie transform
// ---------------------------------------------------------------------------

/// Full normal-form reduction: eliminate non-resonant terms degree by degree
/// from degree 3 up to `degree` using the complete frequency vector.
///
/// `tol` controls coefficient cleaning (default ~1e-30).
/// `resonance_tol` controls resonance detection (default ~1e-14).
///
/// Returns (normalized_H, generating_function_G, eliminated_terms).
pub fn lie_transform_normal(
    point: &LibrationPoint,
    poly_init: &Poly,
    degree: usize,
    tol: f64,
    resonance_tol: f64,
    tables: &IndexTables,
) -> (Poly, Poly, Poly) {
    let (lam, om1, om2) = point.linear_modes();

    let eta = [
        C64::new(lam, 0.0),
        C64::new(0.0, om1),
        C64::new(0.0, om2),
    ];

    let mut poly_trans: Poly = poly_init.iter().map(|r| r.clone()).collect();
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

        let p_elim = select_nonresonant_terms(p_n, n, &eta, resonance_tol, tables);
        if p_elim.iter().all(|c| c.norm() == 0.0) {
            continue;
        }

        if n < poly_elim_total.len() && poly_elim_total[n].len() == p_elim.len() {
            poly_elim_total[n] = p_elim.clone();
        }

        let mut p_g_n = solve_homological_equation(&p_elim, n, &eta, tables);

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
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polynomial::base::IndexTables;

    #[test]
    fn nonresonant_selection_zeroes_resonant() {
        let tables = IndexTables::new(4);
        // eta = (lam, i*om1, i*om2) with all frequencies = 1
        let eta = [
            C64::new(1.0, 0.0),
            C64::new(0.0, 1.0),
            C64::new(0.0, 1.0),
        ];
        let n = 4;

        // k = [2,0,0,2,0,0]: k3-k0=0, k4-k1=0, k5-k2=0
        // -> resonance_value = 0 -> resonant -> should be zeroed in elim set
        let mut p = vec![C64::new(0.0, 0.0); tables.monomial_count(n)];
        let k_res = [2, 0, 0, 2, 0, 0];
        if let Some(idx) = crate::polynomial::base::encode_multiindex(&k_res, n, &tables) {
            p[idx] = C64::new(3.0, 0.0);
        }

        let elim = select_nonresonant_terms(&p, n, &eta, 1e-10, &tables);
        if let Some(idx) = crate::polynomial::base::encode_multiindex(&k_res, n, &tables) {
            assert!(elim[idx].norm() < 1e-14, "resonant term should be zeroed");
        }
    }

    #[test]
    fn nonresonant_selection_keeps_nonresonant() {
        let tables = IndexTables::new(4);
        let eta = [
            C64::new(1.0, 0.0),
            C64::new(0.0, 1.0),
            C64::new(0.0, 1.0),
        ];
        let n = 4;

        // k = [3,0,0,1,0,0]: k3-k0 = -2
        // -> resonance_value = -2 * lam = -2 (real, nonzero) -> nonresonant -> kept
        let mut p = vec![C64::new(0.0, 0.0); tables.monomial_count(n)];
        let k_nonres = [3, 0, 0, 1, 0, 0];
        if let Some(idx) = crate::polynomial::base::encode_multiindex(&k_nonres, n, &tables) {
            p[idx] = C64::new(7.0, 0.0);
        }

        let elim = select_nonresonant_terms(&p, n, &eta, 1e-10, &tables);
        if let Some(idx) = crate::polynomial::base::encode_multiindex(&k_nonres, n, &tables) {
            assert!(
                (elim[idx] - C64::new(7.0, 0.0)).norm() < 1e-14,
                "non-resonant term should be kept"
            );
        }
    }
}
