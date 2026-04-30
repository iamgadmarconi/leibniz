/// Full normal-form reduction via Lie series.
///
/// Uses `shared::select_and_accumulate_terms` for term selection, with the
/// full-DOF resonance predicate: a term is resonant when |<k_diff, eta>|
/// is below `COEFF_ZERO_TOL`.
///
/// The key difference from center.rs is term selection: here, non-resonant
/// terms are detected via the full frequency vector omega rather than
/// the simple k[0]==k[3] test.
use super::{
    lie::{apply_poly_transform, solve_homological_equation},
    point::LibrationPoint,
    shared::select_and_accumulate_terms,
};
use crate::math::polynomial::{
    algebra::C64,
    base::IndexTables,
    ops::{self, Poly},
};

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
///
/// Delegates to `shared::select_and_accumulate_terms` with a frequency-based
/// resonance predicate.
pub fn select_nonresonant_terms(
    poly: &Poly,
    n: usize,
    eta: &[C64; 3],
    resonance_tol: f64,
    tables: &IndexTables,
) -> Poly {
    select_and_accumulate_terms(
        poly,
        n,
        |_c, k| {
            let resonance_value = C64::new((k[3] as f64) - (k[0] as f64), 0.0) * eta[0]
                + C64::new((k[4] as f64) - (k[1] as f64), 0.0) * eta[1]
                + C64::new((k[5] as f64) - (k[2] as f64), 0.0) * eta[2];
            // Non-resonant: keep for elimination
            resonance_value.norm() >= resonance_tol
        },
        tables,
    )
}

// ---------------------------------------------------------------------------
// Full normal-form Lie transform
// ---------------------------------------------------------------------------

/// Full normal-form reduction: eliminate non-resonant terms degree by degree
/// from degree 3 up to `degree` using the complete frequency vector.
///
/// `tol` controls coefficient cleaning (default `SMALL_DIVISOR_TOL`).
/// `resonance_tol` controls resonance detection (default `COEFF_ZERO_TOL`).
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

    let eta = [C64::new(lam, 0.0), C64::new(0.0, om1), C64::new(0.0, om2)];

    // Clone needed: poly_init is borrowed and poly_trans is mutated in the loop.
    let mut poly_trans: Poly = poly_init.to_vec();
    let mut poly_g_total = ops::zero_list(degree, tables);
    let mut poly_elim_total = ops::zero_list(degree, tables);

    for n in 3..=degree {
        if n >= poly_trans.len() {
            break;
        }

        if poly_trans[n].iter().all(|c| c.norm() == 0.0) {
            continue;
        }

        let p_elim = select_nonresonant_terms(&poly_trans, n, &eta, resonance_tol, tables);
        if p_elim[n].iter().all(|c| c.norm() == 0.0) {
            continue;
        }

        if n < poly_elim_total.len() && poly_elim_total[n].len() == p_elim[n].len() {
            poly_elim_total[n] = p_elim[n].clone();
        }

        let mut p_g_n = solve_homological_equation(&p_elim[n], n, &eta, tables);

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
    use crate::{
        dynamics::hamiltonian::COEFF_ZERO_TOL,
        math::polynomial::{base::IndexTables, ops},
    };

    #[test]
    fn nonresonant_selection_zeroes_resonant() {
        let tables = IndexTables::new(4);
        let eta = [C64::new(1.0, 0.0), C64::new(0.0, 1.0), C64::new(0.0, 1.0)];
        let n = 4;

        // k = [2,0,0,2,0,0]: k3-k0=0, k4-k1=0, k5-k2=0
        // -> resonance_value = 0 -> resonant -> should be zeroed in elim set
        let mut poly = ops::zero_list(4, &tables);
        let k_res = [2, 0, 0, 2, 0, 0];
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k_res, n, &tables) {
            poly[n][idx] = C64::new(3.0, 0.0);
        }

        let elim = select_nonresonant_terms(&poly, n, &eta, COEFF_ZERO_TOL, &tables);
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k_res, n, &tables) {
            assert!(
                elim[n][idx].norm() < COEFF_ZERO_TOL,
                "resonant term should be zeroed"
            );
        }
    }

    #[test]
    fn nonresonant_selection_keeps_nonresonant() {
        let tables = IndexTables::new(4);
        let eta = [C64::new(1.0, 0.0), C64::new(0.0, 1.0), C64::new(0.0, 1.0)];
        let n = 4;

        // k = [3,0,0,1,0,0]: k3-k0 = -2
        // -> resonance_value = -2 * lam = -2 (real, nonzero) -> nonresonant -> kept
        let mut poly = ops::zero_list(4, &tables);
        let k_nonres = [3, 0, 0, 1, 0, 0];
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k_nonres, n, &tables) {
            poly[n][idx] = C64::new(7.0, 0.0);
        }

        let elim = select_nonresonant_terms(&poly, n, &eta, COEFF_ZERO_TOL, &tables);
        if let Some(idx) = crate::math::polynomial::base::encode_multiindex(&k_nonres, n, &tables) {
            assert!(
                (elim[n][idx] - C64::new(7.0, 0.0)).norm() < COEFF_ZERO_TOL,
                "non-resonant term should be kept"
            );
        }
    }
}
