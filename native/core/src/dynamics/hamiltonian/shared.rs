/// Shared term-selection logic for Lie-series normalization.
///
/// Both center-manifold and full normal-form reductions need to
/// iterate polynomial coefficients, decode multi-indices, and partition
/// terms into "resonant" (kept) and "non-resonant" (eliminated) sets.
/// This module extracts that common loop into a single function
/// parameterized by a caller-supplied predicate.
use super::lie::{apply_poly_transform, solve_homological_equation};
use crate::math::polynomial::{
    algebra::C64,
    base::{IndexTables, decode_multiindex},
    ops::{self, Poly},
};

/// Select terms from degree-`degree` homogeneous part of `hamiltonian`
/// that satisfy `predicate`, accumulating them into a new polynomial.
///
/// The predicate receives `(coefficient, decoded_multi_index)` and returns
/// `true` for terms that should be *kept* in the output (i.e., terms to
/// be eliminated by the generating function). Resonant terms that the
/// caller wants to preserve should return `false`.
pub(super) fn select_and_accumulate_terms(
    hamiltonian: &Poly,
    degree: usize,
    predicate: impl Fn(&C64, &[usize]) -> bool,
    tables: &IndexTables,
) -> Poly {
    let p_n = if degree < hamiltonian.len() {
        &hamiltonian[degree]
    } else {
        return ops::zero_list(degree, tables);
    };

    let mut result = p_n.to_vec();
    for (i, c) in result.iter_mut().enumerate() {
        if c.norm() == 0.0 {
            continue;
        }
        let k = decode_multiindex(tables.clmo[degree][i], degree);
        if !predicate(c, &k) {
            *c = C64::new(0.0, 0.0);
        }
    }
    let mut selected = ops::zero_list(degree, tables);
    if degree < selected.len() && selected[degree].len() == result.len() {
        selected[degree] = result;
    }
    selected
}

/// Run the common degree-by-degree Lie normalization algorithm.
///
/// `select_eliminated_terms` is the domain policy: center and full normal
/// forms supply different resonance strategies while sharing iteration,
/// cleanup, transformation, and accumulation mechanics.
pub(super) fn run_lie_normalization(
    poly_init: &Poly,
    degree: usize,
    tolerance: f64,
    frequencies: &[C64; 3],
    tables: &IndexTables,
    select_eliminated_terms: impl Fn(&Poly, usize) -> Poly,
) -> (Poly, Poly, Poly) {
    let mut transformed = poly_init.to_vec();
    let mut generating_total = ops::zero_list(degree, tables);
    let mut eliminated_total = ops::zero_list(degree, tables);

    for current_degree in 3..=degree {
        if current_degree >= transformed.len() {
            break;
        }
        if transformed[current_degree]
            .iter()
            .all(|coefficient| coefficient.norm() == 0.0)
        {
            continue;
        }

        let eliminated = select_eliminated_terms(&transformed, current_degree);
        if eliminated[current_degree]
            .iter()
            .all(|coefficient| coefficient.norm() == 0.0)
        {
            continue;
        }
        if current_degree < eliminated_total.len()
            && eliminated_total[current_degree].len() == eliminated[current_degree].len()
        {
            eliminated_total[current_degree] = eliminated[current_degree].clone();
        }

        let mut generator = solve_homological_equation(
            &eliminated[current_degree],
            current_degree,
            frequencies,
            tables,
        );
        for coefficient in &mut generator {
            if coefficient.norm() <= tolerance {
                *coefficient = C64::new(0.0, 0.0);
            }
        }

        transformed = apply_poly_transform(
            &transformed,
            &generator,
            current_degree,
            degree,
            tolerance,
            tables,
        );
        if current_degree < generating_total.len()
            && generating_total[current_degree].len() == generator.len()
        {
            for (total, contribution) in generating_total[current_degree].iter_mut().zip(generator)
            {
                *total += contribution;
            }
        }
    }

    (
        transformed,
        ops::clean(&generating_total, tolerance),
        ops::clean(&eliminated_total, tolerance),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::hamiltonian::COEFF_ZERO_TOL,
        math::polynomial::{
            base::{IndexTables, encode_multiindex},
            ops,
        },
    };

    #[test]
    fn select_keeps_matching_terms() {
        let tables = IndexTables::new(4);
        let mut poly = ops::zero_list(4, &tables);
        // Place a coefficient at degree 3 with multi-index [2,1,0,0,0,0]
        let k = [2, 1, 0, 0, 0, 0];
        if let Some(idx) = encode_multiindex(&k, 3, &tables) {
            poly[3][idx] = C64::new(5.0, 0.0);
        }

        // Predicate: keep terms where k[0] != k[3] (non-resonant for center)
        let result = select_and_accumulate_terms(&poly, 3, |_c, k| k[0] != k[3], &tables);

        if let Some(idx) = encode_multiindex(&k, 3, &tables) {
            // k[0]=2, k[3]=0 -> k[0] != k[3] -> predicate true -> kept
            assert!((result[3][idx] - C64::new(5.0, 0.0)).norm() < COEFF_ZERO_TOL);
        }
    }

    #[test]
    fn select_zeroes_non_matching_terms() {
        let tables = IndexTables::new(4);
        let mut poly = ops::zero_list(4, &tables);
        // Place a coefficient at degree 3 with multi-index [1,1,0,1,0,0] (k[0]==k[3])
        let k = [1, 1, 0, 1, 0, 0];
        if let Some(idx) = encode_multiindex(&k, 3, &tables) {
            poly[3][idx] = C64::new(5.0, 0.0);
        }

        // Predicate: keep terms where k[0] != k[3]
        let result = select_and_accumulate_terms(&poly, 3, |_c, k| k[0] != k[3], &tables);

        if let Some(idx) = encode_multiindex(&k, 3, &tables) {
            // k[0]=1, k[3]=1 -> k[0] == k[3] -> predicate false -> zeroed
            assert!(result[3][idx].norm() < COEFF_ZERO_TOL);
        }
    }
}
