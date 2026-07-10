/// Multi-index tables and encoding/decoding for 6-variable polynomial systems.
///
/// Ports `hiten.algorithms.polynomial.base` exactly:
///   - `IndexTables` replaces the Python globals `_PSI_GLOBAL`, `_CLMO_GLOBAL`,
///     `_ENCODE_DICT_GLOBAL`.
///   - The packing scheme stores k1..k5 in 6-bit fields; k0 is implicit.
///   - All coefficient arrays use `Complex<f64>` to match Python's complex128.
use std::collections::HashMap;

use num_complex::Complex;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub const N_VARS: usize = 6;

// ---------------------------------------------------------------------------
// Combinatorics helpers
// ---------------------------------------------------------------------------

/// Binomial coefficient C(n, k). Returns 0 for invalid inputs.
/// Matches Python's `_combinations`.
fn combinations(n: usize, k: usize) -> i64 {
    if k > n {
        return 0;
    }
    let k = k.min(n - k);
    let mut res: i64 = 1;
    for i in 0..k {
        res = res * (n - i) as i64 / (i + 1) as i64;
    }
    res
}

// ---------------------------------------------------------------------------
// IndexTables
// ---------------------------------------------------------------------------

/// Pre-computed lookup tables for multi-index encoding and decoding.
///
/// Equivalent to calling Python's `_init_index_tables(max_deg)` and building
/// `_ENCODE_DICT_GLOBAL`.
///
/// # Fields
/// - `psi[n_vars_count][degree]` = number of monomials C(d + n - 1, n - 1).
/// - `clmo[degree]` = packed multi-indices for all monomials of that degree.
/// - `encode[degree]` = inverse map from packed value to position in `clmo[degree]`.
#[derive(Debug)]
pub struct IndexTables {
    /// `psi[i][d]` = C(d + i - 1, i - 1), number of degree-d monomials in i vars.
    pub psi: Vec<Vec<i64>>,
    /// `clmo[d][pos]` = packed representation of the pos-th monomial of degree d.
    pub clmo: Vec<Vec<u32>>,
    /// `encode[d]` maps packed value → position in `clmo[d]`.
    pub encode: Vec<HashMap<u32, usize>>,
    pub max_deg: usize,
}

impl IndexTables {
    /// Validate a caller-supplied degree before allocating combinatorial tables.
    pub fn try_new(max_deg: usize) -> LeibnizResult<Self> {
        if max_deg > super::MAX_POLYNOMIAL_DEGREE {
            return Err(LeibnizError::config(format!(
                "polynomial index-table degree {max_deg} exceeds the supported limit of {}",
                super::MAX_POLYNOMIAL_DEGREE
            )));
        }
        let total_terms = (0..=max_deg).try_fold(0_usize, |total, degree| {
            let count =
                usize::try_from(combinations(degree + N_VARS - 1, N_VARS - 1)).map_err(|_| {
                    LeibnizError::config("polynomial index-table monomial count does not fit usize")
                })?;
            total.checked_add(count).ok_or_else(|| {
                LeibnizError::config("polynomial index-table monomial-count arithmetic overflow")
            })
        })?;
        if total_terms > super::MAX_POLYNOMIAL_LAYOUT_TERMS {
            return Err(LeibnizError::config(format!(
                "polynomial index table has {total_terms} terms, exceeding the supported limit of {}",
                super::MAX_POLYNOMIAL_LAYOUT_TERMS
            )));
        }
        Ok(Self::build(max_deg))
    }

    /// Build tables for degrees 0 through `max_deg`.
    ///
    /// Matches `_init_index_tables(degree)` exactly, including the nested-loop
    /// enumeration order (k0 descending, then k1 descending, …).
    pub(crate) fn new(max_deg: usize) -> Self {
        Self::try_new(max_deg).expect("internal polynomial degree must satisfy index-table limits")
    }

    fn build(max_deg: usize) -> Self {
        // --- psi table ---
        // psi[i][d] = C(d + i - 1, i - 1)
        let mut psi = vec![vec![0i64; max_deg + 1]; N_VARS + 1];
        for i in 1..=N_VARS {
            for d in 0..=max_deg {
                psi[i][d] = combinations(d + i - 1, i - 1);
            }
        }
        psi[0][0] = 1;

        // --- clmo table ---
        // For each degree d, enumerate all 6-tuples (k0..k5) with k0+..+k5 = d
        // in the same order as Python (k0 outer descending, k5 innermost).
        let mut clmo: Vec<Vec<u32>> = Vec::with_capacity(max_deg + 1);
        for d in 0..=max_deg {
            let count = psi[N_VARS][d] as usize;
            let mut arr = Vec::with_capacity(count);
            let d = d as i32;
            for k0 in (0..=d).rev() {
                for k1 in (0..=(d - k0)).rev() {
                    for k2 in (0..=(d - k0 - k1)).rev() {
                        for k3 in (0..=(d - k0 - k1 - k2)).rev() {
                            for k4 in (0..=(d - k0 - k1 - k2 - k3)).rev() {
                                // k5 is implicit, not stored; it satisfies k0+..+k5 = d
                                let packed = pack_raw(
                                    k1 as u32,
                                    k2 as u32,
                                    k3 as u32,
                                    k4 as u32,
                                    (d - k0 - k1 - k2 - k3 - k4) as u32,
                                );
                                arr.push(packed);
                            }
                        }
                    }
                }
            }
            debug_assert_eq!(arr.len(), count, "degree {d} clmo length mismatch");
            clmo.push(arr);
        }

        // --- encode table (inverse of clmo) ---
        let mut encode: Vec<HashMap<u32, usize>> = Vec::with_capacity(max_deg + 1);
        for arr in &clmo {
            let mut map = HashMap::with_capacity(arr.len());
            for (idx, &packed) in arr.iter().enumerate() {
                map.insert(packed, idx);
            }
            encode.push(map);
        }

        Self {
            psi,
            clmo,
            encode,
            max_deg,
        }
    }

    /// Number of monomials of `degree` in N_VARS variables.
    ///
    /// # Panics
    /// Panics if `degree > self.max_deg`: `psi` is only built for degrees
    /// `0..=max_deg`, so a larger index is out of bounds.
    #[inline]
    pub fn monomial_count(&self, degree: usize) -> usize {
        self.psi[N_VARS][degree] as usize
    }
}

// ---------------------------------------------------------------------------
// Pack / decode / encode helpers
// ---------------------------------------------------------------------------

/// Pack k1..k5 into a single u32 (6 bits each). k0 is not stored.
#[inline]
fn pack_raw(k1: u32, k2: u32, k3: u32, k4: u32, k5: u32) -> u32 {
    (k1 & 0x3F)
        | ((k2 & 0x3F) << 6)
        | ((k3 & 0x3F) << 12)
        | ((k4 & 0x3F) << 18)
        | ((k5 & 0x3F) << 24)
}

/// Pack exponents `k[1..5]` of a multi-index into a u32.
///
/// `k[0]` is the degree minus the others; it is not stored.
/// Matches Python's `_pack_multiindex`.
#[inline]
pub fn pack_multiindex(k: &[usize; N_VARS]) -> u32 {
    pack_raw(
        k[1] as u32,
        k[2] as u32,
        k[3] as u32,
        k[4] as u32,
        k[5] as u32,
    )
}

/// Decode a packed multi-index into the full 6-tuple `[k0, k1, k2, k3, k4, k5]`.
///
/// `k[0] = degree - (k1 + k2 + k3 + k4 + k5)`.
/// Matches Python's `_decode_multiindex`.
#[inline]
pub fn decode_multiindex(packed: u32, degree: usize) -> [usize; N_VARS] {
    let k1 = (packed & 0x3F) as usize;
    let k2 = ((packed >> 6) & 0x3F) as usize;
    let k3 = ((packed >> 12) & 0x3F) as usize;
    let k4 = ((packed >> 18) & 0x3F) as usize;
    let k5 = ((packed >> 24) & 0x3F) as usize;
    let k0 = degree - (k1 + k2 + k3 + k4 + k5);
    [k0, k1, k2, k3, k4, k5]
}

/// Find the position of multi-index `k` for `degree` in `tables`.
///
/// Returns `None` if the degree is out of range or the key is not found.
/// Matches Python's `_encode_multiindex`.
#[inline]
pub fn encode_multiindex(
    k: &[usize; N_VARS],
    degree: usize,
    tables: &IndexTables,
) -> Option<usize> {
    if degree > tables.max_deg {
        return None;
    }
    let packed = pack_multiindex(k);
    tables.encode[degree].get(&packed).copied()
}

// ---------------------------------------------------------------------------
// Polynomial allocation
// ---------------------------------------------------------------------------

/// Allocate a zero complex coefficient array for a single homogeneous degree.
///
/// Size = `psi[N_VARS][degree]`.  Matches Python's `_make_poly`.
///
/// # Panics
/// Panics if `degree > tables.max_deg` (via [`IndexTables::monomial_count`]).
#[inline]
pub fn make_poly(degree: usize, tables: &IndexTables) -> Vec<Complex<f64>> {
    let size = tables.monomial_count(degree);
    vec![Complex::new(0.0, 0.0); size]
}

/// Allocate a zero polynomial (list of homogeneous parts) up to `max_deg`.
///
/// Equivalent to Python's `_polynomial_zero_list`.
pub fn zero_list(max_deg: usize, tables: &IndexTables) -> Vec<Vec<Complex<f64>>> {
    (0..=max_deg).map(|d| make_poly(d, tables)).collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn public_index_table_constructor_rejects_unbounded_degree_before_allocation() {
        assert!(IndexTables::try_new(super::super::MAX_POLYNOMIAL_DEGREE).is_ok());
        assert!(IndexTables::try_new(super::super::MAX_POLYNOMIAL_DEGREE + 1).is_err());
        assert!(IndexTables::try_new(usize::MAX).is_err());
    }

    #[test]
    fn psi_degree0() {
        let t = IndexTables::new(4);
        // Degree 0 in any number of vars = 1 monomial
        for i in 1..=N_VARS {
            assert_eq!(t.psi[i][0], 1, "psi[{i}][0] should be 1");
        }
    }

    #[test]
    fn monomial_counts() {
        let t = IndexTables::new(6);
        // C(d+5, 5) for N_VARS=6
        let expected = [1usize, 6, 21, 56, 126, 252, 462];
        for (d, &exp) in expected.iter().enumerate() {
            assert_eq!(t.monomial_count(d), exp, "monomial_count({d})");
        }
    }

    #[test]
    fn clmo_length_matches_psi() {
        let t = IndexTables::new(5);
        for d in 0..=5 {
            assert_eq!(
                t.clmo[d].len(),
                t.monomial_count(d),
                "clmo len mismatch at degree {d}"
            );
        }
    }

    #[test]
    fn encode_decode_roundtrip() {
        let t = IndexTables::new(4);
        for d in 0..=4 {
            for pos in 0..t.clmo[d].len() {
                let packed = t.clmo[d][pos];
                let k = decode_multiindex(packed, d);
                // Sum of exponents must equal the degree
                assert_eq!(
                    k.iter().sum::<usize>(),
                    d,
                    "degree mismatch at d={d} pos={pos}"
                );
                // Re-encoding must give back the original position
                let re_pos = encode_multiindex(&k, d, &t).expect("encode failed");
                assert_eq!(re_pos, pos, "roundtrip failed at d={d} pos={pos}");
            }
        }
    }

    #[test]
    fn make_poly_size() {
        let t = IndexTables::new(3);
        for d in 0..=3 {
            assert_eq!(make_poly(d, &t).len(), t.monomial_count(d));
        }
    }
}
