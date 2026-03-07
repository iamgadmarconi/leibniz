/// Polynomial infrastructure for Hamiltonian systems.
///
/// # Module structure
///
/// - `base`    – index tables (psi/clmo/encode), pack/decode/encode, make_poly
/// - `algebra` – per-homogeneous-degree kernels (mul, diff, Poisson, evaluate …)
/// - `ops`     – full polynomial list operations (multiply, power, substitute …)
///
/// The public re-exports below expose the most commonly needed types and
/// helpers at the `polynomial::` path.
///
/// # Backward compatibility
///
/// `PolynomialSystem` is kept unchanged.  It is used by the symplectic
/// integrator's FFI path and operates on pre-computed real `f64` gradient data.

#[allow(dead_code, unused_imports)]
pub mod algebra;
#[allow(dead_code, unused_imports)]
pub mod base;
#[allow(dead_code, unused_imports)]
pub mod ops;

#[allow(unused_imports)]
pub use base::IndexTables;
#[allow(unused_imports)]
pub use ops::Poly;

// ---------------------------------------------------------------------------
// PolynomialSystem – pre-existing real-valued evaluation for the symplectic
// integrator.  Everything below is unchanged from the original mod.rs.
// ---------------------------------------------------------------------------

const N_VARS: usize = 6;

/// Pre-computed Jacobian + layout data for a polynomial Hamiltonian.
///
/// `jac_h[var_idx][degree]` holds the real-valued coefficient array for
/// the partial derivative of H w.r.t. variable `var_idx` at homogeneous
/// degree `degree`.
///
/// `clmo[degree]` holds the packed multi-index array for that degree.
pub struct PolynomialSystem {
    pub jac_h: Vec<Vec<Vec<f64>>>,
    pub clmo: Vec<Vec<u32>>,
    pub max_deg: usize,
}

/// Evaluate a full real-valued polynomial against a pre-built power table.
///
/// Used exclusively by `PolynomialSystem::eval_gradient`; kept private.
/// Decoding now delegates to `base::decode_multiindex`.
#[inline]
fn poly_eval_with_table(
    poly: &[Vec<f64>],
    clmo: &[Vec<u32>],
    pow_table: &[[f64; 64]; N_VARS],
) -> f64 {
    let mut total = 0.0_f64;
    for (degree, coeffs) in poly.iter().enumerate() {
        if coeffs.is_empty() || degree >= clmo.len() {
            continue;
        }
        let clmo_degree = &clmo[degree];
        for (i, &coeff) in coeffs.iter().enumerate() {
            if coeff == 0.0 {
                continue;
            }
            let exps = base::decode_multiindex(clmo_degree[i], degree);
            let mut term = 1.0_f64;
            for v in 0..N_VARS {
                term *= pow_table[v][exps[v]];
            }
            total += coeff * term;
        }
    }
    total
}

impl PolynomialSystem {
    pub fn new(jac_h: Vec<Vec<Vec<f64>>>, clmo: Vec<Vec<u32>>) -> Self {
        let mut max_deg = 0usize;
        for var_idx in 0..N_VARS {
            if var_idx < jac_h.len() {
                for (d, coeffs) in jac_h[var_idx].iter().enumerate() {
                    if !coeffs.is_empty() && d < clmo.len() && d > max_deg {
                        max_deg = d;
                    }
                }
            }
        }
        let max_deg = max_deg.min(63);
        Self {
            jac_h,
            clmo,
            max_deg,
        }
    }

    /// Evaluate the gradient of H at `point`, returning (dH/dq, dH/dp).
    pub fn eval_gradient(&self, point: &[f64; N_VARS]) -> ([f64; 3], [f64; 3]) {
        let mut pow_table = [[0.0_f64; 64]; N_VARS];
        for v in 0..N_VARS {
            pow_table[v][0] = 1.0;
            let base = point[v];
            for e in 1..=self.max_deg {
                pow_table[v][e] = pow_table[v][e - 1] * base;
            }
        }

        let mut dh_dq = [0.0_f64; 3];
        let mut dh_dp = [0.0_f64; 3];
        for var_idx in 0..N_VARS {
            let val = poly_eval_with_table(&self.jac_h[var_idx], &self.clmo, &pow_table);
            if var_idx < 3 {
                dh_dq[var_idx] = val;
            } else {
                dh_dp[var_idx - 3] = val;
            }
        }
        (dh_dq, dh_dp)
    }
}
