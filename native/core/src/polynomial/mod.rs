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
use crate::errors::{LeibnizError, LeibnizResult};

#[expect(dead_code, unused_imports)]
pub mod algebra;
#[expect(dead_code, unused_imports)]
pub mod base;
#[expect(dead_code, unused_imports)]
pub mod ops;

#[expect(unused_imports)]
pub use base::IndexTables;
#[expect(unused_imports)]
pub use ops::Poly;

use algebra::C64;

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
#[derive(Debug, Clone)]
pub struct PolynomialSystem {
    pub jac_h: Vec<Vec<Vec<f64>>>,
    pub clmo: Vec<Vec<u32>>,
    pub max_deg: usize,
}

fn realify_coeffs(
    coeffs: &[C64],
    imag_tol: f64,
    degree: usize,
    var_idx: usize,
) -> LeibnizResult<Vec<f64>> {
    let mut real_coeffs = Vec::with_capacity(coeffs.len());
    for (coeff_idx, coeff) in coeffs.iter().enumerate() {
        if !coeff.re.is_finite() || !coeff.im.is_finite() {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian coefficient at variable {var_idx}, degree {degree}, coefficient {coeff_idx} must be finite",
            )));
        }
        if coeff.im.abs() > imag_tol {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian coefficient at variable {var_idx}, degree {degree}, coefficient {coeff_idx} has imaginary part {} exceeding tolerance {}",
                coeff.im, imag_tol
            )));
        }
        real_coeffs.push(coeff.re);
    }
    Ok(real_coeffs)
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
    pub fn validate_runtime_data(jac_h: &[Vec<Vec<f64>>], clmo: &[Vec<u32>]) -> LeibnizResult<()> {
        if jac_h.len() != N_VARS {
            return Err(LeibnizError::model_config(format!(
                "Hamiltonian runtime Jacobian must contain {N_VARS} variables, got {}",
                jac_h.len()
            )));
        }
        if clmo.is_empty() {
            return Err(LeibnizError::model_config(
                "Hamiltonian coefficient layout table cannot be empty",
            ));
        }

        for (degree, clmo_degree) in clmo.iter().enumerate() {
            if clmo_degree.is_empty() {
                return Err(LeibnizError::model_config(format!(
                    "Hamiltonian coefficient layout for degree {degree} cannot be empty"
                )));
            }
        }

        for (var_idx, var_poly) in jac_h.iter().enumerate() {
            if var_poly.len() > clmo.len() {
                return Err(LeibnizError::model_config(format!(
                    "Hamiltonian derivative variable {var_idx} has {} degree blocks but clmo only defines {}",
                    var_poly.len(),
                    clmo.len()
                )));
            }

            for (degree, coeffs) in var_poly.iter().enumerate() {
                let expected_len = clmo[degree].len();
                if coeffs.len() != expected_len {
                    return Err(LeibnizError::model_config(format!(
                        "Hamiltonian derivative variable {var_idx} degree {degree} has {} coefficients, expected {expected_len}",
                        coeffs.len()
                    )));
                }
                if coeffs.iter().any(|coeff| !coeff.is_finite()) {
                    return Err(LeibnizError::model_config(format!(
                        "Hamiltonian derivative variable {var_idx} degree {degree} must contain only finite coefficients"
                    )));
                }
            }
        }

        Ok(())
    }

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

    pub fn from_runtime_parts(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    ) -> LeibnizResult<Self> {
        Self::validate_runtime_data(&jac_h, &clmo)?;
        Ok(Self::new(jac_h, clmo))
    }

    pub const fn n_dof(&self) -> usize {
        N_VARS / 2
    }

    pub fn from_poly(poly_h: &Poly, tables: &IndexTables, imag_tol: f64) -> LeibnizResult<Self> {
        let jac_h_complex = ops::jacobian(poly_h, tables);
        if jac_h_complex.len() != N_VARS {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian Jacobian must have {N_VARS} variables, got {}",
                jac_h_complex.len()
            )));
        }
        Self::from_complex_jacobian(&jac_h_complex, tables, imag_tol)
    }

    pub fn from_complex_jacobian(
        jac_h_complex: &[Poly],
        tables: &IndexTables,
        imag_tol: f64,
    ) -> LeibnizResult<Self> {
        if imag_tol < 0.0 || !imag_tol.is_finite() {
            return Err(LeibnizError::ValueError(
                "imag_tol must be finite and >= 0".into(),
            ));
        }
        if jac_h_complex.len() != N_VARS {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian Jacobian must have {N_VARS} variables, got {}",
                jac_h_complex.len()
            )));
        }

        let mut jac_h = Vec::with_capacity(N_VARS);
        for (var_idx, var_poly) in jac_h_complex.iter().enumerate() {
            let mut real_var_poly = Vec::with_capacity(var_poly.len());
            for (degree, coeffs) in var_poly.iter().enumerate() {
                if degree < tables.clmo.len() && coeffs.len() != tables.clmo[degree].len() {
                    return Err(LeibnizError::ValueError(format!(
                        "Hamiltonian derivative variable {var_idx} degree {degree} has {} coefficients, expected {}",
                        coeffs.len(),
                        tables.clmo[degree].len()
                    )));
                }
                real_var_poly.push(realify_coeffs(coeffs, imag_tol, degree, var_idx)?);
            }
            jac_h.push(real_var_poly);
        }

        Self::from_runtime_parts(jac_h, tables.clmo.clone())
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polynomial::ops;

    #[test]
    fn builds_runtime_system_from_symbolic_poly() {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = PolynomialSystem::from_poly(&h, &tables, 1e-12)
            .expect("real polynomial should convert");
        let (dh_dq, dh_dp) = system.eval_gradient(&[1.5, 0.0, 0.0, -2.0, 0.0, 0.0]);

        assert!((dh_dq[0] - 1.5).abs() < 1e-12);
        assert!((dh_dp[0] + 2.0).abs() < 1e-12);
        assert_eq!(system.n_dof(), 3);
    }

    #[test]
    fn rejects_nontrivial_imaginary_runtime_coefficients() {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.0, 1.0), Some(2));

        let err = PolynomialSystem::from_poly(&h, &tables, 1e-12)
            .expect_err("imaginary runtime coefficients should fail");
        assert!(err.to_string().contains("imaginary part"));
    }

    #[test]
    fn rejects_invalid_runtime_jacobian_shape() {
        let err = PolynomialSystem::from_runtime_parts(vec![vec![vec![0.0]]; 5], vec![vec![0_u32]])
            .expect_err("invalid variable count should fail");
        assert!(err.to_string().contains("must contain 6 variables"));
    }
}
