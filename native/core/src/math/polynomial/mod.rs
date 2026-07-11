/// Polynomial infrastructure for Hamiltonian systems.
///
/// # Module structure
///
/// - `base`    - index tables (psi/clmo/encode), pack/decode/encode, make_poly
/// - `algebra` - per-homogeneous-degree kernels (mul, diff, Poisson, evaluate …)
/// - `ops`     - full polynomial list operations (multiply, power, substitute …)
///
/// The public re-exports below expose the most commonly needed types and
/// helpers at the `polynomial::` path.
///
/// `PolynomialSystem` is used by the symplectic integrator's FFI path and
/// operates on pre-computed real `f64` gradient data.
use std::collections::HashSet;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub mod algebra;
pub mod base;
pub mod ops;

use algebra::C64;
pub use base::IndexTables;
pub use ops::Poly;

// ---------------------------------------------------------------------------
// PolynomialSystem - pre-existing real-valued evaluation for the symplectic
// integrator.  Everything below is unchanged from the original mod.rs.
// ---------------------------------------------------------------------------

/// Number of canonical variables supported by the polynomial Hamiltonian runtime.
pub const POLYNOMIAL_VARIABLE_COUNT: usize = 6;

/// Largest homogeneous degree accepted by a runtime polynomial layout.
pub const MAX_POLYNOMIAL_DEGREE: usize = 12;

/// Largest total number of packed monomials accepted across all degrees.
pub const MAX_POLYNOMIAL_LAYOUT_TERMS: usize = 20_000;

/// Largest total number of Jacobian coefficients accepted by one runtime system.
pub const MAX_POLYNOMIAL_RUNTIME_TERMS: usize =
    POLYNOMIAL_VARIABLE_COUNT * MAX_POLYNOMIAL_LAYOUT_TERMS;

const N_VARS: usize = POLYNOMIAL_VARIABLE_COUNT;
const PACKED_EXPONENT_MASK: u32 = (1_u32 << 30) - 1;

/// Pre-computed Jacobian + layout data for a polynomial Hamiltonian.
///
/// `jac_h[var_idx][degree]` holds the real-valued coefficient array for
/// the partial derivative of H w.r.t. variable `var_idx` at homogeneous
/// degree `degree`.
///
/// `clmo[degree]` holds the packed multi-index array for that degree.
#[derive(Debug, Clone)]
pub struct PolynomialSystem {
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
    max_deg: usize,
}

#[derive(Debug, Clone, Copy)]
struct ValidatedPolynomialLayout {
    max_degree: usize,
}

fn checked_monomial_count(degree: usize) -> LeibnizResult<usize> {
    let n = degree
        .checked_add(N_VARS - 1)
        .ok_or_else(|| LeibnizError::config("polynomial degree arithmetic overflow"))?;
    let k = N_VARS - 1;
    let mut count = 1_usize;
    for i in 1..=k {
        count = count
            .checked_mul(n - k + i)
            .ok_or_else(|| LeibnizError::config("polynomial monomial count overflow"))?
            / i;
    }
    Ok(count)
}

fn validate_packed_exponent(packed: u32, degree: usize) -> LeibnizResult<()> {
    if packed & !PACKED_EXPONENT_MASK != 0 {
        return Err(LeibnizError::config(format!(
            "polynomial layout degree {degree} contains packed exponent {packed} with reserved bits set"
        )));
    }

    let explicit_degree = (0..5).try_fold(0_usize, |sum, index| {
        sum.checked_add(((packed >> (index * 6)) & 0x3f) as usize)
    });
    let explicit_degree = explicit_degree.ok_or_else(|| {
        LeibnizError::config(format!(
            "polynomial layout degree {degree} contains an overflowing packed exponent"
        ))
    })?;
    if explicit_degree > degree {
        return Err(LeibnizError::config(format!(
            "polynomial layout degree {degree} contains packed exponent {packed} whose explicit exponents sum to {explicit_degree}"
        )));
    }
    Ok(())
}

fn validate_runtime_shape_lengths(
    jac_h_lengths: &[Vec<usize>],
    clmo_lengths: &[usize],
) -> LeibnizResult<ValidatedPolynomialLayout> {
    if jac_h_lengths.len() != N_VARS {
        return Err(LeibnizError::config(format!(
            "Hamiltonian runtime Jacobian must contain {N_VARS} variables, got {}",
            jac_h_lengths.len()
        )));
    }
    let max_degree = clmo_lengths.len().checked_sub(1).ok_or_else(|| {
        LeibnizError::config("Hamiltonian coefficient layout table cannot be empty")
    })?;
    if max_degree > MAX_POLYNOMIAL_DEGREE {
        return Err(LeibnizError::config(format!(
            "Hamiltonian runtime polynomial degree {max_degree} exceeds the supported limit of {MAX_POLYNOMIAL_DEGREE}"
        )));
    }

    for (var_idx, degree_lengths) in jac_h_lengths.iter().enumerate() {
        if degree_lengths.len() != clmo_lengths.len() {
            return Err(LeibnizError::config(format!(
                "Hamiltonian derivative variable {var_idx} has {} degree blocks, expected exactly {}",
                degree_lengths.len(),
                clmo_lengths.len()
            )));
        }
    }

    let mut layout_terms = 0_usize;
    for (degree, &actual_len) in clmo_lengths.iter().enumerate() {
        let expected_len = checked_monomial_count(degree)?;
        if actual_len != expected_len {
            return Err(LeibnizError::config(format!(
                "Hamiltonian coefficient layout for degree {degree} has {actual_len} packed exponents, expected exactly {expected_len}"
            )));
        }
        layout_terms = layout_terms.checked_add(expected_len).ok_or_else(|| {
            LeibnizError::config("Hamiltonian coefficient layout term count overflow")
        })?;
        if layout_terms > MAX_POLYNOMIAL_LAYOUT_TERMS {
            return Err(LeibnizError::config(format!(
                "Hamiltonian coefficient layout has {layout_terms} terms, exceeding the supported limit of {MAX_POLYNOMIAL_LAYOUT_TERMS}"
            )));
        }
    }

    let mut runtime_terms = 0_usize;
    for (var_idx, degree_lengths) in jac_h_lengths.iter().enumerate() {
        for (degree, &actual_len) in degree_lengths.iter().enumerate() {
            let expected_len = clmo_lengths[degree];
            if actual_len != expected_len {
                return Err(LeibnizError::config(format!(
                    "Hamiltonian derivative variable {var_idx} degree {degree} has {actual_len} coefficients, expected exactly {expected_len}"
                )));
            }
            runtime_terms = runtime_terms.checked_add(actual_len).ok_or_else(|| {
                LeibnizError::config("Hamiltonian runtime coefficient count overflow")
            })?;
            if runtime_terms > MAX_POLYNOMIAL_RUNTIME_TERMS {
                return Err(LeibnizError::config(format!(
                    "Hamiltonian runtime Jacobian has {runtime_terms} coefficients, exceeding the supported limit of {MAX_POLYNOMIAL_RUNTIME_TERMS}"
                )));
            }
        }
    }

    Ok(ValidatedPolynomialLayout { max_degree })
}

fn validate_runtime_layout(
    jac_h: &[Vec<Vec<f64>>],
    clmo: &[Vec<u32>],
) -> LeibnizResult<ValidatedPolynomialLayout> {
    let jac_h_lengths = jac_h
        .iter()
        .map(|variable| variable.iter().map(Vec::len).collect::<Vec<_>>())
        .collect::<Vec<_>>();
    let clmo_lengths = clmo.iter().map(Vec::len).collect::<Vec<_>>();
    let layout = validate_runtime_shape_lengths(&jac_h_lengths, &clmo_lengths)?;

    for (degree, clmo_degree) in clmo.iter().enumerate() {
        let mut unique = HashSet::with_capacity(clmo_degree.len());
        for &packed in clmo_degree {
            validate_packed_exponent(packed, degree)?;
            if !unique.insert(packed) {
                return Err(LeibnizError::config(format!(
                    "Hamiltonian coefficient layout for degree {degree} contains duplicate packed exponent {packed}"
                )));
            }
        }
    }

    for (var_idx, var_poly) in jac_h.iter().enumerate() {
        for (degree, coeffs) in var_poly.iter().enumerate() {
            if coeffs.iter().any(|coefficient| !coefficient.is_finite()) {
                return Err(LeibnizError::config(format!(
                    "Hamiltonian derivative variable {var_idx} degree {degree} must contain only finite coefficients"
                )));
            }
        }
    }

    Ok(layout)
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
) -> LeibnizResult<f64> {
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
                if !term.is_finite() {
                    return Err(LeibnizError::integration(
                        "polynomial evaluation overflowed while forming a monomial",
                    ));
                }
            }
            total += coeff * term;
            if !total.is_finite() {
                return Err(LeibnizError::integration(
                    "polynomial evaluation produced a non-finite accumulated value",
                ));
            }
        }
    }
    Ok(total)
}

impl PolynomialSystem {
    /// Validate runtime tensor cardinalities without copying coefficient payloads.
    pub fn validate_runtime_shape(
        jac_h_lengths: &[Vec<usize>],
        clmo_lengths: &[usize],
    ) -> LeibnizResult<()> {
        validate_runtime_shape_lengths(jac_h_lengths, clmo_lengths).map(|_| ())
    }

    /// Validate raw runtime tables without constructing a polynomial system.
    pub fn validate_runtime_data(jac_h: &[Vec<Vec<f64>>], clmo: &[Vec<u32>]) -> LeibnizResult<()> {
        validate_runtime_layout(jac_h, clmo).map(|_| ())
    }

    /// Construct a validated six-variable polynomial Hamiltonian runtime.
    pub fn new(jac_h: Vec<Vec<Vec<f64>>>, clmo: Vec<Vec<u32>>) -> LeibnizResult<Self> {
        let layout = validate_runtime_layout(&jac_h, &clmo)?;
        Ok(Self {
            jac_h,
            clmo,
            max_deg: layout.max_degree,
        })
    }

    pub fn from_runtime_parts(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    ) -> LeibnizResult<Self> {
        Self::new(jac_h, clmo)
    }

    /// Borrow the validated Jacobian coefficient tables.
    pub fn jacobian_coefficients(&self) -> &[Vec<Vec<f64>>] {
        &self.jac_h
    }

    /// Borrow the validated packed-exponent layout.
    pub fn coefficient_layout(&self) -> &[Vec<u32>] {
        &self.clmo
    }

    /// Clone the validated runtime tables for transport through declarative specs.
    pub fn clone_runtime_parts(&self) -> (Vec<Vec<Vec<f64>>>, Vec<Vec<u32>>) {
        (self.jac_h.clone(), self.clmo.clone())
    }

    /// Consume the runtime and return its validated transport tables.
    pub fn into_runtime_parts(self) -> (Vec<Vec<Vec<f64>>>, Vec<Vec<u32>>) {
        (self.jac_h, self.clmo)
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
        let degree_count = jac_h_complex.first().map_or(0, Vec::len);
        if degree_count == 0 || degree_count > tables.clmo.len() {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian Jacobian degree-block count {degree_count} must be in 1..={}",
                tables.clmo.len()
            )));
        }
        if let Some((var_idx, var_poly)) = jac_h_complex
            .iter()
            .enumerate()
            .find(|(_, var_poly)| var_poly.len() != degree_count)
        {
            return Err(LeibnizError::ValueError(format!(
                "Hamiltonian derivative variable {var_idx} has {} degree blocks, expected exactly {degree_count}",
                var_poly.len()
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

        Self::from_runtime_parts(jac_h, tables.clmo[..degree_count].to_vec())
    }

    /// Evaluate the gradient of H at `point`, returning (dH/dq, dH/dp).
    pub fn eval_gradient(&self, point: &[f64; N_VARS]) -> LeibnizResult<([f64; 3], [f64; 3])> {
        if point.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::integration(
                "polynomial evaluation point must contain only finite values",
            ));
        }
        let mut pow_table = [[0.0_f64; 64]; N_VARS];
        for v in 0..N_VARS {
            pow_table[v][0] = 1.0;
            let base = point[v];
            for e in 1..=self.max_deg {
                pow_table[v][e] = pow_table[v][e - 1] * base;
                if !pow_table[v][e].is_finite() {
                    return Err(LeibnizError::integration(
                        "polynomial power table overflowed for the supplied evaluation point",
                    ));
                }
            }
        }

        let mut dh_dq = [0.0_f64; 3];
        let mut dh_dp = [0.0_f64; 3];
        for var_idx in 0..N_VARS {
            let val = poly_eval_with_table(&self.jac_h[var_idx], &self.clmo, &pow_table)?;
            if var_idx < 3 {
                dh_dq[var_idx] = val;
            } else {
                dh_dp[var_idx - 3] = val;
            }
        }
        Ok((dh_dq, dh_dp))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::polynomial::ops;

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
        let (dh_dq, dh_dp) = system
            .eval_gradient(&[1.5, 0.0, 0.0, -2.0, 0.0, 0.0])
            .expect("finite harmonic gradient should evaluate");

        assert!((dh_dq[0] - 1.5).abs() < 1e-12);
        assert!((dh_dp[0] + 2.0).abs() < 1e-12);
        assert_eq!(system.n_dof(), 3);
    }

    #[test]
    fn polynomial_gradient_reports_finite_input_overflow() {
        let tables = IndexTables::new(3);
        let q0 = ops::poly_variable(0, 3, &tables);
        let h = ops::power(&q0, 3, 3, &tables);
        let system = PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("finite cubic polynomial should build");

        let error = system
            .eval_gradient(&[f64::MAX, 0.0, 0.0, 0.0, 0.0, 0.0])
            .expect_err("finite inputs that overflow polynomial work must fail");

        assert!(error.to_string().contains("overflowed"));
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

    #[test]
    fn runtime_shape_can_be_preflighted_without_coefficient_payloads() {
        let valid_layout_lengths = vec![1, 6];
        let valid_jacobian_lengths = vec![valid_layout_lengths.clone(); N_VARS];
        PolynomialSystem::validate_runtime_shape(&valid_jacobian_lengths, &valid_layout_lengths)
            .expect("valid shape metadata should pass");

        let mut ragged = valid_jacobian_lengths;
        ragged[5].pop();
        let error = PolynomialSystem::validate_runtime_shape(&ragged, &valid_layout_lengths)
            .expect_err("ragged metadata must fail before payload extraction");
        assert!(error.to_string().contains("expected exactly 2"));
    }

    #[test]
    fn polynomial_system_rejects_malformed_runtime_layout_before_evaluation() {
        let valid_jacobian = vec![vec![vec![0.0], vec![0.0; 6]]; N_VARS];
        let valid_layout = vec![vec![0], vec![0, 1, 64, 4096, 262_144, 16_777_216]];

        let mut ragged = valid_jacobian.clone();
        ragged[5].pop();
        let ragged_error = PolynomialSystem::new(ragged, valid_layout.clone())
            .expect_err("ragged degree tables must be rejected");

        let mut non_finite = valid_jacobian.clone();
        non_finite[0][1][0] = f64::INFINITY;
        let non_finite_error = PolynomialSystem::new(non_finite, valid_layout.clone())
            .expect_err("non-finite coefficients must be rejected");

        let invalid_exponent_error =
            PolynomialSystem::new(vec![vec![vec![0.0]]; N_VARS], vec![vec![1]])
                .expect_err("packed exponents above their degree must be rejected");

        let duplicate_exponent_error = PolynomialSystem::new(
            valid_jacobian,
            vec![vec![0], vec![0, 0, 64, 4096, 262_144, 16_777_216]],
        )
        .expect_err("duplicate packed exponents must be rejected");

        let oversized_degree_count = MAX_POLYNOMIAL_DEGREE + 2;
        let oversized_error = PolynomialSystem::new(
            vec![vec![vec![0.0]; oversized_degree_count]; N_VARS],
            vec![vec![0]; oversized_degree_count],
        )
        .expect_err("unsupported polynomial shapes must be rejected before evaluation");

        assert!(ragged_error.to_string().contains("expected exactly 2"));
        assert!(non_finite_error.to_string().contains("only finite"));
        assert!(
            invalid_exponent_error
                .to_string()
                .contains("explicit exponents sum")
        );
        assert!(
            duplicate_exponent_error
                .to_string()
                .contains("duplicate packed exponent")
        );
        assert!(
            oversized_error
                .to_string()
                .contains("exceeds the supported limit")
        );
    }
}
