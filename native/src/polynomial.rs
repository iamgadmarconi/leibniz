/// Minimal polynomial evaluation for Hamiltonian systems.
///
/// Ports the subset of hiten's polynomial infrastructure needed by the
/// symplectic integrator: multi-index decoding and monomial evaluation.
/// The full algebra (multiply, differentiate, Poisson bracket, etc.) lives
/// on the Python side and is NOT replicated here.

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
}

/// Unpack a 32-bit packed multi-index into 6 exponents `[k0, k1, ..., k5]`.
///
/// Bit layout (matches hiten `_decode_multiindex`):
///   k1 = bits  0..5
///   k2 = bits  6..11
///   k3 = bits 12..17
///   k4 = bits 18..23
///   k5 = bits 24..29
///   k0 = degree - (k1+k2+k3+k4+k5)
#[inline]
fn decode_multiindex(packed: u32, degree: usize) -> [usize; N_VARS] {
    let k1 = (packed & 0x3F) as usize;
    let k2 = ((packed >> 6) & 0x3F) as usize;
    let k3 = ((packed >> 12) & 0x3F) as usize;
    let k4 = ((packed >> 18) & 0x3F) as usize;
    let k5 = ((packed >> 24) & 0x3F) as usize;
    let k0 = degree - (k1 + k2 + k3 + k4 + k5);
    [k0, k1, k2, k3, k4, k5]
}

/// Evaluate a single homogeneous polynomial of the given `degree` at `point`.
///
/// Direct translation of hiten `_poly_evaluate` (algebra.py lines 403-461).
/// Uses a power table to avoid redundant exponentiation.
#[inline]
fn poly_evaluate_homogeneous(
    coeffs: &[f64],
    degree: usize,
    point: &[f64; N_VARS],
    clmo_degree: &[u32],
) -> f64 {
    if coeffs.is_empty() {
        return 0.0;
    }

    let mut pow_table = [[0.0_f64; 64]; N_VARS];
    for v in 0..N_VARS {
        pow_table[v][0] = 1.0;
        let base = point[v];
        for e in 1..=degree {
            pow_table[v][e] = pow_table[v][e - 1] * base;
        }
    }

    let mut sum = 0.0_f64;
    for (i, &coeff) in coeffs.iter().enumerate() {
        if coeff == 0.0 {
            continue;
        }
        let exps = decode_multiindex(clmo_degree[i], degree);
        let mut term = 1.0_f64;
        for v in 0..N_VARS {
            term *= pow_table[v][exps[v]];
        }
        sum += coeff * term;
    }
    sum
}

/// Evaluate a full polynomial (list of homogeneous parts) at `point`.
///
/// Direct translation of hiten `_polynomial_evaluate` (operations.py 550-584).
pub fn polynomial_evaluate(poly: &[Vec<f64>], point: &[f64; N_VARS], clmo: &[Vec<u32>]) -> f64 {
    let mut total = 0.0_f64;
    for (degree, coeffs) in poly.iter().enumerate() {
        if !coeffs.is_empty() && degree < clmo.len() {
            total += poly_evaluate_homogeneous(coeffs, degree, point, &clmo[degree]);
        }
    }
    total
}

/// Evaluate a single polynomial using a pre-built power table.
#[inline]
fn poly_evaluate_with_table(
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
            let exps = decode_multiindex(clmo_degree[i], degree);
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
    /// Evaluate dH/dQ_i for a single DOF index `i` (0-based).
    ///
    /// `q` and `p` are each length-3 slices (N_SYMPLECTIC_DOF).
    #[inline]
    pub fn eval_dh_dq_component(&self, i: usize, point: &[f64; N_VARS]) -> f64 {
        polynomial_evaluate(&self.jac_h[i], point, &self.clmo)
    }

    /// Evaluate dH/dP_i for a single DOF index `i` (0-based).
    #[inline]
    pub fn eval_dh_dp_component(&self, i: usize, point: &[f64; N_VARS]) -> f64 {
        polynomial_evaluate(&self.jac_h[3 + i], point, &self.clmo)
    }

    /// Evaluate the full Jacobian (dH/dQ, dH/dP) with a single shared power table.
    ///
    /// Avoids rebuilding the power table 6 times (once per component) by
    /// determining the max degree across all Jacobian polynomials, building
    /// the table once, then evaluating all 6 polynomials against it.
    pub fn eval_gradient(&self, point: &[f64; N_VARS]) -> ([f64; 3], [f64; 3]) {
        let mut max_deg = 0usize;
        for var_idx in 0..N_VARS {
            for (d, coeffs) in self.jac_h[var_idx].iter().enumerate() {
                if !coeffs.is_empty() && d < self.clmo.len() && d > max_deg {
                    max_deg = d;
                }
            }
        }

        let mut pow_table = [[0.0_f64; 64]; N_VARS];
        for v in 0..N_VARS {
            pow_table[v][0] = 1.0;
            let base = point[v];
            for e in 1..=max_deg {
                pow_table[v][e] = pow_table[v][e - 1] * base;
            }
        }

        let mut dh_dq = [0.0_f64; 3];
        let mut dh_dp = [0.0_f64; 3];

        for var_idx in 0..N_VARS {
            let val = poly_evaluate_with_table(&self.jac_h[var_idx], &self.clmo, &pow_table);
            if var_idx < 3 {
                dh_dq[var_idx] = val;
            } else {
                dh_dp[var_idx - 3] = val;
            }
        }

        (dh_dq, dh_dp)
    }
}
