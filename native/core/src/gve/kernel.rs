/// Gauss Variational Equation kernels for orbital element sets.
///
/// The B matrix maps RTN perturbation accelerations to element rates:
///   dœ/dt = B(œ) · u + f(œ)
/// where f(œ) is the Keplerian drift (e.g., dν/dt = h/r²).

/// Supported orbital element representations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementSet {
    /// Classical: [a, e, i, Ω, ω, ν]
    COE,
    /// Modified equinoctial: [p, f, g, h, k, L]
    MEE,
}

/// The universal GVE kernel — returns 6×3 B matrix.
///
/// B maps RTN perturbation accelerations [a_R, a_T, a_N] to element rates.
/// Returns `None` for hyperbolic orbits in COE representation.
pub fn gve_matrix(state: &[f64; 6], mu: f64, set: ElementSet) -> Option<[[f64; 3]; 6]> {
    match set {
        ElementSet::COE => gve_matrix_coe(state, mu),
        ElementSet::MEE => Some(gve_matrix_mee(state, mu)),
    }
}

/// COE GVE B matrix.
///
/// Rows: [da, de, di, dΩ, dω, dν]
/// Columns: [a_R, a_T, a_N] (radial, tangential, normal)
///
/// Singularity handling: clamps 1/e and 1/sin(i) with ε = 1e-8.
fn gve_matrix_coe(state: &[f64; 6], mu: f64) -> Option<[[f64; 3]; 6]> {
    let [a, e, i, _raan, omega, nu] = *state;

    if e >= 1.0 || a <= 0.0 {
        return None;
    }

    let p = a * (1.0 - e * e);
    let h = (mu * p).sqrt();
    let cos_nu = nu.cos();
    let sin_nu = nu.sin();
    let e_cos_nu = e * cos_nu;
    let one_plus_ecosnu = 1.0 + e_cos_nu;
    let r = p / one_plus_ecosnu;
    let u = omega + nu;
    let cos_u = u.cos();
    let sin_u = u.sin();

    // Singularity guards
    let e_safe = e.max(1e-8);
    let sin_i = i.sin().max(1e-8);
    let cos_i = i.cos();

    // cos(E) via true anomaly
    let cos_e_anom = (e + cos_nu) / one_plus_ecosnu;

    let a2 = a * a;
    let inv_h = 1.0 / h;
    let inv_eh = 1.0 / (e_safe * h);
    let p_inv_h = p * inv_h;

    Some([
        // da: [2a²e·sin(ν)/h, 2a²p/(hr), 0]
        [
            2.0 * a2 * e * sin_nu * inv_h,
            2.0 * a2 * p * inv_h / r,
            0.0,
        ],
        // de: [p·sin(ν)/h, (p/h)(cos(ν)+cos(E)), 0]
        [p_inv_h * sin_nu, p_inv_h * (cos_nu + cos_e_anom), 0.0],
        // di: [0, 0, r·cos(u)/h]
        [0.0, 0.0, r * cos_u * inv_h],
        // dΩ: [0, 0, r·sin(u)/(h·sin(i))]
        [0.0, 0.0, r * sin_u / (h * sin_i)],
        // dω: [-p·cos(ν)/(eh), p·sin(ν)·(1+1/(1+e·cos(ν)))/(eh), -r·sin(u)·cos(i)/(h·sin(i))]
        [
            -p * cos_nu * inv_eh,
            p * sin_nu * (1.0 + 1.0 / one_plus_ecosnu) * inv_eh,
            -r * sin_u * cos_i / (h * sin_i),
        ],
        // dν: handled via drift
        [0.0, 0.0, 0.0],
    ])
}

/// MEE GVE B matrix (singularity-free).
///
/// State: [p, f, g, h, k, L] (modified equinoctial elements).
fn gve_matrix_mee(state: &[f64; 6], mu: f64) -> [[f64; 3]; 6] {
    let [p, f, g, h, k, big_l] = *state;

    let cos_l = big_l.cos();
    let sin_l = big_l.sin();
    let w = (1.0 + f * cos_l + g * sin_l).max(1e-8);
    let s2 = 1.0 + h * h + k * k;
    let q = (p / mu).sqrt();
    let hsl_kcl = h * sin_l - k * cos_l;
    let inv_w = 1.0 / w;

    [
        // dp
        [0.0, 2.0 * p * q * inv_w, 0.0],
        // df
        [
            q * sin_l,
            q * ((w + 1.0) * cos_l + f) * inv_w,
            -q * g * hsl_kcl * inv_w,
        ],
        // dg
        [
            -q * cos_l,
            q * ((w + 1.0) * sin_l + g) * inv_w,
            q * f * hsl_kcl * inv_w,
        ],
        // dh
        [0.0, 0.0, q * s2 * cos_l / (2.0 * w)],
        // dk
        [0.0, 0.0, q * s2 * sin_l / (2.0 * w)],
        // dL
        [0.0, 0.0, q * hsl_kcl * inv_w],
    ]
}

/// Keplerian drift rates (element rates under no perturbation).
///
/// For COE: only dν/dt = h/r² is non-zero.
/// For MEE: only dL/dt = w²/(p·√(p/μ)) is non-zero.
pub fn keplerian_drift(state: &[f64; 6], mu: f64, set: ElementSet) -> [f64; 6] {
    match set {
        ElementSet::COE => {
            let [a, e, _i, _raan, _omega, nu] = *state;
            let p = a * (1.0 - e * e);
            let h = (mu * p).sqrt();
            let r = p / (1.0 + e * nu.cos());
            [0.0, 0.0, 0.0, 0.0, 0.0, h / (r * r)]
        }
        ElementSet::MEE => {
            let [p, f, g, _h, _k, big_l] = *state;
            let w = (1.0 + f * big_l.cos() + g * big_l.sin()).max(1e-8);
            let q = (p / mu).sqrt();
            [0.0, 0.0, 0.0, 0.0, 0.0, w * w / (p * q)]
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn coe_circular_orbit_sma_tangential() {
        // For near-circular orbits, da is most sensitive to tangential burns
        let state = [7000.0, 0.001, 0.5, 1.0, 0.5, 0.0];
        let b = gve_matrix(&state, MU_EARTH, ElementSet::COE).unwrap();
        assert!(b[0][1].abs() > b[0][0].abs());
    }

    #[test]
    fn coe_plane_change_normal_only() {
        let state = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.0];
        let b = gve_matrix(&state, MU_EARTH, ElementSet::COE).unwrap();
        // di: only normal component is non-zero
        assert!(b[2][0].abs() < 1e-15);
        assert!(b[2][1].abs() < 1e-15);
        assert!(b[2][2].abs() > 0.0);
    }

    #[test]
    fn mee_no_singularity_equatorial() {
        // MEE should handle near-equatorial orbits without NaN/Inf
        let state_mee = [6930.0, 0.1, 0.0, 0.0, 0.0, 1.0];
        let b = gve_matrix_mee(&state_mee, MU_EARTH);
        for row in &b {
            for &val in row {
                assert!(val.is_finite(), "MEE matrix has non-finite value");
            }
        }
    }

    #[test]
    fn mee_finite_for_all_longitudes() {
        let p = 7000.0 * 0.99;
        for k in 0..36 {
            let l = std::f64::consts::TAU * k as f64 / 36.0;
            let state = [p, 0.1, 0.0, 0.01, 0.01, l];
            let b = gve_matrix_mee(&state, MU_EARTH);
            for row in &b {
                for &val in row {
                    assert!(val.is_finite(), "non-finite at L={l:.2}");
                }
            }
        }
    }

    #[test]
    fn keplerian_drift_only_anomaly_rate() {
        let state = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.3];
        let drift = keplerian_drift(&state, MU_EARTH, ElementSet::COE);
        for i in 0..5 {
            assert!(drift[i].abs() < 1e-15, "drift[{i}] should be zero");
        }
        assert!(drift[5] > 0.0, "dν/dt should be positive");
    }

    #[test]
    fn hyperbolic_coe_returns_none() {
        let state = [-7000.0, 1.5, 0.5, 1.0, 0.5, 0.3];
        assert!(gve_matrix(&state, MU_EARTH, ElementSet::COE).is_none());
    }
}
