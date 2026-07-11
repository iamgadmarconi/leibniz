/// Application-level seed helpers using GVE analysis.
///
/// These functions use the GVE kernel to find optimal burn locations and
/// compute initial guesses for element-targeting optimization.
use std::f64::consts::TAU;

use super::kernel::{ElementSet, gve_matrix};
use crate::{
    dynamics::transfers::kepler::{
        TrueAnomalyOrbitalElements, par2ic, true_anomaly_to_eccentric_anomaly,
    },
    math::numerics::math::{cross3, norm3, normalize3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const MIN_BURN_SCAN_SAMPLES: usize = 36;
const PRIMARY_BURN_SCAN_SAMPLES: usize = 360;
const BURN_SENSITIVITY_TOL: f64 = 1e-15;
const ROW_NORM_SQ_TOL: f64 = 1e-30;

fn validate_bound_elements(elements: &[f64; 6], mu: f64) -> LeibnizResult<()> {
    if elements.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "GVE seed elements must all be finite",
        ));
    }
    if !mu.is_finite() || mu <= 0.0 {
        return Err(LeibnizError::validation(
            "GVE seed gravitational parameter must be finite and positive",
        ));
    }
    if elements[0] <= 0.0 || !(0.0..1.0).contains(&elements[1]) {
        return Err(LeibnizError::validation(
            "GVE COE seeds require a finite bound elliptic orbit",
        ));
    }
    Ok(())
}

/// Result of finding the optimal burn location for a target element.
#[derive(Debug, Clone)]
pub struct GveBurnSeed {
    /// True anomaly where the burn should occur.
    pub optimal_nu: f64,
    /// Delta-v in RTN frame at the optimal location.
    pub dv_rtn: [f64; 3],
    /// Total delta-v magnitude (km/s).
    pub dv_magnitude: f64,
    /// Coast time from current true anomaly to optimal location (seconds).
    pub coast_time: f64,
    /// Delta-v in inertial frame.
    pub dv_inertial: [f64; 3],
}

/// Scan ν ∈ [0, 2π), find location maximizing B-matrix row norm for target element,
/// compute RTN delta-v direction and magnitude, convert to inertial.
///
/// `elements` = [a, e, i, Ω, ω, ν_current] in COE (radians).
/// `target_element` = row index in B matrix (0=a, 1=e, 2=i, 3=Ω, 4=ω).
/// `delta_element` = desired change in element value.
pub fn optimal_burn_location(
    elements: &[f64; 6],
    mu: f64,
    target_element: usize,
    delta_element: f64,
    n_samples: usize,
) -> LeibnizResult<GveBurnSeed> {
    validate_bound_elements(elements, mu)?;
    if target_element > 4 {
        return Err(LeibnizError::validation(
            "GVE burn seeding supports only the five controlled classical elements",
        ));
    }
    if !delta_element.is_finite() || delta_element == 0.0 {
        return Err(LeibnizError::validation(
            "GVE target-element change must be finite and non-zero",
        ));
    }
    let [a, e, i, raan, omega, nu_current] = *elements;
    let n_samples = n_samples.max(MIN_BURN_SCAN_SAMPLES);

    let mut best_nu = 0.0_f64;
    let mut best_sensitivity = 0.0_f64;
    let mut best_row = [0.0; 3];

    for k in 0..n_samples {
        let nu = TAU * k as f64 / n_samples as f64;
        let scan_state = [a, e, i, raan, omega, nu];

        if let Some(b) = gve_matrix(&scan_state, mu, ElementSet::COE) {
            let row = b[target_element];
            let sensitivity = (row[0] * row[0] + row[1] * row[1] + row[2] * row[2]).sqrt();

            if sensitivity.is_finite() && sensitivity > best_sensitivity {
                best_sensitivity = sensitivity;
                best_nu = nu;
                best_row = row;
            }
        }
    }

    // Compute delta-v at optimal location
    let (dv_rtn, dv_mag) = if best_sensitivity > BURN_SENSITIVITY_TOL {
        // Minimum-norm Δv: Δv_rtn = (Δœ / |b|²) · b
        let row_norm_sq =
            best_row[0] * best_row[0] + best_row[1] * best_row[1] + best_row[2] * best_row[2];
        let scale = delta_element / row_norm_sq;
        let dv = [
            best_row[0] * scale,
            best_row[1] * scale,
            best_row[2] * scale,
        ];
        let mag = (dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]).sqrt();
        (dv, mag)
    } else {
        return Err(LeibnizError::validation(
            "GVE target has no finite burn sensitivity on the requested orbit",
        ));
    };
    if !dv_mag.is_finite() || dv_mag <= 0.0 || dv_rtn.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "GVE optimal burn produced a non-finite or zero seed",
        ));
    }

    let coast_time = coast_time_to_nu(a, e, nu_current, best_nu, mu)?;

    let burn_elements = [a, e, i, raan, omega, best_nu];
    let dv_inertial = rtn_to_inertial(&burn_elements, dv_rtn, mu)?;

    Ok(GveBurnSeed {
        optimal_nu: best_nu,
        dv_rtn,
        dv_magnitude: dv_mag,
        coast_time,
        dv_inertial,
    })
}

/// Combined seed for multiple element targets at the primary's optimal location.
///
/// Uses the primary target (largest change) to determine the burn location,
/// then computes a combined delta-v accounting for all targets.
pub fn multi_element_burn_seed(
    elements: &[f64; 6],
    mu: f64,
    targets: &[(usize, f64)],
) -> LeibnizResult<GveBurnSeed> {
    validate_bound_elements(elements, mu)?;
    if targets.is_empty() {
        return Err(LeibnizError::validation(
            "multi-element GVE seed requires at least one target",
        ));
    }
    if targets
        .iter()
        .any(|(index, delta)| *index > 4 || !delta.is_finite() || *delta == 0.0)
    {
        return Err(LeibnizError::validation(
            "multi-element GVE targets require controlled indices and finite non-zero changes",
        ));
    }

    // Find primary target (largest absolute change)
    let primary = targets
        .iter()
        .max_by(|a, b| {
            a.1.abs()
                .partial_cmp(&b.1.abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .ok_or_else(|| LeibnizError::validation("multi-element GVE target list is empty"))?;

    let primary_seed = optimal_burn_location(
        elements,
        mu,
        primary.0,
        primary.1,
        PRIMARY_BURN_SCAN_SAMPLES,
    )?;
    let best_nu = primary_seed.optimal_nu;

    // Compute combined RTN delta-v at primary's optimal location
    let burn_state = [
        elements[0],
        elements[1],
        elements[2],
        elements[3],
        elements[4],
        best_nu,
    ];
    let mut dv_rtn = [0.0; 3];

    let b = gve_matrix(&burn_state, mu, ElementSet::COE).ok_or_else(|| {
        LeibnizError::validation("GVE matrix is undefined for the requested seed orbit")
    })?;
    for &(idx, delta) in targets {
        let row = b[idx];
        let row_norm_sq = row[0] * row[0] + row[1] * row[1] + row[2] * row[2];
        if !row_norm_sq.is_finite() || row_norm_sq <= ROW_NORM_SQ_TOL {
            return Err(LeibnizError::validation(format!(
                "GVE target index {idx} has no finite burn sensitivity"
            )));
        }
        let scale = delta / row_norm_sq;
        dv_rtn[0] += row[0] * scale;
        dv_rtn[1] += row[1] * scale;
        dv_rtn[2] += row[2] * scale;
    }

    let dv_magnitude = norm3(dv_rtn);
    if !dv_magnitude.is_finite() || dv_magnitude <= 0.0 {
        return Err(LeibnizError::validation(
            "multi-element GVE seed produced a non-finite or zero burn",
        ));
    }
    let coast_time = coast_time_to_nu(elements[0], elements[1], elements[5], best_nu, mu)?;
    let dv_inertial = rtn_to_inertial(&burn_state, dv_rtn, mu)?;

    Ok(GveBurnSeed {
        optimal_nu: best_nu,
        dv_rtn,
        dv_magnitude,
        coast_time,
        dv_inertial,
    })
}

/// RTN delta-v to inertial at a given orbital position.
///
/// `elements` = [a, e, i, Ω, ω, ν] (COE, angles in radians).
pub fn rtn_to_inertial(elements: &[f64; 6], dv_rtn: [f64; 3], mu: f64) -> LeibnizResult<[f64; 3]> {
    validate_bound_elements(elements, mu)?;
    if dv_rtn.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "RTN seed components must be finite",
        ));
    }
    let elements = TrueAnomalyOrbitalElements::from_array(*elements);
    let (r, v) = par2ic(elements.to_eccentric_anomaly()?, mu)?;

    let r_hat = normalize3(r).ok_or_else(|| {
        LeibnizError::validation("RTN seed conversion requires a finite non-zero position")
    })?;
    let h = cross3(r, v);
    let n_hat = normalize3(h).ok_or_else(|| {
        LeibnizError::validation("RTN seed conversion requires finite non-zero angular momentum")
    })?;
    // T = N × R (transverse, in orbital plane, direction of motion)
    let t_hat = normalize3(cross3(n_hat, r_hat)).ok_or_else(|| {
        LeibnizError::validation("RTN seed conversion produced a degenerate transverse axis")
    })?;

    let inertial = [
        dv_rtn[0] * r_hat[0] + dv_rtn[1] * t_hat[0] + dv_rtn[2] * n_hat[0],
        dv_rtn[0] * r_hat[1] + dv_rtn[1] * t_hat[1] + dv_rtn[2] * n_hat[1],
        dv_rtn[0] * r_hat[2] + dv_rtn[1] * t_hat[2] + dv_rtn[2] * n_hat[2],
    ];
    if inertial.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "RTN seed conversion produced a non-finite inertial burn",
        ));
    }
    Ok(inertial)
}

/// Coast time from current to target true anomaly (forward propagation).
///
/// Always returns a positive time (forward propagation around the orbit).
pub fn coast_time_to_nu(
    a: f64,
    e: f64,
    nu_current: f64,
    nu_target: f64,
    mu: f64,
) -> LeibnizResult<f64> {
    let elements = [a, e, 0.0, 0.0, 0.0, nu_current];
    validate_bound_elements(&elements, mu)?;
    if !nu_target.is_finite() {
        return Err(LeibnizError::validation(
            "target true anomaly must be finite",
        ));
    }

    let n = (mu / (a * a * a)).sqrt();

    let ea_current = true_anomaly_to_eccentric_anomaly(nu_current, e)?;
    let ea_target = true_anomaly_to_eccentric_anomaly(nu_target, e)?;

    let m_current = ea_current - e * ea_current.sin();
    let m_target = ea_target - e * ea_target.sin();

    let mut delta_m = m_target - m_current;
    if delta_m < 0.0 {
        delta_m += TAU;
    }

    let coast_time = delta_m / n;
    if !coast_time.is_finite() || coast_time < 0.0 {
        return Err(LeibnizError::validation(
            "GVE anomaly conversion produced an invalid coast time",
        ));
    }
    Ok(coast_time)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::math::norm3;

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn rtn_to_inertial_preserves_magnitude() {
        let elements = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.3];
        let dv_rtn = [0.1, 0.2, 0.05];
        let dv_inertial = rtn_to_inertial(&elements, dv_rtn, MU_EARTH).unwrap();

        let mag_rtn = norm3(dv_rtn);
        let mag_inertial = norm3(dv_inertial);
        assert!(
            (mag_rtn - mag_inertial).abs() < 1e-10,
            "magnitude mismatch: {mag_rtn} vs {mag_inertial}"
        );
    }

    #[test]
    fn coast_time_positive_and_reasonable() {
        let a = 7000.0;
        let e = 0.1;
        let period = std::f64::consts::TAU * (a * a * a / MU_EARTH).sqrt();

        // Quarter orbit
        let t = coast_time_to_nu(a, e, 0.0, std::f64::consts::FRAC_PI_2, MU_EARTH).unwrap();
        assert!(t > 0.0);
        assert!(t < period);

        // Nearly full orbit (target just *before* current → wraps around)
        let t_full = coast_time_to_nu(a, e, 0.3, 0.3 - 1e-6, MU_EARTH).unwrap();
        assert!(
            t_full > period * 0.9,
            "expected near-full orbit, got {t_full:.2} vs period {period:.2}"
        );
    }

    #[test]
    fn optimal_burn_sma_prefers_tangential() {
        let elements = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.0];
        let seed = optimal_burn_location(&elements, MU_EARTH, 0, 500.0, 360).unwrap();
        assert!(seed.dv_magnitude > 0.0);
        // For SMA changes, tangential component should dominate
        assert!(seed.dv_rtn[1].abs() > seed.dv_rtn[0].abs());
    }

    #[test]
    fn optimal_burn_inclination_prefers_normal() {
        let elements = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.0];
        let seed = optimal_burn_location(&elements, MU_EARTH, 2, 0.1, 360).unwrap();
        assert!(seed.dv_magnitude > 0.0);
        assert!(seed.dv_rtn[2].abs() > seed.dv_rtn[0].abs());
        assert!(seed.dv_rtn[2].abs() > seed.dv_rtn[1].abs());
    }

    #[test]
    fn multi_element_seed_nonzero() {
        let elements = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.0];
        let targets = vec![(0, 500.0), (2, 0.05)];
        let seed = multi_element_burn_seed(&elements, MU_EARTH, &targets).unwrap();
        assert!(seed.dv_magnitude > 0.0);
    }

    #[test]
    fn vis_viva_agreement_for_sma() {
        // GVE seed for SMA change should roughly agree with vis-viva
        let a = 7000.0;
        let elements = [a, 0.001, 0.5, 1.0, 0.5, 0.0];
        let a_target = 7500.0;
        let delta_a = a_target - a;

        let seed = optimal_burn_location(&elements, MU_EARTH, 0, delta_a, 360).unwrap();

        // vis-viva: Δv ≈ v_new - v_old (tangential at circular velocity)
        let v_old = (MU_EARTH / a).sqrt();
        let v_new = (MU_EARTH * (2.0 / a - 1.0 / a_target)).sqrt();
        let dv_vis_viva = (v_new - v_old).abs();

        // GVE seed should be within 2x of vis-viva for near-circular
        assert!(
            seed.dv_magnitude < 2.0 * dv_vis_viva,
            "GVE seed {:.4} >> vis-viva {:.4}",
            seed.dv_magnitude,
            dv_vis_viva
        );
        assert!(
            seed.dv_magnitude > 0.3 * dv_vis_viva,
            "GVE seed {:.4} << vis-viva {:.4}",
            seed.dv_magnitude,
            dv_vis_viva
        );
    }

    #[test]
    fn gve_seeds_reject_invalid_geometry_without_axes_or_zero_coast() {
        let invalid = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0];
        assert!(optimal_burn_location(&invalid, MU_EARTH, 0, 1.0, 360).is_err());
        assert!(multi_element_burn_seed(&invalid, MU_EARTH, &[(0, 1.0)]).is_err());
        assert!(rtn_to_inertial(&invalid, [1.0, 0.0, 0.0], MU_EARTH).is_err());
        assert!(coast_time_to_nu(0.0, 1.0, 0.0, std::f64::consts::PI, MU_EARTH).is_err());
        assert!(coast_time_to_nu(7000.0, 0.1, 0.0, f64::NAN, MU_EARTH).is_err());
        assert!(
            multi_element_burn_seed(&[7000.0, 0.1, 0.5, 0.0, 0.0, 0.0], MU_EARTH, &[]).is_err()
        );
    }
}
