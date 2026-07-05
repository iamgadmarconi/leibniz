//! Doppler shift, Doppler rate, and receiver tracking limits: the single
//! modem-layer home for Doppler math (C2 shift; the C4 extension is
//! LANDED — rate, analytic range acceleration, rotation-vector
//! extraction, and [`TrackingLimits`]).
//!
//! FROZEN formulas (constants from `comms/link/units.rs`, the single home
//! for `km_to_m` and `SPEED_OF_LIGHT_M_S`):
//!
//! - Shift: `f_rx = f_tx * (1 - range_rate/c)` with positive
//!   `range_rate_km_s` = opening range, so
//!   `doppler_shift_hz = -(f_tx * km_to_m(range_rate_km_s) / c)` is
//!   negative while the range opens.
//! - Rate: the EXACT time derivative of the shift,
//!   `doppler_rate_hz_s = -(f_tx * km_to_m(range_acceleration_km_s2) / c)`,
//!   so an increasingly-opening geometry gives a negative rate.
//! - Range acceleration (fully analytic, NO finite differences):
//!   `rho_ddot = (|v_rel|^2 + dot(r_rel, a_rel) - rho_dot^2) / rho`.
//! - Rotation-vector extraction from a J2000-to-body-fixed
//!   [`FrameTransform`]: the unskew of `Omega = Rdot^T * R`.
//!
//! [`doppler_shift_hz`] itself is bit-frozen C2 code: the single home for
//! the shift formula, inherited unchanged by the rate as its exact time
//! derivative.

use crate::{
    comms::link::units::{SPEED_OF_LIGHT_M_S, km_to_m},
    environment::frames::FrameTransform,
    math::numerics::math::{dot3, mul_mat3, norm3, transpose3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Range below which the relative geometry is considered coincident (km),
/// mirroring `environment/frames/topocentric.rs`: at or below this range
/// the range-direction derivatives are undefined, and the fail-soft
/// convention returns a neutral 0.0 rather than NaN. `pub(crate)`: the
/// single home for the DEGENERATE-range threshold — `comms/crosslink.rs`
/// imports it for its range-rate fail-soft rather than re-declaring it.
pub(crate) const DEGENERATE_RANGE_KM: f64 = 1e-12;

/// First-order Doppler shift `f_rx - f_tx`, Hz:
/// `-(frequency_hz * km_to_m(range_rate_km_s) / c)`.
///
/// FROZEN sign: `f_rx = f_tx * (1 - range_rate/c)` with positive
/// `range_rate_km_s` = opening, so an opening range gives a negative
/// shift.
///
/// Fail-soft neutral (environment convention, like eclipse returning
/// 1.0): returns exactly `0.0` when `frequency_hz` is non-finite or not
/// strictly positive, or when `range_rate_km_s` is non-finite.
pub fn doppler_shift_hz(frequency_hz: f64, range_rate_km_s: f64) -> f64 {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 || !range_rate_km_s.is_finite() {
        return 0.0;
    }
    if range_rate_km_s == 0.0 {
        // Exactly +0.0 (negating the zero product would yield IEEE -0.0).
        return 0.0;
    }
    -(frequency_hz * km_to_m(range_rate_km_s) / SPEED_OF_LIGHT_M_S)
}

/// Range acceleration (second time derivative of the slant range),
/// km/s^2, from the relative position (km), velocity (km/s), and
/// acceleration (km/s^2) — the plan-frozen analytic relative-acceleration
/// projection, NO finite differences.
///
/// Derivation: with `rho = |r_rel|`, the first derivative is
/// `rho_dot = dot(r_rel, v_rel) / rho`. Differentiating once more
/// (product and quotient rule with `d(r_rel)/dt = v_rel` and
/// `d(v_rel)/dt = a_rel`):
///
/// ```text
/// rho_ddot = (dot(v_rel, v_rel) + dot(r_rel, a_rel)) / rho
///            - dot(r_rel, v_rel) * rho_dot / rho^2
///          = (|v_rel|^2 + dot(r_rel, a_rel) - rho_dot^2) / rho
/// ```
///
/// Fail-soft neutral: returns exactly `0.0` when any input component is
/// non-finite or when `rho` is at most [`DEGENERATE_RANGE_KM`] (1e-12 km,
/// mirroring `topocentric.rs`).
pub fn range_acceleration_km_s2(
    r_rel_km: [f64; 3],
    v_rel_km_s: [f64; 3],
    a_rel_km_s2: [f64; 3],
) -> f64 {
    let all_finite = r_rel_km
        .iter()
        .chain(v_rel_km_s.iter())
        .chain(a_rel_km_s2.iter())
        .all(|component| component.is_finite());
    if !all_finite {
        return 0.0;
    }
    let rho = norm3(r_rel_km);
    if rho <= DEGENERATE_RANGE_KM {
        return 0.0;
    }
    let rho_dot = dot3(r_rel_km, v_rel_km_s) / rho;
    (dot3(v_rel_km_s, v_rel_km_s) + dot3(r_rel_km, a_rel_km_s2) - rho_dot * rho_dot) / rho
}

/// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s: the exact time derivative of
/// [`doppler_shift_hz`] under the FROZEN sign convention
/// `f_rx = f_tx * (1 - range_rate/c)`, i.e.
/// `-(frequency_hz * km_to_m(range_acceleration_km_s2) / c)`.
///
/// FROZEN sign: an increasingly-opening geometry (positive range
/// acceleration) gives a strictly negative rate.
///
/// Fail-soft neutral, mirroring the shift's guards exactly: returns
/// exactly `0.0` when `frequency_hz` is non-finite or not strictly
/// positive, or when `range_acceleration_km_s2` is non-finite.
pub fn doppler_rate_hz_s(frequency_hz: f64, range_acceleration_km_s2: f64) -> f64 {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 || !range_acceleration_km_s2.is_finite() {
        return 0.0;
    }
    if range_acceleration_km_s2 == 0.0 {
        // Exactly +0.0 (negating the zero product would yield IEEE -0.0).
        return 0.0;
    }
    -(frequency_hz * km_to_m(range_acceleration_km_s2) / SPEED_OF_LIGHT_M_S)
}

/// Instantaneous rotation vector (rad/s, on J2000 axes) of the rotating
/// frame described by `xf`, the J2000-to-body-fixed transform produced by
/// `environment/frames/orientation.rs::j2000_to_axes_rotation`
/// ([`FrameTransform`] with PUBLIC `rotation` / `rotation_rate` fields).
///
/// Derivation: write `R = xf.rotation` (J2000 -> body-fixed) and
/// `Rdot = xf.rotation_rate`. A body-rest point `x_body` has inertial
/// position `R^T x_body` and inertial velocity `Rdot^T x_body`; equating
/// the velocity with `omega x position` (`Omega` = the skew matrix of
/// `omega`) gives `Omega R^T = Rdot^T`, i.e. `Omega = Rdot^T R`, and the
/// returned vector is the unskew
/// `omega = [Omega[2][1], Omega[0][2], Omega[1][0]]`.
///
/// This is the single home for the extraction: the contact-series loops
/// and `DopplerTrackableConstraint` both call it.
///
/// Fail-soft: the zero vector when `rotation_rate` is `None`
/// (time-independent axes) or when any extracted entry is non-finite.
pub fn rotation_vector_j2000(xf: &FrameTransform) -> [f64; 3] {
    let Some(rotation_rate) = xf.rotation_rate else {
        return [0.0; 3];
    };
    let omega_skew = mul_mat3(transpose3(rotation_rate), xf.rotation);
    let omega = [omega_skew[2][1], omega_skew[0][2], omega_skew[1][0]];
    if omega.iter().any(|entry| !entry.is_finite()) {
        return [0.0; 3];
    }
    omega
}

/// Receiver tracking-loop limits (C4): absolute Doppler and Doppler-rate
/// bounds the receiver can track; `None` disables that bound.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackingLimits {
    /// Maximum trackable absolute Doppler shift, Hz; `None` = unbounded.
    pub max_abs_doppler_hz: Option<f64>,
    /// Maximum trackable absolute Doppler rate, Hz/s; `None` =
    /// unbounded.
    pub max_abs_doppler_rate_hz_s: Option<f64>,
}

impl TrackingLimits {
    /// Validate the limits: every present limit must be finite and
    /// strictly positive, and at least one limit must be present
    /// (otherwise the constraint would gate nothing).
    pub fn validate(&self) -> LeibnizResult<()> {
        for (limit, field) in [
            (self.max_abs_doppler_hz, "max_abs_doppler_hz"),
            (self.max_abs_doppler_rate_hz_s, "max_abs_doppler_rate_hz_s"),
        ] {
            if let Some(value) = limit
                && (!value.is_finite() || value <= 0.0)
            {
                return Err(LeibnizError::validation(format!(
                    "tracking limits {field} must be finite and > 0, got {value}"
                )));
            }
        }
        if self.max_abs_doppler_hz.is_none() && self.max_abs_doppler_rate_hz_s.is_none() {
            return Err(LeibnizError::validation(
                "tracking limits must set at least one of max_abs_doppler_hz and \
                 max_abs_doppler_rate_hz_s",
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::math::{scale3, sub3};

    const F_HZ: f64 = 8.425e9;
    const C_M_S: f64 = 299_792_458.0;

    fn assert_rel(got: f64, expected: f64, tol: f64, what: &str) {
        let rel = ((got - expected) / expected).abs();
        assert!(
            rel <= tol,
            "{what}: got {got}, expected {expected}, relative error {rel}"
        );
    }

    #[test]
    fn doppler_sign_convention_frozen() {
        // Positive range rate (opening) gives a strictly negative shift.
        assert!(doppler_shift_hz(8.425e9, 7.5) < 0.0);
        // Negative range rate (closing) gives a strictly positive shift.
        assert!(doppler_shift_hz(8.425e9, -7.5) > 0.0);
        // Zero range rate gives exactly 0.0 (bit-exact, not -0.0).
        assert_eq!(doppler_shift_hz(8.425e9, 0.0).to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn doppler_closed_form() {
        // Raw-f64 recompute of the closed form (about -2.1076e5 Hz).
        let expected = -(8.425e9 * 7500.0 / 299_792_458.0);
        let got = doppler_shift_hz(8.425e9, 7.5);
        let rel = ((got - expected) / expected).abs();
        assert!(
            rel <= 1e-12,
            "got {got}, expected {expected}, relative error {rel}"
        );
    }

    #[test]
    fn doppler_fail_soft() {
        // Degenerate frequency: NaN / infinite / zero / negative.
        for bad_frequency_hz in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -8.425e9] {
            assert_eq!(
                doppler_shift_hz(bad_frequency_hz, 7.5).to_bits(),
                0.0_f64.to_bits(),
                "frequency {bad_frequency_hz}"
            );
        }
        // Degenerate range rate: NaN / infinite.
        for bad_range_rate_km_s in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                doppler_shift_hz(8.425e9, bad_range_rate_km_s).to_bits(),
                0.0_f64.to_bits(),
                "range rate {bad_range_rate_km_s}"
            );
        }
    }

    // -----------------------------------------------------------------
    // C4: Doppler rate, range acceleration, rotation vector, limits
    // -----------------------------------------------------------------

    /// MILESTONE KEY TEST (plan tolerance 1e-12 relative): circular
    /// two-body orbit over a fixed inertial station, pure closed form.
    /// The production shift (`doppler_shift_hz` of the projected range
    /// rate) and the production rate (`doppler_rate_hz_s` of
    /// `range_acceleration_km_s2`) must match the INDEPENDENT trig closed
    /// forms
    /// `rho = sqrt(R0^2 + Rs^2 - 2 R0 Rs cos(theta))`,
    /// `rho_dot = R0 Rs n sin(theta) / rho`,
    /// `rho_ddot = (R0 Rs n^2 cos(theta) - rho_dot^2) / rho`
    /// within 1e-12 relative each.
    #[test]
    fn circular_two_body_over_inertial_station_closed_form() {
        const R0_KM: f64 = 7000.0;
        const RS_KM: f64 = 6378.137;
        const MU_KM3_S2: f64 = 398600.4418;
        let n_rad_s = (MU_KM3_S2 / (R0_KM * R0_KM * R0_KM)).sqrt();
        let station_km = [RS_KM, 0.0, 0.0];

        for theta_rad in [0.1, 0.5, 1.0, 2.0, 3.0] {
            let (s, c) = f64::sin_cos(theta_rad);
            let r_sc = [R0_KM * c, R0_KM * s, 0.0];
            let v_sc = [-R0_KM * n_rad_s * s, R0_KM * n_rad_s * c, 0.0];
            let a_sc = scale3(r_sc, -(n_rad_s * n_rad_s));
            // Station at rest: relative vectors are the spacecraft's.
            let r_rel = sub3(r_sc, station_km);
            let rho = norm3(r_rel);

            // Production path.
            let shift_hz = doppler_shift_hz(F_HZ, dot3(r_rel, v_sc) / rho);
            let rate_hz_s = doppler_rate_hz_s(F_HZ, range_acceleration_km_s2(r_rel, v_sc, a_sc));

            // INDEPENDENT trig closed forms.
            let rho_trig = (R0_KM * R0_KM + RS_KM * RS_KM - 2.0 * R0_KM * RS_KM * c).sqrt();
            let rho_dot_trig = R0_KM * RS_KM * n_rad_s * s / rho_trig;
            let rho_ddot_trig =
                (R0_KM * RS_KM * n_rad_s * n_rad_s * c - rho_dot_trig * rho_dot_trig) / rho_trig;
            let expected_shift_hz = -(F_HZ * rho_dot_trig * 1000.0 / C_M_S);
            let expected_rate_hz_s = -(F_HZ * rho_ddot_trig * 1000.0 / C_M_S);

            assert_rel(
                shift_hz,
                expected_shift_hz,
                1e-12,
                &format!("shift at theta {theta_rad}"),
            );
            assert_rel(
                rate_hz_s,
                expected_rate_hz_s,
                1e-12,
                &format!("rate at theta {theta_rad}"),
            );
        }

        // At theta exactly 0 the relative velocity is purely tangential:
        // the shift is exactly +0.0 (bit-exact).
        let r_rel0 = sub3([R0_KM, 0.0, 0.0], station_km);
        let v0 = [0.0, R0_KM * n_rad_s, 0.0];
        assert_eq!(
            doppler_shift_hz(F_HZ, dot3(r_rel0, v0) / norm3(r_rel0)).to_bits(),
            0.0_f64.to_bits()
        );
    }

    /// MILESTONE KEY TEST (sign convention): the rate is the exact time
    /// derivative of the frozen C2 shift, so its sign equals the NEGATED
    /// sign of `rho_ddot` — an increasingly-opening geometry gives a
    /// strictly negative rate. (Extends, never modifies, the frozen C2
    /// shift-sign tests above.)
    #[test]
    fn doppler_rate_sign_convention_frozen() {
        // Raw positive/negative range acceleration.
        assert!(doppler_rate_hz_s(F_HZ, 0.025) < 0.0);
        assert!(doppler_rate_hz_s(F_HZ, -0.025) > 0.0);

        // Constructed geometry through the production projection:
        // transverse flyby at closest approach (rho_ddot > 0 -> rate < 0).
        let rho_ddot_transverse =
            range_acceleration_km_s2([1000.0, 0.0, 0.0], [0.0, 5.0, 0.0], [0.0; 3]);
        assert!(rho_ddot_transverse > 0.0);
        assert!(doppler_rate_hz_s(F_HZ, rho_ddot_transverse) < 0.0);

        // Purely inward relative acceleration (rho_ddot < 0 -> rate > 0).
        let rho_ddot_inward =
            range_acceleration_km_s2([1000.0, 0.0, 0.0], [0.0, 0.0, 0.0], [-1.0e-3, 0.0, 0.0]);
        assert!(rho_ddot_inward < 0.0);
        assert!(doppler_rate_hz_s(F_HZ, rho_ddot_inward) > 0.0);

        // Exactly zero acceleration gives exactly +0.0 (bit-exact, the
        // same +0.0 note as the shift).
        assert_eq!(doppler_rate_hz_s(F_HZ, 0.0).to_bits(), 0.0_f64.to_bits());
    }

    /// Force-free straight line (the flyby geometry): with zero relative
    /// acceleration, `rho_ddot = vy^2 * h^2 / rho^3` exactly.
    #[test]
    fn force_free_straight_line_flyby() {
        const H_KM: f64 = 1000.0;
        const VY_KM_S: f64 = 5.0;
        for y_km in [-3000.0, -1000.0, -250.0, 0.0, 250.0, 1000.0, 3000.0] {
            let got = range_acceleration_km_s2([H_KM, y_km, 0.0], [0.0, VY_KM_S, 0.0], [0.0; 3]);
            let rho = (H_KM * H_KM + y_km * y_km).sqrt();
            let expected = VY_KM_S * VY_KM_S * H_KM * H_KM / (rho * rho * rho);
            assert_rel(got, expected, 1e-12, &format!("rho_ddot at y {y_km} km"));
        }
    }

    /// The analytic uniformly-rotating body-fixed sxform (body-fixed ->
    /// J2000) from the `comms/contacts.rs` `RotatingSpice` test stub:
    /// `[[R, 0], [Rdot, R]]` with `R = Rz(omega * et)`.
    fn rotating_sxform(omega_rad_s: f64, et: f64) -> [[f64; 6]; 6] {
        let (s, c) = (omega_rad_s * et).sin_cos();
        let w = omega_rad_s;
        [
            [c, -s, 0.0, 0.0, 0.0, 0.0],
            [s, c, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [-w * s, -w * c, 0.0, c, -s, 0.0],
            [w * c, -w * s, 0.0, s, c, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ]
    }

    /// `rotation_vector_j2000` recovers `[0, 0, omega]` (1e-15 absolute)
    /// from the J2000-to-body transform — `from_sxform` of the analytic
    /// uniformly-rotating matrix inverted exactly like
    /// `j2000_to_axes_rotation` does.
    #[test]
    fn rotation_vector_recovers_uniform_rotation() {
        const OMEGA_RAD_S: f64 = 1.0e-4;
        for et in [0.0, 1000.0, 12_345.6, 50_000.0] {
            let xf = FrameTransform::from_sxform(&rotating_sxform(OMEGA_RAD_S, et)).inverse();
            let omega = rotation_vector_j2000(&xf);
            assert!(omega[0].abs() <= 1e-15, "et {et}: omega_x {}", omega[0]);
            assert!(omega[1].abs() <= 1e-15, "et {et}: omega_y {}", omega[1]);
            assert!(
                (omega[2] - OMEGA_RAD_S).abs() <= 1e-15,
                "et {et}: omega_z {}",
                omega[2]
            );
        }
    }

    /// Identity sxform (zero rate block -> `rotation_rate` `None`) gives
    /// exact zeros; a non-finite rate block is fail-soft zeros.
    #[test]
    fn rotation_vector_identity_and_fail_soft() {
        let mut identity6 = [[0.0; 6]; 6];
        for (i, row) in identity6.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        let xf = FrameTransform::from_sxform(&identity6);
        assert!(xf.rotation_rate.is_none());
        for entry in rotation_vector_j2000(&xf) {
            assert_eq!(entry.to_bits(), 0.0_f64.to_bits());
        }

        let poisoned = FrameTransform {
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            rotation_rate: Some([[f64::NAN; 3]; 3]),
            translation: None,
        };
        for entry in rotation_vector_j2000(&poisoned) {
            assert_eq!(entry.to_bits(), 0.0_f64.to_bits());
        }
    }

    /// Fail-soft: non-finite components and sub-1e-12 ranges give exactly
    /// 0.0 (bit-exact) from the range-acceleration helper.
    #[test]
    fn range_acceleration_fail_soft() {
        let r = [7000.0, 0.0, 0.0];
        let v = [0.0, 7.5, 0.0];
        let a = [-8.0e-3, 0.0, 0.0];
        // Sanity: the healthy case is nonzero.
        assert!(range_acceleration_km_s2(r, v, a) != 0.0);

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                range_acceleration_km_s2([bad, 0.0, 0.0], v, a).to_bits(),
                0.0_f64.to_bits(),
                "r component {bad}"
            );
            assert_eq!(
                range_acceleration_km_s2(r, [0.0, bad, 0.0], a).to_bits(),
                0.0_f64.to_bits(),
                "v component {bad}"
            );
            assert_eq!(
                range_acceleration_km_s2(r, v, [0.0, 0.0, bad]).to_bits(),
                0.0_f64.to_bits(),
                "a component {bad}"
            );
        }

        // Degenerate range: zero, below, and exactly at the 1e-12 km
        // threshold ("at most") are all fail-soft 0.0.
        for degenerate_r in [[0.0; 3], [1.0e-13, 0.0, 0.0], [1.0e-12, 0.0, 0.0]] {
            assert_eq!(
                range_acceleration_km_s2(degenerate_r, v, a).to_bits(),
                0.0_f64.to_bits(),
                "range {:?}",
                degenerate_r
            );
        }
    }

    /// The rate's frequency guards mirror the shift exactly (NaN,
    /// infinite, zero, negative frequencies give 0.0), and non-finite
    /// accelerations are fail-soft 0.0.
    #[test]
    fn doppler_rate_fail_soft_mirrors_shift() {
        for bad_frequency_hz in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -8.425e9] {
            assert_eq!(
                doppler_rate_hz_s(bad_frequency_hz, 0.025).to_bits(),
                0.0_f64.to_bits(),
                "frequency {bad_frequency_hz}"
            );
        }
        for bad_accel in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                doppler_rate_hz_s(F_HZ, bad_accel).to_bits(),
                0.0_f64.to_bits(),
                "acceleration {bad_accel}"
            );
        }
    }

    /// Tracking limits: present limits must be finite and strictly
    /// positive; at least one limit must be present.
    #[test]
    fn tracking_limits_validation() {
        // Accept: each single limit and both together.
        for limits in [
            TrackingLimits {
                max_abs_doppler_hz: Some(1.0e5),
                max_abs_doppler_rate_hz_s: None,
            },
            TrackingLimits {
                max_abs_doppler_hz: None,
                max_abs_doppler_rate_hz_s: Some(200.0),
            },
            TrackingLimits {
                max_abs_doppler_hz: Some(1.0e5),
                max_abs_doppler_rate_hz_s: Some(200.0),
            },
        ] {
            limits.validate().expect("limits should validate");
        }

        // Reject: no limit present (error names both fields).
        let msg = TrackingLimits {
            max_abs_doppler_hz: None,
            max_abs_doppler_rate_hz_s: None,
        }
        .validate()
        .expect_err("empty limits must be rejected")
        .to_string();
        assert!(msg.contains("max_abs_doppler_hz"), "message '{msg}'");
        assert!(msg.contains("max_abs_doppler_rate_hz_s"), "message '{msg}'");

        // Reject: zero / negative / non-finite values name the field.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let msg = TrackingLimits {
                max_abs_doppler_hz: Some(bad),
                max_abs_doppler_rate_hz_s: None,
            }
            .validate()
            .expect_err("bad shift limit must be rejected")
            .to_string();
            assert!(msg.contains("max_abs_doppler_hz"), "message '{msg}'");

            let msg = TrackingLimits {
                max_abs_doppler_hz: None,
                max_abs_doppler_rate_hz_s: Some(bad),
            }
            .validate()
            .expect_err("bad rate limit must be rejected")
            .to_string();
            assert!(msg.contains("max_abs_doppler_rate_hz_s"), "message '{msg}'");
        }
    }
}
