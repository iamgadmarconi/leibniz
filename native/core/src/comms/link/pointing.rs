//! Attitude-driven antenna pointing (C9): the off-boresight angle of a
//! body-mounted antenna under a sampled attitude, and the resulting
//! gain-pattern pointing loss injected into the frozen C1 chain seam.
//!
//! FROZEN conventions: antenna frame `{position_b, boresight_b,
//! reference_b}` body-frame unit vectors; quaternions scalar-first
//! Hamilton `[qw, qx, qy, qz]`, body-to-inertial (`v_I = C_BI(q) v_B`),
//! single home `math/numerics/quaternion.rs` (never a second quaternion
//! implementation); all dB math via the `comms/link/units.rs` helpers;
//! time is TDB `et` seconds past J2000. The off-boresight angle is the
//! angle between the attitude-rotated body boresight and the link
//! line-of-sight, in `[0, pi]`.

use core::f64::consts::PI;
use std::sync::Arc;

use crate::{
    analysis::adcs::AttitudeSource,
    comms::link::pattern::GainPattern,
    math::numerics::{
        math::{cross3, dot3, norm3},
        quaternion::{Quat, quat_rotate},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_unit_quat, require_unit_vec3},
    },
};

/// Below this vector norm no direction can be derived from a vector and
/// [`off_boresight_rad`] rejects the geometry.
const DEGENERATE_NORM: f64 = 1e-12;

/// Which end of the unidirectional link carries the attitude-driven
/// spacecraft antenna (the other end keeps ideal pointing).
///
/// FROZEN direction convention: uplink = ground to space, downlink =
/// space to ground — so on a downlink the spacecraft transmits and the
/// pointed end is [`PointedEnd::Transmit`]; on an uplink the spacecraft
/// receives and the pointed end is [`PointedEnd::Receive`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointedEnd {
    /// The spacecraft antenna is the transmit end (e.g. downlink).
    Transmit,
    /// The spacecraft antenna is the receive end (e.g. uplink).
    Receive,
}

/// Angle (rad, in `[0, pi]`) between the antenna boresight — the body
/// vector `boresight_b` rotated into inertial axes by the body-to-inertial
/// quaternion `q_bi` (`quat_rotate`, quaternion single home) — and the
/// inertial line-of-sight direction `los_i`.
///
/// Uses the numerically robust `atan2(|u x los|, u . los)` form (the same
/// form as the `analysis/adcs/pointing.rs` `InertialDirection` metric),
/// which is scale-invariant: `los_i` need not be a unit vector.
///
/// Returns an error when the attitude is non-finite or non-unit, the
/// boresight is non-finite or non-unit, the line of sight is non-finite or
/// degenerate, or an intermediate calculation overflows. Invalid geometry is
/// never substituted with a physical angle because `PI` can select a real
/// tabulated back lobe.
pub fn off_boresight_rad(q_bi: Quat, boresight_b: [f64; 3], los_i: [f64; 3]) -> LeibnizResult<f64> {
    require_unit_quat(q_bi, "link pointing q_bi")?;
    require_unit_vec3(boresight_b, "link pointing boresight_b")?;
    if los_i.iter().any(|component| !component.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "link pointing los_i components must be finite, got {los_i:?}"
        )));
    }
    let los_norm = norm3(los_i);
    if !los_norm.is_finite() || los_norm <= DEGENERATE_NORM {
        return Err(LeibnizError::validation(format!(
            "link pointing los_i must have finite norm greater than {DEGENERATE_NORM}, got {los_norm}"
        )));
    }
    let u = quat_rotate(q_bi, boresight_b);
    let u_norm = norm3(u);
    if !u_norm.is_finite() || u_norm <= DEGENERATE_NORM {
        return Err(LeibnizError::runtime(format!(
            "link pointing rotated boresight must have finite norm greater than {DEGENERATE_NORM}, got {u_norm}"
        )));
    }
    let cross_norm = norm3(cross3(u, los_i));
    let dot = dot3(u, los_i);
    if !cross_norm.is_finite() || !dot.is_finite() {
        return Err(LeibnizError::runtime(format!(
            "link pointing angle intermediates must be finite, got cross norm {cross_norm} and dot product {dot}"
        )));
    }
    let theta = cross_norm.atan2(dot);
    if !theta.is_finite() || !(0.0..=PI).contains(&theta) {
        return Err(LeibnizError::runtime(format!(
            "link pointing produced invalid off-boresight angle {theta} rad"
        )));
    }
    Ok(theta)
}

/// Pointing loss (dB) of a gain pattern at the given off-boresight angle:
/// the boresight gain minus the gain at the angle,
/// `pattern.gain_dbi(0.0, f) - pattern.gain_dbi(off_boresight_rad, f)`.
///
/// Both gain evaluations and the subtraction are fallible; successful losses
/// are always finite. Negative finite values remain valid for tabulated
/// patterns whose off-axis gain exceeds their nominal boresight gain.
pub fn pointing_loss_db(
    pattern: &GainPattern,
    off_boresight_rad: f64,
    frequency_hz: f64,
) -> LeibnizResult<f64> {
    let boresight_gain_dbi = pattern.gain_dbi(0.0, frequency_hz)?;
    let off_axis_gain_dbi = pattern.gain_dbi(off_boresight_rad, frequency_hz)?;
    let loss_db = boresight_gain_dbi - off_axis_gain_dbi;
    if !loss_db.is_finite() {
        return Err(LeibnizError::runtime(format!(
            "pointing loss produced non-finite value {loss_db} dB from boresight gain {boresight_gain_dbi} dBi and off-axis gain {off_axis_gain_dbi} dBi"
        )));
    }
    Ok(loss_db)
}

/// Attitude-driven spacecraft-antenna pointing: an [`AttitudeSource`]
/// sampled per instant, the body-frame antenna boresight, and which link
/// end the pointed antenna occupies.
#[derive(Debug, Clone)]
pub struct AttitudePointing {
    /// Post-hoc attitude samples (body-to-inertial per epoch).
    source: Arc<dyn AttitudeSource>,
    /// Antenna boresight direction in the body frame (unit vector per the
    /// FROZEN antenna-frame convention).
    boresight_b: [f64; 3],
    /// Which link end the pointed spacecraft antenna occupies.
    end: PointedEnd,
}

impl AttitudePointing {
    /// New attitude-driven pointing description.
    ///
    /// `boresight_b` must be finite and unit within 1e-9 (the FROZEN
    /// antenna-frame convention, the same tolerance as the
    /// `mission/comms.rs` antenna vectors); violations are validation
    /// errors naming the field.
    pub fn new(
        source: Arc<dyn AttitudeSource>,
        boresight_b: [f64; 3],
        end: PointedEnd,
    ) -> LeibnizResult<Self> {
        require_unit_vec3(boresight_b, "attitude pointing boresight_b")?;
        Ok(Self {
            source,
            boresight_b,
            end,
        })
    }

    /// The attitude source sampled per instant.
    pub fn source(&self) -> &Arc<dyn AttitudeSource> {
        &self.source
    }

    /// Antenna boresight direction in the body frame.
    pub fn boresight_b(&self) -> [f64; 3] {
        self.boresight_b
    }

    /// Which link end the pointed spacecraft antenna occupies.
    pub fn end(&self) -> PointedEnd {
        self.end
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::math::numerics::quaternion::{QUAT_IDENTITY, quat_from_axis_angle};

    /// Fixed-attitude mock: this package codes against the frozen
    /// [`AttitudeSource`] trait only (never `TelemetryAttitudeSource`).
    #[derive(Debug)]
    struct MockAttitudeSource {
        q_bi: Quat,
    }

    impl AttitudeSource for MockAttitudeSource {
        fn attitude_at(&self, _epoch_et_s: f64) -> LeibnizResult<Quat> {
            Ok(self.q_bi)
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    fn mock_source() -> Arc<dyn AttitudeSource> {
        Arc::new(MockAttitudeSource {
            q_bi: QUAT_IDENTITY,
        })
    }

    #[test]
    fn off_boresight_closed_forms() {
        let boresight_b = [0.0, 0.0, 1.0];
        // Identity attitude: the boresight stays +z in inertial axes.
        assert!(
            off_boresight_rad(QUAT_IDENTITY, boresight_b, [0.0, 0.0, 5.0])
                .expect("valid aligned pointing")
                .abs()
                <= 1e-15,
            "aligned los must give 0.0"
        );
        let quarter = off_boresight_rad(QUAT_IDENTITY, boresight_b, [3.0, 0.0, 0.0])
            .expect("valid perpendicular pointing");
        assert!(
            (quarter - FRAC_PI_2).abs() <= 1e-12,
            "perpendicular los: got {quarter}, expected pi/2"
        );
        let opposite = off_boresight_rad(QUAT_IDENTITY, boresight_b, [0.0, 0.0, -2.0])
            .expect("valid opposite pointing");
        assert!(
            (opposite - PI).abs() <= 1e-12,
            "anti-parallel los: got {opposite}, expected pi"
        );

        // A 90-degree attitude rotation about x maps body +z onto
        // inertial -y (right-handed, body-to-inertial), moving the angle
        // accordingly: the -y los is now aligned, the +z los is now
        // perpendicular.
        let q_bi = quat_from_axis_angle([1.0, 0.0, 0.0], FRAC_PI_2).expect("axis-angle quat");
        let aligned =
            off_boresight_rad(q_bi, boresight_b, [0.0, -4.0, 0.0]).expect("valid rotated pointing");
        assert!(
            aligned.abs() <= 1e-12,
            "rotated boresight vs -y los: got {aligned}, expected 0.0"
        );
        let perpendicular =
            off_boresight_rad(q_bi, boresight_b, [0.0, 0.0, 5.0]).expect("valid rotated pointing");
        assert!(
            (perpendicular - FRAC_PI_2).abs() <= 1e-12,
            "rotated boresight vs +z los: got {perpendicular}, expected pi/2"
        );
    }

    #[test]
    fn attitude_pointing_rejects_invalid_attitude_or_los_instead_of_substituting_pi() {
        let boresight_b = [0.0, 0.0, 1.0];
        let los_i = [1.0, 0.0, 0.0];
        // Non-finite attitude is an error rather than a physical PI sample.
        for component in 0..4 {
            let mut q_bi = QUAT_IDENTITY;
            q_bi[component] = f64::NAN;
            assert!(off_boresight_rad(q_bi, boresight_b, los_i).is_err());
        }
        // Finite non-unit attitudes are rejected too.
        assert!(off_boresight_rad([2.0, 0.0, 0.0, 0.0], boresight_b, los_i).is_err());
        assert!(off_boresight_rad([0.0; 4], boresight_b, los_i).is_err());

        // Invalid boresight / line-of-sight components never become PI.
        for component in 0..3 {
            let mut bad_boresight = boresight_b;
            bad_boresight[component] = f64::NAN;
            assert!(off_boresight_rad(QUAT_IDENTITY, bad_boresight, los_i).is_err());
            let mut bad_los = los_i;
            bad_los[component] = f64::NAN;
            assert!(off_boresight_rad(QUAT_IDENTITY, boresight_b, bad_los).is_err());
        }
        assert!(off_boresight_rad(QUAT_IDENTITY, boresight_b, [1e-13, 0.0, 0.0]).is_err());
        assert!(off_boresight_rad(QUAT_IDENTITY, [0.0; 3], los_i).is_err());
        assert!(off_boresight_rad(QUAT_IDENTITY, boresight_b, [1e300; 3]).is_err());
    }

    #[test]
    fn pointing_loss_matches_pattern_rolloff() {
        let pattern = GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: 0.05,
        };
        // Frozen C0 Gaussian oracle: exactly -3 dB at half the HPBW.
        assert_eq!(
            pointing_loss_db(&pattern, 0.025, 8.425e9).expect("valid pointing loss"),
            3.0
        );
        assert_eq!(
            pointing_loss_db(&pattern, 0.0, 8.425e9).expect("valid pointing loss"),
            0.0
        );
    }

    #[test]
    fn pointing_loss_rejects_invalid_or_overflowing_gain() {
        let parabolic = GainPattern::Parabolic {
            diameter_m: 34.0,
            aperture_efficiency: 0.7,
        };
        for bad_frequency_hz in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(pointing_loss_db(&parabolic, 0.01, bad_frequency_hz).is_err());
        }
        assert!(
            pointing_loss_db(&parabolic, 0.001, 8.425e9)
                .expect("valid pointing loss")
                .is_finite()
        );

        let gaussian = GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: 0.05,
        };
        assert!(pointing_loss_db(&gaussian, f64::NAN, 8.425e9).is_err());
        assert!(pointing_loss_db(&gaussian, -0.1, 8.425e9).is_err());
        assert!(pointing_loss_db(&gaussian, PI + 0.1, 8.425e9).is_err());

        let overflowing = GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: f64::MIN_POSITIVE,
        };
        assert!(pointing_loss_db(&overflowing, PI, 8.425e9).is_err());
    }

    #[test]
    fn attitude_pointing_rejects_non_unit_boresight() {
        // Norm 1.01: outside the 1e-9 unit tolerance.
        let err = AttitudePointing::new(mock_source(), [1.01, 0.0, 0.0], PointedEnd::Transmit)
            .expect_err("norm-1.01 boresight must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("boresight"),
            "message '{msg}' should name boresight"
        );
        // NaN component.
        let err = AttitudePointing::new(mock_source(), [f64::NAN, 0.0, 0.0], PointedEnd::Receive)
            .expect_err("NaN boresight must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("boresight"),
            "message '{msg}' should name boresight"
        );
        // Happy path: getters echo the constructor inputs.
        let source = mock_source();
        let pointing =
            AttitudePointing::new(Arc::clone(&source), [0.0, 0.0, 1.0], PointedEnd::Transmit)
                .expect("unit boresight should build");
        assert_eq!(pointing.boresight_b(), [0.0, 0.0, 1.0]);
        assert_eq!(pointing.end(), PointedEnd::Transmit);
        assert!(Arc::ptr_eq(pointing.source(), &source));
        // The clone shares the same source (Arc clone).
        let clone = pointing.clone();
        assert!(Arc::ptr_eq(clone.source(), pointing.source()));
        assert_eq!(clone.end(), PointedEnd::Transmit);
    }
}
