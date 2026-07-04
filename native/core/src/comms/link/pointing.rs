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
    mission::attitude::validate_unit_vector,
    runtime::errors::LeibnizResult,
};

/// Below this vector norm no direction can be derived from a vector and
/// [`off_boresight_rad`] fails soft to `PI` (maximally off-boresight).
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
/// Fail-soft, never panics, never NaN: if any input component is
/// non-finite, or `norm3(los_i)` is at most 1e-12, or the rotated
/// boresight norm is at most 1e-12, this returns `PI` — maximally
/// off-boresight, the fail-safe no-access direction (mirroring the
/// `GainPattern::gain_dbi` negative-infinity style).
pub fn off_boresight_rad(q_bi: Quat, boresight_b: [f64; 3], los_i: [f64; 3]) -> f64 {
    if q_bi
        .iter()
        .chain(boresight_b.iter())
        .chain(los_i.iter())
        .any(|component| !component.is_finite())
    {
        return PI;
    }
    if norm3(los_i) <= DEGENERATE_NORM {
        return PI;
    }
    let u = quat_rotate(q_bi, boresight_b);
    if norm3(u) <= DEGENERATE_NORM {
        return PI;
    }
    let theta = norm3(cross3(u, los_i)).atan2(dot3(u, los_i));
    // Belt-and-braces: finite-but-huge components can overflow through the
    // cross product into NaN; the contract is never-NaN, so fail soft.
    if theta.is_nan() { PI } else { theta }
}

/// Pointing loss (dB) of a gain pattern at the given off-boresight angle:
/// the boresight gain minus the gain at the angle,
/// `pattern.gain_dbi(0.0, f) - pattern.gain_dbi(off_boresight_rad, f)`.
///
/// Pure, never panics, never NaN (the same fail-soft contract as the
/// sibling [`off_boresight_rad`]); the dB values come from the pattern's
/// dBi surface (dB math single home `comms/link/units.rs`). The value can
/// be NON-FINITE for patterns whose off-axis gain is negative infinity
/// (the `GainPattern::gain_dbi` fail-safe, e.g. a non-finite angle): the
/// loss is then positive infinity — the link can never close. When BOTH
/// gain terms are negative infinity (e.g. a `Parabolic` pattern with a
/// non-finite or non-positive frequency, where `gain_dbi` fails safe for
/// every angle), the raw subtraction would be NaN; that case is guarded
/// to positive infinity too — no gain anywhere means the link can never
/// close.
pub fn pointing_loss_db(pattern: &GainPattern, off_boresight_rad: f64, frequency_hz: f64) -> f64 {
    let loss_db =
        pattern.gain_dbi(0.0, frequency_hz) - pattern.gain_dbi(off_boresight_rad, frequency_hz);
    // Negative infinity minus negative infinity is NaN (both gains hit the
    // gain_dbi fail-safe); the contract is never-NaN, so fail safe to the
    // no-closure direction.
    if loss_db.is_nan() {
        f64::INFINITY
    } else {
        loss_db
    }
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
        validate_unit_vector(boresight_b, "attitude pointing boresight_b")?;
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
            off_boresight_rad(QUAT_IDENTITY, boresight_b, [0.0, 0.0, 5.0]).abs() <= 1e-15,
            "aligned los must give 0.0"
        );
        let quarter = off_boresight_rad(QUAT_IDENTITY, boresight_b, [3.0, 0.0, 0.0]);
        assert!(
            (quarter - FRAC_PI_2).abs() <= 1e-12,
            "perpendicular los: got {quarter}, expected pi/2"
        );
        let opposite = off_boresight_rad(QUAT_IDENTITY, boresight_b, [0.0, 0.0, -2.0]);
        assert!(
            (opposite - PI).abs() <= 1e-12,
            "anti-parallel los: got {opposite}, expected pi"
        );

        // A 90-degree attitude rotation about x maps body +z onto
        // inertial -y (right-handed, body-to-inertial), moving the angle
        // accordingly: the -y los is now aligned, the +z los is now
        // perpendicular.
        let q_bi = quat_from_axis_angle([1.0, 0.0, 0.0], FRAC_PI_2).expect("axis-angle quat");
        let aligned = off_boresight_rad(q_bi, boresight_b, [0.0, -4.0, 0.0]);
        assert!(
            aligned.abs() <= 1e-12,
            "rotated boresight vs -y los: got {aligned}, expected 0.0"
        );
        let perpendicular = off_boresight_rad(q_bi, boresight_b, [0.0, 0.0, 5.0]);
        assert!(
            (perpendicular - FRAC_PI_2).abs() <= 1e-12,
            "rotated boresight vs +z los: got {perpendicular}, expected pi/2"
        );
    }

    #[test]
    fn off_boresight_fail_soft_degenerate() {
        let boresight_b = [0.0, 0.0, 1.0];
        let los_i = [1.0, 0.0, 0.0];
        // NaN in any quaternion component.
        for component in 0..4 {
            let mut q_bi = QUAT_IDENTITY;
            q_bi[component] = f64::NAN;
            assert_eq!(
                off_boresight_rad(q_bi, boresight_b, los_i),
                PI,
                "NaN q_bi[{component}]"
            );
        }
        // NaN in any boresight / los component.
        for component in 0..3 {
            let mut bad_boresight = boresight_b;
            bad_boresight[component] = f64::NAN;
            assert_eq!(
                off_boresight_rad(QUAT_IDENTITY, bad_boresight, los_i),
                PI,
                "NaN boresight[{component}]"
            );
            let mut bad_los = los_i;
            bad_los[component] = f64::NAN;
            assert_eq!(
                off_boresight_rad(QUAT_IDENTITY, boresight_b, bad_los),
                PI,
                "NaN los[{component}]"
            );
        }
        // A los of norm 1e-13 (below the 1e-12 floor) fails soft to PI.
        assert_eq!(
            off_boresight_rad(QUAT_IDENTITY, boresight_b, [1e-13, 0.0, 0.0]),
            PI
        );
        // A zero boresight (rotated norm 0) fails soft to PI.
        assert_eq!(off_boresight_rad(QUAT_IDENTITY, [0.0; 3], los_i), PI);
        // Adversarial grid: never NaN, whatever the components.
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            1e-300,
            1e300,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for &a in &values {
            for &b in &values {
                let theta = off_boresight_rad([a, b, a, b], [b, a, b], [a, b, 1.0]);
                assert!(!theta.is_nan(), "a = {a}, b = {b}: got NaN");
            }
        }
    }

    #[test]
    fn pointing_loss_matches_pattern_rolloff() {
        let pattern = GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: 0.05,
        };
        // Frozen C0 Gaussian oracle: exactly -3 dB at half the HPBW.
        assert_eq!(pointing_loss_db(&pattern, 0.025, 8.425e9), 3.0);
        assert_eq!(pointing_loss_db(&pattern, 0.0, 8.425e9), 0.0);
    }

    /// Never-NaN contract: when BOTH gain terms hit the `gain_dbi`
    /// fail-safe negative infinity — a `Parabolic` pattern with a
    /// non-finite or non-positive frequency — the raw subtraction would be
    /// NaN; the loss must instead fail safe to positive infinity (no
    /// closure). A non-finite ANGLE (off-axis gain negative infinity, peak
    /// gain finite) stays positive infinity through plain arithmetic.
    #[test]
    fn pointing_loss_never_nan_fails_safe_to_infinity() {
        let parabolic = GainPattern::Parabolic {
            diameter_m: 34.0,
            aperture_efficiency: 0.7,
        };
        // Both gain terms are negative infinity for these frequencies.
        for bad_frequency_hz in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let loss_db = pointing_loss_db(&parabolic, 0.01, bad_frequency_hz);
            assert_eq!(
                loss_db,
                f64::INFINITY,
                "frequency {bad_frequency_hz}: loss must fail safe to +inf, got {loss_db}"
            );
        }
        // A healthy Parabolic evaluation stays finite (regression guard).
        assert!(pointing_loss_db(&parabolic, 0.001, 8.425e9).is_finite());

        // Non-finite angle with a finite peak gain: positive infinity via
        // the documented one-sided arithmetic (finite minus -inf).
        let gaussian = GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: 0.05,
        };
        assert_eq!(
            pointing_loss_db(&gaussian, f64::NAN, 8.425e9),
            f64::INFINITY
        );

        // Adversarial grid: never NaN for any pattern/angle/frequency mix.
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            1e-300,
            1e300,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for pattern in [&parabolic, &gaussian, &GainPattern::Isotropic] {
            for &angle in &values {
                for &frequency in &values {
                    let loss_db = pointing_loss_db(pattern, angle, frequency);
                    assert!(
                        !loss_db.is_nan(),
                        "pattern {pattern:?}, angle {angle}, frequency {frequency}: got NaN"
                    );
                }
            }
        }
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
