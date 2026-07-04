//! Eigenaxis slew shaping (M6): trapezoidal (bang-coast-bang) constant-axis
//! rate profiles planned on guidance mode transitions.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`; rotational SI units (rad, rad/s, rad/s^2).

use super::AttitudeReference;
use crate::{
    math::numerics::{
        math::scale3,
        quaternion::{
            Quat, quat_angle, quat_error, quat_from_axis_angle, quat_mul, quat_rotation_vector,
        },
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_positive_finite},
    },
};

/// Rotation angles at or below this threshold (rad) do not plan a slew: the
/// caller skips the slew entirely (FROZEN, see `ModeManager::resolve`).
pub(crate) const SLEW_SKIP_ANGLE_RAD: f64 = 1e-9;

/// Eigenaxis slew shaping configuration (scaffold-frozen shape).
///
/// A trapezoidal (bang-coast-bang) eigenaxis rate profile is planned on
/// every guidance mode transition when this config is present.
#[derive(Debug, Clone, PartialEq)]
pub struct SlewConfig {
    /// Maximum slew rate about the eigenaxis, rad/s.
    pub max_rate_rad_s: f64,
    /// Maximum slew angular acceleration about the eigenaxis, rad/s^2.
    pub max_accel_rad_s2: f64,
}

impl SlewConfig {
    /// Structural validation: both limits strictly positive and finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.max_rate_rad_s, "slew config max_rate_rad_s")?;
        require_positive_finite(self.max_accel_rad_s2, "slew config max_accel_rad_s2")?;
        Ok(())
    }
}

/// Planned eigenaxis slew from one attitude to another (trapezoidal rate
/// profile). Internal representation is owned by the m6-guidance-slew
/// package.
///
/// The rotation `dq = quat_error(q_from, q_to)` is decomposed into an
/// eigenaxis `e` (constant, expressed in the reference/body axes of
/// `q_from`) and an angle `theta` in `[0, pi]`, then the traversed angle
/// `s(tau)` follows a symmetric quadratic-ramp / linear-cruise /
/// quadratic-deceleration profile that meets `s(T) = theta` exactly in
/// closed form.
pub(crate) struct EigenaxisSlew {
    /// Slew start attitude (reference-to-inertial), as captured.
    q_from: Quat,
    /// Slew end attitude (reference-to-inertial), as captured; returned
    /// bit-exactly for `t` at or after `end_time_s`.
    q_to: Quat,
    /// Constant eigenaxis (unit, reference axes).
    axis: [f64; 3],
    /// Total rotation angle, rad, in `(SLEW_SKIP_ANGLE_RAD, pi]`.
    theta_rad: f64,
    /// Slew start time, s.
    t_start_s: f64,
    /// Ramp (acceleration/deceleration) duration, s.
    t_ramp_s: f64,
    /// Total slew duration, s.
    duration_s: f64,
    /// Ramp acceleration magnitude, rad/s^2 (= config max accel).
    accel_rad_s2: f64,
    /// Cruise/peak rate, rad/s (= config max rate on the trapezoid branch,
    /// `sqrt(theta * a)` on the triangle branch).
    peak_rate_rad_s: f64,
}

impl EigenaxisSlew {
    /// Plan a slew from `q_from` to `q_to` starting at `t_start_s` under
    /// the configured rate/acceleration limits.
    ///
    /// With `w = max_rate_rad_s`, `a = max_accel_rad_s2` and `theta` the
    /// eigenaxis angle: `theta >= w^2/a` plans the trapezoid (`t_a = w/a`,
    /// `T = theta/w + w/a`), otherwise the triangle (`w_pk = sqrt(theta a)`,
    /// `t_a = w_pk/a`, `T = 2 t_a`).
    ///
    /// Rejects rotations at or below [`SLEW_SKIP_ANGLE_RAD`] — the caller
    /// (FROZEN: `ModeManager::resolve`) skips the slew for those instead of
    /// planning one.
    pub(crate) fn plan(
        q_from: Quat,
        q_to: Quat,
        t_start_s: f64,
        config: &SlewConfig,
    ) -> LeibnizResult<Self> {
        config.validate()?;
        require_finite(t_start_s, "eigenaxis slew t_start_s")?;
        let dq = quat_error(q_from, q_to);
        let theta_rad = quat_angle(dq);
        if !theta_rad.is_finite() {
            return Err(LeibnizError::validation(
                "eigenaxis slew rejects a non-finite rotation angle",
            ));
        }
        if theta_rad <= SLEW_SKIP_ANGLE_RAD {
            return Err(LeibnizError::validation(format!(
                "eigenaxis slew rejects a near-zero rotation \
                 (theta = {theta_rad:e} rad <= {SLEW_SKIP_ANGLE_RAD:e}); the caller skips \
                 the slew for such transitions"
            )));
        }
        let axis = scale3(quat_rotation_vector(dq), 1.0 / theta_rad);

        let w = config.max_rate_rad_s;
        let a = config.max_accel_rad_s2;
        let (t_ramp_s, duration_s, peak_rate_rad_s) = if theta_rad >= w * w / a {
            // Trapezoid: full-rate cruise between symmetric ramps.
            (w / a, theta_rad / w + w / a, w)
        } else {
            // Triangle: the rate limit is never reached.
            let w_pk = (theta_rad * a).sqrt();
            (w_pk / a, 2.0 * w_pk / a, w_pk)
        };

        Ok(Self {
            q_from,
            q_to,
            axis,
            theta_rad,
            t_start_s,
            t_ramp_s,
            duration_s,
            accel_rad_s2: a,
            peak_rate_rad_s,
        })
    }

    /// Time (s) at which the planned slew reaches `q_to` and holds.
    pub(crate) fn end_time_s(&self) -> f64 {
        self.t_start_s + self.duration_s
    }

    /// Traversed angle `s`, rate `sdot`, and acceleration `sddot` at
    /// elapsed time `tau` in `[0, T)` (closed form; `s(T) = theta` exactly
    /// through the symmetric deceleration branch `theta - a (T-tau)^2 / 2`).
    fn profile_at(&self, tau: f64) -> (f64, f64, f64) {
        let a = self.accel_rad_s2;
        let t_a = self.t_ramp_s;
        let total = self.duration_s;
        if tau <= t_a {
            // Quadratic ramp up.
            (0.5 * a * tau * tau, a * tau, a)
        } else if tau < total - t_a {
            // Linear cruise at the peak rate (empty on the triangle branch).
            (
                0.5 * a * t_a * t_a + self.peak_rate_rad_s * (tau - t_a),
                self.peak_rate_rad_s,
                0.0,
            )
        } else {
            // Symmetric quadratic deceleration; anchored on theta so that
            // s(T) = theta exactly in closed form.
            let remaining = total - tau;
            (
                self.theta_rad - 0.5 * a * remaining * remaining,
                a * remaining,
                -a,
            )
        }
    }

    /// Shaped attitude reference at time `t` (s) along the planned slew:
    /// `q_ri = q_from ⊗ exp(e, s)`, `omega_ref = e * sdot` (reference
    /// axes), `alpha_ref = e * sddot`; for `t` at or after
    /// [`EigenaxisSlew::end_time_s`] the exact planned end quaternion with
    /// zero rates.
    pub(crate) fn reference_at(&self, t: f64) -> LeibnizResult<AttitudeReference> {
        require_finite(t, "eigenaxis slew evaluation time")?;
        let tau = t - self.t_start_s;
        if tau >= self.duration_s {
            return Ok(AttitudeReference {
                q_ri: self.q_to,
                omega_ref_b_rad_s: [0.0; 3],
                alpha_ref_b_rad_s2: [0.0; 3],
            });
        }
        let (s, sdot, sddot) = self.profile_at(tau.max(0.0));
        let q_ri = quat_mul(self.q_from, quat_from_axis_angle(self.axis, s)?);
        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s: scale3(self.axis, sdot),
            alpha_ref_b_rad_s2: scale3(self.axis, sddot),
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::numerics::{
        math::norm3,
        quaternion::{QUAT_IDENTITY, quat_normalize},
    };

    #[test]
    fn slew_config_validation_rejects_nonpositive_and_nonfinite() {
        SlewConfig {
            max_rate_rad_s: 0.02,
            max_accel_rad_s2: 0.005,
        }
        .validate()
        .expect("positive finite limits validate");

        for (rate, accel) in [
            (0.0, 0.005),
            (-0.02, 0.005),
            (f64::NAN, 0.005),
            (0.02, 0.0),
            (0.02, -0.005),
            (0.02, f64::INFINITY),
        ] {
            assert!(
                matches!(
                    SlewConfig {
                        max_rate_rad_s: rate,
                        max_accel_rad_s2: accel,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_)),
                ),
                "rate {rate} / accel {accel} must be rejected",
            );
        }
    }

    /// MILESTONE KEY TEST helper: sample the profile at 2000 uniform points
    /// and check rate/accel limits, closed-form duration and final angle,
    /// and the exact end state.
    fn assert_slew_respects_limits(theta_rad: f64, config: &SlewConfig, expected_duration: f64) {
        let q_from = QUAT_IDENTITY;
        let q_to = quat_from_axis_angle([0.0, 1.0, 0.0], theta_rad).unwrap();
        let t_start = 25.0;
        let slew = EigenaxisSlew::plan(q_from, q_to, t_start, config).expect("plan succeeds");

        let total = slew.end_time_s() - t_start;
        assert!(
            (total - expected_duration).abs() <= 1e-12,
            "duration {total} must match the closed form {expected_duration} within 1e-12"
        );

        let rate_bound = config.max_rate_rad_s * (1.0 + 1e-12);
        let accel_bound = config.max_accel_rad_s2 * (1.0 + 1e-12);
        let samples = 2000;
        for k in 0..=samples {
            let t = t_start + total * k as f64 / samples as f64;
            let reference = slew.reference_at(t).expect("in-profile reference");
            let sdot = norm3(reference.omega_ref_b_rad_s);
            let sddot = norm3(reference.alpha_ref_b_rad_s2);
            assert!(
                sdot <= rate_bound,
                "sample {k}: |sdot| = {sdot} exceeds the rate limit {rate_bound}"
            );
            assert!(
                sddot <= accel_bound,
                "sample {k}: |sddot| = {sddot} exceeds the accel limit {accel_bound}"
            );
        }

        // s(T) equals theta within 1e-12 (closed-form deceleration anchor).
        let (s_end, _, _) = slew.profile_at(total);
        assert!(
            (s_end - theta_rad).abs() <= 1e-12,
            "s(T) = {s_end} must equal theta = {theta_rad} within 1e-12"
        );

        // The end reference equals q_to within 1e-12 with exactly zero rates.
        let end = slew.reference_at(t_start + total).expect("end reference");
        for (k, (&actual, &expected)) in end.q_ri.iter().zip(q_to.iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "end q_ri[{k}] must equal q_to within 1e-12"
            );
        }
        assert_eq!(end.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(end.alpha_ref_b_rad_s2, [0.0; 3]);
        let past_end = slew.reference_at(t_start + total + 123.0).expect("hold");
        for (&actual, &expected) in past_end.q_ri.iter().zip(q_to.iter()) {
            assert_eq!(
                actual.to_bits(),
                expected.to_bits(),
                "past-end reference must be the exact planned end quaternion"
            );
        }
    }

    #[test]
    fn slew_respects_rate_and_accel_limits_trapezoid_branch() {
        // theta = 60 deg, w = 0.02 rad/s, a = 0.001 rad/s^2:
        // theta >= w^2/a = 4e-4 -> trapezoid, T = theta/w + w/a.
        let theta = 60.0 * PI / 180.0;
        let config = SlewConfig {
            max_rate_rad_s: 0.02,
            max_accel_rad_s2: 0.001,
        };
        let expected_duration = theta / 0.02 + 0.02 / 0.001;
        assert_slew_respects_limits(theta, &config, expected_duration);
    }

    #[test]
    fn slew_respects_rate_and_accel_limits_triangle_branch() {
        // theta = 2 deg with the same limits: theta = 0.0349 rad < w^2/a =
        // 0.4 rad -> triangle, w_pk = sqrt(theta a), T = 2 sqrt(theta/a).
        let theta = 2.0 * PI / 180.0;
        let config = SlewConfig {
            max_rate_rad_s: 0.02,
            max_accel_rad_s2: 0.001,
        };
        let expected_duration = 2.0 * (theta / 0.001).sqrt();
        assert_slew_respects_limits(theta, &config, expected_duration);
    }

    #[test]
    fn slew_plan_rejects_near_zero_rotation() {
        let config = SlewConfig {
            max_rate_rad_s: 0.02,
            max_accel_rad_s2: 0.001,
        };
        assert!(matches!(
            EigenaxisSlew::plan(QUAT_IDENTITY, QUAT_IDENTITY, 0.0, &config),
            Err(LeibnizError::Validation(_))
        ));
        let tiny = quat_normalize([1.0, 1e-13, 0.0, 0.0]).unwrap();
        assert!(matches!(
            EigenaxisSlew::plan(QUAT_IDENTITY, tiny, 0.0, &config),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn slew_from_generic_attitude_lands_on_target() {
        let q_from = quat_from_axis_angle([1.0, 2.0, -2.0], 0.7).unwrap();
        let q_to = quat_from_axis_angle([-0.3, 1.0, 0.4], 1.9).unwrap();
        let config = SlewConfig {
            max_rate_rad_s: 0.05,
            max_accel_rad_s2: 0.002,
        };
        let slew = EigenaxisSlew::plan(q_from, q_to, 0.0, &config).expect("plan");

        // Start of the profile is q_from with zero rate.
        let start = slew.reference_at(0.0).expect("start");
        for (&actual, &expected) in start.q_ri.iter().zip(q_from.iter()) {
            assert!((actual - expected).abs() <= 1e-15);
        }
        assert_eq!(start.omega_ref_b_rad_s, [0.0; 3]);

        // Angle to the target decreases monotonically along the profile.
        let mut last_angle = f64::INFINITY;
        let steps = 200;
        for k in 0..=steps {
            let t = slew.end_time_s() * k as f64 / steps as f64;
            let reference = slew.reference_at(t).expect("profile sample");
            let angle_to_target = quat_angle(quat_error(reference.q_ri, q_to));
            assert!(
                angle_to_target <= last_angle + 1e-12,
                "angle to target must decrease monotonically (t = {t})"
            );
            last_angle = angle_to_target;
        }
        assert!(last_angle <= 1e-12, "profile ends on the target attitude");
    }
}
