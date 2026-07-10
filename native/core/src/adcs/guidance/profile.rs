//! Profile guidance modes (M6): interpolated quaternion profiles and the
//! rate-damping detumble reference.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s). Frozen mode ids:
//! `quaternion_profile`, `detumble`.

use super::{AttitudeGuidance, AttitudeReference, GuidanceContext};
use crate::{
    math::numerics::{
        math::scale3,
        quaternion::{
            Quat, quat_angle, quat_canonicalize, quat_error, quat_from_axis_angle, quat_mul,
            quat_norm, quat_normalize, quat_rotation_vector,
        },
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_strictly_increasing,
    },
};

/// Maximum allowed deviation of a configured knot quaternion norm from unity.
const UNIT_QUAT_TOL: f64 = 1e-9;
/// Maximum knots compiled into one ADCS quaternion guidance profile.
pub const MAX_ADCS_GUIDANCE_PROFILE_POINTS: usize = 10_000;

/// Segment rotation angles at or below this threshold are treated as holds.
const HOLD_ANGLE_RAD: f64 = 1e-12;

/// Time-tagged quaternion profile guidance: piecewise constant-eigenaxis
/// interpolation of a commanded reference-to-inertial quaternion track.
/// Internal representation is owned by the m6-guidance-slew package.
///
/// FROZEN semantics of the evaluation at time `t`:
/// - `t` at or before the first knot: first knot, zero rates;
/// - `t` at or after the last knot: last knot, zero rates;
/// - inside segment `k`: constant-eigenaxis rotation from knot `k` toward
///   knot `k+1` (analytic slerp), with the constant eigenaxis rate as
///   `omega_ref_b_rad_s` and `alpha_ref = 0`.
///
/// FROZEN hemisphere continuity of the stored knots: knot 0 is canonicalized
/// (and normalized); each subsequent stored knot is normalized and
/// sign-flipped when its dot with the previous STORED knot is negative, so a
/// configured `q`/`-q` pair never produces a pi jump.
pub struct QuaternionProfile {
    /// Strictly increasing knot times, seconds.
    times_s: Vec<f64>,
    /// Stored knots: normalized, hemisphere-continuous (knot 0
    /// canonicalized).
    q_ri: Vec<Quat>,
}

impl QuaternionProfile {
    /// New quaternion profile over parallel time (s) / quaternion
    /// (scalar-first Hamilton `[qw, qx, qy, qz]`) tracks.
    ///
    /// Validation: equal track lengths, at least 2 knots, finite strictly
    /// increasing times, every knot unit within 1e-9.
    pub fn new(times_s: Vec<f64>, q_ri: Vec<[f64; 4]>) -> LeibnizResult<Self> {
        if times_s.len() != q_ri.len() {
            return Err(LeibnizError::validation(format!(
                "quaternion profile requires equal track lengths (got {} times, {} knots)",
                times_s.len(),
                q_ri.len()
            )));
        }
        if times_s.len() < 2 {
            return Err(LeibnizError::validation(
                "quaternion profile requires at least 2 knots",
            ));
        }
        if times_s.len() > MAX_ADCS_GUIDANCE_PROFILE_POINTS {
            return Err(LeibnizError::validation(format!(
                "quaternion profile declares {} knots, exceeding the supported limit of {MAX_ADCS_GUIDANCE_PROFILE_POINTS}",
                times_s.len()
            )));
        }
        require_strictly_increasing(&times_s, "quaternion profile knot times")?;

        let mut stored: Vec<Quat> = Vec::with_capacity(q_ri.len());
        for (k, &raw) in q_ri.iter().enumerate() {
            if !raw.iter().all(|component| component.is_finite()) {
                return Err(LeibnizError::validation(format!(
                    "quaternion profile knot {k} components must be finite"
                )));
            }
            if (quat_norm(raw) - 1.0).abs() > UNIT_QUAT_TOL {
                return Err(LeibnizError::validation(format!(
                    "quaternion profile knot {k} must have unit norm within {UNIT_QUAT_TOL:e}"
                )));
            }
            let normalized = quat_normalize(raw).ok_or_else(|| {
                LeibnizError::validation(format!("quaternion profile knot {k} norm is degenerate"))
            })?;
            // FROZEN hemisphere continuity: canonicalize knot 0, then keep
            // each subsequent knot on the same hemisphere as its stored
            // predecessor.
            let knot = if let Some(previous) = stored.last() {
                let dot = previous[0] * normalized[0]
                    + previous[1] * normalized[1]
                    + previous[2] * normalized[2]
                    + previous[3] * normalized[3];
                if dot < 0.0 {
                    [
                        -normalized[0],
                        -normalized[1],
                        -normalized[2],
                        -normalized[3],
                    ]
                } else {
                    normalized
                }
            } else {
                quat_canonicalize(normalized)
            };
            stored.push(knot);
        }
        Ok(Self {
            times_s,
            q_ri: stored,
        })
    }

    /// Attitude reference at time `t_s` under the frozen clamping and
    /// constant-eigenaxis segment semantics.
    fn reference_at(&self, t_s: f64) -> LeibnizResult<AttitudeReference> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(
                "quaternion profile requires a finite evaluation time",
            ));
        }
        let first = 0;
        let last = self.times_s.len() - 1;
        if t_s <= self.times_s[first] {
            return Ok(hold_reference(self.q_ri[first]));
        }
        if t_s >= self.times_s[last] {
            return Ok(hold_reference(self.q_ri[last]));
        }
        // Segment k with t_k <= t < t_{k+1}; existence is guaranteed by the
        // clamping above and the strictly increasing knot times.
        let k = self
            .times_s
            .iter()
            .rposition(|&start| start <= t_s)
            .expect("interior time has an enclosing segment");
        let (t_k, t_k1) = (self.times_s[k], self.times_s[k + 1]);
        let (q_k, q_k1) = (self.q_ri[k], self.q_ri[k + 1]);

        let dq = quat_error(q_k, q_k1);
        let theta = quat_angle(dq);
        if theta <= HOLD_ANGLE_RAD {
            return Ok(hold_reference(q_k));
        }
        let axis = scale3(quat_rotation_vector(dq), 1.0 / theta);
        let dt = t_k1 - t_k;
        let u = (t_s - t_k) / dt;
        let q_ri = quat_mul(q_k, quat_from_axis_angle(axis, u * theta)?);
        Ok(AttitudeReference {
            q_ri,
            // Constant eigenaxis rate — analytic, no finite differencing.
            omega_ref_b_rad_s: scale3(axis, theta / dt),
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Hold reference: the given quaternion with exactly zero rates.
fn hold_reference(q_ri: Quat) -> AttitudeReference {
    AttitudeReference {
        q_ri,
        omega_ref_b_rad_s: [0.0; 3],
        alpha_ref_b_rad_s2: [0.0; 3],
    }
}

impl AttitudeGuidance for QuaternionProfile {
    fn mode_id(&self) -> &'static str {
        "quaternion_profile"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        self.reference_at(ctx.t_s)
    }
}

/// Detumble guidance: the rate-damping reference consumed by the B-dot
/// detumble controller. The reference simply echoes the current attitude
/// estimate with zero rates — it exists so a timeline slot can pair with
/// the B-dot controller, which ignores the reference. Internal
/// representation is owned by the m6-guidance-slew package.
pub struct Detumble;

impl Detumble {
    /// New detumble mode (no configuration).
    #[allow(
        clippy::new_without_default,
        reason = "This package-owned profile keeps construction explicit instead of implying a public default policy."
    )]
    pub fn new() -> Self {
        Self
    }
}

impl AttitudeGuidance for Detumble {
    fn mode_id(&self) -> &'static str {
        "detumble"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let normalized = quat_normalize(ctx.nav.q_bi).ok_or_else(|| {
            LeibnizError::validation(
                "detumble guidance rejects a degenerate navigation attitude \
                 quaternion (norm is zero or non-finite)",
            )
        })?;
        Ok(hold_reference(quat_canonicalize(normalized)))
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Quaternion, UnitQuaternion};

    use super::*;
    use crate::{adcs::estimation::NavigationState, math::numerics::quaternion::QUAT_IDENTITY};

    fn nav_with_attitude(q_bi: Quat) -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi,
            omega_b_rad_s: [0.1, -0.2, 0.3],
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn ctx_at<'a>(nav: &'a NavigationState, t_s: f64) -> GuidanceContext<'a> {
        GuidanceContext {
            t_s,
            nav,
            orbit_r_i_km: [7000.0, 0.0, 0.0],
            orbit_v_i_km_s: [0.0, 7.546, 0.0],
            sun_direction_i: None,
            target: None,
        }
    }

    fn to_na(q: Quat) -> UnitQuaternion<f64> {
        UnitQuaternion::from_quaternion(Quaternion::new(q[0], q[1], q[2], q[3]))
    }

    fn from_na(uq: UnitQuaternion<f64>) -> Quat {
        let coords = uq.into_inner().coords; // stored [x, y, z, w]
        [coords[3], coords[0], coords[1], coords[2]]
    }

    fn two_knot_profile() -> (QuaternionProfile, Quat, Quat) {
        let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.2).unwrap();
        let q1 = quat_from_axis_angle([0.0, 1.0, 0.0], 1.1).unwrap();
        let profile =
            QuaternionProfile::new(vec![10.0, 30.0], vec![q0, q1]).expect("valid two-knot profile");
        (profile, q0, q1)
    }

    // -------------------------------------------------------------------
    // (d) QuaternionProfile
    // -------------------------------------------------------------------

    #[test]
    fn profile_endpoint_clamping_is_bit_exact_with_zero_rates() {
        let (profile, q0, q1) = two_knot_profile();
        assert_eq!(profile.mode_id(), "quaternion_profile");
        let nav = nav_with_attitude(QUAT_IDENTITY);

        for (t, expected) in [(5.0, q0), (10.0, q0), (30.0, q1), (1e6, q1)] {
            let reference = profile
                .reference(&ctx_at(&nav, t))
                .expect("clamped reference");
            for (k, (&actual, &expected)) in reference.q_ri.iter().zip(expected.iter()).enumerate()
            {
                assert_eq!(
                    actual.to_bits(),
                    expected.to_bits(),
                    "clamped knot at t = {t} must be bit-identical (component {k})"
                );
            }
            assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
            assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
        }
    }

    #[test]
    fn profile_mid_segment_matches_nalgebra_slerp_oracle() {
        let (profile, q0, q1) = two_knot_profile();
        let nav = nav_with_attitude(QUAT_IDENTITY);

        for &u in &[0.1, 0.25, 0.5, 0.75, 0.9] {
            let t = 10.0 + u * 20.0;
            let reference = profile
                .reference(&ctx_at(&nav, t))
                .expect("mid-segment reference");
            let oracle = quat_canonicalize(from_na(to_na(q0).slerp(&to_na(q1), u)));
            let actual = quat_canonicalize(reference.q_ri);
            for (k, (&ours, &expected)) in actual.iter().zip(oracle.iter()).enumerate() {
                assert!(
                    (ours - expected).abs() <= 1e-12,
                    "u = {u}: q_ri[{k}] = {ours} differs from slerp oracle \
                     {expected} beyond 1e-12"
                );
            }
        }
    }

    #[test]
    fn profile_omega_is_constant_eigenaxis_rate() {
        let (profile, q0, q1) = two_knot_profile();
        let nav = nav_with_attitude(QUAT_IDENTITY);

        let dq = quat_error(q0, q1);
        let theta = quat_angle(dq);
        let axis = scale3(quat_rotation_vector(dq), 1.0 / theta);
        let expected = scale3(axis, theta / 20.0);

        for &t in &[10.5, 15.0, 20.0, 29.5] {
            let reference = profile
                .reference(&ctx_at(&nav, t))
                .expect("mid-segment reference");
            for (k, (&actual, &expected)) in reference
                .omega_ref_b_rad_s
                .iter()
                .zip(expected.iter())
                .enumerate()
            {
                assert!(
                    (actual - expected).abs() <= 1e-12,
                    "t = {t}: omega[{k}] must equal axis * theta / dt within 1e-12"
                );
            }
            assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
        }
    }

    #[test]
    fn profile_hemisphere_continuity_handles_antipodal_knots() {
        // A knot list containing q and -q encodes the same rotations; the
        // stored track must not introduce a pi jump.
        let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.3).unwrap();
        let q1 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.5).unwrap();
        let q1_neg = [-q1[0], -q1[1], -q1[2], -q1[3]];
        let q2 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.7).unwrap();
        let profile = QuaternionProfile::new(vec![0.0, 10.0, 20.0], vec![q0, q1_neg, q2])
            .expect("antipodal knots accepted");
        let nav = nav_with_attitude(QUAT_IDENTITY);

        let mut previous: Option<Quat> = None;
        let samples = 400;
        for k in 0..=samples {
            let t = 20.0 * k as f64 / samples as f64;
            let reference = profile.reference(&ctx_at(&nav, t)).expect("fine sweep");
            if let Some(prev) = previous {
                let step = quat_angle(quat_error(prev, reference.q_ri));
                assert!(
                    step < 0.01,
                    "t = {t}: consecutive reference samples jump by {step} rad \
                     (pi jump from antipodal knots)"
                );
            }
            previous = Some(reference.q_ri);
        }
    }

    #[test]
    fn profile_hold_segment_returns_first_knot_with_zero_rate() {
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.4).unwrap();
        let profile = QuaternionProfile::new(vec![0.0, 10.0], vec![q, q]).expect("hold profile");
        let nav = nav_with_attitude(QUAT_IDENTITY);
        let reference = profile.reference(&ctx_at(&nav, 5.0)).expect("hold");
        for (&actual, &expected) in reference.q_ri.iter().zip(q.iter()) {
            assert_eq!(actual.to_bits(), expected.to_bits());
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
    }

    #[test]
    fn profile_validation_rejections() {
        let q = QUAT_IDENTITY;
        // Length mismatch.
        assert!(matches!(
            QuaternionProfile::new(vec![0.0, 1.0], vec![q]),
            Err(LeibnizError::Validation(_))
        ));
        // Fewer than 2 knots.
        assert!(matches!(
            QuaternionProfile::new(vec![0.0], vec![q]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-increasing times.
        assert!(matches!(
            QuaternionProfile::new(vec![1.0, 1.0], vec![q, q]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            QuaternionProfile::new(vec![2.0, 1.0], vec![q, q]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-finite time.
        assert!(matches!(
            QuaternionProfile::new(vec![0.0, f64::NAN], vec![q, q]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-unit knot.
        assert!(matches!(
            QuaternionProfile::new(vec![0.0, 1.0], vec![q, [1.01, 0.0, 0.0, 0.0]]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-finite knot.
        assert!(matches!(
            QuaternionProfile::new(vec![0.0, 1.0], vec![q, [f64::NAN, 0.0, 0.0, 0.0]]),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -------------------------------------------------------------------
    // (e) Detumble
    // -------------------------------------------------------------------

    #[test]
    fn detumble_echoes_nav_attitude_bit_for_bit_with_zero_rates() {
        let q_bi = quat_from_axis_angle([2.0, -1.0, 2.0], 0.9).unwrap();
        let nav = nav_with_attitude(q_bi);
        let mode = Detumble::new();
        assert_eq!(mode.mode_id(), "detumble");

        let reference = mode.reference(&ctx_at(&nav, 3.0)).expect("detumble echo");
        let expected = quat_canonicalize(quat_normalize(q_bi).unwrap());
        for (&actual, &want) in reference.q_ri.iter().zip(expected.iter()) {
            assert_eq!(
                actual.to_bits(),
                want.to_bits(),
                "detumble must echo the canonicalized estimate bit-for-bit"
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);

        // Canonicalization: a negative-scalar estimate is sign-flipped.
        let nav_neg = nav_with_attitude([-q_bi[0], -q_bi[1], -q_bi[2], -q_bi[3]]);
        let reference = mode
            .reference(&ctx_at(&nav_neg, 3.0))
            .expect("detumble echo, negated estimate");
        assert!(reference.q_ri[0] >= 0.0, "echo must be canonicalized");
        for (&actual, &want) in reference.q_ri.iter().zip(expected.iter()) {
            assert_eq!(
                actual.to_bits(),
                want.to_bits(),
                "negated estimate canonicalizes to the same echo"
            );
        }
    }

    #[test]
    fn detumble_rejects_degenerate_nav_quaternion() {
        let nav = nav_with_attitude([0.0; 4]);
        assert!(matches!(
            Detumble::new().reference(&ctx_at(&nav, 0.0)),
            Err(LeibnizError::Validation(_))
        ));
        let nav = nav_with_attitude([f64::NAN, 0.0, 0.0, 0.0]);
        assert!(matches!(
            Detumble::new().reference(&ctx_at(&nav, 0.0)),
            Err(LeibnizError::Validation(_))
        ));
    }
}
