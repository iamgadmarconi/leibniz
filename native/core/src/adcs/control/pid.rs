//! Quaternion-feedback PID attitude controller (M6): the frozen M4 PD law
//! plus a clamped (anti-windup) integral term.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`. Gains are SI:
//! N*m/rad proportional, N*m*s/rad derivative, N*m/(rad*s) integral;
//! anti-windup integral limit in rad*s. Frozen controller id:
//! `quaternion_feedback_pid`.

use super::{AttitudeController, ControlInputs, ControllerOutput};
use crate::{
    math::numerics::{
        math::{is_finite_vec3, sub3},
        quaternion::{Quat, quat_error, quat_rotation_vector},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Per-axis PID gains (SI units; scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct PidGains {
    /// Proportional gains, N*m per rad, per body axis.
    pub kp_nm_per_rad: [f64; 3],
    /// Derivative gains, N*m*s per rad, per body axis.
    pub kd_nms_per_rad: [f64; 3],
    /// Integral gains, N*m per (rad*s), per body axis; 0 disables the
    /// integral term on that axis.
    pub ki_nm_per_rad_s: [f64; 3],
    /// Anti-windup clamp on the integrated attitude error, rad*s, per body
    /// axis (strictly positive).
    pub integral_limit_rad_s: [f64; 3],
}

impl PidGains {
    /// Structural validation: kp/kd strictly positive finite, ki finite and
    /// at least 0 (0 disables the axis integral), integral limit strictly
    /// positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        for (label, gains) in [
            ("kp_nm_per_rad", &self.kp_nm_per_rad),
            ("kd_nms_per_rad", &self.kd_nms_per_rad),
        ] {
            for (axis, &gain) in gains.iter().enumerate() {
                if !gain.is_finite() || gain <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "PidGains: {label}[{axis}] must be finite and strictly \
                         positive, got {gain}",
                    )));
                }
            }
        }
        for (axis, &gain) in self.ki_nm_per_rad_s.iter().enumerate() {
            if !gain.is_finite() || gain < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "PidGains: ki_nm_per_rad_s[{axis}] must be finite and >= 0 \
                     (0 disables the axis integral), got {gain}",
                )));
            }
        }
        for (axis, &limit) in self.integral_limit_rad_s.iter().enumerate() {
            if !limit.is_finite() || limit <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "PidGains: integral_limit_rad_s[{axis}] must be finite and \
                     strictly positive, got {limit}",
                )));
            }
        }
        Ok(())
    }
}

/// `true` iff all four quaternion components are finite.
#[inline]
fn quat_is_finite(q: Quat) -> bool {
    q.iter().all(|component| component.is_finite())
}

/// Quaternion-feedback PID controller.
///
/// # Control law (FROZEN)
///
/// Steps 1-3 are IDENTICAL to the M4 [`super::pd::QuaternionFeedbackPd`]
/// law (its type-level doc is the reference):
///
/// 1. `dq = quat_error(reference.q_ri, nav.q_bi)`
/// 2. `e_rad = quat_rotation_vector(dq)`
/// 3. `omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s`
/// 4. Per control call the integral state is advanced FIRST, then clamped
///    (clamping anti-windup):
///    `s_i = clamp(s_i + e_i * dt_s, -integral_limit_rad_s[i],
///    +integral_limit_rad_s[i])`. The state `s_i` has units rad*s and is
///    bounded by the limit, so the integral torque contribution is bounded
///    by `ki_i * integral_limit_rad_s[i]`.
/// 5. Per axis `i`: `tau_i = -kp_i * e_i - kd_i * omega_err_i - ki_i * s_i`
///    (N*m), returned as [`ControllerOutput::BodyTorque`].
///
/// With `ki = 0` on every axis the emitted torque is bit-identical to the
/// PD with the same `kp`/`kd` (the shared law structure is the test
/// oracle).
///
/// Non-finite navigation, reference, or `dt_s` inputs are rejected with a
/// validation error BEFORE computing (the PD idiom): a controller must
/// never emit NaN commands into the ZOH actuator seam.
pub struct PidController {
    gains: PidGains,
    /// Integrated (clamped) attitude error per body axis, rad*s.
    integral_rad_s: [f64; 3],
}

impl PidController {
    /// New PID controller with validated gains and zero integral state.
    pub fn new(gains: PidGains) -> LeibnizResult<Self> {
        gains.validate()?;
        Ok(Self {
            gains,
            integral_rad_s: [0.0; 3],
        })
    }
}

impl AttitudeController for PidController {
    fn controller_id(&self) -> &'static str {
        "quaternion_feedback_pid"
    }

    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        let nav = inputs.nav;
        let reference = inputs.reference;

        // Reject non-finite inputs BEFORE computing anything (PD idiom):
        // NaN commands must never reach the ZOH actuator seam, and the
        // integral state must never be poisoned.
        if !quat_is_finite(nav.q_bi) || !is_finite_vec3(nav.omega_b_rad_s) {
            return Err(LeibnizError::validation(
                "PidController: navigation state contains non-finite components",
            ));
        }
        if !quat_is_finite(reference.q_ri) || !is_finite_vec3(reference.omega_ref_b_rad_s) {
            return Err(LeibnizError::validation(
                "PidController: attitude reference contains non-finite components",
            ));
        }
        if !inputs.dt_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "PidController: dt_s must be finite, got {}",
                inputs.dt_s,
            )));
        }

        // FROZEN control law — see the type-level doc comment. The error
        // terms are computed exactly as the PD.
        let dq = quat_error(reference.q_ri, nav.q_bi);
        let e_rad = quat_rotation_vector(dq);
        let omega_err = sub3(nav.omega_b_rad_s, reference.omega_ref_b_rad_s);

        // Advance then clamp the integral state (clamping anti-windup).
        for ((integral, &limit), &error) in self
            .integral_rad_s
            .iter_mut()
            .zip(&self.gains.integral_limit_rad_s)
            .zip(&e_rad)
        {
            *integral = (*integral + error * inputs.dt_s).clamp(-limit, limit);
        }

        let kp = self.gains.kp_nm_per_rad;
        let kd = self.gains.kd_nms_per_rad;
        let ki = self.gains.ki_nm_per_rad_s;
        let s = self.integral_rad_s;
        let torque_b_nm = [
            -(kp[0] * e_rad[0]) - kd[0] * omega_err[0] - ki[0] * s[0],
            -(kp[1] * e_rad[1]) - kd[1] * omega_err[1] - ki[1] * s[1],
            -(kp[2] * e_rad[2]) - kd[2] * omega_err[2] - ki[2] * s[2],
        ];
        Ok(ControllerOutput::BodyTorque { torque_b_nm })
    }

    /// Zeroes the integral state. The `FswPipeline` calls this on every
    /// guidance mode transition, so integral state never leaks across
    /// modes.
    fn reset(&mut self) {
        self.integral_rad_s = [0.0; 3];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            control::pd::{PdGains, QuaternionFeedbackPd},
            estimation::NavigationState,
            guidance::AttitudeReference,
        },
        math::numerics::quaternion::{QUAT_IDENTITY, quat_from_axis_angle, quat_mul},
    };

    const KP: [f64; 3] = [0.5, 0.6, 0.7];
    const KD: [f64; 3] = [2.0, 2.2, 2.4];
    const KI: [f64; 3] = [0.05, 0.06, 0.07];

    fn pid_gains(ki: [f64; 3], integral_limit: [f64; 3]) -> PidGains {
        PidGains {
            kp_nm_per_rad: KP,
            kd_nms_per_rad: KD,
            ki_nm_per_rad_s: ki,
            integral_limit_rad_s: integral_limit,
        }
    }

    fn pd_gains() -> PdGains {
        PdGains {
            kp_nm_per_rad: KP,
            kd_nms_per_rad: KD,
        }
    }

    fn reference(q_ri: Quat, omega_ref_b_rad_s: [f64; 3]) -> AttitudeReference {
        AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            alpha_ref_b_rad_s2: [0.0; 3],
        }
    }

    fn nav(q_bi: Quat, omega_b_rad_s: [f64; 3]) -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi,
            omega_b_rad_s,
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn control_torque(
        controller: &mut dyn AttitudeController,
        nav: &NavigationState,
        reference: &AttitudeReference,
        dt_s: f64,
    ) -> [f64; 3] {
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s,
            nav,
            reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        let output = controller.control(&inputs).expect("control succeeds");
        body_torque(&output)
    }

    /// Extract the body torque; exhaustive match (no wildcard arm) per the
    /// scaffold-frozen `ControllerOutput` contract.
    fn body_torque(output: &ControllerOutput) -> [f64; 3] {
        match output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                panic!("PID must emit BodyTorque, got {output:?}")
            }
        }
    }

    /// Five fixed (nav, reference) pairs with nonzero attitude and rate
    /// errors on all axes.
    fn fixture_pairs() -> Vec<(NavigationState, AttitudeReference)> {
        let axis = [0.6, 0.64, 0.48];
        let q_ref = quat_from_axis_angle(axis, 0.3).unwrap();
        vec![
            (
                nav(
                    quat_mul(q_ref, quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).unwrap()),
                    [0.01, -0.004, 0.002],
                ),
                reference(q_ref, [0.0, 0.001, 0.0]),
            ),
            (
                nav(
                    quat_from_axis_angle([1.0, 0.0, 0.0], 0.4).unwrap(),
                    [-0.02, 0.03, -0.01],
                ),
                reference(
                    quat_from_axis_angle([0.0, 1.0, 0.0], -0.2).unwrap(),
                    [0.001, -0.002, 0.003],
                ),
            ),
            (
                nav(
                    quat_from_axis_angle([0.2, 0.5, -1.0], 1.5).unwrap(),
                    [0.05, 0.04, -0.06],
                ),
                reference(QUAT_IDENTITY, [0.0; 3]),
            ),
            (
                nav(QUAT_IDENTITY, [0.003, -0.001, 0.002]),
                reference(
                    quat_from_axis_angle([0.0, -1.0, 0.5], 0.8).unwrap(),
                    [-0.001, 0.0005, 0.002],
                ),
            ),
            (
                nav(
                    quat_from_axis_angle([-0.3, 0.9, 0.1], 2.1).unwrap(),
                    [-0.07, 0.02, 0.09],
                ),
                reference(
                    quat_from_axis_angle([0.5, 0.5, -0.7], 0.6).unwrap(),
                    [0.004, 0.003, -0.002],
                ),
            ),
        ]
    }

    /// (a) With `ki = 0` on every axis the PID output bit-matches a PD with
    /// the same kp/kd for a fixed set of five (nav, reference) pairs: the
    /// shared law structure is the oracle.
    #[test]
    fn pid_with_zero_ki_bit_matches_pd() {
        let mut pid = PidController::new(pid_gains([0.0; 3], [1.0; 3])).unwrap();
        let mut pd = QuaternionFeedbackPd::new(pd_gains()).unwrap();

        for (case_idx, (nav_state, reference_state)) in fixture_pairs().into_iter().enumerate() {
            let tau_pid = control_torque(&mut pid, &nav_state, &reference_state, 0.1);
            let tau_pd = control_torque(&mut pd, &nav_state, &reference_state, 0.1);
            for axis_idx in 0..3 {
                assert_eq!(
                    tau_pid[axis_idx].to_bits(),
                    tau_pd[axis_idx].to_bits(),
                    "case {case_idx}, axis {axis_idx}: PID (ki=0) {} != PD {}",
                    tau_pid[axis_idx],
                    tau_pd[axis_idx],
                );
            }
        }
    }

    /// (b) Constant attitude error over four calls with dt 0.5: the
    /// integral torque contribution equals -ki * sum(e*dt) within 1e-15.
    #[test]
    fn pid_integral_accumulates_constant_error() {
        let dt_s = 0.5;
        // Pure x-axis error, zero rates: e_rad is constant across calls.
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.2).unwrap();
        let nav_state = nav(q, [0.0; 3]);
        let reference_state = reference(QUAT_IDENTITY, [0.0; 3]);
        let e_rad = quat_rotation_vector(quat_error(QUAT_IDENTITY, q));

        // Large limit: no clamping in this test.
        let mut pid = PidController::new(pid_gains(KI, [10.0; 3])).unwrap();
        let mut pd = QuaternionFeedbackPd::new(pd_gains()).unwrap();
        let tau_pd = control_torque(&mut pd, &nav_state, &reference_state, dt_s);

        for call in 1..=4_u32 {
            let tau_pid = control_torque(&mut pid, &nav_state, &reference_state, dt_s);
            for axis_idx in 0..3 {
                let integral_term = tau_pid[axis_idx] - tau_pd[axis_idx];
                let expected = -KI[axis_idx] * (e_rad[axis_idx] * dt_s * f64::from(call));
                assert!(
                    (integral_term - expected).abs() <= 1.0e-15,
                    "call {call}, axis {axis_idx}: integral term {integral_term} \
                     vs expected {expected}",
                );
            }
        }
    }

    /// (b) Anti-windup: with an integral limit small enough to clamp on
    /// call 2, the integral term is exactly -ki*limit*sign(e) on calls
    /// 2..4 (bit-compare); reset() then an identical call sequence
    /// reproduces the original outputs bit-identically.
    #[test]
    fn pid_antiwindup_clamps_and_reset_replays_bitwise() {
        let dt_s = 0.5;
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.3).unwrap();
        let nav_state = nav(q, [0.0; 3]);
        let reference_state = reference(QUAT_IDENTITY, [0.0; 3]);
        let e_rad = quat_rotation_vector(quat_error(QUAT_IDENTITY, q));
        assert!(e_rad[0] > 0.0, "fixture must have positive x error");

        // e_x ~ 0.3, dt 0.5: s_x after call 1 is ~0.15 (below limit),
        // after call 2 is ~0.30 (clamped to 0.2).
        let limit = 0.2;
        assert!(e_rad[0] * dt_s < limit && 2.0 * e_rad[0] * dt_s > limit);
        let mut pid = PidController::new(pid_gains(KI, [limit; 3])).unwrap();

        let outputs: Vec<[f64; 3]> = (0..4)
            .map(|_| control_torque(&mut pid, &nav_state, &reference_state, dt_s))
            .collect();

        // Calls 2..4: the integral state is clamped exactly at +limit
        // (sign(e_x) = +1), so the x torque bit-matches the hand-computed
        // clamped law with identical operation order (omega_err is exactly
        // zero here).
        let expected_clamped_x = -(KP[0] * e_rad[0]) - KD[0] * 0.0 - KI[0] * limit;
        for (call_idx, torque) in outputs.iter().enumerate().skip(1) {
            assert_eq!(
                torque[0].to_bits(),
                expected_clamped_x.to_bits(),
                "call {call_idx}: clamped integral torque {} != expected {}",
                torque[0],
                expected_clamped_x,
            );
        }

        // reset() then the identical call sequence reproduces the original
        // outputs bit-identically.
        pid.reset();
        let replay: Vec<[f64; 3]> = (0..4)
            .map(|_| control_torque(&mut pid, &nav_state, &reference_state, dt_s))
            .collect();
        for (call_idx, (before, after)) in outputs.iter().zip(replay.iter()).enumerate() {
            for axis_idx in 0..3 {
                assert_eq!(
                    before[axis_idx].to_bits(),
                    after[axis_idx].to_bits(),
                    "call {call_idx}, axis {axis_idx}: reset() must replay bitwise",
                );
            }
        }
    }

    /// (g) Non-finite navigation/reference/dt inputs are rejected before
    /// any state mutation.
    #[test]
    fn pid_rejects_non_finite_inputs() {
        let mut pid = PidController::new(pid_gains(KI, [1.0; 3])).unwrap();

        let bad_nav = nav(QUAT_IDENTITY, [f64::NAN, 0.0, 0.0]);
        let good_reference = reference(QUAT_IDENTITY, [0.0; 3]);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &bad_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        assert!(matches!(
            pid.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        let good_nav = nav(QUAT_IDENTITY, [0.0; 3]);
        let bad_reference = reference([f64::NAN, 0.0, 0.0, 0.0], [0.0; 3]);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &good_nav,
            reference: &bad_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        assert!(matches!(
            pid.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-finite dt_s would poison the integral state.
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: f64::NAN,
            nav: &good_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        assert!(matches!(
            pid.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn pid_gains_validation_rejects_bad_entries() {
        // Negative ki entry.
        let negative_ki = pid_gains([0.05, -0.06, 0.07], [1.0; 3]);
        assert!(matches!(
            negative_ki.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        // Zero integral limit (must be strictly positive).
        let zero_limit = pid_gains(KI, [1.0, 0.0, 1.0]);
        assert!(matches!(
            zero_limit.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        // NaN kp entry.
        let mut nan_kp = pid_gains(KI, [1.0; 3]);
        nan_kp.kp_nm_per_rad[1] = f64::NAN;
        assert!(matches!(
            nan_kp.validate(),
            Err(LeibnizError::Validation(_))
        ));

        // ki = 0 is allowed (disables the axis integral).
        pid_gains([0.0; 3], [1.0; 3]).validate().expect("valid");

        // Constructor propagates validation failures.
        assert!(matches!(
            PidController::new(zero_limit),
            Err(LeibnizError::Validation(_)),
        ));
    }
}
