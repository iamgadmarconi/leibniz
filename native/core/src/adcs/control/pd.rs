//! Quaternion-feedback PD attitude controller (M4).
//!
//! FROZEN quaternion convention: scalar-first Hamilton `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`. Gains are SI:
//! N*m/rad proportional, N*m*s/rad derivative.

use super::{AttitudeController, ControlInputs, ControllerOutput};
use crate::{
    math::numerics::{
        math::{is_finite_vec3, sub3},
        quaternion::{Quat, quat_error, quat_rotation_vector},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Per-axis PD gains (SI units).
#[derive(Debug, Clone, PartialEq)]
pub struct PdGains {
    /// Proportional gains, N*m per rad, per body axis.
    pub kp_nm_per_rad: [f64; 3],
    /// Derivative gains, N*m*s per rad, per body axis.
    pub kd_nms_per_rad: [f64; 3],
}

impl PdGains {
    /// Structural validation of the gain set: every entry must be finite
    /// and strictly positive (a zero-gain axis is dead configuration).
    pub fn validate(&self) -> LeibnizResult<()> {
        for (label, gains) in [
            ("kp_nm_per_rad", &self.kp_nm_per_rad),
            ("kd_nms_per_rad", &self.kd_nms_per_rad),
        ] {
            for (axis, &gain) in gains.iter().enumerate() {
                if !gain.is_finite() || gain <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "PdGains: {label}[{axis}] must be finite and strictly \
                         positive, got {gain}",
                    )));
                }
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

/// Quaternion-feedback PD controller. Internal representation is owned by
/// the adcs-control package.
///
/// # Control law (FROZEN — the milestone analytic settle test depends on it)
///
/// 1. `dq = quat_error(reference.q_ri, nav.q_bi)`
///    (`math/numerics/quaternion`): the canonicalized error quaternion of
///    the body relative to the reference. Canonicalization (`qw >= 0`)
///    handles the quaternion double cover, so `q` and `-q` command
///    identical torques.
/// 2. `e_rad = quat_rotation_vector(dq)`: the exact eigenaxis rotation
///    vector, magnitude in `[0, pi]` rad.
/// 3. `omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s`,
///    componentwise. Approximation: the reference rate is expressed in
///    reference axes, which coincide with body axes to first order in the
///    attitude error; exact frame transport of the reference rate arrives
///    with M6 slew shaping. The reference angular acceleration
///    (`alpha_ref_b_rad_s2`) is not consumed in M4 (no feed-forward term).
/// 4. Per axis `i`: `tau_i = -kp_i * e_i - kd_i * omega_err_i` (N*m),
///    returned as [`ControllerOutput::BodyTorque`].
///
/// Non-finite navigation or reference components are rejected with a
/// validation error BEFORE computing: a controller must never emit NaN
/// commands into the ZOH actuator seam.
///
/// # Linearized closed loop (gain selection)
///
/// With one wheel per body axis and unclamped allocation, the per-axis
/// closed-loop dynamics linearize to
///
/// `J_eff_ii * theta_ddot = -kp_i * theta - kd_i * theta_dot`.
///
/// Critical damping is `kd = 2 * sqrt(kp * J_eff)`. Choosing
/// `kp = J_eff * omega_n^2` and `kd = 2 * J_eff * omega_n` yields the
/// critically damped error envelope
///
/// `theta(t) = theta_0 * (1 + omega_n * t) * exp(-omega_n * t)`,
///
/// which is the closed form used by the M4 rest-to-rest settle key test.
pub struct QuaternionFeedbackPd {
    gains: PdGains,
}

impl QuaternionFeedbackPd {
    /// New PD controller with validated gains.
    pub fn new(gains: PdGains) -> LeibnizResult<Self> {
        gains.validate()?;
        Ok(Self { gains })
    }
}

impl AttitudeController for QuaternionFeedbackPd {
    fn controller_id(&self) -> &'static str {
        "quaternion_feedback_pd"
    }

    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        let nav = inputs.nav;
        let reference = inputs.reference;

        // Reject non-finite inputs BEFORE computing anything: NaN commands
        // must never reach the ZOH actuator seam.
        if !quat_is_finite(nav.q_bi) || !is_finite_vec3(nav.omega_b_rad_s) {
            return Err(LeibnizError::validation(
                "QuaternionFeedbackPd: navigation state contains non-finite \
                 components",
            ));
        }
        if !quat_is_finite(reference.q_ri) || !is_finite_vec3(reference.omega_ref_b_rad_s) {
            return Err(LeibnizError::validation(
                "QuaternionFeedbackPd: attitude reference contains non-finite \
                 components",
            ));
        }

        // FROZEN control law — see the type-level doc comment.
        let dq = quat_error(reference.q_ri, nav.q_bi);
        let e_rad = quat_rotation_vector(dq);
        let omega_err = sub3(nav.omega_b_rad_s, reference.omega_ref_b_rad_s);

        let kp = self.gains.kp_nm_per_rad;
        let kd = self.gains.kd_nms_per_rad;
        let torque_b_nm = [
            -(kp[0] * e_rad[0]) - kd[0] * omega_err[0],
            -(kp[1] * e_rad[1]) - kd[1] * omega_err[1],
            -(kp[2] * e_rad[2]) - kd[2] * omega_err[2],
        ];
        Ok(ControllerOutput::BodyTorque { torque_b_nm })
    }

    fn reset(&mut self) {
        // Explicit no-op: the PD law is memoryless (no integral or filter
        // state to clear). The FswPipeline still calls reset() on every
        // guidance mode transition; stateful controllers (M5+ PID, LQR)
        // implement it meaningfully.
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{estimation::NavigationState, guidance::AttitudeReference},
        math::numerics::{
            math::{dot3, norm3},
            quaternion::{QUAT_IDENTITY, quat_from_axis_angle, quat_mul},
        },
    };

    const KP: [f64; 3] = [0.5, 0.6, 0.7];
    const KD: [f64; 3] = [2.0, 2.2, 2.4];

    fn gains() -> PdGains {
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
        controller: &mut QuaternionFeedbackPd,
        nav: &NavigationState,
        reference: &AttitudeReference,
    ) -> [f64; 3] {
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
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
                panic!("PD must emit BodyTorque, got {output:?}")
            }
        }
    }

    #[test]
    fn pd_matches_hand_computed_law_bit_for_bit() {
        let axis = [0.6, 0.64, 0.48];
        assert!(
            (norm3(axis) - 1.0).abs() <= 1.0e-12,
            "test axis must be unit within 1e-12",
        );
        let q_ref = quat_from_axis_angle(axis, 0.3).unwrap();
        let q = quat_mul(q_ref, quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).unwrap());
        let omega = [0.01, -0.004, 0.002];
        let omega_ref = [0.0, 0.001, 0.0];

        let mut controller = QuaternionFeedbackPd::new(gains()).unwrap();
        let torque = control_torque(
            &mut controller,
            &nav(q, omega),
            &reference(q_ref, omega_ref),
        );

        // The same frozen formula recomputed with the identical quaternion
        // helpers must reproduce the output bit for bit (tolerance 0).
        let dq = quat_error(q_ref, q);
        let e_rad = quat_rotation_vector(dq);
        let omega_err = sub3(omega, omega_ref);
        let expected = [
            -(KP[0] * e_rad[0]) - KD[0] * omega_err[0],
            -(KP[1] * e_rad[1]) - KD[1] * omega_err[1],
            -(KP[2] * e_rad[2]) - KD[2] * omega_err[2],
        ];
        for axis_idx in 0..3 {
            assert_eq!(
                torque[axis_idx].to_bits(),
                expected[axis_idx].to_bits(),
                "axis {axis_idx}: torque {} != expected {}",
                torque[axis_idx],
                expected[axis_idx],
            );
        }
    }

    #[test]
    fn pd_small_angle_linearity_and_decoupling() {
        let theta = 1.0e-6; // rad, pure error about body x
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], theta).unwrap();
        let mut controller = QuaternionFeedbackPd::new(gains()).unwrap();
        let torque = control_torque(
            &mut controller,
            &nav(q, [0.0; 3]),
            &reference(QUAT_IDENTITY, [0.0; 3]),
        );

        let expected_x = -KP[0] * theta;
        let rel = ((torque[0] - expected_x) / expected_x).abs();
        assert!(
            rel <= 1.0e-9,
            "tau_x = {} vs -kp_x*theta = {expected_x}, relative error {rel:e} > 1e-9",
            torque[0],
        );
        assert_eq!(torque[1], 0.0, "tau_y must be exactly zero");
        assert_eq!(torque[2], 0.0, "tau_z must be exactly zero");
    }

    #[test]
    fn pd_double_cover_invariance() {
        let axis = [0.6, 0.64, 0.48];
        let q_ref = quat_from_axis_angle(axis, 0.3).unwrap();
        let q = quat_mul(q_ref, quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).unwrap());
        let q_negated = [-q[0], -q[1], -q[2], -q[3]];
        let omega = [0.01, -0.004, 0.002];
        let omega_ref = [0.0, 0.001, 0.0];

        let mut controller = QuaternionFeedbackPd::new(gains()).unwrap();
        let torque_pos = control_torque(
            &mut controller,
            &nav(q, omega),
            &reference(q_ref, omega_ref),
        );
        let torque_neg = control_torque(
            &mut controller,
            &nav(q_negated, omega),
            &reference(q_ref, omega_ref),
        );
        for axis_idx in 0..3 {
            assert_eq!(
                torque_pos[axis_idx].to_bits(),
                torque_neg[axis_idx].to_bits(),
                "axis {axis_idx}: q and -q must command bit-identical torque \
                 (quat_error canonicalizes)",
            );
        }
    }

    #[test]
    fn pd_sign_convention_is_restoring() {
        let mut controller = QuaternionFeedbackPd::new(gains()).unwrap();

        // Three fixed attitude-error cases with zero rates: the torque must
        // oppose the eigenaxis error vector (restoring).
        let cases: [([f64; 3], f64); 3] = [
            ([1.0, 0.0, 0.0], 0.3),
            ([0.0, -1.0, 0.5], 0.8),
            ([0.2, 0.5, -1.0], 1.5),
        ];
        for (case_idx, (axis, angle)) in cases.into_iter().enumerate() {
            let q = quat_from_axis_angle(axis, angle).unwrap();
            let torque = control_torque(
                &mut controller,
                &nav(q, [0.0; 3]),
                &reference(QUAT_IDENTITY, [0.0; 3]),
            );
            let e_rad = quat_rotation_vector(quat_error(QUAT_IDENTITY, q));
            assert!(
                dot3(torque, e_rad) < 0.0,
                "case {case_idx}: dot(tau, e_rad) = {} must be strictly negative",
                dot3(torque, e_rad),
            );
        }

        // Zero attitude error, pure rate error: the torque must oppose the
        // rate error (damping).
        let q_hold = quat_from_axis_angle([0.0, 1.0, 0.0], 0.4).unwrap();
        let omega_err = [0.02, -0.01, 0.005];
        let torque = control_torque(
            &mut controller,
            &nav(q_hold, omega_err),
            &reference(q_hold, [0.0; 3]),
        );
        assert!(
            dot3(torque, omega_err) < 0.0,
            "dot(tau, omega_err) = {} must be strictly negative",
            dot3(torque, omega_err),
        );
    }

    #[test]
    fn pd_rejects_non_finite_inputs() {
        let mut controller = QuaternionFeedbackPd::new(gains()).unwrap();

        // NaN in the navigation angular rate.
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
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        // NaN in the reference quaternion.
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
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn gains_validation_rejects_nonpositive_and_nonfinite() {
        // kp entry exactly zero (dead axis).
        let zero_kp = PdGains {
            kp_nm_per_rad: [0.0, 0.6, 0.7],
            kd_nms_per_rad: KD,
        };
        assert!(matches!(
            zero_kp.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        // Negative kd entry.
        let negative_kd = PdGains {
            kp_nm_per_rad: KP,
            kd_nms_per_rad: [2.0, -2.2, 2.4],
        };
        assert!(matches!(
            negative_kd.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        // NaN kp entry.
        let nan_kp = PdGains {
            kp_nm_per_rad: [0.5, f64::NAN, 0.7],
            kd_nms_per_rad: KD,
        };
        assert!(matches!(
            nan_kp.validate(),
            Err(LeibnizError::Validation(_))
        ));

        // Constructor propagates validation failures.
        assert!(matches!(
            QuaternionFeedbackPd::new(zero_kp),
            Err(LeibnizError::Validation(_)),
        ));

        // The reference gain set is valid.
        gains().validate().expect("valid gains");
    }
}
