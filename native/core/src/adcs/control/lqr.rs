//! Per-axis analytic-CARE LQR attitude controller (M6).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; SI units (kg*m^2 inertia, N*m torque, rad, rad/s).
//! Frozen controller id: `lqr`.
//!
//! # Per-axis decoupling (documented approximation)
//!
//! Each body axis is designed independently as the double integrator
//! `J_i * theta_ddot = u` linearized about the reference. This decoupling
//! assumes near-principal-axis inertia (diagonal-dominant `J`) and small
//! gyroscopic coupling (`omega x J omega` negligible relative to the
//! control torque). A dense (coupled) CARE solver arrives later per the
//! plan; this per-axis closed form is exact for the scalar CARE.

use super::{AttitudeController, ControlInputs, ControllerOutput};
use crate::{
    math::numerics::{
        math::{is_finite_vec3, sub3},
        quaternion::{Quat, quat_error, quat_rotation_vector},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// LQR design configuration for the per-axis linearized attitude error
/// dynamics (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct LqrConfig {
    /// FSW-side assumed principal-axis body inertia diagonal, kg*m^2 —
    /// deliberately independent of the truth `MassProperties` so inertia
    /// knowledge-error studies can skew it.
    pub inertia_b_kg_m2_diag: [f64; 3],
    /// State weight on the attitude error, 1/rad^2, per axis.
    pub q_angle_per_rad2: [f64; 3],
    /// State weight on the rate error, s^2/rad^2, per axis.
    pub q_rate_s2_per_rad2: [f64; 3],
    /// Control weight, 1/(N*m)^2, per axis.
    pub r_per_n2m2: [f64; 3],
}

impl LqrConfig {
    /// Structural validation: every entry strictly positive and finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        for (label, values) in [
            ("inertia_b_kg_m2_diag", &self.inertia_b_kg_m2_diag),
            ("q_angle_per_rad2", &self.q_angle_per_rad2),
            ("q_rate_s2_per_rad2", &self.q_rate_s2_per_rad2),
            ("r_per_n2m2", &self.r_per_n2m2),
        ] {
            for (axis, &value) in values.iter().enumerate() {
                if !value.is_finite() || value <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "LqrConfig: {label}[{axis}] must be finite and strictly \
                         positive, got {value}",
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

/// Per-axis analytic-CARE LQR attitude controller.
///
/// # Gain design (PREPARE time, in the constructor)
///
/// Per axis, for the double integrator `J * theta_ddot = u` with state
/// `[theta, theta_dot]`, `A = [[0, 1], [0, 0]]`, `B = [0, 1/J]^T`,
/// `Q = diag(q1, q2)`, scalar `R = r`, the unique stabilizing solution
/// `P = [[p1, p2], [p2, p3]]` of the continuous algebraic Riccati equation
/// `A^T P + P A - P B (1/r) B^T P + Q = 0` is
///
/// - `p2 = J * sqrt(r * q1)`
/// - `p3 = J * sqrt(r) * sqrt(q2 + 2 * J * sqrt(r * q1))`
/// - `p1 = p2 * p3 / (r * J^2)`
///
/// and the gain row `K = (1/(r*J)) * [p2, p3]` reduces to
/// `kp = sqrt(q1 / r)` and `kd = sqrt((q2 + 2*J*sqrt(r*q1)) / r)`.
/// The gains are computed once here and stored.
///
/// # Runtime law (FROZEN — identical structure to the M4 PD)
///
/// 1. `dq = quat_error(reference.q_ri, nav.q_bi)`
/// 2. `e_rad = quat_rotation_vector(dq)`
/// 3. `omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s`
/// 4. Per axis `i`: `tau_i = -kp_i * e_i - kd_i * omega_err_i` (N*m),
///    returned as [`ControllerOutput::BodyTorque`].
///
/// Non-finite navigation or reference components are rejected with a
/// validation error BEFORE computing (the PD idiom): a controller must
/// never emit NaN commands into the ZOH actuator seam.
pub struct LqrController {
    /// Solved proportional gain diagonal, N*m/rad.
    kp_nm_per_rad: [f64; 3],
    /// Solved derivative gain diagonal, N*m*s/rad.
    kd_nms_per_rad: [f64; 3],
}

impl LqrController {
    /// New LQR controller: validates the design configuration and solves
    /// the per-axis analytic CARE for the gain diagonals.
    pub fn new(config: LqrConfig) -> LeibnizResult<Self> {
        config.validate()?;
        let mut kp_nm_per_rad = [0.0; 3];
        let mut kd_nms_per_rad = [0.0; 3];
        for axis in 0..3 {
            let j = config.inertia_b_kg_m2_diag[axis];
            let q1 = config.q_angle_per_rad2[axis];
            let q2 = config.q_rate_s2_per_rad2[axis];
            let r = config.r_per_n2m2[axis];
            // Stabilizing CARE branch (positive square roots): see the
            // type-level doc comment for the closed form.
            let p2 = j * (r * q1).sqrt();
            let p3 = j * r.sqrt() * (q2 + 2.0 * j * (r * q1).sqrt()).sqrt();
            let rj = r * j;
            kp_nm_per_rad[axis] = p2 / rj;
            kd_nms_per_rad[axis] = p3 / rj;
        }
        Ok(Self {
            kp_nm_per_rad,
            kd_nms_per_rad,
        })
    }

    /// Solved per-axis (kp, kd) gain diagonals: N*m/rad and N*m*s/rad.
    /// Exposed for tests and telemetry.
    pub fn gains(&self) -> ([f64; 3], [f64; 3]) {
        (self.kp_nm_per_rad, self.kd_nms_per_rad)
    }
}

impl AttitudeController for LqrController {
    fn controller_id(&self) -> &'static str {
        "lqr"
    }

    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        let nav = inputs.nav;
        let reference = inputs.reference;

        // Reject non-finite inputs BEFORE computing anything (PD idiom):
        // NaN commands must never reach the ZOH actuator seam.
        if !quat_is_finite(nav.q_bi) || !is_finite_vec3(nav.omega_b_rad_s) {
            return Err(LeibnizError::validation(
                "LqrController: navigation state contains non-finite components",
            ));
        }
        if !quat_is_finite(reference.q_ri) || !is_finite_vec3(reference.omega_ref_b_rad_s) {
            return Err(LeibnizError::validation(
                "LqrController: attitude reference contains non-finite components",
            ));
        }

        // FROZEN runtime law — identical structure to the M4 PD.
        let dq = quat_error(reference.q_ri, nav.q_bi);
        let e_rad = quat_rotation_vector(dq);
        let omega_err = sub3(nav.omega_b_rad_s, reference.omega_ref_b_rad_s);

        let kp = self.kp_nm_per_rad;
        let kd = self.kd_nms_per_rad;
        let torque_b_nm = [
            -(kp[0] * e_rad[0]) - kd[0] * omega_err[0],
            -(kp[1] * e_rad[1]) - kd[1] * omega_err[1],
            -(kp[2] * e_rad[2]) - kd[2] * omega_err[2],
        ];
        Ok(ControllerOutput::BodyTorque { torque_b_nm })
    }

    /// Explicit, documented no-op: the LQR law is memoryless (the CARE is
    /// solved once at prepare time; there is no integrator or filter
    /// state). The `FswPipeline` still calls reset() on every guidance
    /// mode transition.
    fn reset(&mut self) {}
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

    /// Milestone key config: J diag [10, 10, 8], q_angle 1, q_rate 10,
    /// r 100 on every axis.
    fn key_config() -> LqrConfig {
        LqrConfig {
            inertia_b_kg_m2_diag: [10.0, 10.0, 8.0],
            q_angle_per_rad2: [1.0, 1.0, 1.0],
            q_rate_s2_per_rad2: [10.0, 10.0, 10.0],
            r_per_n2m2: [100.0, 100.0, 100.0],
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
        match output {
            ControllerOutput::BodyTorque { torque_b_nm } => torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                panic!("LQR must emit BodyTorque, got {output:?}")
            }
        }
    }

    /// (c) MILESTONE KEY TEST: LQR gains versus the offline CARE baseline.
    ///
    /// (i) `gains()` equals the hardcoded offline baseline: kp exactly
    /// [0.1, 0.1, 0.1] and kd = [sqrt(2.1), sqrt(2.1), sqrt(1.7)] to
    /// relative 1e-12. The kd constants were computed offline from the
    /// CARE closed form kd = sqrt((q2 + 2*J*sqrt(r*q1))/r).
    ///
    /// (ii) INDEPENDENT residual oracle: reconstruct P per axis from
    /// (p1, p2, p3) and assert every entry of
    /// `A^T P + P A - P B (1/r) B^T P + Q` has absolute value <= 1e-12.
    /// This verifies P solves the CARE without reusing the gain formula.
    ///
    /// (iii) P is positive definite (p1 > 0, det(P) > 0): the stabilizing
    /// branch.
    #[test]
    fn lqr_gains_match_offline_care_baseline() {
        let config = key_config();
        let controller = LqrController::new(config.clone()).unwrap();
        let (kp, kd) = controller.gains();

        // (i) Offline baseline, hardcoded f64 literals: kp = sqrt(q1/r)
        // exactly 0.1 per axis; kd = sqrt(2.1) for J = 10 and sqrt(1.7)
        // for J = 8.
        const KD_SQRT_2_1: f64 = 1.449137674618944;
        const KD_SQRT_1_7: f64 = 1.3038404810405297;
        let kd_baseline = [KD_SQRT_2_1, KD_SQRT_2_1, KD_SQRT_1_7];
        for axis in 0..3 {
            assert_eq!(
                kp[axis], 0.1,
                "axis {axis}: kp {} must equal the offline baseline 0.1 exactly",
                kp[axis],
            );
            let rel = ((kd[axis] - kd_baseline[axis]) / kd_baseline[axis]).abs();
            assert!(
                rel <= 1.0e-12,
                "axis {axis}: kd {} vs baseline {}, relative error {rel:e} > 1e-12",
                kd[axis],
                kd_baseline[axis],
            );
        }

        // (ii) Independent CARE residual oracle per axis.
        for axis in 0..3 {
            let j = config.inertia_b_kg_m2_diag[axis];
            let q1 = config.q_angle_per_rad2[axis];
            let q2 = config.q_rate_s2_per_rad2[axis];
            let r = config.r_per_n2m2[axis];
            let p2 = j * (r * q1).sqrt();
            let p3 = j * r.sqrt() * (q2 + 2.0 * j * (r * q1).sqrt()).sqrt();
            let p1 = p2 * p3 / (r * j * j);

            // A = [[0,1],[0,0]], B = [0, 1/J]^T, Q = diag(q1, q2):
            // A^T P + P A = [[0, p1], [p1, 2*p2]];
            // P B (1/r) B^T P = (1/r) * [[(p2/J)^2, (p2/J)*(p3/J)],
            //                            [(p2/J)*(p3/J), (p3/J)^2]].
            let pb = [p2 / j, p3 / j];
            let residual = [
                [0.0 - pb[0] * pb[0] / r + q1, p1 - pb[0] * pb[1] / r],
                [p1 - pb[1] * pb[0] / r, 2.0 * p2 - pb[1] * pb[1] / r + q2],
            ];
            for (row, residual_row) in residual.iter().enumerate() {
                for (col, &entry) in residual_row.iter().enumerate() {
                    assert!(
                        entry.abs() <= 1.0e-12,
                        "axis {axis}: CARE residual[{row}][{col}] = {entry:e} \
                         exceeds 1e-12",
                    );
                }
            }

            // (iii) Positive definite P: the stabilizing branch.
            let det = p1 * p3 - p2 * p2;
            assert!(p1 > 0.0, "axis {axis}: p1 = {p1} must be > 0");
            assert!(det > 0.0, "axis {axis}: det(P) = {det} must be > 0");
        }
    }

    /// (d) The LQR runtime law bit-matches a PD built with `gains()` for
    /// fixed inputs, and reset() is pure (bit-identical outputs across
    /// it).
    #[test]
    fn lqr_runtime_bit_matches_pd_with_solved_gains_and_reset_is_pure() {
        let mut lqr = LqrController::new(key_config()).unwrap();
        let (kp, kd) = lqr.gains();
        let mut pd = QuaternionFeedbackPd::new(PdGains {
            kp_nm_per_rad: kp,
            kd_nms_per_rad: kd,
        })
        .unwrap();

        let axis = [0.6, 0.64, 0.48];
        let q_ref = quat_from_axis_angle(axis, 0.3).unwrap();
        let cases = [
            (
                nav(
                    quat_mul(q_ref, quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).unwrap()),
                    [0.01, -0.004, 0.002],
                ),
                reference(q_ref, [0.0, 0.001, 0.0]),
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
        ];

        for (case_idx, (nav_state, reference_state)) in cases.iter().enumerate() {
            let tau_lqr = control_torque(&mut lqr, nav_state, reference_state);
            let tau_pd = control_torque(&mut pd, nav_state, reference_state);
            for axis_idx in 0..3 {
                assert_eq!(
                    tau_lqr[axis_idx].to_bits(),
                    tau_pd[axis_idx].to_bits(),
                    "case {case_idx}, axis {axis_idx}: LQR {} != PD {}",
                    tau_lqr[axis_idx],
                    tau_pd[axis_idx],
                );
            }
        }

        // reset() purity: bit-identical outputs across it.
        let (nav_state, reference_state) = &cases[0];
        let before = control_torque(&mut lqr, nav_state, reference_state);
        lqr.reset();
        let after = control_torque(&mut lqr, nav_state, reference_state);
        for axis_idx in 0..3 {
            assert_eq!(
                before[axis_idx].to_bits(),
                after[axis_idx].to_bits(),
                "axis {axis_idx}: control must be pure across reset()",
            );
        }
    }

    /// (g) Non-finite navigation/reference inputs are rejected.
    #[test]
    fn lqr_rejects_non_finite_inputs() {
        let mut lqr = LqrController::new(key_config()).unwrap();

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
            lqr.control(&inputs),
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
            lqr.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn lqr_config_validation_rejects_bad_entries() {
        let mut zero_inertia = key_config();
        zero_inertia.inertia_b_kg_m2_diag[2] = 0.0;
        assert!(matches!(
            zero_inertia.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        let mut negative_r = key_config();
        negative_r.r_per_n2m2[0] = -1.0;
        assert!(matches!(
            negative_r.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        let mut nan_q = key_config();
        nan_q.q_rate_s2_per_rad2[1] = f64::NAN;
        assert!(matches!(nan_q.validate(), Err(LeibnizError::Validation(_))));

        // Constructor propagates validation failures.
        assert!(matches!(
            LqrController::new(zero_inertia),
            Err(LeibnizError::Validation(_)),
        ));

        key_config().validate().expect("key config is valid");
    }
}
