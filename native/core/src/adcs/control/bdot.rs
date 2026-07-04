//! B-dot detumble controller (M6).
//!
//! Commands a magnetic dipole opposing the filtered body-frame field rate
//! (`m = -k * dB_B/dt`), consuming `ControlInputs::b_field_b_t` — the
//! FSW-side body-frame magnetic field in tesla. SI units: gain A*m^2*s/T,
//! filter time constant s. Frozen controller id: `bdot_detumble`.
//!
//! # Physics (why B-dot detumbles)
//!
//! For a body spinning at `omega` in a slowly varying inertial field, the
//! body-frame field rate is approximately `dB_B/dt = -cross(omega, B_B)`
//! (transport theorem, inertial variation neglected). The commanded dipole
//! is therefore `m = -k * dB_B/dt ~ k * cross(omega, B_B)`, and the
//! magnetic torque `tau = cross(m, B_B)` has nonpositive rotational power:
//!
//! `dot(tau, omega) = k * (dot(omega, B_B)^2 - |B_B|^2 * |omega|^2) <= 0`
//!
//! (Cauchy-Schwarz), i.e. B-dot monotonically dissipates rotational
//! kinetic energy except when `omega` is exactly parallel to the field.

use super::{AttitudeController, ControlInputs, ControllerOutput};
use crate::{
    math::numerics::{math::is_finite_vec3, quaternion::Quat},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_positive_finite,
    },
};

/// B-dot detumble configuration (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct BdotConfig {
    /// Dipole gain on the filtered field rate, A*m^2*s per tesla
    /// (dipole = gain times field rate, A*m^2 per tesla/s).
    pub gain_a_m2_s_per_t: f64,
    /// First-order filter time constant on dB_B/dt, seconds.
    pub filter_time_constant_s: f64,
}

impl BdotConfig {
    /// Structural validation: both parameters strictly positive and finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.gain_a_m2_s_per_t, "bdot config gain_a_m2_s_per_t")?;
        require_positive_finite(
            self.filter_time_constant_s,
            "bdot config filter_time_constant_s",
        )?;
        Ok(())
    }
}

/// `true` iff all four quaternion components are finite.
#[inline]
fn quat_is_finite(q: Quat) -> bool {
    q.iter().all(|component| component.is_finite())
}

/// B-dot detumble controller emitting [`ControllerOutput::Dipole`].
///
/// # Control law (FROZEN)
///
/// Per control call, with `b = inputs.b_field_b_t` (validation error
/// naming bdot when the pipeline supplied no magnetic field — the
/// request-level pairing check lives in the integration package, but the
/// controller self-guards):
///
/// - First tick (`prev_b` unset): emit a zero dipole and prime the filter
///   (store `prev_b = b`).
/// - Otherwise, per axis `i`:
///   1. `raw_i = (b_i - prev_b_i) / dt_s` (finite-difference field rate,
///      T/s)
///   2. `alpha = exp(-dt_s / filter_time_constant_s)` (first-order
///      low-pass)
///   3. `b_dot_filt_i = alpha * b_dot_filt_i + (1 - alpha) * raw_i`
///   4. `dipole_i = -gain * b_dot_filt_i` (A*m^2)
///
/// In both branches `prev_b = b` is stored afterwards.
///
/// Non-finite navigation, reference, or field inputs and non-positive or
/// non-finite `dt_s` are rejected with a validation error BEFORE computing
/// (the PD idiom): a controller must never emit NaN into the ZOH seam.
pub struct BdotController {
    config: BdotConfig,
    /// Body-frame field sample from the previous control call, tesla;
    /// `None` until the first call primes the filter (and after reset()).
    prev_b_t: Option<[f64; 3]>,
    /// Low-pass filtered body-frame field rate, tesla/s.
    b_dot_filt_t_per_s: [f64; 3],
}

impl BdotController {
    /// New B-dot controller with a validated configuration and cleared
    /// filter state.
    pub fn new(config: BdotConfig) -> LeibnizResult<Self> {
        config.validate()?;
        Ok(Self {
            config,
            prev_b_t: None,
            b_dot_filt_t_per_s: [0.0; 3],
        })
    }
}

impl AttitudeController for BdotController {
    fn controller_id(&self) -> &'static str {
        "bdot_detumble"
    }

    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        let nav = inputs.nav;
        let reference = inputs.reference;

        // Reject non-finite inputs BEFORE computing anything (PD idiom):
        // NaN commands must never reach the ZOH seam, and the filter state
        // must never be poisoned.
        if !quat_is_finite(nav.q_bi) || !is_finite_vec3(nav.omega_b_rad_s) {
            return Err(LeibnizError::validation(
                "BdotController: navigation state contains non-finite components",
            ));
        }
        if !quat_is_finite(reference.q_ri) || !is_finite_vec3(reference.omega_ref_b_rad_s) {
            return Err(LeibnizError::validation(
                "BdotController: attitude reference contains non-finite components",
            ));
        }
        let Some(b) = inputs.b_field_b_t else {
            return Err(LeibnizError::validation(
                "bdot controller requires the body-frame magnetic field: \
                 ControlInputs::b_field_b_t is None (no magnetic-field model \
                 configured in the AOCS environment)",
            ));
        };
        if !is_finite_vec3(b) {
            return Err(LeibnizError::validation(
                "bdot controller: body-frame magnetic field b_field_b_t \
                 contains non-finite components",
            ));
        }
        if !inputs.dt_s.is_finite() || inputs.dt_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "bdot controller: dt_s must be finite and strictly positive \
                 (it divides the field difference), got {}",
                inputs.dt_s,
            )));
        }

        // FROZEN control law — see the type-level doc comment.
        let dipole_a_m2 = if let Some(prev_b) = self.prev_b_t {
            let dt_s = inputs.dt_s;
            let alpha = (-dt_s / self.config.filter_time_constant_s).exp();
            let mut dipole = [0.0; 3];
            for axis in 0..3 {
                let raw = (b[axis] - prev_b[axis]) / dt_s;
                self.b_dot_filt_t_per_s[axis] =
                    alpha * self.b_dot_filt_t_per_s[axis] + (1.0 - alpha) * raw;
                dipole[axis] = -self.config.gain_a_m2_s_per_t * self.b_dot_filt_t_per_s[axis];
            }
            dipole
        } else {
            // First tick primes the filter: no field rate yet.
            [0.0; 3]
        };
        self.prev_b_t = Some(b);
        Ok(ControllerOutput::Dipole { dipole_a_m2 })
    }

    /// Clears the previous field sample and the field-rate filter state.
    fn reset(&mut self) {
        self.prev_b_t = None;
        self.b_dot_filt_t_per_s = [0.0; 3];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{estimation::NavigationState, guidance::AttitudeReference},
        math::numerics::{
            math::{cross3, dot3, norm3, normalize3},
            quaternion::{QUAT_IDENTITY, quat_from_axis_angle, quat_rotate_inv},
        },
    };

    const GAIN: f64 = 5.0e4;
    const TAU_FILTER_S: f64 = 1.0;

    fn config() -> BdotConfig {
        BdotConfig {
            gain_a_m2_s_per_t: GAIN,
            filter_time_constant_s: TAU_FILTER_S,
        }
    }

    fn reference() -> AttitudeReference {
        AttitudeReference {
            q_ri: QUAT_IDENTITY,
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        }
    }

    fn nav(q_bi: [f64; 4], omega_b_rad_s: [f64; 3]) -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi,
            omega_b_rad_s,
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn control_dipole(
        controller: &mut BdotController,
        nav: &NavigationState,
        reference: &AttitudeReference,
        b_field_b_t: Option<[f64; 3]>,
        dt_s: f64,
    ) -> [f64; 3] {
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s,
            nav,
            reference,
            wheel_momenta_nms: &[],
            b_field_b_t,
        };
        let output = controller.control(&inputs).expect("control succeeds");
        // Exhaustive match (no wildcard arm) per the scaffold-frozen
        // `ControllerOutput` contract.
        match output {
            ControllerOutput::Dipole { dipole_a_m2 } => dipole_a_m2,
            ControllerOutput::BodyTorque { .. } | ControllerOutput::Both { .. } => {
                panic!("B-dot must emit Dipole, got {output:?}")
            }
        }
    }

    /// (e) Fixed 6-sample field sequence, dt 0.25, tau_filter 1.0: the
    /// dipole sequence bit-matches an independent hand recursion with
    /// identical operation order; the first call emits exactly zero;
    /// reset() then replay reproduces the sequence bitwise.
    #[test]
    fn bdot_filter_recursion_bit_matches_hand_recursion() {
        let dt_s = 0.25;
        let fields: [[f64; 3]; 6] = [
            [2.0e-5, -1.0e-5, 1.5e-5],
            [1.9e-5, -0.8e-5, 1.6e-5],
            [1.7e-5, -0.5e-5, 1.8e-5],
            [1.4e-5, -0.1e-5, 1.9e-5],
            [1.0e-5, 0.3e-5, 2.0e-5],
            [0.6e-5, 0.7e-5, 1.9e-5],
        ];
        let nav_state = nav(QUAT_IDENTITY, [0.02, -0.01, 0.03]);
        let reference_state = reference();
        let mut controller = BdotController::new(config()).unwrap();

        let run = |controller: &mut BdotController| -> Vec<[f64; 3]> {
            fields
                .iter()
                .map(|&b| control_dipole(controller, &nav_state, &reference_state, Some(b), dt_s))
                .collect()
        };
        let dipoles = run(&mut controller);

        // First call primes the filter: exactly zero dipole.
        assert_eq!(dipoles[0], [0.0; 3], "first tick must emit zero dipole");

        // Independent hand recursion, identical operation order.
        let mut prev_b: Option<[f64; 3]> = None;
        let mut filt = [0.0; 3];
        for (sample_idx, &b) in fields.iter().enumerate() {
            let expected = if let Some(prev) = prev_b {
                let alpha = (-dt_s / TAU_FILTER_S).exp();
                let mut dipole = [0.0; 3];
                for axis in 0..3 {
                    let raw = (b[axis] - prev[axis]) / dt_s;
                    filt[axis] = alpha * filt[axis] + (1.0 - alpha) * raw;
                    dipole[axis] = -GAIN * filt[axis];
                }
                dipole
            } else {
                [0.0; 3]
            };
            prev_b = Some(b);
            for axis in 0..3 {
                assert_eq!(
                    dipoles[sample_idx][axis].to_bits(),
                    expected[axis].to_bits(),
                    "sample {sample_idx}, axis {axis}: dipole {} != hand recursion {}",
                    dipoles[sample_idx][axis],
                    expected[axis],
                );
            }
        }

        // reset() then replay reproduces the sequence bitwise.
        controller.reset();
        let replay = run(&mut controller);
        for (sample_idx, (before, after)) in dipoles.iter().zip(replay.iter()).enumerate() {
            for axis in 0..3 {
                assert_eq!(
                    before[axis].to_bits(),
                    after[axis].to_bits(),
                    "sample {sample_idx}, axis {axis}: reset() must replay bitwise",
                );
            }
        }
    }

    /// (f) Dissipation sign: a body spinning in a constant inertial field
    /// commands a dipole whose magnetic torque has nonpositive rotational
    /// power once the filter has converged.
    #[test]
    fn bdot_torque_power_is_dissipative() {
        let b_inertial_t = [2.0e-5, 0.0, 1.5e-5];
        let omega_b_rad_s = [0.05, -0.03, 0.08];
        let omega_mag = norm3(omega_b_rad_s);
        let spin_axis = normalize3(omega_b_rad_s).expect("nonzero spin axis");
        let dt_s = 0.1; // 10 Hz
        let reference_state = reference();
        let mut controller = BdotController::new(config()).unwrap();

        for sample_idx in 0..50 {
            // Exact attitude at t: rotation about the (body-fixed) spin
            // axis by |omega| * t; B_body = C_BI^T * B_I.
            let t_s = dt_s * f64::from(sample_idx);
            let q_bi = quat_from_axis_angle(spin_axis, omega_mag * t_s).unwrap();
            let b_body_t = quat_rotate_inv(q_bi, b_inertial_t);
            let nav_state = nav(q_bi, omega_b_rad_s);
            let dipole = control_dipole(
                &mut controller,
                &nav_state,
                &reference_state,
                Some(b_body_t),
                dt_s,
            );

            // After 10 samples the filter has converged enough that the
            // magnetic torque power dot(cross(m, B), omega) is nonpositive
            // at every subsequent sample.
            if sample_idx >= 10 {
                let torque_nm = cross3(dipole, b_body_t);
                let power_w = dot3(torque_nm, omega_b_rad_s);
                assert!(
                    power_w <= 0.0,
                    "sample {sample_idx}: rotational power {power_w:e} must be <= 0",
                );
            }
        }
    }

    /// (g) Missing `b_field_b_t` returns a validation error naming bdot;
    /// non-finite nav/reference/field inputs are rejected.
    #[test]
    fn bdot_rejects_missing_field_and_non_finite_inputs() {
        let mut controller = BdotController::new(config()).unwrap();
        let good_nav = nav(QUAT_IDENTITY, [0.01, 0.0, 0.0]);
        let good_reference = reference();

        // Missing magnetic field: validation error naming bdot.
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &good_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        match controller.control(&inputs) {
            Err(LeibnizError::Validation(message)) => {
                assert!(
                    message.contains("bdot") && message.contains("b_field_b_t"),
                    "error must name bdot and the missing magnetic field, got: \
                     {message}",
                );
            }
            other => panic!("expected a validation error, got {other:?}"),
        }

        // Non-finite navigation state.
        let bad_nav = nav(QUAT_IDENTITY, [f64::NAN, 0.0, 0.0]);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &bad_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: Some([2.0e-5, 0.0, 1.5e-5]),
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-finite reference.
        let bad_reference = AttitudeReference {
            q_ri: [f64::NAN, 0.0, 0.0, 0.0],
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        };
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &good_nav,
            reference: &bad_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: Some([2.0e-5, 0.0, 1.5e-5]),
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-finite field sample.
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &good_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: Some([f64::NAN, 0.0, 1.5e-5]),
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-positive dt_s (divides the field difference).
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.0,
            nav: &good_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: Some([2.0e-5, 0.0, 1.5e-5]),
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn bdot_config_validation_rejects_bad_entries() {
        let zero_gain = BdotConfig {
            gain_a_m2_s_per_t: 0.0,
            filter_time_constant_s: 1.0,
        };
        assert!(matches!(
            zero_gain.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        let negative_tau = BdotConfig {
            gain_a_m2_s_per_t: 1.0e4,
            filter_time_constant_s: -1.0,
        };
        assert!(matches!(
            negative_tau.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        let nan_gain = BdotConfig {
            gain_a_m2_s_per_t: f64::NAN,
            filter_time_constant_s: 1.0,
        };
        assert!(matches!(
            nan_gain.validate(),
            Err(LeibnizError::Validation(_)),
        ));

        // Constructor propagates validation failures.
        assert!(matches!(
            BdotController::new(zero_gain),
            Err(LeibnizError::Validation(_)),
        ));

        config().validate().expect("reference config is valid");
    }
}
