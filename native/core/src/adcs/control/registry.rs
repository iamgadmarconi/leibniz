//! Attitude controller configuration and closed-set registry (M4).

use super::{
    AttitudeController,
    pd::{PdGains, QuaternionFeedbackPd},
};
use crate::runtime::errors::LeibnizResult;

/// Declarative controller configuration (frozen inter-package contract).
#[derive(Debug, Clone)]
pub enum ControllerConfig {
    /// Quaternion-feedback PD controller with per-axis gains.
    QuaternionFeedbackPd { gains: PdGains },
}

impl ControllerConfig {
    /// Structural validation of the controller configuration; delegates to
    /// the per-variant gain/parameter validation.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            ControllerConfig::QuaternionFeedbackPd { gains } => gains.validate(),
        }
    }
}

/// Closed-set controller registry: config in, boxed controller out.
pub struct ControllerRegistry;

impl ControllerRegistry {
    /// Build the controller for a validated configuration.
    ///
    /// Compile-checked closed set: the match deliberately has NO wildcard
    /// arm (idiom of `build_torque_models` in
    /// `dynamics/attitude/torques/build.rs`), so future `ControllerConfig`
    /// variants (M5/M6: MEKF-fed PID, LQR, B-dot detumble) do not compile
    /// until they get an arm here.
    pub fn build(config: &ControllerConfig) -> LeibnizResult<Box<dyn AttitudeController>> {
        match config {
            ControllerConfig::QuaternionFeedbackPd { gains } => {
                Ok(Box::new(QuaternionFeedbackPd::new(gains.clone())?))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            control::{ControlInputs, ControllerOutput},
            estimation::NavigationState,
            guidance::AttitudeReference,
        },
        math::numerics::quaternion::{QUAT_IDENTITY, quat_from_axis_angle},
        runtime::errors::LeibnizError,
    };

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
    fn registry_builds_all_variants_and_ids_match() {
        let config = ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.5, 0.6, 0.7],
                kd_nms_per_rad: [2.0, 2.2, 2.4],
            },
        };
        config.validate().expect("valid config validates");

        // Object safety: the registry hands back a boxed trait object and
        // every trait method is exercised through it below.
        let mut controller: Box<dyn AttitudeController> =
            ControllerRegistry::build(&config).expect("registry builds PD");
        assert_eq!(controller.controller_id(), "quaternion_feedback_pd");

        // Invalid gains propagate as Err through both validate and build.
        let bad_config = ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.0, 0.6, 0.7],
                kd_nms_per_rad: [2.0, 2.2, 2.4],
            },
        };
        assert!(matches!(
            bad_config.validate(),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            ControllerRegistry::build(&bad_config),
            Err(LeibnizError::Validation(_)),
        ));

        // reset() is callable through the trait object and control stays
        // pure across it: two identical control calls bracketing a reset
        // return bit-identical torques.
        let nav = NavigationState {
            t_s: 0.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.003, -0.001, 0.002],
            gyro_bias_rad_s: None,
            covariance: None,
        };
        let reference = AttitudeReference {
            q_ri: quat_from_axis_angle([0.0, 1.0, 0.0], 0.2).unwrap(),
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        };
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &nav,
            reference: &reference,
            wheel_momenta_nms: &[],
        };
        let before = body_torque(&controller.control(&inputs).expect("control before reset"));
        controller.reset();
        let after = body_torque(&controller.control(&inputs).expect("control after reset"));
        for axis_idx in 0..3 {
            assert_eq!(
                before[axis_idx].to_bits(),
                after[axis_idx].to_bits(),
                "axis {axis_idx}: control must be pure across reset()",
            );
        }
    }
}
