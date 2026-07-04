//! Attitude controller configuration and closed-set registry (M4).

use super::{
    AttitudeController,
    bdot::{BdotConfig, BdotController},
    lqr::{LqrConfig, LqrController},
    pd::{PdGains, QuaternionFeedbackPd},
    pid::{PidController, PidGains},
    scripted::{ScriptedController, ScriptedControllerConfig},
};
use crate::runtime::errors::LeibnizResult;

/// Declarative controller configuration (frozen inter-package contract).
#[derive(Debug, Clone)]
pub enum ControllerConfig {
    /// Quaternion-feedback PD controller with per-axis gains.
    QuaternionFeedbackPd { gains: PdGains },
    /// Quaternion-feedback PID controller with per-axis gains and clamped
    /// anti-windup integral state.
    Pid { gains: PidGains },
    /// Per-axis analytic-CARE LQR controller (gains solved at build time).
    Lqr { config: LqrConfig },
    /// B-dot magnetic detumble controller (filtered field rate, dipole
    /// output).
    Bdot { config: BdotConfig },
    /// Expression-scripted controller (M7): three jit-VM expressions
    /// producing a body torque or a magnetic dipole.
    Scripted { config: ScriptedControllerConfig },
}

impl ControllerConfig {
    /// Structural validation of the controller configuration; delegates to
    /// the per-variant gain/parameter validation.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            ControllerConfig::QuaternionFeedbackPd { gains } => gains.validate(),
            ControllerConfig::Pid { gains } => gains.validate(),
            ControllerConfig::Lqr { config } => config.validate(),
            ControllerConfig::Bdot { config } => config.validate(),
            ControllerConfig::Scripted { config } => config.validate(),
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
    /// variants do not compile until they get an arm here.
    pub fn build(config: &ControllerConfig) -> LeibnizResult<Box<dyn AttitudeController>> {
        match config {
            ControllerConfig::QuaternionFeedbackPd { gains } => {
                Ok(Box::new(QuaternionFeedbackPd::new(gains.clone())?))
            }
            ControllerConfig::Pid { gains } => Ok(Box::new(PidController::new(gains.clone())?)),
            ControllerConfig::Lqr { config } => Ok(Box::new(LqrController::new(config.clone())?)),
            ControllerConfig::Bdot { config } => Ok(Box::new(BdotController::new(config.clone())?)),
            ControllerConfig::Scripted { config } => {
                Ok(Box::new(ScriptedController::new(config.clone())?))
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
            b_field_b_t: None,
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

    fn valid_pid_gains() -> PidGains {
        PidGains {
            kp_nm_per_rad: [0.5, 0.6, 0.7],
            kd_nms_per_rad: [2.0, 2.2, 2.4],
            ki_nm_per_rad_s: [0.05, 0.06, 0.07],
            integral_limit_rad_s: [1.0, 1.0, 1.0],
        }
    }

    fn valid_lqr_config() -> LqrConfig {
        LqrConfig {
            inertia_b_kg_m2_diag: [10.0, 10.0, 8.0],
            q_angle_per_rad2: [1.0; 3],
            q_rate_s2_per_rad2: [10.0; 3],
            r_per_n2m2: [100.0; 3],
        }
    }

    fn valid_bdot_config() -> BdotConfig {
        BdotConfig {
            gain_a_m2_s_per_t: 5.0e4,
            filter_time_constant_s: 1.0,
        }
    }

    /// (g) The registry builds every M6 variant with the correct frozen
    /// controller id, and invalid configurations propagate as `Err`
    /// through BOTH `validate()` and `build()`.
    #[test]
    fn registry_builds_m6_variants_and_propagates_invalid_configs() {
        let cases: Vec<(ControllerConfig, &'static str)> = vec![
            (
                ControllerConfig::Pid {
                    gains: valid_pid_gains(),
                },
                "quaternion_feedback_pid",
            ),
            (
                ControllerConfig::Lqr {
                    config: valid_lqr_config(),
                },
                "lqr",
            ),
            (
                ControllerConfig::Bdot {
                    config: valid_bdot_config(),
                },
                "bdot_detumble",
            ),
        ];
        for (config, expected_id) in &cases {
            config.validate().expect("valid config validates");
            let controller = ControllerRegistry::build(config).expect("registry builds");
            assert_eq!(controller.controller_id(), *expected_id);
        }

        // Invalid configurations per variant: Err through validate AND
        // build.
        let mut bad_pid = valid_pid_gains();
        bad_pid.ki_nm_per_rad_s[0] = -1.0;
        let mut bad_lqr = valid_lqr_config();
        bad_lqr.inertia_b_kg_m2_diag[1] = 0.0;
        let bad_bdot = BdotConfig {
            gain_a_m2_s_per_t: f64::NAN,
            filter_time_constant_s: 1.0,
        };
        let bad_configs = [
            ControllerConfig::Pid { gains: bad_pid },
            ControllerConfig::Lqr { config: bad_lqr },
            ControllerConfig::Bdot { config: bad_bdot },
        ];
        for bad_config in &bad_configs {
            assert!(
                matches!(bad_config.validate(), Err(LeibnizError::Validation(_))),
                "validate must reject {bad_config:?}",
            );
            assert!(
                matches!(
                    ControllerRegistry::build(bad_config),
                    Err(LeibnizError::Validation(_)),
                ),
                "build must reject {bad_config:?}",
            );
        }
    }
}
