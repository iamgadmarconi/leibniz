//! Composite torque allocator (M6): routes a controller output through the
//! primary (wheel or CMG) allocator, plus optional MTQ and RCS stages, and
//! merges the per-device command channels into one `ActuatorCommands`.
//!
//! Routing (exhaustive over `ControllerOutput`, no wildcard arm):
//! `BodyTorque` goes to the primary; `Dipole` goes to the MTQ allocator
//! (with the primary's wheel/CMG command vectors ZERO-FILLED to the
//! declared counts, so a dipole-only tick still produces suite-shaped
//! commands); `Both` splits — torque to the primary, dipole to the MTQ.
//! Independently, a momentum-manager RCS torque request
//! (`AllocationFeedback::rcs_torque_request_b_nm`) routes to the RCS
//! allocator. Command vector lengths always match the device counts the
//! suite expects (`ActuatorSuite::validate_commands` is the truth-side
//! enforcement backstop).
//!
//! Frozen allocator id: `composite`.

use super::{AllocationFeedback, AllocationResult, MtqAllocator, RcsAllocator, TorqueAllocator};
use crate::{
    adcs::control::ControllerOutput,
    dynamics::attitude::commands::ActuatorCommands,
    math::numerics::math::add3,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Composite allocator over a primary stage plus optional MTQ / RCS
/// stages.
pub struct CompositeAllocator {
    /// Primary torque allocator (wheel pseudoinverse or CMG steering).
    primary: Box<dyn TorqueAllocator>,
    /// Wheel command-channel length the actuator suite expects of the
    /// primary (0 for a CMG primary).
    primary_wheel_count: usize,
    /// CMG gimbal command-channel length the actuator suite expects of the
    /// primary (0 for a wheel primary).
    primary_gimbal_count: usize,
    /// Optional magnetorquer dipole stage.
    mtq: Option<MtqAllocator>,
    /// Optional RCS duty-cycle stage.
    rcs: Option<RcsAllocator>,
    /// RCS thruster count the ACTUATOR SUITE expects of the throttle
    /// channel. A suite can carry thrusters without an RCS desat stage
    /// (`rcs` is `None`); the truth-side
    /// `ActuatorSuite::validate_commands` still demands a suite-shaped
    /// throttle vector, so the merge zero-fills to this count (mirroring
    /// the wheel/gimbal padding). 0 when the suite has no thrusters.
    suite_rcs_thruster_count: usize,
}

impl CompositeAllocator {
    /// New composite allocator: `primary` fills the wheel
    /// (`primary_wheel_count`) or CMG gimbal (`primary_gimbal_count`)
    /// command channels; the optional `mtq` and `rcs` stages fill theirs.
    /// `suite_rcs_thruster_count` is the RCS thruster count the actuator
    /// suite expects of the throttle channel — it zero-fills the channel
    /// when the suite carries thrusters but no RCS stage is configured.
    pub fn new(
        primary: Box<dyn TorqueAllocator>,
        primary_wheel_count: usize,
        primary_gimbal_count: usize,
        mtq: Option<MtqAllocator>,
        rcs: Option<RcsAllocator>,
        suite_rcs_thruster_count: usize,
    ) -> Self {
        Self {
            primary,
            primary_wheel_count,
            primary_gimbal_count,
            mtq,
            rcs,
            suite_rcs_thruster_count,
        }
    }
}

impl TorqueAllocator for CompositeAllocator {
    fn allocator_id(&self) -> &'static str {
        "composite"
    }

    /// Route the controller output through the component stages and merge
    /// the per-device command channels (see the module docs for the frozen
    /// routing).
    ///
    /// Merged telemetry: `torque_achieved_b_nm` is the SUM of the engaged
    /// components' achieved torques (primary + MTQ + RCS, in that fixed
    /// order); `saturated` is the OR of the engaged components;
    /// `singularity_measure` is the PRIMARY's measure (frozen telemetry
    /// semantics) — a dipole-only tick, where the primary is not engaged,
    /// records 0.0.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        // Stage 1: controller-output dispatch. Exhaustive match — no
        // wildcard arm: a new ControllerOutput variant must decide its
        // routing here at compile time.
        let (primary_result, mtq_allocation) = match output {
            ControllerOutput::BodyTorque { .. } => {
                (Some(self.primary.allocate(output, feedback)?), None)
            }
            ControllerOutput::Dipole { dipole_a_m2 } => {
                let mtq = self.mtq.as_ref().ok_or_else(|| {
                    LeibnizError::validation(
                        "composite allocator: a Dipole output requires an \
                         MtqAllocator, but none is configured",
                    )
                })?;
                (
                    None,
                    Some(mtq.allocate_dipole(*dipole_a_m2, feedback.b_field_b_t)?),
                )
            }
            ControllerOutput::Both {
                torque_b_nm,
                dipole_a_m2,
            } => {
                let torque_output = ControllerOutput::BodyTorque {
                    torque_b_nm: *torque_b_nm,
                };
                let primary_result = self.primary.allocate(&torque_output, feedback)?;
                let mtq = self.mtq.as_ref().ok_or_else(|| {
                    LeibnizError::validation(
                        "composite allocator: a Both output carries a dipole \
                         and requires an MtqAllocator, but none is configured",
                    )
                })?;
                let mtq_allocation = mtq.allocate_dipole(*dipole_a_m2, feedback.b_field_b_t)?;
                (Some(primary_result), Some(mtq_allocation))
            }
        };

        // Stage 2: momentum-manager RCS torque request, routed
        // independently of the controller output.
        let rcs_allocation = match (feedback.rcs_torque_request_b_nm, &self.rcs) {
            (Some(request), Some(rcs)) => Some(rcs.allocate_torque(request)?),
            (Some(_), None) => {
                return Err(LeibnizError::validation(
                    "composite allocator: an RCS torque request requires an \
                     RcsAllocator, but none is configured",
                ));
            }
            (None, _) => None,
        };

        // Merge the command channels. A component that exists but was not
        // engaged this tick contributes zero-filled commands of its device
        // count (suite-shaped); an absent component contributes an empty
        // channel — except the RCS channel, which zero-fills to the SUITE
        // thruster count even without an RCS stage (see the field docs).
        let mut commands = match &primary_result {
            Some(result) => result.commands.clone(),
            None => ActuatorCommands {
                wheel_torques_nm: vec![0.0; self.primary_wheel_count],
                cmg_gimbal_rates_rad_s: vec![0.0; self.primary_gimbal_count],
                ..ActuatorCommands::default()
            },
        };
        commands.mtq_dipoles_a_m2 = match (&mtq_allocation, &self.mtq) {
            (Some(allocation), _) => allocation.dipoles_a_m2.clone(),
            (None, Some(mtq)) => vec![0.0; mtq.device_count()],
            (None, None) => Vec::new(),
        };
        commands.rcs_throttles = match (&rcs_allocation, &self.rcs) {
            (Some(allocation), _) => allocation.throttles.clone(),
            (None, Some(rcs)) => vec![0.0; rcs.thruster_count()],
            // A suite can carry thrusters WITHOUT an RCS desat stage:
            // zero-fill to the suite thruster count so the truth-side
            // `ActuatorSuite::validate_commands` shape check passes (0
            // when the suite has no thrusters — an empty channel).
            (None, None) => vec![0.0; self.suite_rcs_thruster_count],
        };

        // Merged telemetry: fixed summation order primary + MTQ + RCS.
        let mut torque_achieved_b_nm = primary_result
            .as_ref()
            .map(|result| result.torque_achieved_b_nm)
            .unwrap_or([0.0; 3]);
        if let Some(allocation) = &mtq_allocation {
            torque_achieved_b_nm = add3(torque_achieved_b_nm, allocation.torque_achieved_b_nm);
        }
        if let Some(allocation) = &rcs_allocation {
            torque_achieved_b_nm = add3(torque_achieved_b_nm, allocation.torque_achieved_b_nm);
        }
        let saturated = primary_result
            .as_ref()
            .is_some_and(|result| result.saturated)
            || mtq_allocation
                .as_ref()
                .is_some_and(|allocation| allocation.saturated)
            || rcs_allocation
                .as_ref()
                .is_some_and(|allocation| allocation.saturated);
        let singularity_measure = primary_result
            .as_ref()
            .map(|result| result.singularity_measure)
            .unwrap_or(0.0);

        Ok(AllocationResult {
            commands,
            torque_achieved_b_nm,
            saturated,
            singularity_measure,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::{
        adcs::allocation::{RcsAllocatorConfig, WheelAllocatorConfig, WheelPseudoinverseAllocator},
        mission::{
            attitude::{MagnetorquerSpec, ReactionWheelSpec},
            spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        },
    };

    /// Spy primary: records the outputs it was asked to allocate and
    /// returns a fixed result.
    struct SpyPrimary {
        outputs: Arc<Mutex<Vec<ControllerOutput>>>,
        wheel_torques_nm: Vec<f64>,
        torque_achieved_b_nm: [f64; 3],
        saturated: bool,
        singularity_measure: f64,
    }

    impl TorqueAllocator for SpyPrimary {
        fn allocator_id(&self) -> &'static str {
            "spy_primary"
        }

        fn allocate(
            &mut self,
            output: &ControllerOutput,
            _feedback: &AllocationFeedback<'_>,
        ) -> LeibnizResult<AllocationResult> {
            self.outputs.lock().expect("spy lock").push(output.clone());
            Ok(AllocationResult {
                commands: ActuatorCommands {
                    wheel_torques_nm: self.wheel_torques_nm.clone(),
                    ..ActuatorCommands::default()
                },
                torque_achieved_b_nm: self.torque_achieved_b_nm,
                saturated: self.saturated,
                singularity_measure: self.singularity_measure,
            })
        }
    }

    fn spy_primary(
        achieved: [f64; 3],
        measure: f64,
    ) -> (Box<dyn TorqueAllocator>, Arc<Mutex<Vec<ControllerOutput>>>) {
        let outputs = Arc::new(Mutex::new(Vec::new()));
        (
            Box::new(SpyPrimary {
                outputs: Arc::clone(&outputs),
                wheel_torques_nm: vec![0.5, -0.5, 0.25],
                torque_achieved_b_nm: achieved,
                saturated: false,
                singularity_measure: measure,
            }),
            outputs,
        )
    }

    fn wheel_primary() -> Box<dyn TorqueAllocator> {
        let wheels: Vec<ReactionWheelSpec> = [
            ("rw-x", [1.0, 0.0, 0.0]),
            ("rw-y", [0.0, 1.0, 0.0]),
            ("rw-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| {
            ReactionWheelSpec::new(*name, *axis, 0.2, 50.0, 0.05).expect("wheel builds")
        })
        .collect();
        Box::new(
            WheelPseudoinverseAllocator::new(
                &wheels,
                WheelAllocatorConfig {
                    null_space_unload_per_s: 0.0,
                },
            )
            .expect("allocator builds"),
        )
    }

    fn mtq_triad() -> MtqAllocator {
        let mtqs: Vec<MagnetorquerSpec> = [
            ("mtq-x", [1.0, 0.0, 0.0]),
            ("mtq-y", [0.0, 1.0, 0.0]),
            ("mtq-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| MagnetorquerSpec::new(*name, *axis, 100.0).expect("mtq builds"))
        .collect();
        MtqAllocator::new(&mtqs).expect("mtq allocator builds")
    }

    fn rcs_four() -> RcsAllocator {
        let thruster = |name: &str, position: [f64; 3], direction: [f64; 3]| {
            ThrusterSpec::new(name, position, direction, 10.0, 220.0).expect("thruster builds")
        };
        let rcs = PropulsionSystem::new(
            vec![FuelTank::new("tank", 5.0).expect("tank builds")],
            vec![
                thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
                thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
                thruster("t3", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                thruster("t4", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
            ],
            vec![0; 4],
        )
        .expect("propulsion builds");
        RcsAllocator::new(&rcs, [0.0; 3], RcsAllocatorConfig { min_duty: 0.0 })
            .expect("rcs allocator builds")
    }

    fn feedback<'a>(
        b_field_b_t: Option<[f64; 3]>,
        rcs_torque_request_b_nm: Option<[f64; 3]>,
    ) -> AllocationFeedback<'a> {
        AllocationFeedback {
            wheel_momenta_nms: &[0.0, 0.0, 0.0],
            gimbal_angles_rad: &[],
            b_field_b_t,
            rcs_torque_request_b_nm,
            dt_s: 1.0,
        }
    }

    #[test]
    fn body_torque_only_routes_to_the_primary_with_empty_optional_channels() {
        let (primary, outputs) = spy_primary([0.01, 0.02, 0.03], 1.5);
        let mut composite = CompositeAllocator::new(primary, 3, 0, None, None, 0);
        assert_eq!(composite.allocator_id(), "composite");

        let output = ControllerOutput::BodyTorque {
            torque_b_nm: [0.01, 0.02, 0.03],
        };
        let result = composite
            .allocate(&output, &feedback(None, None))
            .expect("allocation succeeds");

        let logged = outputs.lock().expect("spy lock");
        assert_eq!(logged.len(), 1);
        assert_eq!(logged[0], output, "the primary sees the BodyTorque");
        assert_eq!(result.commands.wheel_torques_nm, vec![0.5, -0.5, 0.25]);
        assert!(
            result.commands.mtq_dipoles_a_m2.is_empty(),
            "no MTQ allocator: zero-length dipole channel",
        );
        assert!(
            result.commands.rcs_throttles.is_empty(),
            "no RCS allocator and no request: zero-length throttle channel",
        );
        assert_eq!(result.torque_achieved_b_nm, [0.01, 0.02, 0.03]);
        assert_eq!(result.singularity_measure, 1.5, "the primary's measure");
        assert!(!result.saturated);
    }

    #[test]
    fn dipole_with_wheel_primary_zero_fills_wheel_commands() {
        let mut composite =
            CompositeAllocator::new(wheel_primary(), 3, 0, Some(mtq_triad()), None, 0);
        let output = ControllerOutput::Dipole {
            dipole_a_m2: [4.0, -2.0, 7.5],
        };
        let result = composite
            .allocate(&output, &feedback(None, None))
            .expect("allocation succeeds");

        assert_eq!(
            result.commands.wheel_torques_nm,
            vec![0.0; 3],
            "dipole-only tick zero-fills the wheel channel to the declared count",
        );
        assert!(result.commands.cmg_gimbal_rates_rad_s.is_empty());
        // Orthogonal triad: per-device dipoles equal the request.
        for (i, &m_i) in [4.0_f64, -2.0, 7.5].iter().enumerate() {
            assert_eq!(result.commands.mtq_dipoles_a_m2[i].to_bits(), m_i.to_bits());
        }
        assert_eq!(
            result.singularity_measure, 0.0,
            "dipole-only tick: the primary is not engaged, measure records 0.0",
        );
    }

    #[test]
    fn both_merges_primary_and_mtq_channels_and_sums_achieved() {
        let (primary, outputs) = spy_primary([0.01, 0.0, -0.02], 2.5);
        let mut composite =
            CompositeAllocator::new(primary, 3, 0, Some(mtq_triad()), Some(rcs_four()), 4);

        let b = [0.0, 3.0e-5, 0.0];
        let rcs_request = [1.0, 2.0, 3.0];
        let output = ControllerOutput::Both {
            torque_b_nm: [0.01, 0.0, -0.02],
            dipole_a_m2: [5.0, 0.0, 0.0],
        };
        let result = composite
            .allocate(&output, &feedback(Some(b), Some(rcs_request)))
            .expect("allocation succeeds");

        // The primary saw ONLY the torque component.
        let logged = outputs.lock().expect("spy lock");
        assert_eq!(
            logged[0],
            ControllerOutput::BodyTorque {
                torque_b_nm: [0.01, 0.0, -0.02],
            },
        );
        assert_eq!(result.commands.wheel_torques_nm.len(), 3);
        assert_eq!(result.commands.mtq_dipoles_a_m2, vec![5.0, 0.0, 0.0]);
        assert_eq!(result.commands.rcs_throttles.len(), 4);

        // Achieved torque bit-matches the fixed-order sum of the component
        // achieveds (primary + MTQ + RCS).
        let mtq = mtq_triad();
        let mtq_achieved = mtq
            .allocate_dipole([5.0, 0.0, 0.0], Some(b))
            .expect("mtq allocates")
            .torque_achieved_b_nm;
        let rcs = rcs_four();
        let rcs_achieved = rcs
            .allocate_torque(rcs_request)
            .expect("rcs allocates")
            .torque_achieved_b_nm;
        let expected = add3(add3([0.01, 0.0, -0.02], mtq_achieved), rcs_achieved);
        for j in 0..3 {
            assert_eq!(
                result.torque_achieved_b_nm[j].to_bits(),
                expected[j].to_bits(),
                "achieved[{j}] must bit-match the component sum",
            );
        }
        assert_eq!(result.singularity_measure, 2.5, "the primary's measure");
    }

    #[test]
    fn dipole_without_mtq_allocator_is_a_validation_error_naming_it() {
        let (primary, _) = spy_primary([0.0; 3], 1.0);
        let mut composite = CompositeAllocator::new(primary, 3, 0, None, None, 0);
        let err = composite
            .allocate(
                &ControllerOutput::Dipole {
                    dipole_a_m2: [1.0, 0.0, 0.0],
                },
                &feedback(None, None),
            )
            .expect_err("Dipole without an MtqAllocator must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(
            err.to_string().contains("MtqAllocator"),
            "error names the missing MtqAllocator: {err}",
        );
    }

    #[test]
    fn rcs_request_without_rcs_allocator_is_a_validation_error() {
        let (primary, _) = spy_primary([0.0; 3], 1.0);
        let mut composite = CompositeAllocator::new(primary, 3, 0, None, None, 0);
        let err = composite
            .allocate(
                &ControllerOutput::BodyTorque {
                    torque_b_nm: [0.0; 3],
                },
                &feedback(None, Some([1.0, 0.0, 0.0])),
            )
            .expect_err("an RCS request without an RcsAllocator must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(
            err.to_string().contains("RcsAllocator"),
            "error names the missing RcsAllocator: {err}",
        );
    }

    #[test]
    fn suite_thrusters_without_an_rcs_stage_zero_fill_the_throttle_channel() {
        // A suite that carries thrusters WITHOUT an RCS desat stage (rcs
        // allocator None, suite thruster count 4): the throttle channel
        // must be suite-shaped zeros, not empty — the truth-side
        // `ActuatorSuite::validate_commands` rejects a length mismatch on
        // the very first tick otherwise.
        let (primary, _) = spy_primary([0.0; 3], 1.0);
        let mut composite = CompositeAllocator::new(primary, 3, 0, None, None, 4);
        let result = composite
            .allocate(
                &ControllerOutput::BodyTorque {
                    torque_b_nm: [0.01, 0.0, 0.0],
                },
                &feedback(None, None),
            )
            .expect("allocation succeeds");
        assert_eq!(
            result.commands.rcs_throttles,
            vec![0.0; 4],
            "the throttle channel zero-fills to the SUITE thruster count \
             when no RCS stage is configured",
        );
    }

    #[test]
    fn unengaged_configured_stages_zero_fill_their_channels() {
        let (primary, _) = spy_primary([0.0; 3], 1.0);
        let mut composite =
            CompositeAllocator::new(primary, 3, 0, Some(mtq_triad()), Some(rcs_four()), 4);
        let result = composite
            .allocate(
                &ControllerOutput::BodyTorque {
                    torque_b_nm: [0.0; 3],
                },
                &feedback(None, None),
            )
            .expect("allocation succeeds");
        assert_eq!(
            result.commands.mtq_dipoles_a_m2,
            vec![0.0; 3],
            "configured-but-unengaged MTQ stage is suite-shaped zeros",
        );
        assert_eq!(
            result.commands.rcs_throttles,
            vec![0.0; 4],
            "configured-but-unengaged RCS stage is suite-shaped zeros",
        );
    }

    #[test]
    fn saturation_is_the_or_of_engaged_components() {
        // MTQ clamps: tiny max dipole.
        let mtqs: Vec<MagnetorquerSpec> = [
            ("mtq-x", [1.0, 0.0, 0.0]),
            ("mtq-y", [0.0, 1.0, 0.0]),
            ("mtq-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| MagnetorquerSpec::new(*name, *axis, 0.5).expect("mtq builds"))
        .collect();
        let mtq = MtqAllocator::new(&mtqs).expect("mtq allocator builds");
        let (primary, _) = spy_primary([0.0; 3], 1.0);
        let mut composite = CompositeAllocator::new(primary, 3, 0, Some(mtq), None, 0);
        let result = composite
            .allocate(
                &ControllerOutput::Both {
                    torque_b_nm: [0.0; 3],
                    dipole_a_m2: [10.0, 0.0, 0.0],
                },
                &feedback(None, None),
            )
            .expect("allocation succeeds");
        assert!(
            result.saturated,
            "the MTQ clamp propagates to the composite flag",
        );
    }
}
