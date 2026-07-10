//! RCS duty-cycle torque allocator (M6).
//!
//! Maps a requested body torque (the momentum manager's
//! `AllocationFeedback::rcs_torque_request_b_nm`) onto per-thruster
//! throttles via the pseudoinverse over the thruster torque columns about
//! the COM.
//!
//! FROZEN v1 semantics (plan decision): each throttle is a DUTY FACTOR
//! realized as segment-average torque under the ZOH command hold — a
//! throttle `u` held over one control tick delivers the same angular
//! impulse as a full-thrust pulse of width `u * dt`. True pulse-train
//! (on/off) realization is v2.
//!
//! Thrusters are UNIDIRECTIONAL: negative pseudoinverse components clamp
//! to 0, so a torque with components outside the thruster set's positive
//! cone is only partially realized. Configure pure-couple thruster PAIRS
//! (mirrored position/direction) for bidirectional per-axis authority.
//!
//! SI units: torque N*m, thruster positions m, force N; throttles
//! dimensionless in [0, 1]. Frozen allocator id: `rcs_duty_pinv`.

use super::{
    AllocationFeedback, AllocationResult, TorqueAllocator,
    math::{gramian_determinant_and_inverse, pseudoinverse_rows},
    mtq::MIN_UNIT_GRAMIAN_DET,
};
use crate::{
    adcs::control::ControllerOutput,
    dynamics::attitude::commands::ActuatorCommands,
    math::numerics::math::{cross3, is_finite_vec3, normalize3, sub3},
    mission::spacecraft::PropulsionSystem,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// RCS duty-cycle allocator configuration (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct RcsAllocatorConfig {
    /// Minimum commanded duty cycle, dimensionless; requests below it are
    /// zeroed (minimum-impulse-bit floor). At least 0 and strictly below 1.
    pub min_duty: f64,
}

impl RcsAllocatorConfig {
    /// Structural validation: `min_duty` finite, at least 0, strictly
    /// below 1.
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.min_duty.is_finite() || self.min_duty < 0.0 || self.min_duty >= 1.0 {
            return Err(LeibnizError::validation(format!(
                "rcs allocator config: min_duty must be finite, >= 0, and < 1, \
                 got {}",
                self.min_duty,
            )));
        }
        Ok(())
    }
}

/// One RCS allocation (pkg-internal seam consumed by the composite
/// allocator).
#[derive(Debug, Clone)]
pub(crate) struct RcsAllocation {
    /// Per-thruster duty-factor throttles in [0, 1] (after clamping and
    /// the minimum-impulse-bit floor).
    pub throttles: Vec<f64>,
    /// Torque the final throttles realize, N*m body frame (`T u_final`,
    /// recomputed AFTER clamping and quantization).
    pub torque_achieved_b_nm: [f64; 3],
    /// True iff any per-thruster clamp engaged (a pseudoinverse component
    /// below 0 — unidirectional thrusters — or above 1). The `min_duty`
    /// floor is quantization, not saturation, and does not set this flag.
    pub saturated: bool,
}

/// RCS duty-cycle pseudoinverse allocator.
#[derive(Debug)]
pub struct RcsAllocator {
    /// Per-thruster full-throttle torque columns about the COM, N*m;
    /// `columns_nm[j]` is column `j` of the 3xN dimensional matrix `T`.
    columns_nm: Vec<[f64; 3]>,
    /// Rows of the N x 3 pseudoinverse `T_pinv = T^T (T T^T)^{-1}` over the
    /// DIMENSIONAL columns.
    t_pinv: Vec<[f64; 3]>,
    /// `sqrt(det)` of the NORMALIZED-column gramian (dimensionless,
    /// constant for the fixed thruster geometry).
    singularity_measure: f64,
    config: RcsAllocatorConfig,
}

impl RcsAllocator {
    /// New RCS allocator over the propulsion system.
    ///
    /// NAMED CONVERSION POINT (the same COM reference-point conversion as
    /// `ActuatorSuite::evaluate` in `dynamics/attitude/actuators/mod.rs`):
    /// each thruster's full-throttle torque column is
    /// `tau_j = full_thrust_torque_b() -
    /// cross(com_offset_b_m, full_thrust_force_b())`,
    /// moving the geometric-origin torque to the COM (positions m, forces
    /// N, torques N*m — all SI, no unit conversion).
    ///
    /// Validation: at least 3 thrusters whose torque columns span three
    /// axes — the gramian determinant guard runs on the NORMALIZED columns
    /// (threshold [`MIN_UNIT_GRAMIAN_DET`]) so weak-but-well-distributed
    /// thruster sets are not scale-rejected; a zero torque column (a
    /// thruster line through the COM) contributes no span.
    pub fn new(
        rcs: &PropulsionSystem,
        com_offset_b_m: [f64; 3],
        config: RcsAllocatorConfig,
    ) -> LeibnizResult<Self> {
        rcs.validate()?;
        config.validate()?;
        if !is_finite_vec3(com_offset_b_m) {
            return Err(LeibnizError::validation(format!(
                "rcs allocator: com_offset_b_m must be finite (got \
                 [{}, {}, {}] m)",
                com_offset_b_m[0], com_offset_b_m[1], com_offset_b_m[2],
            )));
        }
        let n = rcs.thrusters().len();
        if n < 3 {
            return Err(LeibnizError::validation(format!(
                "rcs allocator: three-axis torque allocation needs at least \
                 3 thrusters (got {n})"
            )));
        }

        // Full-throttle torque columns about the COM (named conversion
        // point, see above).
        let columns_nm: Vec<[f64; 3]> = rcs
            .thrusters()
            .iter()
            .map(|thruster| {
                sub3(
                    thruster.full_thrust_torque_b(),
                    cross3(com_offset_b_m, thruster.full_thrust_force_b()),
                )
            })
            .collect();

        // Span guard on the NORMALIZED columns (scale-safe: unit columns
        // make the gramian entries order one, like the wheel allocator's
        // guard). Zero-norm columns contribute no span and are skipped.
        let normalized: Vec<[f64; 3]> = columns_nm
            .iter()
            .filter_map(|column| normalize3(*column))
            .collect();
        let (unit_det, _) = gramian_determinant_and_inverse(&normalized);
        if unit_det <= MIN_UNIT_GRAMIAN_DET || unit_det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "rcs allocator: the thruster torque columns do not span \
                 three axes (normalized gramian is singular: det = \
                 {unit_det:e} <= {MIN_UNIT_GRAMIAN_DET:e})"
            )));
        }

        // Pseudoinverse over the DIMENSIONAL columns. The span guard above
        // implies a positive dimensional determinant; the explicit arm is
        // defensive (mirrors `invert3`'s unreachable NaN guard).
        let (det, g_inv) = gramian_determinant_and_inverse(&columns_nm);
        if det <= 0.0 || det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "rcs allocator: dimensional torque-column gramian is \
                 singular (det = {det:e}); this is unreachable after the \
                 normalized span guard",
            )));
        }
        let t_pinv = pseudoinverse_rows(&columns_nm, &g_inv);

        Ok(Self {
            columns_nm,
            t_pinv,
            singularity_measure: unit_det.sqrt(),
            config,
        })
    }

    /// Number of thrusters this allocator commands.
    pub(crate) fn thruster_count(&self) -> usize {
        self.columns_nm.len()
    }

    /// Allocate a requested body torque onto per-thruster duty factors
    /// (the pkg-internal seam the composite allocator calls directly).
    ///
    /// `u = T_pinv tau_req`, clamped per thruster into [0, 1] (negative
    /// components clamp to 0: unidirectional thrusters), then any throttle
    /// strictly below `min_duty` is zeroed EXACTLY (minimum-impulse-bit
    /// quantization). The achieved torque `T u_final` is recomputed from
    /// the final throttles.
    pub(crate) fn allocate_torque(&self, tau_req_b_nm: [f64; 3]) -> LeibnizResult<RcsAllocation> {
        if !is_finite_vec3(tau_req_b_nm) {
            return Err(LeibnizError::validation(format!(
                "rcs allocator: requested body torque must be finite (got \
                 [{}, {}, {}] N*m)",
                tau_req_b_nm[0], tau_req_b_nm[1], tau_req_b_nm[2],
            )));
        }

        let min_duty = self.config.min_duty;
        let mut saturated = false;
        let mut throttles = Vec::with_capacity(self.t_pinv.len());
        for pinv_row in &self.t_pinv {
            let u = pinv_row[0] * tau_req_b_nm[0]
                + pinv_row[1] * tau_req_b_nm[1]
                + pinv_row[2] * tau_req_b_nm[2];
            let mut clamped = u.clamp(0.0, 1.0);
            if clamped != u {
                saturated = true;
            }
            // Minimum-impulse-bit floor: quantize sub-min_duty commands to
            // exactly zero (quantization, not saturation).
            if clamped < min_duty {
                clamped = 0.0;
            }
            throttles.push(clamped);
        }

        // Achieved torque from the FINAL throttles (same summation shape
        // as the wheel allocator's recomputation).
        let mut torque_achieved_b_nm = [0.0_f64; 3];
        for (j, achieved) in torque_achieved_b_nm.iter_mut().enumerate() {
            let mut sum = 0.0_f64;
            for (column, u) in self.columns_nm.iter().zip(&throttles) {
                sum += column[j] * u;
            }
            *achieved = sum;
        }

        Ok(RcsAllocation {
            throttles,
            torque_achieved_b_nm,
            saturated,
        })
    }
}

impl TorqueAllocator for RcsAllocator {
    fn allocator_id(&self) -> &'static str {
        "rcs_duty_pinv"
    }

    /// Allocate a commanded body torque onto the thruster set.
    ///
    /// Accepts ONLY [`ControllerOutput::BodyTorque`]; `Dipole` and `Both`
    /// are rejected (dipoles belong to the MTQ allocator — route mixed
    /// outputs through the composite allocator). Exhaustive match, no
    /// wildcard arm.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        _feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        let tau_req_b_nm = match output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                return Err(LeibnizError::validation(
                    "rcs allocator: only BodyTorque outputs are allocatable \
                     (dipoles belong to the MTQ allocator; route mixed \
                     outputs through the composite allocator)",
                ));
            }
        };
        let allocation = self.allocate_torque(tau_req_b_nm)?;
        Ok(AllocationResult {
            commands: ActuatorCommands {
                rcs_throttles: allocation.throttles,
                ..ActuatorCommands::default()
            },
            torque_achieved_b_nm: allocation.torque_achieved_b_nm,
            saturated: allocation.saturated,
            singularity_measure: self.singularity_measure,
        })
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{DMatrix, DVector};

    use super::*;
    use crate::mission::spacecraft::{FuelTank, ThrusterSpec};

    fn thruster(name: &str, position_m: [f64; 3], direction: [f64; 3]) -> ThrusterSpec {
        ThrusterSpec::new(name, position_m, direction, 10.0, 220.0).expect("valid thruster")
    }

    fn propulsion(thrusters: Vec<ThrusterSpec>) -> PropulsionSystem {
        let map = vec![0; thrusters.len()];
        PropulsionSystem::new(
            vec![FuelTank::new("tank", 5.0).expect("tank builds")],
            thrusters,
            map,
        )
        .expect("propulsion builds")
    }

    /// Four 10 N thrusters whose full-throttle torque columns are
    /// [0,0,10], [10,0,0], [0,10,0], [0,0,10] N*m — spanning three axes.
    /// The first/last pair (positions +/-[1,0,0] m, directions
    /// +/-[0,1,0]) is a pure z couple.
    fn spanning_four() -> PropulsionSystem {
        propulsion(vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            thruster("t3", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            thruster("t4", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
        ])
    }

    fn config(min_duty: f64) -> RcsAllocatorConfig {
        RcsAllocatorConfig { min_duty }
    }

    #[test]
    fn unclamped_nonnegative_request_matches_nalgebra_pinv_oracle() {
        let rcs = spanning_four();
        let allocator = RcsAllocator::new(&rcs, [0.0; 3], config(0.0)).expect("allocator builds");
        assert_eq!(allocator.thruster_count(), 4);

        // All pinv components nonnegative and below 1 for this request.
        let tau = [1.0, 2.0, 3.0];
        let allocation = allocator.allocate_torque(tau).expect("allocation succeeds");
        assert!(!allocation.saturated);

        // nalgebra oracle over the dimensional column matrix.
        #[rustfmt::skip]
        let t = DMatrix::from_row_slice(3, 4, &[
            0.0,  10.0, 0.0,  0.0,
            0.0,  0.0,  10.0, 0.0,
            10.0, 0.0,  0.0,  10.0,
        ]);
        let pinv = t.pseudo_inverse(1e-12).expect("pinv exists");
        let u_oracle = &pinv * DVector::from_column_slice(&tau);
        for i in 0..4 {
            assert!(
                u_oracle[i] >= 0.0 && u_oracle[i] <= 1.0,
                "fixture request must be unclamped",
            );
            assert!(
                (allocation.throttles[i] - u_oracle[i]).abs() <= 1e-12,
                "u[{i}] = {} must match the pinv oracle {}",
                allocation.throttles[i],
                u_oracle[i],
            );
        }
        // The request is realized exactly (within rounding) when no clamp
        // engaged.
        for (j, &tau_j) in tau.iter().enumerate() {
            assert!(
                (allocation.torque_achieved_b_nm[j] - tau_j).abs() <= 1e-12,
                "achieved[{j}] = {} must equal tau[{j}] = {}",
                allocation.torque_achieved_b_nm[j],
                tau_j,
            );
        }
    }

    #[test]
    fn negative_pinv_components_clamp_to_zero_and_achieved_recomputes() {
        let rcs = spanning_four();
        let allocator = RcsAllocator::new(&rcs, [0.0; 3], config(0.0)).expect("allocator builds");

        // -x torque: t2's pinv component goes negative and clamps to 0
        // (unidirectional thruster).
        let tau = [-1.0, 2.0, 3.0];
        let allocation = allocator.allocate_torque(tau).expect("allocation succeeds");
        assert!(allocation.saturated, "a negative component clamped");
        assert_eq!(allocation.throttles[1], 0.0, "t2 clamps to exactly 0");

        // Achieved bit-matches a hand recomputation from the clamped
        // throttles with the same operation order.
        let columns: [[f64; 3]; 4] = [
            [0.0, 0.0, 10.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
        ];
        for j in 0..3 {
            let mut sum = 0.0_f64;
            for (column, u) in columns.iter().zip(&allocation.throttles) {
                sum += column[j] * u;
            }
            assert_eq!(
                allocation.torque_achieved_b_nm[j].to_bits(),
                sum.to_bits(),
                "achieved[{j}] must bit-match the hand recomputation",
            );
        }
        assert_ne!(
            allocation.torque_achieved_b_nm, tau,
            "a clamped allocation cannot realize the full request",
        );
    }

    #[test]
    fn over_unity_throttles_clamp_to_one() {
        let rcs = spanning_four();
        let allocator = RcsAllocator::new(&rcs, [0.0; 3], config(0.0)).expect("allocator builds");
        let allocation = allocator
            .allocate_torque([100.0, 0.0, 0.0])
            .expect("allocation succeeds");
        assert!(allocation.saturated);
        assert_eq!(allocation.throttles[1], 1.0, "t2 clamps to exactly 1");
    }

    #[test]
    fn min_duty_zeroes_small_throttles_exactly() {
        let rcs = spanning_four();
        let allocator = RcsAllocator::new(&rcs, [0.0; 3], config(0.2)).expect("allocator builds");
        // tau = [1, 0, 0]: u_t2 = 0.1 < min_duty 0.2 -> exactly 0.
        let allocation = allocator
            .allocate_torque([1.0, 0.0, 0.0])
            .expect("allocation succeeds");
        assert_eq!(
            allocation.throttles[1].to_bits(),
            0.0_f64.to_bits(),
            "sub-min_duty throttle must be EXACTLY zero",
        );
        assert!(
            !allocation.saturated,
            "the min-duty floor is quantization, not saturation",
        );
        assert_eq!(allocation.torque_achieved_b_nm, [0.0; 3]);
    }

    #[test]
    fn com_offset_shifts_the_torque_columns() {
        // A single off-axis thruster with a COM offset: the column is
        // full_thrust_torque_b() - cross(com, full_thrust_force_b()) — the same conversion
        // as ActuatorSuite::evaluate.
        let com = [0.2, -0.1, 0.3];
        let thrusters = vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            thruster("t3", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        ];
        let expected: Vec<[f64; 3]> = thrusters
            .iter()
            .map(|t| {
                sub3(
                    t.full_thrust_torque_b(),
                    cross3(com, t.full_thrust_force_b()),
                )
            })
            .collect();
        let rcs = propulsion(thrusters);
        let allocator = RcsAllocator::new(&rcs, com, config(0.0)).expect("allocator builds");

        // Request each expected column scaled to a small torque: the
        // allocator must realize it through the COM-referenced columns.
        for column in &expected {
            let tau = [column[0] * 0.05, column[1] * 0.05, column[2] * 0.05];
            let allocation = allocator.allocate_torque(tau).expect("allocation succeeds");
            if allocation.saturated {
                continue; // Negative components on other thrusters may clamp.
            }
            for j in 0..3 {
                assert!(
                    (allocation.torque_achieved_b_nm[j] - tau[j]).abs() <= 1e-12,
                    "COM-referenced request must be realized",
                );
            }
        }
    }

    #[test]
    fn non_spanning_thruster_sets_rejected_at_build() {
        // Three thrusters all producing +z torque columns.
        let rcs = propulsion(vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
            thruster("t3", [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ]);
        let err = RcsAllocator::new(&rcs, [0.0; 3], config(0.0))
            .expect_err("non-spanning set must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let msg = err.to_string();
        assert!(msg.contains("span"), "message names span: {msg}");
    }

    #[test]
    fn fewer_than_three_thrusters_rejected() {
        let rcs = propulsion(vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ]);
        let err = RcsAllocator::new(&rcs, [0.0; 3], config(0.0))
            .expect_err("2 thrusters must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("at least 3"));
    }

    #[test]
    fn config_and_output_variant_guards() {
        assert!(config(0.0).validate().is_ok());
        assert!(config(0.5).validate().is_ok());
        for bad in [-0.1, 1.0, 1.5, f64::NAN, f64::INFINITY] {
            assert!(matches!(
                config(bad).validate(),
                Err(LeibnizError::Validation(_)),
            ));
        }

        let rcs = spanning_four();
        let mut allocator =
            RcsAllocator::new(&rcs, [0.0; 3], config(0.0)).expect("allocator builds");
        assert_eq!(allocator.allocator_id(), "rcs_duty_pinv");
        let feedback = AllocationFeedback {
            wheel_momenta_nms: &[],
            gimbal_angles_rad: &[],
            b_field_b_t: None,
            rcs_torque_request_b_nm: None,
            dt_s: 1.0,
        };
        let torque = ControllerOutput::BodyTorque {
            torque_b_nm: [1.0, 2.0, 3.0],
        };
        let result = allocator
            .allocate(&torque, &feedback)
            .expect("BodyTorque allocates");
        assert_eq!(result.commands.rcs_throttles.len(), 4);
        assert!(result.commands.wheel_torques_nm.is_empty());

        let dipole = ControllerOutput::Dipole {
            dipole_a_m2: [1.0, 0.0, 0.0],
        };
        assert!(matches!(
            allocator.allocate(&dipole, &feedback),
            Err(LeibnizError::Validation(_)),
        ));
    }
}
