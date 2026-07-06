//! Torque allocation layer (M4 wheels; M6 CMG/MTQ/RCS/composite): map
//! controller outputs onto actuator commands (sense -> estimate -> guide
//! -> control -> momentum -> ALLOCATE).
//!
//! `ActuatorCommands` (`dynamics/attitude/commands.rs`) is THE single
//! command struct shared by dynamics and FSW (frozen seam). SI units:
//! torque N*m, momentum N*m*s, dipole A*m^2.
//!
//! FROZEN SIGN CONTRACT (cross-reference `ActuatorSuite::evaluate` in
//! `dynamics/attitude/actuators/mod.rs`): the platform reaction torque of
//! the wheel set is `-sum_i s_i u_i`, so realizing a desired body torque
//! `tau` requires motor torques `u = -A_pinv tau`, where `A` is the 3xN
//! matrix whose column `i` is the unit spin axis `s_i`.

pub mod cmg;
pub mod composite;
pub mod mtq;
pub mod rcs;

pub use cmg::{CmgSteeringAllocator, CmgSteeringConfig};
pub use composite::CompositeAllocator;
pub use mtq::MtqAllocator;
pub use rcs::{RcsAllocator, RcsAllocatorConfig};

use super::control::ControllerOutput;
use crate::{
    dynamics::attitude::commands::ActuatorCommands,
    math::numerics::math::is_finite_vec3,
    mission::attitude::ReactionWheelSpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Wheel-set gramian determinant guard for the pseudoinverse build.
///
/// `G = A A^T` is assembled from UNIT spin axes, so its entries — and a
/// well-conditioned determinant — are order one; the fixed threshold is
/// scale-safe (no per-wheel-set normalization needed). At or below it the
/// spin axes do not span three axes and the wheel set cannot realize an
/// arbitrary body torque.
const MIN_WHEEL_GRAMIAN_DET: f64 = 1.0e-10;

/// Reaction-wheel allocator configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct WheelAllocatorConfig {
    /// Null-space momentum unload gain, 1/s (maps stored wheel momentum,
    /// N*m*s, into null-space unloading torque, N*m). Zero disables
    /// unloading.
    pub null_space_unload_per_s: f64,
}

impl WheelAllocatorConfig {
    /// Structural validation of the allocator configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.null_space_unload_per_s.is_finite() || self.null_space_unload_per_s < 0.0 {
            return Err(LeibnizError::validation(format!(
                "wheel allocator config: null_space_unload_per_s must be \
                 finite and >= 0 (got {}); 0 disables unloading",
                self.null_space_unload_per_s
            )));
        }
        Ok(())
    }
}

/// Result of one allocation tick.
#[derive(Debug, Clone, PartialEq)]
pub struct AllocationResult {
    /// Actuator commands (the frozen truth/FSW seam struct). Each
    /// allocator fills its own channel(s); the M6 `CompositeAllocator`
    /// merges wheel/CMG, MTQ, and RCS channels into one suite-shaped set.
    pub commands: ActuatorCommands,
    /// Net platform torque the clamped commands realize, N*m body frame
    /// (`-A u_clamped`, recomputed AFTER clamping — equals the requested
    /// torque only up to rounding when no clamp engaged).
    pub torque_achieved_b_nm: [f64; 3],
    /// True iff any per-wheel torque clamp engaged this tick.
    pub saturated: bool,
    /// Allocation singularity measure `sqrt(det(A A^T))` (dimensionless).
    /// Constant for a fixed wheel geometry; recorded per tick for telemetry
    /// parity with the M6 CMG allocator, whose measure varies with gimbal
    /// state.
    pub singularity_measure: f64,
}

/// Per-tick plant feedback handed to a [`TorqueAllocator`] (scaffold-frozen
/// M6 shape; lifetime-parameterized like `ControlInputs`).
#[derive(Debug, Clone)]
pub struct AllocationFeedback<'a> {
    /// Current absolute axial wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta_nms: &'a [f64],
    /// Current CMG gimbal angles, rad, one per gimbal (empty without CMGs).
    pub gimbal_angles_rad: &'a [f64],
    /// FSW-side body-frame magnetic field, tesla (environment field rotated
    /// with the ESTIMATED attitude); `None` without a field model.
    pub b_field_b_t: Option<[f64; 3]>,
    /// Torque request routed to the RCS by the momentum manager, N*m body
    /// frame; `None` when no desaturation stage is active.
    pub rcs_torque_request_b_nm: Option<[f64; 3]>,
    /// Control tick length, seconds.
    pub dt_s: f64,
}

/// Torque allocator seam.
pub trait TorqueAllocator: Send {
    /// Stable allocator identifier.
    fn allocator_id(&self) -> &'static str;

    /// Allocate the controller output onto actuator commands.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult>;
}

/// Pseudoinverse reaction-wheel torque allocator with null-space momentum
/// unloading. Internal representation is owned by the adcs-allocation
/// package.
///
/// Build time: precomputes the minimum-norm pseudoinverse
/// `A_pinv = A^T (A A^T)^{-1}` (N x 3) and the row-space projector
/// `P = A_pinv A` (N x N) from the fixed wheel geometry.
///
/// Per tick: `u = -A_pinv tau - k (I - P) h`, clamped per wheel into
/// `[-max_torque_nm, +max_torque_nm]`. The null-space unload term adds zero
/// net body torque because `A (I - P) = 0` in exact arithmetic, and in
/// CONTINUOUS time it never grows the stored momentum: `d|h|^2/dt =
/// 2 h . u_null = -2 k |(I - P) h|^2 <= 0`. The closed loop applies it
/// DISCRETELY (ZOH over one control tick `dt`), mapping the null-space
/// momentum to `(1 - k*dt) h` per tick, which bleeds only for `k*dt < 2`;
/// unstable pairings are rejected by `AocsComponentRunRequest::validate`.
#[derive(Debug)]
pub struct WheelPseudoinverseAllocator {
    /// Unit wheel spin axes in the body frame; `axes_b[i]` is column `i` of
    /// the 3xN allocation matrix `A`.
    axes_b: Vec<[f64; 3]>,
    /// Per-wheel motor torque limits, N*m (symmetric clamp).
    max_torques_nm: Vec<f64>,
    /// Rows of the N x 3 pseudoinverse `A_pinv = A^T (A A^T)^{-1}`.
    a_pinv: Vec<[f64; 3]>,
    /// Row-major flat N x N row-space projector `P = A_pinv A`.
    projector: Vec<f64>,
    /// `sqrt(det(A A^T))`, constant for the fixed wheel geometry.
    singularity_measure: f64,
    config: WheelAllocatorConfig,
}

impl WheelPseudoinverseAllocator {
    /// New allocator over the declared wheel set.
    ///
    /// Validation: at least 3 wheels (three-axis control) and spin axes
    /// spanning three axes (`det(A A^T)` above [`MIN_WHEEL_GRAMIAN_DET`]).
    pub fn new(wheels: &[ReactionWheelSpec], config: WheelAllocatorConfig) -> LeibnizResult<Self> {
        config.validate()?;
        let n = wheels.len();
        if n < 3 {
            return Err(LeibnizError::validation(format!(
                "wheel pseudoinverse allocator: three-axis wheel control \
                 needs at least 3 wheels (got {n})"
            )));
        }
        let axes_b: Vec<[f64; 3]> = wheels.iter().map(ReactionWheelSpec::spin_axis_b).collect();
        let max_torques_nm: Vec<f64> = wheels
            .iter()
            .map(ReactionWheelSpec::max_torque_nm)
            .collect();

        // Gramian G = A A^T (3x3 symmetric, order one for unit axes).
        let mut g = [[0.0_f64; 3]; 3];
        for axis in &axes_b {
            for (r, g_row) in g.iter_mut().enumerate() {
                for (c, entry) in g_row.iter_mut().enumerate() {
                    *entry += axis[r] * axis[c];
                }
            }
        }

        // det(G) via cofactor expansion along the first row, then the
        // adjugate-over-det inverse — mirrors the guard style of `invert3`
        // in `dynamics/attitude/rigid_body.rs`, including the explicit NaN
        // arm (NaN comparisons are always false, so `<=` alone cannot catch
        // a poisoned determinant).
        let c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
        let c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
        let c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
        let det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
        if det <= MIN_WHEEL_GRAMIAN_DET || det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "wheel pseudoinverse allocator: the wheel spin axes do not \
                 span three axes (gramian is singular: det(A A^T) = {det:e} \
                 <= {MIN_WHEEL_GRAMIAN_DET:e})"
            )));
        }
        let inv = 1.0 / det;
        // inverse = adjugate / det = cofactor-transpose / det.
        let g_inv = [
            [
                c00 * inv,
                (g[0][2] * g[2][1] - g[0][1] * g[2][2]) * inv,
                (g[0][1] * g[1][2] - g[0][2] * g[1][1]) * inv,
            ],
            [
                c01 * inv,
                (g[0][0] * g[2][2] - g[0][2] * g[2][0]) * inv,
                (g[0][2] * g[1][0] - g[0][0] * g[1][2]) * inv,
            ],
            [
                c02 * inv,
                (g[0][1] * g[2][0] - g[0][0] * g[2][1]) * inv,
                (g[0][0] * g[1][1] - g[0][1] * g[1][0]) * inv,
            ],
        ];

        // A_pinv = A^T G_inv: row i is s_i^T G_inv.
        let a_pinv: Vec<[f64; 3]> = axes_b
            .iter()
            .map(|axis| {
                let mut row = [0.0_f64; 3];
                for (j, entry) in row.iter_mut().enumerate() {
                    *entry = axis[0] * g_inv[0][j] + axis[1] * g_inv[1][j] + axis[2] * g_inv[2][j];
                }
                row
            })
            .collect();

        // Row-space projector P = A_pinv A: P[i][j] = a_pinv[i] . s_j.
        let mut projector = vec![0.0_f64; n * n];
        for (i, pinv_row) in a_pinv.iter().enumerate() {
            for (j, axis) in axes_b.iter().enumerate() {
                projector[i * n + j] =
                    pinv_row[0] * axis[0] + pinv_row[1] * axis[1] + pinv_row[2] * axis[2];
            }
        }

        Ok(Self {
            axes_b,
            max_torques_nm,
            a_pinv,
            projector,
            singularity_measure: det.sqrt(),
            config,
        })
    }
}

impl TorqueAllocator for WheelPseudoinverseAllocator {
    fn allocator_id(&self) -> &'static str {
        "wheel_pseudoinverse"
    }

    /// Allocate a commanded body torque onto the wheel set.
    ///
    /// `u = -A_pinv tau - k (I - P) h`, clamped per wheel (see the frozen
    /// sign contract in the module docs and the type-level algorithm note);
    /// `torque_achieved_b_nm = -A u_clamped` is recomputed AFTER clamping,
    /// so it equals `tau` only up to rounding when no clamp engaged.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        // Only the wheel momenta channel of the feedback is consumed here;
        // the M6 fields (gimbal angles, field, RCS request, dt) are for the
        // CMG / MTQ / RCS / composite allocators.
        let wheel_momenta_nms = feedback.wheel_momenta_nms;
        // (a) Deliberately no wildcard arm: a new ControllerOutput variant
        // must decide its allocation story at compile time.
        let tau = match output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                return Err(LeibnizError::validation(
                    "wheel pseudoinverse allocator: dipole outputs are not \
                     allocatable in M4 (magnetorquer allocation arrives \
                     with the M6 momentum manager); command BodyTorque \
                     instead",
                ));
            }
        };

        // (b) Structural guards.
        if !is_finite_vec3(tau) {
            return Err(LeibnizError::validation(format!(
                "wheel pseudoinverse allocator: commanded body torque must \
                 be finite (got [{}, {}, {}] N*m)",
                tau[0], tau[1], tau[2]
            )));
        }
        let n = self.axes_b.len();
        if wheel_momenta_nms.len() != n {
            return Err(LeibnizError::validation(format!(
                "wheel pseudoinverse allocator: wheel_momenta_nms length {} \
                 does not match the wheel count {n}",
                wheel_momenta_nms.len()
            )));
        }

        let k = self.config.null_space_unload_per_s;
        let mut u = vec![0.0_f64; n];
        for (i, u_i) in u.iter_mut().enumerate() {
            // (c) Base solution: minimum-norm exact realization. MINUS per
            // the frozen sign contract with ActuatorSuite::evaluate (the
            // platform reaction torque is -sum_i s_i u_i).
            let pinv_row = &self.a_pinv[i];
            *u_i = -(pinv_row[0] * tau[0] + pinv_row[1] * tau[1] + pinv_row[2] * tau[2]);

            // (d) Null-space momentum unload: -k (I - P) h adds zero net
            // body torque because A (I - P) = 0 in exact arithmetic. The
            // k == 0 guard keeps the disabled term EXACTLY zero (no
            // rounding residue from the projector product).
            if k != 0.0 {
                let projected_h: f64 = self.projector[i * n..(i + 1) * n]
                    .iter()
                    .zip(wheel_momenta_nms)
                    .map(|(p, h)| p * h)
                    .sum();
                *u_i -= k * (wheel_momenta_nms[i] - projected_h);
            }
        }

        // (e) Per-wheel symmetric clamp.
        let mut saturated = false;
        for (u_i, &limit) in u.iter_mut().zip(&self.max_torques_nm) {
            let clamped = u_i.clamp(-limit, limit);
            if clamped != *u_i {
                saturated = true;
            }
            *u_i = clamped;
        }

        // (f) Achieved platform torque from the CLAMPED commands (equals
        // tau only up to rounding when no clamp engaged).
        let mut torque_achieved_b_nm = [0.0_f64; 3];
        for (j, achieved) in torque_achieved_b_nm.iter_mut().enumerate() {
            let mut sum = 0.0_f64;
            for (axis, u_i) in self.axes_b.iter().zip(&u) {
                sum += axis[j] * u_i;
            }
            *achieved = -sum;
        }

        // (g) M4 fills wheel torques only; MTQ dipoles and RCS throttles
        // stay empty until their allocation layers arrive (M6).
        Ok(AllocationResult {
            commands: ActuatorCommands {
                wheel_torques_nm: u,
                ..ActuatorCommands::default()
            },
            torque_achieved_b_nm,
            saturated,
            singularity_measure: self.singularity_measure,
        })
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{DMatrix, DVector};

    use super::*;

    /// Wheel spec helper: momentum 1.0 N*m*s, rotor inertia 0.05 kg*m^2.
    fn wheel(name: &str, axis: [f64; 3], max_torque_nm: f64) -> ReactionWheelSpec {
        ReactionWheelSpec::new(name, axis, max_torque_nm, 1.0, 0.05).expect("valid wheel spec")
    }

    /// Three wheels on the body axes e1, e2, e3.
    fn identity_triad(max_torque_nm: f64) -> Vec<ReactionWheelSpec> {
        vec![
            wheel("rw-x", [1.0, 0.0, 0.0], max_torque_nm),
            wheel("rw-y", [0.0, 1.0, 0.0], max_torque_nm),
            wheel("rw-z", [0.0, 0.0, 1.0], max_torque_nm),
        ]
    }

    /// Four-wheel pyramid: normalized columns of [1,0,1], [-1,0,1],
    /// [0,1,1], [0,-1,1] (each scaled by 1/sqrt(2)).
    fn pyramid() -> Vec<ReactionWheelSpec> {
        let s = 1.0 / 2.0_f64.sqrt();
        vec![
            wheel("rw-1", [s, 0.0, s], 0.2),
            wheel("rw-2", [-s, 0.0, s], 0.2),
            wheel("rw-3", [0.0, s, s], 0.2),
            wheel("rw-4", [0.0, -s, s], 0.2),
        ]
    }

    fn config(k: f64) -> WheelAllocatorConfig {
        WheelAllocatorConfig {
            null_space_unload_per_s: k,
        }
    }

    fn body_torque(tau: [f64; 3]) -> ControllerOutput {
        ControllerOutput::BodyTorque { torque_b_nm: tau }
    }

    /// Wheel-only feedback: empty gimbal slice, no field, no RCS request,
    /// dt 1.0 s.
    fn feedback(wheel_momenta_nms: &[f64]) -> AllocationFeedback<'_> {
        AllocationFeedback {
            wheel_momenta_nms,
            gimbal_angles_rad: &[],
            b_field_b_t: None,
            rcs_torque_request_b_nm: None,
            dt_s: 1.0,
        }
    }

    /// Assert `err` is a validation error whose message contains every
    /// needle.
    fn expect_validation_containing(err: LeibnizError, needles: &[&str]) {
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        let msg = err.to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "error message {msg:?} does not contain {needle:?}"
            );
        }
    }

    #[test]
    fn identity_triad_allocates_exactly() {
        let mut allocator = WheelPseudoinverseAllocator::new(&identity_triad(0.2), config(0.0))
            .expect("identity triad builds");
        assert_eq!(allocator.allocator_id(), "wheel_pseudoinverse");

        let tau = [0.01, -0.02, 0.015];
        let result = allocator
            .allocate(&body_torque(tau), &feedback(&[0.0; 3]))
            .expect("allocation succeeds");

        for (i, &tau_i) in tau.iter().enumerate() {
            assert!(
                (result.commands.wheel_torques_nm[i] - (-tau_i)).abs() <= 1e-15,
                "u[{i}] = {} must equal -tau[{i}] = {}",
                result.commands.wheel_torques_nm[i],
                -tau_i
            );
            assert!(
                (result.torque_achieved_b_nm[i] - tau_i).abs() <= 1e-15,
                "achieved[{i}] = {} must equal tau[{i}] = {}",
                result.torque_achieved_b_nm[i],
                tau_i
            );
        }
        assert!(!result.saturated);
        assert!(
            (result.singularity_measure - 1.0).abs() <= 1e-15,
            "identity gramian: sqrt(det I) = 1, got {}",
            result.singularity_measure
        );
        assert!(result.commands.mtq_dipoles_a_m2.is_empty());
        assert!(result.commands.rcs_throttles.is_empty());
    }

    #[test]
    fn four_wheel_pyramid_matches_nalgebra_pinv_oracle() {
        let mut allocator =
            WheelPseudoinverseAllocator::new(&pyramid(), config(0.0)).expect("pyramid builds");
        let tau = [0.01, -0.02, 0.015];
        let result = allocator
            .allocate(&body_torque(tau), &feedback(&[0.0; 4]))
            .expect("allocation succeeds");

        // nalgebra Moore-Penrose oracle: u = -pinv(A) tau.
        let s = 1.0 / 2.0_f64.sqrt();
        #[rustfmt::skip]
        let a = DMatrix::from_row_slice(3, 4, &[
            s,   -s,  0.0, 0.0,
            0.0, 0.0, s,   -s,
            s,   s,   s,   s,
        ]);
        let pinv = a.pseudo_inverse(1e-12).expect("pinv exists");
        let u_oracle = -(&pinv * DVector::from_column_slice(&tau));

        for i in 0..4 {
            assert!(
                (result.commands.wheel_torques_nm[i] - u_oracle[i]).abs() <= 1e-12,
                "u[{i}] = {} must match the pinv oracle {}",
                result.commands.wheel_torques_nm[i],
                u_oracle[i]
            );
        }
        for (j, &tau_j) in tau.iter().enumerate() {
            assert!(
                (result.torque_achieved_b_nm[j] - tau_j).abs() <= 1e-13,
                "achieved[{j}] = {} must equal tau[{j}] = {}",
                result.torque_achieved_b_nm[j],
                tau_j
            );
        }
        assert!(!result.saturated);
        // Pyramid gramian G = diag(1, 1, 2): sqrt(det G) = sqrt(2).
        assert!((result.singularity_measure - 2.0_f64.sqrt()).abs() <= 1e-15);
    }

    #[test]
    fn null_space_unload_adds_zero_torque_and_bleeds_momentum() {
        let wheels = pyramid();
        let h = [0.4, -0.2, 0.3, 0.1];

        let mut allocator =
            WheelPseudoinverseAllocator::new(&wheels, config(0.05)).expect("pyramid builds");
        let result = allocator
            .allocate(&body_torque([0.0; 3]), &feedback(&h))
            .expect("allocation succeeds");

        // Null-space term adds zero net body torque.
        for (j, achieved) in result.torque_achieved_b_nm.iter().enumerate() {
            assert!(
                achieved.abs() <= 1e-13,
                "achieved[{j}] = {achieved} must be ~0 for a pure null-space command"
            );
        }
        // ... but produces nonzero unload commands ...
        assert!(
            result.commands.wheel_torques_nm.iter().any(|&u| u != 0.0),
            "unloading must command nonzero wheel torques"
        );
        // ... that never grow the stored momentum: d|h|^2/dt = 2 h . u.
        let h_dot_u: f64 = result
            .commands
            .wheel_torques_nm
            .iter()
            .zip(&h)
            .map(|(u, h_i)| u * h_i)
            .sum();
        assert!(
            h_dot_u <= 0.0,
            "h . u = {h_dot_u} must be <= 0 (unloading never grows |h|^2)"
        );
        assert!(!result.saturated);

        // k = 0 disables unloading EXACTLY: all commands are zero.
        let mut disabled =
            WheelPseudoinverseAllocator::new(&wheels, config(0.0)).expect("pyramid builds");
        let zero = disabled
            .allocate(&body_torque([0.0; 3]), &feedback(&h))
            .expect("allocation succeeds");
        assert!(
            zero.commands.wheel_torques_nm.iter().all(|&u| u == 0.0),
            "k = 0 must produce exactly zero commands, got {:?}",
            zero.commands.wheel_torques_nm
        );
    }

    #[test]
    fn clamp_reports_saturation_and_recomputes_achieved() {
        let mut allocator = WheelPseudoinverseAllocator::new(&identity_triad(0.1), config(0.0))
            .expect("identity triad builds");
        let tau = [0.5, 0.0, 0.0];
        let result = allocator
            .allocate(&body_torque(tau), &feedback(&[0.0; 3]))
            .expect("allocation succeeds");

        // Realizing +x platform torque needs u_x = -0.5 (sign contract),
        // clamped to exactly the -0.1 limit.
        let u = &result.commands.wheel_torques_nm;
        assert_eq!(u[0], -0.1, "u_x must clamp to exactly -max_torque_nm");
        assert!(result.saturated);

        // achieved = -A u_clamped, recomputed by hand with the same
        // summation order (bit-compare).
        let axes: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for j in 0..3 {
            let mut sum = 0.0_f64;
            for (axis, u_i) in axes.iter().zip(u) {
                sum += axis[j] * u_i;
            }
            let expected = -sum;
            assert_eq!(
                result.torque_achieved_b_nm[j].to_bits(),
                expected.to_bits(),
                "achieved[{j}] must bit-match the hand recomputation"
            );
        }
        assert_ne!(
            result.torque_achieved_b_nm, tau,
            "a clamped allocation cannot realize the full request"
        );
    }

    #[test]
    fn coplanar_axes_rejected() {
        let s = 1.0 / 2.0_f64.sqrt();
        let wheels = vec![
            wheel("rw-1", [1.0, 0.0, 0.0], 0.2),
            wheel("rw-2", [0.0, 1.0, 0.0], 0.2),
            wheel("rw-3", [s, s, 0.0], 0.2),
        ];
        let err = WheelPseudoinverseAllocator::new(&wheels, config(0.0))
            .expect_err("coplanar axes must be rejected");
        expect_validation_containing(err, &["span", "singular"]);
    }

    #[test]
    fn fewer_than_three_wheels_rejected() {
        let wheels = vec![
            wheel("rw-1", [1.0, 0.0, 0.0], 0.2),
            wheel("rw-2", [0.0, 1.0, 0.0], 0.2),
        ];
        let err = WheelPseudoinverseAllocator::new(&wheels, config(0.0))
            .expect_err("2 wheels must be rejected");
        expect_validation_containing(err, &["at least 3 wheels", "got 2"]);
    }

    #[test]
    fn wheel_primary_rejects_dipole_and_both_outputs() {
        let mut allocator = WheelPseudoinverseAllocator::new(&identity_triad(0.2), config(0.0))
            .expect("identity triad builds");

        let dipole = ControllerOutput::Dipole {
            dipole_a_m2: [1.0, 0.0, 0.0],
        };
        let err = allocator
            .allocate(&dipole, &feedback(&[0.0; 3]))
            .expect_err("Dipole must be rejected by the wheel-primary allocator");
        expect_validation_containing(err, &["M6"]);

        let both = ControllerOutput::Both {
            torque_b_nm: [0.01, 0.0, 0.0],
            dipole_a_m2: [1.0, 0.0, 0.0],
        };
        let err = allocator
            .allocate(&both, &feedback(&[0.0; 3]))
            .expect_err("Both must be rejected by the wheel-primary allocator");
        expect_validation_containing(err, &["M6"]);
    }

    #[test]
    fn mismatched_momentum_length_rejected() {
        let mut allocator = WheelPseudoinverseAllocator::new(&identity_triad(0.2), config(0.0))
            .expect("identity triad builds");
        let err = allocator
            .allocate(&body_torque([0.01, 0.0, 0.0]), &feedback(&[0.0, 0.0]))
            .expect_err("2-entry momentum slice must be rejected");
        expect_validation_containing(err, &["length 2", "wheel count 3"]);
    }

    #[test]
    fn config_rejects_negative_and_non_finite_gains() {
        config(0.0)
            .validate()
            .expect("zero gain disables unloading");
        config(0.05).validate().expect("positive gain is valid");
        for bad in [-0.01, f64::NAN, f64::INFINITY] {
            let err = config(bad)
                .validate()
                .expect_err("negative / non-finite gain must be rejected");
            expect_validation_containing(err, &["null_space_unload_per_s"]);
        }
    }

    #[test]
    fn non_finite_torque_rejected() {
        let mut allocator = WheelPseudoinverseAllocator::new(&identity_triad(0.2), config(0.0))
            .expect("identity triad builds");
        let err = allocator
            .allocate(&body_torque([f64::NAN, 0.0, 0.0]), &feedback(&[0.0; 3]))
            .expect_err("non-finite torque must be rejected");
        expect_validation_containing(err, &["finite"]);
    }
}
