//! Cross-product magnetorquer allocator (M6).
//!
//! Maps a TOTAL commanded body dipole `m_des` (A*m^2) onto per-magnetorquer
//! dipole commands: `d = A_pinv m_des` with `A` the 3xN matrix of unit
//! device axes and NO sign flip — device dipoles add directly (the realized
//! total is `A d`), unlike the wheel reaction-torque contract in
//! `allocation/mod.rs`. Per-device commands clamp to
//! `+/- max_dipole_a_m2`.
//!
//! Achieved-torque REPORTING uses `AllocationFeedback::b_field_b_t` — the
//! FSW-side body-frame magnetic field in tesla: the realized total dipole
//! `m_real = A d_clamped` exerts `cross(m_real, B_body)` N*m. Without a
//! field sample the dipole exerts no KNOWN torque and zeros are reported.
//! SI units: dipole A*m^2, field tesla, torque N*m. Frozen allocator id:
//! `mtq_cross_product`.

use super::{AllocationFeedback, AllocationResult, TorqueAllocator};
use crate::{
    adcs::control::ControllerOutput,
    dynamics::attitude::commands::ActuatorCommands,
    math::numerics::math::{cross3, is_finite_vec3},
    mission::attitude::MagnetorquerSpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Gramian determinant guard threshold for a 3xN UNIT-column set (same
/// scale-safe reasoning as `MIN_WHEEL_GRAMIAN_DET` in `allocation/mod.rs`:
/// unit columns make the gramian entries order one).
pub(crate) const MIN_UNIT_GRAMIAN_DET: f64 = 1.0e-10;

/// Gramian `G = C C^T` determinant and adjugate inverse of a 3xN column
/// set — the wheel allocator's construction (`allocation/mod.rs`) factored
/// for reuse by the MTQ and RCS allocators, including the explicit NaN arm
/// in the CALLER's guard (NaN comparisons are always false, so a threshold
/// check alone cannot catch a poisoned determinant).
///
/// The returned inverse is meaningful ONLY when the caller has guarded the
/// determinant (a near-zero or NaN determinant poisons `adjugate / det`).
pub(crate) fn gramian_det_and_inverse(columns: &[[f64; 3]]) -> (f64, [[f64; 3]; 3]) {
    let mut g = [[0.0_f64; 3]; 3];
    for column in columns {
        for (r, g_row) in g.iter_mut().enumerate() {
            for (c, entry) in g_row.iter_mut().enumerate() {
                *entry += column[r] * column[c];
            }
        }
    }

    // det(G) via cofactor expansion along the first row, then the
    // adjugate-over-det inverse (mirrors `invert3` in
    // `dynamics/attitude/rigid_body.rs`).
    let c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
    let c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
    let c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
    let det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
    let inv = 1.0 / det;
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
    (det, g_inv)
}

/// Rows of the N x 3 minimum-norm pseudoinverse `C^T G_inv` over the given
/// column set (row `i` is `c_i^T G_inv`). Shared by the MTQ and RCS
/// allocators; mirrors the wheel allocator's build in `allocation/mod.rs`.
pub(crate) fn pinv_rows(columns: &[[f64; 3]], g_inv: &[[f64; 3]; 3]) -> Vec<[f64; 3]> {
    columns
        .iter()
        .map(|column| {
            let mut row = [0.0_f64; 3];
            for (j, entry) in row.iter_mut().enumerate() {
                *entry =
                    column[0] * g_inv[0][j] + column[1] * g_inv[1][j] + column[2] * g_inv[2][j];
            }
            row
        })
        .collect()
}

/// One MTQ allocation (pkg-internal seam consumed by the composite
/// allocator).
#[derive(Debug, Clone)]
pub(crate) struct MtqAllocation {
    /// Per-device dipole commands, A*m^2, one per magnetorquer (clamped).
    pub dipoles_a_m2: Vec<f64>,
    /// Torque the realized total dipole exerts, N*m body frame:
    /// `cross(A d_clamped, B_body)` when a field sample is present, zeros
    /// otherwise (without a field sample the dipole exerts no KNOWN
    /// torque).
    pub torque_achieved_b_nm: [f64; 3],
    /// True iff any per-device dipole clamp engaged.
    pub saturated: bool,
}

/// Cross-product magnetorquer allocator: minimum-norm pseudoinverse dipole
/// distribution with per-device clamping.
#[derive(Debug)]
pub struct MtqAllocator {
    /// Unit device dipole axes in the body frame; `axes_b[i]` is column `i`
    /// of the 3xN allocation matrix `A`.
    axes_b: Vec<[f64; 3]>,
    /// Per-device dipole limits, A*m^2 (symmetric clamp).
    max_dipoles_a_m2: Vec<f64>,
    /// Rows of the N x 3 pseudoinverse `A_pinv = A^T (A A^T)^{-1}`.
    a_pinv: Vec<[f64; 3]>,
    /// `sqrt(det(A A^T))`, constant for the fixed device geometry.
    singularity_measure: f64,
}

impl MtqAllocator {
    /// New magnetorquer allocator over the declared magnetorquer set.
    ///
    /// Validation: at least 3 devices (three-axis dipole authority) and
    /// unit axes spanning three axes (`det(A A^T)` above
    /// [`MIN_UNIT_GRAMIAN_DET`], same guard style as the wheel allocator).
    pub fn new(mtqs: &[MagnetorquerSpec]) -> LeibnizResult<Self> {
        for mtq in mtqs {
            mtq.validate()?;
        }
        let n = mtqs.len();
        if n < 3 {
            return Err(LeibnizError::validation(format!(
                "mtq allocator: three-axis dipole allocation needs at least \
                 3 magnetorquers (got {n})"
            )));
        }
        let axes_b: Vec<[f64; 3]> = mtqs.iter().map(MagnetorquerSpec::axis_b).collect();
        let max_dipoles_a_m2: Vec<f64> =
            mtqs.iter().map(MagnetorquerSpec::max_dipole_a_m2).collect();

        let (det, g_inv) = gramian_det_and_inverse(&axes_b);
        if det <= MIN_UNIT_GRAMIAN_DET || det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "mtq allocator: the magnetorquer axes do not span three axes \
                 (gramian is singular: det(A A^T) = {det:e} <= \
                 {MIN_UNIT_GRAMIAN_DET:e})"
            )));
        }
        let a_pinv = pinv_rows(&axes_b, &g_inv);

        Ok(Self {
            axes_b,
            max_dipoles_a_m2,
            a_pinv,
            singularity_measure: det.sqrt(),
        })
    }

    /// Number of magnetorquer devices this allocator commands.
    pub(crate) fn device_count(&self) -> usize {
        self.axes_b.len()
    }

    /// Allocate a TOTAL commanded body dipole onto the device set (the
    /// pkg-internal seam the composite allocator calls directly).
    ///
    /// `d = A_pinv m_des` with NO sign flip (device dipoles add directly:
    /// the realized total is `A d`, unlike the wheel reaction), clamped
    /// per device into `[-max_dipole_a_m2, +max_dipole_a_m2]`. The
    /// achieved torque is `cross(A d_clamped, B_body)` when a field sample
    /// is present, zeros otherwise (no field sample means no KNOWN torque).
    pub(crate) fn allocate_dipole(
        &self,
        m_des_a_m2: [f64; 3],
        b_field_b_t: Option<[f64; 3]>,
    ) -> LeibnizResult<MtqAllocation> {
        if !is_finite_vec3(m_des_a_m2) {
            return Err(LeibnizError::validation(format!(
                "mtq allocator: commanded dipole must be finite (got \
                 [{}, {}, {}] A*m^2)",
                m_des_a_m2[0], m_des_a_m2[1], m_des_a_m2[2],
            )));
        }

        // d = A_pinv m_des (no sign flip), clamped per device.
        let mut saturated = false;
        let mut dipoles_a_m2 = Vec::with_capacity(self.a_pinv.len());
        for (pinv_row, &limit) in self.a_pinv.iter().zip(&self.max_dipoles_a_m2) {
            let d = pinv_row[0] * m_des_a_m2[0]
                + pinv_row[1] * m_des_a_m2[1]
                + pinv_row[2] * m_des_a_m2[2];
            let clamped = d.clamp(-limit, limit);
            if clamped != d {
                saturated = true;
            }
            dipoles_a_m2.push(clamped);
        }

        // Realized total dipole m_real = A d_clamped (same summation shape
        // as the wheel allocator's achieved-torque recomputation).
        let mut m_real_a_m2 = [0.0_f64; 3];
        for (j, total) in m_real_a_m2.iter_mut().enumerate() {
            let mut sum = 0.0_f64;
            for (axis, d) in self.axes_b.iter().zip(&dipoles_a_m2) {
                sum += axis[j] * d;
            }
            *total = sum;
        }

        // Reported achieved torque: cross(m_real, B_body) with a field
        // sample; without one the dipole exerts no KNOWN torque (zeros).
        let torque_achieved_b_nm = match b_field_b_t {
            Some(b_b_t) => cross3(m_real_a_m2, b_b_t),
            None => [0.0; 3],
        };

        Ok(MtqAllocation {
            dipoles_a_m2,
            torque_achieved_b_nm,
            saturated,
        })
    }
}

impl TorqueAllocator for MtqAllocator {
    fn allocator_id(&self) -> &'static str {
        "mtq_cross_product"
    }

    /// Allocate a commanded dipole onto the magnetorquer set.
    ///
    /// Accepts ONLY [`ControllerOutput::Dipole`]; `BodyTorque` and `Both`
    /// are rejected (a torque request has no unique dipole realization —
    /// route mixed outputs through the composite allocator). Exhaustive
    /// match, no wildcard arm.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        let m_des_a_m2 = match output {
            ControllerOutput::Dipole { dipole_a_m2 } => *dipole_a_m2,
            ControllerOutput::BodyTorque { .. } | ControllerOutput::Both { .. } => {
                return Err(LeibnizError::validation(
                    "mtq allocator: only Dipole outputs are allocatable \
                     (BodyTorque / Both must route through the composite \
                     allocator, which splits the torque to the primary)",
                ));
            }
        };
        let allocation = self.allocate_dipole(m_des_a_m2, feedback.b_field_b_t)?;
        Ok(AllocationResult {
            commands: ActuatorCommands {
                mtq_dipoles_a_m2: allocation.dipoles_a_m2,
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
    use crate::math::numerics::math::{dot3, norm3};

    fn mtq(name: &str, axis: [f64; 3], max_dipole: f64) -> MagnetorquerSpec {
        MagnetorquerSpec::new(name, axis, max_dipole).expect("valid magnetorquer spec")
    }

    /// Three torquers on the body axes e1, e2, e3.
    fn orthogonal_triad(max_dipole: f64) -> Vec<MagnetorquerSpec> {
        vec![
            mtq("mtq-x", [1.0, 0.0, 0.0], max_dipole),
            mtq("mtq-y", [0.0, 1.0, 0.0], max_dipole),
            mtq("mtq-z", [0.0, 0.0, 1.0], max_dipole),
        ]
    }

    /// Four-device skewed set: normalized axes [1,0,1], [-1,0,1], [0,1,1],
    /// [0,-1,1] (each scaled by 1/sqrt(2)).
    fn skewed_four() -> Vec<MagnetorquerSpec> {
        let s = 1.0 / 2.0_f64.sqrt();
        vec![
            mtq("mtq-1", [s, 0.0, s], 500.0),
            mtq("mtq-2", [-s, 0.0, s], 500.0),
            mtq("mtq-3", [0.0, s, s], 500.0),
            mtq("mtq-4", [0.0, -s, s], 500.0),
        ]
    }

    fn dipole_output(m: [f64; 3]) -> ControllerOutput {
        ControllerOutput::Dipole { dipole_a_m2: m }
    }

    fn feedback(b_field_b_t: Option<[f64; 3]>) -> AllocationFeedback<'static> {
        AllocationFeedback {
            wheel_momenta_nms: &[],
            gimbal_angles_rad: &[],
            b_field_b_t,
            rcs_torque_request_b_nm: None,
            dt_s: 1.0,
        }
    }

    #[test]
    fn orthogonal_triad_dipoles_equal_the_request_bitwise() {
        let mut allocator =
            MtqAllocator::new(&orthogonal_triad(1000.0)).expect("orthogonal triad builds");
        assert_eq!(allocator.allocator_id(), "mtq_cross_product");
        assert_eq!(allocator.device_count(), 3);

        let m_des = [10.0, -20.0, 15.5];
        let result = allocator
            .allocate(&dipole_output(m_des), &feedback(None))
            .expect("allocation succeeds");

        for (i, &m_i) in m_des.iter().enumerate() {
            assert_eq!(
                result.commands.mtq_dipoles_a_m2[i].to_bits(),
                m_i.to_bits(),
                "identity axes: d[{i}] must equal m_des[{i}] bit-for-bit",
            );
        }
        assert!(!result.saturated);
        // No field sample: the dipole exerts no KNOWN torque.
        assert_eq!(result.torque_achieved_b_nm, [0.0; 3]);
        assert!((result.singularity_measure - 1.0).abs() <= 1e-15);
        assert!(result.commands.wheel_torques_nm.is_empty());
        assert!(result.commands.rcs_throttles.is_empty());
    }

    #[test]
    fn skewed_four_device_set_matches_nalgebra_pinv_oracle() {
        let mut allocator = MtqAllocator::new(&skewed_four()).expect("skewed set builds");
        let m_des = [30.0, -12.0, 45.0];
        let result = allocator
            .allocate(&dipole_output(m_des), &feedback(None))
            .expect("allocation succeeds");

        // nalgebra Moore-Penrose oracle: d = pinv(A) m_des (NO sign flip).
        let s = 1.0 / 2.0_f64.sqrt();
        #[rustfmt::skip]
        let a = DMatrix::from_row_slice(3, 4, &[
            s,   -s,  0.0, 0.0,
            0.0, 0.0, s,   -s,
            s,   s,   s,   s,
        ]);
        let pinv = a.pseudo_inverse(1e-12).expect("pinv exists");
        let d_oracle = &pinv * DVector::from_column_slice(&m_des);

        for i in 0..4 {
            assert!(
                (result.commands.mtq_dipoles_a_m2[i] - d_oracle[i]).abs() <= 1e-12,
                "d[{i}] = {} must match the pinv oracle {}",
                result.commands.mtq_dipoles_a_m2[i],
                d_oracle[i],
            );
        }
        assert!(!result.saturated);
    }

    #[test]
    fn clamp_engages_and_flags_saturation() {
        let mut allocator =
            MtqAllocator::new(&orthogonal_triad(1.0)).expect("orthogonal triad builds");
        let result = allocator
            .allocate(&dipole_output([10.0, 0.0, -0.5]), &feedback(None))
            .expect("allocation succeeds");
        assert_eq!(
            result.commands.mtq_dipoles_a_m2[0], 1.0,
            "d_x must clamp to exactly +max_dipole_a_m2",
        );
        assert_eq!(result.commands.mtq_dipoles_a_m2[2], -0.5, "unclamped");
        assert!(result.saturated);
    }

    #[test]
    fn achieved_torque_is_cross_of_realized_dipole_and_field_bitwise() {
        let mtqs = orthogonal_triad(1.0);
        let mut allocator = MtqAllocator::new(&mtqs).expect("orthogonal triad builds");
        let b = [2.0e-5, -1.0e-5, 3.0e-5];
        let m_des = [10.0, 0.3, -0.5]; // x clamps to 1.0.
        let result = allocator
            .allocate(&dipole_output(m_des), &feedback(Some(b)))
            .expect("allocation succeeds");
        assert!(result.saturated);

        // Hand recomputation with the SAME operation order: m_real =
        // A d_clamped summed device-major per axis, then cross3.
        let d_clamped = &result.commands.mtq_dipoles_a_m2;
        let axes: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mut m_real = [0.0_f64; 3];
        for (j, total) in m_real.iter_mut().enumerate() {
            let mut sum = 0.0_f64;
            for (axis, d) in axes.iter().zip(d_clamped) {
                sum += axis[j] * d;
            }
            *total = sum;
        }
        let expected = cross3(m_real, b);
        for j in 0..3 {
            assert_eq!(
                result.torque_achieved_b_nm[j].to_bits(),
                expected[j].to_bits(),
                "achieved[{j}] must bit-match cross(A d_clamped, B)",
            );
        }
    }

    #[test]
    fn achieved_torque_is_always_perpendicular_to_the_field() {
        // The component of any requested-equivalent torque PARALLEL to B is
        // magnetically unrealizable: tau = m x B is perpendicular to B.
        let mut allocator = MtqAllocator::new(&skewed_four()).expect("skewed set builds");
        let b = [1.7e-5, -2.3e-5, 0.9e-5];
        let result = allocator
            .allocate(&dipole_output([25.0, -40.0, 10.0]), &feedback(Some(b)))
            .expect("allocation succeeds");
        let tau = result.torque_achieved_b_nm;
        assert!(
            dot3(tau, b).abs() <= 1e-15 * norm3(tau) * norm3(b),
            "dot(achieved, B) = {} must vanish to rounding",
            dot3(tau, b),
        );
        assert!(norm3(tau) > 0.0, "the test torque must be nonzero");
    }

    #[test]
    fn coplanar_axes_rejected_naming_span() {
        let s = 1.0 / 2.0_f64.sqrt();
        let mtqs = vec![
            mtq("mtq-1", [1.0, 0.0, 0.0], 10.0),
            mtq("mtq-2", [0.0, 1.0, 0.0], 10.0),
            mtq("mtq-3", [s, s, 0.0], 10.0),
        ];
        let err = MtqAllocator::new(&mtqs).expect_err("coplanar axes must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let msg = err.to_string();
        assert!(msg.contains("span"), "message names span: {msg}");
        assert!(msg.contains("singular"), "message names singular: {msg}");
    }

    #[test]
    fn fewer_than_three_devices_rejected() {
        let mtqs = vec![
            mtq("mtq-1", [1.0, 0.0, 0.0], 10.0),
            mtq("mtq-2", [0.0, 1.0, 0.0], 10.0),
        ];
        let err = MtqAllocator::new(&mtqs).expect_err("2 devices must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("at least 3"));
    }

    #[test]
    fn body_torque_and_both_outputs_rejected_exhaustively() {
        let mut allocator =
            MtqAllocator::new(&orthogonal_triad(10.0)).expect("orthogonal triad builds");
        let torque = ControllerOutput::BodyTorque {
            torque_b_nm: [0.01, 0.0, 0.0],
        };
        assert!(matches!(
            allocator.allocate(&torque, &feedback(None)),
            Err(LeibnizError::Validation(_)),
        ));
        let both = ControllerOutput::Both {
            torque_b_nm: [0.01, 0.0, 0.0],
            dipole_a_m2: [1.0, 0.0, 0.0],
        };
        assert!(matches!(
            allocator.allocate(&both, &feedback(None)),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn non_finite_dipole_rejected() {
        let allocator =
            MtqAllocator::new(&orthogonal_triad(10.0)).expect("orthogonal triad builds");
        let err = allocator
            .allocate_dipole([f64::NAN, 0.0, 0.0], None)
            .expect_err("non-finite dipole must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
    }
}
