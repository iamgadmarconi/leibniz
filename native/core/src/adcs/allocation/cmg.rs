//! Singularity-robust (SR-inverse) CMG steering allocator (M6): map a
//! commanded body torque onto gimbal-rate commands.
//!
//! FROZEN SIGN CONTRACT (cross-reference the CMG truth runtime,
//! `dynamics/attitude/actuators/cmg.rs`): the platform torque of the CMG
//! cluster is `tau = -A deltadot`, where `A` is the dimensional 3xM Jacobian
//! whose column `j` is `h_rj * t_j(delta_j)` (N*m*s — units of torque per
//! unit gimbal rate). Realizing a commanded platform torque therefore
//! solves `A deltadot = -tau`:
//!
//! `deltadot = -A^T (A A^T + lambda I)^{-1} tau`
//!
//! with `lambda = lambda0 * exp(-m / singularity_measure_scale)` (units
//! N^2 m^2 s^2, the units of the `A A^T` entries) and the DIMENSIONLESS
//! singularity measure `m = sqrt(det(Ahat Ahat^T))` built from the UNIT
//! transverse directions `t_j(delta_j)` (matching the wheel allocator's
//! unit-axis gramian convention in `adcs/allocation/mod.rs`).
//!
//! Rate realization mirrors the truth runtime exactly: per-CMG symmetric
//! clamp to `+/- max_gimbal_rate_rad_s` and rates INTO a configured stop
//! zeroed at-or-beyond the stop (shared
//! `CmgRuntime::realized_gimbal_rate`). `torque_achieved_b_nm = -A
//! deltadot_clamped` is recomputed AFTER clamping.
//!
//! SI units: torque N*m, rotor momentum N*m*s, gimbal rate rad/s. The
//! steering law damping is `lambda0` in (N*m)^2*s^2. Frozen allocator id:
//! `cmg_sr_steering`.

use super::{AllocationFeedback, AllocationResult, TorqueAllocator};
use crate::{
    adcs::control::ControllerOutput,
    dynamics::attitude::{actuators::cmg::CmgRuntime, commands::ActuatorCommands},
    math::numerics::math::{is_finite_vec3, scale3},
    mission::attitude::CmgSpec,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_positive_finite,
    },
};

/// Regularized-gramian determinant guard for the SR-inverse solve.
///
/// `A A^T + lambda I` is symmetric positive definite whenever `lambda > 0`
/// (and positive semidefinite gramian otherwise), so like `invert3` in
/// `dynamics/attitude/rigid_body.rs` this is a defensive guard with an
/// explicit NaN arm rather than a reachable path in healthy configurations.
const CMG_GRAMIAN_MIN_ABS_DET: f64 = 1.0e-30;

/// Singularity-robust (SR-inverse) CMG steering configuration
/// (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct CmgSteeringConfig {
    /// SR-inverse damping at full singularity, (N*m)^2*s^2; at least 0
    /// (0 degenerates to the plain pseudoinverse).
    pub lambda0_n2m2s2: f64,
    /// Scale of the singularity measure in the damping schedule
    /// (dimensionless, strictly positive).
    pub singularity_measure_scale: f64,
}

impl CmgSteeringConfig {
    /// Structural validation: `lambda0_n2m2s2` finite and at least 0;
    /// `singularity_measure_scale` strictly positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.lambda0_n2m2s2.is_finite() || self.lambda0_n2m2s2 < 0.0 {
            return Err(LeibnizError::validation(format!(
                "cmg steering config: lambda0_n2m2s2 must be finite and >= 0, \
                 got {}",
                self.lambda0_n2m2s2,
            )));
        }
        require_positive_finite(
            self.singularity_measure_scale,
            "cmg steering config singularity_measure_scale",
        )?;
        Ok(())
    }
}

/// SR-inverse CMG steering allocator mapping a commanded body torque onto
/// gimbal-rate commands (algorithm in the module docs; frozen sign contract
/// with the truth runtime).
pub struct CmgSteeringAllocator {
    /// Per-CMG runtime kinematics + rate/stop realization (single home:
    /// `dynamics/attitude/actuators/cmg.rs`, shared with the truth side).
    cmgs: Vec<CmgRuntime>,
    config: CmgSteeringConfig,
}

impl CmgSteeringAllocator {
    /// New CMG steering allocator over the declared CMG set with a
    /// validated configuration. Three-axis CMG control needs at least 3
    /// CMGs.
    pub fn new(cmgs: &[CmgSpec], config: CmgSteeringConfig) -> LeibnizResult<Self> {
        if cmgs.len() < 3 {
            return Err(LeibnizError::validation(format!(
                "cmg steering allocator: three-axis CMG control needs at \
                 least 3 CMGs (got {})",
                cmgs.len()
            )));
        }
        for cmg in cmgs {
            cmg.validate()?;
        }
        config.validate()?;
        Ok(Self {
            cmgs: cmgs.iter().map(CmgRuntime::from_spec).collect(),
            config,
        })
    }
}

/// 3x3 determinant (cofactor expansion along the first row).
fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

impl TorqueAllocator for CmgSteeringAllocator {
    fn allocator_id(&self) -> &'static str {
        "cmg_sr_steering"
    }

    /// One SR-inverse steering tick (module docs): dimensional Jacobian
    /// column `a_j = h_rj t_j(delta_j)`, dimensionless singularity measure
    /// `m = sqrt(det(Ahat Ahat^T))` from the unit columns, damping `lambda
    /// = lambda0 exp(-m / scale)`, solve `deltadot = -A^T (A A^T + lambda
    /// I)^{-1} tau`, then clamp/stop per CMG (truth-runtime rule) and
    /// recompute `torque_achieved_b_nm = -A deltadot_clamped` AFTER
    /// clamping.
    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        // Deliberately no wildcard arm: a new ControllerOutput variant must
        // decide its allocation story at compile time.
        let tau = match output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                return Err(LeibnizError::validation(
                    "cmg steering allocator: dipole outputs route to the MTQ \
                     allocator; command BodyTorque instead",
                ));
            }
        };
        if !is_finite_vec3(tau) {
            return Err(LeibnizError::validation(format!(
                "cmg steering allocator: commanded body torque must be \
                 finite (got [{}, {}, {}] N*m)",
                tau[0], tau[1], tau[2]
            )));
        }
        let n = self.cmgs.len();
        let angles = feedback.gimbal_angles_rad;
        if angles.len() != n {
            return Err(LeibnizError::validation(format!(
                "cmg steering allocator: gimbal_angles_rad length {} does \
                 not match the CMG count {n}",
                angles.len()
            )));
        }

        // Dimensional Jacobian columns a_j = h_rj t_j(delta_j) (N*m*s) and
        // the two gramians: dimensionless Ghat = Ahat Ahat^T from the UNIT
        // transverse directions (singularity measure) and dimensional
        // G = A A^T (steering solve).
        let mut columns = Vec::with_capacity(n);
        let mut ghat = [[0.0_f64; 3]; 3];
        let mut g = [[0.0_f64; 3]; 3];
        for (&delta, cmg) in angles.iter().zip(&self.cmgs) {
            let t_unit = cmg.transverse_direction_b(delta);
            let a_col = scale3(t_unit, cmg.rotor_momentum_nms());
            for (r, (ghat_row, g_row)) in ghat.iter_mut().zip(g.iter_mut()).enumerate() {
                for (c, (ghat_entry, g_entry)) in
                    ghat_row.iter_mut().zip(g_row.iter_mut()).enumerate()
                {
                    *ghat_entry += t_unit[r] * t_unit[c];
                    *g_entry += a_col[r] * a_col[c];
                }
            }
            columns.push(a_col);
        }

        // Dimensionless singularity measure m = sqrt(det(Ahat Ahat^T)); the
        // gramian is positive semidefinite, so a tiny negative determinant
        // is pure rounding and clamps to zero instead of poisoning sqrt.
        let singularity_measure = det3(&ghat).max(0.0).sqrt();

        // SR damping lambda = lambda0 * exp(-m / scale), (N*m)^2*s^2 — the
        // units of the A A^T entries it regularizes.
        let lambda = self.config.lambda0_n2m2s2
            * (-singularity_measure / self.config.singularity_measure_scale).exp();
        for (r, g_row) in g.iter_mut().enumerate() {
            g_row[r] += lambda;
        }

        // Adjugate 3x3 inverse of the regularized gramian, guard style of
        // `invert3` in rigid_body.rs (explicit NaN arm; SPD makes the guard
        // defensive).
        let c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
        let c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
        let c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
        let det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
        if det.abs() <= CMG_GRAMIAN_MIN_ABS_DET || det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "cmg steering allocator: the regularized gramian A A^T + \
                 lambda I is numerically singular (|det| = {:e} <= \
                 {CMG_GRAMIAN_MIN_ABS_DET:e}); the cluster is singular and \
                 lambda0_n2m2s2 is too small to regularize it",
                det.abs()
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

        // v = (A A^T + lambda I)^{-1} tau, then deltadot_j = -(a_j . v)
        // (frozen sign contract: realizing tau solves A deltadot = -tau).
        let mut v = [0.0_f64; 3];
        for (r, v_r) in v.iter_mut().enumerate() {
            *v_r = g_inv[r][0] * tau[0] + g_inv[r][1] * tau[1] + g_inv[r][2] * tau[2];
        }
        let mut saturated = false;
        let mut rates = Vec::with_capacity(n);
        for ((&delta, cmg), a_col) in angles.iter().zip(&self.cmgs).zip(&columns) {
            let raw = -(a_col[0] * v[0] + a_col[1] * v[1] + a_col[2] * v[2]);
            // Truth-runtime realization rule (shared single home): symmetric
            // rate clamp plus at-or-beyond stop zeroing.
            let realized = cmg.realized_gimbal_rate(raw, delta);
            if realized != raw {
                saturated = true;
            }
            rates.push(realized);
        }

        // Achieved platform torque -A deltadot_clamped, recomputed AFTER
        // clamping (equals the request only up to the SR bias and rounding
        // when no clamp engaged and lambda is negligible).
        let mut torque_achieved_b_nm = [0.0_f64; 3];
        for (a_col, &rate) in columns.iter().zip(&rates) {
            for (r, achieved) in torque_achieved_b_nm.iter_mut().enumerate() {
                *achieved -= a_col[r] * rate;
            }
        }

        Ok(AllocationResult {
            commands: ActuatorCommands {
                cmg_gimbal_rates_rad_s: rates,
                ..ActuatorCommands::default()
            },
            torque_achieved_b_nm,
            saturated,
            singularity_measure,
        })
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{DMatrix, DVector};

    use super::*;
    use crate::math::numerics::math::{norm3, sub3};

    /// Commanded torque shared by the oracle and singularity tests (N*m).
    const TAU: [f64; 3] = [0.01, -0.02, 0.015];

    /// Four-CMG pyramid: gimbal axes tilted 54.73 deg off +z at azimuths
    /// 0/90/180/270 deg, tangential wheel axes (unit + orthogonal by
    /// construction), rotor momenta 5 N*m*s, rate limit 2 rad/s, no stops.
    fn pyramid(gimbal_limits_rad: Option<(f64, f64)>) -> Vec<CmgSpec> {
        let beta = 54.73_f64.to_radians();
        (0..4)
            .map(|j| {
                let psi = std::f64::consts::FRAC_PI_2 * j as f64;
                CmgSpec::new(
                    format!("cmg-{j}"),
                    [beta.sin() * psi.cos(), beta.sin() * psi.sin(), beta.cos()],
                    [-psi.sin(), psi.cos(), 0.0],
                    5.0,
                    2.0,
                    gimbal_limits_rad,
                )
                .expect("cmg spec builds")
            })
            .collect()
    }

    fn config(lambda0: f64) -> CmgSteeringConfig {
        CmgSteeringConfig {
            lambda0_n2m2s2: lambda0,
            singularity_measure_scale: 1.0,
        }
    }

    fn body_torque(tau: [f64; 3]) -> ControllerOutput {
        ControllerOutput::BodyTorque { torque_b_nm: tau }
    }

    fn feedback(gimbal_angles_rad: &[f64]) -> AllocationFeedback<'_> {
        AllocationFeedback {
            wheel_momenta_nms: &[],
            gimbal_angles_rad,
            b_field_b_t: None,
            rcs_torque_request_b_nm: None,
            dt_s: 1.0,
        }
    }

    /// Dimensional Jacobian columns a_j = h_rj t_j(delta) for the oracle.
    fn oracle_columns(specs: &[CmgSpec], angles: &[f64]) -> Vec<[f64; 3]> {
        specs
            .iter()
            .zip(angles)
            .map(|(spec, &delta)| {
                let runtime = CmgRuntime::from_spec(spec);
                scale3(
                    runtime.transverse_direction_b(delta),
                    spec.rotor_momentum_nms(),
                )
            })
            .collect()
    }

    /// (g) SR steering vs the nalgebra pseudoinverse oracle at lambda0 = 0:
    /// deltadot must match -pinv(A) tau within 1e-12, the achieved torque
    /// must equal the command within 1e-12, and the singularity measure
    /// must match nalgebra's sqrt(det) of the unit-column gramian within
    /// 1e-13.
    #[test]
    fn sr_steering_matches_nalgebra_pinv_oracle_at_zero_lambda() {
        let specs = pyramid(None);
        let mut allocator = CmgSteeringAllocator::new(&specs, config(0.0)).expect("pyramid builds");
        assert_eq!(allocator.allocator_id(), "cmg_sr_steering");

        let angles = [0.0; 4];
        let result = allocator
            .allocate(&body_torque(TAU), &feedback(&angles))
            .expect("allocation succeeds");

        // nalgebra oracle: A from the same dimensional columns.
        let columns = oracle_columns(&specs, &angles);
        let mut flat = Vec::with_capacity(12);
        for r in 0..3 {
            for col in &columns {
                flat.push(col[r]);
            }
        }
        let a = DMatrix::from_row_slice(3, 4, &flat);
        let pinv = a.pseudo_inverse(1e-12).expect("pinv exists");
        let deltadot_oracle = -(&pinv * DVector::from_column_slice(&TAU));

        let rates = &result.commands.cmg_gimbal_rates_rad_s;
        assert_eq!(rates.len(), 4);
        for j in 0..4 {
            assert!(
                (rates[j] - deltadot_oracle[j]).abs() <= 1e-12,
                "deltadot[{j}] = {} must match the pinv oracle {} within 1e-12",
                rates[j],
                deltadot_oracle[j]
            );
        }
        for (r, &tau_r) in TAU.iter().enumerate() {
            assert!(
                (result.torque_achieved_b_nm[r] - tau_r).abs() <= 1e-12,
                "achieved[{r}] = {} must equal tau[{r}] = {tau_r} within 1e-12",
                result.torque_achieved_b_nm[r]
            );
        }
        assert!(!result.saturated, "no clamp may engage for this small tau");

        // Unit-column gramian measure vs nalgebra sqrt(det).
        let mut flat_unit = Vec::with_capacity(12);
        for r in 0..3 {
            for (spec, &delta) in specs.iter().zip(&angles) {
                flat_unit.push(CmgRuntime::from_spec(spec).transverse_direction_b(delta)[r]);
            }
        }
        let ahat = DMatrix::from_row_slice(3, 4, &flat_unit);
        let m_oracle = (&ahat * ahat.transpose()).determinant().sqrt();
        assert!(
            (result.singularity_measure - m_oracle).abs() <= 1e-13,
            "singularity measure {} must match the nalgebra oracle {m_oracle} \
             within 1e-13",
            result.singularity_measure
        );

        // Empty non-CMG channels (frozen shared command struct).
        assert!(result.commands.wheel_torques_nm.is_empty());
        assert!(result.commands.mtq_dipoles_a_m2.is_empty());
        assert!(result.commands.rcs_throttles.is_empty());
    }

    /// (h) MILESTONE KEY TEST — singularity measure behavior: drive the
    /// pyramid along a fixed sequence of equal gimbal angles approaching
    /// the coplanar configuration at 90 deg (all t_j in the xy-plane). The
    /// reported measure must decrease monotonically to below 0.05; with
    /// lambda0 = 1e-4 the commanded rates stay finite and within the rate
    /// limit at every step (no NaN/inf anywhere), and the
    /// achieved-vs-commanded torque error grows smoothly (each step at most
    /// 10x the previous).
    #[test]
    fn singularity_measure_decreases_and_sr_damping_keeps_rates_finite() {
        let specs = pyramid(None);
        let max_rate = specs[0].max_gimbal_rate_rad_s();
        let mut allocator =
            CmgSteeringAllocator::new(&specs, config(1.0e-4)).expect("pyramid builds");

        // Fixed geometric approach to the 90-deg singular set:
        // delta_k = 90 deg - 40 deg * 0.8^k, k = 0..=20 (final gap 0.46
        // deg). Beyond 45 deg the pyramid measure is strictly decreasing
        // in delta, so the sequence is monotone by construction.
        let mut previous_measure = f64::INFINITY;
        let mut previous_error = 0.0_f64;
        let mut first_error = 0.0_f64;
        let mut last = (0.0_f64, 0.0_f64); // (measure, error)
        for k in 0..=20 {
            let delta = (90.0 - 40.0 * 0.8_f64.powi(k)).to_radians();
            let angles = [delta; 4];
            let result = allocator
                .allocate(&body_torque(TAU), &feedback(&angles))
                .expect("allocation succeeds");

            // Measure decreases monotonically along the sequence.
            let measure = result.singularity_measure;
            assert!(
                measure.is_finite() && measure < previous_measure,
                "step {k}: measure {measure} must decrease monotonically \
                 (previous {previous_measure})"
            );
            previous_measure = measure;

            // Rates finite and within the rate limit at every step.
            for (j, &rate) in result.commands.cmg_gimbal_rates_rad_s.iter().enumerate() {
                assert!(
                    rate.is_finite() && rate.abs() <= max_rate,
                    "step {k}: rate[{j}] = {rate} must be finite and within \
                     +/- {max_rate} rad/s"
                );
            }
            assert!(
                is_finite_vec3(result.torque_achieved_b_nm),
                "step {k}: achieved torque must be finite"
            );

            // Torque error grows smoothly: at most 10x the previous step.
            let error = norm3(sub3(result.torque_achieved_b_nm, TAU));
            assert!(error.is_finite(), "step {k}: error must be finite");
            if k == 0 {
                first_error = error;
                assert!(
                    error > 0.0,
                    "the SR bias must be nonzero even far from the singularity"
                );
            } else {
                assert!(
                    error <= 10.0 * previous_error,
                    "step {k}: error {error:e} must be at most 10x the \
                     previous {previous_error:e}"
                );
            }
            previous_error = error;
            last = (measure, error);
        }

        let (final_measure, final_error) = last;
        assert!(
            final_measure < 0.05,
            "the final measure {final_measure} must drop below 0.05"
        );
        assert!(
            final_error > first_error,
            "the torque error must grow toward the singularity \
             (first {first_error:e}, final {final_error:e})"
        );
    }

    /// Rate clamp and stop semantics through the allocator: an oversized
    /// torque request clamps every rate to the limit; at a stop, rates INTO
    /// the stop are zeroed while motion away passes (truth-runtime rule).
    #[test]
    fn clamp_and_stop_rules_match_the_truth_runtime() {
        // Huge request: all rates clamp to +/- max rate and saturated is
        // reported; achieved is recomputed from the clamped rates.
        let specs = pyramid(None);
        let mut allocator = CmgSteeringAllocator::new(&specs, config(0.0)).expect("pyramid builds");
        let angles = [0.0; 4];
        let result = allocator
            .allocate(&body_torque([1.0e3, 0.0, 0.0]), &feedback(&angles))
            .expect("allocation succeeds");
        assert!(result.saturated, "an oversized request must saturate");
        let max_rate = specs[0].max_gimbal_rate_rad_s();
        assert!(
            result
                .commands
                .cmg_gimbal_rates_rad_s
                .iter()
                .any(|&rate| rate.abs() == max_rate),
            "at least one rate must clamp exactly to the limit"
        );
        // Achieved torque bit-matches the hand recomputation -A u_clamped
        // with the same accumulation order.
        let columns = oracle_columns(&specs, &angles);
        let mut expected = [0.0_f64; 3];
        for (col, &rate) in columns.iter().zip(&result.commands.cmg_gimbal_rates_rad_s) {
            for (r, entry) in expected.iter_mut().enumerate() {
                *entry -= col[r] * rate;
            }
        }
        for (r, expected_r) in expected.iter().enumerate() {
            assert_eq!(
                result.torque_achieved_b_nm[r].to_bits(),
                expected_r.to_bits(),
                "achieved[{r}] must bit-match the post-clamp recomputation"
            );
        }

        // Stops: all gimbals at the max stop — rates INTO the stop zeroed,
        // rates away preserved. The unclamped solve for +x torque at zero
        // angles yields mixed-sign rates, so both arms are exercised.
        let stop = 0.4;
        let limited = pyramid(Some((-stop, stop)));
        let mut allocator =
            CmgSteeringAllocator::new(&limited, config(0.0)).expect("pyramid builds");
        let mut free =
            CmgSteeringAllocator::new(&pyramid(None), config(0.0)).expect("stop-free twin builds");
        let at_stop = [stop; 4];
        let result = allocator
            .allocate(&body_torque(TAU), &feedback(&at_stop))
            .expect("allocation succeeds");
        let unlimited = free
            .allocate(&body_torque(TAU), &feedback(&at_stop))
            .expect("allocation succeeds");
        let mut zeroed = 0;
        for (j, (&with_stop, &without_stop)) in result
            .commands
            .cmg_gimbal_rates_rad_s
            .iter()
            .zip(&unlimited.commands.cmg_gimbal_rates_rad_s)
            .enumerate()
        {
            if without_stop > 0.0 {
                assert_eq!(with_stop, 0.0, "rate[{j}] INTO the max stop must zero");
                zeroed += 1;
            } else {
                assert_eq!(
                    with_stop, without_stop,
                    "rate[{j}] away from the stop must pass unchanged"
                );
            }
        }
        assert!(zeroed > 0, "the fixture must exercise the stop-zero arm");
        assert!(result.saturated, "a stop engagement must report saturated");
    }

    /// Construction and allocation rejections: fewer than 3 CMGs, dipole /
    /// both outputs (exhaustive match), gimbal feedback length mismatch,
    /// non-finite torque, and config validation.
    #[test]
    fn rejections_cover_shape_output_and_config() {
        let specs = pyramid(None);

        // Fewer than 3 CMGs.
        let err = CmgSteeringAllocator::new(&specs[..2], config(0.0))
            .err()
            .expect("2 CMGs must be rejected");
        assert!(
            matches!(&err, LeibnizError::Validation(_)) && err.to_string().contains("at least 3"),
            "unexpected error: {err}"
        );

        let mut allocator = CmgSteeringAllocator::new(&specs, config(0.0)).expect("pyramid builds");

        // Dipole and Both route to the MTQ allocator.
        for output in [
            ControllerOutput::Dipole {
                dipole_a_m2: [1.0, 0.0, 0.0],
            },
            ControllerOutput::Both {
                torque_b_nm: [0.01, 0.0, 0.0],
                dipole_a_m2: [1.0, 0.0, 0.0],
            },
        ] {
            let err = allocator
                .allocate(&output, &feedback(&[0.0; 4]))
                .expect_err("dipole-carrying outputs must be rejected");
            assert!(
                err.to_string().contains("MTQ allocator"),
                "the rejection must route dipoles to the MTQ allocator: {err}"
            );
        }

        // Gimbal feedback length mismatch names both lengths.
        let err = allocator
            .allocate(&body_torque(TAU), &feedback(&[0.0; 3]))
            .expect_err("3-entry gimbal feedback must be rejected");
        assert!(
            err.to_string().contains("length 3") && err.to_string().contains("CMG count 4"),
            "unexpected error: {err}"
        );

        // Non-finite torque.
        let err = allocator
            .allocate(&body_torque([f64::NAN, 0.0, 0.0]), &feedback(&[0.0; 4]))
            .expect_err("non-finite torque must be rejected");
        assert!(
            err.to_string().contains("finite"),
            "unexpected error: {err}"
        );

        // Config validation: negative / non-finite lambda0, non-positive
        // scale.
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            assert!(
                CmgSteeringConfig {
                    lambda0_n2m2s2: bad,
                    singularity_measure_scale: 1.0,
                }
                .validate()
                .is_err(),
                "lambda0 {bad} must be rejected"
            );
        }
        for bad in [0.0, -1.0, f64::NAN] {
            assert!(
                CmgSteeringConfig {
                    lambda0_n2m2s2: 0.0,
                    singularity_measure_scale: bad,
                }
                .validate()
                .is_err(),
                "scale {bad} must be rejected"
            );
        }
    }
}
