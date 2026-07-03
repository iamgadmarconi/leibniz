//! RPO attitude guidance modes (M9): target-pointing and port-alignment
//! implementations of the ADCS [`AttitudeGuidance`] seam (owned by the
//! rpo-attitude-modes package; shapes frozen by the M9 scaffold).
//!
//! These modes live INSIDE the adcs guidance layer (not in
//! `dynamics/rpo`) because [`super::GuidanceModeConfig`] carries their
//! config variants and [`super::GuidanceModeRegistry`] constructs them:
//! the dependency direction is rpo -> adcs, never the reverse
//! (`dynamics/rpo/attitude_modes.rs` re-exports them for the rpo-facing
//! path). They consume only adcs-layer types — the per-tick RPO target
//! slot ([`RpoGuidanceTarget`]) is an adcs seam that only the RPO
//! simulation service populates.
//!
//! Both modes read that slot from the [`GuidanceContext`];
//! `simulate-adcs` never populates it, so resolving either mode there
//! fails with a validation error.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`; translational km, km/s; rotational SI.

use super::{AttitudeGuidance, AttitudeReference, GuidanceContext, RpoGuidanceTarget};
use crate::{
    math::numerics::{
        math::{
            cross3, dot3, is_finite_vec3, mul_mat3, norm3, normalize3, scale3, sub3,
            transpose_mul_mat3_vec3, transpose3,
        },
        quaternion::{quat_canonicalize, quat_from_dcm, quat_mul, quat_rotate_inv},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum allowed deviation of a configured body axis norm from unity
/// (mirrors `UNIT_TOL` in `target_ephemeris.rs`).
const UNIT_TOL: f64 = 1e-9;

/// Maximum allowed |cos| between a TRIAD primary/secondary axis pair
/// before the pair is rejected as nearly parallel (roll degree of freedom
/// is unresolvable; mirrors the TRIAD guard philosophy in
/// `target_ephemeris.rs`).
const PARALLEL_COS_MAX: f64 = 0.999999;

/// Minimum chaser-to-target range, km, below which the line of sight is
/// degenerate (chaser at target).
const MIN_RANGE_KM: f64 = 1e-9;

/// Minimum |r x v| of the target orbit, km^2/s, below which the orbit
/// normal (secondary inertial reference) is degenerate.
const MIN_ORBIT_NORMAL_KM2_S: f64 = 1e-12;

/// Validation helper: `v` must be finite and unit within [`UNIT_TOL`]
/// (mirrors `require_unit_vec3` in `target_ephemeris.rs`).
fn require_unit_vec3(v: [f64; 3], label: &str) -> LeibnizResult<()> {
    if !is_finite_vec3(v) || (norm3(v) - 1.0).abs() > UNIT_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit vector within {UNIT_TOL:e} (got {v:?}, norm {})",
            norm3(v),
        )));
    }
    Ok(())
}

/// Validation helper: reject a nearly parallel primary/secondary axis pair
/// (|cos| above [`PARALLEL_COS_MAX`]): the TRIAD roll degree of freedom is
/// unresolvable.
fn require_non_parallel(
    primary: [f64; 3],
    secondary: [f64; 3],
    primary_label: &str,
    secondary_label: &str,
) -> LeibnizResult<()> {
    let cos = dot3(primary, secondary).abs();
    if cos > PARALLEL_COS_MAX {
        return Err(LeibnizError::validation(format!(
            "{primary_label} must not be nearly parallel to {secondary_label} \
             (|cos| = {cos} > {PARALLEL_COS_MAX}); the TRIAD roll degree of \
             freedom is unresolvable",
        )));
    }
    Ok(())
}

/// 3x3 matrix with the given COLUMNS.
fn columns_matrix(c1: [f64; 3], c2: [f64; 3], c3: [f64; 3]) -> [[f64; 3]; 3] {
    [
        [c1[0], c2[0], c3[0]],
        [c1[1], c2[1], c3[1]],
        [c1[2], c2[2], c3[2]],
    ]
}

/// FROZEN TRIAD construction: columns `t1 = primary`,
/// `t2 = normalize(cross(primary, secondary))`, `t3 = cross(t1, t2)`.
///
/// `primary` must be unit; `secondary` unit and not parallel to `primary`
/// (callers validate; the normalize guard here fails explicitly on the
/// residual degenerate case rather than silently returning identity).
fn triad_columns(
    primary: [f64; 3],
    secondary: [f64; 3],
    label: &str,
) -> LeibnizResult<[[f64; 3]; 3]> {
    let t2 = normalize3(cross3(primary, secondary)).ok_or_else(|| {
        LeibnizError::validation(format!(
            "{label}: TRIAD primary and secondary directions are parallel or \
             non-finite (cross product is degenerate)",
        ))
    })?;
    let t3 = cross3(primary, t2);
    Ok(columns_matrix(primary, t2, t3))
}

/// Point a chaser body boresight at the target's center of mass;
/// `secondary_b` resolves the roll degree of freedom. Internal
/// representation is owned by the rpo-attitude-modes package.
#[derive(Debug, Clone)]
pub struct TargetPointing {
    /// Chaser body boresight direction (unit).
    boresight_b: [f64; 3],
    /// Chaser body secondary (roll-resolving) direction (unit, not
    /// parallel to the boresight).
    secondary_b: [f64; 3],
}

impl TargetPointing {
    /// New target-pointing mode: `boresight_b` is the chaser body axis
    /// pointed at the target's center of mass, `secondary_b` the body axis
    /// resolving the roll degree of freedom (mapped toward the target
    /// orbit normal).
    ///
    /// Both axes must be finite, unit within 1e-9, and not nearly parallel
    /// (|cos| at most 0.999999).
    pub fn new(boresight_b: [f64; 3], secondary_b: [f64; 3]) -> LeibnizResult<Self> {
        require_unit_vec3(boresight_b, "target_pointing boresight_b")?;
        require_unit_vec3(secondary_b, "target_pointing secondary_b")?;
        require_non_parallel(
            boresight_b,
            secondary_b,
            "target_pointing boresight_b",
            "target_pointing secondary_b",
        )?;
        Ok(Self {
            boresight_b,
            secondary_b,
        })
    }
}

impl AttitudeGuidance for TargetPointing {
    fn mode_id(&self) -> &'static str {
        "target_pointing"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let target = require_target(ctx.target, "target_pointing")?;

        // Line of sight from the chaser to the target, inertial km.
        let d = sub3(target.position_i_km, ctx.orbit_r_i_km);
        let range_km = norm3(d);
        if !range_km.is_finite() || range_km < MIN_RANGE_KM {
            return Err(LeibnizError::validation(format!(
                "target_pointing guidance is degenerate: chaser-to-target range \
                 {range_km} km is below {MIN_RANGE_KM:e} km or non-finite \
                 (chaser at target)",
            )));
        }
        let u_los = scale3(d, 1.0 / range_km);

        // Secondary inertial reference: the target orbit normal.
        let h = cross3(target.position_i_km, target.velocity_i_km_s);
        let h_norm = norm3(h);
        if !h_norm.is_finite() || h_norm < MIN_ORBIT_NORMAL_KM2_S {
            return Err(LeibnizError::validation(format!(
                "target_pointing guidance rejects a degenerate target orbit \
                 normal (|r x v| = {h_norm} km^2/s below \
                 {MIN_ORBIT_NORMAL_KM2_S:e} or non-finite)",
            )));
        }
        let h_hat = scale3(h, 1.0 / h_norm);

        // TRIAD twice: the DCM with columns mapping the body triad onto the
        // inertial triad is C_BI_ref = M_inertial * transpose(M_body).
        let m_inertial = triad_columns(u_los, h_hat, "target_pointing inertial triad")?;
        let m_body = triad_columns(
            self.boresight_b,
            self.secondary_b,
            "target_pointing body triad",
        )?;
        let c_bi_ref = mul_mat3(m_inertial, transpose3(m_body));
        let q_ri = quat_canonicalize(quat_from_dcm(c_bi_ref)?);

        // Named no-conversion point: omega_los_I = (d x dv) / |d|^2 with d
        // in km and dv in km/s has units km^2/s over km^2, which is rad/s
        // exactly (mirrors the LVLH rate comment in adcs/guidance/modes.rs).
        let dv = sub3(target.velocity_i_km_s, ctx.orbit_v_i_km_s);
        let omega_los_i = scale3(cross3(d, dv), 1.0 / (range_km * range_km));
        // Express in the reference (desired body) axes. v1 posture: the
        // roll-reference rate component is approximated by the LOS rate;
        // feedback absorbs the residual (same posture as LvlhHold's
        // circular-orbit assumption).
        let omega_ref_b_rad_s = quat_rotate_inv(q_ri, omega_los_i);

        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Align the chaser docking axis with the target docking port: the chaser
/// boresight anti-parallel to the port boresight, the chaser reference
/// direction resolving roll against the port reference. Internal
/// representation is owned by the rpo-attitude-modes package.
#[derive(Debug, Clone)]
pub struct PortAlignment {
    /// Chaser body docking-axis boresight (unit).
    chaser_boresight_b: [f64; 3],
    /// Chaser body roll-reference direction (unit, not parallel to the
    /// boresight).
    chaser_reference_b: [f64; 3],
}

impl PortAlignment {
    /// New port-alignment mode: `chaser_boresight_b` is the chaser body
    /// docking axis anti-aligned with the target port boresight,
    /// `chaser_reference_b` the body axis resolving the roll degree of
    /// freedom against the target port reference.
    ///
    /// Both axes must be finite, unit within 1e-9, and not nearly parallel
    /// (|cos| at most 0.999999).
    pub fn new(chaser_boresight_b: [f64; 3], chaser_reference_b: [f64; 3]) -> LeibnizResult<Self> {
        require_unit_vec3(chaser_boresight_b, "port_alignment chaser_boresight_b")?;
        require_unit_vec3(chaser_reference_b, "port_alignment chaser_reference_b")?;
        require_non_parallel(
            chaser_boresight_b,
            chaser_reference_b,
            "port_alignment chaser_boresight_b",
            "port_alignment chaser_reference_b",
        )?;
        Ok(Self {
            chaser_boresight_b,
            chaser_reference_b,
        })
    }
}

impl AttitudeGuidance for PortAlignment {
    fn mode_id(&self) -> &'static str {
        "port_alignment"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let target = require_target(ctx.target, "port_alignment")?;
        let port = target.port.ok_or_else(|| {
            LeibnizError::validation(
                "port_alignment guidance requires the RPO guidance target slot \
                 to carry docking-port geometry (target.port is None)",
            )
        })?;

        // Defensive re-validation of the port geometry (DockingPort::validate
        // already enforced this upstream).
        require_unit_vec3(port.boresight_b, "port_alignment target port boresight_b")?;
        require_unit_vec3(port.reference_b, "port_alignment target port reference_b")?;
        require_non_parallel(
            port.boresight_b,
            port.reference_b,
            "port_alignment target port boresight_b",
            "port_alignment target port reference_b",
        )?;

        // Desired rigid alignment, both sides expressed in the TARGET body
        // frame: the chaser port boresight anti-aligns with the target port
        // boresight and the chaser reference aligns with the port reference.
        // A maps chaser-body vectors onto target-body vectors.
        let m_target = triad_columns(
            scale3(port.boresight_b, -1.0),
            port.reference_b,
            "port_alignment target-side triad",
        )?;
        let m_chaser = triad_columns(
            self.chaser_boresight_b,
            self.chaser_reference_b,
            "port_alignment chaser-side triad",
        )?;
        let a = mul_mat3(m_target, transpose3(m_chaser));
        let q_align = quat_from_dcm(a)?;

        // Chaser body-to-inertial that rigidly tracks the target attitude.
        let q_ri = quat_canonicalize(quat_mul(target.q_bi, q_align));

        // omega_ref (chaser body axes) = A^T omega_target (target body
        // axes): exact for a rigid chase of the target attitude.
        let omega_ref_b_rad_s = transpose_mul_mat3_vec3(&a, target.omega_b_rad_s);

        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Require the per-tick RPO guidance target slot: both RPO modes fail
/// explicitly when it is absent (the `simulate-adcs` path never populates
/// it); they never silently return identity.
fn require_target<'a>(
    target: Option<&'a RpoGuidanceTarget>,
    mode_id: &str,
) -> LeibnizResult<&'a RpoGuidanceTarget> {
    target.ok_or_else(|| {
        LeibnizError::validation(format!(
            "{mode_id} guidance requires an RPO guidance target slot \
             (ctx.target is None; only the RPO simulation service populates \
             it — the simulate-adcs path never does)",
        ))
    })
}
