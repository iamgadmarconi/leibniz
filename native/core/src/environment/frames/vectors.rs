//! Frame basis vectors (XYZ axes) and satellite LVLH frame.
//!
//! All math is computed in Rust. Returns unit vectors expressed in the
//! J2000 inertial frame.

use std::collections::HashMap;

use crate::{
    environment::frames::{
        Frame, FrameContext, FrameParamValue, FrameRequest,
        orientation::axes_rotation_to_j2000_batch, resolve_body_positions,
    },
    math::numerics::math::{cross3, norm3, position, scale3, transpose3, velocity},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// 3x3 matrix of unit vectors: rows are x, y, z axes in inertial frame.
pub type Basis3 = [[f64; 3]; 3];

/// Result of frame vectors computation.
#[derive(Clone, Debug)]
pub struct FrameVectorsResult {
    /// Frame type identifier.
    pub frame_type: String,
    /// XYZ basis at each time sample. `basis[i]` = [x_axis, y_axis, z_axis].
    pub basis: Vec<Basis3>,
}

/// LVLH (Local Vertical Local Horizontal) basis at satellite.
#[derive(Clone, Debug)]
pub struct LvlhResult {
    /// R, S, W basis at each trajectory point. `basis[i]` = [r_axis, s_axis, w_axis].
    pub basis: Vec<Basis3>,
}

// ---------------------------------------------------------------------------
// Frame XYZ basis
// ---------------------------------------------------------------------------

/// Compute XYZ unit vectors for a frame at each time sample.
///
/// Returns basis matrices where `basis[i][axis]` is the axis vector (x=0, y=1, z=2)
/// expressed in J2000 inertial coordinates.
pub(crate) fn frame_xyz_basis(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameVectorsResult> {
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let n_points = frame_ctx
        .body_ephemeris
        .bodies()
        .first()
        .map(|b| b.positions.len())
        .unwrap_or(0);

    if n_points == 0 {
        return Ok(FrameVectorsResult {
            frame_type: frame_type.to_string(),
            basis: vec![],
        });
    }

    let sample_times = frame_ctx.trajectory.sample_times.map_or_else(
        || (0..n_points).map(|i| i as f64).collect::<Vec<_>>(),
        |t| t.to_vec(),
    );
    if sample_times.len() != n_points {
        return Err(LeibnizError::ValueError(format!(
            "sample_times length {} does not match ephemeris length {}",
            sample_times.len(),
            n_points
        )));
    }

    // Build per-epoch spacecraft states for LocalOrbital frames (None otherwise).
    let sc_states = local_orbital_states(&frame, frame_ctx, reference_body, &sample_times)?;
    let sc_refs: Option<Vec<&[f64; 6]>> = sc_states.as_ref().map(|v| v.iter().collect());

    // Delegate all rotation computation to the orientation module.
    // axes_rotation_to_j2000_batch returns R where R * v_axes = v_j2000,
    // i.e. columns of R are the axes basis vectors in J2000.
    // Transposing gives rows = axes basis vectors in J2000, matching Basis3.
    let rotations =
        axes_rotation_to_j2000_batch(&frame.axes, &sample_times, ctx, sc_refs.as_deref())?;

    let basis: Vec<Basis3> = rotations.into_iter().map(transpose3).collect();

    Ok(FrameVectorsResult {
        frame_type: frame_type.to_string(),
        basis,
    })
}

pub fn frame_xyz_basis_from_context(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    sample_times: &[f64],
) -> LeibnizResult<FrameVectorsResult> {
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let request = FrameRequest::from_frame(&frame, sample_times, None, None, None, None, ctx)?;
    let frame_ctx = request.context();
    frame_xyz_basis(ctx, frame_type, reference_body, frame_params, &frame_ctx)
}

/// Compute spacecraft states relative to the reference body for LocalOrbital frames.
///
/// Returns `None` for non-LocalOrbital frames.  For LocalOrbital, interpolates
/// the frame-defining trajectory at each sample time and subtracts the reference
/// body position and velocity.
fn local_orbital_states(
    frame: &Frame,
    ctx: &FrameContext<'_>,
    reference_body: &str,
    sample_times: &[f64],
) -> LeibnizResult<Option<Vec<[f64; 6]>>> {
    if !frame.is_local_orbital() {
        return Ok(None);
    }

    let states = match ctx.frame_defining_states() {
        Some(s) => s,
        None => {
            // No trajectory data: return zero states (orientation module will
            // produce identity-like basis from zero r,v).
            return Ok(Some(vec![[0.0; 6]; sample_times.len()]));
        }
    };

    let ref_positions =
        resolve_body_positions(ctx.body_ephemeris, reference_body).ok_or_else(|| {
            LeibnizError::ValueError(format!(
                "reference body '{reference_body}' not in ephemeris",
            ))
        })?;
    let ref_vel =
        crate::environment::frames::finite_difference_velocity(ref_positions, sample_times);

    let traj_times = ctx
        .frame_defining_times()
        .map_or_else(|| sample_times.to_vec(), |t| t.to_vec());

    let brackets =
        crate::math::numerics::interpolation::precompute_brackets(&traj_times, sample_times);
    let n_traj = states.len();

    let mut result = Vec::with_capacity(sample_times.len());
    for (i, &(lo, f)) in brackets.iter().enumerate() {
        let hi = (lo + 1).min(n_traj.saturating_sub(1));
        let pos_lo = position(&states[lo]);
        let pos_hi = position(&states[hi]);
        let traj_pos = crate::math::numerics::interpolation::lerp_vec3(&pos_lo, &pos_hi, f);

        let has_vel = states[lo].len() >= 6 && states[hi].len() >= 6;
        let traj_vel = if has_vel {
            let vel_lo = velocity(&states[lo]);
            let vel_hi = velocity(&states[hi]);
            crate::math::numerics::interpolation::lerp_vec3(&vel_lo, &vel_hi, f)
        } else {
            [0.0, 0.0, 0.0]
        };

        let rel_pos = crate::math::numerics::math::sub3(traj_pos, ref_positions[i]);
        let rel_vel = crate::math::numerics::math::sub3(traj_vel, ref_vel[i]);
        result.push([
            rel_pos[0], rel_pos[1], rel_pos[2], rel_vel[0], rel_vel[1], rel_vel[2],
        ]);
    }

    Ok(Some(result))
}

// ---------------------------------------------------------------------------
// LVLH (Local Vertical Local Horizontal)
// ---------------------------------------------------------------------------

/// Compute LVLH (RSW) basis at satellite from position and velocity.
///
/// - R (radial): along position vector
/// - W (cross-track): along angular momentum (r x v)
/// - S (along-track): W x R
///
/// All vectors in ECLIPJ2000. Degenerate states (r=0 or r||v) yield identity.
/// If `ref_positions`/`ref_velocities` are provided, r and v are made relative first.
pub fn lvlh_basis(
    trajectory_states: &[Vec<f64>],
    trajectory_times: Option<&[f64]>,
    ref_positions: Option<&[[f64; 3]]>,
    ref_velocities: Option<&[[f64; 3]]>,
    sample_times: Option<&[f64]>,
) -> LeibnizResult<LvlhResult> {
    let n = trajectory_states.len();
    if n == 0 {
        return Ok(LvlhResult { basis: vec![] });
    }

    let traj_times = trajectory_times.unwrap_or(&[]);
    let sample_times = sample_times.unwrap_or(&[]);

    let mut basis = Vec::with_capacity(n);
    for (i, state) in trajectory_states.iter().enumerate() {
        if state.len() < 6 {
            basis.push(identity_basis());
            continue;
        }

        let mut r = position(state);
        let mut v = velocity(state);

        if let (Some(ref_pos), Some(ref_vel)) = (ref_positions, ref_velocities) {
            let et = traj_times.get(i).copied().unwrap_or(i as f64);
            let rp = crate::environment::frames::interp_vector_at(ref_pos, sample_times, et);
            let rv = crate::environment::frames::interp_vector_at(ref_vel, sample_times, et);
            r = [r[0] - rp[0], r[1] - rp[1], r[2] - rp[2]];
            v = [v[0] - rv[0], v[1] - rv[1], v[2] - rv[2]];
        }

        let b = lvlh_basis_single(r, v)?;
        basis.push(b);
    }

    Ok(LvlhResult { basis })
}

fn lvlh_basis_single(r: [f64; 3], v: [f64; 3]) -> LeibnizResult<Basis3> {
    let r_mag = norm3(r);
    if r_mag < 1e-15 || !r_mag.is_finite() {
        return Ok(identity_basis());
    }
    let r_hat = scale3(r, 1.0 / r_mag);

    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1e-15 || !h_mag.is_finite() {
        return Ok([r_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }
    let w_hat = scale3(h, 1.0 / h_mag);

    let s_hat = cross3(w_hat, r_hat);
    let s_mag = norm3(s_hat);
    let s_hat = if s_mag < 1e-15 || !s_mag.is_finite() {
        [0.0, 1.0, 0.0]
    } else {
        scale3(s_hat, 1.0 / s_mag)
    };

    Ok([r_hat, s_hat, w_hat])
}

fn identity_basis() -> Basis3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

// ---------------------------------------------------------------------------
// Convenience: compute both frame XYZ and LVLH in one call
// ---------------------------------------------------------------------------

/// Combined request for frame vectors.
#[derive(Clone, Debug)]
pub(crate) struct FrameVectorsRequest {
    pub body_ephemeris: crate::environment::frames::FrameBundle,
    pub trajectory_states: Option<Vec<Vec<f64>>>,
    pub sample_times: Option<Vec<f64>>,
    pub trajectory_times: Option<Vec<f64>>,
}

/// Combined result with frame XYZ and LVLH.
#[derive(Clone, Debug)]
pub struct FrameVectorsBundle {
    pub frame_xyz: FrameVectorsResult,
    pub lvlh: Option<LvlhResult>,
}

impl FrameVectorsRequest {
    /// Compute frame XYZ basis and optionally LVLH.
    pub(crate) fn compute(
        self,
        ctx: &Context<'_>,
        frame_type: &str,
        reference_body: &str,
        frame_params: &HashMap<String, FrameParamValue>,
    ) -> LeibnizResult<FrameVectorsBundle> {
        let frame_ctx = crate::environment::frames::FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: self.trajectory_states.as_deref(),
                sample_times: self.sample_times.as_deref(),
                trajectory_times: self.trajectory_times.as_deref(),
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let frame_xyz = frame_xyz_basis(ctx, frame_type, reference_body, frame_params, &frame_ctx)?;

        let lvlh = if let Some(ref states) = self.trajectory_states {
            let ref_pos = resolve_body_positions(&self.body_ephemeris, reference_body);
            let ref_vel = ref_pos.and_then(|positions| {
                let times = self.sample_times.as_deref()?;
                if times.len() != positions.len() {
                    return None;
                }
                Some(crate::environment::frames::finite_difference_velocity(
                    positions, times,
                ))
            });
            Some(lvlh_basis(
                states,
                self.trajectory_times.as_deref(),
                ref_pos,
                ref_vel.as_deref(),
                self.sample_times.as_deref(),
            )?)
        } else {
            None
        };

        Ok(FrameVectorsBundle { frame_xyz, lvlh })
    }
}

pub fn compute_frame_vectors_from_context(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    sample_times: &[f64],
    trajectory_states: Option<Vec<Vec<f64>>>,
    trajectory_times: Option<Vec<f64>>,
) -> LeibnizResult<FrameVectorsBundle> {
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let request = FrameRequest::from_frame(
        &frame,
        sample_times,
        trajectory_states,
        trajectory_times,
        None,
        None,
        ctx,
    )?;
    let frame_ctx = request.context();
    let frame_xyz = frame_xyz_basis(ctx, frame_type, reference_body, frame_params, &frame_ctx)?;

    let lvlh = if let Some(states) = frame_ctx.trajectory.trajectory_states {
        let ref_pos = resolve_body_positions(frame_ctx.body_ephemeris, reference_body);
        let ref_vel = ref_pos.and_then(|positions| {
            let times = frame_ctx.trajectory.sample_times?;
            if times.len() != positions.len() {
                return None;
            }
            Some(crate::environment::frames::finite_difference_velocity(
                positions, times,
            ))
        });
        Some(lvlh_basis(
            states,
            frame_ctx.trajectory.trajectory_times,
            ref_pos,
            ref_vel.as_deref(),
            frame_ctx.trajectory.sample_times,
        )?)
    } else {
        None
    };

    Ok(FrameVectorsBundle { frame_xyz, lvlh })
}
