// Uses rsw_basis_from_rv / vnb_basis_from_rv - the same functions backing
// orientation::local_orbital_to_j2000. Batch mode computes bases at sample
// times and interpolates, which is a valid optimization over per-epoch
// orientation module calls.

use super::{
    Basis3, FrameEngine, FrameTransformResult, frame_body,
    interpolation::{lerp_rotation, lerp_state, lerp_vec3, precompute_brackets},
    require_reference_positions, resolve_reference_velocities, resolved_sample_times,
    validate_body_length,
};
use crate::{
    environment::frames::{
        FrameBundle, FrameContext, finite_difference_rotation_rate,
        frame::{Frame, FrameAxes, LocalOrbitalType},
        mul_mat3_vec3,
        orientation::axes_rotation_to_j2000_batch,
        resolve_trajectory_times,
    },
    math::numerics::math::{add3, sub3, transpose3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

pub(super) struct LocalOrbitalEngine;

impl FrameEngine for LocalOrbitalEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        matches!(&frame.axes, FrameAxes::LocalOrbital(_))
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        let FrameAxes::LocalOrbital(lot) = &frame.axes else {
            return Err(LeibnizError::validation(
                "LocalOrbitalEngine received non-LocalOrbital axes",
            ));
        };
        let basis_fn: fn([f64; 3], [f64; 3]) -> [[f64; 3]; 3] = match lot {
            LocalOrbitalType::Lvlh | LocalOrbitalType::Rtn | LocalOrbitalType::Qsw => {
                crate::environment::frames::rsw_basis_from_rv
            }
            LocalOrbitalType::Vnb | LocalOrbitalType::Tnw => {
                crate::environment::frames::vnb_basis_from_rv
            }
        };
        transform_local_orbital(&frame.axes.to_string(), basis_fn, ctx, frame, frame_ctx)
    }

    /// Compute LOF basis at every sample. Fails fast when no spacecraft
    /// trajectory is available — silently substituting zero r,v would
    /// degenerate every sample to the identity basis (the bug this method
    /// exists to prevent).
    fn basis(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<Vec<Basis3>> {
        let frame_name = frame.axes.to_string();
        let sample_times = resolved_sample_times(frame_ctx)?;
        let sc_states =
            relative_spacecraft_states_at_samples(&frame_name, frame, frame_ctx, &sample_times)?;
        let sc_refs: Vec<&[f64; 6]> = sc_states.iter().collect();
        let rotations =
            axes_rotation_to_j2000_batch(&frame.axes, &sample_times, ctx, Some(&sc_refs))?;
        Ok(rotations.into_iter().map(transpose3).collect())
    }
}

/// Compute spacecraft state (relative to the reference body) at each sample
/// time by interpolating the frame-defining trajectory.
///
/// Errors when the frame-defining trajectory is missing — the previous silent
/// zero-fallback produced an identity basis for every sample and was the
/// proximate cause of LVLH frames appearing to ignore orbital motion.
pub(crate) fn relative_spacecraft_states_at_samples(
    frame_name: &str,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
    sample_times: &[f64],
) -> LeibnizResult<Vec<[f64; 6]>> {
    let frame_states = frame_ctx.frame_defining_states().ok_or_else(|| {
        LeibnizError::ValueError(format!(
            "{frame_name} requires trajectory data to define the basis"
        ))
    })?;

    let (reference_body, ref_positions) =
        require_reference_positions(frame_name, frame, frame_ctx)?;
    let ref_vel =
        resolve_reference_velocities(frame_ctx, reference_body, ref_positions, sample_times);

    let frame_times = frame_ctx
        .frame_defining_times()
        .map(|t| t.to_vec())
        .unwrap_or_else(|| sample_times.to_vec());

    let brackets = precompute_brackets(sample_times, &frame_times);
    let flat_states = flatten_state_rows(frame_states, 6);
    let mut out = Vec::with_capacity(sample_times.len());
    for (i, bracket) in brackets.iter().enumerate() {
        let mut traj_state = [0.0; 6];
        lerp_state(bracket, &flat_states, 6, &mut traj_state);
        let traj_pos = [traj_state[0], traj_state[1], traj_state[2]];

        let has_vel = frame_states[bracket.lo].len() >= 6 && frame_states[bracket.hi].len() >= 6;
        let traj_vel = if has_vel {
            [traj_state[3], traj_state[4], traj_state[5]]
        } else {
            [0.0, 0.0, 0.0]
        };

        let rel_pos = sub3(traj_pos, ref_positions[i]);
        let rel_vel = sub3(traj_vel, ref_vel[i]);
        out.push([
            rel_pos[0], rel_pos[1], rel_pos[2], rel_vel[0], rel_vel[1], rel_vel[2],
        ]);
    }

    Ok(out)
}

/// Generic local-orbital frame transform used by VNB, RTN, and similar
/// spacecraft-centered frames that differ only in how their basis vectors are
/// computed from relative position and velocity.
///
/// `frame_name` is used only for error messages.
/// `basis_fn` maps `(rel_pos, rel_vel)` -> 3x3 rotation matrix.
pub(crate) fn transform_local_orbital(
    frame_name: &str,
    basis_fn: fn([f64; 3], [f64; 3]) -> [[f64; 3]; 3],
    _ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let sample_times = frame_ctx.trajectory.sample_times.ok_or_else(|| {
        LeibnizError::ValueError(format!("{frame_name} requires cached sample_times"))
    })?;

    let trajectory_states = frame_ctx.trajectory.trajectory_states.ok_or_else(|| {
        LeibnizError::ValueError(format!("{frame_name} requires trajectory_states"))
    })?;

    let frame_states = frame_ctx.frame_defining_states().ok_or_else(|| {
        LeibnizError::ValueError(format!(
            "{frame_name} requires trajectory data to define the basis"
        ))
    })?;

    let (reference_body, ref_positions) =
        require_reference_positions(frame_name, frame, frame_ctx)?;
    let n_points = ref_positions.len();
    validate_body_length("sample_times", sample_times.len(), n_points)?;

    let ref_vel =
        resolve_reference_velocities(frame_ctx, reference_body, ref_positions, sample_times);

    let n_frame = frame_states.len();
    let frame_times = resolve_trajectory_times(
        n_points,
        n_frame,
        sample_times,
        frame_ctx.frame_defining_times(),
    )
    .map_err(LeibnizError::ValueError)?;

    // Compute basis matrices + frame-defining spacecraft positions at sample times.
    let (sample_bases, sc_positions) = compute_basis_at_sample_times(
        frame_states,
        &frame_times,
        ref_positions,
        &ref_vel,
        sample_times,
        basis_fn,
    );

    // Compute basis rate (dBasis/dt) via finite differences for velocity transform
    // (transport theorem: v_frame = dR/dt * r_rel + R * v_rel).
    let has_velocity_states = frame_states.iter().any(|s| s.len() >= 6);
    let basis_rates = if has_velocity_states {
        Some(finite_difference_rotation_rate(&sample_bases, sample_times))
    } else {
        None
    };

    // Transform body ephemeris: basis * (body_pos - sc_pos)
    let mut transformed_ephem = Vec::with_capacity(frame_ctx.body_ephemeris.len());
    for body in frame_ctx.body_ephemeris.bodies() {
        let positions = body.positions.as_slice();
        validate_body_length(
            &format!("ephemeris body '{}'", body.name),
            positions.len(),
            n_points,
        )?;

        let mut out = vec![[0.0, 0.0, 0.0]; n_points];
        for i in 0..n_points {
            let rel = sub3(positions[i], sc_positions[i]);
            out[i] = mul_mat3_vec3(sample_bases[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    // Transform trajectory states with rotation-rate correction for velocities.
    let n_traj = trajectory_states.len();
    let traj_times = resolve_trajectory_times(
        n_points,
        n_traj,
        sample_times,
        frame_ctx.trajectory.trajectory_times,
    )
    .map_err(LeibnizError::ValueError)?;

    let brackets_frame = precompute_brackets(&traj_times, &frame_times);
    let brackets_sample = precompute_brackets(&traj_times, sample_times);
    let flat_frame_states = flatten_state_rows(frame_states, 6);
    let mut out_states = Vec::with_capacity(n_traj);

    for (i, state) in trajectory_states.iter().enumerate() {
        if state.len() < 3 {
            out_states.push(state.clone());
            continue;
        }

        let sample_bracket = &brackets_sample[i];
        let frame_bracket = &brackets_frame[i];

        // Interpolate frame-defining s/c position to get the origin.
        let mut frame_state = [0.0; 6];
        lerp_state(frame_bracket, &flat_frame_states, 6, &mut frame_state);
        let frame_pos = [frame_state[0], frame_state[1], frame_state[2]];

        // Compute the basis at this trajectory time point.
        let ref_pos_i = lerp_vec3(sample_bracket, ref_positions);
        let ref_vel_i = lerp_vec3(sample_bracket, &ref_vel);
        let frame_has_vel =
            frame_states[frame_bracket.lo].len() >= 6 && frame_states[frame_bracket.hi].len() >= 6;
        let rel_vel_for_basis = if frame_has_vel {
            let frame_vel = [frame_state[3], frame_state[4], frame_state[5]];
            sub3(frame_vel, ref_vel_i)
        } else {
            [0.0, 0.0, 0.0]
        };
        let rel_pos_ref = sub3(frame_pos, ref_pos_i);
        let basis = basis_fn(rel_pos_ref, rel_vel_for_basis);

        // Origin = frame-defining s/c position (at sample times grid).
        let sc_pos_i = lerp_vec3(sample_bracket, &sc_positions);
        let rel_pos_sc = sub3([state[0], state[1], state[2]], sc_pos_i);
        let out_pos = mul_mat3_vec3(basis, rel_pos_sc);

        if state.len() >= 6 {
            let sc_vel_i = if frame_has_vel {
                [frame_state[3], frame_state[4], frame_state[5]]
            } else {
                [0.0; 3]
            };
            let rel_vel_sc = sub3([state[3], state[4], state[5]], sc_vel_i);
            let out_vel = if let Some(ref rates) = basis_rates {
                let mut bdot = [[0.0; 3]; 3];
                lerp_rotation(sample_bracket, rates, &mut bdot);
                add3(
                    mul_mat3_vec3(bdot, rel_pos_sc),
                    mul_mat3_vec3(basis, rel_vel_sc),
                )
            } else {
                mul_mat3_vec3(basis, rel_vel_sc)
            };
            out_states.push(vec![
                out_pos[0], out_pos[1], out_pos[2], out_vel[0], out_vel[1], out_vel[2],
            ]);
        } else {
            out_states.push(vec![out_pos[0], out_pos[1], out_pos[2]]);
        }
    }

    Ok((FrameBundle::new(transformed_ephem)?, Some(out_states)))
}

/// Compute basis matrices + frame-defining spacecraft positions at sample times
/// using the provided `basis_fn`.
fn compute_basis_at_sample_times(
    trajectory_states: &[Vec<f64>],
    traj_times: &[f64],
    ref_positions: &[[f64; 3]],
    ref_velocities: &[[f64; 3]],
    sample_times: &[f64],
    basis_fn: fn([f64; 3], [f64; 3]) -> [[f64; 3]; 3],
) -> (Vec<[[f64; 3]; 3]>, Vec<[f64; 3]>) {
    let n_points = sample_times.len();
    let brackets = precompute_brackets(sample_times, traj_times);
    let flat_states = flatten_state_rows(trajectory_states, 6);
    let mut bases = Vec::with_capacity(n_points);
    let mut sc_positions = Vec::with_capacity(n_points);

    for (i, bracket) in brackets.iter().enumerate() {
        let mut traj_state = [0.0; 6];
        lerp_state(bracket, &flat_states, 6, &mut traj_state);
        let traj_pos = [traj_state[0], traj_state[1], traj_state[2]];

        let has_vel =
            trajectory_states[bracket.lo].len() >= 6 && trajectory_states[bracket.hi].len() >= 6;
        let traj_vel = if has_vel {
            [traj_state[3], traj_state[4], traj_state[5]]
        } else {
            [0.0, 0.0, 0.0]
        };

        sc_positions.push(traj_pos);
        let rel_pos = sub3(traj_pos, ref_positions[i]);
        let rel_vel = sub3(traj_vel, ref_velocities[i]);
        bases.push(basis_fn(rel_pos, rel_vel));
    }

    (bases, sc_positions)
}

fn flatten_state_rows(states: &[Vec<f64>], dim: usize) -> Vec<f64> {
    let mut flat = Vec::with_capacity(states.len() * dim);
    for state in states {
        for j in 0..dim {
            flat.push(state.get(j).copied().unwrap_or(0.0));
        }
    }
    flat
}
