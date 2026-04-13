// Uses rsw_basis_from_rv / vnb_basis_from_rv — the same functions backing
// orientation::local_orbital_to_j2000. Batch mode computes bases at sample
// times and interpolates, which is a valid optimization over per-epoch
// orientation module calls.

use super::{
    FrameEngine, FrameTransformResult, frame_body, require_reference_positions,
    resolve_reference_velocities, validate_body_length,
};
use crate::{
    runtime::context::Context,
    runtime::errors::{LeibnizError, LeibnizResult},
    environment::frames::{
        FrameBundle, FrameContext, finite_difference_rotation_rate, mul_mat3_vec3,
        resolve_trajectory_times,
        frame::{Frame, FrameAxes, LocalOrbitalType},
    },
    math::numerics::{
        interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
        math::{add3, sub3},
    },
};

pub(crate) struct LocalOrbitalEngine;

impl FrameEngine for LocalOrbitalEngine {
    fn matches(&self, frame: &Frame) -> bool {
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
        transform_local_orbital(
            &frame.axes.to_string(),
            basis_fn,
            ctx,
            frame,
            frame_ctx,
        )
    }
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
    let traj_times =
        resolve_trajectory_times(n_points, n_traj, sample_times, frame_ctx.trajectory.trajectory_times)
            .map_err(LeibnizError::ValueError)?;

    let brackets_frame = precompute_brackets(&frame_times, &traj_times);
    let brackets_sample = precompute_brackets(sample_times, &traj_times);
    let mut out_states = Vec::with_capacity(n_traj);

    for (i, state) in trajectory_states.iter().enumerate() {
        if state.len() < 3 {
            out_states.push(state.clone());
            continue;
        }

        let (slo, sf) = brackets_sample[i];
        let shi = (slo + 1).min(n_points.saturating_sub(1));

        let (flo, ff) = brackets_frame[i];
        let fhi = (flo + 1).min(n_frame.saturating_sub(1));

        // Interpolate frame-defining s/c position to get the origin.
        let frame_pos = lerp_vec3(
            &[
                frame_states[flo][0],
                frame_states[flo][1],
                frame_states[flo][2],
            ],
            &[
                frame_states[fhi][0],
                frame_states[fhi][1],
                frame_states[fhi][2],
            ],
            ff,
        );

        // Compute the basis at this trajectory time point.
        let ref_pos_i = lerp_vec3(&ref_positions[slo], &ref_positions[shi], sf);
        let ref_vel_i = lerp_vec3(&ref_vel[slo], &ref_vel[shi], sf);
        let frame_has_vel = frame_states[flo].len() >= 6 && frame_states[fhi].len() >= 6;
        let rel_vel_for_basis = if frame_has_vel {
            let frame_vel = lerp_vec3(
                &[
                    frame_states[flo][3],
                    frame_states[flo][4],
                    frame_states[flo][5],
                ],
                &[
                    frame_states[fhi][3],
                    frame_states[fhi][4],
                    frame_states[fhi][5],
                ],
                ff,
            );
            sub3(frame_vel, ref_vel_i)
        } else {
            [0.0, 0.0, 0.0]
        };
        let rel_pos_ref = sub3(frame_pos, ref_pos_i);
        let basis = basis_fn(rel_pos_ref, rel_vel_for_basis);

        // Origin = frame-defining s/c position (at sample times grid).
        let sc_pos_i = lerp_vec3(&sc_positions[slo], &sc_positions[shi], sf);
        let rel_pos_sc = sub3([state[0], state[1], state[2]], sc_pos_i);
        let out_pos = mul_mat3_vec3(basis, rel_pos_sc);

        if state.len() >= 6 {
            let sc_vel_lo = if frame_states[flo].len() >= 6 {
                [
                    frame_states[flo][3],
                    frame_states[flo][4],
                    frame_states[flo][5],
                ]
            } else {
                [0.0; 3]
            };
            let sc_vel_hi = if frame_states[fhi].len() >= 6 {
                [
                    frame_states[fhi][3],
                    frame_states[fhi][4],
                    frame_states[fhi][5],
                ]
            } else {
                [0.0; 3]
            };
            let sc_vel_i = lerp_vec3(&sc_vel_lo, &sc_vel_hi, ff);
            let rel_vel_sc = sub3([state[3], state[4], state[5]], sc_vel_i);
            let out_vel = if let Some(ref rates) = basis_rates {
                let bdot = lerp_mat3(&rates[slo], &rates[shi], sf);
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
    let n_traj = trajectory_states.len();
    let brackets = precompute_brackets(traj_times, sample_times);
    let mut bases = Vec::with_capacity(n_points);
    let mut sc_positions = Vec::with_capacity(n_points);

    for (i, &(lo, f)) in brackets.iter().enumerate() {
        let hi = (lo + 1).min(n_traj.saturating_sub(1));

        let pos_lo = [
            trajectory_states[lo][0],
            trajectory_states[lo][1],
            trajectory_states[lo][2],
        ];
        let pos_hi = [
            trajectory_states[hi][0],
            trajectory_states[hi][1],
            trajectory_states[hi][2],
        ];
        let traj_pos = lerp_vec3(&pos_lo, &pos_hi, f);

        let has_vel = trajectory_states[lo].len() >= 6 && trajectory_states[hi].len() >= 6;
        let traj_vel = if has_vel {
            let vel_lo = [
                trajectory_states[lo][3],
                trajectory_states[lo][4],
                trajectory_states[lo][5],
            ];
            let vel_hi = [
                trajectory_states[hi][3],
                trajectory_states[hi][4],
                trajectory_states[hi][5],
            ];
            lerp_vec3(&vel_lo, &vel_hi, f)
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
