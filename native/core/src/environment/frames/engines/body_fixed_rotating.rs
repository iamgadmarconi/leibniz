use super::{
    FrameEngine, FrameTransformResult, frame_body, require_reference_positions,
    validate_body_length,
};
use crate::{
    environment::frames::{
        FrameBundle, FrameContext, finite_difference_rotation_rate,
        frame::{Frame, FrameAxes},
        mul_mat3_vec3, resolve_trajectory_times,
    },
    math::numerics::{
        interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
        math::{add3, position, sub3, velocity},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

pub(crate) struct BodyFixedRotatingEngine;

impl FrameEngine for BodyFixedRotatingEngine {
    fn matches(&self, frame: &Frame) -> bool {
        matches!(&frame.axes, FrameAxes::BodyFixed(_))
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        transform(ctx, frame, frame_ctx)
    }
}

pub(crate) fn transform(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let sample_times = frame_ctx.trajectory.sample_times.ok_or_else(|| {
            LeibnizError::ValueError(
                "body_fixed_rotating requires cached sample_times; rerun simulation/ephemeris with time-context cache"
                    .into(),
            )
        })?;

    let (reference_body, ref_positions) =
        require_reference_positions("body_fixed_rotating", frame, frame_ctx)?;
    let n_points = ref_positions.len();
    validate_body_length("sample_times", sample_times.len(), n_points)?;

    // ECLIPJ2000 → body-fixed rotations via rotation_between_batch
    let source_axes = crate::environment::frames::frame::FrameAxes::Inertial(
        crate::environment::frames::frame::InertialAxes::EclipJ2000,
    );
    let target_axes =
        crate::environment::frames::frame::FrameAxes::BodyFixed(reference_body.to_string());
    let sample_rotations = crate::environment::frames::orientation::rotation_between_batch(
        &source_axes,
        &target_axes,
        sample_times,
        ctx,
        None,
    )?;

    let ref_vel =
        super::resolve_reference_velocities(frame_ctx, reference_body, ref_positions, sample_times);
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
            let rel = sub3(positions[i], ref_positions[i]);
            out[i] = mul_mat3_vec3(sample_rotations[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    let transformed_states = if let Some(states) = frame_ctx.trajectory.trajectory_states {
        let n_traj = states.len();
        let traj_times = resolve_trajectory_times(
            n_points,
            n_traj,
            sample_times,
            frame_ctx.trajectory.trajectory_times,
        )
        .map_err(LeibnizError::ValueError)?;

        // Precompute rotation rates via finite differences of the rotation matrices.
        // This lets us interpolate R and Ṙ instead of calling sxform per trajectory point.
        let has_velocity_states = states.iter().any(|s| s.len() >= 6);
        let rotation_rates = if has_velocity_states {
            Some(finite_difference_rotation_rate(
                &sample_rotations,
                sample_times,
            ))
        } else {
            None
        };

        // Merge-scan: precompute interpolation brackets in O(n_traj + n_points)
        // instead of O(n_traj · log(n_points)) from per-point binary searches.
        let brackets = precompute_brackets(sample_times, &traj_times);

        let mut out_states = Vec::with_capacity(n_traj);
        for (i, state) in states.iter().enumerate() {
            if state.len() < 3 {
                out_states.push(state.clone());
                continue;
            }

            let (lo, f) = brackets[i];
            let hi = (lo + 1).min(n_points - 1);

            let ref_pos = lerp_vec3(&ref_positions[lo], &ref_positions[hi], f);
            let rel_pos = sub3(position(state), ref_pos);

            let r = lerp_mat3(&sample_rotations[lo], &sample_rotations[hi], f);
            let out_pos = mul_mat3_vec3(r, rel_pos);

            if state.len() >= 6 {
                let ref_vel_i = lerp_vec3(&ref_vel[lo], &ref_vel[hi], f);
                let rel_vel = sub3(velocity(state), ref_vel_i);
                // State transform: pos' = R·pos, vel' = Ṙ·pos + R·vel
                let rates = rotation_rates.as_ref().ok_or_else(|| {
                    LeibnizError::Runtime("body_fixed_rotating: rotation rates not computed".into())
                })?;
                let rdot = lerp_mat3(&rates[lo], &rates[hi], f);
                let out_vel = add3(mul_mat3_vec3(rdot, rel_pos), mul_mat3_vec3(r, rel_vel));
                out_states.push(vec![
                    out_pos[0], out_pos[1], out_pos[2], out_vel[0], out_vel[1], out_vel[2],
                ]);
            } else {
                out_states.push(vec![out_pos[0], out_pos[1], out_pos[2]]);
            }
        }
        Some(out_states)
    } else {
        None
    };

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}
