use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::frames::{
    FrameBundle, FrameContext, FrameParamValue, FrameSpec, finite_difference_velocity,
    interp_vector_at, mul_mat3_vec3, mul_mat6_vec6, resolve_trajectory_times_et,
};
use crate::spice::SpiceBackend;

use super::super::spec::{
    FrameCapabilities, FrameDescriptor, FrameId, expect_no_frame_params, normalize_body_name,
};
use super::{FrameTransformResult, frame_body, require_reference_positions, validate_body_length};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::BodyFixedRotating,
        id_name: "body_fixed_rotating",
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: false,
            ground_track: true,
            requires_time_context: true,
        },
        parse_spec,
        transform,
        flat_transform: None,
    }
}

fn parse_spec(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyFixedRotating, &frame_params)?;
    Ok(FrameSpec::BodyFixedRotating {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

pub(crate) fn transform(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let sample_times = ctx.sample_times_et.ok_or_else(|| {
            LeibnizError::ValueError(
                "body_fixed_rotating requires cached sample_times_et; rerun simulation/ephemeris with time-context cache"
                    .into(),
            )
        })?;

    let (reference_body, ref_positions) =
        require_reference_positions("body_fixed_rotating", spec, ctx)?;
    let n_points = ref_positions.len();
    validate_body_length("sample_times_et", sample_times.len(), n_points)?;

    let spice = spice.ok_or_else(|| {
        LeibnizError::Runtime("body_fixed_rotating requires a SPICE backend".into())
    })?;
    spice.load_kernels()?;
    let fixed_frame = spice.validate_body_fixed_frame(reference_body)?;

    let sample_rotations = sample_times
        .iter()
        .map(|&et| spice.pxform("ECLIPJ2000", &fixed_frame, et))
        .collect::<LeibnizResult<Vec<_>>>()?;

    let ref_vel = finite_difference_velocity(ref_positions, sample_times);
    let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
    for body in ctx.body_ephemeris.bodies() {
        let positions = body.positions.as_slice();
        validate_body_length(
            &format!("ephemeris body '{}'", body.name),
            positions.len(),
            n_points,
        )?;

        let mut out = vec![[0.0, 0.0, 0.0]; n_points];
        for i in 0..n_points {
            let rel = [
                positions[i][0] - ref_positions[i][0],
                positions[i][1] - ref_positions[i][1],
                positions[i][2] - ref_positions[i][2],
            ];
            out[i] = mul_mat3_vec3(sample_rotations[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    let transformed_states = if let Some(states) = ctx.trajectory_states {
        let n_traj = states.len();
        let traj_times =
            resolve_trajectory_times_et(n_points, n_traj, sample_times, ctx.trajectory_times_et)
                .map_err(LeibnizError::ValueError)?;
        let needs_rotation = states
            .iter()
            .any(|state: &Vec<f64>| state.len() < 6 && state.len() >= 3);

        let mut out_states = Vec::with_capacity(n_traj);
        for (i, state) in states.iter().enumerate() {
            let mut new_state = state.clone();
            if new_state.len() < 3 {
                out_states.push(new_state);
                continue;
            }

            let et = traj_times[i];
            let ref_pos = interp_vector_at(ref_positions, sample_times, et);
            let rel_pos = [
                new_state[0] - ref_pos[0],
                new_state[1] - ref_pos[1],
                new_state[2] - ref_pos[2],
            ];
            if new_state.len() >= 6 {
                let ref_vel_i = interp_vector_at(&ref_vel, sample_times, et);
                let rel_vel = [
                    new_state[3] - ref_vel_i[0],
                    new_state[4] - ref_vel_i[1],
                    new_state[5] - ref_vel_i[2],
                ];
                let rel_state = [
                    rel_pos[0], rel_pos[1], rel_pos[2], rel_vel[0], rel_vel[1], rel_vel[2],
                ];
                let out_state =
                    mul_mat6_vec6(spice.sxform("ECLIPJ2000", &fixed_frame, et)?, rel_state);
                new_state[0] = out_state[0];
                new_state[1] = out_state[1];
                new_state[2] = out_state[2];
                new_state[3] = out_state[3];
                new_state[4] = out_state[4];
                new_state[5] = out_state[5];
            } else {
                debug_assert!(needs_rotation);
                let out_pos = mul_mat3_vec3(spice.pxform("ECLIPJ2000", &fixed_frame, et)?, rel_pos);
                new_state[0] = out_pos[0];
                new_state[1] = out_pos[1];
                new_state[2] = out_pos[2];
            }
            out_states.push(new_state);
        }
        Some(out_states)
    } else {
        None
    };

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}
