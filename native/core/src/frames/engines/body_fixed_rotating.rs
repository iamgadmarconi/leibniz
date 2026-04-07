use super::{FrameTransformResult, frame_body, require_reference_positions, validate_body_length};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    frames::{
        FrameBundle, FrameContext, FrameAxes, finite_difference_rotation_rate, mul_mat3_vec3,
        resolve_trajectory_times,
    },
    numerics::interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
    numerics::math::{add3, mul_mat3, position, sub3, transpose3, velocity},
    spice::SpiceBackend,
};

pub(crate) fn transform(
    spice: Option<&dyn SpiceBackend>,
    frame: &crate::frames::Frame,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let sample_times = ctx.sample_times.ok_or_else(|| {
            LeibnizError::ValueError(
                "body_fixed_rotating requires cached sample_times; rerun simulation/ephemeris with time-context cache"
                    .into(),
            )
        })?;

    let (reference_body, ref_positions) =
        require_reference_positions("body_fixed_rotating", frame, ctx)?;
    let n_points = ref_positions.len();
    validate_body_length("sample_times", sample_times.len(), n_points)?;

    let spice_ref = spice.ok_or_else(|| {
        LeibnizError::Runtime("body_fixed_rotating requires a SPICE backend".into())
    })?;

    // Body-fixed→J2000 via orientation module (uses pxform_batch internally)
    let axes = FrameAxes::BodyFixed(reference_body.to_string());
    let bf_to_j2000 = crate::frames::orientation::axes_rotation_to_j2000_batch(
        &axes, sample_times, Some(spice_ref), None,
    )?;

    // Compose ECLIPJ2000→body_fixed = transpose(bf→J2000) * ECLIPJ2000→J2000
    let eclip_to_j2000 = spice_ref.pxform("ECLIPJ2000", "J2000", 0.0)?;
    let sample_rotations: Vec<[[f64; 3]; 3]> = bf_to_j2000
        .into_iter()
        .map(|r| {
            let j2000_to_bf = transpose3(r);
            mul_mat3(j2000_to_bf, eclip_to_j2000)
        })
        .collect();

    let ref_vel =
        super::resolve_reference_velocities(ctx, reference_body, ref_positions, sample_times);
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
            let rel = sub3(positions[i], ref_positions[i]);
            out[i] = mul_mat3_vec3(sample_rotations[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    let transformed_states = if let Some(states) = ctx.trajectory_states {
        let n_traj = states.len();
        let traj_times =
            resolve_trajectory_times(n_points, n_traj, sample_times, ctx.trajectory_times)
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
