use std::collections::HashMap;

use crate::cr3bp::Cr3bpSystemDescriptor;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::frames::{
    FrameBundle, FrameContext, FrameParamValue, FrameSpec,
    interp_vector_at, mul_mat3_vec3, resolve_body_positions,
};
use crate::math::{cross3, norm3};
use crate::spice::SpiceBackend;

use super::super::spec::{
    FrameCapabilities, FrameDescriptor, FrameId, reject_unknown_params, required_string_param,
};
use super::{FrameTransformResult, clone_trajectory_states, frame_body, validate_body_length};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::Cr3bpRotating,
        id_name: "cr3bp_rotating",
        accepted_params: &["primary_body", "secondary_body"],
        capabilities: FrameCapabilities {
            flat_transform: false,
            ground_track: true,
            requires_time_context: false,
        },
        parse_spec,
        transform: transform_with_spice,
        flat_transform: None,
    }
}

fn parse_spec(
    _reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    let primary_body =
        required_string_param(FrameId::Cr3bpRotating, &frame_params, "primary_body")?;
    let secondary_body =
        required_string_param(FrameId::Cr3bpRotating, &frame_params, "secondary_body")?;
    reject_unknown_params(FrameId::Cr3bpRotating, &frame_params)?;
    if primary_body == secondary_body {
        return Err(LeibnizError::ValueError(
            "cr3bp_rotating requires distinct primary_body and secondary_body".into(),
        ));
    }
    Ok(FrameSpec::Cr3bpRotating {
        primary_body,
        secondary_body,
    })
}

fn transform_with_spice(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (primary_name, secondary_name) = spec.cr3bp_bodies().ok_or_else(|| {
        LeibnizError::ValueError(
            "cr3bp_rotating requires explicit 'primary_body' and 'secondary_body'".into(),
        )
    })?;
    // Use the idealized CR3BP transform for known systems (Earth-Moon, etc.)
    // to avoid artifacts from real ephemeris eccentricity and inclination.
    // Fall back to the real-ephemeris transform for unknown body pairs.
    if let Some(system) = Cr3bpSystemDescriptor::find_by_bodies(primary_name, secondary_name) {
        transform_cr3bp(system, primary_name, secondary_name, ctx)
    } else {
        transform_ephemeris(spec, ctx)
    }
}

/// Build a 3D rotation matrix that maps the synodic frame axes to inertial.
///
/// - ê_x = unit(secondary - primary)        (along the line of bodies)
/// - ê_z = unit(separation × velocity_diff)  (normal to the orbital plane)
/// - ê_y = ê_z × ê_x                        (completes the triad)
///
/// Returns `R` such that `r_rotating = R^T · r_inertial`.  The rows of
/// `R` are ê_x, ê_y, ê_z, so `R^T · v` projects `v` onto the synodic axes.
fn synodic_rotation_matrix(
    p_pos: [f64; 3],
    s_pos: [f64; 3],
    p_vel: [f64; 3],
    s_vel: [f64; 3],
) -> [[f64; 3]; 3] {
    let sep = [s_pos[0] - p_pos[0], s_pos[1] - p_pos[1], s_pos[2] - p_pos[2]];
    let vel_diff = [s_vel[0] - p_vel[0], s_vel[1] - p_vel[1], s_vel[2] - p_vel[2]];
    let d = norm3(sep);
    let ex = if d > 0.0 {
        [sep[0] / d, sep[1] / d, sep[2] / d]
    } else {
        [1.0, 0.0, 0.0]
    };

    let h = cross3(sep, vel_diff);
    let h_mag = norm3(h);
    let ez = if h_mag > 0.0 {
        [h[0] / h_mag, h[1] / h_mag, h[2] / h_mag]
    } else {
        [0.0, 0.0, 1.0]
    };

    let ey = cross3(ez, ex);

    // Rows of R: projection onto synodic axes  →  R^T · v_inertial = v_rotating
    [ex, ey, ez]
}

/// Real-ephemeris rotating frame: derives rotation from actual body positions
/// and velocities.  Suitable for N-body or non-CR3BP use cases where the
/// bodies don't follow idealized circular orbits.
pub(crate) fn transform_ephemeris(
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    if ctx.body_ephemeris.len() < 2 {
        return Err(LeibnizError::ValueError(
            "cr3bp_rotating requires at least two bodies in ephemeris".into(),
        ));
    }
    let (primary_name, secondary_name) = spec.cr3bp_bodies().ok_or_else(|| {
        LeibnizError::ValueError(
            "cr3bp_rotating requires explicit 'primary_body' and 'secondary_body'".into(),
        )
    })?;
    let primary_positions =
        resolve_body_positions(ctx.body_ephemeris, primary_name).ok_or_else(|| {
            LeibnizError::ValueError("missing primary body ephemeris for cr3bp_rotating".into())
        })?;
    let secondary_positions = resolve_body_positions(ctx.body_ephemeris, secondary_name)
        .ok_or_else(|| {
            LeibnizError::ValueError("missing secondary body ephemeris for cr3bp_rotating".into())
        })?;
    let primary_velocities = ctx.body_ephemeris.body_velocities(primary_name);
    let secondary_velocities = ctx.body_ephemeris.body_velocities(secondary_name);

    let n_points = primary_positions.len();
    validate_body_length(
        "secondary body ephemeris",
        secondary_positions.len(),
        n_points,
    )?;
    if n_points == 0 {
        return Ok((
            ctx.body_ephemeris.clone(),
            clone_trajectory_states(ctx.trajectory_states),
        ));
    }

    // Mass-weighted barycenter
    let mu = Cr3bpSystemDescriptor::find_by_bodies(primary_name, secondary_name)
        .map(|d| d.mu)
        .unwrap_or(0.5);
    let mu1 = 1.0 - mu;

    let zero3 = [0.0f64; 3];

    // Precompute barycenter and rotation matrix at each sample time.
    let mut bary = vec![[0.0, 0.0, 0.0]; n_points];
    let mut rot = vec![[[0.0; 3]; 3]; n_points];
    for i in 0..n_points {
        let pp = primary_positions[i];
        let sp = secondary_positions[i];
        bary[i] = [
            mu1 * pp[0] + mu * sp[0],
            mu1 * pp[1] + mu * sp[1],
            mu1 * pp[2] + mu * sp[2],
        ];
        let pv = primary_velocities.map_or(zero3, |v| v[i]);
        let sv = secondary_velocities.map_or(zero3, |v| v[i]);
        rot[i] = synodic_rotation_matrix(pp, sp, pv, sv);
    }

    let sample_times = ctx.sample_times.map_or_else(
        || (0..n_points).map(|i| i as f64).collect(),
        |times: &[f64]| times.to_vec(),
    );
    validate_body_length("sample_times", sample_times.len(), n_points)?;

    // Transform body ephemeris: subtract barycenter, rotate into synodic frame.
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
                positions[i][0] - bary[i][0],
                positions[i][1] - bary[i][1],
                positions[i][2] - bary[i][2],
            ];
            out[i] = mul_mat3_vec3(rot[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    // Transform trajectory states.
    let transformed_states = if let Some(states) = ctx.trajectory_states {
        let n_traj = states.len();
        let traj_times = if let Some(times) = ctx.trajectory_times {
            validate_body_length("trajectory_times", times.len(), n_traj)?;
            Some(times.to_vec())
        } else if n_traj == n_points {
            None
        } else if n_traj > 1 {
            let t0 = sample_times[0];
            let tf = sample_times[n_points - 1];
            let denom = (n_traj - 1) as f64;
            Some(
                (0..n_traj)
                    .map(|i| t0 * (1.0 - (i as f64) / denom) + tf * ((i as f64) / denom))
                    .collect(),
            )
        } else {
            Some(vec![sample_times[0]])
        };

        // Precompute rotation rows as [f64; 3] arrays for interpolation.
        let rot_row0: Vec<[f64; 3]> = rot.iter().map(|m| m[0]).collect();
        let rot_row1: Vec<[f64; 3]> = rot.iter().map(|m| m[1]).collect();
        let rot_row2: Vec<[f64; 3]> = rot.iter().map(|m| m[2]).collect();

        let mut out_states = Vec::with_capacity(n_traj);
        for (i, state) in states.iter().enumerate() {
            let mut new_state = state.clone();
            let t = traj_times
                .as_ref()
                .map(|times| times[i])
                .unwrap_or(sample_times[i]);

            let bary_i = interp_vector_at(&bary, &sample_times, t);
            let r0 = interp_vector_at(&rot_row0, &sample_times, t);
            let r1 = interp_vector_at(&rot_row1, &sample_times, t);
            let r2 = interp_vector_at(&rot_row2, &sample_times, t);
            let rot_i = [
                [r0[0], r0[1], r0[2]],
                [r1[0], r1[1], r1[2]],
                [r2[0], r2[1], r2[2]],
            ];

            if new_state.len() >= 3 {
                let rel = [
                    new_state[0] - bary_i[0],
                    new_state[1] - bary_i[1],
                    new_state[2] - bary_i[2],
                ];
                let rotated = mul_mat3_vec3(rot_i, rel);
                new_state[0] = rotated[0];
                new_state[1] = rotated[1];
                new_state[2] = rotated[2];
            }
            if new_state.len() >= 6 {
                let vel = [state[3], state[4], state[5]];
                let rotated_vel = mul_mat3_vec3(rot_i, vel);
                new_state[3] = rotated_vel[0];
                new_state[4] = rotated_vel[1];
                new_state[5] = rotated_vel[2];
            }
            out_states.push(new_state);
        }
        Some(out_states)
    } else {
        None
    };

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}

/// Idealized CR3BP rotating frame: assumes circular orbits with constant
/// separation.  Primary is placed at `(-μ·d, 0, 0)`, secondary at
/// `((1-μ)·d, 0, 0)`.  The trajectory is inverse-transformed from
/// heliocentric back to the CR3BP rotating frame using the mean motion
/// and mass-weighted barycenter from real ephemeris.
///
/// Only the primary and secondary bodies are emitted — other planets are
/// omitted since they have no meaning in the CR3BP model.
fn transform_cr3bp(
    system: &Cr3bpSystemDescriptor,
    primary_name: &str,
    secondary_name: &str,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let primary_positions =
        resolve_body_positions(ctx.body_ephemeris, primary_name).ok_or_else(|| {
            LeibnizError::ValueError("missing primary body ephemeris for cr3bp_rotating".into())
        })?;
    let secondary_positions = resolve_body_positions(ctx.body_ephemeris, secondary_name)
        .ok_or_else(|| {
            LeibnizError::ValueError("missing secondary body ephemeris for cr3bp_rotating".into())
        })?;

    let n_points = primary_positions.len();
    validate_body_length("secondary body ephemeris", secondary_positions.len(), n_points)?;

    let d = system.distance_scale_km;
    let mu = system.mu;
    let mu1 = 1.0 - mu;

    // Primary and secondary at fixed idealized positions for all time steps.
    let primary_fixed = vec![[-mu * d, 0.0, 0.0]; n_points];
    let secondary_fixed = vec![[mu1 * d, 0.0, 0.0]; n_points];

    let mut transformed_ephem = vec![
        frame_body(primary_name, primary_fixed),
        frame_body(secondary_name, secondary_fixed),
    ];

    // Also include sun at origin (barycenter-relative) if present, for lighting
    if ctx.body_ephemeris.body_positions("sun").is_some() {
        transformed_ephem.push(frame_body("sun", vec![[0.0, 0.0, 0.0]; n_points]));
    }

    // Transform trajectory: undo heliocentric offset and dimensionalization.
    // The forward path was: nondim rotating → dim inertial → heliocentric.
    // The inverse: heliocentric → subtract barycenter → rotate by -θ → nondim.
    // But we keep dimensional (km) to match the body positions above.
    let transformed_states = if let Some(states) = ctx.trajectory_states {
        let n_traj = states.len();
        let sample_times = ctx.sample_times.map_or_else(
            || (0..n_points).map(|i| i as f64).collect::<Vec<_>>(),
            |t| t.to_vec(),
        );

        let traj_times = if let Some(times) = ctx.trajectory_times {
            validate_body_length("trajectory_times", times.len(), n_traj)?;
            times.to_vec()
        } else if n_traj == n_points {
            sample_times.clone()
        } else if n_traj > 1 {
            let t0 = sample_times[0];
            let tf = *sample_times.last().unwrap();
            let denom = (n_traj - 1) as f64;
            (0..n_traj)
                .map(|i| t0 + (tf - t0) * (i as f64) / denom)
                .collect()
        } else {
            vec![sample_times[0]]
        };

        // Compute mass-weighted barycenter from real ephemeris for offset removal.
        let mut bary = vec![[0.0, 0.0, 0.0]; n_points];
        for i in 0..n_points {
            bary[i] = [
                mu1 * primary_positions[i][0] + mu * secondary_positions[i][0],
                mu1 * primary_positions[i][1] + mu * secondary_positions[i][1],
                mu1 * primary_positions[i][2] + mu * secondary_positions[i][2],
            ];
        }

        // Use the 3D rotation matrix from real ephemeris to undo the
        // heliocentric rotation.  This correctly handles inclination.
        let primary_velocities = ctx.body_ephemeris.body_velocities(primary_name);
        let secondary_velocities = ctx.body_ephemeris.body_velocities(secondary_name);
        let zero3 = [0.0f64; 3];
        let mut rot = vec![[[0.0; 3]; 3]; n_points];
        for i in 0..n_points {
            let pv = primary_velocities.map_or(zero3, |v| v[i]);
            let sv = secondary_velocities.map_or(zero3, |v| v[i]);
            rot[i] = synodic_rotation_matrix(
                primary_positions[i], secondary_positions[i], pv, sv,
            );
        }

        let rot_row0: Vec<[f64; 3]> = rot.iter().map(|m| m[0]).collect();
        let rot_row1: Vec<[f64; 3]> = rot.iter().map(|m| m[1]).collect();
        let rot_row2: Vec<[f64; 3]> = rot.iter().map(|m| m[2]).collect();

        let mut out_states = Vec::with_capacity(n_traj);
        for (i, state) in states.iter().enumerate() {
            let mut new_state = state.clone();
            let t = traj_times[i];

            let bary_i = interp_vector_at(&bary, &sample_times, t);
            let r0 = interp_vector_at(&rot_row0, &sample_times, t);
            let r1 = interp_vector_at(&rot_row1, &sample_times, t);
            let r2 = interp_vector_at(&rot_row2, &sample_times, t);
            let rot_i = [
                [r0[0], r0[1], r0[2]],
                [r1[0], r1[1], r1[2]],
                [r2[0], r2[1], r2[2]],
            ];

            if new_state.len() >= 3 {
                let rel = [
                    new_state[0] - bary_i[0],
                    new_state[1] - bary_i[1],
                    new_state[2] - bary_i[2],
                ];
                let rotated = mul_mat3_vec3(rot_i, rel);
                new_state[0] = rotated[0];
                new_state[1] = rotated[1];
                new_state[2] = rotated[2];
            }
            if new_state.len() >= 6 {
                let vel = [state[3], state[4], state[5]];
                let rotated_vel = mul_mat3_vec3(rot_i, vel);
                new_state[3] = rotated_vel[0];
                new_state[4] = rotated_vel[1];
                new_state[5] = rotated_vel[2];
            }
            out_states.push(new_state);
        }
        Some(out_states)
    } else {
        None
    };

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}
