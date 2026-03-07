use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use crate::frames::{
    FrameBody, FrameBundle, FrameContext, FrameId, FrameSpec, resolve_body_positions,
};

pub(crate) mod body_fixed_rotating;
pub(crate) mod body_inertial;
pub(crate) mod body_orbital_rotating;
pub(crate) mod cr3bp_rotating;
pub(crate) mod sun_inertial;

pub(crate) type FrameTransformResult = (FrameBundle, Option<Vec<Vec<f64>>>);

pub(crate) fn transform_frame_data(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    match spec.frame_id() {
        FrameId::SunInertial => sun_inertial::transform(spec, ctx),
        FrameId::BodyInertial => body_inertial::transform(spec, ctx),
        FrameId::BodyOrbitalRotating => body_orbital_rotating::transform(spec, ctx),
        FrameId::BodyFixedRotating => body_fixed_rotating::transform(spice, spec, ctx),
        FrameId::Cr3bpRotating => cr3bp_rotating::transform(spec, ctx),
    }
}

pub(crate) fn transform_positions_flat(
    frame_id: FrameId,
    positions_flat: &[f64],
    ref_positions_flat: &[f64],
    n_points: usize,
) -> Vec<f64> {
    match frame_id {
        FrameId::SunInertial => positions_flat.to_vec(),
        FrameId::BodyInertial => {
            super::math::body_inertial(positions_flat, ref_positions_flat, n_points)
        }
        FrameId::BodyOrbitalRotating => {
            super::math::body_rotating(positions_flat, ref_positions_flat, n_points)
        }
        FrameId::BodyFixedRotating | FrameId::Cr3bpRotating => {
            unreachable!("flat transforms are only dispatched for supported frame ids")
        }
    }
}

pub(crate) fn require_reference_positions<'a>(
    frame_name: &str,
    spec: &'a FrameSpec,
    ctx: &'a FrameContext<'_>,
) -> LeibnizResult<(&'a str, &'a [[f64; 3]])> {
    let reference_body = spec.reference_body().ok_or_else(|| {
        LeibnizError::ValueError(format!("{frame_name} requires a reference body"))
    })?;
    let ref_positions =
        resolve_body_positions(ctx.body_ephemeris, reference_body).ok_or_else(|| {
            LeibnizError::ValueError(format!(
                "reference body '{}' not in cached data",
                reference_body
            ))
        })?;
    Ok((reference_body, ref_positions))
}

pub(crate) fn validate_body_length(
    label: &str,
    actual_len: usize,
    expected_len: usize,
) -> LeibnizResult<()> {
    if actual_len != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {actual_len} does not match reference length {expected_len}"
        )));
    }
    Ok(())
}

pub(crate) fn clone_trajectory_states(states: Option<&[Vec<f64>]>) -> Option<Vec<Vec<f64>>> {
    states.map(|rows| rows.to_vec())
}

pub(crate) fn frame_body(name: &str, positions: Vec<[f64; 3]>) -> FrameBody {
    FrameBody {
        name: name.to_string(),
        positions,
    }
}

pub(crate) fn transform_relative_frame<F>(
    ctx: &FrameContext<'_>,
    ref_positions: &[[f64; 3]],
    mut transform: F,
) -> LeibnizResult<FrameTransformResult>
where
    F: FnMut([f64; 3], [f64; 3]) -> [f64; 3],
{
    let n_points = ref_positions.len();
    let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
    for body in ctx.body_ephemeris.bodies() {
        let positions = body.positions.as_slice();
        validate_body_length(
            &format!("ephemeris body '{}'", body.name),
            positions.len(),
            n_points,
        )?;

        let out = positions
            .iter()
            .zip(ref_positions.iter().copied())
            .map(|(position, reference)| transform(*position, reference))
            .collect();
        transformed_ephem.push(frame_body(&body.name, out));
    }

    let transformed_states = ctx.trajectory_states.map(|states: &[Vec<f64>]| {
        let n_traj = states.len();
        let traj_ref = (n_traj != n_points)
            .then(|| super::math::interpolate_ref_positions(ref_positions, n_traj));
        states
            .iter()
            .enumerate()
            .map(|(i, state)| {
                let mut new_state = state.clone();
                if new_state.len() >= 3 {
                    let reference = traj_ref
                        .as_ref()
                        .map(|values| values[i])
                        .unwrap_or(ref_positions[i]);
                    let out = transform([new_state[0], new_state[1], new_state[2]], reference);
                    new_state[0] = out[0];
                    new_state[1] = out[1];
                    new_state[2] = out[2];
                }
                new_state
            })
            .collect()
    });

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}
