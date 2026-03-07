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

pub(crate) trait FrameEngine: Send + Sync {
    fn transform(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult>;
}

pub(crate) fn engine_for_frame_id(frame_id: FrameId) -> &'static dyn FrameEngine {
    match frame_id {
        FrameId::SunInertial => &sun_inertial::SunInertialEngine,
        FrameId::BodyInertial => &body_inertial::BodyInertialEngine,
        FrameId::BodyOrbitalRotating => &body_orbital_rotating::BodyOrbitalRotatingEngine,
        FrameId::BodyFixedRotating => &body_fixed_rotating::BodyFixedRotatingEngine,
        FrameId::Cr3bpRotating => &cr3bp_rotating::Cr3bpRotatingEngine,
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
    let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body).ok_or_else(|| {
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

pub(crate) fn clone_trajectory_states(
    states: Option<&[Vec<f64>]>,
) -> Option<Vec<Vec<f64>>> {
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
        let traj_ref = if n_traj == n_points {
            ref_positions.to_vec()
        } else {
            crate::frames::interpolate_ref_positions(ref_positions, n_traj)
        };
        states
            .iter()
            .enumerate()
            .map(|(i, state)| {
                let mut new_state = state.clone();
                if new_state.len() >= 3 {
                    let out = transform(
                        [new_state[0], new_state[1], new_state[2]],
                        traj_ref[i],
                    );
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
