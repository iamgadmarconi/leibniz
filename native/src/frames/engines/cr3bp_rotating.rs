use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::frames::{
    FrameBundle, FrameContext, FrameId, FrameParamValue, FrameSpec, finite_difference_rates,
    interp_scalars, resolve_body_positions, unwrap_angles,
};
use crate::frames::spec::{reject_unknown_params, required_string_param};
use crate::spice::SpiceBackend;

use super::{
    FrameDefinition, FrameEngine, FrameTransformResult, clone_trajectory_states, frame_body,
    validate_body_length,
};

pub(crate) struct Cr3bpRotatingEngine;

pub(crate) const DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::Cr3bpRotating,
    accepted_params: &["primary_body", "secondary_body"],
    parse: parse_spec,
    engine: &Cr3bpRotatingEngine,
};

fn parse_spec(
    _reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    let primary_body = required_string_param(FrameId::Cr3bpRotating, &frame_params, "primary_body")?;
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

impl FrameEngine for Cr3bpRotatingEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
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
        let primary_positions = resolve_body_positions(ctx.body_ephemeris, primary_name)
            .ok_or_else(|| {
                LeibnizError::ValueError("missing primary body ephemeris for cr3bp_rotating".into())
            })?;
        let secondary_positions = resolve_body_positions(ctx.body_ephemeris, secondary_name)
            .ok_or_else(|| {
                LeibnizError::ValueError(
                    "missing secondary body ephemeris for cr3bp_rotating".into(),
                )
            })?;
        let n_points = primary_positions.len();
        validate_body_length(
            "secondary body ephemeris",
            secondary_positions.len(),
            n_points,
        )?;
        if n_points == 0 {
            return Ok((ctx.body_ephemeris.clone(), clone_trajectory_states(ctx.trajectory_states)));
        }

        let mut theta: Vec<f64> = vec![0.0; n_points];
        for i in 0..n_points {
            let dx = secondary_positions[i][0] - primary_positions[i][0];
            let dy = secondary_positions[i][1] - primary_positions[i][1];
            theta[i] = dy.atan2(dx);
        }
        let theta_unwrapped = unwrap_angles(&theta);
        let sample_times = ctx.sample_times_et.map_or_else(
            || (0..n_points).map(|i| i as f64).collect(),
            |times: &[f64]| times.to_vec(),
        );
        validate_body_length("sample_times_et", sample_times.len(), n_points)?;
        let omega = finite_difference_rates(&theta_unwrapped, &sample_times);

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
                let c = theta[i].cos();
                let s = theta[i].sin();
                out[i][0] = c * positions[i][0] + s * positions[i][1];
                out[i][1] = -s * positions[i][0] + c * positions[i][1];
                out[i][2] = positions[i][2];
            }
            transformed_ephem.push(frame_body(&body.name, out));
        }

        let transformed_states = if let Some(states) = ctx.trajectory_states {
            let n_traj = states.len();
            let traj_times = if let Some(times) = ctx.trajectory_times_et {
                validate_body_length("trajectory_times_et", times.len(), n_traj)?;
                times.to_vec()
            } else if n_traj == n_points {
                sample_times.clone()
            } else if n_traj > 1 {
                let t0 = sample_times[0];
                let tf = sample_times[n_points - 1];
                let denom = (n_traj - 1) as f64;
                (0..n_traj)
                    .map(|i| t0 * (1.0 - (i as f64) / denom) + tf * ((i as f64) / denom))
                    .collect()
            } else {
                vec![sample_times[0]]
            };

            let theta_traj = interp_scalars(&theta, &sample_times, &traj_times);
            let omega_traj = interp_scalars(&omega, &sample_times, &traj_times);

            let mut out_states = Vec::with_capacity(n_traj);
            for (i, state) in states.iter().enumerate() {
                let mut new_state = state.clone();
                if new_state.len() >= 3 {
                    let c = theta_traj[i].cos();
                    let sin_t = theta_traj[i].sin();
                    let x = new_state[0];
                    let y = new_state[1];
                    let z = new_state[2];
                    new_state[0] = c * x + sin_t * y;
                    new_state[1] = -sin_t * x + c * y;
                    new_state[2] = z;
                }
                if new_state.len() >= 6 {
                    let c = theta_traj[i].cos();
                    let sin_t = theta_traj[i].sin();
                    let x = state[0];
                    let y = state[1];
                    let vx = state[3];
                    let vy = state[4];
                    let vz = state[5];
                    let oxr_x = -omega_traj[i] * y;
                    let oxr_y = omega_traj[i] * x;
                    let u = vx - oxr_x;
                    let v = vy - oxr_y;
                    new_state[3] = c * u - sin_t * v;
                    new_state[4] = sin_t * u + c * v;
                    new_state[5] = vz;
                }
                out_states.push(new_state);
            }
            Some(out_states)
        } else {
            None
        };

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}
