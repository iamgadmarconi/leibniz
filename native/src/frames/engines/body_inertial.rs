use crate::errors::LeibnizResult;
use crate::frames::{FrameBundle, FrameContext, FrameSpec, interpolate_ref_positions};
use crate::spice::SpiceBackend;

use super::{FrameEngine, FrameTransformResult, frame_body, require_reference_positions, validate_body_length};

pub(crate) struct BodyInertialEngine;

impl FrameEngine for BodyInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        let (_, ref_positions) = require_reference_positions("body_inertial", spec, ctx)?;
        let n_points = ref_positions.len();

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
                out[i][0] = positions[i][0] - ref_positions[i][0];
                out[i][1] = positions[i][1] - ref_positions[i][1];
                out[i][2] = positions[i][2] - ref_positions[i][2];
            }
            transformed_ephem.push(frame_body(&body.name, out));
        }

        let transformed_states = ctx.trajectory_states.map(|states: &[Vec<f64>]| {
            let n_traj = states.len();
            let traj_ref = if n_traj == n_points {
                ref_positions.to_vec()
            } else {
                interpolate_ref_positions(ref_positions, n_traj)
            };

            states
                .iter()
                .enumerate()
                .map(|(i, state): (usize, &Vec<f64>)| {
                    let mut new_state = state.clone();
                    if new_state.len() >= 3 {
                        new_state[0] -= traj_ref[i][0];
                        new_state[1] -= traj_ref[i][1];
                        new_state[2] -= traj_ref[i][2];
                    }
                    new_state
                })
                .collect()
        });

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}
