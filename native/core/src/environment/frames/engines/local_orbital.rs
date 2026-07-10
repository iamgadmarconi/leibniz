//! Basis strategy for spacecraft-centered local-orbital frames.

use super::{
    Basis3, FrameEngine,
    interpolation::{lerp_state, precompute_brackets},
    require_reference_positions, resolve_reference_velocities, resolved_sample_times,
};
use crate::{
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes},
        orientation::axes_rotation_to_j2000_batch,
        resolve_trajectory_times,
    },
    math::numerics::math::{sub3, transpose3},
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

    /// Compute the local-orbital basis at every sample from authoritative
    /// spacecraft and reference-body position/velocity series.
    fn basis(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<Vec<Basis3>> {
        let frame_name = frame.axes.to_string();
        let sample_times = resolved_sample_times(frame_ctx)?;
        let spacecraft_states =
            relative_spacecraft_states_at_samples(&frame_name, frame, frame_ctx, &sample_times)?;
        let spacecraft_refs: Vec<&[f64; 6]> = spacecraft_states.iter().collect();
        let rotations =
            axes_rotation_to_j2000_batch(&frame.axes, &sample_times, ctx, Some(&spacecraft_refs))?;
        Ok(rotations.into_iter().map(transpose3).collect())
    }
}

/// Resolve the spacecraft state relative to the reference body at each basis
/// sample. Missing, misaligned, out-of-range, or non-finite series are errors.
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

    let (reference_body, reference_positions) =
        require_reference_positions(frame_name, frame, frame_ctx)?;
    crate::environment::frames::validate_frame_epochs(
        "sample_times",
        sample_times,
        reference_positions.len(),
    )?;
    let reference_velocities =
        resolve_reference_velocities(frame_ctx, reference_body, reference_positions, sample_times)?;

    let frame_times =
        resolve_trajectory_times(frame_states.len(), frame_ctx.frame_defining_times())?;
    let brackets = precompute_brackets(sample_times, &frame_times)?;
    let flat_states = flatten_state_rows(frame_states, 6)?;
    let mut relative_states = Vec::with_capacity(sample_times.len());

    for (index, bracket) in brackets.iter().enumerate() {
        let mut spacecraft_state = [0.0; 6];
        lerp_state(bracket, &flat_states, 6, &mut spacecraft_state);
        let relative_position = sub3(
            [
                spacecraft_state[0],
                spacecraft_state[1],
                spacecraft_state[2],
            ],
            reference_positions[index],
        );
        let relative_velocity = sub3(
            [
                spacecraft_state[3],
                spacecraft_state[4],
                spacecraft_state[5],
            ],
            reference_velocities[index],
        );
        relative_states.push([
            relative_position[0],
            relative_position[1],
            relative_position[2],
            relative_velocity[0],
            relative_velocity[1],
            relative_velocity[2],
        ]);
    }

    Ok(relative_states)
}

fn flatten_state_rows(states: &[Vec<f64>], dimension: usize) -> LeibnizResult<Vec<f64>> {
    let mut flat = Vec::with_capacity(states.len() * dimension);
    for (index, state) in states.iter().enumerate() {
        if state.len() < dimension {
            return Err(LeibnizError::ValueError(format!(
                "frame-defining states[{index}] requires {dimension} position/velocity components"
            )));
        }
        if state[..dimension]
            .iter()
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::ValueError(format!(
                "frame-defining states[{index}] must contain only finite position/velocity components"
            )));
        }
        flat.extend_from_slice(&state[..dimension]);
    }
    Ok(flat)
}
