use std::collections::HashMap;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FrameBody {
    pub name: String,
    pub positions: Vec<[f64; 3]>,
    pub velocities: Option<Vec<[f64; 3]>>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FrameBundle {
    bodies: Vec<FrameBody>,
    index_by_name: HashMap<String, usize>,
}

impl FrameBundle {
    pub(crate) fn new(bodies: Vec<FrameBody>) -> LeibnizResult<Self> {
        let mut index_by_name = HashMap::with_capacity(bodies.len());
        for (idx, body) in bodies.iter().enumerate() {
            let normalized = body.name.trim().to_ascii_lowercase();
            if normalized.is_empty() {
                return Err(LeibnizError::ValueError(
                    "frame bundle body names must be non-empty".into(),
                ));
            }
            if let Some(ref vel) = body.velocities
                && vel.len() != body.positions.len()
            {
                return Err(LeibnizError::ValueError(format!(
                    "frame bundle body '{}' velocities length {} does not match positions length {}",
                    body.name,
                    vel.len(),
                    body.positions.len()
                )));
            }
            if index_by_name.insert(normalized, idx).is_some() {
                return Err(LeibnizError::ValueError(format!(
                    "duplicate frame bundle body '{}'",
                    body.name
                )));
            }
        }
        Ok(Self {
            bodies,
            index_by_name,
        })
    }

    pub(crate) fn len(&self) -> usize {
        self.bodies.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }

    pub(crate) fn bodies(&self) -> &[FrameBody] {
        &self.bodies
    }

    pub(crate) fn body_names(&self) -> Vec<String> {
        self.bodies.iter().map(|body| body.name.clone()).collect()
    }

    pub(crate) fn body_positions(&self, body_name: &str) -> Option<&[[f64; 3]]> {
        let idx = *self.index_by_name.get(&body_name.to_ascii_lowercase())?;
        Some(self.bodies[idx].positions.as_slice())
    }

    pub(crate) fn body_velocities(&self, body_name: &str) -> Option<&[[f64; 3]]> {
        let idx = *self.index_by_name.get(&body_name.to_ascii_lowercase())?;
        self.bodies[idx].velocities.as_deref()
    }
}

/// Trajectory state data to be transformed.
#[derive(Clone, Debug)]
pub(crate) struct TrajectoryData<'a> {
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub sample_times: Option<&'a [f64]>,
    pub trajectory_times: Option<&'a [f64]>,
}

/// Reference data for the frame origin.
#[derive(Clone, Debug)]
pub(crate) struct ReferenceData<'a> {
    pub reference_states: Option<&'a [Vec<f64>]>,
    pub reference_times: Option<&'a [f64]>,
}

/// Combined context. FrameBundle stays at top level (used by all engines).
#[derive(Clone, Debug)]
pub(crate) struct FrameContext<'a> {
    pub body_ephemeris: &'a FrameBundle,
    pub trajectory: TrajectoryData<'a>,
    pub reference: ReferenceData<'a>,
}

impl<'a> FrameContext<'a> {
    /// Returns the trajectory that defines the frame orientation.
    /// Falls back to `trajectory_states` when no explicit reference is set.
    pub(crate) fn frame_defining_states(&self) -> Option<&'a [Vec<f64>]> {
        self.reference
            .reference_states
            .or(self.trajectory.trajectory_states)
    }

    /// Returns the time array for the frame-defining trajectory.
    pub(crate) fn frame_defining_times(&self) -> Option<&'a [f64]> {
        self.reference
            .reference_times
            .or(self.trajectory.trajectory_times)
    }
}

#[derive(Clone, Debug)]
pub(crate) struct FrameResult {
    pub body_ephemeris: FrameBundle,
    pub trajectory_states: Option<Vec<Vec<f64>>>,
}

pub(crate) fn resolve_body_positions<'a>(
    body_ephemeris: &'a FrameBundle,
    body_name: &str,
) -> Option<&'a [[f64; 3]]> {
    body_ephemeris.body_positions(body_name)
}
