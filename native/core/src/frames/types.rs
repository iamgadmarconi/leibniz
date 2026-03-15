use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};

use super::groundtrack;

#[derive(Clone, Debug, PartialEq)]
pub struct FrameBody {
    pub name: String,
    pub positions: Vec<[f64; 3]>,
    pub velocities: Option<Vec<[f64; 3]>>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FrameBundle {
    bodies: Vec<FrameBody>,
    index_by_name: HashMap<String, usize>,
}

impl FrameBundle {
    pub fn new(bodies: Vec<FrameBody>) -> LeibnizResult<Self> {
        let mut index_by_name = HashMap::with_capacity(bodies.len());
        for (idx, body) in bodies.iter().enumerate() {
            let normalized = body.name.trim().to_ascii_lowercase();
            if normalized.is_empty() {
                return Err(LeibnizError::ValueError(
                    "frame bundle body names must be non-empty".into(),
                ));
            }
            if let Some(ref vel) = body.velocities {
                if vel.len() != body.positions.len() {
                    return Err(LeibnizError::ValueError(format!(
                        "frame bundle body '{}' velocities length {} does not match positions length {}",
                        body.name,
                        vel.len(),
                        body.positions.len()
                    )));
                }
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

    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    pub fn bodies(&self) -> &[FrameBody] {
        &self.bodies
    }

    pub fn body_names(&self) -> Vec<String> {
        self.bodies.iter().map(|body| body.name.clone()).collect()
    }

    pub fn body_positions(&self, body_name: &str) -> Option<&[[f64; 3]]> {
        let idx = *self.index_by_name.get(&body_name.to_ascii_lowercase())?;
        Some(self.bodies[idx].positions.as_slice())
    }

    pub fn body_velocities(&self, body_name: &str) -> Option<&[[f64; 3]]> {
        let idx = *self.index_by_name.get(&body_name.to_ascii_lowercase())?;
        self.bodies[idx].velocities.as_deref()
    }
}

#[derive(Clone, Debug)]
pub struct FrameContext<'a> {
    pub body_ephemeris: &'a FrameBundle,
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub sample_times_et: Option<&'a [f64]>,
    pub trajectory_times_et: Option<&'a [f64]>,
}

#[derive(Clone, Debug)]
pub struct FrameResult {
    pub body_ephemeris: FrameBundle,
    pub trajectory_states: Option<Vec<Vec<f64>>>,
    pub ground_track_terminator: Option<groundtrack::GroundTrackTerminator>,
}

pub(crate) fn resolve_body_positions<'a>(
    body_ephemeris: &'a FrameBundle,
    body_name: &str,
) -> Option<&'a [[f64; 3]]> {
    body_ephemeris.body_positions(body_name)
}
