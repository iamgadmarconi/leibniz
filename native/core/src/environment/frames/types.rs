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

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: build a minimal FrameBundle for tests.
    fn minimal_bundle() -> FrameBundle {
        FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: vec![[1.0, 0.0, 0.0]],
            velocities: None,
        }])
        .unwrap()
    }

    // ------------------------------------------------------------------
    // FrameContext construction
    // ------------------------------------------------------------------

    #[test]
    fn frame_context_with_all_none_optional_fields() {
        let bundle = minimal_bundle();
        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };
        assert!(ctx.trajectory.trajectory_states.is_none());
        assert!(ctx.reference.reference_states.is_none());
    }

    #[test]
    fn frame_context_with_trajectory_and_reference_data() {
        let bundle = minimal_bundle();
        let traj = vec![vec![1.0, 2.0, 3.0, 0.1, 0.2, 0.3]];
        let traj_times = [0.0];
        let ref_states = vec![vec![4.0, 5.0, 6.0, 0.4, 0.5, 0.6]];
        let ref_times = [10.0];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&traj),
                sample_times: Some(&traj_times),
                trajectory_times: Some(&traj_times),
            },
            reference: ReferenceData {
                reference_states: Some(&ref_states),
                reference_times: Some(&ref_times),
            },
        };

        assert_eq!(ctx.trajectory.trajectory_states.unwrap().len(), 1);
        assert_eq!(ctx.reference.reference_states.unwrap().len(), 1);
        assert_eq!(ctx.trajectory.sample_times.unwrap()[0], 0.0);
        assert_eq!(ctx.reference.reference_times.unwrap()[0], 10.0);
    }

    // ------------------------------------------------------------------
    // frame_defining_states()
    // ------------------------------------------------------------------

    #[test]
    fn frame_defining_states_prefers_reference_over_trajectory() {
        let bundle = minimal_bundle();
        let traj = vec![vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let refs = vec![vec![9.0, 8.0, 7.0, 0.0, 0.0, 0.0]];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&traj),
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: Some(&refs),
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_states().unwrap();
        assert_eq!(
            defining[0][0], 9.0,
            "should return reference_states when set"
        );
    }

    #[test]
    fn frame_defining_states_falls_back_to_trajectory() {
        let bundle = minimal_bundle();
        let traj = vec![vec![1.0, 2.0, 3.0, 0.0, 0.0, 0.0]];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&traj),
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_states().unwrap();
        assert_eq!(
            defining[0][0], 1.0,
            "should return trajectory_states when reference is None"
        );
    }

    #[test]
    fn frame_defining_states_returns_none_when_both_absent() {
        let bundle = minimal_bundle();
        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };
        assert!(ctx.frame_defining_states().is_none());
    }

    // ------------------------------------------------------------------
    // frame_defining_times()
    // ------------------------------------------------------------------

    #[test]
    fn frame_defining_times_prefers_reference_over_trajectory() {
        let bundle = minimal_bundle();
        let traj_times = [0.0, 1.0];
        let ref_times = [100.0, 200.0];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: Some(&traj_times),
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: Some(&ref_times),
            },
        };

        let defining = ctx.frame_defining_times().unwrap();
        assert_eq!(defining[0], 100.0, "should return reference_times when set");
    }

    #[test]
    fn frame_defining_times_falls_back_to_trajectory() {
        let bundle = minimal_bundle();
        let traj_times = [5.0, 10.0];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: Some(&traj_times),
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_times().unwrap();
        assert_eq!(
            defining[0], 5.0,
            "should return trajectory_times when reference is None"
        );
    }

    #[test]
    fn frame_defining_times_returns_none_when_both_absent() {
        let bundle = minimal_bundle();
        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };
        assert!(ctx.frame_defining_times().is_none());
    }

    // ------------------------------------------------------------------
    // Edge cases: empty and single-element data
    // ------------------------------------------------------------------

    #[test]
    fn frame_defining_states_with_empty_slices() {
        let bundle = minimal_bundle();
        let empty_states: Vec<Vec<f64>> = vec![];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&empty_states),
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_states().unwrap();
        assert!(defining.is_empty(), "empty slice should still be Some");
    }

    #[test]
    fn frame_defining_times_with_single_element() {
        let bundle = minimal_bundle();
        let single_time = [42.0];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: Some(&single_time),
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_times().unwrap();
        assert_eq!(defining.len(), 1);
        assert_eq!(defining[0], 42.0);
    }

    #[test]
    fn frame_defining_states_single_element_reference_overrides_multi_trajectory() {
        let bundle = minimal_bundle();
        let traj = vec![
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![3.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        let refs = vec![vec![99.0, 0.0, 0.0, 0.0, 0.0, 0.0]];

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&traj),
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: Some(&refs),
                reference_times: None,
            },
        };

        let defining = ctx.frame_defining_states().unwrap();
        assert_eq!(
            defining.len(),
            1,
            "reference with 1 element should override trajectory with 3"
        );
        assert_eq!(defining[0][0], 99.0);
    }
}
