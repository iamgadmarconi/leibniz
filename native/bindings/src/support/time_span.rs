//! SINGLE HOME for the trajectory default-time-span rule at the python
//! boundary (FROZEN time convention: absolute TDB `et` seconds past
//! J2000).
//!
//! Trajectory sample times are RELATIVE to `metadata().epoch_et` when
//! that anchor is set; the default `time_span` of every analysis entry
//! point (access, comms) is the trajectory's absolute span
//! `(epoch_et + t_first, epoch_et + t_last)` — or the raw sample span
//! when no anchor is recorded. Keeping the rule here (instead of one
//! copy per module) means a change to the epoch anchoring cannot update
//! one call path and leave access and comms defaults disagreeing.

use native_core::dynamics::trajectory::Trajectory;
use pyo3::{PyResult, exceptions::PyValueError};

/// Absolute `(start_et_s, end_et_s)` span of a trajectory: sample times
/// offset by `metadata().epoch_et` when set. Errors on an empty
/// trajectory (no samples means no derivable default span).
pub(crate) fn absolute_time_span(trajectory: &Trajectory) -> PyResult<(f64, f64)> {
    let times = trajectory.times();
    if times.is_empty() {
        return Err(PyValueError::new_err(
            "trajectory has no samples: cannot derive a default time_span",
        ));
    }
    Ok(match trajectory.metadata().epoch_et {
        Some(epoch_et) => (epoch_et + times[0], epoch_et + times[times.len() - 1]),
        None => (times[0], times[times.len() - 1]),
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    };

    use super::absolute_time_span;

    /// Two-sample translational trajectory with an optional epoch anchor.
    fn trajectory(epoch_et: Option<f64>) -> Trajectory {
        let times = vec![10.0, 110.0];
        let states = vec![
            7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, //
            7000.0, 750.0, 0.0, 0.0, 7.5, 0.0,
        ];
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et,
            state_layout: StateLayout::Translational6,
            accepted_steps: 2,
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .expect("test trajectory builds")
    }

    /// FROZEN epoch-anchoring rule: with `epoch_et` set the span is
    /// offset by it; without an anchor the raw sample span is returned.
    /// This single home is shared by the access AND comms default-span
    /// call paths (modules/analysis/access.rs, modules/comms/compute.rs).
    #[test]
    fn span_is_epoch_anchored_when_metadata_carries_an_epoch() {
        let anchored = absolute_time_span(&trajectory(Some(500.0))).expect("span derives");
        assert_eq!(anchored, (510.0, 610.0));

        let raw = absolute_time_span(&trajectory(None)).expect("span derives");
        assert_eq!(raw, (10.0, 110.0));
    }
}
