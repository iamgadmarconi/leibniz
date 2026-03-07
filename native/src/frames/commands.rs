use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use super::{FrameBundle, FrameContext, FrameResult, FrameSpec, body_inertial, body_rotating, execute_frame};

pub const MAX_FRAME_TIME_SAMPLES: usize = 250_000;
pub const MAX_FRAME_TRAJECTORY_STATES: usize = 250_000;
pub const MAX_GROUND_TRACK_TIMES: usize = 250_000;
pub const MAX_GROUND_TRACK_CURVE_POINTS: usize = 721;

pub struct FrameCommandInput {
    body_ephemeris: FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times_et: Option<Vec<f64>>,
    trajectory_times_et: Option<Vec<f64>>,
}

impl FrameCommandInput {
    pub fn new(
        body_ephemeris: FrameBundle,
        trajectory_states: Option<Vec<Vec<f64>>>,
        sample_times_et: Option<Vec<f64>>,
        trajectory_times_et: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        let body_names = body_ephemeris.body_names();
        let n_times = body_names
            .first()
            .and_then(|name| body_ephemeris.body_positions(name))
            .map_or(0, |positions| positions.len());

        validate_len_limit("sample_times_et", n_times, MAX_FRAME_TIME_SAMPLES)?;
        if let Some(sample_times) = sample_times_et.as_ref() {
            validate_len_limit("sample_times_et", sample_times.len(), MAX_FRAME_TIME_SAMPLES)?;
            if sample_times.len() != n_times {
                return Err(LeibnizError::ValueError(format!(
                    "sample_times_et length {} does not match ephemeris length {}",
                    sample_times.len(),
                    n_times
                )));
            }
        }
        if let Some(states) = trajectory_states.as_ref() {
            validate_len_limit(
                "trajectory_states rows",
                states.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
        }
        if let (Some(states), Some(traj_times)) = (trajectory_states.as_ref(), trajectory_times_et.as_ref()) {
            validate_len_limit(
                "trajectory_times_et",
                traj_times.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            if traj_times.len() != states.len() {
                return Err(LeibnizError::ValueError(format!(
                    "trajectory_times_et length {} does not match trajectory_states length {}",
                    traj_times.len(),
                    states.len()
                )));
            }
        }

        Ok(Self {
            body_ephemeris,
            trajectory_states,
            sample_times_et,
            trajectory_times_et,
        })
    }

    pub fn body_ephemeris(&self) -> &FrameBundle {
        &self.body_ephemeris
    }

    pub fn trajectory_states(&self) -> Option<&[Vec<f64>]> {
        self.trajectory_states.as_deref()
    }

    pub fn sample_times_et(&self) -> Option<&[f64]> {
        self.sample_times_et.as_deref()
    }

    pub fn trajectory_times_et(&self) -> Option<&[f64]> {
        self.trajectory_times_et.as_deref()
    }

    pub fn body_names(&self) -> Vec<String> {
        self.body_ephemeris.body_names()
    }

    pub fn context(&self) -> FrameContext<'_> {
        FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory_states: self.trajectory_states.as_deref(),
            sample_times_et: self.sample_times_et.as_deref(),
            trajectory_times_et: self.trajectory_times_et.as_deref(),
        }
    }

    pub fn execute(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        n_curve_points: usize,
    ) -> LeibnizResult<FrameResult> {
        validate_curve_points(n_curve_points)?;
        execute_frame(spice, spec, &self.context(), n_curve_points)
    }
}

pub struct GroundTrackCommand {
    pub body_ephemeris: FrameBundle,
    pub spec: FrameSpec,
    pub n_times: usize,
    pub n_curve_points: usize,
}

impl GroundTrackCommand {
    pub fn execute(self) -> LeibnizResult<Option<super::groundtrack::GroundTrackTerminator>> {
        validate_len_limit("ground-track n_times", self.n_times, MAX_GROUND_TRACK_TIMES)?;
        validate_curve_points(self.n_curve_points)?;
        Ok(super::groundtrack::compute_ground_track_terminator(
            &self.body_ephemeris,
            &self.spec,
            self.n_times,
            self.n_curve_points,
        ))
    }
}

pub fn transform_positions_flat(
    frame_type: &str,
    positions_flat: &[f64],
    ref_positions_flat: &[f64],
    n_points: usize,
) -> LeibnizResult<Vec<f64>> {
    if positions_flat.len() != n_points * 3 || ref_positions_flat.len() != n_points * 3 {
        return Err(LeibnizError::ValueError(format!(
            "expected {} elements (n_points={} * 3), got positions={} ref={}",
            n_points * 3,
            n_points,
            positions_flat.len(),
            ref_positions_flat.len()
        )));
    }

    let normalized = super::normalize_frame_type(frame_type);
    match normalized.as_str() {
        super::FRAME_SUN_INERTIAL => Ok(positions_flat.to_vec()),
        super::FRAME_BODY_INERTIAL => Ok(body_inertial(positions_flat, ref_positions_flat, n_points)),
        super::FRAME_BODY_ORBITAL_ROTATING => {
            Ok(body_rotating(positions_flat, ref_positions_flat, n_points))
        }
        _ => Err(LeibnizError::ValueError(format!(
            "unknown frame_type '{}', expected sun_inertial|body_inertial|body_orbital_rotating",
            normalized
        ))),
    }
}

pub fn validate_len_limit(label: &str, len: usize, max: usize) -> LeibnizResult<()> {
    if len > max {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {} exceeds the supported limit of {}",
            len, max
        )));
    }
    Ok(())
}

pub fn validate_curve_points(n_curve_points: usize) -> LeibnizResult<()> {
    if !(2..=MAX_GROUND_TRACK_CURVE_POINTS).contains(&n_curve_points) {
        return Err(LeibnizError::ValueError(format!(
            "n_curve_points must be in 2..={MAX_GROUND_TRACK_CURVE_POINTS}"
        )));
    }
    Ok(())
}
