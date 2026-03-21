use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use super::service::FrameService;
use super::{FrameBundle, FrameContext, FrameResult, FrameSpec};

pub const MAX_FRAME_TIME_SAMPLES: usize = 250_000;
pub const MAX_FRAME_TRAJECTORY_STATES: usize = 250_000;
pub const MAX_GROUND_TRACK_TIMES: usize = 250_000;
pub const MAX_GROUND_TRACK_CURVE_POINTS: usize = 721;

pub struct FrameRequest {
    body_ephemeris: FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times: Option<Vec<f64>>,
    trajectory_times: Option<Vec<f64>>,
    reference_states: Option<Vec<Vec<f64>>>,
    reference_times: Option<Vec<f64>>,
}

impl FrameRequest {
    pub fn new(
        body_ephemeris: FrameBundle,
        trajectory_states: Option<Vec<Vec<f64>>>,
        sample_times: Option<Vec<f64>>,
        trajectory_times: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        let body_names = body_ephemeris.body_names();
        let n_times = body_names
            .first()
            .and_then(|name| body_ephemeris.body_positions(name))
            .map_or(0, |positions| positions.len());

        validate_len_limit("sample_times", n_times, MAX_FRAME_TIME_SAMPLES)?;
        if let Some(sample_times) = sample_times.as_ref() {
            validate_len_limit("sample_times", sample_times.len(), MAX_FRAME_TIME_SAMPLES)?;
            if sample_times.len() != n_times {
                return Err(LeibnizError::ValueError(format!(
                    "sample_times length {} does not match ephemeris length {}",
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
        if let (Some(states), Some(traj_times)) =
            (trajectory_states.as_ref(), trajectory_times.as_ref())
        {
            validate_len_limit(
                "trajectory_times",
                traj_times.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            if traj_times.len() != states.len() {
                return Err(LeibnizError::ValueError(format!(
                    "trajectory_times length {} does not match trajectory_states length {}",
                    traj_times.len(),
                    states.len()
                )));
            }
        }

        Ok(Self {
            body_ephemeris,
            trajectory_states,
            sample_times,
            trajectory_times,
            reference_states: None,
            reference_times: None,
        })
    }

    /// Set a separate reference trajectory for frame definition (e.g. LVLH).
    pub fn with_reference(
        mut self,
        states: Option<Vec<Vec<f64>>>,
        times: Option<Vec<f64>>,
    ) -> Self {
        self.reference_states = states;
        self.reference_times = times;
        self
    }

    pub fn body_names(&self) -> Vec<String> {
        self.body_ephemeris.body_names()
    }

    pub fn context(&self) -> FrameContext<'_> {
        FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory_states: self.trajectory_states.as_deref(),
            sample_times: self.sample_times.as_deref(),
            trajectory_times: self.trajectory_times.as_deref(),
            reference_states: self.reference_states.as_deref(),
            reference_times: self.reference_times.as_deref(),
        }
    }

    pub fn execute(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        n_curve_points: usize,
    ) -> LeibnizResult<FrameResult> {
        validate_curve_points(n_curve_points)?;
        FrameService::execute(spice, spec, &self.context(), n_curve_points)
    }
}

pub struct GroundTrackRequest {
    pub body_ephemeris: FrameBundle,
    pub spec: FrameSpec,
    pub n_times: usize,
    pub n_curve_points: usize,
}

impl GroundTrackRequest {
    pub fn execute(self) -> LeibnizResult<Option<super::groundtrack::GroundTrackTerminator>> {
        FrameService::compute_ground_track(self)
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
