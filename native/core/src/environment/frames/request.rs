use super::{Frame, FrameBundle, FrameContext, FrameResult, service::FrameService};
use crate::{
    runtime::context::Context,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub const MAX_FRAME_TIME_SAMPLES: usize = 250_000;
pub const MAX_FRAME_TRAJECTORY_STATES: usize = 250_000;

pub(crate) struct FrameRequest {
    body_ephemeris: FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times: Option<Vec<f64>>,
    trajectory_times: Option<Vec<f64>>,
    reference_states: Option<Vec<Vec<f64>>>,
    reference_times: Option<Vec<f64>>,
}

impl FrameRequest {
    pub(crate) fn new(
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
    pub(crate) fn with_reference(
        mut self,
        states: Option<Vec<Vec<f64>>>,
        times: Option<Vec<f64>>,
    ) -> Self {
        self.reference_states = states;
        self.reference_times = times;
        self
    }

    /// Build a request by resolving body ephemeris from the injected context.
    /// The required bodies are derived from `frame` via
    /// [`Frame::required_body_names`].
    pub(crate) fn from_frame(
        frame: &Frame,
        sample_times: &[f64],
        trajectory_states: Option<Vec<Vec<f64>>>,
        trajectory_times: Option<Vec<f64>>,
        reference_states: Option<Vec<Vec<f64>>>,
        reference_times: Option<Vec<f64>>,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Self> {
        let body_names = frame.required_body_names();
        let name_refs: Vec<&str> = body_names.iter().map(|s| s.as_str()).collect();
        let bundle = ctx
            .bodies()
            .build_frame_bundle(&name_refs, sample_times, ctx)?;
        let req = Self::new(
            bundle,
            trajectory_states,
            Some(sample_times.to_vec()),
            trajectory_times,
        )?;
        Ok(req.with_reference(reference_states, reference_times))
    }

    pub(crate) fn body_names(&self) -> Vec<String> {
        self.body_ephemeris.body_names()
    }

    pub(crate) fn context(&self) -> FrameContext<'_> {
        FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory: super::TrajectoryData {
                trajectory_states: self.trajectory_states.as_deref(),
                sample_times: self.sample_times.as_deref(),
                trajectory_times: self.trajectory_times.as_deref(),
            },
            reference: super::ReferenceData {
                reference_states: self.reference_states.as_deref(),
                reference_times: self.reference_times.as_deref(),
            },
        }
    }

    pub(crate) fn execute(&self, ctx: &Context<'_>, frame: &Frame) -> LeibnizResult<FrameResult> {
        FrameService::execute(ctx, frame, &self.context())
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
