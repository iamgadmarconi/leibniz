use super::{Frame, FrameBundle, FrameContext};
use crate::runtime::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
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
        let sample_times = sample_times.ok_or_else(|| {
            LeibnizError::ValueError(
                "sample_times must be supplied explicitly with frame ephemeris".into(),
            )
        })?;
        let n_times = sample_times.len();
        validate_len_limit("sample_times", n_times, MAX_FRAME_TIME_SAMPLES)?;
        super::validate_frame_epochs("sample_times", &sample_times, n_times)?;
        for body in body_ephemeris.bodies() {
            if body.positions.len() != n_times {
                return Err(LeibnizError::ValueError(format!(
                    "frame body '{}' position count {} does not match sample_times count {n_times}",
                    body.name,
                    body.positions.len()
                )));
            }
        }
        validate_optional_state_series(
            "trajectory",
            trajectory_states.as_deref(),
            trajectory_times.as_deref(),
        )?;

        Ok(Self {
            body_ephemeris,
            trajectory_states,
            sample_times: Some(sample_times),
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
    ) -> LeibnizResult<Self> {
        validate_optional_state_series("reference", states.as_deref(), times.as_deref())?;
        self.reference_states = states;
        self.reference_times = times;
        Ok(self)
    }

    /// Build a request by resolving body ephemeris from the injected context.
    /// The required bodies are derived from `frame` via
    /// [`Frame::required_body_keys`].
    pub(crate) fn from_frame(
        frame: &Frame,
        sample_times: &[f64],
        trajectory_states: Option<Vec<Vec<f64>>>,
        trajectory_times: Option<Vec<f64>>,
        reference_states: Option<Vec<Vec<f64>>>,
        reference_times: Option<Vec<f64>>,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Self> {
        let body_keys = frame.required_body_keys();
        let bundle = ctx
            .bodies()
            .build_frame_bundle(&body_keys, sample_times, ctx)?;
        let req = Self::new(
            bundle,
            trajectory_states,
            Some(sample_times.to_vec()),
            trajectory_times,
        )?;
        req.with_reference(reference_states, reference_times)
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
}

pub(super) fn validate_optional_state_series(
    label: &str,
    states: Option<&[Vec<f64>]>,
    times: Option<&[f64]>,
) -> LeibnizResult<()> {
    match (states, times) {
        (None, None) => Ok(()),
        (Some(states), Some(times)) => {
            if states.is_empty() {
                return Err(LeibnizError::ValueError(format!(
                    "{label}_states must contain at least one sample"
                )));
            }
            validate_len_limit(
                &format!("{label}_states rows"),
                states.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            validate_len_limit(
                &format!("{label}_times"),
                times.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            super::validate_frame_epochs(&format!("{label}_times"), times, states.len())?;
            for (index, state) in states.iter().enumerate() {
                if state.len() < 3 {
                    return Err(LeibnizError::ValueError(format!(
                        "{label}_states[{index}] requires at least three position components"
                    )));
                }
                if state.iter().any(|component| !component.is_finite()) {
                    return Err(LeibnizError::ValueError(format!(
                        "{label}_states[{index}] must contain only finite values"
                    )));
                }
            }
            Ok(())
        }
        (Some(_), None) => Err(LeibnizError::ValueError(format!(
            "{label}_times must be supplied explicitly with {label}_states"
        ))),
        (None, Some(_)) => Err(LeibnizError::ValueError(format!(
            "{label}_states must be supplied with {label}_times"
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
