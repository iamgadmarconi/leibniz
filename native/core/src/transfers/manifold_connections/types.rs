use crate::errors::{LeibnizError, LeibnizResult};
use crate::events::SurfaceEvent;
use crate::poincare::synodic::SynodicDetectionSpec;

const STATE_DIM: usize = 6;
const MAX_BRANCH_TRAJECTORIES: usize = 100_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrajectoryTimeDirection {
    Forward,
    Backward,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrajectoryStateSamples {
    pub times: Vec<f64>,
    pub states: Vec<[f64; STATE_DIM]>,
}

impl TrajectoryStateSamples {
    fn validate(&self) -> LeibnizResult<()> {
        if self.times.len() != self.states.len() {
            return Err(LeibnizError::validation(
                "trajectory times and states must have the same length",
            ));
        }
        if self.times.len() < 2 {
            return Err(LeibnizError::validation(
                "each trajectory must contain at least two samples",
            ));
        }
        for window in self.times.windows(2) {
            if !window[0].is_finite() || !window[1].is_finite() || window[1] <= window[0] {
                return Err(LeibnizError::validation(
                    "trajectory times must be finite and strictly increasing",
                ));
            }
        }
        if self.states.iter().flatten().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "trajectory states must contain only finite values",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ManifoldConnectionsBranchSpec {
    pub trajectories: Vec<TrajectoryStateSamples>,
    pub time_direction: TrajectoryTimeDirection,
}

impl ManifoldConnectionsBranchSpec {
    fn validate(&self) -> LeibnizResult<()> {
        if self.trajectories.is_empty() || self.trajectories.len() > MAX_BRANCH_TRAJECTORIES {
            return Err(LeibnizError::validation(format!(
                "branch must contain between 1 and {MAX_BRANCH_TRAJECTORIES} trajectories"
            )));
        }
        for trajectory in &self.trajectories {
            trajectory.validate()?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct ManifoldConnectionsSectionSpec {
    pub surface: SurfaceEvent,
    pub labels: (String, String),
    pub detection: SynodicDetectionSpec,
}

impl ManifoldConnectionsSectionSpec {
    fn validate(&self) -> LeibnizResult<()> {
        self.detection.validate()?;
        if self.labels.0.trim().is_empty() || self.labels.1.trim().is_empty() {
            return Err(LeibnizError::validation(
                "section labels must be non-empty strings",
            ));
        }
        validate_surface(&self.surface)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ManifoldConnectionsOptions {
    pub delta_v_tol: f64,
    pub ballistic_tol: f64,
    pub eps2d: f64,
    pub n_workers: Option<usize>,
}

impl Default for ManifoldConnectionsOptions {
    fn default() -> Self {
        Self {
            delta_v_tol: 1.0e-3,
            ballistic_tol: 1.0e-8,
            eps2d: 1.0e-4,
            n_workers: Some(1),
        }
    }
}

impl ManifoldConnectionsOptions {
    fn validate(self) -> LeibnizResult<()> {
        if !self.delta_v_tol.is_finite() || self.delta_v_tol <= 0.0 {
            return Err(LeibnizError::validation(
                "delta_v_tol must be finite and > 0",
            ));
        }
        if !self.ballistic_tol.is_finite()
            || self.ballistic_tol <= 0.0
            || self.ballistic_tol > self.delta_v_tol
        {
            return Err(LeibnizError::validation(
                "ballistic_tol must be finite, > 0, and <= delta_v_tol",
            ));
        }
        if !self.eps2d.is_finite() || self.eps2d <= 0.0 {
            return Err(LeibnizError::validation("eps2d must be finite and > 0"));
        }
        if let Some(n_workers) = self.n_workers
            && n_workers == 0
        {
            return Err(LeibnizError::validation(
                "n_workers must be >= 1 when provided",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct ManifoldConnectionsSpec {
    pub source: ManifoldConnectionsBranchSpec,
    pub target: ManifoldConnectionsBranchSpec,
    pub section: ManifoldConnectionsSectionSpec,
    pub options: ManifoldConnectionsOptions,
}

impl ManifoldConnectionsSpec {
    pub fn validate(&self) -> LeibnizResult<()> {
        self.source.validate()?;
        self.target.validate()?;
        self.section.validate()?;
        self.options.validate()?;
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub(crate) struct ManifoldConnectionsRequest {
    pub spec: ManifoldConnectionsSpec,
}

impl ManifoldConnectionsRequest {
    pub fn from_spec(spec: ManifoldConnectionsSpec) -> LeibnizResult<Self> {
        let request = Self { spec };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.spec.validate()
    }
}

fn validate_surface(surface: &SurfaceEvent) -> LeibnizResult<()> {
    let direction = surface.direction();
    if !matches!(direction, None | Some(1) | Some(-1)) {
        return Err(LeibnizError::validation(
            "section surface direction must be one of {-1, 1} when provided",
        ));
    }
    match surface {
        SurfaceEvent::Plane {
            component, value, ..
        } => {
            if *component >= STATE_DIM {
                return Err(LeibnizError::validation(
                    "section plane component must be in 0..6",
                ));
            }
            if !value.is_finite() {
                return Err(LeibnizError::validation(
                    "section plane offset must be finite",
                ));
            }
        }
        SurfaceEvent::AffinePlane { normal, offset, .. } => {
            if normal.len() != STATE_DIM {
                return Err(LeibnizError::validation(
                    "affine section normal must have length 6",
                ));
            }
            if normal.iter().any(|value| !value.is_finite()) || !offset.is_finite() {
                return Err(LeibnizError::validation(
                    "affine section data must contain only finite values",
                ));
            }
        }
        SurfaceEvent::Sphere { radius, .. } => {
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(LeibnizError::validation(
                    "sphere section radius must be finite and > 0",
                ));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_trajectory() -> TrajectoryStateSamples {
        TrajectoryStateSamples {
            times: vec![0.0, 1.0],
            states: vec![
                [-1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
                [1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
            ],
        }
    }

    #[test]
    fn rejects_invalid_affine_section_dimension() {
        let spec = ManifoldConnectionsSpec {
            source: ManifoldConnectionsBranchSpec {
                trajectories: vec![sample_trajectory()],
                time_direction: TrajectoryTimeDirection::Forward,
            },
            target: ManifoldConnectionsBranchSpec {
                trajectories: vec![sample_trajectory()],
                time_direction: TrajectoryTimeDirection::Backward,
            },
            section: ManifoldConnectionsSectionSpec {
                surface: SurfaceEvent::AffinePlane {
                    normal: vec![1.0, 0.0],
                    offset: 0.0,
                    direction: Some(1),
                },
                labels: ("y".into(), "vy".into()),
                detection: SynodicDetectionSpec::default(),
            },
            options: ManifoldConnectionsOptions::default(),
        };
        let err = spec.validate().expect_err("section should be rejected");
        assert!(err.to_string().contains("length 6"));
    }
}
