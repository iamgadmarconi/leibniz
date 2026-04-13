use crate::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        events::SurfaceEvent,
        poincare::synodic::SynodicDetectionSpec,
        trajectory::Trajectory,
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            require_all_finite, require_finite, require_positive_finite,
            require_strictly_increasing,
        },
    },
};

const STATE_DIM: usize = 6;
const MAX_BRANCH_TRAJECTORIES: usize = 100_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrajectoryTimeDirection {
    Forward,
    Backward,
}

#[derive(Debug, Clone)]
pub struct ManifoldConnectionsBranchSpec {
    pub trajectories: Vec<Trajectory>,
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
            validate_branch_trajectory(trajectory)?;
        }
        Ok(())
    }
}

fn validate_branch_trajectory(trajectory: &Trajectory) -> LeibnizResult<()> {
    if trajectory.n_points() < 2 {
        return Err(LeibnizError::validation(
            "each trajectory must contain at least two samples",
        ));
    }
    require_all_finite(trajectory.times(), "trajectory times")?;
    require_strictly_increasing(trajectory.times(), "trajectory times")?;
    if trajectory.dim() != STATE_DIM {
        return Err(LeibnizError::validation(
            "manifold-connection trajectories must remain 6D translational histories",
        ));
    }
    if trajectory.metadata().state_layout != StateLayout::Translational6 {
        return Err(LeibnizError::validation(
            "manifold-connection trajectories must use Translational6 layout",
        ));
    }
    if trajectory.units() != UnitSystem::Nondimensional {
        return Err(LeibnizError::validation(
            "manifold-connection trajectories must remain nondimensional",
        ));
    }
    if !trajectory.frame().is_synodic() {
        return Err(LeibnizError::validation(
            "manifold-connection trajectories must stay in a CR3BP synodic frame",
        ));
    }
    for index in 0..trajectory.n_points() {
        let state = trajectory.typed_state_at_index(index)?;
        let (position, velocity) = state.translational_components()?;
        let flat_state = [
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ];
        require_all_finite(&flat_state, "trajectory states")?;
    }
    Ok(())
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
            eps2d: 0.1,
            n_workers: Some(1),
        }
    }
}

impl ManifoldConnectionsOptions {
    fn validate(self) -> LeibnizResult<()> {
        require_positive_finite(self.delta_v_tol, "delta_v_tol")?;
        if !self.ballistic_tol.is_finite()
            || self.ballistic_tol <= 0.0
            || self.ballistic_tol > self.delta_v_tol
        {
            return Err(LeibnizError::validation(
                "ballistic_tol must be finite, > 0, and <= delta_v_tol",
            ));
        }
        require_positive_finite(self.eps2d, "eps2d")?;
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
            require_finite(*value, "section plane offset")?;
        }
        SurfaceEvent::AffinePlane { normal, offset, .. } => {
            if normal.len() != STATE_DIM {
                return Err(LeibnizError::validation(
                    "affine section normal must have length 6",
                ));
            }
            require_all_finite(normal, "affine section data")?;
            require_finite(*offset, "affine section data")?;
        }
        SurfaceEvent::Sphere { radius, .. } => {
            require_positive_finite(*radius, "sphere section radius")?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
    };

    fn sample_trajectory() -> Trajectory {
        Trajectory::new(
            vec![0.0, 1.0],
            vec![-1.0, 2.0, 0.0, 0.0, 3.0, 0.0, 1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
            6,
            Frame::cr3bp_synodic("earth", "moon"),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("test trajectory should build")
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
