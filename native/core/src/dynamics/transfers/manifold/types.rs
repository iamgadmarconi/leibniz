use crate::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        events::SurfaceEvent,
        poincare::synodic::SynodicDetectionSpec,
        trajectory::Trajectory,
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_all_finite, require_positive_finite, require_strictly_increasing},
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
    pub projection_labels: (String, String),
    pub detection: SynodicDetectionSpec,
}

impl ManifoldConnectionsSectionSpec {
    pub(crate) fn new(
        surface: SurfaceEvent,
        projection_labels: (String, String),
        detection: SynodicDetectionSpec,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            surface,
            projection_labels,
            detection,
        };
        spec.validate()?;
        Ok(spec)
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.detection.validate()?;
        if self.projection_labels.0.trim().is_empty() || self.projection_labels.1.trim().is_empty()
        {
            return Err(LeibnizError::validation(
                "section projection labels must be non-empty strings",
            ));
        }
        if self.surface.expected_dim() != STATE_DIM {
            return Err(LeibnizError::dimension_mismatch(
                "manifold-connection section surface",
                STATE_DIM,
                self.surface.expected_dim(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ManifoldConnectionsOptions {
    pub delta_v_tol: f64,
    pub ballistic_tol: f64,
    pub eps2d: f64,
}

impl Default for ManifoldConnectionsOptions {
    fn default() -> Self {
        Self {
            delta_v_tol: 1.0e-3,
            ballistic_tol: 1.0e-8,
            eps2d: 0.1,
        }
    }
}

impl ManifoldConnectionsOptions {
    pub(crate) fn new(delta_v_tol: f64, ballistic_tol: f64, eps2d: f64) -> LeibnizResult<Self> {
        let options = Self {
            delta_v_tol,
            ballistic_tol,
            eps2d,
        };
        options.validate()?;
        Ok(options)
    }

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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            events::StateProjection2,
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
    fn rejects_section_surface_for_the_wrong_state_dimension() {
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
                surface: SurfaceEvent::plane(2, 0, 0.0).unwrap(),
                projection_labels: ("y".into(), "vy".into()),
                detection: SynodicDetectionSpec::new(StateProjection2::new(6, [1, 4]).unwrap())
                    .unwrap(),
            },
            options: ManifoldConnectionsOptions::default(),
        };
        let err = spec.validate().expect_err("section should be rejected");
        assert!(err.to_string().contains("expected 6, got 2"));
    }
}
