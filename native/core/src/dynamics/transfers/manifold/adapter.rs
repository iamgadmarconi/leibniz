use super::types::{
    ManifoldConnectionsBranchSpec, ManifoldConnectionsRequest, ManifoldConnectionsSectionSpec,
    TrajectoryTimeDirection,
};
use crate::{
    dynamics::{
        events::{SectionHit, SurfaceEvent},
        poincare::synodic::{TrajectorySamples, detect_trajectories},
        trajectory::Trajectory,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone)]
pub(crate) struct SectionData {
    pub points: Vec<[f64; 2]>,
    pub states: Vec<[f64; 6]>,
    pub times: Vec<f64>,
    pub frame_names: Vec<String>,
    pub trajectory_indices: Vec<usize>,
}

#[derive(Debug, Clone)]
struct PreparedTrajectorySamples {
    times: Vec<f64>,
    states: Vec<[f64; 6]>,
    trajectory_index: usize,
}

pub(crate) fn extract_sections(
    request: &ManifoldConnectionsRequest,
) -> LeibnizResult<(SectionData, SectionData)> {
    Ok((
        extract_branch_section(&request.spec.source, &request.spec.section)?,
        extract_branch_section(&request.spec.target, &request.spec.section)?,
    ))
}

fn extract_branch_section(
    branch: &ManifoldConnectionsBranchSpec,
    section: &ManifoldConnectionsSectionSpec,
) -> LeibnizResult<SectionData> {
    let corrected_surface = surface_with_direction(
        &section.surface,
        corrected_direction(section.surface.direction(), branch.time_direction),
    );
    let prepared = branch
        .trajectories
        .iter()
        .enumerate()
        .map(|(trajectory_index, trajectory)| {
            prepare_trajectory_samples(trajectory, trajectory_index)
        })
        .collect::<LeibnizResult<Vec<_>>>()?;
    let trajectories = prepared
        .iter()
        .map(|trajectory| TrajectorySamples {
            times: &trajectory.times,
            states: &trajectory.states,
            trajectory_index: trajectory.trajectory_index,
        })
        .collect::<Vec<_>>();
    let hits = detect_trajectories(&trajectories, &corrected_surface, section.detection)?;
    section_data_from_hits(&hits, branch)
}

fn prepare_trajectory_samples(
    trajectory: &Trajectory,
    trajectory_index: usize,
) -> LeibnizResult<PreparedTrajectorySamples> {
    let mut states = Vec::with_capacity(trajectory.n_points());
    for index in 0..trajectory.n_points() {
        let state = trajectory.typed_state_at_index(index)?;
        let (position, velocity) = state.translational_components()?;
        states.push([
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ]);
    }
    Ok(PreparedTrajectorySamples {
        times: trajectory.times().to_vec(),
        states,
        trajectory_index,
    })
}

fn corrected_direction(
    direction: Option<i8>,
    time_direction: TrajectoryTimeDirection,
) -> Option<i8> {
    match (direction, time_direction) {
        (Some(value), TrajectoryTimeDirection::Backward) => Some(-value),
        _ => direction,
    }
}

fn surface_with_direction(surface: &SurfaceEvent, direction: Option<i8>) -> SurfaceEvent {
    match surface {
        SurfaceEvent::Plane {
            component, value, ..
        } => SurfaceEvent::Plane {
            component: *component,
            value: *value,
            direction,
        },
        SurfaceEvent::AffinePlane { normal, offset, .. } => SurfaceEvent::AffinePlane {
            normal: normal.clone(),
            offset: *offset,
            direction,
        },
        SurfaceEvent::Sphere { radius, .. } => SurfaceEvent::Sphere {
            radius: *radius,
            direction,
        },
    }
}

fn section_data_from_hits(
    hits: &[SectionHit],
    branch: &ManifoldConnectionsBranchSpec,
) -> LeibnizResult<SectionData> {
    let mut points = Vec::with_capacity(hits.len());
    let mut states = Vec::with_capacity(hits.len());
    let mut times = Vec::with_capacity(hits.len());
    let mut frame_names = Vec::with_capacity(hits.len());
    let mut trajectory_indices = Vec::with_capacity(hits.len());

    for hit in hits {
        let state: [f64; 6] = hit.state.as_slice().try_into().map_err(|_| {
            LeibnizError::validation("synodic section hits for manifold connections must remain 6D")
        })?;
        let trajectory = branch
            .trajectories
            .get(hit.trajectory_index)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "section hit references missing trajectory index {}",
                    hit.trajectory_index
                ))
            })?;
        points.push(hit.point2d);
        states.push(state);
        times.push(hit.time);
        frame_names.push(trajectory.frame().to_string());
        trajectory_indices.push(hit.trajectory_index);
    }

    Ok(SectionData {
        points,
        states,
        times,
        frame_names,
        trajectory_indices,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            poincare::synodic::{SampleInterpolation, SynodicDetectionSpec},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
    };

    fn trajectory(times: [f64; 2], states: [[f64; 6]; 2]) -> Trajectory {
        let mut flat = Vec::with_capacity(12);
        for state in states {
            flat.extend_from_slice(&state);
        }
        Trajectory::new(
            times.to_vec(),
            flat,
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

    fn section_spec() -> ManifoldConnectionsSectionSpec {
        ManifoldConnectionsSectionSpec {
            surface: SurfaceEvent::AffinePlane {
                normal: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                offset: 0.0,
                direction: Some(1),
            },
            labels: ("y".into(), "vy".into()),
            detection: SynodicDetectionSpec {
                projection: [1, 4],
                interpolation: SampleInterpolation::Linear,
                ..Default::default()
            },
        }
    }

    #[test]
    fn flips_direction_for_backward_branches() {
        let branch = ManifoldConnectionsBranchSpec {
            trajectories: vec![trajectory(
                [0.0, 1.0],
                [
                    [1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
                    [-1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
                ],
            )],
            time_direction: TrajectoryTimeDirection::Backward,
        };
        let data = extract_branch_section(&branch, &section_spec()).unwrap();
        assert_eq!(data.points.len(), 1);
        assert_eq!(data.trajectory_indices, vec![0]);
    }
}
