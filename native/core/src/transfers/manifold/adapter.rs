use crate::errors::{LeibnizError, LeibnizResult};
use crate::events::{SectionHit, SurfaceEvent};
use crate::poincare::synodic::{TrajectorySamples, detect_trajectories};

use super::types::{
    ManifoldConnectionsBranchSpec, ManifoldConnectionsRequest, ManifoldConnectionsSectionSpec,
    TrajectoryTimeDirection,
};

#[derive(Debug, Clone)]
pub(crate) struct SectionData {
    pub points: Vec<[f64; 2]>,
    pub states: Vec<[f64; 6]>,
    pub trajectory_indices: Vec<usize>,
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
    let trajectories = branch
        .trajectories
        .iter()
        .enumerate()
        .map(|(trajectory_index, trajectory)| TrajectorySamples {
            times: &trajectory.times,
            states: &trajectory.states,
            trajectory_index,
        })
        .collect::<Vec<_>>();
    let hits = detect_trajectories(&trajectories, &corrected_surface, section.detection)?;
    section_data_from_hits(&hits)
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

fn section_data_from_hits(hits: &[SectionHit]) -> LeibnizResult<SectionData> {
    let mut points = Vec::with_capacity(hits.len());
    let mut states = Vec::with_capacity(hits.len());
    let mut trajectory_indices = Vec::with_capacity(hits.len());

    for hit in hits {
        let state: [f64; 6] = hit.state.as_slice().try_into().map_err(|_| {
            LeibnizError::validation("synodic section hits for manifold connections must remain 6D")
        })?;
        points.push(hit.point2d);
        states.push(state);
        trajectory_indices.push(hit.trajectory_index);
    }

    Ok(SectionData {
        points,
        states,
        trajectory_indices,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::poincare::synodic::{SampleInterpolation, SynodicDetectionSpec};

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
            trajectories: vec![super::super::types::TrajectoryStateSamples {
                times: vec![0.0, 1.0],
                states: vec![
                    [1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
                    [-1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
                ],
            }],
            time_direction: TrajectoryTimeDirection::Backward,
        };
        let data = extract_branch_section(&branch, &section_spec()).unwrap();
        assert_eq!(data.points.len(), 1);
        assert_eq!(data.trajectory_indices, vec![0]);
    }
}
