use crate::errors::LeibnizResult;
use crate::transfers::registry::TransferStrategyId;
use crate::transfers::types::TransferResult;

use super::adapter::extract_sections;
use super::backend::{ManifoldConnectionsBackendRequest, run_backend};
use super::types::ManifoldConnectionsRequest;

pub(crate) fn run_manifold_connections(
    request: &ManifoldConnectionsRequest,
) -> LeibnizResult<TransferResult> {
    let (source_section, target_section) = extract_sections(request)?;
    let source_hits = source_section.points.len();
    let target_hits = target_section.points.len();
    let min_distance = min_section_distance(&source_section.points, &target_section.points);
    let source_points2d = source_section.points.clone();
    let target_points2d = target_section.points.clone();
    let mut response = run_backend(&ManifoldConnectionsBackendRequest {
        source_points: source_section.points,
        target_points: target_section.points,
        source_states: source_section.states,
        target_states: target_section.states,
        source_trajectory_indices: source_section.trajectory_indices,
        target_trajectory_indices: target_section.trajectory_indices,
        eps2d: request.spec.options.eps2d,
        delta_v_tol: request.spec.options.delta_v_tol,
        ballistic_tol: request.spec.options.ballistic_tol,
    });

    response
        .diagnostics
        .metadata
        .insert("source_hits".to_string(), source_hits);
    response
        .diagnostics
        .metadata
        .insert("target_hits".to_string(), target_hits);

    Ok(TransferResult {
        strategy: TransferStrategyId::ManifoldConnections,
        candidates: response.candidates,
        source_points2d,
        target_points2d,
        projection_labels: Some(request.spec.section.labels.clone()),
        diagnostics: response.diagnostics,
    })
}

fn min_section_distance(source_points: &[[f64; 2]], target_points: &[[f64; 2]]) -> Option<f64> {
    let mut best = f64::INFINITY;
    for source in source_points {
        for target in target_points {
            let dx = source[0] - target[0];
            let dy = source[1] - target[1];
            let distance = (dx * dx + dy * dy).sqrt();
            if distance < best {
                best = distance;
            }
        }
    }
    best.is_finite().then_some(best)
}

#[cfg(test)]
mod tests {
    use super::run_manifold_connections;
    use crate::events::SurfaceEvent;
    use crate::poincare::synodic::SynodicDetectionSpec;
    use crate::transfers::manifold::types::{
        ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions, ManifoldConnectionsRequest,
        ManifoldConnectionsSectionSpec, ManifoldConnectionsSpec, TrajectoryStateSamples,
        TrajectoryTimeDirection,
    };
    use crate::transfers::types::TransferKind;

    fn trajectory(times: [f64; 2], states: [[f64; 6]; 2]) -> TrajectoryStateSamples {
        TrajectoryStateSamples {
            times: times.to_vec(),
            states: states.to_vec(),
        }
    }

    #[test]
    fn service_runs_through_manifold_connections_backend() {
        let request = ManifoldConnectionsRequest::from_spec(ManifoldConnectionsSpec {
            source: ManifoldConnectionsBranchSpec {
                trajectories: vec![trajectory(
                    [0.0, 1.0],
                    [
                        [-1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
                        [1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
                    ],
                )],
                time_direction: TrajectoryTimeDirection::Forward,
            },
            target: ManifoldConnectionsBranchSpec {
                trajectories: vec![trajectory(
                    [0.0, 1.0],
                    [
                        [1.0, 2.05, 0.0, 0.0, 3.0 + 1.0e-9, 0.0],
                        [-1.0, 4.05, 0.0, 0.0, 5.0 + 1.0e-9, 0.0],
                    ],
                )],
                time_direction: TrajectoryTimeDirection::Backward,
            },
            section: ManifoldConnectionsSectionSpec {
                surface: SurfaceEvent::AffinePlane {
                    normal: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    offset: 0.0,
                    direction: Some(1),
                },
                labels: ("y".into(), "vy".into()),
                detection: SynodicDetectionSpec {
                    projection: [1, 4],
                    ..Default::default()
                },
            },
            options: ManifoldConnectionsOptions {
                delta_v_tol: 1.0e-3,
                ballistic_tol: 1.0e-6,
                eps2d: 0.1,
                n_workers: Some(1),
            },
        })
        .unwrap();

        let result = run_manifold_connections(&request).unwrap();
        assert_eq!(result.candidates.len(), 1);
        assert_eq!(result.candidates[0].kind, TransferKind::Ballistic);
        assert_eq!(result.projection_labels, Some(("y".into(), "vy".into())));
    }
}
