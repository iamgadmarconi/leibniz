use super::{
    adapter::extract_sections,
    backend::{ManifoldConnectionsBackendRequest, run_backend},
    types::ManifoldConnectionsRequest,
};
use crate::{
    dynamics::transfers::{
        registry::TransferStrategyId,
        types::{TransferOutcome, TransferResult},
    },
    runtime::errors::LeibnizResult,
};

pub(crate) fn run_manifold_connections(
    request: &ManifoldConnectionsRequest,
) -> LeibnizResult<TransferResult> {
    let (source_section, target_section) = extract_sections(request)?;
    let source_points2d = source_section.points.clone();
    let target_points2d = target_section.points.clone();
    let response = run_backend(&ManifoldConnectionsBackendRequest {
        source_points: source_section.points,
        target_points: target_section.points,
        source_states: source_section.states,
        target_states: target_section.states,
        source_times: source_section.times,
        target_times: target_section.times,
        source_frame_names: source_section.frame_names,
        target_frame_names: target_section.frame_names,
        source_trajectory_indices: source_section.trajectory_indices,
        target_trajectory_indices: target_section.trajectory_indices,
        eps2d: request.spec.options.eps2d,
        delta_v_tol: request.spec.options.delta_v_tol,
        ballistic_tol: request.spec.options.ballistic_tol,
    })?;

    let mut result = TransferResult::new(
        TransferStrategyId::ManifoldConnections,
        TransferOutcome::ManifoldConnections,
    );
    result.candidates = response.candidates;
    result.source_points2d = source_points2d;
    result.target_points2d = target_points2d;
    result.projection_labels = Some(request.spec.section.labels.clone());
    result.diagnostics = response.diagnostics;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::run_manifold_connections;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            events::SurfaceEvent,
            poincare::synodic::SynodicDetectionSpec,
            trajectory::{Trajectory, TrajectoryMetadata},
            transfers::{
                manifold::types::{
                    ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions,
                    ManifoldConnectionsRequest, ManifoldConnectionsSectionSpec,
                    ManifoldConnectionsSpec, TrajectoryTimeDirection,
                },
                types::TransferKind,
            },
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
