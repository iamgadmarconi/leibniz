use crate::errors::LeibnizResult;

use super::manifold_connections::run_manifold_connections;
use super::request::{PreparedTransferRequest, TransferRequest};
use super::types::TransferResult;

pub struct TransferService;

impl TransferService {
    pub fn run(request: TransferRequest) -> LeibnizResult<TransferResult> {
        let prepared = Self::prepare(request)?;
        prepared.run()
    }

    pub fn prepare(request: TransferRequest) -> LeibnizResult<PreparedTransfer> {
        request.validate()?;
        Ok(PreparedTransfer { request })
    }
}

pub struct PreparedTransfer {
    request: TransferRequest,
}

impl PreparedTransfer {
    fn run(self) -> LeibnizResult<TransferResult> {
        match self.request.strategy {
            PreparedTransferRequest::ManifoldConnections(request) => {
                run_manifold_connections(&request)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::TransferService;
    use crate::events::SurfaceEvent;
    use crate::poincare::synodic::SynodicDetectionSpec;
    use crate::transfers::registry::TransferStrategyId;
    use crate::transfers::request::TransferRequest;
    use crate::transfers::types::{TransferKind, TransferSpec};
    use crate::transfers::{
        ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions, ManifoldConnectionsSectionSpec,
        ManifoldConnectionsSpec, TrajectoryStateSamples, TrajectoryTimeDirection,
    };

    fn trajectory(times: [f64; 2], states: [[f64; 6]; 2]) -> TrajectoryStateSamples {
        TrajectoryStateSamples {
            times: times.to_vec(),
            states: states.to_vec(),
        }
    }

    #[test]
    fn dispatches_manifold_connections_through_generic_service() {
        let spec = TransferSpec::manifold_connections(ManifoldConnectionsSpec {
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
        });

        let result = TransferService::run(TransferRequest::from_spec(spec).unwrap()).unwrap();
        assert_eq!(result.strategy, TransferStrategyId::ManifoldConnections);
        assert_eq!(result.candidates.len(), 1);
        assert_eq!(result.candidates[0].kind, TransferKind::Ballistic);
    }
}
