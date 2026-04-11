use std::collections::BTreeMap;

use super::{
    flyby::types::FlybyResult,
    lambert::{LambertPorkchopSolution, LambertSolution},
    manifold::ManifoldConnectionsSpec,
    mga::MgaOptimizationResult,
    registry::TransferStrategyId,
    tisserand::TisserandGrid,
};
use crate::{spacecraft::SpacecraftState, trajectory::Trajectory};

#[derive(Debug, Clone)]
pub struct TransferSpec {
    pub strategy: TransferStrategySpec,
}

impl TransferSpec {
    pub fn manifold_connections(spec: ManifoldConnectionsSpec) -> Self {
        Self {
            strategy: TransferStrategySpec::ManifoldConnections(spec),
        }
    }

    #[expect(clippy::too_many_arguments)]
    pub fn lambert_body_lookup(
        departure_body: String,
        arrival_body: String,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::LambertBodyLookup {
                departure_body,
                arrival_body,
                departure_et,
                arrival_et,
                central_body,
                revolutions,
                prograde,
                path,
                branch,
            },
        }
    }

    #[expect(clippy::too_many_arguments)]
    pub fn lambert_trajectory_lookup(
        departure_trajectory: Trajectory,
        arrival_trajectory: Trajectory,
        departure_epoch_et: f64,
        arrival_epoch_et: f64,
        mu: f64,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::LambertTrajectoryLookup {
                departure_trajectory,
                arrival_trajectory,
                departure_epoch_et,
                arrival_epoch_et,
                mu,
                revolutions,
                prograde,
                path,
                branch,
            },
        }
    }

    #[expect(clippy::too_many_arguments)]
    pub fn lambert_porkchop_body_lookup(
        departure_body: String,
        arrival_body: String,
        departure_epochs: Vec<f64>,
        arrival_epochs: Vec<f64>,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::LambertPorkchopBodyLookup {
                departure_body,
                arrival_body,
                departure_epochs,
                arrival_epochs,
                central_body,
                revolutions,
                prograde,
                path,
                branch,
            },
        }
    }

    pub fn flyby_body_lookup(
        body: String,
        v_inf_in: [f64; 3],
        periapsis_radius_km: Option<f64>,
        beta: f64,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::FlybyBodyLookup {
                body,
                v_inf_in,
                periapsis_radius_km,
                beta,
            },
        }
    }

    pub fn tisserand_body_lookup(
        body_names: Vec<String>,
        v_inf_range: [f64; 2],
        n_vinf: usize,
        n_points: usize,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::TisserandBodyLookup {
                body_names,
                v_inf_range,
                n_vinf,
                n_points,
            },
        }
    }
}

#[derive(Debug, Clone)]
pub enum TransferStrategySpec {
    ManifoldConnections(ManifoldConnectionsSpec),
    LambertBodyLookup {
        departure_body: String,
        arrival_body: String,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    },
    LambertTrajectoryLookup {
        departure_trajectory: Trajectory,
        arrival_trajectory: Trajectory,
        departure_epoch_et: f64,
        arrival_epoch_et: f64,
        mu: f64,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    },
    LambertPorkchopBodyLookup {
        departure_body: String,
        arrival_body: String,
        departure_epochs: Vec<f64>,
        arrival_epochs: Vec<f64>,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    },
    FlybyBodyLookup {
        body: String,
        v_inf_in: [f64; 3],
        periapsis_radius_km: Option<f64>,
        beta: f64,
    },
    TisserandBodyLookup {
        body_names: Vec<String>,
        v_inf_range: [f64; 2],
        n_vinf: usize,
        n_points: usize,
    },
    MgaNamedSequence {
        sequence: Vec<String>,
        t0_bounds: [f64; 2],
        total_tof_upper_seconds: f64,
        central_body: Option<String>,
        launch_vinf_bounds: [f64; 2],
        tof_bounds_days: [f64; 2],
        launch_dir_u_bounds: [f64; 2],
        launch_dir_v_bounds: [f64; 2],
        tof_bounds_per_leg_days: Option<Vec<[f64; 2]>>,
        alpha_bounds_per_leg: Option<Vec<[f64; 2]>>,
        rp_bounds_per_flyby: Option<Vec<[f64; 2]>>,
        gamma_bounds_per_flyby: Option<Vec<[f64; 2]>>,
        total_tof_bounds_days: Option<[f64; 2]>,
        trajectory_model: super::mga::MgaTrajectoryModel,
        mission_mode: super::mga::MgaMissionMode,
        custom_target: Option<super::mga::MgaCustomTargetSpec>,
        departure_altitude_km: f64,
        arrival_altitude_km: f64,
        arrival_eccentricity: f64,
        max_c3: Option<f64>,
        max_arrival_vinf: Option<f64>,
        algorithm: super::mga::MgaAlgorithmOptions,
        mu_central: Option<f64>,
        ephemeris_n_samples: usize,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferKind {
    Ballistic,
    Impulsive,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransferArcSummary {
    pub state: SpacecraftState,
    pub trajectory_index: usize,
    pub sample_index: Option<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransferCandidate {
    pub kind: TransferKind,
    pub delta_v: f64,
    pub point2d: Option<[f64; 2]>,
    pub source: TransferArcSummary,
    pub target: TransferArcSummary,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TransferDiagnostics {
    pub metadata: BTreeMap<String, usize>,
}

#[derive(Debug, Clone)]
pub struct LambertBodyLookupTransferResult {
    pub solution: LambertSolution,
    pub central_body: String,
    pub mu: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub struct LambertTrajectoryLookupTransferResult {
    pub solution: LambertSolution,
    pub mu: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub struct LambertPorkchopBodyLookupTransferResult {
    pub solution: LambertPorkchopSolution,
    pub central_body: String,
    pub mu: f64,
}

#[derive(Debug, Clone)]
pub struct FlybyBodyLookupTransferResult {
    pub result: FlybyResult,
    pub body_radius_km: f64,
}

#[derive(Debug, Clone)]
pub struct MgaNamedSequenceTransferResult {
    pub optimization: MgaOptimizationResult,
    pub sequence_body_ids: Vec<String>,
    pub central_body: String,
    pub mu: f64,
}

#[derive(Debug, Clone)]
pub enum TransferOutcome {
    ManifoldConnections,
    LambertBodyLookup(LambertBodyLookupTransferResult),
    LambertTrajectoryLookup(LambertTrajectoryLookupTransferResult),
    LambertPorkchopBodyLookup(LambertPorkchopBodyLookupTransferResult),
    FlybyBodyLookup(FlybyBodyLookupTransferResult),
    TisserandBodyLookup(Vec<TisserandGrid>),
    MgaNamedSequence(MgaNamedSequenceTransferResult),
}

#[derive(Debug, Clone)]
pub struct TransferResult {
    pub strategy: TransferStrategyId,
    pub candidates: Vec<TransferCandidate>,
    pub source_points2d: Vec<[f64; 2]>,
    pub target_points2d: Vec<[f64; 2]>,
    pub projection_labels: Option<(String, String)>,
    pub diagnostics: TransferDiagnostics,
    outcome: TransferOutcome,
}

impl TransferResult {
    pub(crate) fn new(strategy: TransferStrategyId, outcome: TransferOutcome) -> Self {
        Self {
            strategy,
            candidates: Vec::new(),
            source_points2d: Vec::new(),
            target_points2d: Vec::new(),
            projection_labels: None,
            diagnostics: TransferDiagnostics::default(),
            outcome,
        }
    }

    pub(crate) fn with_lambert_body_lookup(
        solution: LambertSolution,
        central_body: String,
        mu: f64,
        departure_state: SpacecraftState,
        arrival_state: SpacecraftState,
    ) -> Self {
        Self::new(
            TransferStrategyId::LambertBodyLookup,
            TransferOutcome::LambertBodyLookup(LambertBodyLookupTransferResult {
                solution,
                central_body,
                mu,
                departure_state,
                arrival_state,
            }),
        )
    }

    pub(crate) fn with_lambert_trajectory_lookup(
        solution: LambertSolution,
        mu: f64,
        departure_state: SpacecraftState,
        arrival_state: SpacecraftState,
    ) -> Self {
        Self::new(
            TransferStrategyId::LambertTrajectoryLookup,
            TransferOutcome::LambertTrajectoryLookup(LambertTrajectoryLookupTransferResult {
                solution,
                mu,
                departure_state,
                arrival_state,
            }),
        )
    }

    pub(crate) fn with_lambert_porkchop_body_lookup(
        solution: LambertPorkchopSolution,
        central_body: String,
        mu: f64,
    ) -> Self {
        Self::new(
            TransferStrategyId::LambertPorkchopBodyLookup,
            TransferOutcome::LambertPorkchopBodyLookup(LambertPorkchopBodyLookupTransferResult {
                solution,
                central_body,
                mu,
            }),
        )
    }

    pub(crate) fn with_flyby_body_lookup(result_payload: FlybyResult, body_radius_km: f64) -> Self {
        Self::new(
            TransferStrategyId::FlybyBodyLookup,
            TransferOutcome::FlybyBodyLookup(FlybyBodyLookupTransferResult {
                result: result_payload,
                body_radius_km,
            }),
        )
    }

    pub(crate) fn with_tisserand_body_lookup(grids: Vec<TisserandGrid>) -> Self {
        Self::new(
            TransferStrategyId::TisserandBodyLookup,
            TransferOutcome::TisserandBodyLookup(grids),
        )
    }

    pub(crate) fn with_mga_named_sequence(
        optimization: MgaOptimizationResult,
        sequence_body_ids: Vec<String>,
        central_body: String,
        mu: f64,
    ) -> Self {
        Self::new(
            TransferStrategyId::MgaNamedSequence,
            TransferOutcome::MgaNamedSequence(MgaNamedSequenceTransferResult {
                optimization,
                sequence_body_ids,
                central_body,
                mu,
            }),
        )
    }

    pub fn outcome(&self) -> &TransferOutcome {
        &self.outcome
    }
}
