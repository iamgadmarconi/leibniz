use std::collections::BTreeMap;

use super::{
    flyby::types::FlybyResult,
    lambert::{LambertPorkchopSolution, LambertSolution},
    manifold::ManifoldConnectionsSpec,
    mga::{MgaMissionMode, MgaTrajectoryModel},
    registry::TransferStrategyId,
    tisserand::TisserandGrid,
};
use crate::{dynamics::trajectory::Trajectory, mission::spacecraft::SpacecraftState};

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

    pub fn mga_sequence_enumeration(
        departure_body: String,
        arrival_body: String,
        flyby_candidates: Vec<String>,
        max_flybys: usize,
        allow_resonant: bool,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::MgaSequenceEnumeration {
                departure_body,
                arrival_body,
                flyby_candidates,
                max_flybys,
                allow_resonant,
            },
        }
    }

    pub fn mga_solution_propagation(solution: MgaTransferSolution, samples_per_leg: usize) -> Self {
        Self {
            strategy: TransferStrategySpec::MgaSolutionPropagation {
                solution,
                samples_per_leg,
            },
        }
    }

    /// Solve a named-body Lambert AND render the resulting two-body arc plus
    /// body ephemeris over the transfer window. Mirrors
    /// [`Self::mga_solution_propagation`] for the single-leg Lambert case.
    #[expect(clippy::too_many_arguments)]
    pub fn lambert_propagation_body_lookup(
        departure_body: String,
        arrival_body: String,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
        samples_per_arc: usize,
    ) -> Self {
        Self {
            strategy: TransferStrategySpec::LambertPropagationBodyLookup {
                departure_body,
                arrival_body,
                departure_et,
                arrival_et,
                central_body,
                revolutions,
                prograde,
                path,
                branch,
                samples_per_arc,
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
    MgaSequenceEnumeration {
        departure_body: String,
        arrival_body: String,
        flyby_candidates: Vec<String>,
        max_flybys: usize,
        allow_resonant: bool,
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
    MgaSolutionPropagation {
        solution: MgaTransferSolution,
        samples_per_leg: usize,
    },
    LambertPropagationBodyLookup {
        departure_body: String,
        arrival_body: String,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<String>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
        samples_per_arc: usize,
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
pub struct MgaSequenceEnumerationTransferResult {
    pub departure_body: String,
    pub arrival_body: String,
    pub flyby_candidates: Vec<String>,
    pub max_flybys: usize,
    pub allow_resonant: bool,
    pub sequences: Vec<Vec<String>>,
    pub count: usize,
}

#[derive(Debug, Clone)]
pub struct MgaTransferDecision {
    pub t0: Option<f64>,
    pub launch_vinf: Option<f64>,
    pub launch_dir_u: Option<f64>,
    pub launch_dir_v: Option<f64>,
    pub tof_days: Vec<f64>,
    pub alpha: Option<Vec<f64>>,
    pub periapsis_radius_km: Option<Vec<f64>>,
    pub gamma_rad: Option<Vec<f64>>,
}

#[derive(Debug, Clone)]
pub struct MgaTransferLeg {
    pub departure_body: String,
    pub arrival_body: String,
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub dsm_epoch: Option<f64>,
    pub alpha: Option<f64>,
    pub dsm_state_pre: Option<SpacecraftState>,
    pub dsm_state_post: Option<SpacecraftState>,
    pub dsm_delta_v: Option<[f64; 3]>,
    pub tof_days: f64,
    pub revolutions: usize,
    pub path: super::TransferPath,
    pub branch: super::MultiRevBranch,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
    pub v_inf_dep: [f64; 3],
    pub v_inf_arr: [f64; 3],
    pub dsm_dv: f64,
    pub feasible: bool,
}

#[derive(Debug, Clone)]
pub struct MgaTransferFlyby {
    pub body_id: String,
    pub body_index: usize,
    pub epoch: f64,
    pub body_state: SpacecraftState,
    pub v_inf_in: [f64; 3],
    pub v_inf_out: [f64; 3],
    pub periapsis_radius_km: f64,
    pub gamma_rad: Option<f64>,
    pub delta_v: f64,
    pub turning_angle_rad: f64,
    pub eccentricity: f64,
    pub semi_major_axis_km: f64,
    pub impact_parameter_km: f64,
    pub feasible: bool,
}

#[derive(Debug, Clone)]
pub struct MgaTransferSolution {
    pub sequence_body_ids: Vec<String>,
    pub central_body: String,
    pub mu: f64,
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub feasible: bool,
    pub total_dv: f64,
    pub onboard_dv: f64,
    pub departure_dv: f64,
    pub arrival_dv: f64,
    pub total_dsm_dv: f64,
    pub launch_vinf: f64,
    pub c3_departure: f64,
    pub v_inf_arrival: f64,
    pub launch_epoch: f64,
    pub tof_days: Vec<f64>,
    pub total_tof_days: f64,
    pub encounter_epochs: Vec<f64>,
    pub decision: MgaTransferDecision,
    pub legs: Vec<MgaTransferLeg>,
    pub flybys: Vec<MgaTransferFlyby>,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub struct MgaNamedSequenceTransferResult {
    pub solutions: Vec<MgaTransferSolution>,
    pub sequence_body_ids: Vec<String>,
    pub central_body: String,
    pub mu: f64,
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub algorithm_used: String,
    pub best_dv: f64,
    pub f_evals: usize,
    pub family_assignments_considered: usize,
    pub converged: bool,
}

#[derive(Debug, Clone)]
pub struct NamedTrajectory {
    pub body_id: String,
    pub trajectory: Trajectory,
}

#[derive(Debug, Clone)]
pub struct MgaSolutionPropagationTransferResult {
    pub trajectory: Trajectory,
    pub body_ephemeris: Vec<NamedTrajectory>,
    pub sequence_body_ids: Vec<String>,
    pub launch_epoch: f64,
    pub total_tof_days: f64,
    pub central_body: String,
    pub mu: f64,
}

/// Result of a single-leg Lambert solve combined with the rendered two-body
/// arc and body ephemeris over the transfer window. Parallels
/// [`MgaSolutionPropagationTransferResult`] for the Lambert lane.
#[derive(Debug, Clone)]
pub struct LambertPropagationBodyLookupTransferResult {
    pub solution: LambertSolution,
    pub central_body: String,
    pub mu: f64,
    pub departure_body: String,
    pub arrival_body: String,
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
    pub trajectory: Trajectory,
    pub body_ephemeris: Vec<NamedTrajectory>,
}

#[derive(Debug, Clone)]
pub enum TransferOutcome {
    ManifoldConnections,
    LambertBodyLookup(LambertBodyLookupTransferResult),
    LambertTrajectoryLookup(LambertTrajectoryLookupTransferResult),
    LambertPorkchopBodyLookup(LambertPorkchopBodyLookupTransferResult),
    FlybyBodyLookup(FlybyBodyLookupTransferResult),
    TisserandBodyLookup(Vec<TisserandGrid>),
    MgaSequenceEnumeration(MgaSequenceEnumerationTransferResult),
    MgaNamedSequence(MgaNamedSequenceTransferResult),
    MgaSolutionPropagation(MgaSolutionPropagationTransferResult),
    LambertPropagationBodyLookup(LambertPropagationBodyLookupTransferResult),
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

    pub(crate) fn with_mga_sequence_enumeration(
        departure_body: String,
        arrival_body: String,
        flyby_candidates: Vec<String>,
        max_flybys: usize,
        allow_resonant: bool,
        sequences: Vec<Vec<String>>,
    ) -> Self {
        let count = sequences.len();
        Self::new(
            TransferStrategyId::MgaSequenceEnumeration,
            TransferOutcome::MgaSequenceEnumeration(MgaSequenceEnumerationTransferResult {
                departure_body,
                arrival_body,
                flyby_candidates,
                max_flybys,
                allow_resonant,
                sequences,
                count,
            }),
        )
    }

    pub(crate) fn with_mga_named_sequence(
        solutions: Vec<MgaTransferSolution>,
        sequence_body_ids: Vec<String>,
        central_body: String,
        mu: f64,
        trajectory_model: MgaTrajectoryModel,
        mission_mode: MgaMissionMode,
        algorithm_used: String,
        best_dv: f64,
        f_evals: usize,
        family_assignments_considered: usize,
        converged: bool,
    ) -> Self {
        Self::new(
            TransferStrategyId::MgaNamedSequence,
            TransferOutcome::MgaNamedSequence(MgaNamedSequenceTransferResult {
                solutions,
                sequence_body_ids,
                central_body,
                mu,
                trajectory_model,
                mission_mode,
                algorithm_used,
                best_dv,
                f_evals,
                family_assignments_considered,
                converged,
            }),
        )
    }

    pub(crate) fn with_mga_solution_propagation(
        trajectory: Trajectory,
        body_ephemeris: Vec<NamedTrajectory>,
        sequence_body_ids: Vec<String>,
        launch_epoch: f64,
        total_tof_days: f64,
        central_body: String,
        mu: f64,
    ) -> Self {
        Self::new(
            TransferStrategyId::MgaSolutionPropagation,
            TransferOutcome::MgaSolutionPropagation(MgaSolutionPropagationTransferResult {
                trajectory,
                body_ephemeris,
                sequence_body_ids,
                launch_epoch,
                total_tof_days,
                central_body,
                mu,
            }),
        )
    }

    #[expect(clippy::too_many_arguments)]
    pub(crate) fn with_lambert_propagation_body_lookup(
        solution: LambertSolution,
        central_body: String,
        mu: f64,
        departure_body: String,
        arrival_body: String,
        departure_epoch: f64,
        arrival_epoch: f64,
        departure_state: SpacecraftState,
        arrival_state: SpacecraftState,
        trajectory: Trajectory,
        body_ephemeris: Vec<NamedTrajectory>,
    ) -> Self {
        Self::new(
            TransferStrategyId::LambertPropagationBodyLookup,
            TransferOutcome::LambertPropagationBodyLookup(
                LambertPropagationBodyLookupTransferResult {
                    solution,
                    central_body,
                    mu,
                    departure_body,
                    arrival_body,
                    departure_epoch,
                    arrival_epoch,
                    departure_state,
                    arrival_state,
                    trajectory,
                    body_ephemeris,
                },
            ),
        )
    }

    pub fn outcome(&self) -> &TransferOutcome {
        &self.outcome
    }
}
