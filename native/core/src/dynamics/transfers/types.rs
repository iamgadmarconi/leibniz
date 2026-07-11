//! Public request and result surface for the transfers subsystem.
//!
//! [`TransferSpec`]/[`TransferStrategySpec`] describe a requested transfer, and
//! [`TransferResult`]/[`TransferOutcome`] carry the strategy-specific payloads
//! produced by [`super::service::TransferService`]. The `*TransferResult` and
//! `MgaTransfer*` structs are the serialization-friendly shapes surfaced to the
//! bindings layer.

use std::collections::BTreeMap;

use super::{
    flyby::types::FlybyResult,
    lambert::{LambertPorkchopSolution, LambertSolution},
    manifold::ManifoldConnectionsSpec,
    mga::{MgaMissionMode, MgaOptimizationTermination, MgaTrajectoryModel},
    registry::TransferStrategyId,
    tisserand::TisserandGrid,
};
use crate::{
    dynamics::trajectory::Trajectory,
    environment::bodies::BodyRegistryKey,
    mission::spacecraft::{FrameSpec, SpacecraftState},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Inertial axes every transfer scenario rides in: the heliocentric
/// ecliptic transfer-design convention. Environment providers are sampled in
/// this frame, the MGA/Lambert optimizers run in it, and every state or
/// vector a transfer result carries is expressed in it. Consumers wanting a
/// different view (e.g. body-equatorial) convert at their own boundary.
pub const TRANSFER_FRAME_NAME: &str = "ECLIPJ2000";

/// A requested transfer, described by the strategy to run and its inputs.
#[derive(Debug, Clone)]
pub struct TransferSpec {
    /// Strategy variant and its associated parameters.
    pub strategy: TransferStrategySpec,
}

impl TransferSpec {
    pub fn manifold_connections(spec: ManifoldConnectionsSpec) -> Self {
        Self {
            strategy: TransferStrategySpec::ManifoldConnections(spec),
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn lambert_body_lookup(
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<BodyRegistryKey>,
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

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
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

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn lambert_porkchop_body_lookup(
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_epochs: Vec<f64>,
        arrival_epochs: Vec<f64>,
        central_body: Option<BodyRegistryKey>,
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
        body: BodyRegistryKey,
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
        body_names: Vec<BodyRegistryKey>,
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
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        flyby_candidates: Vec<BodyRegistryKey>,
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
    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn lambert_propagation_body_lookup(
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<BodyRegistryKey>,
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

/// The transfer strategy to run, together with its strategy-specific inputs.
#[derive(Debug, Clone)]
pub enum TransferStrategySpec {
    ManifoldConnections(ManifoldConnectionsSpec),
    LambertBodyLookup {
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<BodyRegistryKey>,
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
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_epochs: Vec<f64>,
        arrival_epochs: Vec<f64>,
        central_body: Option<BodyRegistryKey>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
    },
    FlybyBodyLookup {
        body: BodyRegistryKey,
        v_inf_in: [f64; 3],
        periapsis_radius_km: Option<f64>,
        beta: f64,
    },
    TisserandBodyLookup {
        body_names: Vec<BodyRegistryKey>,
        v_inf_range: [f64; 2],
        n_vinf: usize,
        n_points: usize,
    },
    MgaSequenceEnumeration {
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        flyby_candidates: Vec<BodyRegistryKey>,
        max_flybys: usize,
        allow_resonant: bool,
    },
    MgaNamedSequence {
        sequence: Vec<BodyRegistryKey>,
        t0_bounds: [f64; 2],
        total_tof_upper_seconds: f64,
        central_body: Option<BodyRegistryKey>,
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
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        departure_et: f64,
        arrival_et: f64,
        central_body: Option<BodyRegistryKey>,
        revolutions: usize,
        prograde: bool,
        path: super::TransferPath,
        branch: super::MultiRevBranch,
        samples_per_arc: usize,
    },
}

/// Whether a transfer candidate is ballistic (no maneuver) or impulsive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferKind {
    /// Ballistic connection requiring no delta-v.
    Ballistic,
    /// Impulsive connection with a nonzero delta-v.
    Impulsive,
}

/// Reference to a state on one of the input trajectories that anchors a
/// transfer endpoint.
#[derive(Debug, Clone, PartialEq)]
pub struct TransferArcSummary {
    /// State at the referenced trajectory sample.
    pub state: SpacecraftState,
    /// Index of the source trajectory within its branch.
    pub trajectory_index: usize,
    /// Index of the sample within the trajectory, when applicable.
    pub sample_index: Option<usize>,
}

/// A candidate transfer connecting a source and target arc.
#[derive(Debug, Clone, PartialEq)]
pub struct TransferCandidate {
    /// Ballistic vs impulsive classification.
    pub kind: TransferKind,
    /// Maneuver magnitude (km/s); zero for ballistic candidates.
    pub delta_v: f64,
    /// Optional 2-D section projection of the connection point.
    pub point2d: Option<[f64; 2]>,
    /// Source-side arc endpoint.
    pub source: TransferArcSummary,
    /// Target-side arc endpoint.
    pub target: TransferArcSummary,
}

/// Free-form counters describing how a transfer search proceeded.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TransferDiagnostics {
    /// Named integer counters keyed by diagnostic label.
    pub metadata: BTreeMap<String, usize>,
}

/// Result of a named-body single-leg Lambert transfer.
#[derive(Debug, Clone)]
pub struct LambertBodyLookupTransferResult {
    pub solution: LambertSolution,
    pub central_body: BodyRegistryKey,
    pub mu: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
}

/// Result of a trajectory-backed single-leg Lambert transfer.
#[derive(Debug, Clone)]
pub struct LambertTrajectoryLookupTransferResult {
    pub solution: LambertSolution,
    pub mu: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
}

/// Result of a named-body Lambert porkchop grid scan.
#[derive(Debug, Clone)]
pub struct LambertPorkchopBodyLookupTransferResult {
    pub solution: LambertPorkchopSolution,
    pub central_body: BodyRegistryKey,
    pub mu: f64,
}

/// Result of a named-body unpowered flyby evaluation.
#[derive(Debug, Clone)]
pub struct FlybyBodyLookupTransferResult {
    pub result: FlybyResult,
    pub body_radius_km: f64,
}

/// Result of enumerating candidate MGA flyby sequences between two bodies.
#[derive(Debug, Clone)]
pub struct MgaSequenceEnumerationTransferResult {
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub flyby_candidates: Vec<BodyRegistryKey>,
    pub max_flybys: usize,
    pub allow_resonant: bool,
    pub sequences: Vec<Vec<BodyRegistryKey>>,
    pub count: usize,
}

/// Decision variables of a solved MGA trajectory. Fields that do not apply to
/// the trajectory model (e.g. launch/DSM data for plain MGA) are `None`.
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

/// A single interplanetary leg of a solved MGA trajectory.
#[derive(Debug, Clone)]
pub struct MgaTransferLeg {
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub dsm_epoch: Option<f64>,
    pub alpha: Option<f64>,
    pub dsm_state_pre: Option<SpacecraftState>,
    pub dsm_state_post: Option<SpacecraftState>,
    /// DSM delta-v vector, expressed in the axes named by
    /// [`MgaTransferSolution::frame`].
    pub dsm_delta_v: Option<[f64; 3]>,
    pub tof_days: f64,
    pub revolutions: usize,
    pub path: super::TransferPath,
    pub branch: super::MultiRevBranch,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
    /// Hyperbolic excess velocity vectors, expressed in the axes named by
    /// [`MgaTransferSolution::frame`].
    pub v_inf_dep: [f64; 3],
    pub v_inf_arr: [f64; 3],
    pub dsm_dv: f64,
    pub feasible: bool,
}

/// A gravity-assist flyby between two adjacent MGA legs.
#[derive(Debug, Clone)]
pub struct MgaTransferFlyby {
    pub body_id: BodyRegistryKey,
    pub body_index: usize,
    pub epoch: f64,
    pub body_state: SpacecraftState,
    /// Incoming/outgoing hyperbolic excess velocity vectors, expressed in the
    /// axes named by [`MgaTransferSolution::frame`].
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

/// A fully described solved MGA trajectory: delta-v breakdown, per-leg and
/// per-flyby detail, and materialized boundary states.
#[derive(Debug, Clone)]
pub struct MgaTransferSolution {
    pub sequence_body_ids: Vec<BodyRegistryKey>,
    pub central_body: BodyRegistryKey,
    /// Inertial axes ([`TRANSFER_FRAME_NAME`]) that every state and vector in
    /// this solution — including the raw `v_inf_*` and `dsm_delta_v` arrays —
    /// is expressed in, centered on `central_body`.
    pub frame: FrameSpec,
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

/// Result of optimizing a named MGA body sequence: ranked solutions plus
/// optimizer-run metadata.
#[derive(Debug, Clone)]
pub struct MgaNamedSequenceTransferResult {
    pub solutions: Vec<MgaTransferSolution>,
    pub sequence_body_ids: Vec<BodyRegistryKey>,
    pub central_body: BodyRegistryKey,
    pub mu: f64,
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub algorithm_used: String,
    /// Minimum total delta-v among `solutions`, or `None` when no feasible
    /// solution was published.
    pub best_dv: Option<f64>,
    pub f_evals: usize,
    pub family_assignments_considered: usize,
    /// Whether at least one physically feasible solution is published.
    pub has_feasible_solution: bool,
    /// Aggregate solver termination, independent of physical feasibility.
    pub termination: MgaOptimizationTermination,
    /// Aggregate outer MBH stop across family assignments, present only for
    /// the MBH/SQP algorithm.
    pub mbh_outer_termination: Option<MgaOptimizationTermination>,
    /// Aggregate termination of the inner solve that produced each retained
    /// MBH incumbent, present only for the MBH/SQP algorithm.
    pub mbh_incumbent_termination: Option<MgaOptimizationTermination>,
    /// True only when every solver stage represented by `termination`
    /// formally converged.
    pub converged: bool,
}

impl MgaNamedSequenceTransferResult {
    /// Validate the public optimization summary as one coherent result.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self
            .solutions
            .iter()
            .any(|solution| !solution.feasible || !solution.total_dv.is_finite())
        {
            return Err(LeibnizError::runtime(
                "named MGA public solutions must all be feasible with finite total delta-v",
            ));
        }
        if self
            .solutions
            .windows(2)
            .any(|pair| pair[0].total_dv > pair[1].total_dv)
        {
            return Err(LeibnizError::runtime(
                "named MGA public solutions must be ranked by nondecreasing total delta-v",
            ));
        }

        let expected_best_dv = self.solutions.first().map(|solution| solution.total_dv);
        if self.best_dv.map(f64::to_bits) != expected_best_dv.map(f64::to_bits) {
            return Err(LeibnizError::runtime(
                "named MGA best delta-v must equal the first ranked feasible solution and be absent when no solution exists",
            ));
        }
        if self.has_feasible_solution != expected_best_dv.is_some() {
            return Err(LeibnizError::runtime(
                "named MGA feasibility must agree with the presence of a feasible public solution",
            ));
        }
        if self.converged != self.termination.is_converged() {
            return Err(LeibnizError::runtime(
                "named MGA convergence must agree with the aggregate solver termination",
            ));
        }
        match (
            self.algorithm_used.as_str(),
            self.mbh_outer_termination,
            self.mbh_incumbent_termination,
        ) {
            ("mbh_sqp", Some(outer), Some(incumbent)) => {
                let expected = MgaOptimizationTermination::aggregate_statuses(&[outer, incumbent])?;
                if self.termination != expected {
                    return Err(LeibnizError::runtime(
                        "named MGA aggregate termination must preserve both MBH outer and incumbent termination",
                    ));
                }
            }
            ("mbh_sqp", _, _) => {
                return Err(LeibnizError::runtime(
                    "named MBH/SQP result requires outer and incumbent termination",
                ));
            }
            (_, None, None) => {}
            _ => {
                return Err(LeibnizError::runtime(
                    "named non-MBH result must not publish MBH termination fields",
                ));
            }
        }
        Ok(())
    }
}

/// A trajectory tagged with the body identifier it represents.
#[derive(Debug, Clone)]
pub struct NamedTrajectory {
    pub body_id: BodyRegistryKey,
    pub trajectory: Trajectory,
}

/// Result of propagating a solved MGA solution into a rendered spacecraft
/// trajectory plus per-body ephemeris over the mission window.
#[derive(Debug, Clone)]
pub struct MgaSolutionPropagationTransferResult {
    pub trajectory: Trajectory,
    pub body_ephemeris: Vec<NamedTrajectory>,
    pub sequence_body_ids: Vec<BodyRegistryKey>,
    pub launch_epoch: f64,
    pub total_tof_days: f64,
    pub central_body: BodyRegistryKey,
    pub mu: f64,
}

/// Result of a single-leg Lambert solve combined with the rendered two-body
/// arc and body ephemeris over the transfer window. Parallels
/// [`MgaSolutionPropagationTransferResult`] for the Lambert lane.
#[derive(Debug, Clone)]
pub struct LambertPropagationBodyLookupTransferResult {
    pub solution: LambertSolution,
    pub central_body: BodyRegistryKey,
    pub mu: f64,
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub departure_state: SpacecraftState,
    pub arrival_state: SpacecraftState,
    pub trajectory: Trajectory,
    pub body_ephemeris: Vec<NamedTrajectory>,
}

/// Strategy-specific payload produced by a completed transfer request.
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

/// The full result of a transfer request: strategy tag, section-projected
/// candidates, diagnostics, and the strategy-specific [`TransferOutcome`].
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
        central_body: BodyRegistryKey,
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
        central_body: BodyRegistryKey,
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
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
        flyby_candidates: Vec<BodyRegistryKey>,
        max_flybys: usize,
        allow_resonant: bool,
        sequences: Vec<Vec<BodyRegistryKey>>,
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
        sequence_body_ids: Vec<BodyRegistryKey>,
        central_body: BodyRegistryKey,
        mu: f64,
        trajectory_model: MgaTrajectoryModel,
        mission_mode: MgaMissionMode,
        algorithm_used: String,
        f_evals: usize,
        family_assignments_considered: usize,
        termination: MgaOptimizationTermination,
        mbh_outer_termination: Option<MgaOptimizationTermination>,
        mbh_incumbent_termination: Option<MgaOptimizationTermination>,
    ) -> LeibnizResult<Self> {
        let best_dv = solutions.first().map(|solution| solution.total_dv);
        let payload = MgaNamedSequenceTransferResult {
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
            has_feasible_solution: best_dv.is_some(),
            termination,
            mbh_outer_termination,
            mbh_incumbent_termination,
            converged: termination.is_converged(),
        };
        payload.validate()?;
        Ok(Self::new(
            TransferStrategyId::MgaNamedSequence,
            TransferOutcome::MgaNamedSequence(payload),
        ))
    }

    pub(crate) fn with_mga_solution_propagation(
        trajectory: Trajectory,
        body_ephemeris: Vec<NamedTrajectory>,
        sequence_body_ids: Vec<BodyRegistryKey>,
        launch_epoch: f64,
        total_tof_days: f64,
        central_body: BodyRegistryKey,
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

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub(crate) fn with_lambert_propagation_body_lookup(
        solution: LambertSolution,
        central_body: BodyRegistryKey,
        mu: f64,
        departure_body: BodyRegistryKey,
        arrival_body: BodyRegistryKey,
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

#[cfg(test)]
mod tests {
    use super::*;

    fn empty_named_mga_summary() -> MgaNamedSequenceTransferResult {
        MgaNamedSequenceTransferResult {
            solutions: Vec::new(),
            sequence_body_ids: vec![
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("mars"),
            ],
            central_body: BodyRegistryKey::from_static("sun"),
            mu: 132_712_440_041.94,
            trajectory_model: MgaTrajectoryModel::Mga,
            mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
            algorithm_used: "jde_sqp".to_owned(),
            best_dv: None,
            f_evals: 12,
            family_assignments_considered: 1,
            has_feasible_solution: false,
            termination: MgaOptimizationTermination::MaxIterations,
            mbh_outer_termination: None,
            mbh_incumbent_termination: None,
            converged: false,
        }
    }

    #[test]
    fn named_mga_summary_rejects_best_or_convergence_without_feasible_solution() {
        let summary = empty_named_mga_summary();
        summary
            .validate()
            .expect("coherent empty summary should validate");

        let mut fabricated_best = summary.clone();
        fabricated_best.best_dv = Some(f64::INFINITY);
        assert!(fabricated_best.validate().is_err());

        let mut fabricated_feasibility = summary.clone();
        fabricated_feasibility.has_feasible_solution = true;
        assert!(fabricated_feasibility.validate().is_err());

        let mut fabricated_convergence = summary;
        fabricated_convergence.converged = true;
        assert!(fabricated_convergence.validate().is_err());
    }

    #[test]
    fn named_mbh_summary_preserves_outer_and_incumbent_termination() {
        let mut summary = empty_named_mga_summary();
        summary.algorithm_used = "mbh_sqp".to_owned();
        summary.termination = MgaOptimizationTermination::Mixed;
        summary.mbh_outer_termination = Some(MgaOptimizationTermination::Stagnated);
        summary.mbh_incumbent_termination = Some(MgaOptimizationTermination::NumericalFailure);
        summary
            .validate()
            .expect("conflicting MBH reasons must remain explicit and aggregate to mixed");

        summary.termination = MgaOptimizationTermination::Stagnated;
        assert!(
            summary.validate().is_err(),
            "outer termination must not conceal the incumbent's numerical failure"
        );
    }
}
