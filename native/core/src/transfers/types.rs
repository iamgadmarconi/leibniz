use std::collections::BTreeMap;

use super::{
    flyby::types::FlybyResult,
    lambert::{LambertPorkchopSolution, LambertSolution},
    manifold::ManifoldConnectionsSpec,
    mga::{BodyEphemerisTable, MgaOptimizationResult},
    registry::TransferStrategyId,
    tisserand::TisserandGrid,
};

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
    pub state: Vec<f64>,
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

#[derive(Debug, Clone, Default)]
struct TransferArtifacts {
    lambert_solution: Option<LambertSolution>,
    lambert_porkchop_solution: Option<LambertPorkchopSolution>,
    flyby_result: Option<FlybyResult>,
    tisserand_grids: Option<Vec<TisserandGrid>>,
    mga_optimization: Option<MgaOptimizationResult>,
    mga_ephemeris_tables: Option<Vec<BodyEphemerisTable>>,
    mga_sequence_body_ids: Option<Vec<String>>,
    resolved_central_body: Option<String>,
    resolved_mu: Option<f64>,
    resolved_departure_state: Option<[f64; 6]>,
    resolved_arrival_state: Option<[f64; 6]>,
}

#[derive(Debug, Clone)]
pub struct TransferResult {
    pub strategy: TransferStrategyId,
    pub candidates: Vec<TransferCandidate>,
    pub source_points2d: Vec<[f64; 2]>,
    pub target_points2d: Vec<[f64; 2]>,
    pub projection_labels: Option<(String, String)>,
    pub diagnostics: TransferDiagnostics,
    artifacts: TransferArtifacts,
}

impl TransferResult {
    pub(crate) fn empty(strategy: TransferStrategyId) -> Self {
        Self {
            strategy,
            candidates: Vec::new(),
            source_points2d: Vec::new(),
            target_points2d: Vec::new(),
            projection_labels: None,
            diagnostics: TransferDiagnostics::default(),
            artifacts: TransferArtifacts::default(),
        }
    }

    pub(crate) fn with_lambert_body_lookup(
        solution: LambertSolution,
        central_body: String,
        mu: f64,
        departure_state: [f64; 6],
        arrival_state: [f64; 6],
    ) -> Self {
        let mut result = Self::empty(TransferStrategyId::LambertBodyLookup);
        result.artifacts.lambert_solution = Some(solution);
        result.artifacts.resolved_central_body = Some(central_body);
        result.artifacts.resolved_mu = Some(mu);
        result.artifacts.resolved_departure_state = Some(departure_state);
        result.artifacts.resolved_arrival_state = Some(arrival_state);
        result
    }

    pub(crate) fn with_lambert_porkchop_body_lookup(
        solution: LambertPorkchopSolution,
        central_body: String,
        mu: f64,
    ) -> Self {
        let mut result = Self::empty(TransferStrategyId::LambertPorkchopBodyLookup);
        result.artifacts.lambert_porkchop_solution = Some(solution);
        result.artifacts.resolved_central_body = Some(central_body);
        result.artifacts.resolved_mu = Some(mu);
        result
    }

    pub(crate) fn with_flyby_body_lookup(result_payload: FlybyResult) -> Self {
        let mut result = Self::empty(TransferStrategyId::FlybyBodyLookup);
        result.artifacts.flyby_result = Some(result_payload);
        result
    }

    pub(crate) fn with_tisserand_body_lookup(grids: Vec<TisserandGrid>) -> Self {
        let mut result = Self::empty(TransferStrategyId::TisserandBodyLookup);
        result.artifacts.tisserand_grids = Some(grids);
        result
    }

    pub(crate) fn with_mga_named_sequence(
        optimization: MgaOptimizationResult,
        ephemeris_tables: Vec<BodyEphemerisTable>,
        sequence_body_ids: Vec<String>,
        central_body: String,
        mu: f64,
    ) -> Self {
        let mut result = Self::empty(TransferStrategyId::MgaNamedSequence);
        result.artifacts.mga_optimization = Some(optimization);
        result.artifacts.mga_ephemeris_tables = Some(ephemeris_tables);
        result.artifacts.mga_sequence_body_ids = Some(sequence_body_ids);
        result.artifacts.resolved_central_body = Some(central_body);
        result.artifacts.resolved_mu = Some(mu);
        result
    }

    pub fn lambert_solution(&self) -> Option<&LambertSolution> {
        self.artifacts.lambert_solution.as_ref()
    }

    pub fn lambert_porkchop_solution(&self) -> Option<&LambertPorkchopSolution> {
        self.artifacts.lambert_porkchop_solution.as_ref()
    }

    pub fn flyby_result(&self) -> Option<&FlybyResult> {
        self.artifacts.flyby_result.as_ref()
    }

    pub fn tisserand_grids(&self) -> Option<&[TisserandGrid]> {
        self.artifacts.tisserand_grids.as_deref()
    }

    pub fn mga_optimization(&self) -> Option<&MgaOptimizationResult> {
        self.artifacts.mga_optimization.as_ref()
    }

    pub fn mga_ephemeris_tables(&self) -> Option<&[BodyEphemerisTable]> {
        self.artifacts.mga_ephemeris_tables.as_deref()
    }

    pub fn mga_sequence_body_ids(&self) -> Option<&[String]> {
        self.artifacts.mga_sequence_body_ids.as_deref()
    }

    pub fn resolved_central_body(&self) -> Option<&str> {
        self.artifacts.resolved_central_body.as_deref()
    }

    pub fn resolved_mu(&self) -> Option<f64> {
        self.artifacts.resolved_mu
    }

    pub fn resolved_departure_state(&self) -> Option<[f64; 6]> {
        self.artifacts.resolved_departure_state
    }

    pub fn resolved_arrival_state(&self) -> Option<[f64; 6]> {
        self.artifacts.resolved_arrival_state
    }
}
