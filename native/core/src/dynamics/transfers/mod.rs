//! Transfer and trajectory-design subsystem.
//!
//! Groups the transfer strategies (CR3BP manifold connections, Lambert
//! solves and porkchop scans, flybys, Tisserand grids, and MGA-family
//! optimization) behind a single [`service::TransferService`] dispatcher.
//! [`types`] defines the public request ([`types::TransferSpec`]) and result
//! ([`types::TransferResult`]) surface shared across those strategies.

pub mod budget;
pub mod flyby;
pub mod kepler;
pub mod lambert;
pub(crate) mod manifold;
pub mod mga;
pub mod registry;
pub mod request;
pub(crate) mod scan;
pub mod service;
pub mod tisserand;
pub mod types;

pub use budget::{
    MAX_TRANSFER_AXIS_SAMPLES, MAX_TRANSFER_GRID_CELLS, MAX_TRANSFER_RECURSION_DEPTH,
    MAX_TRANSFER_RESULTS, MAX_TRANSFER_REVOLUTIONS, MAX_TRANSFER_SOLVER_EVALUATIONS,
    TransferWorkBudget,
};
pub use kepler::{
    ORBITAL_STATE_ROW_WIDTH, OrbitalStateBatchShape, OrbitalStateConversionService,
    TrueAnomalyOrbitalElements,
};
pub use lambert::{
    LambertPorkchopRequest, LambertPorkchopSolution, LambertRequest, LambertService,
    LambertSolution, LambertSolverKind, LambertSpec, MultiRevBranch, TransferPath,
};
pub use manifold::{
    ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions, ManifoldConnectionsSectionSpec,
    ManifoldConnectionsSpec, TrajectoryTimeDirection,
};
pub use registry::TransferStrategyId;
pub use request::TransferRequest;
pub use service::{PreparedTransfer, TransferService};
pub use types::{
    FlybyBodyLookupTransferResult, LambertBodyLookupTransferResult,
    LambertPorkchopBodyLookupTransferResult, LambertTrajectoryLookupTransferResult,
    MgaNamedSequenceTransferResult, MgaSequenceEnumerationTransferResult,
    MgaSolutionPropagationTransferResult, MgaTransferDecision, MgaTransferFlyby, MgaTransferLeg,
    MgaTransferSolution, NamedTrajectory, TRANSFER_FRAME_NAME, TransferArcSummary,
    TransferCandidate, TransferDiagnostics, TransferKind, TransferOutcome, TransferResult,
    TransferSpec, TransferStrategySpec,
};
