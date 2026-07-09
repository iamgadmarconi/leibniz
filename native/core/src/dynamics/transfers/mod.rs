//! Transfer and trajectory-design subsystem.
//!
//! Groups the transfer strategies (CR3BP manifold connections, Lambert
//! solves and porkchop scans, flybys, Tisserand grids, and MGA-family
//! optimization) behind a single [`service::TransferService`] dispatcher.
//! [`types`] defines the public request ([`types::TransferSpec`]) and result
//! ([`types::TransferResult`]) surface shared across those strategies.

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
