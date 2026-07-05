//! Closed-loop RPO simulation (M9): validated request, prepare/run
//! service, and telemetry/response types (owned by the
//! rpo-simulation-service package; shapes frozen by the M9 scaffold).
//!
//! Mirrors `adcs/simulation`: request in `request.rs`, orchestration in
//! `service.rs` (wrapped in `run_observed("rpo.simulate", ...)`), and the
//! SoA telemetry contract in `telemetry.rs`.

pub mod request;
pub mod service;
pub mod telemetry;

pub use request::{
    RpoChaserConfig, RpoSimulationRequest, RpoTargetAttitudeConfig, RpoTargetConfig,
};
pub use service::{PreparedRpoSimulation, RpoLaneRuntime, RpoSimulationService};
pub use telemetry::{RpoRunOutcome, RpoSimulationResponse, RpoTelemetry};
