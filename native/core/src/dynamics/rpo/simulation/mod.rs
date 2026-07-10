//! Closed-loop RPO component runtime: validated request, prepared component
//! run, pure-FSW runtime (K4), and telemetry/response types.
//!
//! Mirrors `adcs/simulation`: request in `request.rs`, the crate-internal
//! component compiler/runtime in `service.rs`, and the SoA telemetry contract
//! in `telemetry.rs`.

pub mod request;
mod service;
pub mod telemetry;

pub(crate) use request::RpoComponentRunRequest;
pub use request::{
    RpoChaserConfig, RpoTargetAttitudeConfig, RpoTargetAttitudeProvenance, RpoTargetConfig,
};
pub(crate) use service::{PreparedRpoComponentRun, RpoComponentCompiler, RpoFswRuntime};
pub use telemetry::{RpoComponentRunResponse, RpoRunOutcome, RpoTelemetry};
