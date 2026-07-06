//! Closed-loop RPO component runtime (M9): validated request, prepared
//! component lane, and telemetry/response types.
//!
//! Mirrors `adcs/simulation`: request in `request.rs`, the crate-internal
//! component compiler/runtime in `service.rs`, and the SoA telemetry contract
//! in `telemetry.rs`.

pub mod request;
mod service;
pub mod telemetry;

pub use request::{
    RpoChaserConfig, RpoComponentRunRequest, RpoTargetAttitudeConfig, RpoTargetConfig,
};
pub(crate) use service::{RpoComponentCompiler, RpoLaneRuntime};
pub use telemetry::{RpoComponentRunResponse, RpoRunOutcome, RpoTelemetry};
