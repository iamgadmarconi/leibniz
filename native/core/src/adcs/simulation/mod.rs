//! Closed-loop AOCS simulation service (M4).
//!
//! Architecture: a validated [`AocsSimulationRequest`] is compiled by
//! [`AocsSimulationService::prepare`] into a [`PreparedAocsSimulation`]
//! (concrete attitude-only `RigidBodyDynamics` truth + assembled
//! `FswPipeline`), then [`AocsSimulationService::run`] drives one truth
//! integration segment per control tick via `propagate_segment`, swapping a
//! constant held command source between segments (the exact ZOH) and
//! renormalizing the quaternion block at every segment handoff. The
//! prepare/run split and `run_observed("adcs.simulate", ...)` wrapper
//! mirror `PropagationService` (`dynamics/propagation/service.rs`).
//!
//! FROZEN tick order (see `adcs/pipeline.rs`): sense -> estimate -> guide
//! -> control -> allocate.
//!
//! Determinism contract: identical requests give bit-identical responses.
//! Tick times are computed multiplicatively (never accumulated), and the
//! only RNG streams are the per-sensor substreams
//! `SeededRng::substream(seed, "adcs.sensors.<name>")` derived by the
//! `FswPipeline` — none exist in M4 because the sensor list is empty (the
//! seed plumbing is frozen for M5).

pub mod nav_telemetry;
pub mod request;
pub mod service;
pub(crate) mod telemetry;

pub use nav_telemetry::NavTelemetry;
pub use request::{AocsSimulationRequest, EstimatorConfig};
pub use service::{AocsSimulationResponse, AocsSimulationService, PreparedAocsSimulation};
