//! Closed-loop AOCS simulation service (introduced in M4; extended through
//! M6 with sensors/estimation, guidance/slew, controllers, momentum
//! management, and CMG/RCS truth actuators).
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
//! `FswPipeline` (empty sensor lists derive no streams).

pub mod batch;
pub mod nav_telemetry;
pub mod request;
pub mod service;
pub(crate) mod telemetry;

pub use batch::{
    AdcsBatchItemResult, BatchAocsSimulationResponse, BatchAocsSimulationService,
    MAX_ADCS_BATCH_SIZE,
};
pub use nav_telemetry::NavTelemetry;
// Crate-internal seams raised for the RPO simulation service (M9): the
// RPO run loop reuses the adcs truth-decode / segment-grid / telemetry
// internals instead of re-implementing them.
pub(crate) use nav_telemetry::NavTelemetryRecorder;
pub use request::{AocsSimulationRequest, CoupledTruthConfig, EstimatorConfig};
pub use service::{
    AocsLaneRuntime, AocsSimulationResponse, AocsSimulationService, PreparedAocsSimulation,
};
pub(crate) use service::{
    HeldCommands, build_allocator_chain, build_fsw_pipeline, build_segment_t_eval, decode_truth,
    record_nav_tick, renormalize_quat_block, step_event_free_segment,
};
pub(crate) use telemetry::AocsTelemetryRecorder;
