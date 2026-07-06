//! Closed-loop AOCS component runtime (introduced in M4; extended through
//! M6 with sensors/estimation, guidance/slew, controllers, momentum
//! management, and CMG/RCS truth actuators).
//!
//! Architecture: a validated [`AocsComponentRunRequest`] is a component-kernel
//! request compiled into a prepared ADCS component run (concrete
//! `RigidBodyDynamics` truth + assembled `FswPipeline`). The unified
//! simulation engine owns the lane runtime, drives one truth integration
//! segment per control tick via `propagate_segment`, swaps a constant held
//! command source between segments (the exact ZOH), and renormalizes the
//! quaternion block at every segment handoff.
//!
//! FROZEN tick order (see `adcs/pipeline.rs`): sense -> estimate -> guide
//! -> control -> allocate.
//!
//! Determinism contract: identical requests give bit-identical responses.
//! Tick times are computed multiplicatively (never accumulated), and the
//! only RNG streams are the per-sensor substreams
//! `SeededRng::substream(seed, "adcs.sensors.<name>")` derived by the
//! `FswPipeline` (empty sensor lists derive no streams).

pub mod nav_telemetry;
pub mod request;
mod service;
pub(crate) mod telemetry;

pub use nav_telemetry::NavTelemetry;
// Crate-internal seams raised for the RPO component service (M9): the
// RPO run loop reuses the adcs truth-decode / segment-grid / telemetry
// internals instead of re-implementing them.
pub(crate) use nav_telemetry::NavTelemetryRecorder;
pub use request::{AocsComponentRunRequest, CoupledTruthConfig, EstimatorConfig};
pub use service::AocsComponentRunResponse;
pub(crate) use service::{
    AocsComponentCompiler, AocsLaneRuntime, HeldCommands, build_allocator_chain,
    build_fsw_pipeline, build_segment_t_eval, decode_truth, record_nav_tick,
    renormalize_quat_block, step_event_free_segment,
};
pub(crate) use telemetry::AocsTelemetryRecorder;
