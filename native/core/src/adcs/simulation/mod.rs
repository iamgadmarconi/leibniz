//! Closed-loop AOCS component runtime (introduced in M4; extended through
//! M6 with sensors/estimation, guidance/slew, controllers, momentum
//! management, and CMG/RCS truth actuators).
//!
//! Architecture (K3 pure-FSW cutover): a validated [`AocsComponentRunRequest`]
//! is compiled into a prepared ADCS component run (an assembled `FswPipeline`
//! plus the attitude-only decode context). The unified simulation kernel owns
//! the `AocsFswRuntime` lane strategy, which reads kernel truth (the
//! authoritative `ObjectState` at each tick boundary and the latest dense
//! `TrajectoryInterval`), runs one FSW pipeline tick, and stages actuator
//! commands + telemetry. The lane's trajectory (universal dynamics) component is
//! the single writer of truth; the ADCS runtime owns no dynamics or integrator.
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
mod request;
mod sensor_telemetry;
mod service;
pub(crate) mod telemetry;

pub use nav_telemetry::NavTelemetry;
// Crate-internal seams raised for the RPO component service (M9, slimmed in
// K4): the RPO run loop reuses the adcs FSW-assembly / truth-decode /
// segment-grid / telemetry internals instead of re-implementing them.
pub(crate) use nav_telemetry::NavTelemetryRecorder;
pub(crate) use request::AocsComponentRunRequest;
pub use request::EstimatorConfig;
pub(crate) use sensor_telemetry::SensorTelemetryRecorder;
pub use sensor_telemetry::{SensorTelemetry, SensorTelemetryData};
pub use service::AocsComponentRunResponse;
pub(crate) use service::{
    AocsComponentCompiler, AocsFswRuntime, FswTrajectoryInterval, PreparedAocsComponentRun,
    build_allocator_chain, build_fsw_pipeline, build_segment_t_eval, decode_truth, record_nav_tick,
    renormalize_quat_block,
};
pub(crate) use telemetry::AocsTelemetryRecorder;
