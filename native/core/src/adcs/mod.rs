//! ADCS closed-loop flight-software stack (milestone M5: sensor models,
//! AOCS environment facade, MEKF estimation, navigation telemetry on top
//! of the M4 closed loop).
//!
//! Layering: `adcs` depends on `mission`, `dynamics`, `environment`, and
//! `math` — never the reverse. No serde or PyO3 anywhere in this module
//! (native/core domain code stays transport-free).
//!
//! FROZEN conventions (violations are defects):
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`), single home `math/numerics/quaternion.rs`.
//! - Units: translational km, km/s; rotational SI (rad, rad/s, N*m,
//!   kg*m^2, A*m^2, tesla). Conversions only at named, documented points.
//! - Truth/FSW seam: the single shared `ActuatorCommands` struct
//!   (`dynamics/attitude/commands.rs`) applied through the right-continuous
//!   ZOH actuator command source.
//! - Tick order: sense -> estimate -> guide -> control -> allocate.
//! - Determinism: `SeededRng` substreams from `math/rng.rs` only;
//!   bit-identical replay is a test invariant.

pub mod allocation;
pub mod control;
pub mod estimation;
pub mod guidance;
pub mod pipeline;
pub mod sensors;
pub mod simulation;

pub use allocation::{
    AllocationResult, TorqueAllocator, WheelAllocatorConfig, WheelPseudoinverseAllocator,
};
pub use control::{
    AttitudeController, ControlInputs, ControllerConfig, ControllerOutput, ControllerRegistry,
    PdGains, QuaternionFeedbackPd,
};
pub use estimation::{
    AttitudeEstimator, AttitudeTruth, EstimatorUpdateRecord, InitialAttitude, Mekf, MekfConfig,
    NavigationState, PerfectNav, triad_attitude,
};
pub use guidance::{
    AttitudeGuidance, AttitudeReference, GuidanceContext, GuidanceModeConfig, GuidanceModeRegistry,
    InertialHold, LvlhHold, ModeManager, ModeTimeline, ModeTimelineEntry,
};
pub use pipeline::{FswPipeline, FswTickOutput};
pub use sensors::{
    AnalyticAocsEnvironment, AocsEnvironment, AocsEnvironmentSpec, AttitudeSensor, EclipseSpec,
    GyroSensor, MagnetometerSensor, Measurement, MeasurementKind, NullAocsEnvironment,
    OrbitKnowledgeSensor, SensorDropoutRecord, SensorSuiteSpec, StarTrackerSensor, SunModelSpec,
    SunSensor, build_aocs_environment, build_sensor_suite,
};
pub use simulation::{
    AocsSimulationRequest, AocsSimulationResponse, AocsSimulationService, EstimatorConfig,
    NavTelemetry, PreparedAocsSimulation,
};
