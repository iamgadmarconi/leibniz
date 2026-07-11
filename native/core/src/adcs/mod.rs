//! ADCS closed-loop flight-software stack (milestone M6: full controller
//! set, guidance modes with eigenaxis slew shaping, CMG/MTQ/RCS allocation,
//! momentum management with desaturation telemetry, and coupled 6DOF truth
//! — on top of the M4 closed loop and the M5 sensor/MEKF layer).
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
//! - Tick order: sense -> estimate -> guide -> control -> momentum ->
//!   allocate (the momentum stage is skipped bit-identically when no
//!   momentum manager is configured).
//! - Determinism: `SeededRng` substreams from `math/rng.rs` only;
//!   bit-identical replay is a test invariant.

pub mod allocation;
pub mod control;
pub mod estimation;
pub(crate) mod fsw_control;
pub mod guidance;
pub mod pipeline;
pub mod sensors;
pub mod simulation;

pub use allocation::{
    AllocationFeedback, AllocationResult, CmgSteeringAllocator, CmgSteeringConfig,
    CompositeAllocator, MtqAllocator, RcsAllocator, RcsAllocatorConfig, TorqueAllocator,
    WheelAllocatorConfig, WheelPseudoinverseAllocator,
};
pub use control::{
    AttitudeController, BdotConfig, BdotController, ControlInputs, ControllerConfig,
    ControllerOutput, ControllerRegistry, LqrConfig, LqrController, MomentumManager,
    MomentumManagerConfig, PdGains, PidController, PidGains, QuaternionFeedbackPd, RcsDesatConfig,
    SCRIPTED_INPUT_DIM, ScriptedController, ScriptedControllerConfig, ScriptedOutputKind,
};
pub use estimation::{
    AttitudeEstimator, AttitudeTruth, EstimatorUpdateRecord, InitialAttitude, Mekf, MekfConfig,
    NavigationState, PerfectNav, triad_attitude,
};
pub(crate) use fsw_control::{
    FswControlInputs, FswControlSpec, validated_gyro_interior_multiplicity,
};
pub use guidance::{
    AntennaAlign, AttitudeGuidance, AttitudeReference, Detumble, GroundTargetTrack,
    GuidanceContext, GuidanceModeConfig, GuidanceModeRegistry, InertialHold, LvlhHold, ModeManager,
    ModeTimeline, ModeTimelineEntry, QuaternionProfile, RpoGuidanceTarget, SlewConfig, SunPointing,
    TargetPortGeometry, VelocityAligned,
};
pub use pipeline::{FswPipeline, FswTickOutput};
pub use sensors::{
    AnalyticAocsEnvironment, AocsEnvironment, AocsEnvironmentSpec, AttitudeSensor, EclipseSpec,
    GyroSensor, MagnetometerSensor, Measurement, MeasurementKind, NullAocsEnvironment,
    OrbitKnowledgeSensor, SensorDropoutRecord, SensorKind, SensorSuiteSpec, SensorTickSample,
    StarTrackerSensor, SunModelSpec, SunSensor, build_aocs_environment, build_sensor_suite,
};
pub(crate) use simulation::AocsComponentRunRequest;
pub use simulation::{
    AocsComponentRunResponse, EstimatorConfig, NavTelemetry, SensorTelemetry, SensorTelemetryData,
};
