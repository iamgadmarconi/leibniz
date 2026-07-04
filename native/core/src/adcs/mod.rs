//! ADCS closed-loop flight-software stack (milestone M4).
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
pub use estimation::{AttitudeEstimator, AttitudeTruth, NavigationState, PerfectNav};
pub use guidance::{
    AntennaAlign, AttitudeGuidance, AttitudeReference, GroundStationTrack, GuidanceContext,
    GuidanceModeConfig, GuidanceModeRegistry, GuidanceTargetQuery, InertialHold, LvlhHold,
    ModeManager, ModeTimeline, ModeTimelineEntry, TargetTrack,
};
pub use pipeline::{FswPipeline, FswTickOutput};
pub use sensors::{AttitudeSensor, Measurement, MeasurementKind};
pub use simulation::{
    AocsSimulationRequest, AocsSimulationResponse, AocsSimulationService, EstimatorConfig,
    PreparedAocsSimulation,
};
