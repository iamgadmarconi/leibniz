//! Rendezvous and proximity operations (RPO) foundations — M8.
//!
//! # FROZEN Conventions
//!
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`); single home
//!   [`crate::math::numerics::quaternion`].
//! - Relative-state frame: target-centered RSW/LVLH built from
//!   `rsw_basis_from_rv` (rows R radial, S along-track, W cross-track;
//!   `environment/frames/math.rs:189`).
//! - Relative translational state order `[x, y, z, vx, vy, vz]` in km and
//!   km/s. CW axes: x radial, y along-track, z cross-track.
//! - [`PortRelativeState`] quantities are SI meters; the km-to-meters factor
//!   `1e3` inside [`PortRelativeState::compute`] is a named, documented
//!   conversion point.
//! - CW is a guidance/planning model ONLY; truth is always full nonlinear
//!   propagation.
//! - Impulses are applied at tick boundaries, right-continuously.
//! - Delta-v rotates LVLH-to-inertial via the TRANSPOSE of the
//!   `rsw_basis_from_rv` rows.
//! - Burns plan from PRE-BURN relative-navigation estimates.

pub mod attitude_modes;
pub mod burns;
pub mod cw;
pub mod glideslope;
pub mod guidance;
pub mod navigation;
pub mod profiles;
pub mod relative;
pub mod sequencer;
pub mod simulation;
pub mod target_ephemeris;

pub use attitude_modes::{PortAlignment, TargetPointing};
pub use burns::{BurnExecutor, BurnKind, BurnRecord};
pub use cw::{CwModel, CwTwoImpulseSolution, RelativeMotionModel};
pub use glideslope::{glideslope_duration, glideslope_range_at};
pub use guidance::{
    PhaseActivation, TranslationalCommand, TranslationalGuidance, TranslationalGuidanceConfig,
    TranslationalGuidanceContext, TranslationalGuidanceRegistry,
};
pub use navigation::{
    RelativeNavConfig, RelativeNavigation, TruthRelativeNavigation, build_relative_navigation,
};
pub use profiles::ApproachProfile;
pub use relative::{PortRelativeState, RelativeState};
pub use sequencer::{
    ExitReason, PhaseTransitionRecord, RpoAbortPolicy, RpoExitRule, RpoPhaseSpec, RpoSequencer,
    SequencerStep,
};
pub use simulation::{
    RpoChaserConfig, RpoRunOutcome, RpoSimulationRequest, RpoSimulationResponse,
    RpoSimulationService, RpoTargetAttitudeConfig, RpoTargetConfig, RpoTelemetry,
};
pub use target_ephemeris::{
    RecordedAttitudeSource, ScriptedAttitudeMode, SunPositionFn, TargetAttitudeSource,
    TargetEphemeris, TrajectoryTargetEphemeris,
};
