//! Attitude guidance layer (M4): attitude references, guidance modes, and
//! the mode timeline/manager driving reference generation.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); rotational SI units (rad, rad/s,
//! rad/s^2); translational km, km/s.

pub mod modes;
pub mod timeline;

pub use modes::{
    AntennaAlign, GroundStationTrack, GuidanceModeConfig, GuidanceModeRegistry, InertialHold,
    LvlhHold, TargetTrack,
};
pub use timeline::{ModeManager, ModeTimeline, ModeTimelineEntry};

use super::estimation::NavigationState;
use crate::{math::numerics::quaternion::Quat, runtime::errors::LeibnizResult};

/// Commanded attitude reference produced by a guidance mode.
#[derive(Debug, Clone, PartialEq)]
pub struct AttitudeReference {
    /// Desired body-to-inertial quaternion, scalar-first Hamilton.
    pub q_ri: Quat,
    /// Desired body rate expressed in the reference frame, rad/s.
    pub omega_ref_b_rad_s: [f64; 3],
    /// Desired body angular acceleration expressed in the reference frame,
    /// rad/s^2 (zero for both M4 modes; slot for M6 slew shaping).
    pub alpha_ref_b_rad_s2: [f64; 3],
}

/// Narrow guidance environment facet (C9 `GuidanceContext` env extension):
/// inertial kinematics of named tracking targets as a function of tick
/// time. This is the seam the closed-loop tracking modes
/// ([`GroundStationTrack`] / [`TargetTrack`]) query; implementations own
/// the target motion model (e.g. a rotating-Earth ground station, another
/// spacecraft's trajectory). Per the target-state facet-trait rule, modes
/// code against THIS narrow trait — never a full resolved environment.
/// The ADCS `AocsEnvironment` (M5/M6) subsumes this facet when it lands;
/// keep the trait surface identical rather than fork a second target
/// query.
///
/// # Contract
///
/// - `target_state_i` returns the target's inertial position (km) and
///   velocity (km/s) at tick time `t_s` (the simulation time axis).
/// - Implementations fail explicitly ([`crate::runtime::errors::LeibnizError::validation`])
///   for unknown target ids or times outside their validity; they never
///   silently return a placeholder state.
/// - Deterministic: identical `(target_id, t_s)` queries return identical
///   states (bit-identical replay is a test invariant).
pub trait GuidanceTargetQuery: Send + Sync + core::fmt::Debug {
    /// Inertial state `(position_km, velocity_km_s)` of the named tracking
    /// target at tick time `t_s`.
    fn target_state_i(&self, target_id: &str, t_s: f64) -> LeibnizResult<([f64; 3], [f64; 3])>;
}

/// Per-tick guidance evaluation context (sense -> estimate -> GUIDE ->
/// control -> allocate).
#[derive(Debug, Clone)]
pub struct GuidanceContext<'a> {
    /// Tick time, seconds.
    pub t_s: f64,
    /// Current navigation state estimate.
    pub nav: &'a NavigationState,
    /// Inertial orbit position, km.
    pub orbit_r_i_km: [f64; 3],
    /// Inertial orbit velocity, km/s.
    pub orbit_v_i_km_s: [f64; 3],
    /// Optional guidance environment facet (C9): inertial target
    /// kinematics for the closed-loop tracking modes. `None` means no
    /// target-tracking mode may be active — [`GroundStationTrack`] and
    /// [`TargetTrack`] fail loudly with a validation error rather than
    /// silently holding attitude.
    pub targets: Option<&'a dyn GuidanceTargetQuery>,
}

/// Attitude guidance mode seam.
pub trait AttitudeGuidance: Send {
    /// Stable mode identifier.
    fn mode_id(&self) -> &'static str;

    /// Evaluate the attitude reference for the given context.
    ///
    /// Implementations fail explicitly with a validation error on
    /// degenerate input; they never silently return identity attitude.
    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference>;
}
