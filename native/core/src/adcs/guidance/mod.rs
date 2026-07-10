//! Attitude guidance layer (M4): attitude references, guidance modes, and
//! the mode timeline/manager driving reference generation.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); rotational SI units (rad, rad/s,
//! rad/s^2); translational km, km/s.

pub mod modes;
pub mod pointing;
pub mod profile;
pub mod rpo_modes;
pub mod slew;
pub mod timeline;

pub use modes::{AntennaAlign, GuidanceModeConfig, GuidanceModeRegistry, InertialHold, LvlhHold};
pub use pointing::{GroundTargetTrack, SunPointing, VelocityAligned};
pub use profile::{Detumble, MAX_ADCS_GUIDANCE_PROFILE_POINTS, QuaternionProfile};
pub use rpo_modes::{PortAlignment, TargetPointing};
pub use slew::SlewConfig;
pub use timeline::{MAX_ADCS_GUIDANCE_ENTRIES, ModeManager, ModeTimeline, ModeTimelineEntry};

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
    /// rad/s^2 (zero for all steady modes; populated by M6 eigenaxis slew
    /// shaping).
    pub alpha_ref_b_rad_s2: [f64; 3],
}

/// Target docking-port geometry in the TARGET body frame, carried on the
/// per-tick RPO target slot for port-alignment guidance.
///
/// FROZEN conventions: `position_b_m` is the port lever arm in SI meters;
/// `boresight_b` (outward approach axis) and `reference_b` (roll
/// reference) are unit directions in the target body frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TargetPortGeometry {
    /// Port position in the target body frame, meters.
    pub position_b_m: [f64; 3],
    /// Outward approach axis in the target body frame (unit).
    pub boresight_b: [f64; 3],
    /// Roll-reference direction in the target body frame (unit).
    pub reference_b: [f64; 3],
}

/// Per-tick RPO target slot: the target vehicle state the RPO attitude
/// modes (M9 `TargetPointing` / `PortAlignment`) point at. ALWAYS `None`
/// for ADCS-only component runs; the RPO component lane populates it.
///
/// FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
/// body-to-inertial; translational km, km/s; rotational SI (rad/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RpoGuidanceTarget {
    /// Target inertial position, km.
    pub position_i_km: [f64; 3],
    /// Target inertial velocity, km/s.
    pub velocity_i_km_s: [f64; 3],
    /// Target body-to-inertial quaternion, scalar-first Hamilton.
    pub q_bi: Quat,
    /// Target body angular rate, rad/s.
    pub omega_b_rad_s: [f64; 3],
    /// Target docking-port geometry (required by port-alignment guidance).
    pub port: Option<TargetPortGeometry>,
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
    /// Unit spacecraft-to-sun direction on J2000 inertial axes, from
    /// `AocsEnvironment::sun_direction_i`; `None` when no sun model is
    /// configured.
    pub sun_direction_i: Option<[f64; 3]>,
    /// Per-tick RPO target slot (M9): populated ONLY by the RPO component
    /// lane; always `None` for ADCS-only component runs.
    pub target: Option<&'a RpoGuidanceTarget>,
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
