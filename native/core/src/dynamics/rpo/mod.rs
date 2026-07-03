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

pub mod cw;
pub mod relative;
pub mod target_ephemeris;

pub use cw::{CwModel, CwTwoImpulseSolution, RelativeMotionModel};
pub use relative::{PortRelativeState, RelativeState};
pub use target_ephemeris::{
    RecordedAttitudeSource, ScriptedAttitudeMode, SunPositionFn, TargetAttitudeSource,
    TargetEphemeris, TrajectoryTargetEphemeris,
};
