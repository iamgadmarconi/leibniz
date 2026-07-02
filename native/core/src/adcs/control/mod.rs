//! Attitude control layer (M4): controller inputs/outputs and the
//! `AttitudeController` seam.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; SI units (N*m torque, N*m*s momentum, A*m^2 dipole,
//! rad, rad/s).

pub mod pd;
pub mod registry;

pub use pd::{PdGains, QuaternionFeedbackPd};
pub use registry::{ControllerConfig, ControllerRegistry};

use super::{estimation::NavigationState, guidance::AttitudeReference};
use crate::runtime::errors::LeibnizResult;

/// Per-tick controller inputs (sense -> estimate -> guide -> CONTROL ->
/// allocate).
#[derive(Debug, Clone)]
pub struct ControlInputs<'a> {
    /// Tick time, seconds.
    pub t_s: f64,
    /// Control tick length, seconds.
    pub dt_s: f64,
    /// Current navigation state estimate.
    pub nav: &'a NavigationState,
    /// Commanded attitude reference.
    pub reference: &'a AttitudeReference,
    /// Current absolute axial wheel momenta, N*m*s, one per wheel — the
    /// plant feedback slot consumed by the M6 momentum manager. The PD
    /// controller ignores it.
    pub wheel_momenta_nms: &'a [f64],
}

/// Controller output command (body torque, magnetic dipole, or both).
///
/// The variant set is scaffold-frozen: [`ControllerOutput::Dipole`] and
/// [`ControllerOutput::Both`] are produced by nothing in M4 (B-dot detumble
/// and the momentum manager arrive in M6) but freeze the surface now so
/// downstream consumers match exhaustively — downstream matches must have
/// NO wildcard arm.
#[derive(Debug, Clone, PartialEq)]
pub enum ControllerOutput {
    /// Commanded body torque, N*m.
    BodyTorque { torque_b_nm: [f64; 3] },
    /// Commanded magnetic dipole, A*m^2.
    Dipole { dipole_a_m2: [f64; 3] },
    /// Commanded body torque (N*m) plus magnetic dipole (A*m^2).
    Both {
        torque_b_nm: [f64; 3],
        dipole_a_m2: [f64; 3],
    },
}

/// Attitude controller seam — THE native extension point of the FSW stack:
/// compiled control laws implement this trait and are name-resolved from
/// declarative configuration via [`ControllerRegistry`].
pub trait AttitudeController: Send {
    /// Stable controller identifier.
    fn controller_id(&self) -> &'static str;

    /// Compute the control command for this tick.
    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput>;

    /// Reset internal controller state (integrators, filters). Called by
    /// the `FswPipeline` on every guidance mode transition. Memoryless
    /// controllers (e.g. the M4 PD) implement this as an explicit,
    /// documented no-op.
    fn reset(&mut self);
}
