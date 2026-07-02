//! Additive body-frame environmental torque models (mirror of the
//! `Perturbation` architecture). Torques are N*m in body axes; models must
//! never panic and return [0.0; 3] on degenerate inputs.
//!
//! Built-ins: gravity-gradient (M1) plus the M2 environmental models —
//! magnetic (residual dipole x B), aero and SRP (cannonball force x CP
//! offset, SRP sharing the `environment::eclipse` shadow functions).
pub(crate) mod build;
pub mod config;
pub mod diagnostics;
pub(crate) mod gravity_gradient;

pub(crate) mod aero;
pub(crate) mod magnetic;
pub(crate) mod srp;
#[cfg(test)]
mod tests_m2;

#[allow(unused_imports)]
pub(crate) use build::build_torque_models;
pub use config::TorqueModelConfig;
pub use diagnostics::{TorqueDiagnostics, TorqueTermSample};
#[allow(unused_imports)]
pub(crate) use diagnostics::{TorqueDiagnosticsProvider, collect_torque_diagnostics};

use crate::{
    dynamics::dynamics::perturbations::PerturbationStepContext, math::numerics::quaternion::Quat,
};

/// Truth-state snapshot handed to torque models on every RHS evaluation.
/// position/velocity: inertial J2000 km, km/s. q_bi: unit-normalized
/// body-to-inertial quaternion. omega: body rate, rad/s.
#[derive(Debug, Clone, Copy)]
pub struct BodyAttitudeSnapshot {
    pub position_i_km: [f64; 3],
    pub velocity_i_km_s: [f64; 3],
    pub q_bi: Quat,
    pub omega_b_rad_s: [f64; 3],
}

/// Strategy for additive body-frame torques. `term_id` must be stable; the
/// diagnostics channel name is `torque.{term_id}.{index}`.
pub trait TorqueModel: Send {
    fn term_id(&self) -> &'static str;
    fn torque_b_nm(
        &self,
        t: f64,
        snapshot: &BodyAttitudeSnapshot,
        step: &mut PerturbationStepContext,
    ) -> [f64; 3];
}
