//! Additive body-frame environmental torque models (mirror of the
//! `Perturbation` architecture). Torques are N*m in body axes; models must
//! never panic. Physical no-load conditions return zero, while invalid state
//! and environment/provider failures return `LeibnizError`.
//!
//! Built-ins: gravity-gradient (M1) plus the M2 environmental models —
//! magnetic (residual dipole x B), aero and SRP (cannonball force x CP
//! offset, SRP sharing the `environment::eclipse` shadow functions).
//! Unified propagation derives the exact provider-world facets for magnetic,
//! aero, and SRP before constructing this registry; provider access never
//! selects or changes the translational force model.
pub(crate) mod build;
pub mod config;
pub mod diagnostics;
pub(crate) mod gravity_gradient;

pub(crate) mod aero;
pub(crate) mod magnetic;
pub(crate) mod srp;
#[cfg(test)]
mod tests_m2;

pub use build::MAX_TORQUE_MODELS;
#[allow(unused_imports)]
pub(crate) use build::{build_torque_models, validate_torque_model_count};
pub use config::TorqueModelConfig;
pub use diagnostics::{TorqueDiagnostics, TorqueTermSample};
#[allow(unused_imports)]
pub(crate) use diagnostics::{TorqueDiagnosticsProvider, collect_torque_diagnostics};

use crate::{
    dynamics::dynamics::perturbations::PerturbationStepContext,
    environment::atmosphere::DensityProvenance, math::numerics::quaternion::Quat,
    runtime::errors::LeibnizResult,
};

/// Torque vector and metadata produced by one model evaluation.
#[derive(Debug, Clone)]
pub struct TorqueEvaluation {
    pub torque_b_nm: [f64; 3],
    pub density_provenance: Option<DensityProvenance>,
}

impl TorqueEvaluation {
    pub const fn new(torque_b_nm: [f64; 3]) -> Self {
        Self {
            torque_b_nm,
            density_provenance: None,
        }
    }

    pub const fn zero() -> Self {
        Self::new([0.0; 3])
    }

    pub fn with_density_provenance(mut self, provenance: DensityProvenance) -> Self {
        self.density_provenance = Some(provenance);
        self
    }
}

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
    ) -> LeibnizResult<TorqueEvaluation>;
}
