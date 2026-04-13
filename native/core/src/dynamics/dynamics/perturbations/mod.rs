pub(crate) mod build;
pub(crate) mod composition;
pub mod config;
pub(crate) mod diagnostics;
pub mod drag;
pub mod egm_coefficients;
pub(crate) mod egm_service;
pub mod ephemeris;
pub mod gravity;
pub mod gravity_egm2008;
pub mod registry;
pub mod rotation;
pub mod srp;
pub mod thrust;
mod transforms;

use std::sync::Arc;

pub(crate) use build::build_many;
pub(crate) use composition::compose_dynamics;
pub use config::{DragConfig, PerturbationConfig, PerturbationKind};
pub(crate) use diagnostics::collect_accel_diagnostics;
pub use diagnostics::{AccelDiagnostics, AccelTermSample};

use crate::{dynamics::dynamics::providers::ProviderQuery, mission::scenario::BodyId};

/// Bundled provider references for perturbation construction.
///
/// Built once per perturbation body from the provider facet and then threaded
/// into the specific perturbation constructor for that body.
#[derive(Clone, Default)]
pub(crate) struct PerturbationProviders {
    pub ephemeris: Option<Arc<ephemeris::EphemerisProvider>>,
    pub rotation: Option<Arc<rotation::RotationProvider>>,
    pub sun: Option<Arc<ephemeris::EphemerisProvider>>,
    pub central_body_rotation: Option<Arc<rotation::RotationProvider>>,
}

impl PerturbationProviders {
    pub(crate) fn from_providers<Q>(env: &Q, body_id: &BodyId) -> Self
    where
        Q: ProviderQuery + ?Sized,
    {
        Self {
            ephemeris: env.body_provider(body_id).cloned(),
            rotation: env.rotation_provider(body_id).cloned(),
            sun: env.sun_provider().cloned(),
            central_body_rotation: env.central_body_rotation().cloned(),
        }
    }
}

/// A perturbation contributes an additive acceleration in an inertial,
/// dimensional (km, km/s) coordinate system.
///
/// `r` and `v` are the spacecraft position/velocity relative to the
/// propagation origin (body-centered for two-body, heliocentric for n-body).
pub trait Perturbation: Send {
    fn term_id(&self) -> &'static str;
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]);

    fn acceleration_for_state(&self, t: f64, state: &[f64], a_out: &mut [f64; 3]) {
        let Some(position) = state.get(0..3) else {
            return;
        };
        let Some(velocity) = state.get(3..6) else {
            return;
        };
        self.acceleration(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            a_out,
        );
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        _step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        self.acceleration(t, r, v, a_out);
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        let Some(position) = state.get(0..3) else {
            return;
        };
        let Some(velocity) = state.get(3..6) else {
            return;
        };
        self.acceleration_with_context(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            step,
            a_out,
        );
    }

    fn mass_derivative_for_state(&self, _t: f64, _state: &[f64]) -> f64 {
        0.0
    }

    fn mass_derivative_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        _step: &mut PerturbationStepContext,
    ) -> f64 {
        self.mass_derivative_for_state(t, state)
    }
}

#[derive(Clone, Copy)]
struct StepSampleSlot<T: Copy> {
    key: usize,
    value: T,
}

#[derive(Default)]
pub struct PerturbationStepContext {
    vector_samples: [Option<StepSampleSlot<[f64; 3]>>; 2],
    rotation_samples: [Option<StepSampleSlot<rotation::RotationSnapshot>>; 2],
}

impl PerturbationStepContext {
    pub fn vector_sample(
        &mut self,
        provider: &ephemeris::EphemerisProvider,
        sample: impl FnOnce() -> [f64; 3],
    ) -> [f64; 3] {
        // SAFETY: pointer address used as identity key; provider outlives this context
        let key = provider as *const ephemeris::EphemerisProvider as usize;
        if let Some(slot) = self.vector_samples[0]
            && slot.key == key
        {
            return slot.value;
        }
        if let Some(slot) = self.vector_samples[1]
            && slot.key == key
        {
            return slot.value;
        }

        let value = sample();
        if self.vector_samples[0].is_none() {
            self.vector_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.vector_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }

    pub(crate) fn rotation_sample(
        &mut self,
        provider: &rotation::RotationProvider,
        sample: impl FnOnce() -> rotation::RotationSnapshot,
    ) -> rotation::RotationSnapshot {
        // SAFETY: pointer address used as identity key; provider outlives this context
        let key = provider as *const rotation::RotationProvider as usize;
        if let Some(slot) = self.rotation_samples[0]
            && slot.key == key
        {
            return slot.value;
        }
        if let Some(slot) = self.rotation_samples[1]
            && slot.key == key
        {
            return slot.value;
        }

        let value = sample();
        if self.rotation_samples[0].is_none() {
            self.rotation_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.rotation_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }
}
