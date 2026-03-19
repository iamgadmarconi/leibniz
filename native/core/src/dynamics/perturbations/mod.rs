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
mod transforms;

pub(crate) use build::build_many;
pub use composition::compose_dynamics;
pub use config::{DragConfig, PerturbationConfig, PerturbationKind};
pub use diagnostics::{
    AccelDiagnostics, AccelTermSample, collect_accel_diagnostics, decimated_indices,
};
pub(crate) use registry::required_providers;

/// A perturbation contributes an additive acceleration in an inertial,
/// dimensional (km, km/s) coordinate system.
///
/// `r` and `v` are the spacecraft position/velocity relative to the
/// propagation origin (body-centered for two-body, heliocentric for n-body).
pub trait Perturbation: Send {
    fn term_id(&self) -> &'static str;
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]);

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
}

#[derive(Clone, Copy)]
struct StepSampleSlot<T: Copy> {
    key: usize,
    value: T,
}

pub struct PerturbationStepContext {
    vector_samples: [Option<StepSampleSlot<[f64; 3]>>; 2],
    rotation_samples: [Option<StepSampleSlot<rotation::RotationSnapshot>>; 2],
}

impl Default for PerturbationStepContext {
    fn default() -> Self {
        Self {
            vector_samples: [None; 2],
            rotation_samples: [None; 2],
        }
    }
}

impl PerturbationStepContext {
    pub fn vector_sample(
        &mut self,
        provider: &ephemeris::EphemerisProvider,
        sample: impl FnOnce() -> [f64; 3],
    ) -> [f64; 3] {
        // SAFETY: pointer address used as identity key; provider outlives this context
        let key = provider as *const ephemeris::EphemerisProvider as usize;
        if let Some(slot) = self.vector_samples[0] {
            if slot.key == key {
                return slot.value;
            }
        }
        if let Some(slot) = self.vector_samples[1] {
            if slot.key == key {
                return slot.value;
            }
        }

        let value = sample();
        if self.vector_samples[0].is_none() {
            self.vector_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.vector_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }

    pub fn rotation_sample(
        &mut self,
        provider: &rotation::RotationProvider,
        sample: impl FnOnce() -> rotation::RotationSnapshot,
    ) -> rotation::RotationSnapshot {
        // SAFETY: pointer address used as identity key; provider outlives this context
        let key = provider as *const rotation::RotationProvider as usize;
        if let Some(slot) = self.rotation_samples[0] {
            if slot.key == key {
                return slot.value;
            }
        }
        if let Some(slot) = self.rotation_samples[1] {
            if slot.key == key {
                return slot.value;
            }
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
