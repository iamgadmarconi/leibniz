pub mod atmospheric_flow;
pub(crate) mod build;
pub(crate) mod composition;
pub mod config;
pub(crate) mod diagnostics;
pub mod drag;
pub mod ephemeris;
pub mod gravity;
pub mod gravity_spherical_harmonic;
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
pub use diagnostics::{
    AccelDiagnostics, AccelDiagnosticsBatchBudget, AccelDiagnosticsShape, AccelTermSample,
};

use crate::{
    dynamics::dynamics::providers::ProviderQuery,
    environment::atmosphere::DensityProvenance,
    mission::scenario::BodyRegistryKey,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Metadata produced by one perturbation evaluation.
#[derive(Debug, Clone, Default)]
pub struct PerturbationEvaluation {
    pub density_provenance: Option<DensityProvenance>,
}

/// State layout required to evaluate one configured perturbation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PerturbationStateRequirement {
    /// Position and velocity are sufficient. A mass-bearing state is also
    /// accepted because its first six fields have the same meaning.
    Translational,
    /// Position, velocity, and a finite strictly-positive runtime mass are
    /// required.
    TranslationalMass,
}

impl PerturbationStateRequirement {
    const fn expected_description(self) -> &'static str {
        match self {
            Self::Translational => "a translational 6-state or translational-mass 7-state",
            Self::TranslationalMass => "a translational-mass 7-state",
        }
    }

    fn validate(self, term_id: &str, state: &[f64]) -> LeibnizResult<()> {
        let length_is_valid = match self {
            Self::Translational => matches!(state.len(), 6 | 7),
            Self::TranslationalMass => state.len() == 7,
        };
        if !length_is_valid {
            return Err(LeibnizError::validation(format!(
                "perturbation '{term_id}' requires {}, got {} values",
                self.expected_description(),
                state.len()
            )));
        }
        if let Some((index, value)) = state
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "perturbation '{term_id}' state[{index}] must be finite, got {value}"
            )));
        }
        if self == Self::TranslationalMass && state[6] <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "perturbation '{term_id}' requires runtime mass > 0 kg, got {}",
                state[6]
            )));
        }
        Ok(())
    }
}

/// One complete, finite perturbation contribution.
///
/// Composition consumes this value atomically: a component cannot publish
/// acceleration while silently losing its mass flow or provenance, and no
/// non-finite component can enter the derivative accumulator.
#[derive(Debug, Clone)]
pub struct PerturbationSample {
    acceleration_km_s2: [f64; 3],
    mass_derivative_kg_s: f64,
    evaluation: PerturbationEvaluation,
}

impl PerturbationSample {
    fn new(
        term_id: &str,
        acceleration_km_s2: [f64; 3],
        mass_derivative_kg_s: f64,
        evaluation: PerturbationEvaluation,
    ) -> LeibnizResult<Self> {
        if let Some((index, value)) = acceleration_km_s2
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::runtime(format!(
                "perturbation '{term_id}' produced non-finite acceleration[{index}]={value}"
            )));
        }
        if !mass_derivative_kg_s.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "perturbation '{term_id}' produced non-finite mass derivative {mass_derivative_kg_s}"
            )));
        }
        Ok(Self {
            acceleration_km_s2,
            mass_derivative_kg_s,
            evaluation,
        })
    }

    pub const fn acceleration_km_s2(&self) -> [f64; 3] {
        self.acceleration_km_s2
    }

    pub const fn mass_derivative_kg_s(&self) -> f64 {
        self.mass_derivative_kg_s
    }

    pub const fn evaluation(&self) -> &PerturbationEvaluation {
        &self.evaluation
    }
}

/// Bundled provider references for perturbation construction.
///
/// Built once per perturbation body from the provider facet and then threaded
/// into the specific perturbation constructor for that body.
#[derive(Clone, Default)]
pub(crate) struct PerturbationProviders {
    pub ephemeris: Option<Arc<ephemeris::EphemerisProvider>>,
    pub rotation: Option<Arc<rotation::RotationProvider>>,
    pub sun: Option<Arc<ephemeris::EphemerisProvider>>,
}

impl PerturbationProviders {
    pub(crate) fn from_providers<Q>(env: &Q, body_id: &BodyRegistryKey) -> Self
    where
        Q: ProviderQuery + ?Sized,
    {
        Self {
            ephemeris: env.body_provider(body_id).cloned(),
            rotation: env.rotation_provider(body_id).cloned(),
            sun: env.sun_provider().cloned(),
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

    fn required_state_layout(&self) -> PerturbationStateRequirement {
        PerturbationStateRequirement::Translational
    }

    fn acceleration(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation>;

    fn acceleration_for_state(
        &self,
        t: f64,
        state: &[f64],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        self.required_state_layout()
            .validate(self.term_id(), state)?;
        let position = &state[0..3];
        let velocity = &state[3..6];
        let mut sample_acceleration = [0.0; 3];
        let evaluation = self.acceleration(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            &mut sample_acceleration,
        )?;
        PerturbationSample::new(self.term_id(), sample_acceleration, 0.0, evaluation.clone())?;
        for (output, contribution) in a_out.iter_mut().zip(sample_acceleration) {
            *output += contribution;
        }
        Ok(evaluation)
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        _step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        self.acceleration(t, r, v, a_out)
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        self.required_state_layout()
            .validate(self.term_id(), state)?;
        let position = &state[0..3];
        let velocity = &state[3..6];
        let mut sample_acceleration = [0.0; 3];
        let evaluation = self.acceleration_with_context(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            step,
            &mut sample_acceleration,
        )?;
        PerturbationSample::new(self.term_id(), sample_acceleration, 0.0, evaluation.clone())?;
        for (output, contribution) in a_out.iter_mut().zip(sample_acceleration) {
            *output += contribution;
        }
        Ok(evaluation)
    }

    fn mass_derivative_for_state(&self, _t: f64, _state: &[f64]) -> LeibnizResult<f64> {
        Ok(0.0)
    }

    fn mass_derivative_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        _step: &mut PerturbationStepContext,
    ) -> LeibnizResult<f64> {
        self.mass_derivative_for_state(t, state)
    }

    /// Evaluate acceleration metadata and mass derivative as one physical
    /// sample. Stateful perturbations override this hook so force and mass
    /// flow cannot observe different provider or command values within one
    /// RHS evaluation.
    fn evaluate_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<(PerturbationEvaluation, f64)> {
        let evaluation = self.acceleration_for_state_with_context(t, state, step, a_out)?;
        let mass_derivative = self.mass_derivative_for_state_with_context(t, state, step)?;
        Ok((evaluation, mass_derivative))
    }

    /// Evaluate this component into one validated sample without mutating a
    /// shared derivative accumulator.
    fn sample_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        include_mass_derivative: bool,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<PerturbationSample> {
        if !t.is_finite() {
            return Err(LeibnizError::validation(format!(
                "perturbation '{}' evaluation time must be finite, got {t}",
                self.term_id()
            )));
        }
        self.required_state_layout()
            .validate(self.term_id(), state)?;
        if self.required_state_layout() == PerturbationStateRequirement::TranslationalMass
            && !include_mass_derivative
        {
            return Err(LeibnizError::validation(format!(
                "perturbation '{}' requires a translational-mass composition layout",
                self.term_id()
            )));
        }

        let mut acceleration = [0.0; 3];
        let (evaluation, mass_derivative) = if include_mass_derivative {
            self.evaluate_for_state_with_context(t, state, step, &mut acceleration)?
        } else {
            (
                self.acceleration_for_state_with_context(t, state, step, &mut acceleration)?,
                0.0,
            )
        };
        PerturbationSample::new(self.term_id(), acceleration, mass_derivative, evaluation)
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
    state_samples: [Option<StepSampleSlot<[f64; 6]>>; 2],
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

    pub(crate) fn state_sample(
        &mut self,
        provider: &ephemeris::EphemerisProvider,
        sample: impl FnOnce() -> [f64; 6],
    ) -> [f64; 6] {
        let key = provider as *const ephemeris::EphemerisProvider as usize;
        if let Some(slot) = self.state_samples[0]
            && slot.key == key
        {
            return slot.value;
        }
        if let Some(slot) = self.state_samples[1]
            && slot.key == key
        {
            return slot.value;
        }

        let value = sample();
        if self.state_samples[0].is_none() {
            self.state_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.state_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }

    pub(crate) fn rotation_sample(
        &mut self,
        provider: &rotation::RotationProvider,
        sample: impl FnOnce() -> LeibnizResult<rotation::RotationSnapshot>,
    ) -> LeibnizResult<rotation::RotationSnapshot> {
        // SAFETY: pointer address used as identity key; provider outlives this context
        let key = provider as *const rotation::RotationProvider as usize;
        if let Some(slot) = self.rotation_samples[0]
            && slot.key == key
        {
            return Ok(slot.value);
        }
        if let Some(slot) = self.rotation_samples[1]
            && slot.key == key
        {
            return Ok(slot.value);
        }

        let value = sample()?;
        if self.rotation_samples[0].is_none() {
            self.rotation_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.rotation_samples[1] = Some(StepSampleSlot { key, value });
        }
        Ok(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct PhysicalZeroPerturbation(&'static str);

    struct InvalidComponent;

    struct ProviderFacetWithUnconsumedDependency;

    impl ProviderQuery for ProviderFacetWithUnconsumedDependency {
        fn body_provider(
            &self,
            _id: &BodyRegistryKey,
        ) -> Option<&Arc<ephemeris::EphemerisProvider>> {
            None
        }

        fn rotation_provider(
            &self,
            _id: &BodyRegistryKey,
        ) -> Option<&Arc<rotation::RotationProvider>> {
            None
        }

        fn sun_provider(&self) -> Option<&Arc<ephemeris::EphemerisProvider>> {
            None
        }

        fn central_body_provider(&self) -> Option<&Arc<ephemeris::EphemerisProvider>> {
            panic!("the perturbation provider bundle must not request unused dependencies")
        }
    }

    impl Perturbation for PhysicalZeroPerturbation {
        fn term_id(&self) -> &'static str {
            self.0
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            _a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            Ok(PerturbationEvaluation::default())
        }
    }

    impl Perturbation for InvalidComponent {
        fn term_id(&self) -> &'static str {
            "invalid"
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            a_out[2] = f64::INFINITY;
            Ok(PerturbationEvaluation::default())
        }
    }

    #[test]
    fn perturbation_provider_bundle_contains_only_consumed_dependencies() {
        let body_id = BodyRegistryKey::new("earth").expect("test body id should be valid");
        let providers =
            PerturbationProviders::from_providers(&ProviderFacetWithUnconsumedDependency, &body_id);

        assert!(providers.ephemeris.is_none());
        assert!(providers.rotation.is_none());
        assert!(providers.sun.is_none());
    }

    #[test]
    fn physical_zero_force_cases_remain_successful_but_component_failure_is_error() {
        let state = [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        for physical_zero in ["eclipse", "vacuum", "zero_flow"] {
            let perturbation = PhysicalZeroPerturbation(physical_zero);
            let sample = perturbation
                .sample_for_state_with_context(
                    0.0,
                    &state,
                    false,
                    &mut PerturbationStepContext::default(),
                )
                .expect("a model-defined physical zero is a valid complete sample");
            assert_eq!(sample.acceleration_km_s2(), [0.0; 3]);
            assert_eq!(sample.mass_derivative_kg_s(), 0.0);
            assert!(sample.evaluation().density_provenance.is_none());
        }

        InvalidComponent
            .sample_for_state_with_context(
                0.0,
                &state,
                false,
                &mut PerturbationStepContext::default(),
            )
            .expect_err("non-finite component output must be rejected");
    }
}
