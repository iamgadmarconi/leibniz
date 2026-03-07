use std::collections::HashMap;
use std::sync::Arc;

use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::{ModelFactory, ModelSpec, PropagationDynamics};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::events::SurfaceEvent;
use crate::integrators::{EventFn, IntegratorConfig, IntegratorMethod};

#[derive(Debug, Clone)]
pub struct SampledVectorProviderSpec {
    pub positions: Arc<[f64]>,
    pub times: Arc<[f64]>,
}

#[derive(Debug, Clone)]
pub struct SampledRotationProviderSpec {
    pub matrices: Arc<[f64]>,
    pub times: Arc<[f64]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum VectorProviderRole {
    Sun,
    CentralBody,
}

impl VectorProviderRole {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Sun => "sun",
            Self::CentralBody => "central_body",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ProviderBundleSpec {
    pub vectors: HashMap<VectorProviderRole, SampledVectorProviderSpec>,
    pub rotation: Option<SampledRotationProviderSpec>,
}

impl ProviderBundleSpec {
    pub fn insert_vector(&mut self, role: VectorProviderRole, spec: SampledVectorProviderSpec) {
        self.vectors.insert(role, spec);
    }

    pub fn vector(&self, role: VectorProviderRole) -> Option<&SampledVectorProviderSpec> {
        self.vectors.get(&role)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        for (role, spec) in &self.vectors {
            validate_sampled_vector_spec(role.as_str(), spec)?;
        }
        if let Some(rotation) = &self.rotation {
            validate_sampled_rotation_spec("rotation", rotation)?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub enum EventLocator {
    PlaneCrossing { component: usize, value: f64 },
    SphereCrossing { radius: f64 },
}

impl EventLocator {
    pub fn from_native(
        event_type: Option<&str>,
        event_component: usize,
        event_value: f64,
    ) -> LeibnizResult<Option<Self>> {
        match event_type {
            Some("plane_crossing") => Ok(Some(Self::PlaneCrossing {
                component: event_component,
                value: event_value,
            })),
            Some("sphere_crossing") => Ok(Some(Self::SphereCrossing {
                radius: event_value,
            })),
            Some(other) => Err(LeibnizError::event_config(format!(
                "unknown event_type: '{other}'"
            ))),
            None => Ok(None),
        }
    }

    pub fn validate_for_dim(&self, model_dim: usize) -> LeibnizResult<()> {
        match self {
            Self::PlaneCrossing { component, .. } => {
                if *component >= model_dim {
                    return Err(LeibnizError::event_config(format!(
                        "plane_crossing event_component {} is out of range for model dimension {}",
                        component, model_dim
                    )));
                }
            }
            Self::SphereCrossing { .. } => {
                if model_dim < 3 {
                    return Err(LeibnizError::event_config(
                        "sphere_crossing requires a model dimension of at least 3",
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn build_event_fn(&self, model_dim: usize) -> LeibnizResult<EventFn<'static>> {
        self.validate_for_dim(model_dim)?;
        Ok(match self {
            Self::PlaneCrossing { component, value } => EventFn::Surface(SurfaceEvent::Plane {
                component: *component,
                value: *value,
                direction: None,
            }),
            Self::SphereCrossing { radius } => EventFn::Surface(SurfaceEvent::Sphere {
                radius: *radius,
                direction: None,
            }),
        })
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EventOptions {
    pub direction: i32,
    pub terminal: bool,
    pub xtol: f64,
    pub gtol: f64,
}

impl Default for EventOptions {
    fn default() -> Self {
        Self {
            direction: 0,
            terminal: true,
            xtol: 1e-12,
            gtol: 1e-12,
        }
    }
}

impl EventOptions {
    pub fn validate(self) -> LeibnizResult<Self> {
        if !(-1..=1).contains(&self.direction) {
            return Err(LeibnizError::event_config("direction must be -1, 0, or 1"));
        }
        if !self.xtol.is_finite() || self.xtol <= 0.0 {
            return Err(LeibnizError::event_config("xtol must be finite and > 0"));
        }
        if !self.gtol.is_finite() || self.gtol <= 0.0 {
            return Err(LeibnizError::event_config("gtol must be finite and > 0"));
        }
        Ok(self)
    }
}

pub enum PropagationModel {
    Spec(ModelSpec),
    Custom(Box<dyn PropagationDynamics>),
}

impl PropagationModel {
    pub fn build(self) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match self {
            Self::Spec(spec) => ModelFactory::build(&spec),
            Self::Custom(model) => Ok(model),
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::Spec(spec) => spec.expected_dim(),
            Self::Custom(model) => model.dim(),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DiagnosticsOptions {
    pub return_accel_diagnostics: bool,
    pub max_points: usize,
}

impl Default for DiagnosticsOptions {
    fn default() -> Self {
        Self {
            return_accel_diagnostics: false,
            max_points: 4000,
        }
    }
}

pub struct PropagationRequest {
    pub model: PropagationModel,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub providers: ProviderBundleSpec,
    pub event: Option<EventLocator>,
    pub event_options: EventOptions,
    pub diagnostics: DiagnosticsOptions,
}

pub struct PropagationRequestBuilder {
    model: PropagationModel,
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: IntegratorConfig,
    perturbations: Vec<PerturbationConfig>,
    providers: ProviderBundleSpec,
    event: Option<EventLocator>,
    event_options: EventOptions,
    diagnostics: DiagnosticsOptions,
}

impl PropagationRequestBuilder {
    pub fn new(
        model: PropagationModel,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
    ) -> Self {
        Self {
            model,
            y0,
            t_eval,
            integrator,
            perturbations: Vec::new(),
            providers: ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
        }
    }

    pub fn from_model_spec(
        model: ModelSpec,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
    ) -> Self {
        Self::new(PropagationModel::Spec(model), y0, t_eval, integrator)
    }

    pub fn from_custom_model(
        model: Box<dyn PropagationDynamics>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
    ) -> Self {
        Self::new(PropagationModel::Custom(model), y0, t_eval, integrator)
    }

    pub fn with_perturbations(mut self, perturbations: Vec<PerturbationConfig>) -> Self {
        self.perturbations = perturbations;
        self
    }

    pub fn with_providers(mut self, providers: ProviderBundleSpec) -> Self {
        self.providers = providers;
        self
    }

    pub fn with_event(mut self, event: Option<EventLocator>, event_options: EventOptions) -> Self {
        self.event = event;
        self.event_options = event_options;
        self
    }

    pub fn with_native_event_config(
        self,
        event_type: Option<&str>,
        event_component: usize,
        event_value: f64,
        event_options: EventOptions,
    ) -> LeibnizResult<Self> {
        Ok(self.with_event(
            EventLocator::from_native(event_type, event_component, event_value)?,
            event_options,
        ))
    }

    pub fn with_diagnostics(mut self, diagnostics: DiagnosticsOptions) -> Self {
        self.diagnostics = diagnostics;
        self
    }

    pub fn build(self) -> LeibnizResult<PropagationRequest> {
        let request = PropagationRequest {
            model: self.model,
            y0: self.y0,
            t_eval: self.t_eval,
            integrator: self.integrator,
            perturbations: self.perturbations,
            providers: self.providers,
            event: self.event,
            event_options: self.event_options,
            diagnostics: self.diagnostics,
        };
        request.validate()?;
        Ok(request)
    }
}

impl PropagationRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.y0.is_empty() {
            return Err(LeibnizError::validation("y0 must be non-empty"));
        }
        if self.y0.iter().any(|v| !v.is_finite()) {
            return Err(LeibnizError::validation("y0 must contain only finite values"));
        }
        if self.y0.len() != self.model.expected_dim() {
            return Err(LeibnizError::validation(format!(
                "y0 length ({}) does not match model dimension ({})",
                self.y0.len(),
                self.model.expected_dim()
            )));
        }
        if self.t_eval.len() < 2 {
            return Err(LeibnizError::validation("t_eval must have at least two entries"));
        }
        for window in self.t_eval.windows(2) {
            if !window[0].is_finite() || !window[1].is_finite() || window[1] <= window[0] {
                return Err(LeibnizError::validation(
                    "t_eval must be strictly increasing (forward integration only)",
                ));
            }
        }
        if matches!(self.integrator.method, IntegratorMethod::Fixed)
            && !matches!(self.integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::validation("order must be 4, 6, or 8"));
        }
        self.event_options.validate()?;
        if let Some(event) = &self.event {
            event.validate_for_dim(self.model.expected_dim())?;
        }
        self.providers.validate()?;
        Ok(())
    }

    pub fn build_event_fn(&self) -> LeibnizResult<Option<EventFn<'static>>> {
        self.event
            .as_ref()
            .map(|event| event.build_event_fn(self.model.expected_dim()))
            .transpose()
    }
}

fn validate_sampled_vector_spec(
    name: &str,
    spec: &SampledVectorProviderSpec,
) -> LeibnizResult<()> {
    if spec.times.is_empty() {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times must be non-empty"
        )));
    }
    if spec.positions.len() != spec.times.len() * 3 {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider positions length ({}) must equal times length * 3 ({})",
            spec.positions.len(),
            spec.times.len() * 3
        )));
    }
    if spec.positions.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider positions must contain only finite values"
        )));
    }
    validate_strictly_increasing_times(name, &spec.times)
}

fn validate_sampled_rotation_spec(
    name: &str,
    spec: &SampledRotationProviderSpec,
) -> LeibnizResult<()> {
    if spec.times.is_empty() {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times must be non-empty"
        )));
    }
    if spec.matrices.len() != spec.times.len() * 9 {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider matrices length ({}) must equal times length * 9 ({})",
            spec.matrices.len(),
            spec.times.len() * 9
        )));
    }
    if spec.matrices.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider matrices must contain only finite values"
        )));
    }
    validate_strictly_increasing_times(name, &spec.times)
}

fn validate_strictly_increasing_times(name: &str, times: &[f64]) -> LeibnizResult<()> {
    if times.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times must contain only finite values"
        )));
    }
    for window in times.windows(2) {
        if window[1] <= window[0] {
            return Err(LeibnizError::provider_config(format!(
                "{name} provider times must be strictly increasing"
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::ModelSpec;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};

    fn base_request() -> PropagationRequest {
        PropagationRequest {
            model: PropagationModel::Spec(ModelSpec::TwoBody { mu: 1.0 }),
            y0: vec![1.0; 6],
            t_eval: vec![0.0, 1.0],
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            perturbations: Vec::new(),
            providers: ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
        }
    }

    #[test]
    fn rejects_invalid_event_direction() {
        let mut request = base_request();
        request.event_options.direction = 2;
        let err = request
            .validate()
            .expect_err("invalid direction should fail");
        assert!(err.to_string().contains("direction must be -1, 0, or 1"));
    }

    #[test]
    fn creates_plane_crossing_event() {
        let event = EventLocator::from_native(Some("plane_crossing"), 2, 3.5)
            .expect("event should parse")
            .expect("event should exist");
        match event
            .build_event_fn(6)
            .expect("event should validate for six-dimensional model")
        {
            EventFn::Surface(SurfaceEvent::Plane {
                component, value, ..
            }) => {
                assert_eq!(component, 2);
                assert!((value - 3.5).abs() < 1e-12);
            }
            _ => panic!("expected plane crossing surface event"),
        }
    }

    #[test]
    fn rejects_event_component_out_of_range() {
        let err = match PropagationRequestBuilder::from_model_spec(
            ModelSpec::TwoBody { mu: 1.0 },
            vec![1.0; 6],
            vec![0.0, 1.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
        )
        .with_native_event_config(
            Some("plane_crossing"),
            6,
            0.0,
            EventOptions::default(),
        )
        .expect("event config should parse")
        .build()
        {
            Ok(_) => panic!("out-of-range event component should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of range"));
    }

    #[test]
    fn rejects_misaligned_provider_bundle_lengths() {
        let mut request = base_request();
        request.providers.insert_vector(
            VectorProviderRole::Sun,
            SampledVectorProviderSpec {
                positions: Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 1.0]),
                times: Arc::<[f64]>::from(vec![0.0]),
            },
        );
        let err = request
            .validate()
            .expect_err("invalid provider bundle lengths should fail");
        assert!(err.to_string().contains("positions length"));
    }

    #[test]
    fn provider_bundle_uses_explicit_roles() {
        let spec = SampledVectorProviderSpec {
            positions: Arc::<[f64]>::from(vec![0.0, 0.0, 0.0]),
            times: Arc::<[f64]>::from(vec![0.0]),
        };
        let mut bundle = ProviderBundleSpec::default();
        bundle.insert_vector(VectorProviderRole::Sun, spec.clone());
        assert!(bundle.vector(VectorProviderRole::Sun).is_some());
        assert!(bundle.vector(VectorProviderRole::CentralBody).is_none());
    }

    #[test]
    fn builder_rejects_state_dimension_mismatch() {
        let err = match PropagationRequestBuilder::from_model_spec(
            ModelSpec::TwoBody { mu: 1.0 },
            vec![1.0; 5],
            vec![0.0, 1.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
        )
        .build()
        {
            Ok(_) => panic!("dimension mismatch should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("model dimension"));
    }
}
