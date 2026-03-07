use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::{ModelFactory, ModelSpec, PropagationDynamics};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{EventFn, IntegratorConfig, IntegratorMethod};

use super::diagnostics::{DiagnosticsOptions, validate_history_budget};
use super::events::{EventLocator, EventOptions};
use super::providers::{ProviderBundleSpec, SampledRotationProviderSpec, SampledVectorProviderSpec};

pub const MAX_T_EVAL_POINTS: usize = 250_000;
pub const MAX_INTEGRATOR_STEPS: usize = 1_000_000;

pub fn validate_t_eval(t_eval: &[f64]) -> LeibnizResult<()> {
    if t_eval.len() < 2 {
        return Err(LeibnizError::validation("t_eval must have at least two entries"));
    }
    if t_eval.len() > MAX_T_EVAL_POINTS {
        return Err(LeibnizError::validation(format!(
            "t_eval length ({}) exceeds the supported limit of {}",
            t_eval.len(),
            MAX_T_EVAL_POINTS
        )));
    }
    for window in t_eval.windows(2) {
        if !window[0].is_finite() || !window[1].is_finite() || window[1] <= window[0] {
            return Err(LeibnizError::validation(
                "t_eval must be strictly increasing (forward integration only)",
            ));
        }
    }
    Ok(())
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
        validate_t_eval(&self.t_eval)?;
        if matches!(self.integrator.method, IntegratorMethod::Fixed)
            && !matches!(self.integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::validation("order must be 4, 6, or 8"));
        }
        if self.integrator.max_steps == 0 || self.integrator.max_steps > MAX_INTEGRATOR_STEPS {
            return Err(LeibnizError::validation(format!(
                "max_steps must be in 1..={MAX_INTEGRATOR_STEPS}"
            )));
        }
        self.event_options.validate()?;
        self.diagnostics.validate()?;
        validate_history_budget(self.diagnostics, self.integrator.max_steps, self.model.expected_dim())?;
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

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::dynamics::ModelSpec;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};
    use crate::propagation::providers::VectorProviderRole;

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
            EventFn::Surface(crate::events::SurfaceEvent::Plane {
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
                offset: 0,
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
            offset: 0,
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

    #[test]
    fn rejects_oversized_t_eval() {
        let mut request = base_request();
        request.t_eval = (0..=MAX_T_EVAL_POINTS).map(|i| i as f64).collect();
        let err = request.validate().expect_err("oversized t_eval should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn rejects_excessive_max_steps() {
        let mut request = base_request();
        request.integrator.max_steps = MAX_INTEGRATOR_STEPS + 1;
        let err = request
            .validate()
            .expect_err("oversized max_steps should fail");
        assert!(err.to_string().contains("max_steps must be"));
    }
}
