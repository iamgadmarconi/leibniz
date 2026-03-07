use std::collections::HashMap;
use std::sync::Arc;

use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::{Cr3bpScaling, ModelFactory, ModelSpec, PropagationDynamics};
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
            Some(other) => Err(LeibnizError::ValueError(format!(
                "unknown event_type: '{other}'"
            ))),
            None => Ok(None),
        }
    }

    pub fn into_event_fn(&self) -> EventFn<'static> {
        match self {
            Self::PlaneCrossing { component, value } => EventFn::Surface(SurfaceEvent::Plane {
                component: *component,
                value: *value,
                direction: None,
            }),
            Self::SphereCrossing { radius } => EventFn::Surface(SurfaceEvent::Sphere {
                radius: *radius,
                direction: None,
            }),
        }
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
            return Err(LeibnizError::ValueError(
                "direction must be -1, 0, or 1".into(),
            ));
        }
        if !self.xtol.is_finite() || self.xtol <= 0.0 {
            return Err(LeibnizError::ValueError(
                "xtol must be finite and > 0".into(),
            ));
        }
        if !self.gtol.is_finite() || self.gtol <= 0.0 {
            return Err(LeibnizError::ValueError(
                "gtol must be finite and > 0".into(),
            ));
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

    pub fn cr3bp_scaling(&self) -> Option<Cr3bpScaling> {
        match self {
            Self::Spec(ModelSpec::Cr3bp { scaling, .. }) => *scaling,
            _ => None,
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

impl PropagationRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.y0.is_empty() {
            return Err(LeibnizError::ValueError("y0 must be non-empty".into()));
        }
        if self.y0.iter().any(|v| !v.is_finite()) {
            return Err(LeibnizError::ValueError(
                "y0 must contain only finite values".into(),
            ));
        }
        if self.t_eval.len() < 2 {
            return Err(LeibnizError::ValueError(
                "t_eval must have at least two entries".into(),
            ));
        }
        for window in self.t_eval.windows(2) {
            if !window[0].is_finite() || !window[1].is_finite() || window[1] <= window[0] {
                return Err(LeibnizError::ValueError(
                    "t_eval must be strictly increasing (forward integration only)".into(),
                ));
            }
        }
        if matches!(self.integrator.method, IntegratorMethod::Fixed)
            && !matches!(self.integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::ValueError("order must be 4, 6, or 8".into()));
        }
        self.event_options.validate()?;
        Ok(())
    }

    pub fn cr3bp_scaling(&self) -> Option<Cr3bpScaling> {
        self.model.cr3bp_scaling()
    }

    pub fn event_fn(&self) -> Option<EventFn<'static>> {
        self.event.as_ref().map(EventLocator::into_event_fn)
    }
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
        match event.into_event_fn() {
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
}
