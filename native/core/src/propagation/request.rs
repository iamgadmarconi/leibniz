use std::sync::Arc;

use crate::dynamics::perturbations::PerturbationConfig;
use crate::dynamics::providers::ProviderBundleSpec;
use crate::dynamics::{
    DynamicsRequest, DynamicsService, ModelSpec, PropagationDynamics, build_hamiltonian_model_spec,
    build_n_body_model_spec,
};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{EventFn, IntegratorConfig, IntegratorMethod};
use crate::validation::{require_all_finite, require_strictly_increasing};

use super::diagnostics::{DiagnosticsOptions, validate_history_budget};
use super::events::{EventLocator, EventOptions};

pub const MAX_T_EVAL_POINTS: usize = 250_000;
pub const MAX_INTEGRATOR_STEPS: usize = 10_000_000;
pub const MAX_NBODY_SAMPLE_POINTS: usize = crate::dynamics::providers::MAX_PROVIDER_SAMPLE_POINTS;
pub const MAX_NBODY_BODIES: usize = 512;
pub const MAX_NBODY_POSITION_SCALARS: usize = 50_000_000;

pub fn validate_t_eval(t_eval: &[f64]) -> LeibnizResult<()> {
    if t_eval.len() < 2 {
        return Err(LeibnizError::validation(
            "t_eval must have at least two entries",
        ));
    }
    if t_eval.len() > MAX_T_EVAL_POINTS {
        return Err(LeibnizError::validation(format!(
            "t_eval length ({}) exceeds the supported limit of {}",
            t_eval.len(),
            MAX_T_EVAL_POINTS
        )));
    }
    require_strictly_increasing(t_eval, "t_eval")?;
    Ok(())
}

pub enum PropagationModel {
    Spec(ModelSpec),
    Custom(Box<dyn PropagationDynamics>),
}

impl PropagationModel {
    pub fn build(self) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match self {
            Self::Spec(spec) => DynamicsService::build_model(&spec),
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

#[derive(Debug, Clone)]
pub struct NativeEventConfig {
    pub event_type: Option<String>,
    pub event_component: usize,
    pub event_value: f64,
    pub options: EventOptions,
}

impl NativeEventConfig {
    pub fn from_parts(
        event_type: Option<&str>,
        event_component: usize,
        event_value: f64,
        options: EventOptions,
    ) -> Self {
        Self {
            event_type: event_type.map(str::to_string),
            event_component,
            event_value,
            options,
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
    /// Internal: caller is responsible for calling validate() separately.
    fn from_parts_unvalidated(
        model: PropagationModel,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        let request = Self {
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event: EventLocator::from_native(
                event.event_type.as_deref(),
                event.event_component,
                event.event_value,
            )?,
            event_options: event.options,
            diagnostics,
        };
        Ok(request)
    }

    /// Internal: caller is responsible for calling validate() separately.
    pub fn from_model_spec_unvalidated(
        model: ModelSpec,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        Self::from_parts_unvalidated(
            PropagationModel::Spec(model),
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event,
            diagnostics,
        )
    }

    pub fn from_model_spec(
        model: ModelSpec,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        let request = Self::from_model_spec_unvalidated(
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event,
            diagnostics,
        )?;
        request.validate()?;
        Ok(request)
    }

    /// Internal: caller is responsible for calling validate() separately.
    pub fn from_custom_model_unvalidated(
        model: Box<dyn PropagationDynamics>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        event: NativeEventConfig,
    ) -> LeibnizResult<Self> {
        Self::from_parts_unvalidated(
            PropagationModel::Custom(model),
            y0,
            t_eval,
            integrator,
            Vec::new(),
            ProviderBundleSpec::default(),
            event,
            DiagnosticsOptions::default(),
        )
    }

    /// Internal: caller is responsible for calling validate() separately.
    #[expect(clippy::too_many_arguments)]
    pub fn from_nbody_inputs_unvalidated(
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        if mus.len() > MAX_NBODY_BODIES {
            return Err(LeibnizError::validation(format!(
                "n-body body count ({}) exceeds the supported limit of {}",
                mus.len(),
                MAX_NBODY_BODIES
            )));
        }
        if sample_times.len() > MAX_NBODY_SAMPLE_POINTS {
            return Err(LeibnizError::validation(format!(
                "n-body sample_times length ({}) exceeds the supported limit of {}",
                sample_times.len(),
                MAX_NBODY_SAMPLE_POINTS
            )));
        }
        if positions.len() > MAX_NBODY_POSITION_SCALARS {
            return Err(LeibnizError::validation(format!(
                "n-body positions length ({}) exceeds the supported limit of {}",
                positions.len(),
                MAX_NBODY_POSITION_SCALARS
            )));
        }
        let total_scalars = mus
            .len()
            .saturating_mul(sample_times.len())
            .saturating_mul(3);
        if total_scalars > MAX_NBODY_POSITION_SCALARS {
            return Err(LeibnizError::validation(format!(
                "n-body total ephemeris volume ({total_scalars} scalars) exceeds the supported limit of {}",
                MAX_NBODY_POSITION_SCALARS
            )));
        }
        let model = build_n_body_model_spec(mus, positions, sample_times)?;
        Self::from_model_spec_unvalidated(
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event,
            diagnostics,
        )
    }

    /// Internal: caller is responsible for calling validate() separately.
    #[expect(clippy::too_many_arguments)]
    pub fn from_hamiltonian_inputs_unvalidated(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        let model = build_hamiltonian_model_spec(jac_h, clmo)?;
        Self::from_model_spec_unvalidated(
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event,
            diagnostics,
        )
    }

    #[expect(clippy::too_many_arguments)]
    pub fn from_hamiltonian_inputs(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        perturbations: Vec<PerturbationConfig>,
        providers: ProviderBundleSpec,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> LeibnizResult<Self> {
        let request = Self::from_hamiltonian_inputs_unvalidated(
            jac_h,
            clmo,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event,
            diagnostics,
        )?;
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let model_dim = self.model.expected_dim();
        if self.y0.is_empty() {
            return Err(LeibnizError::validation("y0 must be non-empty"));
        }
        require_all_finite(&self.y0, "y0")?;
        if self.y0.len() != model_dim {
            return Err(LeibnizError::validation(format!(
                "y0 length ({}) does not match model dimension ({})",
                self.y0.len(),
                model_dim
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
        validate_history_budget(self.diagnostics, self.integrator.max_steps, model_dim)?;
        if let Some(event) = &self.event {
            event.validate_for_dim(model_dim)?;
        }
        if let PropagationModel::Spec(model) = &self.model {
            DynamicsRequest::new(
                model.clone(),
                self.providers.clone(),
                self.perturbations.clone(),
            )
            .validate()?;
        }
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
    use crate::dynamics::perturbations::PerturbationConfig;
    use crate::dynamics::providers::{
        ProviderKey, SampledRotationProviderSpec, SampledVectorProviderSpec,
    };
    use crate::integrators::{IntegratorConfig, IntegratorMethod};
    use crate::polynomial::algebra::C64;
    use crate::polynomial::{IndexTables, ops};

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

    fn harmonic_oscillator_payload() -> (Vec<Vec<Vec<f64>>>, Vec<Vec<u32>>) {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = crate::polynomial::PolynomialSystem::from_poly(&h, &tables, 1e-12)
            .expect("harmonic oscillator polynomial should convert");
        (system.jac_h, system.clmo)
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
        let err = match PropagationRequest::from_model_spec(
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
            Vec::new(),
            ProviderBundleSpec::default(),
            NativeEventConfig::from_parts(Some("plane_crossing"), 6, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        ) {
            Ok(_) => panic!("out-of-range event component should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of range"));
    }

    #[test]
    fn rejects_misaligned_provider_bundle_lengths() {
        let mut request = base_request();
        request.providers.insert_vector(
            ProviderKey::Sun,
            SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 1.0]),
                Arc::<[f64]>::from(vec![0.0]),
            ),
        );
        let err = request
            .validate()
            .expect_err("invalid provider bundle lengths should fail");
        assert!(err.to_string().contains("values length"));
    }

    #[test]
    fn provider_bundle_uses_explicit_roles() {
        let spec = SampledVectorProviderSpec::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0]),
            Arc::<[f64]>::from(vec![0.0]),
        );
        let mut bundle = ProviderBundleSpec::default();
        bundle.insert_vector(ProviderKey::Sun, spec.clone());
        assert!(bundle.vector(ProviderKey::Sun).is_some());
        assert!(bundle.vector(ProviderKey::CentralBody).is_none());
    }

    #[test]
    fn builder_rejects_state_dimension_mismatch() {
        let err = match PropagationRequest::from_model_spec(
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
            Vec::new(),
            ProviderBundleSpec::default(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        ) {
            Ok(_) => panic!("dimension mismatch should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("model dimension"));
    }

    #[test]
    fn hamiltonian_typed_request_validates() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let request = PropagationRequest::from_hamiltonian_inputs_unvalidated(
            jac_h,
            clmo,
            vec![1.0; 6],
            vec![0.0, 0.1],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 1.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            Vec::new(),
            ProviderBundleSpec::default(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("hamiltonian request should build");
        request
            .validate()
            .expect("hamiltonian request should validate");
    }

    #[test]
    fn hamiltonian_typed_request_rejects_malformed_payload() {
        let err = match PropagationRequest::from_hamiltonian_inputs_unvalidated(
            vec![vec![vec![0.0]]; 5],
            vec![vec![0_u32]],
            vec![1.0; 6],
            vec![0.0, 0.1],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 1.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            Vec::new(),
            ProviderBundleSpec::default(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        ) {
            Ok(_) => panic!("malformed Hamiltonian payload should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("must contain 6 variables"));
    }

    #[test]
    fn rejects_oversized_t_eval() {
        let mut request = base_request();
        request.t_eval = (0..=MAX_T_EVAL_POINTS).map(|i| i as f64).collect();
        let err = request
            .validate()
            .expect_err("oversized t_eval should fail");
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

    #[test]
    fn rejects_missing_required_sun_provider() {
        let mut request = base_request();
        request.perturbations = vec![PerturbationConfig::Srp {
            cr: 1.2,
            area_m2: 1.0,
            mass_kg: 1.0,
            occulting_body_radius_km: 6378.0,
            sun_radius_km: 695700.0,
            eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
        }];
        let err = request
            .validate()
            .expect_err("srp without sun provider should fail");
        assert!(err.to_string().contains("require 'sun' provider"));
    }

    #[test]
    fn accepts_required_rotation_provider_for_egm2008() {
        let mut request = base_request();
        request.perturbations = vec![PerturbationConfig::Egm2008 {
            body_mu: 398600.0,
            body_radius: 6378.0,
            coeff_path: "earth.egm".into(),
            degree: 2,
            order: 2,
        }];
        request
            .providers
            .insert_rotation(SampledRotationProviderSpec::new(
                Arc::<[f64]>::from(vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
                Arc::<[f64]>::from(vec![0.0]),
            ));
        request
            .validate()
            .expect("egm2008 request with rotation provider should validate");
    }
}
