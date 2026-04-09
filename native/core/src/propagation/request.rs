use std::sync::Arc;

use super::{
    diagnostics::{DiagnosticsOptions, validate_history_budget},
    events::{EventLocator, EventOptions},
};
use crate::{
    dynamics::{
        DynamicsBuilder, DynamicsRequest, ModelSpec, PropagationDynamics,
        build_hamiltonian_model_spec, build_n_body_model_spec, perturbations::PerturbationConfig,
        providers::ResolvedEnvironment,
    },
    errors::{LeibnizError, LeibnizResult},
    integrators::{EventFn, IntegratorConfig, IntegratorMethod},
    maneuvers::{event_conditions::EventContext, types::ManeuverPlan},
    scenario::ScenarioSpec,
    spacecraft::{Spacecraft, SpacecraftState},
    trajectory::FrameOrigin,
    validation::{Validatable, Validated, require_all_finite, require_strictly_increasing},
};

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
    Scenario(Validated<ScenarioSpec>),
    Custom(Box<dyn PropagationDynamics>),
}

impl PropagationModel {
    pub fn build(self) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match self {
            Self::Spec(spec) => DynamicsBuilder::build_model(&spec),
            Self::Scenario(_) => Err(LeibnizError::runtime(
                "scenario-backed propagation requires Context-backed preparation",
            )),
            Self::Custom(model) => Ok(model),
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::Spec(spec) => spec.expected_dim(),
            Self::Scenario(scenario) => scenario.expected_dim(),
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

/// Groups N-body ephemeris data (gravitational parameters and pre-computed positions).
pub struct NBodyInputs {
    pub central_mu: f64,
    pub mus: Vec<f64>,
    pub positions: Arc<[f64]>,
    pub sample_times: Arc<[f64]>,
}

/// Groups Hamiltonian polynomial system data (Jacobian and multi-index tables).
pub struct HamiltonianInputs {
    pub jac_h: Vec<Vec<Vec<f64>>>,
    pub clmo: Vec<Vec<u32>>,
}

/// Groups the common propagation parameters shared across all request constructors.
pub struct PropagationParams {
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
    /// Executable maneuver plan to apply during propagation.
    pub maneuver_plan: ManeuverPlan,
    /// Context for event-triggered burns (mu, body radii, SOI radii).
    pub event_context: EventContext,
}

pub struct PropagationRequest {
    pub model: PropagationModel,
    pub spacecraft: Option<Spacecraft>,
    pub initial_state: Option<SpacecraftState>,
    pub scenario: Option<Validated<ScenarioSpec>>,
    pub options: Option<super::PropagationOptions>,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub event: Option<EventLocator>,
    pub event_options: EventOptions,
    pub diagnostics: DiagnosticsOptions,
    /// Executable maneuver plan to apply during propagation.
    pub maneuver_plan: ManeuverPlan,
    /// Context for event-triggered burns (mu, body radii, SOI radii).
    pub event_context: EventContext,
    /// Epoch in Ephemeris Time (TDB seconds past J2000). `None` for relative
    /// or non-dimensional time scales.
    pub epoch_et: Option<f64>,
    /// Central body name for frame origin. `None` falls back to `"unknown"`.
    pub central_body: Option<String>,
}

impl PropagationRequest {
    /// Derive the [`FrameOrigin`] from the model specification.
    ///
    /// Uses `self.central_body` when available; falls back to `"unknown"`.
    pub fn frame_origin(&self) -> FrameOrigin {
        let body = self
            .central_body
            .clone()
            .unwrap_or_else(|| "unknown".into());
        match &self.model {
            PropagationModel::Spec(spec) => match spec {
                ModelSpec::TwoBody { .. }
                | ModelSpec::NBody { .. }
                | ModelSpec::Hamiltonian { .. } => FrameOrigin::CentralBody(body),
                ModelSpec::Cr3bp { .. } => FrameOrigin::SystemBarycenter {
                    primary: body,
                    secondary: "unknown".into(),
                },
            },
            PropagationModel::Scenario(scenario) => match &scenario.dynamics {
                crate::scenario::DynamicsSpec::TwoBody { .. }
                | crate::scenario::DynamicsSpec::NBody
                | crate::scenario::DynamicsSpec::Custom { .. } => FrameOrigin::CentralBody(body),
                crate::scenario::DynamicsSpec::Cr3bp { .. } => FrameOrigin::SystemBarycenter {
                    primary: body,
                    secondary: "unknown".into(),
                },
            },
            PropagationModel::Custom(_) => FrameOrigin::CentralBody(body),
        }
    }

    /// Internal: caller is responsible for calling validate() separately.
    fn from_parts_unvalidated(
        model: PropagationModel,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        let request = Self {
            model,
            spacecraft: None,
            initial_state: None,
            scenario: None,
            options: None,
            y0: params.y0,
            t_eval: params.t_eval,
            integrator: params.integrator,
            perturbations: params.perturbations,
            event: EventLocator::from_native(
                params.event.event_type.as_deref(),
                params.event.event_component,
                params.event.event_value,
            )?,
            event_options: params.event.options,
            diagnostics: params.diagnostics,
            maneuver_plan: params.maneuver_plan,
            event_context: params.event_context,
            epoch_et: None,
            central_body: None,
        };
        Ok(request)
    }

    fn from_typed_parts_unvalidated(
        model: PropagationModel,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        spacecraft.validate()?;
        initial_state.validate()?;

        let request = Self {
            model,
            spacecraft: Some(spacecraft),
            initial_state: Some(initial_state.clone()),
            scenario: None,
            options: None,
            y0: initial_state.to_state_vector(),
            t_eval: params.t_eval,
            integrator: params.integrator,
            perturbations: params.perturbations,
            event: EventLocator::from_native(
                params.event.event_type.as_deref(),
                params.event.event_component,
                params.event.event_value,
            )?,
            event_options: params.event.options,
            diagnostics: params.diagnostics,
            maneuver_plan: params.maneuver_plan,
            event_context: params.event_context,
            epoch_et: None,
            central_body: None,
        };
        Ok(request)
    }

    fn from_scenario_raw_state_unvalidated(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        y0: Vec<f64>,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
        event_context: EventContext,
    ) -> LeibnizResult<Self> {
        spacecraft.validate()?;
        options.validate()?;

        let epoch_et = scenario.epoch_et;
        let central_body = scenario
            .central_body
            .as_ref()
            .map(|body| body.as_str().to_string());
        let stored_options = options.clone();

        let request = Self {
            model: PropagationModel::Scenario(scenario.clone()),
            spacecraft: Some(spacecraft),
            initial_state: None,
            scenario: Some(scenario),
            options: Some(stored_options),
            y0,
            t_eval: options.t_eval.clone(),
            integrator: options.integrator.clone(),
            perturbations: Vec::new(),
            event: EventLocator::from_native(
                options.event.event_type.as_deref(),
                options.event.event_component,
                options.event.event_value,
            )?,
            event_options: options.event.options,
            diagnostics: options.diagnostics,
            maneuver_plan,
            event_context,
            epoch_et,
            central_body,
        };
        Ok(request)
    }

    /// Internal: caller is responsible for calling validate() separately.
    pub fn from_model_spec_unvalidated(
        model: ModelSpec,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        Self::from_parts_unvalidated(PropagationModel::Spec(model), params)
    }

    pub fn from_model_spec(model: ModelSpec, params: PropagationParams) -> LeibnizResult<Self> {
        let request = Self::from_model_spec_unvalidated(model, params)?;
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn from_model_spec_with_spacecraft_state_unvalidated(
        model: ModelSpec,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        Self::from_typed_parts_unvalidated(
            PropagationModel::Spec(model),
            spacecraft,
            initial_state,
            params,
        )
    }

    pub fn from_model_spec_with_spacecraft_state(
        model: ModelSpec,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        let request = Self::from_model_spec_with_spacecraft_state_unvalidated(
            model,
            spacecraft,
            initial_state,
            params,
        )?;
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn from_scenario_spec_with_spacecraft_state_unvalidated(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
        event_context: EventContext,
    ) -> LeibnizResult<Self> {
        options.validate()?;

        let epoch_et = scenario.epoch_et;
        let central_body = scenario
            .central_body
            .as_ref()
            .map(|body| body.as_str().to_string());
        let stored_options = options.clone();

        let mut request = Self::from_typed_parts_unvalidated(
            PropagationModel::Scenario(scenario.clone()),
            spacecraft,
            initial_state,
            PropagationParams {
                y0: Vec::new(),
                t_eval: options.t_eval.clone(),
                integrator: options.integrator.clone(),
                perturbations: Vec::new(),
                event: options.event.clone(),
                diagnostics: options.diagnostics,
                maneuver_plan,
                event_context,
            },
        )?;
        request.scenario = Some(scenario);
        request.options = Some(stored_options);
        request.epoch_et = epoch_et;
        request.central_body = central_body;
        Ok(request)
    }

    pub fn from_scenario_spec_with_spacecraft_state(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
        event_context: EventContext,
    ) -> LeibnizResult<Self> {
        let request = Self::from_scenario_spec_with_spacecraft_state_unvalidated(
            scenario,
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
            event_context,
        )?;
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn from_custom_scenario_with_raw_state(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        y0: Vec<f64>,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
        event_context: EventContext,
    ) -> LeibnizResult<Self> {
        let request = Self::from_scenario_raw_state_unvalidated(
            scenario,
            spacecraft,
            y0,
            options,
            maneuver_plan,
            event_context,
        )?;
        Self::validate(&request)?;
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
            PropagationParams {
                y0,
                t_eval,
                integrator,
                perturbations: Vec::new(),
                event,
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
        )
    }

    /// Internal: caller is responsible for calling validate() separately.
    pub fn from_nbody_inputs_unvalidated(
        nbody: NBodyInputs,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        Self::build_nbody_model_spec(nbody)
            .and_then(|model| Self::from_model_spec_unvalidated(model, params))
    }

    pub fn from_nbody_inputs_with_spacecraft_state_unvalidated(
        nbody: NBodyInputs,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        Self::build_nbody_model_spec(nbody).and_then(|model| {
            Self::from_model_spec_with_spacecraft_state_unvalidated(
                model,
                spacecraft,
                initial_state,
                params,
            )
        })
    }

    fn build_nbody_model_spec(nbody: NBodyInputs) -> LeibnizResult<ModelSpec> {
        if nbody.mus.len() > MAX_NBODY_BODIES {
            return Err(LeibnizError::validation(format!(
                "n-body body count ({}) exceeds the supported limit of {}",
                nbody.mus.len(),
                MAX_NBODY_BODIES
            )));
        }
        if nbody.sample_times.len() > MAX_NBODY_SAMPLE_POINTS {
            return Err(LeibnizError::validation(format!(
                "n-body sample_times length ({}) exceeds the supported limit of {}",
                nbody.sample_times.len(),
                MAX_NBODY_SAMPLE_POINTS
            )));
        }
        if nbody.positions.len() > MAX_NBODY_POSITION_SCALARS {
            return Err(LeibnizError::validation(format!(
                "n-body positions length ({}) exceeds the supported limit of {}",
                nbody.positions.len(),
                MAX_NBODY_POSITION_SCALARS
            )));
        }
        let total_scalars = nbody
            .mus
            .len()
            .saturating_mul(nbody.sample_times.len())
            .saturating_mul(3);
        if total_scalars > MAX_NBODY_POSITION_SCALARS {
            return Err(LeibnizError::validation(format!(
                "n-body total ephemeris volume ({total_scalars} scalars) exceeds the supported limit of {}",
                MAX_NBODY_POSITION_SCALARS
            )));
        }
        let model = build_n_body_model_spec(
            nbody.central_mu,
            nbody.mus,
            nbody.positions,
            nbody.sample_times,
        )?;
        Ok(model)
    }

    /// Internal: caller is responsible for calling validate() separately.
    pub fn from_hamiltonian_inputs_unvalidated(
        hamiltonian: HamiltonianInputs,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        let model = build_hamiltonian_model_spec(hamiltonian.jac_h, hamiltonian.clmo)?;
        Self::from_model_spec_unvalidated(model, params)
    }

    pub fn from_hamiltonian_inputs(
        hamiltonian: HamiltonianInputs,
        params: PropagationParams,
    ) -> LeibnizResult<Self> {
        let request = Self::from_hamiltonian_inputs_unvalidated(hamiltonian, params)?;
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let model_dim = self.model.expected_dim();
        let allows_raw_scenario_state = matches!(
            &self.model,
            PropagationModel::Scenario(scenario)
                if matches!(&scenario.dynamics, crate::scenario::DynamicsSpec::Custom { .. })
        );
        match (&self.spacecraft, &self.initial_state) {
            (Some(_), Some(_)) | (None, None) => {}
            (Some(_), None) if allows_raw_scenario_state => {}
            (Some(_), None) | (None, Some(_)) => {
                return Err(LeibnizError::validation(
                    "spacecraft and initial_state must be provided together unless the scenario uses custom dynamics",
                ));
            }
        }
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
        if let Some(spacecraft) = &self.spacecraft {
            spacecraft.validate()?;
        }
        if let Some(initial_state) = &self.initial_state {
            initial_state.validate()?;
            let initial_state_dim = initial_state.expected_dim().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "initial_state layout ({:?}) does not declare a fixed dimension",
                    initial_state.state_layout
                ))
            })?;
            if initial_state_dim != model_dim {
                return Err(LeibnizError::validation(format!(
                    "initial_state layout dimension ({}) does not match model dimension ({})",
                    initial_state_dim, model_dim
                )));
            }
            if initial_state.to_state_vector() != self.y0 {
                return Err(LeibnizError::validation("initial_state does not match y0"));
            }
        }
        match (&self.scenario, &self.options) {
            (Some(_), Some(options)) => {
                options.validate()?;
            }
            (Some(_), None) | (None, Some(_)) => {
                return Err(LeibnizError::validation(
                    "scenario-backed requests must store both scenario and options",
                ));
            }
            (None, None) => {}
        }
        if let PropagationModel::Scenario(scenario) = &self.model {
            let has_required_state = if matches!(
                &scenario.dynamics,
                crate::scenario::DynamicsSpec::Custom { .. }
            ) {
                self.spacecraft.is_some()
            } else {
                self.spacecraft.is_some() && self.initial_state.is_some()
            };
            if !has_required_state {
                return Err(LeibnizError::validation(
                    "scenario-backed requests require spacecraft plus a compatible initial state",
                ));
            }
            if matches!(
                &scenario.dynamics,
                crate::scenario::DynamicsSpec::Custom { .. }
            ) && !self.maneuver_plan.is_empty()
            {
                return Err(LeibnizError::validation(
                    "custom dynamics does not support maneuver plans on the typed request path",
                ));
            }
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
            let dynamics_request = DynamicsRequest::new(
                model.clone(),
                ResolvedEnvironment::unresolved(),
                self.perturbations.clone(),
            );
            DynamicsRequest::validate(&dynamics_request)?;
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

impl Validatable for PropagationRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // Delegate to the inherent by-ref validation.
        PropagationRequest::validate(&self)?;
        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::{
        dynamics::{ModelSpec, perturbations::PerturbationConfig},
        integrators::{IntegratorConfig, IntegratorMethod},
        polynomial::{IndexTables, algebra::C64, ops},
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        units::{AreaM2, BodyRadiusKm, GravParam, MassKg},
    };

    fn base_request() -> PropagationRequest {
        PropagationRequest {
            model: PropagationModel::Spec(ModelSpec::TwoBody {
                mu: GravParam::new(1.0),
            }),
            spacecraft: None,
            initial_state: None,
            scenario: None,
            options: None,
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
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
            maneuver_plan: ManeuverPlan::default(),
            event_context: crate::maneuvers::event_conditions::EventContext::default(),
            epoch_et: None,
            central_body: None,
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
        let err =
            PropagationRequest::validate(&request).expect_err("invalid direction should fail");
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
            ModelSpec::TwoBody {
                mu: GravParam::new(1.0),
            },
            PropagationParams {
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
                event: NativeEventConfig::from_parts(
                    Some("plane_crossing"),
                    6,
                    0.0,
                    EventOptions::default(),
                ),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
        ) {
            Ok(_) => panic!("out-of-range event component should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of range"));
    }

    #[test]
    fn builder_rejects_state_dimension_mismatch() {
        let err = match PropagationRequest::from_model_spec(
            ModelSpec::TwoBody {
                mu: GravParam::new(1.0),
            },
            PropagationParams {
                y0: vec![1.0; 5],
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
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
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
            HamiltonianInputs { jac_h, clmo },
            PropagationParams {
                y0: vec![1.0; 6],
                t_eval: vec![0.0, 0.1],
                integrator: IntegratorConfig {
                    method: IntegratorMethod::Rk45,
                    order: 4,
                    rtol: 1e-9,
                    atol: 1e-9,
                    max_step: 1.0,
                    min_step: 1e-12,
                    max_steps: 100,
                },
                perturbations: Vec::new(),
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
        )
        .expect("hamiltonian request should build");
        PropagationRequest::validate(&request).expect("hamiltonian request should validate");
    }

    #[test]
    fn hamiltonian_typed_request_rejects_malformed_payload() {
        let err = match PropagationRequest::from_hamiltonian_inputs_unvalidated(
            HamiltonianInputs {
                jac_h: vec![vec![vec![0.0]]; 5],
                clmo: vec![vec![0_u32]],
            },
            PropagationParams {
                y0: vec![1.0; 6],
                t_eval: vec![0.0, 0.1],
                integrator: IntegratorConfig {
                    method: IntegratorMethod::Rk45,
                    order: 4,
                    rtol: 1e-9,
                    atol: 1e-9,
                    max_step: 1.0,
                    min_step: 1e-12,
                    max_steps: 100,
                },
                perturbations: Vec::new(),
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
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
        let err = PropagationRequest::validate(&request).expect_err("oversized t_eval should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn rejects_excessive_max_steps() {
        let mut request = base_request();
        request.integrator.max_steps = MAX_INTEGRATOR_STEPS + 1;
        let err =
            PropagationRequest::validate(&request).expect_err("oversized max_steps should fail");
        assert!(err.to_string().contains("max_steps must be"));
    }

    #[test]
    fn rejects_missing_required_sun_provider() {
        let mut request = base_request();
        request.perturbations = vec![PerturbationConfig::Srp {
            cr: 1.2,
            area_m2: AreaM2::new(1.0),
            mass_kg: MassKg::new(1.0),
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(695700.0),
            eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
        }];
        let err = PropagationRequest::validate(&request)
            .expect_err("srp without sun provider should fail");
        assert!(err.to_string().contains("resolved sun provider"));
    }

    #[test]
    fn rejects_missing_required_rotation_provider_for_egm2008() {
        let mut request = base_request();
        request.perturbations = vec![PerturbationConfig::Egm2008 {
            body_mu: GravParam::new(398600.0),
            body_radius: BodyRadiusKm::new(6378.0),
            coeff_path: "earth.egm".into(),
            degree: 2,
            order: 2,
        }];
        let err = PropagationRequest::validate(&request)
            .expect_err("egm2008 without rotation should fail");
        assert!(
            err.to_string()
                .contains("resolved central-body rotation provider")
        );
    }

    #[test]
    fn typed_request_composes_spacecraft_and_state() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");

        let request = PropagationRequest::from_model_spec_with_spacecraft_state(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            spacecraft.clone(),
            state.clone(),
            PropagationParams {
                y0: Vec::new(),
                t_eval: vec![0.0, 3600.0],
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
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
        )
        .expect("typed request should build");

        assert_eq!(
            request
                .spacecraft
                .as_ref()
                .expect("spacecraft should be stored"),
            &spacecraft
        );
        assert_eq!(
            request
                .initial_state
                .as_ref()
                .expect("initial state should be stored"),
            &state
        );
        assert_eq!(request.y0, state.to_state_vector());
    }

    #[test]
    fn typed_request_composes_scenario_and_options() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                degree: 2,
                overrides: None,
            })],
        )
        .expect("scenario should build");
        let options = crate::propagation::PropagationOptions::new(
            vec![0.0, 3600.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            NativeEventConfig::from_parts(
                Some("plane_crossing"),
                2,
                0.0,
                EventOptions {
                    direction: -1,
                    ..EventOptions::default()
                },
            ),
            DiagnosticsOptions {
                return_accel_diagnostics: true,
                max_points: 50,
            },
        )
        .expect("options should build");

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft.clone(),
            state.clone(),
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("typed scenario request should build");

        assert_eq!(request.spacecraft.as_ref(), Some(&spacecraft));
        assert_eq!(request.initial_state.as_ref(), Some(&state));
        assert!(request.scenario.is_some());
        assert!(request.options.is_some());
        assert_eq!(request.y0, state.to_state_vector());
        assert_eq!(request.epoch_et, Some(0.0));
        assert_eq!(request.central_body.as_deref(), Some("earth"));
        assert!(request.diagnostics.return_accel_diagnostics);
        assert!(matches!(
            request.event,
            Some(EventLocator::PlaneCrossing { component: 2, value })
                if value.abs() < 1e-12
        ));
        assert!(request.perturbations.is_empty());
    }

    #[test]
    fn scenario_backed_requests_defer_perturbation_materialization_until_prepare() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                degree: 2,
                overrides: None,
            })],
        )
        .expect("scenario should build");
        let options = crate::propagation::PropagationOptions::new(
            vec![0.0, 3600.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("typed scenario request should build");

        assert!(
            request.perturbations.is_empty(),
            "scenario-backed requests should defer perturbation configs until preparation"
        );
    }

    #[test]
    fn typed_cr3bp_request_stores_composed_inputs() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Some("earth_moon".into()),
                mu: None,
            },
            "EM_ROT",
            None,
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::propagation::PropagationOptions::new(
            vec![0.0, 0.5, 1.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 0.1,
                min_step: 1e-12,
                max_steps: 1_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state.clone(),
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("typed cr3bp request should build");

        assert!(request.scenario.is_some());
        assert!(request.options.is_some());
        assert_eq!(request.y0, state.to_state_vector());
        assert!(matches!(
            request.model,
            PropagationModel::Scenario(scenario)
                if matches!(scenario.dynamics, DynamicsSpec::Cr3bp { .. })
        ));
    }

    #[test]
    fn custom_scenario_request_accepts_raw_state_without_typed_spacecraft_state() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Custom {
                equations: vec!["y[2]".into(), "y[3]".into(), "-y[0]".into(), "-y[1]".into()],
                constants: HashMap::new(),
            },
            "J2000",
            Some(0.0),
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect("custom scenario should build");
        let options = crate::propagation::PropagationOptions::new(
            vec![0.0, 0.1],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 0.1,
                min_step: 1e-12,
                max_steps: 1_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        let request = PropagationRequest::from_custom_scenario_with_raw_state(
            scenario,
            spacecraft,
            vec![1.0, 0.0, 0.0, 1.0],
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("custom scenario request should build");

        assert!(request.spacecraft.is_some());
        assert!(request.initial_state.is_none());
        assert!(request.scenario.is_some());
        assert!(request.options.is_some());
        assert_eq!(request.y0, vec![1.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn typed_state_rejects_invalid_shape() {
        let err = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            vec![1.0, 2.0, 3.0, 4.0, 5.0],
        )
        .expect_err("five-element translational state should fail");
        assert!(err.to_string().contains("state vector"));
    }
}
