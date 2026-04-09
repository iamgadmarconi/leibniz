use super::{
    diagnostics::{DiagnosticsOptions, validate_history_budget},
    events::{EventLocator, EventOptions},
};
use crate::{
    dynamics::PropagationDynamics,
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
    Scenario,
    /// Internal native-only escape hatch for pre-built dynamics models.
    Custom(Box<dyn PropagationDynamics>),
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

#[derive(Debug, Clone)]
pub(crate) struct CustomExecutionOptions {
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
}

pub struct PropagationParams {
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: NativeEventConfig,
    pub diagnostics: DiagnosticsOptions,
    pub maneuver_plan: ManeuverPlan,
    pub event_context: EventContext,
}

#[derive(Debug, Clone)]
pub struct PropagationExecutionInputs {
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: Option<EventLocator>,
    pub event_options: EventOptions,
    pub diagnostics: DiagnosticsOptions,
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
    pub event: Option<EventLocator>,
    pub event_options: EventOptions,
    pub diagnostics: DiagnosticsOptions,
    pub(crate) raw_state: Option<Vec<f64>>,
    pub(crate) custom_execution: Option<CustomExecutionOptions>,
    /// Executable maneuver plan to apply during propagation.
    pub maneuver_plan: ManeuverPlan,
    /// Context for event-triggered burns (mu, body radii, SOI radii).
    pub event_context: EventContext,
}

impl PropagationRequest {
    pub fn new(
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Validated<ScenarioSpec>,
        options: super::PropagationOptions,
    ) -> LeibnizResult<Self> {
        Self::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            initial_state,
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
    }

    pub fn with_plan(mut self, maneuver_plan: ManeuverPlan) -> Self {
        self.maneuver_plan = maneuver_plan;
        self
    }

    pub(crate) fn scenario_spec(&self) -> Option<&Validated<ScenarioSpec>> {
        self.scenario.as_ref()
    }

    pub(crate) fn scenario_epoch_et(&self) -> Option<f64> {
        self.scenario_spec().and_then(|scenario| scenario.epoch_et)
    }

    pub fn execution_inputs(&self) -> LeibnizResult<PropagationExecutionInputs> {
        match &self.model {
            PropagationModel::Scenario => {
                let options = self.options.as_ref().ok_or_else(|| {
                    LeibnizError::validation("scenario-backed requests must store options")
                })?;
                let y0 = match &self.initial_state {
                    Some(initial_state) => initial_state.to_state_vector(),
                    None => self.raw_state.clone().ok_or_else(|| {
                        LeibnizError::validation(
                            "scenario-backed custom dynamics requests require raw_state",
                        )
                    })?,
                };
                Ok(PropagationExecutionInputs {
                    y0,
                    t_eval: options.t_eval.clone(),
                    integrator: options.integrator.clone(),
                    event: EventLocator::from_native(
                        options.event.event_type.as_deref(),
                        options.event.event_component,
                        options.event.event_value,
                    )?,
                    event_options: options.event.options,
                    diagnostics: options.diagnostics,
                })
            }
            PropagationModel::Custom(_) => {
                let runtime = self.custom_execution.as_ref().ok_or_else(|| {
                    LeibnizError::validation(
                        "custom-model requests must store explicit execution inputs",
                    )
                })?;
                Ok(PropagationExecutionInputs {
                    y0: self.raw_state.clone().ok_or_else(|| {
                        LeibnizError::validation("custom-model requests must store raw_state")
                    })?,
                    t_eval: runtime.t_eval.clone(),
                    integrator: runtime.integrator.clone(),
                    event: EventLocator::from_native(
                        runtime.event.event_type.as_deref(),
                        runtime.event.event_component,
                        runtime.event.event_value,
                    )?,
                    event_options: runtime.event.options,
                    diagnostics: runtime.diagnostics,
                })
            }
        }
    }

    fn model_dim(&self) -> LeibnizResult<usize> {
        let declared_dim = match &self.model {
            PropagationModel::Scenario => self
                .scenario_spec()
                .map(|scenario| scenario.expected_dim())
                .ok_or_else(|| {
                    LeibnizError::validation("scenario-backed requests must store a scenario")
                }),
            PropagationModel::Custom(model) => Ok(model.dim()),
        }?;

        if matches!(self.model, PropagationModel::Scenario)
            && self.initial_state.as_ref().is_some_and(|state| {
                state.state_layout == crate::state_layout::StateLayout::TranslationalMass7
            })
            && declared_dim == 6
        {
            return Ok(7);
        }

        Ok(declared_dim)
    }

    /// Derive the [`FrameOrigin`] from the model specification.
    ///
    /// Uses the stored scenario when available; falls back to `"unknown"` for
    /// internal custom-model requests.
    pub fn frame_origin(&self) -> FrameOrigin {
        match self
            .scenario_spec()
            .map(|scenario| scenario.origin())
            .transpose()
            .expect("validated scenario-backed requests must have a valid origin")
        {
            Some(crate::scenario::ScenarioOrigin::CentralBody(body)) => {
                FrameOrigin::CentralBody(body.as_str().to_string())
            }
            Some(crate::scenario::ScenarioOrigin::SystemBarycenter { primary, secondary }) => {
                FrameOrigin::SystemBarycenter {
                    primary: primary.as_str().to_string(),
                    secondary: secondary.as_str().to_string(),
                }
            }
            None => FrameOrigin::CentralBody("unknown".into()),
        }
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
        let stored_options = options.clone();

        let request = Self {
            model: PropagationModel::Scenario,
            spacecraft: Some(spacecraft),
            initial_state: None,
            scenario: Some(scenario),
            options: Some(stored_options),
            y0: y0.clone(),
            t_eval: options.t_eval.clone(),
            integrator: options.integrator.clone(),
            event: EventLocator::from_native(
                options.event.event_type.as_deref(),
                options.event.event_component,
                options.event.event_value,
            )?,
            event_options: options.event.options,
            diagnostics: options.diagnostics,
            raw_state: Some(y0),
            custom_execution: None,
            maneuver_plan,
            event_context,
        };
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
        spacecraft.validate()?;
        initial_state.validate()?;
        options.validate()?;
        let stored_options = options.clone();

        Ok(Self {
            model: PropagationModel::Scenario,
            spacecraft: Some(spacecraft),
            y0: initial_state.to_state_vector(),
            t_eval: options.t_eval.clone(),
            integrator: options.integrator.clone(),
            event: EventLocator::from_native(
                options.event.event_type.as_deref(),
                options.event.event_component,
                options.event.event_value,
            )?,
            event_options: options.event.options,
            diagnostics: options.diagnostics,
            initial_state: Some(initial_state),
            scenario: Some(scenario),
            options: Some(stored_options),
            raw_state: None,
            custom_execution: None,
            maneuver_plan,
            event_context,
        })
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
        Ok(Self {
            model: PropagationModel::Custom(model),
            spacecraft: None,
            initial_state: None,
            scenario: None,
            options: None,
            y0: y0.clone(),
            t_eval: t_eval.clone(),
            integrator: integrator.clone(),
            event: EventLocator::from_native(
                event.event_type.as_deref(),
                event.event_component,
                event.event_value,
            )?,
            event_options: event.options,
            diagnostics: DiagnosticsOptions::default(),
            raw_state: Some(y0),
            custom_execution: Some(CustomExecutionOptions {
                t_eval,
                integrator,
                event,
                diagnostics: DiagnosticsOptions::default(),
            }),
            maneuver_plan: ManeuverPlan::default(),
            event_context: EventContext::default(),
        })
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let model_dim = self.model_dim()?;
        let allows_raw_scenario_state = matches!(
            (&self.model, self.scenario_spec()),
            (PropagationModel::Scenario, Some(scenario))
                if matches!(&scenario.dynamics, crate::scenario::DynamicsSpec::Custom { .. })
        );
        let inputs = self.execution_inputs()?;
        match (&self.spacecraft, &self.initial_state) {
            (Some(_), Some(_)) | (None, None) => {}
            (Some(_), None) if allows_raw_scenario_state => {}
            (Some(_), None) | (None, Some(_)) => {
                return Err(LeibnizError::validation(
                    "spacecraft and initial_state must be provided together unless the scenario uses custom dynamics",
                ));
            }
        }
        if inputs.y0.is_empty() {
            return Err(LeibnizError::validation("y0 must be non-empty"));
        }
        require_all_finite(&inputs.y0, "y0")?;
        if inputs.y0.len() != model_dim {
            return Err(LeibnizError::validation(format!(
                "y0 length ({}) does not match model dimension ({})",
                inputs.y0.len(),
                model_dim
            )));
        }
        if let Some(spacecraft) = &self.spacecraft {
            spacecraft.validate()?;
        }
        if let Some(initial_state) = &self.initial_state {
            initial_state.validate()?;
            let initial_state_vector = initial_state.to_state_vector();
            let initial_state_dim = match initial_state.expected_dim() {
                Some(dim) => dim,
                None if matches!(
                    self.scenario_spec().map(|scenario| &scenario.dynamics),
                    Some(crate::scenario::DynamicsSpec::Custom { .. })
                ) =>
                {
                    initial_state_vector.len()
                }
                None => {
                    return Err(LeibnizError::validation(format!(
                        "initial_state layout ({:?}) does not declare a fixed dimension",
                        initial_state.state_layout
                    )));
                }
            };
            if initial_state_dim != model_dim {
                return Err(LeibnizError::validation(format!(
                    "initial_state layout dimension ({}) does not match model dimension ({})",
                    initial_state_dim, model_dim
                )));
            }
            if initial_state_vector != inputs.y0 {
                return Err(LeibnizError::validation("initial_state does not match y0"));
            }
        }
        match &self.model {
            PropagationModel::Scenario => {
                match (&self.scenario, &self.options, &self.custom_execution) {
                    (Some(_), Some(options), None) => {
                        options.validate()?;
                    }
                    (Some(_), None, _) | (None, Some(_), _) => {
                        return Err(LeibnizError::validation(
                            "scenario-backed requests must store both scenario and options",
                        ));
                    }
                    (_, _, Some(_)) => {
                        return Err(LeibnizError::validation(
                            "scenario-backed requests must not store custom execution inputs",
                        ));
                    }
                    (None, None, None) => {}
                }
            }
            PropagationModel::Custom(_) => {
                if self.scenario.is_some() || self.options.is_some() {
                    return Err(LeibnizError::validation(
                        "custom-model requests must not store scenario-backed inputs",
                    ));
                }
                if self.custom_execution.is_none() {
                    return Err(LeibnizError::validation(
                        "custom-model requests must store explicit execution inputs",
                    ));
                }
            }
        }
        if matches!(&self.model, PropagationModel::Scenario) {
            let scenario = self.scenario_spec().ok_or_else(|| {
                LeibnizError::validation("scenario-backed requests must store a scenario")
            })?;
            scenario.origin()?;
            self.maneuver_plan.clone().validate()?;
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
        validate_t_eval(&inputs.t_eval)?;
        if matches!(inputs.integrator.method, IntegratorMethod::Fixed)
            && !matches!(inputs.integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::validation("order must be 4, 6, or 8"));
        }
        if inputs.integrator.max_steps == 0 || inputs.integrator.max_steps > MAX_INTEGRATOR_STEPS {
            return Err(LeibnizError::validation(format!(
                "max_steps must be in 1..={MAX_INTEGRATOR_STEPS}"
            )));
        }
        inputs.event_options.validate()?;
        inputs.diagnostics.validate()?;
        validate_history_budget(inputs.diagnostics, inputs.integrator.max_steps, model_dim)?;
        if let Some(event) = &inputs.event {
            event.validate_for_dim(model_dim)?;
        }
        Ok(())
    }

    pub fn build_event_fn(&self) -> LeibnizResult<Option<EventFn<'static>>> {
        self.execution_inputs()?
            .event
            .as_ref()
            .map(|event| event.build_event_fn(self.model_dim()?))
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
        dynamics::two_body::TwoBody,
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::ImpulsiveBurnSpec,
        polynomial::{IndexTables, algebra::C64, ops},
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        units::GravParam,
    };

    fn spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn state(state_vector: Vec<f64>) -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            state_vector,
        )
        .expect("state should build")
    }

    fn two_body_scenario(mu: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(mu),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn options(
        t_eval: Vec<f64>,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> crate::propagation::PropagationOptions {
        crate::propagation::PropagationOptions::new(
            t_eval,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 10.0,
                min_step: 1e-12,
                max_steps: 100,
            },
            event,
            diagnostics,
        )
        .expect("options should build")
    }

    fn base_request() -> PropagationRequest {
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            two_body_scenario(1.0),
            spacecraft(),
            state(vec![1.0; 6]),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            crate::maneuvers::event_conditions::EventContext::default(),
        )
        .expect("base request should build")
    }

    #[test]
    fn aggregate_builder_composes_request_from_core_inputs() {
        let request = PropagationRequest::new(
            spacecraft(),
            state(vec![1.0; 6]),
            two_body_scenario(1.0),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
        )
        .expect("aggregate builder should compose a scenario-backed request");

        assert!(request.spacecraft.is_some());
        assert!(request.initial_state.is_some());
        assert!(request.scenario.is_some());
        assert!(request.options.is_some());
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            vec![1.0; 6]
        );
    }

    #[test]
    fn aggregate_builder_with_plan_sets_maneuver_plan() {
        let plan = ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])]);
        let request = PropagationRequest::new(
            spacecraft(),
            state(vec![1.0; 6]),
            two_body_scenario(1.0),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
        )
        .expect("aggregate builder should compose a scenario-backed request")
        .with_plan(plan.clone());

        assert_eq!(request.maneuver_plan, plan);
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
        request
            .options
            .as_mut()
            .expect("base request should store options")
            .event
            .options
            .direction = 2;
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
        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            two_body_scenario(1.0),
            spacecraft(),
            state(vec![1.0; 6]),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(
                    Some("plane_crossing"),
                    6,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            EventContext::default(),
        ) {
            Ok(_) => panic!("out-of-range event component should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of range"));
    }

    #[test]
    fn builder_rejects_state_dimension_mismatch() {
        let mut request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(TwoBody::new(1.0)),
            vec![1.0; 6],
            vec![0.0, 0.1],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 1.0,
                min_step: 1.0e-12,
                max_steps: 100,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("custom model request should build");
        request.raw_state = Some(vec![1.0; 5]);

        let err =
            PropagationRequest::validate(&request).expect_err("dimension mismatch should fail");
        assert!(err.to_string().contains("model dimension"));
    }

    #[test]
    fn hamiltonian_scenario_rejects_malformed_payload() {
        let err = match ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: vec![vec![vec![0.0]]; 5],
                clmo: vec![vec![0_u32]],
            },
            "CANONICAL",
            None,
            None,
            Vec::new(),
            Vec::new(),
        ) {
            Ok(_) => panic!("malformed Hamiltonian payload should fail validation"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("must contain 6 variables"));
    }

    #[test]
    fn hamiltonian_scenario_request_validates() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let initial_state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("CANONICAL"),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian { jac_h, clmo },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::propagation::PropagationOptions::new(
            vec![0.0, 0.1],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 1.0,
                min_step: 1.0e-12,
                max_steps: 100,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            initial_state,
            options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("hamiltonian scenario request should build");

        PropagationRequest::validate(&request)
            .expect("hamiltonian scenario request should validate");
    }

    #[test]
    fn rejects_oversized_t_eval() {
        let mut request = base_request();
        request
            .options
            .as_mut()
            .expect("base request should store options")
            .t_eval = (0..=MAX_T_EVAL_POINTS).map(|i| i as f64).collect();
        let err = PropagationRequest::validate(&request).expect_err("oversized t_eval should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn rejects_excessive_max_steps() {
        let mut request = base_request();
        request
            .options
            .as_mut()
            .expect("base request should store options")
            .integrator
            .max_steps = MAX_INTEGRATOR_STEPS + 1;
        let err =
            PropagationRequest::validate(&request).expect_err("oversized max_steps should fail");
        assert!(err.to_string().contains("max_steps must be"));
    }

    #[test]
    fn scenario_backed_request_frame_origin_never_uses_unknown_names() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Some("earth_moon".into()),
                primary: None,
                secondary: None,
                mu: None,
            },
            "EM_ROT",
            None,
            None,
            vec![BodyId::new("earth").unwrap(), BodyId::new("moon").unwrap()],
            Vec::new(),
        )
        .unwrap();

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft(),
            state(vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0]),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .unwrap();

        assert_eq!(
            request.frame_origin(),
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            }
        );
    }

    #[test]
    fn typed_request_composes_spacecraft_and_state() {
        let spacecraft = spacecraft();
        let state = state(vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            two_body_scenario(398600.4418),
            spacecraft.clone(),
            state.clone(),
            options(
                vec![0.0, 3600.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            EventContext::default(),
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
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
    }

    #[test]
    fn typed_request_accepts_translational_mass_state_for_standard_dynamics() {
        let spacecraft = spacecraft();
        let state = SpacecraftState::translational_mass(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
            500.0,
        )
        .expect("translational mass state should build");

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            two_body_scenario(398600.4418),
            spacecraft,
            state.clone(),
            options(
                vec![0.0, 3600.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("typed request should accept a translational mass state");

        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
        PropagationRequest::validate(&request).expect("request should validate");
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
        let inputs = request.execution_inputs().expect("inputs should derive");
        assert_eq!(inputs.y0, state.to_state_vector());
        assert_eq!(request.scenario_epoch_et(), Some(0.0));
        assert!(matches!(
            request.frame_origin(),
            FrameOrigin::CentralBody(body) if body == "earth"
        ));
        assert!(inputs.diagnostics.return_accel_diagnostics);
        assert!(matches!(
            inputs.event,
            Some(EventLocator::PlaneCrossing { component: 2, value })
                if value.abs() < 1e-12
        ));
    }

    #[test]
    fn scenario_metadata_comes_from_stored_request_scenario() {
        let mut request = base_request();
        let updated_scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(4902.800066),
            },
            "J2000",
            Some(123.0),
            Some(BodyId::new("moon").expect("body id should build")),
            vec![BodyId::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("updated scenario should build");

        request.scenario = Some(updated_scenario);

        assert_eq!(request.scenario_epoch_et(), Some(123.0));
        assert!(matches!(
            request.frame_origin(),
            FrameOrigin::CentralBody(body) if body == "moon"
        ));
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
            request
                .scenario
                .as_ref()
                .is_some_and(|scenario| !scenario.perturbations.is_empty()),
            "scenario-backed requests should keep declarative perturbations on the scenario until preparation"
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
                primary: None,
                secondary: None,
                mu: None,
            },
            "EM_ROT",
            None,
            None,
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
            ],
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
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
        assert!(matches!(request.model, PropagationModel::Scenario));
        assert!(matches!(
            request.scenario.as_ref().map(|scenario| &scenario.dynamics),
            Some(DynamicsSpec::Cr3bp { .. })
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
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
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            vec![1.0, 0.0, 0.0, 1.0]
        );
    }

    #[test]
    fn custom_scenario_accepts_typed_arbitrary_state_without_legacy_y0() {
        let initial_state = SpacecraftState {
            time: TimeTag::RelativeSeconds(0.0),
            frame: FrameSpec::physical("J2000"),
            state_layout: crate::state_layout::StateLayout::Arbitrary,
            position: [1.0, 2.0, 3.0],
            velocity: [4.0, 5.0, 6.0],
            mass_kg: None,
            attitude: None,
            angular_rate: None,
            additional_state: vec![7.0, 8.0],
        };
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Custom {
                equations: vec![
                    "y[1]".into(),
                    "y[2]".into(),
                    "y[3]".into(),
                    "y[4]".into(),
                    "y[5]".into(),
                    "y[6]".into(),
                    "y[7]".into(),
                    "-y[0]".into(),
                ],
                constants: HashMap::new(),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("custom scenario should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft(),
            initial_state.clone(),
            options(
                vec![0.0, 0.1],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("custom scenario should accept a typed arbitrary initial state");

        assert_eq!(request.initial_state.as_ref(), Some(&initial_state));
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            initial_state.to_state_vector()
        );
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
