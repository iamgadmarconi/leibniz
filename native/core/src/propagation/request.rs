use super::{
    diagnostics::{DiagnosticsOptions, validate_history_budget},
    events::{EventLocator, EventOptions},
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::{EventFn, IntegratorConfig, IntegratorMethod},
    maneuvers::types::ManeuverPlan,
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
pub struct PropagationExecutionInputs {
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub event: Option<EventLocator>,
    pub event_options: EventOptions,
    pub diagnostics: DiagnosticsOptions,
}

/// Canonical scenario-backed propagation request with concrete validated inputs.
///
/// ```compile_fail
/// use native_core::propagation::PropagationRequest;
///
/// fn break_request(mut request: PropagationRequest) {
///     request.spacecraft = None;
/// }
/// ```
pub struct PropagationRequest {
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    scenario: Validated<ScenarioSpec>,
    maneuver_plan: ManeuverPlan,
    options: super::PropagationOptions,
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
        )
    }

    pub fn with_plan(mut self, maneuver_plan: ManeuverPlan) -> Self {
        self.maneuver_plan = maneuver_plan;
        self
    }

    pub fn spacecraft(&self) -> &Spacecraft {
        &self.spacecraft
    }

    pub fn initial_state(&self) -> &SpacecraftState {
        &self.initial_state
    }

    pub fn scenario_spec(&self) -> &Validated<ScenarioSpec> {
        &self.scenario
    }

    pub fn maneuver_plan(&self) -> &ManeuverPlan {
        &self.maneuver_plan
    }

    pub fn options(&self) -> &super::PropagationOptions {
        &self.options
    }

    pub(crate) fn into_parts(
        self,
    ) -> (
        Spacecraft,
        SpacecraftState,
        Validated<ScenarioSpec>,
        ManeuverPlan,
        super::PropagationOptions,
    ) {
        (
            self.spacecraft,
            self.initial_state,
            self.scenario,
            self.maneuver_plan,
            self.options,
        )
    }

    pub(crate) fn scenario_epoch_et(&self) -> Option<f64> {
        self.scenario_spec().epoch_et()
    }

    pub fn execution_inputs(&self) -> LeibnizResult<PropagationExecutionInputs> {
        Ok(PropagationExecutionInputs {
            y0: self.initial_state.to_state_vector(),
            t_eval: self.options.t_eval.clone(),
            integrator: self.options.integrator.clone(),
            event: EventLocator::from_native(
                self.options.event.event_type.as_deref(),
                self.options.event.event_component,
                self.options.event.event_value,
            )?,
            event_options: self.options.event.options,
            diagnostics: self.options.diagnostics,
        })
    }

    fn model_dim(&self) -> LeibnizResult<usize> {
        let declared_dim = self.scenario_spec().expected_dim();

        if self.initial_state.state_layout == crate::state_layout::StateLayout::TranslationalMass7
            && declared_dim == 6
        {
            return Ok(7);
        }

        Ok(declared_dim)
    }

    /// Derive the [`FrameOrigin`] from the model specification.
    ///
    /// Uses the stored validated scenario-backed request origin.
    pub fn frame_origin(&self) -> FrameOrigin {
        if matches!(
            self.scenario_spec().dynamics(),
            crate::scenario::DynamicsSpec::Hamiltonian { .. }
        ) {
            return self
                .scenario_spec()
                .central_body()
                .map(|body| FrameOrigin::CentralBody(body.as_str().to_string()))
                .unwrap_or(FrameOrigin::Sun);
        }
        match self
            .scenario_spec()
            .origin()
            .expect("validated scenario-backed requests must have a valid origin")
        {
            crate::scenario::ScenarioOrigin::CentralBody(body) => {
                FrameOrigin::CentralBody(body.as_str().to_string())
            }
            crate::scenario::ScenarioOrigin::SystemBarycenter { primary, secondary } => {
                FrameOrigin::SystemBarycenter {
                    primary: primary.as_str().to_string(),
                    secondary: secondary.as_str().to_string(),
                }
            }
        }
    }

    pub(crate) fn from_scenario_spec_with_spacecraft_state_unvalidated(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
    ) -> LeibnizResult<Self> {
        spacecraft.validate()?;
        initial_state.validate()?;
        options.validate()?;
        let stored_options = options.clone();

        Ok(Self {
            spacecraft,
            initial_state,
            scenario,
            maneuver_plan,
            options: stored_options,
        })
    }

    #[cfg(test)]
    pub(crate) fn from_parts_for_test(
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Validated<ScenarioSpec>,
        maneuver_plan: ManeuverPlan,
        options: super::PropagationOptions,
    ) -> Self {
        Self {
            spacecraft,
            initial_state,
            scenario,
            maneuver_plan,
            options,
        }
    }

    pub fn from_scenario_spec_with_spacecraft_state(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
    ) -> LeibnizResult<Self> {
        let request = Self::from_scenario_spec_with_spacecraft_state_unvalidated(
            scenario,
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
        )?;
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let model_dim = self.model_dim()?;
        let inputs = self.execution_inputs()?;
        self.maneuver_plan.clone().validate()?;
        let spacecraft = &self.spacecraft;
        let initial_state = &self.initial_state;
        let scenario = self.scenario_spec();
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
        spacecraft.validate()?;
        initial_state.validate()?;
        if let Some(scenario_epoch) = scenario.epoch_et() {
            match &initial_state.time {
                crate::spacecraft::TimeTag::EphemerisTime(state_epoch) => {
                    if (scenario_epoch - state_epoch).abs() > f64::EPSILON {
                        return Err(LeibnizError::validation(
                            "scenario epoch_et must match spacecraft state epoch when both are provided",
                        ));
                    }
                }
                crate::spacecraft::TimeTag::RelativeSeconds(state_offset) => {
                    if state_offset.abs() > f64::EPSILON {
                        return Err(LeibnizError::validation(
                            "scenario epoch_et requires RelativeSeconds initial_state.time to be 0.0 at the request boundary",
                        ));
                    }
                }
                crate::spacecraft::TimeTag::Nondimensional(state_tau) => {
                    if state_tau.abs() > f64::EPSILON {
                        return Err(LeibnizError::validation(
                            "scenario epoch_et requires Nondimensional initial_state.time to be 0.0 at the request boundary",
                        ));
                    }
                }
            }
        }
        if !scenario
            .frame()
            .eq_ignore_ascii_case(&initial_state.frame.name)
        {
            return Err(LeibnizError::validation(
                "scenario frame must match spacecraft state frame",
            ));
        }
        if matches!(
            scenario.dynamics(),
            crate::scenario::DynamicsSpec::Hamiltonian { .. }
        ) && initial_state.state_layout != crate::state_layout::StateLayout::Arbitrary
        {
            return Err(LeibnizError::validation(
                "hamiltonian scenario-backed propagation requires an arbitrary initial_state layout until a dedicated Hamiltonian state family exists",
            ));
        }
        let initial_state_vector = initial_state.to_state_vector();
        let initial_state_dim = match initial_state.expected_dim() {
            Some(dim) => dim,
            None if matches!(
                scenario.dynamics(),
                crate::scenario::DynamicsSpec::Custom { .. }
                    | crate::scenario::DynamicsSpec::Hamiltonian { .. }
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
        self.options.validate()?;
        if !matches!(
            scenario.dynamics(),
            crate::scenario::DynamicsSpec::Hamiltonian { .. }
        ) {
            scenario.origin()?;
        }
        if matches!(
            scenario.dynamics(),
            crate::scenario::DynamicsSpec::Custom { .. }
        ) && !self.maneuver_plan.is_empty()
        {
            return Err(LeibnizError::validation(
                "custom dynamics does not support maneuver plans on the typed request path",
            ));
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
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand},
        polynomial::{IndexTables, algebra::C64, ops},
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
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
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Translational6,
            state_vector,
        )
        .expect("state should build")
    }

    fn two_body_scenario(_mu: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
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

        assert_eq!(request.spacecraft.physical.mass_kg, 500.0);
        assert_eq!(request.initial_state.to_state_vector(), vec![1.0; 6]);
        assert_eq!(request.scenario.epoch_et(), Some(0.0));
        assert_eq!(request.options.t_eval, vec![0.0, 1.0]);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            vec![1.0; 6]
        );
    }

    #[test]
    fn aggregate_builder_with_plan_sets_maneuver_plan() {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [0.0, 0.1, 0.0],
        ))])
        .expect("plan should build")
        .into_inner();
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

        assert_eq!(request.maneuver_plan(), &plan);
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
        request.options.event.options.direction = 2;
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
        ) {
            Ok(_) => panic!("out-of-range event component should fail"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of range"));
    }

    #[test]
    fn builder_rejects_state_dimension_mismatch() {
        let initial_state = SpacecraftState::arbitrary(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            None,
            None,
            None,
            vec![2.0, 3.0],
        )
        .expect("arbitrary state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state_unvalidated(
            two_body_scenario(1.0),
            spacecraft(),
            initial_state,
            options(
                vec![0.0, 0.1],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
        )
        .expect("request should build without immediate validation");

        let err =
            PropagationRequest::validate(&request).expect_err("dimension mismatch should fail");
        assert!(err.to_string().contains("y0 length"));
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
    fn hamiltonian_scenario_request_accepts_arbitrary_initial_state() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let initial_state = SpacecraftState::arbitrary(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            None,
            None,
            None,
            Vec::new(),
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
            initial_state.clone(),
            options,
            ManeuverPlan::default(),
        )
        .expect("hamiltonian scenario request should build");

        assert_eq!(request.initial_state(), &initial_state);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            initial_state.to_state_vector()
        );
        PropagationRequest::validate(&request)
            .expect("hamiltonian scenario request should validate");
    }

    #[test]
    fn hamiltonian_scenario_request_rejects_translational_initial_state() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let initial_state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("CANONICAL"),
            crate::state_layout::StateLayout::Translational6,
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

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            initial_state,
            options,
            ManeuverPlan::default(),
        ) {
            Ok(_) => panic!("hamiltonian scenario should reject translational initial state"),
            Err(err) => err.to_string(),
        };

        assert!(err.contains("arbitrary"), "unexpected error: {err}");
    }

    #[test]
    fn rejects_oversized_t_eval() {
        let mut request = base_request();
        request.options.t_eval = (0..=MAX_T_EVAL_POINTS).map(|i| i as f64).collect();
        let err = PropagationRequest::validate(&request).expect_err("oversized t_eval should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn rejects_excessive_max_steps() {
        let mut request = base_request();
        request.options.integrator.max_steps = MAX_INTEGRATOR_STEPS + 1;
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
            SpacecraftState::from_state_vector(
                TimeTag::Nondimensional(0.0),
                FrameSpec::rotating_nondimensional("EM_ROT"),
                crate::state_layout::StateLayout::Translational6,
                vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
            )
            .expect("cr3bp state should build"),
            options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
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
        )
        .expect("typed request should build");

        assert_eq!(request.spacecraft(), &spacecraft);
        assert_eq!(request.initial_state(), &state);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
    }

    #[test]
    fn typed_request_accepts_translational_mass_state_for_standard_dynamics() {
        let spacecraft = spacecraft();
        let state = SpacecraftState::translational_mass(
            TimeTag::EphemerisTime(0.0),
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
        )
        .expect("typed request should accept a translational mass state");

        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
        PropagationRequest::validate(&request).expect("request should validate");
    }

    #[test]
    fn custom_scenario_request_retains_concrete_initial_state_storage() {
        let spacecraft = spacecraft();
        let initial_state = SpacecraftState::translational_mass(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            500.0,
        )
        .expect("custom state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Custom {
                equations: vec![
                    "y[3]".into(),
                    "y[4]".into(),
                    "y[5]".into(),
                    "-y[0]".into(),
                    "-y[1]".into(),
                    "-y[2]".into(),
                    "0.0".into(),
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
            spacecraft,
            initial_state.clone(),
            options(
                vec![0.0, 0.1],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
        )
        .expect("custom typed request should build");

        assert_eq!(request.initial_state(), &initial_state);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            initial_state.to_state_vector()
        );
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
            crate::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                degree: 2,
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
        )
        .expect("typed scenario request should build");

        assert_eq!(request.spacecraft(), &spacecraft);
        assert_eq!(request.initial_state(), &state);
        assert_eq!(request.scenario_spec().epoch_et(), Some(0.0));
        assert_eq!(request.options().t_eval, vec![0.0, 3600.0]);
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
            DynamicsSpec::TwoBody,
            "J2000",
            Some(123.0),
            Some(BodyId::new("moon").expect("body id should build")),
            vec![BodyId::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("updated scenario should build");

        request.scenario = updated_scenario;

        assert_eq!(request.scenario_epoch_et(), Some(123.0));
        assert!(matches!(
            request.frame_origin(),
            FrameOrigin::CentralBody(body) if body == "moon"
        ));
    }

    #[test]
    fn hamiltonian_request_does_not_require_body_origin_metadata() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Hamiltonian { jac_h, clmo },
                "CANONICAL",
                None,
                None,
                Vec::new(),
                Vec::new(),
            )
            .expect("hamiltonian scenario should build"),
            spacecraft(),
            SpacecraftState::arbitrary(
                TimeTag::RelativeSeconds(0.0),
                FrameSpec::physical("CANONICAL"),
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                None,
                None,
                None,
                Vec::new(),
            )
            .expect("hamiltonian state should build"),
            options(
                vec![0.0, 0.1],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
        )
        .expect("hamiltonian request should build without central body metadata");

        assert_eq!(request.frame_origin(), FrameOrigin::Sun);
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
            crate::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                degree: 2,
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
        )
        .expect("typed scenario request should build");

        assert!(
            !request.scenario.perturbations().is_empty(),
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
            crate::state_layout::StateLayout::Translational6,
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
        )
        .expect("typed cr3bp request should build");

        assert_eq!(request.options().t_eval, vec![0.0, 0.5, 1.0]);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            state.to_state_vector()
        );
        assert!(matches!(
            request.scenario_spec().dynamics(),
            DynamicsSpec::Cr3bp { .. }
        ));
    }

    #[test]
    fn custom_scenario_accepts_typed_arbitrary_state_without_legacy_y0() {
        let initial_state = SpacecraftState {
            time: TimeTag::EphemerisTime(0.0),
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
        )
        .expect("custom scenario should accept a typed arbitrary initial state");

        assert_eq!(request.initial_state(), &initial_state);
        assert_eq!(
            request.execution_inputs().expect("inputs should derive").y0,
            initial_state.to_state_vector()
        );
    }

    #[test]
    fn relative_seconds_state_is_not_validated_by_raw_scenario_epoch_equality() {
        let state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(123.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("relative-seconds state should build");

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(123.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            spacecraft(),
            state,
            options(
                vec![0.0, 3600.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
        ) {
            Ok(_) => {
                panic!("relative-seconds state should not compare directly to scenario epoch_et")
            }
            Err(err) => err,
        };

        assert!(
            err.to_string().contains("RelativeSeconds"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn nondimensional_state_is_not_validated_by_raw_scenario_epoch_equality() {
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(123.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("nondimensional state should build");

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(123.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            spacecraft(),
            state,
            options(
                vec![0.0, 3600.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            ManeuverPlan::default(),
        ) {
            Ok(_) => {
                panic!("nondimensional state should not compare directly to scenario epoch_et")
            }
            Err(err) => err,
        };

        assert!(
            err.to_string().contains("Nondimensional"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn typed_state_rejects_invalid_shape() {
        let err = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Translational6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0],
        )
        .expect_err("five-element translational state should fail");
        assert!(err.to_string().contains("length 6"));
    }
}
