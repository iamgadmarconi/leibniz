use std::sync::Arc;

use super::{
    diagnostics::{DiagnosticsOptions, validate_history_budget},
    events::{EventLocator, EventOptions},
};
#[cfg(test)]
use crate::dynamics::integrators::EventFn;
use crate::{
    dynamics::{
        attitude::{RigidBodySpec, ZohCommandSchedule},
        dynamics::{
            ModelSpec,
            providers::{EnvironmentResolutionRequirements, validate_environment_body_sample_work},
        },
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::ManeuverPlan,
    },
    environment::frames::{FrameAxes, FrameOrigin, InertialAxes},
    mission::{
        scenario::{ScenarioSpec, ScenarioWorkBudget},
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated, require_all_finite, require_strictly_increasing},
    },
};

pub const MAX_T_EVAL_POINTS: usize =
    crate::dynamics::integrators::budget::MAX_INTEGRATION_OUTPUT_POINTS;
pub const MAX_INTEGRATOR_STEPS: usize = crate::dynamics::integrators::budget::MAX_INTEGRATION_STEPS;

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
    pub t_eval: Arc<[f64]>,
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
pub(crate) struct PropagationRequest {
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    scenario: Arc<Validated<ScenarioSpec>>,
    maneuver_plan: ManeuverPlan,
    options: super::PropagationOptions,
    /// M3: rigid-body composition spec for coupled rigid-body propagation.
    rigid_body: Option<RigidBodySpec>,
    /// M3: right-continuous ZOH actuator command schedule (shared with the
    /// prepared dynamics via `Arc`).
    attitude_commands: Option<Arc<ZohCommandSchedule>>,
    /// K2: explicit translational base-model override. When present it replaces
    /// the scenario-derived base model (e.g. a lane dynamics `two_body(mu)`
    /// coupled truth builds its base at `mu` instead of the scenario central
    /// body). Ignored for attitude-only rigid bodies (no translational base).
    base_model_override: Option<ModelSpec>,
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

    /// Aggregate constructor sharing an already-validated scenario.
    ///
    /// Identical to [`Self::new`] but takes the scenario behind an [`Arc`], so
    /// a caller that also needs the scenario after this request is consumed
    /// (e.g. the analysis operations, which feed the same scenario to both the
    /// propagation and the analysis request) can share it instead of
    /// deep-cloning the spec (whose Hamiltonian variant owns large polynomial
    /// tables).
    pub fn new_shared(
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: super::PropagationOptions,
    ) -> LeibnizResult<Self> {
        Self::from_shared_scenario_spec(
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

    /// M3: attach a rigid-body composition spec (coupled layouts only; the
    /// propagation service does not support attitude-only rigid bodies).
    ///
    /// Rigid-body requests are cross-validated at the service boundary
    /// (`PropagationService::prepare_with_context`), after the builders have
    /// attached the spec; the aggregate constructors defer their early
    /// validation for rigid-body initial states for exactly this reason.
    pub fn with_rigid_body(mut self, spec: RigidBodySpec) -> Self {
        self.rigid_body = Some(spec);
        self
    }

    /// K2: attach an explicit translational base-model override.
    ///
    /// Replaces the scenario-derived base model when the prepared propagation
    /// is assembled (see `PropagationService::prepare_with_context`). Used by
    /// the lane dynamics `two_body(mu)` coupled-truth build so the two-body
    /// base is realized at the requested `mu`.
    pub(crate) fn with_base_model_override(mut self, model_spec: ModelSpec) -> Self {
        self.base_model_override = Some(model_spec);
        self
    }

    /// K2: the explicit translational base-model override, if any.
    pub(crate) fn base_model_override(&self) -> Option<&ModelSpec> {
        self.base_model_override.as_ref()
    }

    /// M3: attach a right-continuous ZOH actuator command schedule.
    ///
    /// Requires a rigid-body spec whose actuator suite matches the
    /// schedule's per-device command counts (validated at the service
    /// boundary).
    #[cfg(test)]
    pub fn with_attitude_commands(mut self, schedule: ZohCommandSchedule) -> Self {
        self.attitude_commands = Some(Arc::new(schedule));
        self
    }

    #[cfg(test)]
    pub fn spacecraft(&self) -> &Spacecraft {
        &self.spacecraft
    }

    #[cfg(test)]
    pub fn initial_state(&self) -> &SpacecraftState {
        &self.initial_state
    }

    pub fn scenario_spec(&self) -> &Validated<ScenarioSpec> {
        &self.scenario
    }

    #[cfg(test)]
    pub fn maneuver_plan(&self) -> &ManeuverPlan {
        &self.maneuver_plan
    }

    #[cfg(test)]
    pub fn options(&self) -> &super::PropagationOptions {
        &self.options
    }

    #[allow(
        clippy::type_complexity,
        reason = "The callback or tuple type is part of this named interface and keeps its data-flow contract explicit."
    )]
    pub(crate) fn into_parts(
        self,
    ) -> (
        Spacecraft,
        SpacecraftState,
        Arc<Validated<ScenarioSpec>>,
        ManeuverPlan,
        super::PropagationOptions,
        Option<RigidBodySpec>,
        Option<Arc<ZohCommandSchedule>>,
    ) {
        (
            self.spacecraft,
            self.initial_state,
            self.scenario,
            self.maneuver_plan,
            self.options,
            self.rigid_body,
            self.attitude_commands,
        )
    }

    pub(crate) fn scenario_epoch_et(&self) -> Option<f64> {
        self.scenario_spec().epoch_et()
    }

    pub(crate) fn environment_demand(&self) -> LeibnizResult<super::EnvironmentDemand> {
        let force_world = if self.base_model_override.is_some() || self.is_attitude_only() {
            super::ForceWorldDemand::Detached
        } else {
            super::ForceWorldDemand::Scenario
        };
        super::EnvironmentDemand::derive(
            self.scenario_spec().as_ref(),
            force_world,
            &self.maneuver_plan,
            self.rigid_body.as_ref(),
        )
    }

    pub(crate) fn is_attitude_only(&self) -> bool {
        self.rigid_body
            .as_ref()
            .is_some_and(|rigid_body| !rigid_body.layout.coupled())
    }

    fn declared_force_term_count(&self) -> LeibnizResult<usize> {
        let acceleration_terms = if self
            .rigid_body
            .as_ref()
            .is_some_and(|spec| spec.reference_orbit.is_some())
        {
            0
        } else if let Some(model) = self.base_model_override.as_ref() {
            match model {
                ModelSpec::TwoBody { .. } | ModelSpec::Hamiltonian { .. } => 1,
                ModelSpec::Cr3bp { .. } | ModelSpec::Cr3bpVariational { .. } => 4,
                ModelSpec::NBody { mus, .. } => mus.len().checked_add(1).ok_or_else(|| {
                    LeibnizError::validation("propagation base-model force-term count overflowed")
                })?,
            }
        } else {
            self.scenario_spec().declared_force_term_count()?
        };
        acceleration_terms
            .checked_add(
                self.rigid_body
                    .as_ref()
                    .map_or(0, |spec| spec.torques.len()),
            )
            .ok_or_else(|| {
                LeibnizError::validation(
                    "propagation aggregate force/diagnostic term count overflowed",
                )
            })
    }

    fn validate_scenario_execution_work(&self) -> LeibnizResult<()> {
        let force_term_count = self.declared_force_term_count()?;
        ScenarioWorkBudget.validate_declaration(
            self.scenario_spec().body_ids().len(),
            self.scenario_spec().perturbations().len(),
            force_term_count,
        )?;
        let demand = self.environment_demand()?;
        let requirements = EnvironmentResolutionRequirements::from_provider_requirements(
            demand.providers().clone(),
        );
        validate_environment_body_sample_work(self.scenario_spec(), self.t_eval(), &requirements)?;
        let maximum_steps = self
            .options
            .integrator
            .maximum_steps_for_grid(self.t_eval().len());
        let stages_per_step = self
            .options
            .integrator
            .method
            .stages_per_step(self.options.integrator.order)?;
        let segment_repetitions = match self.attitude_commands.as_ref() {
            Some(schedule) => schedule
                .tick_times_s()
                .len()
                .checked_add(1)
                .ok_or_else(|| {
                    LeibnizError::validation("zoh integration-segment count overflowed")
                })?,
            None => self.maneuver_plan.maximum_integration_segments()?,
        };
        let force_stage_repetitions = if self.options.integrator.method.is_fixed_step() {
            segment_repetitions
        } else {
            1
        };
        ScenarioWorkBudget.validate_force_stage_work([(
            force_term_count,
            maximum_steps,
            stages_per_step,
            force_stage_repetitions,
        )])?;
        Ok(())
    }

    /// Borrow the requested evaluation grid without cloning.
    ///
    /// `execution_inputs` also shares this allocation; this borrowed form is
    /// preferred when no other prepared input is needed.
    pub fn t_eval(&self) -> &[f64] {
        &self.options.t_eval
    }

    /// Derive the initial state vector from the request's initial state.
    ///
    /// Cheap relative to [`execution_inputs`](Self::execution_inputs): it
    /// materializes only the small state vector, not the potentially huge
    /// `t_eval` grid.
    pub(crate) fn initial_state_vector(&self) -> Vec<f64> {
        self.initial_state.to_state_vector()
    }

    /// Resolve the configured native event locator, if any.
    pub(crate) fn event_locator(&self) -> LeibnizResult<Option<EventLocator>> {
        EventLocator::from_native(
            self.options.event.event_type.as_deref(),
            self.options.event.event_component,
            self.options.event.event_value,
        )
    }

    /// Materialize the execution inputs while sharing the immutable time grid.
    pub fn execution_inputs(&self) -> LeibnizResult<PropagationExecutionInputs> {
        Ok(PropagationExecutionInputs {
            y0: self.initial_state_vector(),
            t_eval: self.options.t_eval.clone(),
            integrator: self.options.integrator.clone(),
            event: self.event_locator()?,
            event_options: self.options.event.options,
            diagnostics: self.options.diagnostics,
        })
    }

    fn model_dim(&self) -> LeibnizResult<usize> {
        let declared_dim = self.scenario_spec().expected_dim();

        // M3: a rigid-body request wraps a 6-dimensional translational
        // scenario (the coupled base); the runtime state dimension is the
        // layout's full flat dimension.
        if let Some(spec) = self.rigid_body.as_ref() {
            if declared_dim != 6 {
                return Err(LeibnizError::validation(format!(
                    "rigid-body propagation requires a 6-dimensional translational \
                     scenario base (scenario-declared dimension is {declared_dim})"
                )));
            }
            return Ok(spec.layout.dim());
        }

        if self.initial_state.state_layout()
            == crate::runtime::state_layout::StateLayout::TranslationalMass7
            && declared_dim == 6
        {
            return Ok(7);
        }

        Ok(declared_dim)
    }

    /// Derive the [`FrameOrigin`] from the model specification.
    ///
    /// Uses the stored validated scenario-backed request origin.
    ///
    /// # Errors
    /// Returns the underlying [`ScenarioSpec::origin`] error if the
    /// non-Hamiltonian scenario does not resolve a valid origin. For a
    /// request that has passed [`validate`](Self::validate) this cannot fail,
    /// but the fallible signature keeps the invariant explicit rather than
    /// panicking on a public accessor.
    pub fn frame_origin(&self) -> LeibnizResult<FrameOrigin> {
        if matches!(
            self.scenario_spec().dynamics(),
            crate::mission::scenario::DynamicsSpec::Hamiltonian { .. }
        ) {
            return Ok(FrameOrigin::Opaque(
                self.scenario_spec().frame().to_string(),
            ));
        }
        let origin = match self.scenario_spec().origin()? {
            crate::mission::scenario::ScenarioOrigin::CentralBody(body) => {
                FrameOrigin::CentralBody(body.clone())
            }
            crate::mission::scenario::ScenarioOrigin::SystemBarycenter { primary, secondary } => {
                FrameOrigin::SystemBarycenter {
                    primary: primary.clone(),
                    secondary: secondary.clone(),
                }
            }
        };
        Ok(origin)
    }

    /// Resolve the exact inertial axes declared by a dimensional
    /// translational scenario.
    ///
    /// CR3BP and Hamiltonian scenarios carry intrinsic rotating/canonical
    /// coordinates instead, so they return `None`. Two-body and n-body
    /// scenarios must name one of the supported inertial SPICE frames; a
    /// generic "inertial" label is deliberately not enough to identify a
    /// coordinate system.
    pub(crate) fn inertial_axes(&self) -> LeibnizResult<Option<InertialAxes>> {
        match self.scenario_spec().dynamics() {
            crate::mission::scenario::DynamicsSpec::TwoBody
            | crate::mission::scenario::DynamicsSpec::NBody => {
                match FrameAxes::from_spice_name(self.scenario_spec().frame())? {
                    FrameAxes::Inertial(axes) => Ok(Some(axes)),
                    axes => Err(LeibnizError::validation(format!(
                        "two_body and n_body propagation require exact inertial frame axes \
                         (J2000, ICRF, or ECLIPJ2000); scenario frame '{}' resolves to {axes}",
                        self.scenario_spec().frame(),
                    ))),
                }
            }
            crate::mission::scenario::DynamicsSpec::Cr3bp { .. }
            | crate::mission::scenario::DynamicsSpec::Hamiltonian { .. } => Ok(None),
        }
    }

    #[cfg(test)]
    pub(crate) fn from_parts_for_test(
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Arc<Validated<ScenarioSpec>>,
        maneuver_plan: ManeuverPlan,
        options: super::PropagationOptions,
    ) -> Self {
        Self {
            spacecraft,
            initial_state,
            scenario,
            maneuver_plan,
            options,
            rigid_body: None,
            attitude_commands: None,
            base_model_override: None,
        }
    }

    pub fn from_scenario_spec_with_spacecraft_state(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
    ) -> LeibnizResult<Self> {
        Self::from_shared_scenario_spec(
            Arc::new(scenario),
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
        )
    }

    fn from_shared_scenario_spec(
        scenario: Arc<Validated<ScenarioSpec>>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        options: super::PropagationOptions,
        maneuver_plan: ManeuverPlan,
    ) -> LeibnizResult<Self> {
        spacecraft.validate()?;
        initial_state.validate()?;
        options.validate()?;
        let maneuver_plan = maneuver_plan.resolve_body_indices(scenario.body_ids())?;
        let request = Self {
            scenario,
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
            rigid_body: None,
            attitude_commands: None,
            base_model_override: None,
        };
        // M3: rigid-body requests attach their composition spec via the
        // `with_rigid_body` / `with_attitude_commands` builders AFTER
        // aggregate construction, so constructor-time cross-validation would
        // always reject the not-yet-attached spec. Defer it: the service
        // boundary (`Validatable::validate` inside
        // `PropagationService::prepare_with_context`) re-runs the full
        // validation on every request, so nothing escapes unvalidated.
        if !matches!(
            request.initial_state.state_layout(),
            crate::runtime::state_layout::StateLayout::RigidBody(_)
        ) {
            Self::validate(&request)?;
        }
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let model_dim = self.model_dim()?;
        // Borrow t_eval and derive only the small initial state vector on this
        // validation-only path.
        let t_eval = self.t_eval();
        let integrator = &self.options.integrator;
        let event_options = self.options.event.options;
        let diagnostics = self.options.diagnostics;
        let event = self.event_locator()?;
        let y0 = self.initial_state_vector();
        self.maneuver_plan.clone().validate()?;
        if event.is_some() && self.maneuver_plan.requires_event_authority() {
            return Err(LeibnizError::validation(
                "propagation event locators cannot be combined with event-triggered or finite maneuvers; both require the integrator's single event authority",
            ));
        }
        let spacecraft = &self.spacecraft;
        let initial_state = &self.initial_state;
        let scenario = self.scenario_spec();
        if y0.is_empty() {
            return Err(LeibnizError::validation("y0 must be non-empty"));
        }
        require_all_finite(&y0, "y0")?;
        // M3: rigid-body cross-field validation runs before the dimension
        // checks so spec/state mismatches produce specific errors instead of
        // generic length complaints.
        let inertial_axes = self.inertial_axes()?;
        self.validate_rigid_body(inertial_axes)?;
        if y0.len() != model_dim {
            return Err(LeibnizError::validation(format!(
                "y0 length ({}) does not match model dimension ({})",
                y0.len(),
                model_dim
            )));
        }
        spacecraft.validate()?;
        initial_state.validate()?;
        if initial_state.frame().semantics()
            == crate::mission::spacecraft::FrameSemantics::PhysicalCartesian
        {
            initial_state
                .time()
                .physical_request_epoch(scenario.epoch_et(), "propagation")?;
        } else if let Some(scenario_epoch) = scenario.epoch_et() {
            match initial_state.time() {
                crate::mission::spacecraft::TimeTag::Nondimensional(state_tau) => {
                    if state_tau.abs() > f64::EPSILON {
                        return Err(LeibnizError::validation(
                            "scenario epoch_et requires Nondimensional initial_state.time to be 0.0 at the request boundary",
                        ));
                    }
                }
                tag => {
                    tag.physical_request_epoch(Some(scenario_epoch), "propagation")?;
                }
            }
        }
        if !scenario
            .frame()
            .eq_ignore_ascii_case(initial_state.frame().name())
        {
            return Err(LeibnizError::validation(
                "scenario frame must match spacecraft state frame",
            ));
        }
        if matches!(
            scenario.dynamics(),
            crate::mission::scenario::DynamicsSpec::Hamiltonian { .. }
        ) && initial_state.state_layout()
            != crate::runtime::state_layout::StateLayout::Hamiltonian6
        {
            return Err(LeibnizError::validation(
                "hamiltonian scenario-backed propagation requires a Hamiltonian6 initial_state layout",
            ));
        }
        let initial_state_vector = &y0;
        let initial_state_dim = match initial_state.expected_dim() {
            Some(dim) => dim,
            None if matches!(
                scenario.dynamics(),
                crate::mission::scenario::DynamicsSpec::Hamiltonian { .. }
            ) =>
            {
                initial_state_vector.len()
            }
            None => {
                return Err(LeibnizError::validation(format!(
                    "initial_state layout ({:?}) does not declare a fixed dimension",
                    initial_state.state_layout()
                )));
            }
        };
        if initial_state_dim != model_dim {
            return Err(LeibnizError::validation(format!(
                "initial_state layout dimension ({}) does not match model dimension ({})",
                initial_state_dim, model_dim
            )));
        }
        if !self.maneuver_plan.is_empty()
            && !matches!(
                initial_state.state_layout(),
                crate::runtime::state_layout::StateLayout::Translational6
                    | crate::runtime::state_layout::StateLayout::TranslationalMass7
            )
        {
            return Err(LeibnizError::validation(format!(
                "maneuver propagation requires a translational initial_state layout, got {:?}",
                initial_state.state_layout()
            )));
        }
        self.options.validate()?;
        self.maneuver_plan
            .validate_execution_work(integrator.max_steps)?;
        if !matches!(
            scenario.dynamics(),
            crate::mission::scenario::DynamicsSpec::Hamiltonian { .. }
        ) {
            scenario.origin()?;
        }
        validate_t_eval(t_eval)?;
        if matches!(integrator.method, IntegratorMethod::Fixed)
            && !matches!(integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::validation("order must be 4, 6, or 8"));
        }
        if integrator.max_steps == 0 || integrator.max_steps > MAX_INTEGRATOR_STEPS {
            return Err(LeibnizError::validation(format!(
                "max_steps must be in 1..={MAX_INTEGRATOR_STEPS}"
            )));
        }
        event_options.validate()?;
        diagnostics.validate()?;
        validate_history_budget(diagnostics, integrator.max_steps, model_dim)?;
        self.validate_scenario_execution_work()?;
        if let Some(event) = &event {
            event.validate_for_dim(model_dim)?;
        }
        Ok(())
    }

    /// M3 cross-field validation for rigid-body propagation requests.
    ///
    /// Enforced rules:
    /// 1. a rigid-body initial-state layout requires a rigid-body spec
    ///    (attached via [`with_rigid_body`](Self::with_rigid_body)),
    /// 2. the spec re-validates at the request boundary,
    /// 3. a suite with magnetorquers must declare the magnetic field they
    ///    actuate against: the propagation service evaluates magnetorquer
    ///    torque `m x B`, and a field-less suite would silently produce zero
    ///    magnetic torque (`ActuatorSuiteSpec::validate` deliberately allows
    ///    field-less magnetorquers because FSW-side suites only allocate
    ///    dipole commands and never evaluate torque; the kernel truth lane
    ///    enforces its own pairing via `dynamics.truth_magnetic_field`),
    /// 4. the initial-state layout must equal the spec layout exactly,
    /// 5. only coupled layouts are supported (attitude-only rigid bodies
    ///    propagate at the dynamics layer),
    /// 6. the scenario dynamics family must be two-body or n-body (the
    ///    coupled base must be inertial and dimensional),
    /// 7. attitude commands require an actuator suite whose per-device
    ///    counts match the schedule's uniform command shape,
    /// 8. the schedule's tick times must intersect the closed `t_eval`
    ///    span (the time-base mismatch guard: a fully disjoint schedule
    ///    would silently apply the wrong command history under the
    ///    held-indefinitely / zero-before-first-tick ZOH rules).
    ///
    /// A non-empty maneuver plan is rejected by the shared translational-only
    /// maneuver guard in [`validate`](Self::validate), whose message names
    /// the offending layout.
    fn validate_rigid_body(&self, inertial_axes: Option<InertialAxes>) -> LeibnizResult<()> {
        let state_layout = self.initial_state.state_layout();
        let Some(spec) = self.rigid_body.as_ref() else {
            if self.options.diagnostics.return_torque_diagnostics {
                return Err(LeibnizError::validation(
                    "rigid-body torque diagnostics require a rigid-body propagation request",
                ));
            }
            if matches!(
                state_layout,
                crate::runtime::state_layout::StateLayout::RigidBody(_)
            ) {
                return Err(LeibnizError::validation(
                    "rigid-body initial states require a rigid-body composition spec; \
                     attach one with PropagationRequest::with_rigid_body",
                ));
            }
            if self.attitude_commands.is_some() {
                return Err(LeibnizError::validation(
                    "attitude commands require a rigid-body spec with an actuator suite; \
                     attach one with PropagationRequest::with_rigid_body",
                ));
            }
            return Ok(());
        };
        if self.options.diagnostics.return_torque_diagnostics && spec.torques.is_empty() {
            return Err(LeibnizError::validation(
                "rigid-body torque diagnostics require at least one configured torque model",
            ));
        }
        spec.validate()?;
        // MTQ/field pairing at the torque-evaluation seam: this request's
        // suite feeds `ActuatorSuite::evaluate`, which silently skips the
        // magnetorquer contribution when no field model is present, so a
        // field-less suite with magnetorquers would propagate with zero
        // magnetic torque (a B-dot detumble that never detumbles).
        if let Some(actuators) = spec.actuators.as_ref()
            && !actuators.magnetorquers.is_empty()
            && actuators.magnetic_field.is_none()
        {
            return Err(LeibnizError::validation(
                "rigid-body propagation with magnetorquers requires the actuator \
                 suite to declare the magnetic_field they actuate against; without \
                 a field model the magnetorquer torque m x B cannot be evaluated \
                 and would silently be zero",
            ));
        }
        if state_layout != crate::runtime::state_layout::StateLayout::RigidBody(spec.layout) {
            return Err(LeibnizError::validation(format!(
                "rigid-body requests require an initial_state layout \
                 StateLayout::RigidBody matching the rigid-body spec layout \
                 {:?} (initial_state layout is {state_layout:?})",
                spec.layout,
            )));
        }
        // Reject unsupported dynamics families before applying the exact-axis
        // rule. CR3BP/Hamiltonian have no inertial translational base at all;
        // reporting a missing J2000 axis for them obscures the real contract.
        match self.scenario_spec().dynamics() {
            crate::mission::scenario::DynamicsSpec::TwoBody
            | crate::mission::scenario::DynamicsSpec::NBody => {}
            crate::mission::scenario::DynamicsSpec::Cr3bp { .. } => {
                return Err(LeibnizError::validation(
                    "rigid-body propagation requires a two_body or n_body scenario; \
                     the cr3bp family is rotating/nondimensional and is not supported",
                ));
            }
            crate::mission::scenario::DynamicsSpec::Hamiltonian { .. } => {
                return Err(LeibnizError::validation(
                    "rigid-body propagation requires a two_body or n_body scenario; \
                     the hamiltonian family carries no translational base to couple",
                ));
            }
        }
        match inertial_axes {
            Some(InertialAxes::J2000 | InertialAxes::Icrf) => {}
            Some(InertialAxes::EclipJ2000) => {
                return Err(LeibnizError::validation(
                    "rigid-body propagation requires J2000 or ICRF axes; \
                     ECLIPJ2000 rigid-body propagation is not supported because \
                     attitude quaternions and torque geometry are J2000-referenced",
                ));
            }
            None => {
                return Err(LeibnizError::validation(
                    "rigid-body propagation requires exact J2000 or ICRF inertial axes",
                ));
            }
        }
        if !spec.layout.coupled() && spec.reference_orbit.is_none() {
            return Err(LeibnizError::validation(
                "attitude-only rigid-body layouts are not supported by \
                 PropagationService unless the rigid-body spec carries a \
                 reference orbit for the analytic translational context",
            ));
        }
        if let Some(schedule) = self.attitude_commands.as_ref() {
            let Some(suite) = spec.actuators.as_ref() else {
                return Err(LeibnizError::validation(
                    "attitude commands require a rigid-body spec with an actuator suite",
                ));
            };
            let count_pairs = [
                (
                    "wheel_torques_nm",
                    schedule.wheel_count(),
                    suite.wheel_count(),
                ),
                ("mtq_dipoles_a_m2", schedule.mtq_count(), suite.mtq_count()),
                (
                    "rcs_throttles",
                    schedule.rcs_count(),
                    suite.rcs_thruster_count(),
                ),
            ];
            for (field, schedule_count, suite_count) in count_pairs {
                if schedule_count != suite_count {
                    return Err(LeibnizError::validation(format!(
                        "attitude command schedule {field} device count \
                         {schedule_count} does not match the actuator suite \
                         count {suite_count}",
                    )));
                }
            }
            // Time-base mismatch guard: with every tick before t_start the
            // held-indefinitely rule would silently apply only the LAST
            // command over the whole span, and with every tick after t_end
            // the schedule would be silently ignored (zero actuation before
            // the first tick) — both classic mission-relative-vs-epoch
            // offsets that yield plausible but wrong trajectories with no
            // diagnostic. Require at least one tick inside the closed span.
            // (A malformed t_eval is skipped here and rejected by the
            // dedicated t_eval validation later in `validate`.)
            let t_eval = self.t_eval();
            if let (Some(&span_start), Some(&span_end)) = (t_eval.first(), t_eval.last()) {
                let ticks = schedule.tick_times_s();
                let first_inside = ticks.partition_point(|&tick| tick < span_start);
                let intersects = ticks
                    .get(first_inside)
                    .is_some_and(|&tick| tick <= span_end);
                if span_start <= span_end && !intersects {
                    return Err(LeibnizError::validation(format!(
                        "attitude command schedule tick times [{}, {}] do not \
                         intersect the propagation span [{span_start}, {span_end}]; \
                         the ZOH held-command rules would silently apply the wrong \
                         command history — check that schedule tick times and \
                         t_eval share the same time base",
                        ticks[0],
                        ticks[ticks.len() - 1],
                    )));
                }
            }
        }
        Ok(())
    }
}

impl PropagationRequest {
    /// FROZEN input time-axis normalization (single rule:
    /// `dynamics/propagation/time_axis.rs`).
    ///
    /// When the requested `t_eval` rides the ABSOLUTE `et` axis (its first
    /// sample equals the non-zero scenario epoch), rebase the output grid
    /// onto the epoch-RELATIVE axis. Independently of the grid axis, every
    /// non-zero epoch anchor selectively rebases co-absolute payload times
    /// (maneuver epochs/event windows, ZOH ticks); relative-axis payloads
    /// pass through. This lets an absolute-ET planner result execute on an
    /// epoch-relative grid without changing caller-authored relative burns.
    /// Downstream the engine then runs on ONE axis: environment providers
    /// anchor absolute lookups as `epoch + t`, and the emitted trajectory
    /// satisfies the frozen convention (`metadata.epoch_et` set, `times`
    /// epoch-relative).
    ///
    /// Idempotent: a rebased grid starts at 0.0, and selectively rebased
    /// payloads are recognized as relative on subsequent validation. A zero
    /// epoch is the identity and is skipped.
    ///
    /// # Errors
    /// Propagates [`crate::dynamics::propagation::time_axis::rebase_time_checked`]
    /// errors when a payload time is ambiguous under the magnitude heuristic
    /// for the request's epoch-relative span, and ordering-invariant errors
    /// (strictly increasing ZOH ticks, `t_min < t_max` event windows) when a
    /// mixed rebase/pass-through classification would otherwise corrupt
    /// ordering.
    fn normalize_time_axis(&mut self) -> LeibnizResult<()> {
        let Some(shift_s) = self.scenario_epoch_et().filter(|epoch| *epoch != 0.0) else {
            return Ok(());
        };

        let grid_shift_s =
            super::time_axis::absolute_axis_shift_s(Some(shift_s), &self.options.t_eval);
        // Measure the grid on its eventual relative axis before mutating it.
        // The maximum magnitude also handles supported offset/negative grids
        // without understating the ambiguity band around either origin.
        let span_s = self
            .options
            .t_eval
            .iter()
            .map(|time| (time - grid_shift_s.unwrap_or(0.0)).abs())
            .fold(0.0, f64::max);
        if let Some(grid_shift_s) = grid_shift_s {
            super::time_axis::rebase_times_in_place(self.options.t_eval_mut(), grid_shift_s);
        }
        if !self.maneuver_plan.is_empty() {
            self.maneuver_plan = self.maneuver_plan.rebased_by_s(shift_s, span_s)?;
        }
        if let Some(schedule) = self.attitude_commands.take() {
            self.attitude_commands = Some(Arc::new(schedule.rebased_by_s(shift_s, span_s)?));
        }
        Ok(())
    }
}

impl Validatable for PropagationRequest {
    fn validate(mut self) -> LeibnizResult<Validated<Self>> {
        // Normalize the request onto the epoch-relative time axis BEFORE
        // validation so every prepared propagation runs on one frozen axis.
        self.normalize_time_axis()?;
        self.maneuver_plan = self
            .maneuver_plan
            .resolve_body_indices(self.scenario_spec().body_ids())?;
        // Delegate to the inherent by-ref validation.
        PropagationRequest::validate(&self)?;
        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;
    use crate::{
        dynamics::{
            cr3bp::Cr3bpDynamicSystem,
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{
                BurnFrame, BurnTrigger, EventCondition, EventTrigger, ImpulsiveBurnSpec,
                ManeuverCommand,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        math::polynomial::{IndexTables, algebra::C64, ops},
        mission::{
            scenario::{
                BodyRegistryKey, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec,
                ScenarioSpec,
            },
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{context::Context, state_layout::StateLayout},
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
            crate::runtime::state_layout::StateLayout::Translational6,
            state_vector,
        )
        .expect("state should build")
    }

    fn two_body_scenario(_mu: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn options(
        t_eval: Vec<f64>,
        event: NativeEventConfig,
        diagnostics: DiagnosticsOptions,
    ) -> crate::dynamics::propagation::PropagationOptions {
        crate::dynamics::propagation::PropagationOptions::new(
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

    struct CountingSpice {
        calls: AtomicUsize,
    }

    impl CountingSpice {
        fn record<T>(&self, value: T) -> LeibnizResult<T> {
            self.calls.fetch_add(1, Ordering::Relaxed);
            Ok(value)
        }
    }

    impl SpiceBackend for CountingSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::ALL
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            self.record(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            self.record(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            self.record([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            self.record(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            self.record([0.0; 6])
        }
    }

    #[test]
    fn propagation_rejects_body_sample_work_before_provider_resolution() {
        let body_count = crate::mission::scenario::MAX_SCENARIO_BODY_IDS;
        let body_ids = (0..body_count)
            .map(|index| {
                BodyRegistryKey::new(format!("body_{index}"))
                    .expect("generated body id should validate")
            })
            .collect::<Vec<_>>();
        let perturbations = body_ids
            .iter()
            .take(crate::mission::scenario::MAX_SCENARIO_FORCE_TERMS - 1)
            .cloned()
            .map(|body| PerturbationSpec::ZonalGravity(GravityPerturbationDecl { body, degree: 2 }))
            .collect();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body_ids[0].clone()),
            body_ids,
            perturbations,
        )
        .expect("declaration should fit each structural cap");
        let request = PropagationRequest {
            spacecraft: spacecraft(),
            initial_state: state(vec![1.0; 6]),
            scenario: Arc::new(scenario),
            maneuver_plan: ManeuverPlan::default(),
            options: options(
                vec![0.0, 1.0],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            rigid_body: None,
            attitude_commands: None,
            base_model_override: None,
        };
        let spice = CountingSpice {
            calls: AtomicUsize::new(0),
        };
        let bodies = BodyRegistry::default_solar_system();

        let error = crate::dynamics::propagation::PropagationService::prepare_with_context(
            request,
            Context::new(&spice, &bodies),
        )
        .err()
        .expect("oversized body-provider work must fail during request preflight");

        assert!(
            error.to_string().contains("body-sample work"),
            "unexpected error: {error}"
        );
        assert_eq!(
            spice.calls.load(Ordering::Relaxed),
            0,
            "scenario work preflight must run before any SPICE provider call"
        );
    }

    #[test]
    fn propagation_force_stage_work_accepts_exact_limit_and_rejects_limit_plus_one() {
        let earth = BodyRegistryKey::new("earth").expect("body id should validate");
        let perturbations = std::iter::repeat_with(|| {
            PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth.clone(),
                degree: 2,
            })
        })
        .take(crate::mission::scenario::MAX_SCENARIO_FORCE_TERMS - 1)
        .collect();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth],
            perturbations,
        )
        .expect("exact force-term ceiling should build");
        let request_for_steps = |max_steps| {
            let options = crate::dynamics::propagation::PropagationOptions::new(
                vec![0.0, 1.0],
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-9,
                    atol: 1.0e-9,
                    max_step: 1.0,
                    min_step: 1.0e-12,
                    max_steps,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )?;
            PropagationRequest::from_scenario_spec_with_spacecraft_state(
                scenario.clone(),
                spacecraft(),
                state(vec![1.0; 6]),
                options,
                ManeuverPlan::default(),
            )
        };
        let exact_steps = crate::mission::scenario::MAX_SCENARIO_FORCE_STAGE_WORK
            / crate::mission::scenario::MAX_SCENARIO_FORCE_TERMS
            / 16;

        request_for_steps(exact_steps).expect("exact force-stage ceiling should validate");
        let error = request_for_steps(exact_steps + 1)
            .err()
            .expect("force-stage limit + 1 must fail during request preflight");
        assert!(
            error.to_string().contains("force-stage work"),
            "unexpected error: {error}"
        );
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

        assert_eq!(request.spacecraft.physical().mass_kg(), 500.0);
        assert_eq!(request.initial_state.to_state_vector(), vec![1.0; 6]);
        assert_eq!(request.scenario.epoch_et(), Some(0.0));
        assert_eq!(request.options.t_eval.as_ref(), &[0.0, 1.0]);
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

    #[test]
    fn request_rejects_competing_propagation_and_maneuver_event_authorities() {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::PlaneCrossing {
                        normal: [1.0, 0.0, 0.0],
                    },
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("event-triggered plan should be valid on its own")
        .into_inner();

        let error = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            two_body_scenario(1.0),
            spacecraft(),
            state(vec![1.0; 6]),
            options(
                vec![0.0, 10.0],
                NativeEventConfig::from_parts(
                    Some("plane_crossing"),
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            ),
            plan,
        )
        .err()
        .expect("competing event authorities must fail during request validation");

        assert!(error.to_string().contains("single event authority"));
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

        let system = crate::math::polynomial::PolynomialSystem::from_poly(&h, &tables, 1e-12)
            .expect("harmonic oscillator polynomial should convert");
        system.into_runtime_parts()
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
            EventFn::Surface(surface) => {
                assert_eq!(surface.expected_dim(), 6);
                assert!(
                    surface
                        .eval(0.0, &[0.0, 0.0, 3.5, 0.0, 0.0, 0.0])
                        .unwrap()
                        .abs()
                        < 1e-12
                );
                assert!(
                    (surface.eval(0.0, &[0.0, 0.0, 4.5, 0.0, 0.0, 0.0]).unwrap() - 1.0).abs()
                        < 1e-12
                );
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
        let initial_state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            StateLayout::Variational42,
            (1..=42).map(|value| value as f64).collect(),
        )
        .expect("supported mismatched state should build");
        let request = PropagationRequest::from_parts_for_test(
            spacecraft(),
            initial_state,
            Arc::new(two_body_scenario(1.0)),
            ManeuverPlan::default(),
            options(
                vec![0.0, 0.1],
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
        );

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
    fn hamiltonian_scenario_request_accepts_explicit_hamiltonian_initial_state() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let initial_state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian { jac_h, clmo },
            "CANONICAL",
            None,
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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
    fn hamiltonian_scenario_request_rejects_non_empty_maneuver_plan_at_request_boundary() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let initial_state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian { jac_h, clmo },
            "CANONICAL",
            None,
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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
        let maneuver_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0]),
        )])
        .expect("maneuver plan should validate")
        .into_inner();

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
        ) {
            Ok(_) => {
                panic!("hamiltonian scenario should reject maneuver plans at the request boundary")
            }
            Err(err) => err.to_string(),
        };

        assert!(
            err.contains("maneuver propagation requires a translational initial_state layout"),
            "unexpected error: {err}"
        );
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
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian { jac_h, clmo },
            "CANONICAL",
            None,
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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

        assert!(err.contains("Hamiltonian6"), "unexpected error: {err}");
    }

    #[test]
    fn rejects_oversized_t_eval() {
        let mut request = base_request();
        request.options.t_eval = (0..=MAX_T_EVAL_POINTS)
            .map(|i| i as f64)
            .collect::<Vec<_>>()
            .into();
        let err = PropagationRequest::validate(&request).expect_err("oversized t_eval should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn rejects_excessive_max_steps() {
        let mut request = base_request();
        request.options.integrator.max_steps = MAX_INTEGRATOR_STEPS + 1;
        let err =
            PropagationRequest::validate(&request).expect_err("oversized max_steps should fail");
        assert!(err.to_string().contains("max_steps must not exceed"));
    }

    #[test]
    fn scenario_backed_request_frame_origin_never_uses_unknown_names() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
            },
            "EM_ROT",
            None,
            None,
            vec![
                BodyRegistryKey::new("earth").unwrap(),
                BodyRegistryKey::new("moon").unwrap(),
            ],
            Vec::new(),
        )
        .unwrap();

        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::Nondimensional(0.0),
                FrameSpec::rotating_nondimensional("EM_ROT"),
                crate::runtime::state_layout::StateLayout::Translational6,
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
            request.frame_origin().expect("origin should resolve"),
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
    fn typed_request_composes_scenario_and_options() {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                degree: 2,
            })],
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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
                return_torque_diagnostics: false,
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
        assert_eq!(request.options().t_eval.as_ref(), &[0.0, 3600.0]);
        let inputs = request.execution_inputs().expect("inputs should derive");
        assert_eq!(inputs.y0, state.to_state_vector());
        assert_eq!(request.scenario_epoch_et(), Some(0.0));
        assert!(matches!(
            request.frame_origin().expect("origin should resolve"),
            FrameOrigin::CentralBody(body) if body.as_str() == "earth"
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
            Some(BodyRegistryKey::new("moon").expect("body id should build")),
            vec![BodyRegistryKey::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("updated scenario should build");

        request.scenario = Arc::new(updated_scenario);

        assert_eq!(request.scenario_epoch_et(), Some(123.0));
        assert!(matches!(
            request.frame_origin().expect("origin should resolve"),
            FrameOrigin::CentralBody(body) if body.as_str() == "moon"
        ));
    }

    #[test]
    fn hamiltonian_request_uses_canonical_origin_when_body_metadata_is_opaque() {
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
            SpacecraftState::hamiltonian(
                TimeTag::RelativeSeconds(0.0),
                FrameSpec::hamiltonian("CANONICAL"),
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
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

        assert_eq!(
            request.frame_origin().expect("origin should resolve"),
            FrameOrigin::Opaque("CANONICAL".into())
        );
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
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                degree: 2,
            })],
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
            },
            "EM_ROT",
            None,
            None,
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = crate::dynamics::propagation::PropagationOptions::new(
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

        assert_eq!(request.options().t_eval.as_ref(), &[0.0, 0.5, 1.0]);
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
    fn relative_seconds_state_is_not_validated_by_raw_scenario_epoch_equality() {
        let state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(123.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("relative-seconds state should build");

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(123.0),
                Some(BodyRegistryKey::new("earth").expect("body id should build")),
                vec![BodyRegistryKey::new("earth").expect("body id should build")],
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
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("nondimensional state should build");

        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(123.0),
                Some(BodyRegistryKey::new("earth").expect("body id should build")),
                vec![BodyRegistryKey::new("earth").expect("body id should build")],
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
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0],
        )
        .expect_err("five-element translational state should fail");
        assert!(err.to_string().contains("length 6"));
    }

    // ── Input time-axis normalization (FROZEN rule: propagation/time_axis.rs) ──

    fn anchored_scenario(epoch_et: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(epoch_et),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn anchored_state(epoch_et: f64) -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(epoch_et),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build")
    }

    fn anchored_request(epoch_et: f64, t_eval: Vec<f64>, plan: ManeuverPlan) -> PropagationRequest {
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            anchored_scenario(epoch_et),
            spacecraft(),
            anchored_state(epoch_et),
            options(
                t_eval,
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            ),
            plan,
        )
        .expect("request should build")
    }

    /// FROZEN time-axis normalization: a `t_eval` riding the ABSOLUTE `et`
    /// axis (first sample == the non-zero scenario epoch) is rebased onto
    /// the epoch-relative axis at the validation boundary, together with
    /// the maneuver plan's fixed burn epochs. Emitted trajectories then
    /// satisfy `metadata.epoch_et` = scenario epoch with epoch-RELATIVE
    /// sample times.
    #[test]
    fn absolute_axis_request_is_rebased_onto_the_epoch_relative_axis() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            epoch + 30.0,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![epoch, epoch + 30.0, epoch + 60.0], plan);

        let validated = Validatable::validate(request).expect("request should validate");

        assert_eq!(validated.t_eval(), &[0.0, 30.0, 60.0]);
        let burn_epoch = validated
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should keep its burn")
            .epoch()
            .expect("burn should keep a fixed epoch");
        assert_eq!(burn_epoch, 30.0);
    }

    /// Relative-axis burn epochs survive an absolute `t_eval` rebase.
    #[test]
    fn absolute_t_eval_leaves_relative_maneuver_epochs_unchanged() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            30.0,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![epoch, epoch + 30.0, epoch + 60.0], plan);

        let validated = Validatable::validate(request).expect("request should validate");

        assert_eq!(validated.t_eval(), &[0.0, 30.0, 60.0]);
        let burn_epoch = validated
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should keep its burn")
            .epoch()
            .expect("burn should keep a fixed epoch");
        assert_eq!(burn_epoch, 30.0);
    }

    /// A relative-axis request (grid starting at 0 with a non-zero epoch)
    /// passes through the normalization unchanged.
    #[test]
    fn relative_axis_request_passes_through_unchanged() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            30.0,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![0.0, 30.0, 60.0], plan);

        let validated = Validatable::validate(request).expect("request should validate");

        assert_eq!(validated.t_eval(), &[0.0, 30.0, 60.0]);
        let burn_epoch = validated
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should keep its burn")
            .epoch()
            .expect("burn should keep a fixed epoch");
        assert_eq!(burn_epoch, 30.0);
    }

    /// Planner results carry absolute-ET fixed triggers. They must execute on
    /// the equally valid epoch-relative request grid, and the public report
    /// must add the trajectory anchor exactly once.
    #[test]
    fn relative_grid_executes_absolute_burn_and_reports_absolute_et_once() {
        let epoch = 8.0e8;
        let burn_epoch = epoch + 30.0;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            burn_epoch,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![0.0, 30.0, 60.0], plan);
        let spice = CountingSpice {
            calls: AtomicUsize::new(0),
        };
        let bodies = BodyRegistry::default_solar_system();

        let response = crate::dynamics::propagation::PropagationService::propagate(
            request,
            Context::new(&spice, &bodies),
        )
        .expect("absolute planner burn should execute on a relative grid");
        let outcome = &response
            .maneuver_report
            .expect("maneuver execution should produce a report")
            .outcomes[0];

        assert_eq!(
            (
                outcome.status,
                outcome.scheduled_epoch_et,
                outcome.executed_epoch_et,
                outcome.completed_epoch_et,
            ),
            (
                crate::dynamics::propagation::ManeuverOutcomeStatus::Executed,
                Some(burn_epoch),
                Some(burn_epoch),
                Some(burn_epoch),
            )
        );
    }

    #[test]
    fn relative_grid_rebases_absolute_event_windows_and_zoh_ticks() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: Some([epoch, epoch + 60.0]),
                    offset: 0.0,
                },
                [1.0e-3, 0.0, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("event-triggered plan should validate")
        .into_inner();
        let schedule = ZohCommandSchedule::new(
            vec![epoch, epoch + 60.0],
            vec![
                crate::dynamics::attitude::ActuatorCommands::default(),
                crate::dynamics::attitude::ActuatorCommands::default(),
            ],
        )
        .expect("absolute zoh schedule should validate");
        let mut request =
            anchored_request(epoch, vec![0.0, 30.0, 60.0], plan).with_attitude_commands(schedule);

        request
            .normalize_time_axis()
            .expect("absolute payloads should normalize against a relative grid");

        let burn = request
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should retain its event-triggered burn");
        let BurnTrigger::Event(trigger) = &burn.trigger else {
            panic!("burn should retain its event trigger");
        };
        assert_eq!(trigger.window, Some([0.0, 60.0]));
        assert_eq!(
            request
                .attitude_commands
                .as_ref()
                .expect("request should retain its zoh schedule")
                .tick_times_s(),
            &[0.0, 60.0]
        );
    }

    /// A scenario anchored one day after J2000 (`epoch = span = 86400 s`)
    /// makes a relative-looking burn at `t = 50000` ambiguous under the
    /// magnitude heuristic: it lies within one grid span of both axis
    /// origins. Validation must reject the request instead of silently
    /// rebasing the burn onto a time that never fires.
    #[test]
    fn ambiguous_maneuver_epoch_fails_validation() {
        let epoch = 86_400.0;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            50_000.0,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![epoch, epoch + epoch], plan);

        let err = match Validatable::validate(request) {
            Err(err) => err,
            Ok(_) => panic!("ambiguous burn must be rejected"),
        };
        assert!(matches!(err, LeibnizError::Validation(_)));
        let msg = err.to_string();
        assert!(msg.contains("ambiguous"), "message was: {msg}");
    }

    #[test]
    fn relative_grid_rejects_ambiguous_maneuver_epoch() {
        let epoch = 86_400.0;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            50_000.0,
            [1.0e-3, 0.0, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let request = anchored_request(epoch, vec![0.0, epoch], plan);

        let err = match Validatable::validate(request) {
            Err(err) => err,
            Ok(_) => panic!("ambiguous burn must be rejected on a relative grid"),
        };

        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("ambiguous"));
    }

    /// Normalization is idempotent through repeated validation: the rebased
    /// grid starts at 0, which never re-matches a non-zero epoch.
    #[test]
    fn time_axis_normalization_is_idempotent_across_revalidation() {
        let epoch = 8.0e8;
        let request = anchored_request(epoch, vec![epoch, epoch + 60.0], ManeuverPlan::default());

        let once = Validatable::validate(request)
            .expect("request should validate")
            .into_inner();
        let twice = Validatable::validate(once).expect("request should revalidate");

        assert_eq!(twice.t_eval(), &[0.0, 60.0]);
    }
}
