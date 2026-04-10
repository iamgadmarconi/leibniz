use super::{diagnostics::collect_requested_accel_diagnostics, request::PropagationRequest};
use crate::{
    context::Context,
    dynamics::{
        DynamicsBuilder, DynamicsRequest, ManeuverForceSpec, ModelSpec, PreparedDynamics,
        PropagationDynamics,
        cache::CacheStats,
        context::{StateFrame, StateLayout},
        perturbations::{AccelDiagnostics, PerturbationConfig, egm_service::egm_cache_snapshot},
        providers::{ProviderCacheStats, ResolvedEnvironment},
    },
    errors::LeibnizResult,
    integrators::{self, IntegrationResult},
    maneuvers::{
        PreparedFiniteCommand, PreparedImpulsiveCommand, PreparedManeuverCommand,
        PreparedManeuverPlan,
        event_conditions::EventContext,
        sequence::{PreparedCommandOutcome, PreparedPlanExecution, propagate_prepared_plan_ctx},
        types::{ManeuverCommand, ManeuverPlan, ManeuverTrajectory},
    },
    observability::run_observed,
    trajectory::{Frame, FrameAxes, FrameOrigin, InertialAxes, Trajectory, TrajectoryMetadata},
    validation::{Validatable, Validated},
};

/// Outcome of an event detection during propagation.
///
/// Produced when an event function's zero-crossing is detected and located.
/// `None` at the `PropagationResponse` level means no event was triggered.
#[derive(Debug, Clone)]
pub struct EventOutcome {
    /// Time at which the event surface was crossed.
    pub time: f64,
    /// State vector at the event epoch.
    pub state: Vec<f64>,
    /// Direction of the zero-crossing (rising, falling, or at-surface).
    pub edge: crate::events::EventEdge,
    /// Switching function value at the refined event time (should be near zero).
    pub value: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverOutcomeKind {
    Impulsive,
    Finite,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverOutcomeStatus {
    Executed,
    Unresolved,
    Skipped,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverOutcome {
    pub command_index: usize,
    pub kind: ManeuverOutcomeKind,
    pub status: ManeuverOutcomeStatus,
    pub scheduled_epoch_et: Option<f64>,
    pub executed_epoch_et: Option<f64>,
    pub delta_v_mps: Option<[f64; 3]>,
    pub mass_delta_kg: Option<f64>,
    pub message: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverExecutionReport {
    pub outcomes: Vec<ManeuverOutcome>,
    pub total_delta_v_mps: f64,
    pub unresolved_command_count: usize,
}

pub struct PropagationResponse {
    pub trajectory: Trajectory,
    pub event: Option<EventOutcome>,
    pub maneuver_report: Option<ManeuverExecutionReport>,
    pub accel_diagnostics: Option<AccelDiagnostics>,
    pub resolved_maneuver_epochs: Vec<f64>,
    pub provider_cache_stats: ProviderCacheStats,
    pub egm_cache_stats: CacheStats,
}

#[derive(Debug, Clone)]
enum PreparedFrameOrigin {
    Fixed(FrameOrigin),
}

impl PreparedFrameOrigin {
    fn resolve(request: &PropagationRequest) -> LeibnizResult<Self> {
        Ok(Self::Fixed(request.frame_origin()))
    }

    fn into_frame_origin(self) -> FrameOrigin {
        match self {
            Self::Fixed(origin) => origin,
        }
    }
}

/// Consume an `IntegrationResult`, moving times/states/derivatives into a
/// `Trajectory` and returning the remaining fields.
fn build_trajectory_owned(
    result: IntegrationResult,
    model: &dyn PropagationDynamics,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
) -> LeibnizResult<(Trajectory, Option<EventOutcome>)> {
    let ctx = model.context();
    let origin = origin.into_frame_origin();
    let event = if result.event_hit {
        Some(EventOutcome {
            time: result.event_time.unwrap_or(f64::NAN),
            state: result.event_state.unwrap_or_default(),
            edge: result
                .event_edge
                .unwrap_or(crate::events::EventEdge::AtSurface),
            value: result.event_value.unwrap_or(f64::NAN),
        })
    } else {
        None
    };
    // Map DynamicsContext.frame (StateFrame) → FrameAxes
    let axes = match ctx.frame {
        StateFrame::InertialCartesian => FrameAxes::Inertial(InertialAxes::J2000),
        StateFrame::Cr3bpRotating => match &origin {
            FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            _ => FrameAxes::Synodic {
                primary: "unknown".into(),
                secondary: "unknown".into(),
            },
        },
        StateFrame::Unknown => FrameAxes::Unknown,
    };
    let frame = Frame::new(origin, axes);
    let trajectory = Trajectory::new(
        result.times,
        result.states_flat,
        result.dim,
        frame,
        ctx.units,
        TrajectoryMetadata {
            epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
        },
        Some(result.derivatives_flat),
    )?;
    Ok((trajectory, event))
}

fn should_resample_maneuver_output_to_grid(trajectory: &Trajectory, t_eval: &[f64]) -> bool {
    t_eval.len() >= 2 && trajectory.times() != t_eval
}

fn delta_v_vector_mps(delta_v_kmps: [f64; 3]) -> [f64; 3] {
    delta_v_kmps.map(|component| component * 1000.0)
}

fn delta_v_scalar_mps(delta_v_kmps: f64) -> f64 {
    delta_v_kmps * 1000.0
}

fn maneuver_outcome_kind(command: &PreparedManeuverCommand) -> ManeuverOutcomeKind {
    match command {
        PreparedManeuverCommand::Impulsive(_) => ManeuverOutcomeKind::Impulsive,
        PreparedManeuverCommand::Finite(_) => ManeuverOutcomeKind::Finite,
    }
}

fn maneuver_scheduled_epoch_et(command: &PreparedManeuverCommand) -> Option<f64> {
    match command.trigger() {
        crate::maneuvers::types::BurnTrigger::Epoch(epoch) => Some(*epoch),
        crate::maneuvers::types::BurnTrigger::Event(_) => None,
    }
}

fn build_maneuver_report(
    prepared_maneuvers: &PreparedManeuverPlan,
    command_outcomes: &[PreparedCommandOutcome],
) -> ManeuverExecutionReport {
    let mut outcomes = Vec::with_capacity(prepared_maneuvers.commands().len());
    let mut total_delta_v_mps = 0.0;
    let mut unresolved_command_count = 0usize;

    for (command_index, (command, outcome)) in prepared_maneuvers
        .commands()
        .iter()
        .zip(command_outcomes.iter())
        .enumerate()
    {
        let kind = maneuver_outcome_kind(command);
        let scheduled_epoch_et = maneuver_scheduled_epoch_et(command);
        let (status, executed_epoch_et, delta_v_mps, mass_delta_kg, message, delta_v_contrib_mps) =
            match outcome {
                PreparedCommandOutcome::ImpulsiveExecuted { burn, epoch } => (
                    ManeuverOutcomeStatus::Executed,
                    Some(*epoch),
                    Some(delta_v_vector_mps(burn.delta_v)),
                    None,
                    None,
                    delta_v_scalar_mps(burn.magnitude()),
                ),
                PreparedCommandOutcome::FiniteExecuted(metadata) => (
                    ManeuverOutcomeStatus::Executed,
                    Some(metadata.start_time),
                    None,
                    Some(-metadata.fuel_consumed_kg),
                    None,
                    delta_v_scalar_mps(metadata.achieved_delta_v),
                ),
                PreparedCommandOutcome::Unresolved { message } => {
                    unresolved_command_count += 1;
                    (
                        ManeuverOutcomeStatus::Unresolved,
                        None,
                        None,
                        None,
                        message.clone(),
                        0.0,
                    )
                }
                PreparedCommandOutcome::Skipped { message } => (
                    ManeuverOutcomeStatus::Skipped,
                    None,
                    None,
                    None,
                    message.clone(),
                    0.0,
                ),
            };
        total_delta_v_mps += delta_v_contrib_mps;
        outcomes.push(ManeuverOutcome {
            command_index,
            kind,
            status,
            scheduled_epoch_et,
            executed_epoch_et,
            delta_v_mps,
            mass_delta_kg,
            message,
        });
    }

    ManeuverExecutionReport {
        outcomes,
        total_delta_v_mps,
        unresolved_command_count,
    }
}

fn derive_resolved_maneuver_epochs(report: &ManeuverExecutionReport) -> Vec<f64> {
    report
        .outcomes
        .iter()
        .filter(|outcome| outcome.kind == ManeuverOutcomeKind::Impulsive)
        .map(|outcome| {
            if outcome.status == ManeuverOutcomeStatus::Executed {
                outcome
                    .executed_epoch_et
                    .or(outcome.scheduled_epoch_et)
                    .unwrap_or(f64::NAN)
            } else {
                f64::NAN
            }
        })
        .collect()
}

pub struct PropagationService;

impl PropagationService {
    pub fn propagate(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PropagationResponse> {
        let prepared = Self::prepare_with_context(request, ctx)?;
        Self::run(prepared)
    }

    pub fn prepare(request: PropagationRequest) -> LeibnizResult<PreparedPropagation> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_request(validated)
    }

    pub fn prepare_with_context(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPropagation> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_request_with_context(validated, ctx)
    }

    pub(crate) fn prepare_from_resolved(
        request: PropagationRequest,
        environment: ResolvedEnvironment,
        model_spec: ModelSpec,
    ) -> LeibnizResult<PreparedPropagation> {
        PreparedPropagation::from_resolved(request, environment, model_spec)
    }

    pub(crate) fn propagate_from_resolved(
        request: PropagationRequest,
        environment: ResolvedEnvironment,
        model_spec: ModelSpec,
    ) -> LeibnizResult<PropagationResponse> {
        let prepared = Self::prepare_from_resolved(request, environment, model_spec)?;
        Self::run(prepared)
    }

    pub(crate) fn propagate_maneuver_plan_with_custom_model(
        model: Box<dyn PropagationDynamics>,
        y0: Vec<f64>,
        maneuver_plan: ManeuverPlan,
        t_span: [f64; 2],
        integrator: crate::integrators::IntegratorConfig,
        steps_per_segment: usize,
        event: super::request::NativeEventConfig,
    ) -> LeibnizResult<ManeuverTrajectory> {
        let request = PropagationRequest::from_custom_model_unvalidated(
            model,
            y0,
            Self::custom_t_eval(t_span, steps_per_segment),
            integrator,
            event,
        )?
        .with_plan(maneuver_plan);
        let prepared = Self::prepare(request)?;
        Self::run_maneuver_trajectory(prepared, steps_per_segment)
    }

    pub(crate) fn propagate_maneuver_plan(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<ManeuverTrajectory> {
        // Prior-plan replay and other internal maneuver callers can provide a
        // minimal `t_eval`, so keep event searches and segment histories
        // numerically stable with a denser default than the raw output grid.
        let steps_per_segment = request.execution_inputs()?.t_eval.len().max(200);
        let prepared = Self::prepare_with_context(request, ctx)?;
        Self::run_maneuver_trajectory(prepared, steps_per_segment)
    }

    pub fn run(prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        run_observed(
            "propagation.run",
            || -> LeibnizResult<PropagationResponse> {
                if prepared.prepared_maneuvers.is_empty() {
                    Self::run_continuous(prepared)
                } else {
                    Self::run_with_maneuvers(prepared)
                }
            },
        )
    }

    fn custom_t_eval(t_span: [f64; 2], steps_per_segment: usize) -> Vec<f64> {
        let steps = steps_per_segment.max(2);
        if steps == 2 {
            return vec![t_span[0], t_span[1]];
        }
        let dt = (t_span[1] - t_span[0]) / (steps - 1) as f64;
        (0..steps)
            .map(|index| t_span[0] + dt * index as f64)
            .collect()
    }

    fn execute_prepared_maneuvers(
        model: &dyn crate::dynamics::DynamicsModel,
        prepared_maneuvers: &PreparedManeuverPlan,
        y0: &[f64],
        t_span: [f64; 2],
        integrator: crate::integrators::IntegratorConfig,
        steps_per_segment: usize,
        event: Option<crate::integrators::EventFn<'static>>,
        event_options: super::events::EventOptions,
        event_context: &EventContext,
    ) -> LeibnizResult<PreparedPlanExecution> {
        propagate_prepared_plan_ctx(
            model,
            prepared_maneuvers,
            y0,
            t_span,
            integrator,
            steps_per_segment.max(2),
            event,
            event_options,
            event_context,
        )
    }

    fn run_maneuver_trajectory(
        prepared: PreparedPropagation,
        steps_per_segment: usize,
    ) -> LeibnizResult<ManeuverTrajectory> {
        let PreparedPropagation {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            dynamics,
            diagnostics: _,
            _maneuver_plan: _,
            prepared_maneuvers,
            event_context,
            epoch_et: _,
            origin: _,
        } = prepared;
        let t_start = t_eval[0];
        let t_end = t_eval[t_eval.len() - 1];
        Self::execute_prepared_maneuvers(
            dynamics.model.as_ref(),
            &prepared_maneuvers,
            &y0,
            [t_start, t_end],
            integrator,
            steps_per_segment,
            event,
            event_options,
            &event_context,
        )
        .map(|execution| execution.trajectory)
    }

    fn run_continuous(mut prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        let mut rhs_cb =
            |t: f64, y: &[f64], out: &mut [f64]| prepared.dynamics.model.rhs(t, y, out);
        let result = integrators::dispatch(
            prepared.integrator,
            &mut rhs_cb,
            &prepared.y0,
            &prepared.t_eval,
            prepared.diagnostics.return_accel_diagnostics,
            prepared.event.as_mut(),
            &prepared.event_options,
        )?;
        // Collect diagnostics before consuming the integration result (needs
        // internal_times/internal_states_flat which are not kept on Trajectory).
        let accel_diagnostics = collect_requested_accel_diagnostics(
            prepared.diagnostics,
            &result,
            prepared.dynamics.model.as_ref(),
        );
        let (trajectory, event) = build_trajectory_owned(
            result,
            prepared.dynamics.model.as_ref(),
            prepared.epoch_et,
            prepared.origin,
        )?;
        let provider_cache_stats = prepared.dynamics.environment.cache_stats();
        let egm_cache_stats = egm_cache_snapshot().stats;
        Ok(PropagationResponse {
            trajectory,
            event,
            maneuver_report: None,
            accel_diagnostics,
            resolved_maneuver_epochs: Vec::new(),
            provider_cache_stats,
            egm_cache_stats,
        })
    }

    fn run_with_maneuvers(prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        let steps_per_segment = prepared.t_eval.len().max(2);
        let PreparedPropagation {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            dynamics,
            diagnostics,
            _maneuver_plan: _,
            prepared_maneuvers,
            event_context,
            epoch_et,
            origin,
        } = prepared;
        let t_start = t_eval[0];
        let t_end = t_eval[t_eval.len() - 1];
        let execution = Self::execute_prepared_maneuvers(
            dynamics.model.as_ref(),
            &prepared_maneuvers,
            &y0,
            [t_start, t_end],
            integrator,
            steps_per_segment,
            event,
            event_options,
            &event_context,
        )?;
        let maneuver_report =
            build_maneuver_report(&prepared_maneuvers, &execution.command_outcomes);
        let resolved_maneuver_epochs = derive_resolved_maneuver_epochs(&maneuver_report);
        let result = execution.trajectory.to_integration_result();
        // Collect diagnostics before consuming the integration result.
        let accel_diagnostics =
            collect_requested_accel_diagnostics(diagnostics, &result, dynamics.model.as_ref());
        let (mut trajectory, event) =
            build_trajectory_owned(result, dynamics.model.as_ref(), epoch_et, origin)?;
        if should_resample_maneuver_output_to_grid(&trajectory, &t_eval) {
            trajectory = trajectory.sample_at(&t_eval)?;
        }
        let provider_cache_stats = dynamics.environment.cache_stats();
        let egm_cache_stats = egm_cache_snapshot().stats;
        Ok(PropagationResponse {
            trajectory,
            event,
            maneuver_report: Some(maneuver_report),
            accel_diagnostics,
            resolved_maneuver_epochs,
            provider_cache_stats,
            egm_cache_stats,
        })
    }
}

struct PreparedRequestParts {
    y0: Vec<f64>,
    state_layout: StateLayout,
    t_eval: Vec<f64>,
    integrator: crate::integrators::IntegratorConfig,
    event: Option<crate::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    maneuver_plan: ManeuverPlan,
    spacecraft: Option<crate::spacecraft::Spacecraft>,
    reference_mass_kg: Option<f64>,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
}

pub(crate) fn resolve_scenario(
    scenario: &crate::scenario::ScenarioSpec,
    t_eval: &[f64],
    ctx: Context<'_>,
) -> LeibnizResult<(ResolvedEnvironment, ModelSpec)> {
    let environment = ctx.resolve_environment(scenario, t_eval)?;
    let model_spec = environment.dynamics().to_model_spec()?;
    Ok((environment, model_spec))
}

pub struct PreparedPropagation {
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: crate::integrators::IntegratorConfig,
    event: Option<crate::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    dynamics: PreparedDynamics,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    _maneuver_plan: ManeuverPlan,
    prepared_maneuvers: PreparedManeuverPlan,
    event_context: EventContext,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
}

impl PreparedPropagation {
    fn from_request(validated: Validated<PropagationRequest>) -> LeibnizResult<Self> {
        Self::from_request_inner(validated, None)
    }

    fn from_request_with_context(
        validated: Validated<PropagationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        Self::from_request_inner(validated, Some(ctx))
    }

    fn from_request_inner(
        validated: Validated<PropagationRequest>,
        ctx: Option<Context<'_>>,
    ) -> LeibnizResult<Self> {
        let request = validated.into_inner();

        if matches!(request.model, super::request::PropagationModel::Scenario) {
            let ctx = ctx.ok_or_else(|| {
                crate::errors::LeibnizError::runtime(
                    "scenario-backed propagation requires Context-backed preparation",
                )
            })?;
            let scenario = request.scenario_spec().cloned().ok_or_else(|| {
                crate::errors::LeibnizError::validation(
                    "scenario-backed propagation requires a stored scenario",
                )
            })?;
            match &scenario.dynamics {
                crate::scenario::DynamicsSpec::Custom {
                    equations,
                    constants,
                } => {
                    let model_spec = ModelSpec::Custom {
                        equations: equations.clone(),
                        constants: constants.clone(),
                    };
                    return Self::from_resolved(
                        request,
                        ResolvedEnvironment::unresolved(),
                        model_spec,
                    );
                }
                crate::scenario::DynamicsSpec::Hamiltonian { .. } => {
                    let model_spec = scenario.to_model_spec()?;
                    return Self::from_resolved(
                        request,
                        ResolvedEnvironment::unresolved(),
                        model_spec,
                    );
                }
                crate::scenario::DynamicsSpec::TwoBody { .. }
                | crate::scenario::DynamicsSpec::Cr3bp { .. }
                | crate::scenario::DynamicsSpec::NBody => {
                    let inputs = request.execution_inputs()?;
                    let (environment, model_spec) =
                        resolve_scenario(scenario.as_ref(), &inputs.t_eval, ctx)?;
                    return Self::from_resolved(request, environment, model_spec);
                }
            }
        }

        let origin = PreparedFrameOrigin::resolve(&request)?;
        let (model, parts) = Self::split_request(request, origin)?;
        match model {
            super::request::PropagationModel::Custom(model) => {
                let prepared_maneuvers =
                    Self::prepare_custom_model_maneuver_plan(&parts.maneuver_plan)?;
                Ok(Self::assemble(
                    parts,
                    PreparedDynamics {
                        model,
                        environment: ResolvedEnvironment::unresolved(),
                    },
                    prepared_maneuvers,
                    EventContext::default(),
                ))
            }
            _ => unreachable!("non-custom models should return earlier"),
        }
    }

    pub(crate) fn from_resolved(
        request: PropagationRequest,
        environment: ResolvedEnvironment,
        model_spec: ModelSpec,
    ) -> LeibnizResult<Self> {
        let validated = Validatable::validate(request)?;
        let request = validated.into_inner();
        let origin = PreparedFrameOrigin::resolve(&request)?;
        let scenario = request.scenario_spec().cloned();
        let perturbations = if matches!(request.model, super::request::PropagationModel::Scenario) {
            request
                .spacecraft
                .as_ref()
                .map(|spacecraft| environment.perturbation_configs(spacecraft))
                .unwrap_or_default()
        } else {
            Vec::new()
        };
        let (model, parts) = Self::split_request(request, origin)?;
        Self::prepare_resolved_parts(
            &model,
            scenario.as_ref(),
            parts,
            environment,
            model_spec,
            perturbations,
        )
    }

    fn split_request(
        request: PropagationRequest,
        origin: PreparedFrameOrigin,
    ) -> LeibnizResult<(super::request::PropagationModel, PreparedRequestParts)> {
        let inputs = request.execution_inputs()?;
        let event = request.build_event_fn()?;
        let epoch_et = request.scenario_epoch_et();
        let reference_mass_kg = request
            .initial_state
            .as_ref()
            .and_then(|state| state.mass_kg)
            .or_else(|| {
                request
                    .spacecraft
                    .as_ref()
                    .map(|spacecraft| spacecraft.physical.mass_kg)
            });
        let has_finite_burn = request
            .maneuver_plan
            .commands()
            .iter()
            .any(ManeuverCommand::is_finite);
        let mut y0 = inputs.y0;
        if has_finite_burn && y0.len() == 6 {
            let mass_kg = reference_mass_kg.ok_or_else(|| {
                crate::errors::LeibnizError::validation(
                    "finite burn propagation requires spacecraft mass information",
                )
            })?;
            y0.push(mass_kg);
        }
        let state_layout = if has_finite_burn {
            StateLayout::TranslationalMass7
        } else {
            request
                .initial_state
                .as_ref()
                .map(|state| state.state_layout)
                .unwrap_or_else(|| Self::infer_state_layout(&y0))
        };
        let super::request::PropagationRequest {
            model,
            spacecraft,
            initial_state: _,
            scenario: _,
            options: _,
            raw_state: _,
            custom_execution: _,
            maneuver_plan,
            ..
        } = request;
        Ok((
            model,
            PreparedRequestParts {
                y0,
                state_layout,
                t_eval: inputs.t_eval,
                integrator: inputs.integrator,
                event,
                event_options: inputs.event_options,
                diagnostics: inputs.diagnostics,
                maneuver_plan,
                spacecraft,
                reference_mass_kg,
                epoch_et,
                origin,
            },
        ))
    }

    fn prepare_resolved_parts(
        request_model: &super::request::PropagationModel,
        scenario: Option<&Validated<crate::scenario::ScenarioSpec>>,
        parts: PreparedRequestParts,
        environment: ResolvedEnvironment,
        model_spec: ModelSpec,
        perturbations: Vec<PerturbationConfig>,
    ) -> LeibnizResult<Self> {
        let event_context = Self::build_event_context(request_model, scenario, &environment);
        let validated_dynamics = Validatable::validate(DynamicsRequest::new(
            model_spec.clone(),
            environment.clone(),
            perturbations.clone(),
            Vec::new(),
            parts.state_layout,
        ))?;
        let prepared = DynamicsBuilder::prepare(validated_dynamics)?;
        let prepared_maneuvers = Self::prepare_maneuver_plan(
            &parts.maneuver_plan,
            parts.spacecraft.as_ref(),
            parts.reference_mass_kg,
            &environment,
            &model_spec,
            &perturbations,
            parts.state_layout,
        )?;
        Ok(Self::assemble(
            parts,
            prepared,
            prepared_maneuvers,
            event_context,
        ))
    }

    fn resolve_finite_burn_throttles(
        command_index: usize,
        finite_burn: &crate::maneuvers::types::FiniteBurnSpec,
        propulsion: &crate::spacecraft::PropulsionSystem,
    ) -> LeibnizResult<Vec<f64>> {
        let mut throttles = vec![0.0; propulsion.thrusters.len()];
        for (thruster_name, throttle) in &finite_burn.thruster_throttles {
            let thruster_index = propulsion
                .thrusters
                .iter()
                .position(|thruster| thruster.name == *thruster_name)
                .ok_or_else(|| {
                    crate::errors::LeibnizError::validation(format!(
                        "maneuver command {command_index} references unknown thruster '{thruster_name}'"
                    ))
                })?;
            if throttles[thruster_index] != 0.0 {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "maneuver command {command_index} repeats thruster '{thruster_name}'"
                )));
            }
            throttles[thruster_index] = *throttle;
        }
        Ok(throttles)
    }

    fn prepare_maneuver_plan(
        maneuver_plan: &ManeuverPlan,
        spacecraft: Option<&crate::spacecraft::Spacecraft>,
        reference_mass_kg: Option<f64>,
        environment: &ResolvedEnvironment,
        model_spec: &ModelSpec,
        perturbations: &[PerturbationConfig],
        state_layout: StateLayout,
    ) -> LeibnizResult<PreparedManeuverPlan> {
        let mut commands = Vec::with_capacity(maneuver_plan.len());
        for (command_index, command) in maneuver_plan.commands().iter().enumerate() {
            match command {
                ManeuverCommand::Impulsive(burn) => {
                    commands.push(PreparedManeuverCommand::Impulsive(
                        PreparedImpulsiveCommand {
                            command_index,
                            burn: burn.clone(),
                        },
                    ));
                }
                ManeuverCommand::Finite(finite_burn) => {
                    let spacecraft = spacecraft.ok_or_else(|| {
                        crate::errors::LeibnizError::validation(
                            "finite burn propagation requires a spacecraft specification",
                        )
                    })?;
                    let propulsion = spacecraft.propulsion.clone().ok_or_else(|| {
                        crate::errors::LeibnizError::validation(
                            "finite burn propagation requires spacecraft propulsion",
                        )
                    })?;
                    let reference_mass_kg = reference_mass_kg.ok_or_else(|| {
                        crate::errors::LeibnizError::validation(
                            "finite burn propagation requires spacecraft mass information",
                        )
                    })?;
                    let throttles = Self::resolve_finite_burn_throttles(
                        command_index,
                        finite_burn,
                        &propulsion,
                    )?;
                    let force =
                        ManeuverForceSpec::Thrust(crate::dynamics::request::ThrustForceConfig {
                            propulsion,
                            throttles,
                            guidance: finite_burn.guidance.clone(),
                            reference_mass_kg,
                        });
                    let dry_mass_kg = match &force {
                        ManeuverForceSpec::Thrust(config) => {
                            config.reference_mass_kg - config.propulsion.total_fuel_mass()
                        }
                    };
                    let validated = Validatable::validate(DynamicsRequest::new(
                        model_spec.clone(),
                        environment.clone(),
                        perturbations.to_vec(),
                        vec![force],
                        state_layout,
                    ))?;
                    let dynamics = DynamicsBuilder::prepare(validated)?;
                    commands.push(PreparedManeuverCommand::Finite(PreparedFiniteCommand {
                        command_index,
                        trigger: finite_burn.trigger.clone(),
                        duration: finite_burn.duration.clone(),
                        dynamics,
                        dry_mass_kg,
                    }));
                }
            }
        }
        Ok(PreparedManeuverPlan::new(commands))
    }

    fn prepare_custom_model_maneuver_plan(
        maneuver_plan: &ManeuverPlan,
    ) -> LeibnizResult<PreparedManeuverPlan> {
        let mut commands = Vec::with_capacity(maneuver_plan.len());
        for (command_index, command) in maneuver_plan.commands().iter().enumerate() {
            match command {
                ManeuverCommand::Impulsive(burn) => {
                    commands.push(PreparedManeuverCommand::Impulsive(
                        PreparedImpulsiveCommand {
                            command_index,
                            burn: burn.clone(),
                        },
                    ));
                }
                ManeuverCommand::Finite(_) => {
                    return Err(crate::errors::LeibnizError::validation(format!(
                        "custom-model maneuver propagation does not support finite maneuver command {command_index} without scenario-backed preparation"
                    )));
                }
            }
        }
        Ok(PreparedManeuverPlan::new(commands))
    }

    fn build_event_context(
        request_model: &super::request::PropagationModel,
        _scenario: Option<&Validated<crate::scenario::ScenarioSpec>>,
        environment: &ResolvedEnvironment,
    ) -> EventContext {
        if !matches!(request_model, super::request::PropagationModel::Scenario) {
            return EventContext::default();
        }
        let mut event_context = match environment.dynamics() {
            crate::dynamics::providers::ResolvedDynamicsData::TwoBody { mu } => EventContext {
                mu: *mu,
                ..Default::default()
            },
            crate::dynamics::providers::ResolvedDynamicsData::Cr3bp { mass_ratio, .. } => {
                EventContext {
                    mu: *mass_ratio,
                    ..Default::default()
                }
            }
            crate::dynamics::providers::ResolvedDynamicsData::NBody(nbody) => {
                return EventContext {
                    mu: nbody.central_mu,
                    fallback_origin_state: [0.0; 6],
                    central_body_index: nbody.central_body_index,
                    body_positions: Some(
                        crate::maneuvers::event_conditions::BodyPositionProvider::from_samples(
                            nbody.sample_times_rel.clone(),
                            nbody.all_positions_flat.clone(),
                            nbody.all_n_bodies,
                        ),
                    ),
                    body_radii: Some(nbody.body_radii.clone()),
                    soi_radii: Some(nbody.soi_radii.clone()),
                    body_names: Some(nbody.body_ids.clone()),
                };
            }
            crate::dynamics::providers::ResolvedDynamicsData::None => EventContext::default(),
        };

        let mut body_names = Vec::with_capacity(environment.body_order().len());
        let mut body_radii = Vec::with_capacity(environment.body_order().len());
        let mut soi_radii = Vec::with_capacity(environment.body_order().len());
        let mut providers = Vec::with_capacity(environment.body_order().len());

        for body_id in environment.body_order() {
            let Some(provider) = environment.body_provider(body_id).cloned() else {
                return event_context;
            };
            let Some(body) = environment.resolved_body(body_id) else {
                return event_context;
            };
            providers.push(provider);
            body_names.push(body_id.as_str().to_string());
            body_radii.push(body.radius_km);
            soi_radii.push(environment.soi_radius_km(body_id).unwrap_or(0.0));
        }

        event_context.central_body_index = environment.central_body_id().and_then(|central_body| {
            environment
                .body_order()
                .iter()
                .position(|body| body == central_body)
        });
        event_context.body_positions = Some(
            crate::maneuvers::event_conditions::BodyPositionProvider::from_providers(providers),
        );
        event_context.body_names = Some(body_names);
        event_context.body_radii = Some(body_radii);
        event_context.soi_radii = Some(soi_radii);
        event_context
    }

    fn infer_state_layout(y0: &[f64]) -> StateLayout {
        match y0.len() {
            6 => StateLayout::Translational6,
            7 => StateLayout::TranslationalMass7,
            42 => StateLayout::Variational42,
            _ => StateLayout::Arbitrary,
        }
    }

    fn assemble(
        parts: PreparedRequestParts,
        dynamics: PreparedDynamics,
        prepared_maneuvers: PreparedManeuverPlan,
        event_context: EventContext,
    ) -> Self {
        let PreparedRequestParts {
            y0,
            state_layout: _,
            t_eval,
            integrator,
            event,
            event_options,
            diagnostics,
            maneuver_plan,
            spacecraft: _,
            reference_mass_kg: _,
            epoch_et,
            origin,
        } = parts;
        Self {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            dynamics,
            diagnostics,
            _maneuver_plan: maneuver_plan,
            prepared_maneuvers,
            event_context,
            epoch_et,
            origin,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, sync::Arc};

    use super::{
        ManeuverOutcomeStatus, PropagationService, should_resample_maneuver_output_to_grid,
    };
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        dynamics::{HamiltonianModel, PerturbationTransform, context::UnitSystem},
        errors::{LeibnizError, LeibnizResult},
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::{
            BurnFrame, BurnTrigger, EventCondition, EventTrigger, FiniteBurnDuration,
            FiniteBurnSpec, FixedGuidance, ManeuverCommand,
            types::{ImpulsiveBurnSpec, ManeuverPlan},
        },
        polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        propagation::{
            diagnostics::DiagnosticsOptions,
            events::EventOptions,
            options::PropagationOptions,
            request::{NativeEventConfig, PropagationRequest},
        },
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{
            FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft, SpacecraftState,
            ThrusterSpec, TimeTag,
        },
        spice::SpiceBackend,
        state_layout::StateLayout,
        trajectory::{Frame, Trajectory, TrajectoryMetadata},
        units::GravParam,
    };

    fn harmonic_oscillator_model() -> HamiltonianModel {
        HamiltonianModel::from_polynomial_system(harmonic_oscillator_system())
    }

    fn harmonic_oscillator_system() -> PolynomialSystem {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        PolynomialSystem::from_poly(&h, &tables, 1e-12).expect("model should build")
    }

    fn integrator_config() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 4,
            rtol: 1e-10,
            atol: 1e-10,
            max_step: 0.1,
            min_step: 1e-12,
            max_steps: 1000,
        }
    }

    fn final_q0_p0(response: &super::PropagationResponse) -> (f64, f64) {
        let sf = response.trajectory.states_flat();
        let tail = &sf[sf.len() - 6..];
        (tail[0], tail[3])
    }

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn propagation_options(t_eval: Vec<f64>) -> PropagationOptions {
        PropagationOptions::new(
            t_eval,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1.0e-12,
                atol: 1.0e-12,
                max_step: 120.0,
                min_step: 1.0e-12,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("propagation options should build")
    }

    fn translational_spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 12.0, 2.2, 1.3)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn propulsive_spacecraft() -> Spacecraft {
        translational_spacecraft().with_propulsion(PropulsionSystem {
            tanks: vec![FuelTank {
                name: "main".into(),
                fuel_mass_kg: 10.0,
            }],
            thrusters: vec![ThrusterSpec {
                name: "main".into(),
                position_b: [0.0, 0.0, 0.0],
                direction_b: [1.0, 0.0, 0.0],
                max_thrust_n: 2000.0,
                isp_s: 200.0,
            }],
            thruster_tank_map: vec![0],
        })
    }

    fn inertial_translational_state() -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("translational state should build")
    }

    fn finite_burn_plan(thruster_name: &str, duration: FiniteBurnDuration) -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![(thruster_name.to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration,
            frame: BurnFrame::Inertial,
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
        })])
        .expect("finite burn plan should build")
        .into_inner()
    }

    #[test]
    fn finite_burn_prepare_keeps_prepared_dynamics_per_command() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0, 20.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(20.0)),
        )
        .expect("scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("finite-burn request should prepare");

        assert_eq!(prepared.prepared_maneuvers.commands().len(), 1);
        let crate::maneuvers::PreparedManeuverCommand::Finite(finite) =
            &prepared.prepared_maneuvers.commands()[0]
        else {
            panic!("prepared maneuver should be finite");
        };
        assert_eq!(finite.dynamics.model.dim(), 7);
        assert_eq!(
            finite.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert!(matches!(
            finite.dynamics.model.context().perturbation_transform,
            PerturbationTransform::Identity
        ));
    }

    #[test]
    fn runs_custom_hamiltonian_model_through_propagation_service() {
        let request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(harmonic_oscillator_model()),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![0.0, 0.1],
            integrator_config(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("request should build");

        let prepared = PropagationService::prepare(request).expect("request should prepare");
        let response = PropagationService::run(prepared)
            .expect("custom Hamiltonian propagation should succeed");
        let (q0, p0) = final_q0_p0(&response);

        assert!((q0 - 0.9950041652780258).abs() < 1e-6);
        assert!((p0 + 0.09983341664682815).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
        assert!(response.trajectory.metadata().epoch_et.is_none());
    }

    #[test]
    fn scenario_hamiltonian_path_matches_custom_path() {
        let system = harmonic_oscillator_system();
        let custom_request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(HamiltonianModel::from_polynomial_system(system.clone())),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![0.0, 0.1],
            integrator_config(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("custom request should build");
        let custom_prepared =
            PropagationService::prepare(custom_request).expect("custom request should prepare");
        let custom_response = PropagationService::run(custom_prepared)
            .expect("custom Hamiltonian propagation should succeed");

        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario-backed Hamiltonian dynamics should validate");
        let state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("CANONICAL"),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        .expect("canonical six-state should build");
        let spec_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("hamiltonian propagation options should build"),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed Hamiltonian request should build");
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spec_prepared = PropagationService::prepare_with_context(spec_request, ctx)
            .expect("scenario request should prepare");
        let spec_response = PropagationService::run(spec_prepared)
            .expect("scenario Hamiltonian propagation should succeed");

        let (custom_q0, custom_p0) = final_q0_p0(&custom_response);
        let (spec_q0, spec_p0) = final_q0_p0(&spec_response);
        assert!((custom_q0 - spec_q0).abs() < 1e-12);
        assert!((custom_p0 - spec_p0).abs() < 1e-12);

        // Both trajectories should have matching data
        assert_eq!(
            custom_response.trajectory.n_points(),
            spec_response.trajectory.n_points()
        );
        assert_eq!(
            custom_response.trajectory.dim(),
            spec_response.trajectory.dim()
        );
    }

    #[test]
    fn custom_model_prepare_lowers_impulsive_commands_into_prepared_plan() {
        let request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(crate::dynamics::two_body::TwoBody::new(398600.4418)),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            vec![0.0, 60.0, 120.0],
            integrator_config(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("custom request should build")
        .with_plan(ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(
            60.0,
            [0.0, 0.05, 0.0],
        )]));

        let prepared =
            PropagationService::prepare(request).expect("custom maneuver request should prepare");

        assert_eq!(prepared.prepared_maneuvers.commands().len(), 1);
        assert!(
            prepared.prepared_maneuvers.commands()[0]
                .as_impulsive()
                .is_some(),
            "custom-model prepare should lower impulsive commands into PreparedManeuverPlan"
        );
    }

    #[test]
    fn custom_model_maneuver_helper_executes_prepared_impulses() {
        let traj = PropagationService::propagate_maneuver_plan_with_custom_model(
            Box::new(crate::dynamics::two_body::TwoBody::new(398600.4418)),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(60.0, [0.0, 0.05, 0.0])]),
            [0.0, 120.0],
            integrator_config(),
            8,
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("custom-model maneuver helper should run through the canonical service");

        assert_eq!(traj.burns.len(), 1);
        assert_eq!(traj.burn_epochs, vec![60.0]);
    }

    #[test]
    fn scenario_backed_custom_dynamics_runs_through_canonical_entrypoint() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let request = PropagationRequest::from_custom_scenario_with_raw_state(
            ScenarioSpec::new(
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
            .expect("custom scenario should build"),
            spacecraft,
            vec![1.0, 0.0, 0.0, 1.0],
            propagation_options(vec![0.0, 0.1]),
            ManeuverPlan::default(),
        )
        .expect("custom scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("custom scenario propagation should succeed");
        let states = response.trajectory.states_flat();
        let tail = &states[states.len() - 4..];

        assert!((tail[0] - 0.9950041652780258).abs() < 1e-6);
        assert!((tail[1] - 0.09983341664682815).abs() < 1e-6);
        assert!((tail[2] + 0.09983341664682815).abs() < 1e-6);
        assert!((tail[3] - 0.9950041652780258).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 4);
        assert_eq!(response.trajectory.n_points(), 2);
    }

    #[test]
    fn scenario_backed_cr3bp_runs_through_canonical_entrypoint() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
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
            .expect("cr3bp scenario should build"),
            spacecraft,
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("cr3bp propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
        assert!(matches!(
            response.trajectory.frame().origin,
            crate::trajectory::FrameOrigin::SystemBarycenter { .. }
        ));
    }

    #[test]
    fn scenario_backed_cr3bp_resolves_system_barycenter_body_names() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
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
            .expect("cr3bp scenario should build"),
            spacecraft,
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("cr3bp propagation should succeed");

        assert_eq!(
            response.trajectory.frame().origin,
            crate::trajectory::FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            }
        );
    }

    #[test]
    fn cr3bp_scenario_resolution_uses_environment_model_spec() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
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
        .expect("cr3bp scenario should build");

        let (environment, model_spec) = super::resolve_scenario(&scenario, &[0.0, 0.25, 0.5], ctx)
            .expect("scenario should resolve");

        assert!(matches!(
            environment.dynamics(),
            crate::dynamics::providers::ResolvedDynamicsData::Cr3bp { .. }
        ));
        let earth_moon =
            crate::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        match model_spec {
            crate::dynamics::ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - earth_moon.mu).abs() < 1.0e-12);
                let scaling = scaling.expect("named-system cr3bp should preserve scaling");
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            _ => panic!("expected cr3bp model spec"),
        }
    }

    #[test]
    fn scenario_backed_cr3bp_with_perturbations_prepares_with_named_system_scaling() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = BodyId::new("earth").expect("body id should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Some("earth_moon".into()),
                primary: None,
                secondary: None,
                mu: None,
            },
            "EM_ROT",
            Some(0.0),
            Some(earth.clone()),
            vec![
                earth.clone(),
                BodyId::new("moon").expect("body id should build"),
            ],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth,
                degree: 2,
                overrides: None,
            })],
        )
        .expect("cr3bp scenario should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("cr3bp perturbation preparation should succeed");
        let earth_moon =
            crate::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        match prepared.dynamics.model.context().perturbation_transform {
            PerturbationTransform::Cr3bpSynodicToInertial { scaling } => {
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            other => panic!("expected CR3BP perturbation transform, got {other:?}"),
        }
    }

    #[test]
    fn pre_resolved_scenario_request_prepares_successfully() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("scenario-backed request should prepare");
        let response =
            PropagationService::run(prepared).expect("pre-resolved propagation should succeed");

        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
    }

    #[test]
    fn propagated_trajectory_state_at_round_trips_interpolated_flat_state() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0, 120.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("two-body propagation should succeed");
        let interpolated = response
            .trajectory
            .sample_at(&[30.0])
            .expect("midpoint interpolation should succeed");
        let materialized = response
            .trajectory
            .state_at(30.0)
            .expect("typed midpoint query should succeed");

        assert_eq!(
            materialized.state_layout,
            crate::state_layout::StateLayout::Translational6
        );
        assert_eq!(materialized.to_state_vector(), interpolated.states_flat());
    }

    #[test]
    fn scenario_backed_request_uses_current_scenario_for_metadata() {
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");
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
        let mut request = request;
        request.scenario = Some(updated_scenario);
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("updated scenario request should prepare");
        let response =
            PropagationService::run(prepared).expect("updated scenario propagation should succeed");

        assert_eq!(response.trajectory.metadata().epoch_et, Some(123.0));
        assert_eq!(
            response.trajectory.frame().origin,
            crate::trajectory::FrameOrigin::CentralBody("moon".into())
        );
    }

    #[test]
    fn prepare_rejects_scenario_backed_requests_without_context() {
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");

        let err = match PropagationService::prepare(request) {
            Ok(_) => panic!("scenario-backed prepare should require explicit Context"),
            Err(err) => err,
        };

        assert!(err.to_string().contains("Context-backed preparation"));
    }

    #[test]
    fn maneuver_propagation_resamples_to_requested_output_grid() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0]),
            ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("maneuver propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 4);
        assert_eq!(response.trajectory.times(), [0.0, 120.0, 240.0, 360.0]);
        assert_eq!(response.resolved_maneuver_epochs, vec![180.0]);
    }

    #[test]
    fn impulsive_runs_use_prepared_maneuvers_after_prepare() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0]),
            ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let mut prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("impulsive maneuver request should prepare");
        assert_eq!(prepared.prepared_maneuvers.commands().len(), 1);

        prepared._maneuver_plan = ManeuverPlan::default();

        let response = PropagationService::run(prepared)
            .expect("prepared impulsive maneuver propagation should still succeed");

        assert_eq!(response.resolved_maneuver_epochs, vec![180.0]);
    }

    #[test]
    fn maneuver_report_preserves_command_identity_for_matching_event_triggered_impulses() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.5 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 2,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Executed);
        let first_epoch = report.outcomes[0]
            .executed_epoch_et
            .expect("first event command should execute");
        let second_epoch = report.outcomes[1]
            .executed_epoch_et
            .expect("second event command should execute");
        assert!(
            second_epoch > first_epoch + 0.5 * period,
            "matching event-triggered commands must keep distinct execution epochs"
        );
        assert_eq!(
            response.resolved_maneuver_epochs,
            vec![first_epoch, second_epoch]
        );
        assert!((report.total_delta_v_mps - 100.0).abs() < 1.0e-9);
    }

    #[test]
    fn maneuver_report_distinguishes_unresolved_and_skipped_commands() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.0 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(
                    Some("plane_crossing"),
                    1,
                    1000.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec {
                    trigger: BurnTrigger::Event(EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: Some([0.0, 10.0]),
                        offset: 0.0,
                    }),
                    delta_v: [0.0, 0.05, 0.0],
                    frame: Default::default(),
                }),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Unresolved);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Skipped);
        assert_eq!(report.unresolved_command_count, 1);
        assert!(
            response
                .resolved_maneuver_epochs
                .iter()
                .all(|epoch| epoch.is_nan())
        );
    }

    #[test]
    fn maneuvered_runs_preserve_step_counts_on_trajectory_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0]),
            ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        assert!(
            response.trajectory.metadata().accepted_steps > 0,
            "maneuvered propagation must preserve accepted step counts on the canonical response path"
        );
    }

    #[test]
    fn maneuver_output_is_resampled_when_time_grid_differs_at_same_length() {
        let trajectory = Trajectory::new(
            vec![0.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0],
            3,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 1,
                rejected_steps: 0,
            },
            None,
        )
        .expect("synthetic trajectory should build");

        assert!(should_resample_maneuver_output_to_grid(
            &trajectory,
            &[0.0, 2.0]
        ));
    }

    #[test]
    fn mixed_maneuver_plans_run_through_prepared_propagation() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let mixed_plan = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(FiniteBurnSpec {
                thruster_throttles: vec![("main".to_string(), 1.0)],
                trigger: BurnTrigger::Epoch(0.0),
                duration: FiniteBurnDuration::FixedSeconds(30.0),
                frame: BurnFrame::Inertial,
                guidance: Arc::new(FixedGuidance {
                    direction: [0.0, 1.0, 0.0],
                    throttle: 1.0,
                }),
            }),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.05, 0.0])),
        ])
        .expect("mixed maneuver plan should build")
        .into_inner();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 30.0, 60.0, 90.0]),
            mixed_plan,
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("mixed maneuver propagation should succeed");

        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(response.resolved_maneuver_epochs, vec![60.0]);
    }

    #[test]
    fn finite_burn_plan_augments_state_and_surfaces_thrust_derivatives() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0, 20.0, 30.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(30.0)),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");

        assert_eq!(response.trajectory.dim(), 7);
        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        let derivatives = response
            .trajectory
            .derivatives_flat()
            .expect("finite burn trajectory should carry derivatives");
        assert!(
            derivatives[4] > 0.003,
            "expected positive thrust acceleration in vy derivative, got {}",
            derivatives[4]
        );
    }

    #[test]
    fn finite_burn_plan_depletes_mass_during_propagation() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 30.0, 60.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(60.0)),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let final_state = response
            .trajectory
            .final_state()
            .expect("final finite-burn state should materialize");

        assert_eq!(final_state.state_layout, StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg.expect("mass state should be present") < 500.0,
            "finite burn should consume propellant, got {:?}",
            final_state.mass_kg
        );
    }

    #[test]
    fn finite_burn_with_unknown_thruster_name_is_rejected() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0]),
            finite_burn_plan("missing", FiniteBurnDuration::FixedSeconds(10.0)),
        )
        .expect("scenario request should build");

        let err = match PropagationService::propagate(request, ctx) {
            Ok(_) => panic!("unknown finite-burn thruster should fail"),
            Err(err) => err.to_string(),
        };

        assert!(
            err.contains("thruster") && err.contains("missing"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn until_depletion_finite_burn_stops_consuming_propellant_when_tank_runs_dry() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 200.0, 400.0]),
            finite_burn_plan("main", FiniteBurnDuration::UntilDepletion),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let final_state = response
            .trajectory
            .final_state()
            .expect("final finite-burn state should materialize");

        assert_eq!(final_state.state_layout, StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg.expect("mass state should be present") <= 490.0 + 1.0e-6,
            "until-depletion burn should stop at dry mass, got {:?}",
            final_state.mass_kg
        );
    }

    #[test]
    fn scenario_backed_nbody_prepare_exposes_prepared_model_and_environment() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");

        assert_eq!(prepared.dynamics.model.dim(), 6);
        assert!(prepared.dynamics.environment.nbody_ephemeris().is_some());
        assert_eq!(prepared.y0.len(), 6);
    }

    #[test]
    fn propagate_from_resolved_runs_the_same_prepare_run_contract() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");
        let inputs = request.execution_inputs().expect("inputs should derive");
        let (environment, model_spec) = super::resolve_scenario(
            request
                .scenario_spec()
                .expect("scenario should be stored")
                .as_ref(),
            &inputs.t_eval,
            ctx,
        )
        .expect("scenario should resolve");

        let response =
            PropagationService::propagate_from_resolved(request, environment, model_spec)
                .expect("pre-resolved propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
    }

    #[test]
    fn scenario_backed_nbody_prepare_populates_event_context_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let nbody = prepared
            .dynamics
            .environment
            .nbody_ephemeris()
            .expect("n-body environment should be present");
        let expected_body_radii = vec![
            bodies.get("earth").expect("earth should exist").radius_km,
            bodies.get("moon").expect("moon should exist").radius_km,
            bodies.get("sun").expect("sun should exist").radius_km,
        ];
        let expected_soi_radii = vec![
            bodies.soi_km("earth"),
            bodies.soi_km("moon"),
            bodies.soi_km("sun"),
        ];

        assert_eq!(prepared.event_context.mu, nbody.central_mu);
        assert_eq!(
            prepared.event_context.central_body_index,
            nbody.central_body_index
        );
        assert_eq!(
            prepared.event_context.body_names.as_ref(),
            Some(&vec!["earth".into(), "moon".into(), "sun".into()])
        );
        assert_eq!(
            prepared
                .event_context
                .body_positions
                .as_ref()
                .map(|provider| provider.n_bodies),
            Some(nbody.all_n_bodies)
        );
        assert_eq!(nbody.body_radii, expected_body_radii);
        assert_eq!(nbody.soi_radii, expected_soi_radii);
        assert_eq!(
            prepared.event_context.body_radii.as_ref(),
            Some(&nbody.body_radii)
        );
        assert_eq!(
            prepared.event_context.soi_radii.as_ref(),
            Some(&nbody.soi_radii)
        );
    }

    #[test]
    fn scenario_backed_nbody_prepare_supports_symbolic_named_body_soi_and_frame_origin_runtime() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let event_ctx = &prepared.event_context;
        let provider = event_ctx
            .body_positions
            .as_ref()
            .expect("prepared event runtime should expose body positions");
        let moon_index = event_ctx
            .body_names
            .as_ref()
            .expect("prepared event runtime should expose body names")
            .iter()
            .position(|name| name == "moon")
            .expect("moon should be present in prepared event runtime");
        let moon_position = provider.position_at(moon_index, 0.0);
        let moon_soi = event_ctx
            .soi_radii
            .as_ref()
            .expect("prepared event runtime should expose SOI radii")[moon_index];

        let mut closest = crate::maneuvers::event_conditions::build_event_fn(
            &crate::maneuvers::types::EventCondition::ClosestApproach {
                body: crate::maneuvers::types::EventBodyRef::name("moon"),
            },
            event_ctx,
        )
        .expect("named-body closest-approach trigger should build from prepared runtime");
        let closest_value = (closest.func)(
            0.0,
            &[
                moon_position[0] + moon_soi + 25.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("named-body closest-approach trigger should evaluate");
        assert!(closest_value.is_finite());

        let mut soi_entry = crate::maneuvers::event_conditions::build_event_fn(
            &crate::maneuvers::types::EventCondition::SoiEntry {
                body: crate::maneuvers::types::EventBodyRef::name("moon"),
            },
            event_ctx,
        )
        .expect("symbolic SOI-entry trigger should build from prepared runtime");
        let outside_value = (soi_entry.func)(
            0.0,
            &[
                moon_position[0] + moon_soi + 10.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("SOI-entry trigger should evaluate outside the SOI");
        let inside_value = (soi_entry.func)(
            0.0,
            &[
                moon_position[0] + moon_soi - 10.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("SOI-entry trigger should evaluate inside the SOI");
        assert!(outside_value > 0.0);
        assert!(inside_value < 0.0);

        let mut soi_exit = crate::maneuvers::event_conditions::build_event_fn(
            &crate::maneuvers::types::EventCondition::SoiExit {
                body: crate::maneuvers::types::EventBodyRef::name("moon"),
            },
            event_ctx,
        )
        .expect("symbolic SOI-exit trigger should build from prepared runtime");
        let soi_exit_value = (soi_exit.func)(
            0.0,
            &[
                moon_position[0] + moon_soi + 5.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("SOI-exit trigger should evaluate");
        assert!(soi_exit_value.is_finite());

        let moon_origin =
            crate::maneuvers::event_conditions::origin_for_named_body(event_ctx, "moon", 0.0)
                .expect("named-body frame origin should resolve from prepared runtime");
        assert_eq!(moon_origin[0], moon_position[0]);
        assert_eq!(moon_origin[1], moon_position[1]);
        assert_eq!(moon_origin[2], moon_position[2]);
    }

    #[test]
    fn scenario_backed_nbody_prepare_supports_symbolic_eclipse_runtime() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let event_ctx = &prepared.event_context;
        let provider = event_ctx
            .body_positions
            .as_ref()
            .expect("prepared event runtime should expose body positions");
        let body_names = event_ctx
            .body_names
            .as_ref()
            .expect("prepared event runtime should expose body names");
        let moon_index = body_names
            .iter()
            .position(|name| name == "moon")
            .expect("moon should be present in prepared event runtime");
        let sun_index = body_names
            .iter()
            .position(|name| name == "sun")
            .expect("sun should be present in prepared event runtime");
        let moon_position = provider.position_at(moon_index, 0.0);
        let sun_position = provider.position_at(sun_index, 0.0);
        let occulting_radius = event_ctx
            .body_radii
            .as_ref()
            .expect("prepared event runtime should expose body radii")[moon_index];
        let axis = [
            moon_position[0] - sun_position[0],
            moon_position[1] - sun_position[1],
            moon_position[2] - sun_position[2],
        ];
        let axis_norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
            .sqrt()
            .max(1.0);
        let spacecraft_state = [
            moon_position[0] + axis[0] * (occulting_radius + 10.0) / axis_norm,
            moon_position[1] + axis[1] * (occulting_radius + 10.0) / axis_norm,
            moon_position[2] + axis[2] * (occulting_radius + 10.0) / axis_norm,
            0.0,
            0.0,
            0.0,
        ];

        let mut eclipse_entry = crate::maneuvers::event_conditions::build_event_fn(
            &crate::maneuvers::types::EventCondition::EclipseEntry {
                occulting_body: crate::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::maneuvers::types::EventBodyRef::name("sun"),
            },
            event_ctx,
        )
        .expect("eclipse-entry trigger should build from prepared runtime");
        let entry_value = (eclipse_entry.func)(0.0, &spacecraft_state)
            .expect("eclipse-entry trigger should evaluate");
        assert!(entry_value.is_finite());

        let mut eclipse_exit = crate::maneuvers::event_conditions::build_event_fn(
            &crate::maneuvers::types::EventCondition::EclipseExit {
                occulting_body: crate::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::maneuvers::types::EventBodyRef::name("sun"),
            },
            event_ctx,
        )
        .expect("eclipse-exit trigger should build from prepared runtime");
        let exit_value = (eclipse_exit.func)(0.0, &spacecraft_state)
            .expect("eclipse-exit trigger should evaluate");
        assert!(exit_value.is_finite());
    }
}
