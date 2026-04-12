use super::{
    SharedPropagationContext, diagnostics::collect_requested_accel_diagnostics,
    request::PropagationRequest,
};
use crate::{
    runtime::context::Context,
    dynamics::dynamics::{
        DynamicsRequest, ManeuverForceSpec, ModelSpec, PreparedDynamics, PropagationDynamics,
        cache::CacheStats,
        context::{StateFrame, StateLayout},
        perturbations::{AccelDiagnostics, PerturbationConfig, egm_service::egm_cache_snapshot},
        prepare_dynamics,
        providers::{ProviderCacheStats, ResolvedEnvironment},
    },
    runtime::errors::LeibnizResult,
    environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    dynamics::integrators::{
        IntegrationResult, IntegratorConfig, IntegratorMethod, validate_steps, validate_tol,
    },
    dynamics::maneuvers::{
        event_conditions::{
            PreparedEventCondition, PreparedFrameResolver, prepare_event_condition,
            prepare_frame_resolver,
        },
        event_search::find_nth_event,
        guidance::{GuidanceLaw, SharedGuidanceLaw},
        segment::{SegmentResult, apply_dv, propagate_segment, resolve_burn_origin, resolve_dv},
        types::{FrameReference, ManeuverCommand, ManeuverPlan},
    },
    analysis::observability::run_observed,
    dynamics::trajectory::{Trajectory, TrajectoryMetadata},
    runtime::validation::{Validatable, Validated, require_all_finite},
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
    pub edge: crate::dynamics::events::EventEdge,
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
    pub completed_epoch_et: Option<f64>,
    pub delta_v_mps: Option<[f64; 3]>,
    pub mass_delta_kg: Option<f64>,
    pub message: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverExecutionReport {
    pub outcomes: Vec<ManeuverOutcome>,
    pub executed_delta_v_mps: f64,
    pub unresolved_command_count: usize,
}

pub struct PropagationResponse {
    pub trajectory: Trajectory,
    pub event: Option<EventOutcome>,
    pub maneuver_report: Option<ManeuverExecutionReport>,
    pub accel_diagnostics: Option<AccelDiagnostics>,
    pub provider_cache_stats: ProviderCacheStats,
    pub egm_cache_stats: CacheStats,
}
#[derive(Debug, Clone, PartialEq)]
enum PreparedCommandOutcome {
    ImpulsiveExecuted {
        burn: crate::dynamics::maneuvers::types::ImpulsiveBurnSpec,
        epoch: f64,
    },
    FiniteExecuted(FiniteBurnExecution),
    Unresolved {
        message: Option<String>,
    },
    Skipped {
        message: Option<String>,
    },
}

struct PreparedPlanExecution {
    result: IntegrationResult,
    command_outcomes: Vec<PreparedCommandOutcome>,
}

#[derive(Clone)]
enum PreparedBurnTrigger {
    Epoch(f64),
    Event(PreparedEventTrigger),
}

#[derive(Clone)]
struct PreparedEventTrigger {
    condition: PreparedEventCondition,
    occurrence: u32,
    window: Option<[f64; 2]>,
    offset: f64,
}

#[derive(Clone)]
enum PreparedFiniteBurnDuration {
    FixedSeconds(f64),
    UntilEvent(PreparedEventCondition),
    UntilDepletion,
}

struct PreparedImpulsiveRuntime {
    command_index: usize,
    burn: crate::dynamics::maneuvers::types::ImpulsiveBurnSpec,
    trigger: PreparedBurnTrigger,
    frame_resolver: PreparedFrameResolver,
}

struct PreparedFiniteRuntime {
    command_index: usize,
    trigger: PreparedBurnTrigger,
    duration: PreparedFiniteBurnDuration,
    dynamics: PreparedDynamics<'static>,
    dry_mass_kg: f64,
}

enum PreparedRuntimeCommand {
    Impulsive(PreparedImpulsiveRuntime),
    Finite(PreparedFiniteRuntime),
}

impl PreparedRuntimeCommand {
    fn command_index(&self) -> usize {
        match self {
            Self::Impulsive(command) => command.command_index,
            Self::Finite(command) => command.command_index,
        }
    }

    fn trigger(&self) -> &PreparedBurnTrigger {
        match self {
            Self::Impulsive(command) => &command.trigger,
            Self::Finite(command) => &command.trigger,
        }
    }
}

struct PreparedExecutionPlan {
    commands: Vec<PreparedRuntimeCommand>,
}

impl PreparedExecutionPlan {
    fn new(commands: Vec<PreparedRuntimeCommand>) -> Self {
        Self { commands }
    }

    fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    fn commands(&self) -> &[PreparedRuntimeCommand] {
        &self.commands
    }
}

enum QueueEntry<'a> {
    Epoch {
        command_index: usize,
        epoch: f64,
        command: &'a PreparedRuntimeCommand,
    },
    Event {
        command_index: usize,
        command: &'a PreparedRuntimeCommand,
    },
}

impl QueueEntry<'_> {
    fn command_index(&self) -> usize {
        match self {
            Self::Epoch { command_index, .. } | Self::Event { command_index, .. } => *command_index,
        }
    }

    fn command(&self) -> &PreparedRuntimeCommand {
        match self {
            Self::Epoch { command, .. } | Self::Event { command, .. } => command,
        }
    }
}

struct ExecutedFiniteBurn {
    segment: SegmentResult,
    metadata: FiniteBurnExecution,
}

#[derive(Debug, Clone, PartialEq)]
struct FiniteBurnExecution {
    command_index: usize,
    start_time: f64,
    end_time: f64,
    actual_duration_s: f64,
    fuel_consumed_kg: f64,
    achieved_delta_v: f64,
}

struct RuntimeHistory {
    dim: Option<usize>,
    times: Vec<f64>,
    states_flat: Vec<f64>,
    derivatives_flat: Vec<f64>,
}

struct PreparedFiniteGuidance {
    frame: FrameReference,
    frame_resolver: PreparedFrameResolver,
    guidance: SharedGuidanceLaw,
}

impl PreparedFiniteGuidance {
    fn new(
        frame: FrameReference,
        frame_resolver: PreparedFrameResolver,
        guidance: SharedGuidanceLaw,
    ) -> Self {
        Self {
            frame,
            frame_resolver,
            guidance,
        }
    }
}

impl std::fmt::Debug for PreparedFiniteGuidance {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedFiniteGuidance")
            .field("frame", &self.frame)
            .field("guidance", &self.guidance)
            .finish_non_exhaustive()
    }
}

impl GuidanceLaw for PreparedFiniteGuidance {
    fn direction(&self, t: f64, state: &[f64]) -> [f64; 3] {
        let direction = self.guidance.direction(t, state);
        let frame_origin = self.frame_resolver.state_at(state, t);
        resolve_dv(state, &direction, &self.frame, &frame_origin)
    }

    fn throttle(&self, t: f64, state: &[f64]) -> f64 {
        self.guidance.throttle(t, state)
    }
}

impl RuntimeHistory {
    fn new() -> Self {
        Self {
            dim: None,
            times: Vec::new(),
            states_flat: Vec::new(),
            derivatives_flat: Vec::new(),
        }
    }

    fn append_segment(
        &mut self,
        times: Vec<f64>,
        states_flat: Vec<f64>,
        derivatives_flat: Vec<f64>,
    ) -> LeibnizResult<()> {
        if times.is_empty() {
            return Ok(());
        }

        let dim = states_flat.len() / times.len();
        if dim == 0 || states_flat.len() != times.len() * dim {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "segment history shape does not match segment time grid",
            ));
        }
        if derivatives_flat.len() != states_flat.len() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "segment derivatives do not align with segment state history",
            ));
        }

        match self.dim {
            Some(existing) if existing != dim => {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "maneuver runtime produced inconsistent state dimensions: {existing} then {dim}"
                )));
            }
            Some(_) => {}
            None => self.dim = Some(dim),
        }

        if times.windows(2).any(|pair| pair[1] <= pair[0]) {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "segment times must be strictly increasing",
            ));
        }

        let row_offset = match (self.times.last().copied(), times.first().copied()) {
            (Some(previous), Some(current)) if (current - previous).abs() <= 1.0e-12 => {
                let state_start = self.states_flat.len().saturating_sub(dim);
                self.states_flat[state_start..].copy_from_slice(&states_flat[..dim]);
                let deriv_start = self.derivatives_flat.len().saturating_sub(dim);
                self.derivatives_flat[deriv_start..].copy_from_slice(&derivatives_flat[..dim]);
                1
            }
            (Some(previous), Some(current)) if current < previous => {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "maneuver runtime produced non-monotonic segment times: {previous} then {current}"
                )));
            }
            _ => 0,
        };

        if row_offset >= times.len() {
            return Ok(());
        }

        self.times.extend(times.into_iter().skip(row_offset));
        self.states_flat
            .extend(states_flat.into_iter().skip(row_offset * dim));
        self.derivatives_flat
            .extend(derivatives_flat.into_iter().skip(row_offset * dim));
        Ok(())
    }

    fn into_integration_result(
        self,
        final_state: Vec<f64>,
        accepted_steps: usize,
        rejected_steps: usize,
        event_hit: bool,
        event_time: Option<f64>,
        event_state: Option<Vec<f64>>,
        event_edge: Option<crate::dynamics::events::EventEdge>,
        event_value: Option<f64>,
    ) -> IntegrationResult {
        IntegrationResult {
            dim: self.dim.unwrap_or(final_state.len()),
            times: self.times,
            states_flat: self.states_flat,
            derivatives_flat: self.derivatives_flat,
            internal_times: None,
            internal_states_flat: None,
            accepted_steps,
            rejected_steps,
            event_hit,
            event_time,
            event_state,
            event_edge,
            event_value,
        }
    }
}

fn record_command_outcome(
    command_outcomes: &mut [Option<PreparedCommandOutcome>],
    command_index: usize,
    outcome: PreparedCommandOutcome,
) {
    command_outcomes[command_index] = Some(outcome);
}

#[derive(Debug, Clone)]
enum PreparedFrameOrigin {
    Fixed(FrameOrigin),
}

impl PreparedFrameOrigin {
    fn resolve(request: &PropagationRequest) -> LeibnizResult<Self> {
        Ok(Self::Fixed(request.frame_origin()))
    }

    fn for_registered_model_analysis(model_spec: &ModelSpec) -> Self {
        let origin = match model_spec {
            ModelSpec::Hamiltonian { .. } => FrameOrigin::Opaque("CANONICAL".into()),
            ModelSpec::Cr3bp { .. } | ModelSpec::Cr3bpVariational { .. } => {
                FrameOrigin::Opaque("ANALYSIS_CR3BP".into())
            }
            ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. } => {
                FrameOrigin::Opaque("ANALYSIS".into())
            }
        };
        Self::Fixed(origin)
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
                .unwrap_or(crate::dynamics::events::EventEdge::AtSurface),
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

fn segment_output_grid(
    requested_t_eval: &[f64],
    t_start: f64,
    t_end: f64,
    min_steps: usize,
) -> Vec<f64> {
    let mut times: Vec<f64> = requested_t_eval
        .iter()
        .copied()
        .filter(|time| *time > t_start + 1.0e-12 && *time < t_end - 1.0e-12)
        .collect();
    times.insert(0, t_start);
    times.push(t_end);

    if times.len() < min_steps {
        times.extend(crate::dynamics::maneuvers::segment::linspace(
            t_start, t_end, min_steps,
        ));
    }

    times.sort_by(|left, right| left.total_cmp(right));
    let mut deduped: Vec<f64> = Vec::with_capacity(times.len());
    for time in times {
        let should_push = match deduped.last().copied() {
            Some(previous) => (time - previous).abs() > 1.0e-12,
            None => true,
        };
        if should_push {
            deduped.push(time);
        }
    }
    deduped
}

fn delta_v_vector_mps(delta_v_kmps: [f64; 3]) -> [f64; 3] {
    delta_v_kmps.map(|component| component * 1000.0)
}

fn delta_v_scalar_mps(delta_v_kmps: f64) -> f64 {
    delta_v_kmps * 1000.0
}

fn maneuver_outcome_kind(command: &PreparedRuntimeCommand) -> ManeuverOutcomeKind {
    match command {
        PreparedRuntimeCommand::Impulsive(_) => ManeuverOutcomeKind::Impulsive,
        PreparedRuntimeCommand::Finite(_) => ManeuverOutcomeKind::Finite,
    }
}

fn maneuver_scheduled_epoch_et(command: &PreparedRuntimeCommand) -> Option<f64> {
    match command.trigger() {
        PreparedBurnTrigger::Epoch(epoch) => Some(*epoch),
        PreparedBurnTrigger::Event(_) => None,
    }
}

fn build_maneuver_report(
    execution_plan: &PreparedExecutionPlan,
    command_outcomes: &[PreparedCommandOutcome],
) -> ManeuverExecutionReport {
    let mut outcomes = Vec::with_capacity(execution_plan.commands().len());
    let mut executed_delta_v_mps = 0.0;
    let mut unresolved_command_count = 0usize;

    for (command, outcome) in execution_plan
        .commands()
        .iter()
        .zip(command_outcomes.iter())
    {
        let command_index = command.command_index();
        let kind = maneuver_outcome_kind(command);
        let scheduled_epoch_et = maneuver_scheduled_epoch_et(command);
        let (
            status,
            executed_epoch_et,
            completed_epoch_et,
            delta_v_mps,
            mass_delta_kg,
            message,
            delta_v_contrib_mps,
        ) = match outcome {
            PreparedCommandOutcome::ImpulsiveExecuted { burn, epoch } => (
                ManeuverOutcomeStatus::Executed,
                Some(*epoch),
                Some(*epoch),
                Some(delta_v_vector_mps(burn.delta_v)),
                None,
                None,
                delta_v_scalar_mps(burn.magnitude()),
            ),
            PreparedCommandOutcome::FiniteExecuted(metadata) => (
                ManeuverOutcomeStatus::Executed,
                Some(metadata.start_time),
                Some(metadata.end_time),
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
                None,
                message.clone(),
                0.0,
            ),
        };
        executed_delta_v_mps += delta_v_contrib_mps;
        outcomes.push(ManeuverOutcome {
            command_index,
            kind,
            status,
            scheduled_epoch_et,
            executed_epoch_et,
            completed_epoch_et,
            delta_v_mps,
            mass_delta_kg,
            message,
        });
    }

    ManeuverExecutionReport {
        outcomes,
        executed_delta_v_mps,
        unresolved_command_count,
    }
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

    pub fn prepare_with_context(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPropagation<'static>> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_request_with_context(validated, ctx)
    }

    pub(crate) fn prepare_with_shared_context(
        request: PropagationRequest,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<PreparedPropagation<'static>> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_validated_request_with_shared_context(validated, shared_context)
    }

    pub fn run(prepared: PreparedPropagation<'_>) -> LeibnizResult<PropagationResponse> {
        Self::run_prepared(prepared)
    }

    pub(crate) fn propagate_registered_model_analysis(
        model: &(dyn PropagationDynamics + Sync),
        y0: &[f64],
        maneuver_plan: &ManeuverPlan,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<PropagationResponse> {
        let prepared = PreparedPropagation::from_registered_model_analysis(
            model,
            y0,
            maneuver_plan.clone(),
            t_eval,
            integrator,
            shared_context,
        )?;
        Self::run(prepared)
    }

    fn run_prepared(prepared: PreparedPropagation<'_>) -> LeibnizResult<PropagationResponse> {
        run_observed(
            "propagation.run",
            || -> LeibnizResult<PropagationResponse> {
                let steps_per_segment = prepared.t_eval.len().max(2);
                let PreparedPropagation {
                    y0,
                    t_eval,
                    integrator,
                    event,
                    event_options,
                    dynamics,
                    diagnostics,
                    execution_plan,
                    epoch_et,
                    origin,
                    output_sampling,
                } = prepared;
                let t_start = t_eval[0];
                let t_end = t_eval[t_eval.len() - 1];
                let execution = Self::execute_prepared_runtime(
                    dynamics.model.as_ref(),
                    &execution_plan,
                    &y0,
                    &t_eval,
                    [t_start, t_end],
                    integrator,
                    steps_per_segment,
                    event,
                    event_options,
                )?;
                let maneuver_report = (!execution_plan.is_empty())
                    .then(|| build_maneuver_report(&execution_plan, &execution.command_outcomes));
                let accel_diagnostics = collect_requested_accel_diagnostics(
                    diagnostics,
                    &execution.result,
                    dynamics.model.as_ref(),
                );
                let (mut trajectory, event) = build_trajectory_owned(
                    execution.result,
                    dynamics.model.as_ref(),
                    epoch_et,
                    origin,
                )?;
                if matches!(
                    output_sampling,
                    crate::dynamics::propagation::options::OutputSampling::RequestedGrid
                ) && should_resample_maneuver_output_to_grid(&trajectory, &t_eval)
                {
                    trajectory = trajectory.sample_at(&t_eval)?;
                }
                let provider_cache_stats = dynamics
                    .environment
                    .as_ref()
                    .map(ResolvedEnvironment::cache_stats)
                    .unwrap_or_default();
                let egm_cache_stats = egm_cache_snapshot().stats;
                Ok(PropagationResponse {
                    trajectory,
                    event,
                    maneuver_report,
                    accel_diagnostics,
                    provider_cache_stats,
                    egm_cache_stats,
                })
            },
        )
    }

    fn execute_prepared_runtime<'event>(
        coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
        plan: &PreparedExecutionPlan,
        y0: &[f64],
        requested_t_eval: &[f64],
        t_span: [f64; 2],
        integrator: crate::dynamics::integrators::IntegratorConfig,
        steps_per_segment: usize,
        mut user_event: Option<crate::dynamics::integrators::EventFn<'event>>,
        user_event_options: super::events::EventOptions,
    ) -> LeibnizResult<PreparedPlanExecution> {
        let t_start = t_span[0];
        let t_end = t_span[1];
        let steps = steps_per_segment.max(2);
        let mut current_state = y0.to_vec();
        let mut current_time = t_start;
        let mut history = RuntimeHistory::new();
        let mut accepted_steps = 0usize;
        let mut rejected_steps = 0usize;
        let mut command_outcomes: Vec<Option<PreparedCommandOutcome>> =
            std::iter::repeat_with(|| None)
                .take(plan.commands().len())
                .collect();

        let mut hit_event = false;
        let mut hit_event_time: Option<f64> = None;
        let mut hit_event_state: Option<Vec<f64>> = None;
        let mut hit_event_edge: Option<crate::dynamics::events::EventEdge> = None;
        let mut hit_event_value: Option<f64> = None;

        let mut queued_commands = Vec::with_capacity(plan.commands().len());
        for command in plan.commands() {
            let command_index = command.command_index();
            match command.trigger() {
                PreparedBurnTrigger::Epoch(epoch) => {
                    if *epoch >= t_start - 1.0e-12 && *epoch <= t_end + 1.0e-12 {
                        queued_commands.push(QueueEntry::Epoch {
                            command_index,
                            epoch: *epoch,
                            command,
                        });
                    } else {
                        record_command_outcome(
                            &mut command_outcomes,
                            command_index,
                            PreparedCommandOutcome::Skipped {
                                message: Some(
                                    "epoch-triggered maneuver lies outside the requested propagation span"
                                        .to_string(),
                                ),
                            },
                        );
                    }
                }
                PreparedBurnTrigger::Event(_) => queued_commands.push(QueueEntry::Event {
                    command_index,
                    command,
                }),
            }
        }

        for entry in queued_commands {
            let command_index = entry.command_index();
            if current_time >= t_end - 1.0e-12 {
                record_command_outcome(
                    &mut command_outcomes,
                    command_index,
                    PreparedCommandOutcome::Skipped {
                        message: Some(
                            "propagation ended before the maneuver command could execute"
                                .to_string(),
                        ),
                    },
                );
                continue;
            }
            if hit_event && user_event_options.terminal {
                record_command_outcome(
                    &mut command_outcomes,
                    command_index,
                    PreparedCommandOutcome::Skipped {
                        message: Some(
                            "propagation stopped at a terminal event before the maneuver command could execute"
                                .to_string(),
                        ),
                    },
                );
                continue;
            }

            let command = entry.command();
            let start_time = match &entry {
                QueueEntry::Epoch { epoch, .. } => {
                    if *epoch < current_time - 1.0e-12 {
                        record_command_outcome(
                            &mut command_outcomes,
                            command_index,
                            PreparedCommandOutcome::Skipped {
                                message: Some(format!(
                                    "maneuver command {command_index} fixed epoch {epoch} fell before the current execution time {current_time} after earlier declared commands resolved"
                                )),
                            },
                        );
                        continue;
                    }

                    if *epoch - current_time > 1.0e-14 {
                        let segment_t_eval =
                            segment_output_grid(requested_t_eval, current_time, *epoch, steps);
                        let leg = propagate_segment(
                            coast_dynamics,
                            &current_state,
                            &segment_t_eval,
                            integrator,
                            user_event.as_mut(),
                            &user_event_options,
                        )?;
                        current_state = leg.final_state;
                        current_time = if leg.event_hit && user_event_options.terminal {
                            leg.event_time.unwrap_or(*epoch)
                        } else {
                            *epoch
                        };
                        accepted_steps += leg.accepted_steps;
                        rejected_steps += leg.rejected_steps;
                        if leg.event_hit {
                            hit_event = true;
                            hit_event_time = leg.event_time;
                            hit_event_state = leg.event_state.clone();
                            hit_event_edge = leg.event_edge;
                            hit_event_value = leg.event_value;
                        }
                        history.append_segment(leg.times, leg.states_flat, leg.derivatives_flat)?;
                        if hit_event && user_event_options.terminal {
                            record_command_outcome(
                                &mut command_outcomes,
                                command_index,
                                PreparedCommandOutcome::Skipped {
                                    message: Some(
                                        "propagation stopped at a terminal event before the maneuver command could execute"
                                            .to_string(),
                                    ),
                                },
                            );
                            continue;
                        }
                    }
                    *epoch
                }
                QueueEntry::Event { .. } => {
                    let PreparedBurnTrigger::Event(trigger) = command.trigger() else {
                        unreachable!("event queue entries must carry event triggers")
                    };

                    let search_start = trigger
                        .window
                        .map(|window| window[0].max(current_time))
                        .unwrap_or(current_time);
                    let search_end = trigger
                        .window
                        .map(|window| window[1].min(t_end))
                        .unwrap_or(t_end);
                    if search_start >= search_end {
                        record_command_outcome(
                            &mut command_outcomes,
                            command_index,
                            PreparedCommandOutcome::Unresolved {
                                message: Some(
                                    "event-triggered maneuver search window does not overlap the remaining propagation span"
                                        .to_string(),
                                ),
                            },
                        );
                        continue;
                    }

                    if search_start - current_time > 1.0e-14 {
                        let segment_t_eval = segment_output_grid(
                            requested_t_eval,
                            current_time,
                            search_start,
                            steps,
                        );
                        let leg = propagate_segment(
                            coast_dynamics,
                            &current_state,
                            &segment_t_eval,
                            integrator,
                            user_event.as_mut(),
                            &user_event_options,
                        )?;
                        current_state = leg.final_state;
                        current_time = if leg.event_hit && user_event_options.terminal {
                            leg.event_time.unwrap_or(search_start)
                        } else {
                            search_start
                        };
                        accepted_steps += leg.accepted_steps;
                        rejected_steps += leg.rejected_steps;
                        if leg.event_hit {
                            hit_event = true;
                            hit_event_time = leg.event_time;
                            hit_event_state = leg.event_state.clone();
                            hit_event_edge = leg.event_edge;
                            hit_event_value = leg.event_value;
                        }
                        history.append_segment(leg.times, leg.states_flat, leg.derivatives_flat)?;
                        if hit_event && user_event_options.terminal {
                            record_command_outcome(
                                &mut command_outcomes,
                                command_index,
                                PreparedCommandOutcome::Skipped {
                                    message: Some(
                                        "propagation stopped at a terminal event before the maneuver command could execute"
                                            .to_string(),
                                    ),
                                },
                            );
                            continue;
                        }
                    }

                    let Some((event_time, _)) = find_nth_event(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        search_end,
                        &trigger.condition,
                        trigger.occurrence,
                        integrator,
                        steps,
                    )?
                    else {
                        record_command_outcome(
                            &mut command_outcomes,
                            command_index,
                            PreparedCommandOutcome::Unresolved {
                                message: Some(
                                    "event-triggered maneuver condition was not resolved within the search window"
                                        .to_string(),
                                ),
                            },
                        );
                        continue;
                    };
                    let offset_time = event_time + trigger.offset;
                    if offset_time > search_end + 1.0e-12 || offset_time < current_time - 1.0e-12 {
                        record_command_outcome(
                            &mut command_outcomes,
                            command_index,
                            PreparedCommandOutcome::Unresolved {
                                message: Some(
                                    "event-triggered maneuver offset fell outside the valid execution window"
                                        .to_string(),
                                ),
                            },
                        );
                        continue;
                    }

                    if offset_time - current_time > 1.0e-14 {
                        let segment_t_eval =
                            segment_output_grid(requested_t_eval, current_time, offset_time, steps);
                        let leg = propagate_segment(
                            coast_dynamics,
                            &current_state,
                            &segment_t_eval,
                            integrator,
                            user_event.as_mut(),
                            &user_event_options,
                        )?;
                        current_state = leg.final_state;
                        current_time = if leg.event_hit && user_event_options.terminal {
                            leg.event_time.unwrap_or(offset_time)
                        } else {
                            offset_time
                        };
                        accepted_steps += leg.accepted_steps;
                        rejected_steps += leg.rejected_steps;
                        if leg.event_hit {
                            hit_event = true;
                            hit_event_time = leg.event_time;
                            hit_event_state = leg.event_state.clone();
                            hit_event_edge = leg.event_edge;
                            hit_event_value = leg.event_value;
                        }
                        history.append_segment(leg.times, leg.states_flat, leg.derivatives_flat)?;
                        if hit_event && user_event_options.terminal {
                            record_command_outcome(
                                &mut command_outcomes,
                                command_index,
                                PreparedCommandOutcome::Skipped {
                                    message: Some(
                                        "propagation stopped at a terminal event before the maneuver command could execute"
                                            .to_string(),
                                    ),
                                },
                            );
                            continue;
                        }
                    }

                    current_time
                }
            };

            match command {
                PreparedRuntimeCommand::Impulsive(impulsive) => {
                    let burn_origin = resolve_burn_origin(
                        &impulsive.frame_resolver,
                        &current_state,
                        start_time,
                        &impulsive.burn.frame,
                    )?;
                    let dv = resolve_dv(
                        &current_state,
                        &impulsive.burn.delta_v,
                        &impulsive.burn.frame,
                        &burn_origin,
                    );
                    apply_dv(&mut current_state, &dv);
                    record_command_outcome(
                        &mut command_outcomes,
                        command_index,
                        PreparedCommandOutcome::ImpulsiveExecuted {
                            burn: impulsive.burn.clone(),
                            epoch: start_time,
                        },
                    );
                }
                PreparedRuntimeCommand::Finite(finite) => {
                    let executed = Self::execute_finite_burn(
                        finite,
                        requested_t_eval,
                        integrator,
                        steps,
                        user_event.as_mut(),
                        &user_event_options,
                        current_time,
                        t_end,
                        &current_state,
                    )?;
                    current_state = executed.segment.final_state.clone();
                    current_time = executed.metadata.end_time;
                    if executed.segment.event_hit {
                        hit_event = true;
                        hit_event_time = executed.segment.event_time;
                        hit_event_state = executed.segment.event_state.clone();
                        hit_event_edge = executed.segment.event_edge;
                        hit_event_value = executed.segment.event_value;
                    }
                    accepted_steps += executed.segment.accepted_steps;
                    rejected_steps += executed.segment.rejected_steps;
                    record_command_outcome(
                        &mut command_outcomes,
                        command_index,
                        PreparedCommandOutcome::FiniteExecuted(executed.metadata.clone()),
                    );
                    history.append_segment(
                        executed.segment.times,
                        executed.segment.states_flat,
                        executed.segment.derivatives_flat,
                    )?;
                }
            }
        }

        if current_time < t_end - 1.0e-12 && !(hit_event && user_event_options.terminal) {
            let segment_t_eval = segment_output_grid(requested_t_eval, current_time, t_end, steps);
            let leg = propagate_segment(
                coast_dynamics,
                &current_state,
                &segment_t_eval,
                integrator,
                user_event.as_mut(),
                &user_event_options,
            )?;
            if leg.event_hit {
                hit_event = true;
                hit_event_time = leg.event_time;
                hit_event_state = leg.event_state.clone();
                hit_event_edge = leg.event_edge;
                hit_event_value = leg.event_value;
            }
            current_state = leg.final_state;
            accepted_steps += leg.accepted_steps;
            rejected_steps += leg.rejected_steps;
            history.append_segment(leg.times, leg.states_flat, leg.derivatives_flat)?;
        }

        let command_outcomes = command_outcomes
            .into_iter()
            .enumerate()
            .map(|(command_index, outcome)| {
                outcome.unwrap_or(PreparedCommandOutcome::Skipped {
                    message: Some(format!(
                        "maneuver command {command_index} did not record an execution outcome"
                    )),
                })
            })
            .collect();

        Ok(PreparedPlanExecution {
            result: history.into_integration_result(
                current_state,
                accepted_steps,
                rejected_steps,
                hit_event,
                hit_event_time,
                hit_event_state,
                hit_event_edge,
                hit_event_value,
            ),
            command_outcomes,
        })
    }

    fn execute_finite_burn(
        finite: &PreparedFiniteRuntime,
        requested_t_eval: &[f64],
        integrator: crate::dynamics::integrators::IntegratorConfig,
        steps: usize,
        user_event: Option<&mut crate::dynamics::integrators::EventFn<'_>>,
        user_event_options: &super::events::EventOptions,
        start_time: f64,
        t_end: f64,
        start_state: &[f64],
    ) -> LeibnizResult<ExecutedFiniteBurn> {
        let finite_end = match &finite.duration {
            PreparedFiniteBurnDuration::FixedSeconds(seconds) => (start_time + seconds).min(t_end),
            PreparedFiniteBurnDuration::UntilEvent(condition) => find_nth_event(
                finite.dynamics.model.as_ref(),
                start_state,
                start_time,
                t_end,
                condition,
                1,
                integrator,
                steps,
            )?
            .map(|(time, _)| time)
            .unwrap_or(t_end),
            PreparedFiniteBurnDuration::UntilDepletion => Self::find_depletion_time(
                finite,
                start_state,
                start_time,
                t_end,
                integrator,
                steps,
            )?
            .unwrap_or(t_end),
        };

        let segment_t_eval = segment_output_grid(requested_t_eval, start_time, finite_end, steps);
        let leg = propagate_segment(
            finite.dynamics.model.as_ref(),
            start_state,
            &segment_t_eval,
            integrator,
            user_event,
            user_event_options,
        )?;
        let actual_end = if leg.event_hit && user_event_options.terminal {
            leg.event_time.unwrap_or(finite_end)
        } else {
            finite_end
        };
        let end_state = leg.final_state.clone();
        let fuel_consumed_kg = if start_state.len() >= 7 && end_state.len() >= 7 {
            (start_state[6] - end_state[6]).max(0.0)
        } else {
            0.0
        };
        let achieved_delta_v = if start_state.len() >= 6 && end_state.len() >= 6 {
            crate::math::numerics::math::norm3([
                end_state[3] - start_state[3],
                end_state[4] - start_state[4],
                end_state[5] - start_state[5],
            ])
        } else {
            0.0
        };

        Ok(ExecutedFiniteBurn {
            segment: leg,
            metadata: FiniteBurnExecution {
                command_index: finite.command_index,
                start_time,
                end_time: actual_end,
                actual_duration_s: (actual_end - start_time).max(0.0),
                fuel_consumed_kg,
                achieved_delta_v,
            },
        })
    }

    fn find_depletion_time(
        finite: &PreparedFiniteRuntime,
        start_state: &[f64],
        start_time: f64,
        t_end: f64,
        integrator: crate::dynamics::integrators::IntegratorConfig,
        steps: usize,
    ) -> LeibnizResult<Option<f64>> {
        if start_state.len() < 7 {
            return Ok(None);
        }

        let mut depletion = |_: f64, state: &[f64]| {
            Ok(state.get(6).copied().unwrap_or(finite.dry_mass_kg) - finite.dry_mass_kg)
        };
        let mut depletion_event = crate::dynamics::integrators::EventFn::Custom(&mut depletion);
        let depletion_options = super::events::EventOptions {
            direction: -1,
            terminal: true,
            xtol: 1.0e-12,
            gtol: 1.0e-12,
        };
        let depletion_t_eval = crate::dynamics::maneuvers::segment::linspace(start_time, t_end, steps);
        let leg = propagate_segment(
            finite.dynamics.model.as_ref(),
            start_state,
            &depletion_t_eval,
            integrator,
            Some(&mut depletion_event),
            &depletion_options,
        )?;
        Ok(leg.event_time)
    }
}

struct PreparedRequestParts {
    y0: Vec<f64>,
    state_layout: StateLayout,
    t_eval: Vec<f64>,
    integrator: crate::dynamics::integrators::IntegratorConfig,
    event: Option<crate::dynamics::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    output_sampling: crate::dynamics::propagation::options::OutputSampling,
    maneuver_plan: ManeuverPlan,
    spacecraft: Option<crate::mission::spacecraft::Spacecraft>,
    reference_mass_kg: Option<f64>,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
}

struct PropagationContext {
    parts: PreparedRequestParts,
    model_spec: ModelSpec,
    environment: Option<ResolvedEnvironment>,
    perturbations: Vec<PerturbationConfig>,
}

impl PropagationContext {
    fn from_registered_model_analysis(
        model: &(dyn PropagationDynamics + Sync),
        y0: &[f64],
        maneuver_plan: ManeuverPlan,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<Self> {
        require_all_finite(y0, "y0")?;
        if y0.len() != model.dim() {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "y0 length ({}) does not match model dimension ({})",
                y0.len(),
                model.dim()
            )));
        }
        super::request::validate_t_eval(&t_eval)?;
        validate_tol(integrator.rtol, integrator.atol)?;
        validate_steps(
            integrator.max_step,
            integrator.min_step,
            integrator.max_steps,
        )?;
        if matches!(integrator.method, IntegratorMethod::Fixed)
            && !matches!(integrator.order, 4 | 6 | 8)
        {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "order must be 4, 6, or 8",
            ));
        }
        maneuver_plan.clone().validate()?;

        if !shared_context.is_compatible_with_model(model)? {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "registered-model analysis received an incompatible shared propagation context",
            ));
        }
        let model_spec = shared_context.model_spec().clone();
        if matches!(model_spec, ModelSpec::Cr3bpVariational { .. }) {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "canonical analysis propagation does not support explicit variational model requests",
            ));
        }

        Ok(Self {
            parts: PreparedRequestParts {
                y0: y0.to_vec(),
                state_layout: model.context().state_layout,
                t_eval,
                integrator,
                event: None,
                event_options: super::events::EventOptions::default(),
                diagnostics: super::diagnostics::DiagnosticsOptions::default(),
                output_sampling: crate::dynamics::propagation::options::OutputSampling::RequestedGrid,
                maneuver_plan,
                spacecraft: None,
                reference_mass_kg: None,
                epoch_et: None,
                origin: PreparedFrameOrigin::for_registered_model_analysis(&model_spec),
            },
            model_spec,
            environment: shared_context.environment().cloned(),
            perturbations: Vec::new(),
        })
    }

    fn from_request(
        validated: Validated<PropagationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let request = validated.as_ref();
        let inputs = request.execution_inputs()?;
        let requirements = request.environment_resolution_requirements()?;
        let shared_context = SharedPropagationContext::from_scenario_with_requirements(
            request.scenario_spec().as_ref(),
            &inputs.t_eval,
            ctx,
            &requirements,
        )?;
        Self::from_validated_request_with_shared_context(validated, shared_context)
    }

    fn from_validated_request_with_shared_context(
        validated: Validated<PropagationRequest>,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<Self> {
        let request = validated.into_inner();
        let origin = PreparedFrameOrigin::resolve(&request)?;
        let parts = PreparedPropagation::split_request(request, origin)?;
        let model_spec = shared_context.model_spec().clone();
        let environment = shared_context.environment().cloned();
        let perturbations = if let Some(environment) = environment.as_ref() {
            environment.perturbation_configs(
                parts
                    .spacecraft
                    .as_ref()
                    .expect("scenario-backed propagation always carries a spacecraft"),
            )
        } else {
            Vec::new()
        };
        Ok(Self {
            parts,
            model_spec,
            environment,
            perturbations,
        })
    }

    fn prepare(self) -> LeibnizResult<PreparedPropagation<'static>> {
        let PropagationContext {
            parts,
            model_spec,
            environment,
            perturbations,
        } = self;
        let parts = PreparedPropagation::promote_runtime_mass_state(parts, &perturbations)?;
        let prepared = PreparedPropagation::prepare_compiled_dynamics(
            model_spec.clone(),
            environment.clone(),
            perturbations.clone(),
            Vec::new(),
            parts.state_layout,
        )?;
        let execution_plan = PreparedPropagation::compile_runtime_commands(
            &parts.maneuver_plan,
            parts.spacecraft.as_ref(),
            parts.reference_mass_kg,
            environment.as_ref(),
            &model_spec,
            &perturbations,
            parts.state_layout,
        )?;
        Ok(PreparedPropagation::assemble(
            parts,
            prepared,
            execution_plan,
        ))
    }
}

pub struct PreparedPropagation<'a> {
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: crate::dynamics::integrators::IntegratorConfig,
    event: Option<crate::dynamics::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    dynamics: PreparedDynamics<'a>,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    output_sampling: crate::dynamics::propagation::options::OutputSampling,
    execution_plan: PreparedExecutionPlan,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
}

impl<'a> PreparedPropagation<'a> {
    fn from_registered_model_analysis(
        model: &(dyn PropagationDynamics + Sync),
        y0: &[f64],
        maneuver_plan: ManeuverPlan,
        t_eval: Vec<f64>,
        integrator: IntegratorConfig,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<Self> {
        PropagationContext::from_registered_model_analysis(
            model,
            y0,
            maneuver_plan,
            t_eval,
            integrator,
            shared_context,
        )?
        .prepare()
    }

    fn from_request_with_context(
        validated: Validated<PropagationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        PropagationContext::from_request(validated, ctx)?.prepare()
    }

    fn from_validated_request_with_shared_context(
        validated: Validated<PropagationRequest>,
        shared_context: SharedPropagationContext,
    ) -> LeibnizResult<Self> {
        PropagationContext::from_validated_request_with_shared_context(validated, shared_context)?
            .prepare()
    }

    fn split_request(
        request: PropagationRequest,
        origin: PreparedFrameOrigin,
    ) -> LeibnizResult<PreparedRequestParts> {
        let inputs = request.execution_inputs()?;
        let event = request.build_event_fn()?;
        let epoch_et = request.scenario_epoch_et();
        let (spacecraft, initial_state, _scenario, maneuver_plan, options) = request.into_parts();
        let reference_mass_kg = initial_state
            .mass_kg()
            .or(Some(spacecraft.physical().mass_kg()));
        let initial_state_layout = initial_state.state_layout();
        Ok(PreparedRequestParts {
            y0: inputs.y0,
            state_layout: initial_state_layout,
            t_eval: inputs.t_eval,
            integrator: inputs.integrator,
            event,
            event_options: inputs.event_options,
            diagnostics: inputs.diagnostics,
            output_sampling: options.output_sampling,
            maneuver_plan,
            spacecraft: Some(spacecraft),
            reference_mass_kg,
            epoch_et,
            origin,
        })
    }

    fn perturbations_require_runtime_mass_state(perturbations: &[PerturbationConfig]) -> bool {
        perturbations.iter().any(|perturbation| {
            matches!(
                perturbation,
                PerturbationConfig::Drag { .. } | PerturbationConfig::Srp { .. }
            )
        })
    }

    fn runtime_requires_mass_state(
        maneuver_plan: &ManeuverPlan,
        perturbations: &[PerturbationConfig],
    ) -> bool {
        maneuver_plan
            .commands()
            .iter()
            .any(ManeuverCommand::is_finite)
            || Self::perturbations_require_runtime_mass_state(perturbations)
    }

    // Runtime mass ownership rule:
    // - Spacecraft.physical.mass_kg is only a seed/reference input.
    // - Mass-sensitive runs always execute as TranslationalMass7.
    // - After promotion, runtime mass lives only on SpacecraftState / y0[6].
    fn promote_runtime_mass_state(
        mut parts: PreparedRequestParts,
        perturbations: &[PerturbationConfig],
    ) -> LeibnizResult<PreparedRequestParts> {
        if !Self::runtime_requires_mass_state(&parts.maneuver_plan, perturbations) {
            return Ok(parts);
        }

        match parts.state_layout {
            StateLayout::Translational6 => {
                let mass_kg = parts.reference_mass_kg.ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "mass-sensitive propagation requires spacecraft mass information",
                    )
                })?;
                if parts.y0.len() != 6 {
                    return Err(crate::runtime::errors::LeibnizError::validation(format!(
                        "Translational6 runtime promotion expected a 6-element state vector, got {}",
                        parts.y0.len()
                    )));
                }
                parts.y0.push(mass_kg);
                parts.state_layout = StateLayout::TranslationalMass7;
            }
            StateLayout::TranslationalMass7 => {
                if parts.y0.len() != 7 {
                    return Err(crate::runtime::errors::LeibnizError::validation(format!(
                        "TranslationalMass7 runtime propagation expected a 7-element state vector, got {}",
                        parts.y0.len()
                    )));
                }
            }
            other => {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "mass-sensitive propagation requires a translational initial_state layout, got {:?}",
                    other
                )));
            }
        }

        Ok(parts)
    }

    fn prepare_compiled_dynamics(
        model_spec: ModelSpec,
        environment: Option<ResolvedEnvironment>,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
    ) -> LeibnizResult<PreparedDynamics<'static>> {
        let validated_dynamics = Validatable::validate(DynamicsRequest::new(
            model_spec,
            environment,
            perturbations,
            maneuver_forces,
            state_layout,
        ))?;
        prepare_dynamics(validated_dynamics)
    }

    fn resolve_finite_burn_throttles(
        command_index: usize,
        finite_burn: &crate::dynamics::maneuvers::types::FiniteBurnSpec,
        propulsion: &crate::mission::spacecraft::PropulsionSystem,
    ) -> LeibnizResult<Vec<f64>> {
        let mut throttles = vec![0.0; propulsion.thrusters().len()];
        for (thruster_name, throttle) in &finite_burn.thruster_throttles {
            let thruster_index = propulsion
                .thrusters()
                .iter()
                .position(|thruster| thruster.name() == *thruster_name)
                .ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(format!(
                        "maneuver command {command_index} references unknown thruster '{thruster_name}'"
                    ))
                })?;
            if throttles[thruster_index] != 0.0 {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "maneuver command {command_index} repeats thruster '{thruster_name}'"
                )));
            }
            throttles[thruster_index] = *throttle;
        }
        Ok(throttles)
    }

    fn prepare_trigger(
        trigger: &crate::dynamics::maneuvers::types::BurnTrigger,
        environment: Option<&ResolvedEnvironment>,
    ) -> LeibnizResult<PreparedBurnTrigger> {
        match trigger {
            crate::dynamics::maneuvers::types::BurnTrigger::Epoch(epoch) => {
                Ok(PreparedBurnTrigger::Epoch(*epoch))
            }
            crate::dynamics::maneuvers::types::BurnTrigger::Event(event) => {
                Ok(PreparedBurnTrigger::Event(PreparedEventTrigger {
                    condition: prepare_event_condition(&event.condition, environment)?,
                    occurrence: event.occurrence,
                    window: event.window,
                    offset: event.offset,
                }))
            }
        }
    }

    fn prepare_finite_burn_duration(
        duration: &crate::dynamics::maneuvers::types::FiniteBurnDuration,
        environment: Option<&ResolvedEnvironment>,
    ) -> LeibnizResult<PreparedFiniteBurnDuration> {
        match duration {
            crate::dynamics::maneuvers::types::FiniteBurnDuration::FixedSeconds(seconds) => {
                Ok(PreparedFiniteBurnDuration::FixedSeconds(*seconds))
            }
            crate::dynamics::maneuvers::types::FiniteBurnDuration::UntilEvent(condition) => {
                Ok(PreparedFiniteBurnDuration::UntilEvent(
                    prepare_event_condition(condition, environment)?,
                ))
            }
            crate::dynamics::maneuvers::types::FiniteBurnDuration::UntilDepletion => {
                Ok(PreparedFiniteBurnDuration::UntilDepletion)
            }
        }
    }

    fn compile_runtime_commands(
        maneuver_plan: &ManeuverPlan,
        spacecraft: Option<&crate::mission::spacecraft::Spacecraft>,
        reference_mass_kg: Option<f64>,
        environment: Option<&ResolvedEnvironment>,
        model_spec: &ModelSpec,
        perturbations: &[PerturbationConfig],
        state_layout: StateLayout,
    ) -> LeibnizResult<PreparedExecutionPlan> {
        let mut commands = Vec::with_capacity(maneuver_plan.len());
        for (command_index, command) in maneuver_plan.commands().iter().enumerate() {
            match command {
                ManeuverCommand::Impulsive(burn) => {
                    commands.push(PreparedRuntimeCommand::Impulsive(
                        PreparedImpulsiveRuntime {
                            command_index,
                            burn: burn.clone(),
                            trigger: Self::prepare_trigger(&burn.trigger, environment)?,
                            frame_resolver: prepare_frame_resolver(&burn.frame, environment)?,
                        },
                    ));
                }
                ManeuverCommand::Finite(finite_burn) => {
                    let spacecraft = spacecraft.ok_or_else(|| {
                        crate::runtime::errors::LeibnizError::validation(
                            "finite burn propagation requires a spacecraft specification",
                        )
                    })?;
                    let propulsion = spacecraft.propulsion().cloned().ok_or_else(|| {
                        crate::runtime::errors::LeibnizError::validation(
                            "finite burn propagation requires spacecraft propulsion",
                        )
                    })?;
                    let reference_mass_kg = reference_mass_kg.ok_or_else(|| {
                        crate::runtime::errors::LeibnizError::validation(
                            "finite burn propagation requires spacecraft mass information",
                        )
                    })?;
                    let frame_resolver = prepare_frame_resolver(&finite_burn.frame, environment)?;
                    let prepared_guidance: SharedGuidanceLaw =
                        std::sync::Arc::new(PreparedFiniteGuidance::new(
                            finite_burn.frame.clone(),
                            frame_resolver,
                            finite_burn.guidance.clone(),
                        ));
                    let throttles = Self::resolve_finite_burn_throttles(
                        command_index,
                        finite_burn,
                        &propulsion,
                    )?;
                    let force =
                        ManeuverForceSpec::Thrust(crate::dynamics::dynamics::request::ThrustForceConfig {
                            propulsion,
                            throttles,
                            guidance: prepared_guidance,
                            reference_mass_kg,
                        });
                    let dry_mass_kg = match &force {
                        ManeuverForceSpec::Thrust(config) => {
                            config.reference_mass_kg - config.propulsion.total_fuel_mass()
                        }
                    };
                    let dynamics = Self::prepare_compiled_dynamics(
                        model_spec.clone(),
                        environment.cloned(),
                        perturbations.to_vec(),
                        vec![force],
                        state_layout,
                    )?;
                    commands.push(PreparedRuntimeCommand::Finite(PreparedFiniteRuntime {
                        command_index,
                        trigger: Self::prepare_trigger(&finite_burn.trigger, environment)?,
                        duration: Self::prepare_finite_burn_duration(
                            &finite_burn.duration,
                            environment,
                        )?,
                        dynamics,
                        dry_mass_kg,
                    }));
                }
            }
        }
        Ok(PreparedExecutionPlan::new(commands))
    }

    fn assemble(
        parts: PreparedRequestParts,
        dynamics: PreparedDynamics<'a>,
        execution_plan: PreparedExecutionPlan,
    ) -> Self {
        let PreparedRequestParts {
            y0,
            state_layout: _,
            t_eval,
            integrator,
            event,
            event_options,
            diagnostics,
            output_sampling,
            maneuver_plan: _,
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
            output_sampling,
            execution_plan,
            epoch_et,
            origin,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        ManeuverOutcomeStatus, PreparedBurnTrigger, PreparedRuntimeCommand, PropagationService,
        SharedPropagationContext, should_resample_maneuver_output_to_grid,
    };
    use crate::{
        environment::bodies::BodyRegistry,
        runtime::context::Context,
        dynamics::cr3bp::Cr3bpDynamicSystem,
        dynamics::dynamics::{PerturbationTransform, context::UnitSystem},
        runtime::errors::{LeibnizError, LeibnizResult},
        environment::frames::{Frame, FrameOrigin},
        dynamics::integrators::{IntegratorConfig, IntegratorMethod},
        dynamics::maneuvers::{
            BurnFrame, BurnTrigger, EventCondition, EventTrigger, FiniteBurnDuration,
            FiniteBurnSpec, FixedGuidance, FrameOriginRef, FrameReference, ManeuverCommand,
            types::{ImpulsiveBurnSpec, ManeuverPlan},
        },
        math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        dynamics::propagation::{
            EventOptions, OutputSampling,
            diagnostics::DiagnosticsOptions,
            options::PropagationOptions,
            request::{NativeEventConfig, PropagationRequest},
        },
        mission::scenario::{
            AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl,
            PerturbationSpec, ScenarioSpec, SrpPerturbationDecl,
        },
        mission::spacecraft::{
            FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft, SpacecraftState,
            ThrusterSpec, TimeTag,
        },
        environment::spice::SpiceBackend,
        runtime::state_layout::StateLayout,
        dynamics::trajectory::{Trajectory, TrajectoryMetadata},
    };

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
        translational_spacecraft()
            .with_propulsion(
                PropulsionSystem::new(
                    vec![FuelTank::new("main", 10.0).expect("fuel tank should build")],
                    vec![
                        ThrusterSpec::new("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2000.0, 200.0)
                            .expect("thruster should build"),
                    ],
                    vec![0],
                )
                .expect("propulsion system should build"),
            )
            .expect("spacecraft should accept propulsion")
    }

    fn inertial_translational_state() -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("translational state should build")
    }

    fn srp_two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("srp scenario should build")
    }

    fn drag_two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("drag scenario should build")
    }

    fn hamiltonian_request(system: &PolynomialSystem, t_eval: Vec<f64>) -> PropagationRequest {
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Hamiltonian {
                    jac_h: system.jac_h.clone(),
                    clmo: system.clmo.clone(),
                },
                "CANONICAL",
                None,
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("explicit hamiltonian scenario should build"),
            translational_spacecraft(),
            state,
            propagation_options(t_eval),
            ManeuverPlan::default(),
        )
        .expect("explicit hamiltonian request should build")
    }

    fn shared_hamiltonian_context(system: &PolynomialSystem) -> SharedPropagationContext {
        let model = crate::dynamics::dynamics::hamiltonian::HamiltonianModel::from_runtime_parts(
            system.jac_h.clone(),
            system.clmo.clone(),
        )
        .expect("hamiltonian model should build");
        SharedPropagationContext::from_registered_model(&model).expect(
            "registered hamiltonian model should produce a model-only shared propagation context",
        )
    }

    fn finite_burn_plan(thruster_name: &str, duration: FiniteBurnDuration) -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![(thruster_name.to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration,
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
        })])
        .expect("finite burn plan should build")
        .into_inner()
    }

    fn impulsive_plan(burns: Vec<ImpulsiveBurnSpec>) -> ManeuverPlan {
        ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
            .expect("impulsive maneuver plan should build")
            .into_inner()
    }

    #[test]
    fn maneuver_plan_overlap_fails_before_prepare_or_run() {
        let err = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(FiniteBurnSpec {
                thruster_throttles: vec![("main".into(), 1.0)],
                trigger: BurnTrigger::Epoch(60.0),
                duration: FiniteBurnDuration::FixedSeconds(120.0),
                frame: FrameReference::integration_origin(BurnFrame::Inertial),
                guidance: Arc::new(FixedGuidance {
                    direction: [0.0, 1.0, 0.0],
                    throttle: 1.0,
                }),
            }),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(100.0, [0.0, 0.05, 0.0])),
        ])
        .err()
        .expect("overlapping commands should fail during plan validation")
        .to_string();

        assert!(
            err.contains("overlaps an earlier active segment"),
            "unexpected overlap error: {err}"
        );
    }

    #[test]
    fn finite_burn_prepare_lowers_into_propagation_runtime_segments() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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

        assert_eq!(prepared.execution_plan.commands().len(), 1);
        let PreparedRuntimeCommand::Finite(finite) = &prepared.execution_plan.commands()[0] else {
            panic!("prepared runtime command should be finite");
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
    fn srp_prepare_promotes_runtime_state_to_translational_mass7() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            srp_two_body_scenario(),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("srp scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("srp request should prepare");

        assert_eq!(
            prepared.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(prepared.y0.len(), 7);
        assert_eq!(prepared.y0[6], 500.0);
    }

    #[test]
    fn drag_prepare_promotes_runtime_state_to_translational_mass7() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            drag_two_body_scenario(),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("drag scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("drag request should prepare");

        assert_eq!(
            prepared.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(prepared.y0.len(), 7);
        assert_eq!(prepared.y0[6], 500.0);
    }

    #[test]
    fn shared_context_hamiltonian_prepare_runs_through_prepared_boundary() {
        let system = harmonic_oscillator_system();
        let response = PropagationService::prepare_with_shared_context(
            hamiltonian_request(&system, vec![0.0, 0.1]),
            shared_hamiltonian_context(&system),
        )
        .and_then(PropagationService::run)
        .expect("shared-context Hamiltonian propagation should succeed");
        let (q0, p0) = final_q0_p0(&response);

        assert!((q0 - 0.9950041652780258).abs() < 1e-6);
        assert!((p0 + 0.09983341664682815).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
        assert!(response.trajectory.metadata().epoch_et.is_none());
    }

    #[test]
    fn scenario_hamiltonian_path_uses_shared_boundary_and_keeps_opaque_history() {
        let system = harmonic_oscillator_system();
        let shared_response = PropagationService::prepare_with_shared_context(
            hamiltonian_request(&system, vec![0.0, 0.1]),
            shared_hamiltonian_context(&system),
        )
        .and_then(PropagationService::run)
        .expect("shared-context Hamiltonian propagation should succeed");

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
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let spec_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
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

        let (shared_q0, shared_p0) = final_q0_p0(&shared_response);
        let (spec_q0, spec_p0) = final_q0_p0(&spec_response);
        assert!((shared_q0 - spec_q0).abs() < 1e-12);
        assert!((shared_p0 - spec_p0).abs() < 1e-12);

        // Both trajectories should have matching data
        assert_eq!(
            shared_response.trajectory.n_points(),
            spec_response.trajectory.n_points()
        );
        assert_eq!(
            shared_response.trajectory.dim(),
            spec_response.trajectory.dim()
        );
        assert_eq!(
            shared_response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );
        assert_eq!(
            spec_response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );

        let materialized_state = spec_response
            .trajectory
            .state_at(0.05)
            .expect("hamiltonian history should materialize explicit canonical coordinates");
        assert_eq!(materialized_state.state_layout(), StateLayout::Hamiltonian6);
        let (q, p) = materialized_state
            .hamiltonian_coordinates()
            .expect("typed Hamiltonian state should expose q/p coordinates");
        assert!(q.iter().all(|value| value.is_finite()));
        assert!(p.iter().all(|value| value.is_finite()));

        let resampled = spec_response
            .trajectory
            .sample_at(&[0.0, 0.05, 0.1])
            .expect("resampling should preserve canonical trajectory ownership");
        assert_eq!(resampled.metadata().state_layout, StateLayout::Hamiltonian6);
    }

    #[test]
    fn scenario_hamiltonian_request_rejects_maneuver_plan_before_prepare_with_context() {
        let system = harmonic_oscillator_system();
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
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let trigger = EventTrigger {
            condition: EventCondition::TrueAnomaly { angle_deg: 45.0 },
            occurrence: 1,
            window: None,
            offset: 0.0,
        };
        let maneuver_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(trigger, [0.0, 0.01, 0.0], BurnFrame::Inertial),
        )])
        .expect("maneuver plan should validate")
        .into_inner();
        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("hamiltonian propagation options should build"),
            maneuver_plan,
        ) {
            Ok(_) => {
                panic!("Hamiltonian request should reject maneuver plans before preparation")
            }
            Err(err) => err.to_string(),
        };

        assert!(err.contains("translational initial_state layout"));
    }

    #[test]
    fn scenario_hamiltonian_path_uses_canonical_origin_when_body_metadata_is_opaque() {
        let system = harmonic_oscillator_system();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            "CANONICAL",
            None,
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect("scenario-backed Hamiltonian dynamics should validate");
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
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

        let response = PropagationService::propagate(request, ctx)
            .expect("scenario Hamiltonian propagation should succeed");

        assert_eq!(
            response.trajectory.frame().origin,
            FrameOrigin::Opaque("CANONICAL".into())
        );
        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );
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
            StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Cr3bp {
                    system: Cr3bpDynamicSystem::named("earth_moon")
                        .expect("earth_moon should resolve"),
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
            crate::environment::frames::FrameOrigin::SystemBarycenter { .. }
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
            StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Cr3bp {
                    system: Cr3bpDynamicSystem::named("earth_moon")
                        .expect("earth_moon should resolve"),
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
            crate::environment::frames::FrameOrigin::SystemBarycenter {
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
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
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

        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 0.25, 0.5], ctx)
                .expect("scenario should resolve");

        assert!(matches!(
            shared_context
                .require_environment("cr3bp scenario should expose a resolved environment")
                .expect("cr3bp scenario should expose a resolved environment")
                .dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::Cr3bp { .. }
        ));
        let earth_moon =
            crate::dynamics::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        let model_spec = shared_context.model_spec().clone();
        match model_spec {
            crate::dynamics::dynamics::ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - earth_moon.mu).abs() < 1.0e-12);
                let scaling = scaling.expect("named-system cr3bp should preserve scaling");
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            _ => panic!("expected cr3bp model spec"),
        }
    }

    #[test]
    fn hamiltonian_scenario_resolution_uses_declared_model_spec() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let system = harmonic_oscillator_system();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h.clone(),
                clmo: system.clmo.clone(),
            },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("Hamiltonian scenario should build");

        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 0.25, 0.5], ctx)
                .expect("Hamiltonian scenario should resolve");

        assert!(matches!(
            shared_context
                .require_environment("hamiltonian scenario should expose a resolved environment")
                .expect("hamiltonian scenario should expose a resolved environment")
                .dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::None
        ));
        let model_spec = shared_context.model_spec().clone();
        match model_spec {
            crate::dynamics::dynamics::ModelSpec::Hamiltonian { jac_h, clmo } => {
                assert_eq!(jac_h, system.jac_h);
                assert_eq!(clmo, system.clmo);
            }
            _ => panic!("expected Hamiltonian model spec"),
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
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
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
            })],
        )
        .expect("cr3bp scenario should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Translational6,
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
            crate::dynamics::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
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
                DynamicsSpec::TwoBody,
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
                DynamicsSpec::TwoBody,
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
            materialized.state_layout(),
            crate::runtime::state_layout::StateLayout::Translational6
        );
        assert_eq!(materialized.to_state_vector(), interpolated.states_flat());
    }

    #[test]
    fn scenario_backed_request_uses_current_scenario_for_metadata() {
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
            DynamicsSpec::TwoBody,
            "J2000",
            Some(123.0),
            Some(BodyId::new("moon").expect("body id should build")),
            vec![BodyId::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("updated scenario should build");
        let updated_state = crate::mission::spacecraft::SpacecraftState::from_state_vector(
            crate::mission::spacecraft::TimeTag::EphemerisTime(123.0),
            crate::mission::spacecraft::FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("updated state should build");
        let (spacecraft, _initial_state, _scenario, maneuver_plan, options) = request.into_parts();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            updated_scenario,
            spacecraft,
            updated_state,
            options,
            maneuver_plan,
        )
        .expect("updated scenario request should rebuild");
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
            crate::environment::frames::FrameOrigin::CentralBody("moon".into())
        );
    }

    #[test]
    fn maneuver_propagation_resamples_to_requested_output_grid() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("maneuver propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 4);
        assert_eq!(response.trajectory.times(), [0.0, 120.0, 240.0, 360.0]);
        assert_eq!(
            response
                .maneuver_report
                .expect("maneuver propagation should report execution")
                .outcomes[0]
                .executed_epoch_et,
            Some(180.0)
        );
    }

    #[test]
    fn maneuver_propagation_can_preserve_runtime_samples_via_output_policy() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0])
                .with_output_sampling(OutputSampling::RuntimeAcceptedSteps),
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("maneuver propagation should succeed");

        assert!(
            response.trajectory.n_points() > 4,
            "runtime-sample output policy should preserve maneuver-generated history"
        );
        assert!(
            response
                .trajectory
                .times()
                .iter()
                .any(|time| (*time - 180.0).abs() <= 1.0e-9),
            "runtime-sample output policy should preserve the maneuver epoch"
        );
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
                DynamicsSpec::TwoBody,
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
                StateLayout::Translational6,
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
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(first_epoch));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(second_epoch));
        assert!((report.executed_delta_v_mps - 100.0).abs() < 1.0e-9);
    }

    #[test]
    fn maneuver_report_preserves_declaration_order_for_fixed_and_event_commands() {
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
                DynamicsSpec::TwoBody,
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
                StateLayout::Translational6,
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
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.02, 0.0])),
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
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[0].scheduled_epoch_et, Some(60.0));
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(60.0));
        let event_epoch = report.outcomes[1]
            .executed_epoch_et
            .expect("event-triggered command should execute");
        assert!(event_epoch > 60.0);
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(60.0));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(event_epoch));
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
                DynamicsSpec::TwoBody,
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
                StateLayout::Translational6,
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
        assert_eq!(report.outcomes[0].executed_epoch_et, None);
        assert_eq!(report.outcomes[1].executed_epoch_et, None);
    }

    #[test]
    fn declaration_order_skips_fixed_epoch_commands_after_late_event_resolution() {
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
                DynamicsSpec::TwoBody,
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
                StateLayout::Translational6,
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
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.02, 0.0])),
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
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Skipped);
        assert_eq!(report.outcomes[1].scheduled_epoch_et, Some(60.0));
        let first_epoch = report.outcomes[0]
            .executed_epoch_et
            .expect("event-triggered command should execute");
        assert!(
            first_epoch > 60.0,
            "event-triggered command should resolve after the later fixed epoch"
        );
        assert_eq!(report.outcomes[1].executed_epoch_et, None);
    }

    #[test]
    fn maneuvered_runs_preserve_step_counts_on_trajectory_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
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
        let trajectory = Trajectory::new_internal(
            vec![0.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0],
            3,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Arbitrary,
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
                frame: FrameReference::integration_origin(BurnFrame::Inertial),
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
                DynamicsSpec::TwoBody,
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
        let report = response
            .maneuver_report
            .expect("mixed maneuver propagation should expose the canonical maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(0.0));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(60.0));
    }

    #[test]
    fn finite_burn_plan_augments_state_and_surfaces_thrust_derivatives() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
                DynamicsSpec::TwoBody,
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

        assert_eq!(final_state.state_layout(), StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg().expect("mass state should be present") < 500.0,
            "finite burn should consume propellant, got {:?}",
            final_state.mass_kg()
        );
    }

    #[test]
    fn finite_burn_vnb_guidance_is_rotated_into_inertial_frame() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![("main".to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration: FiniteBurnDuration::FixedSeconds(60.0),
            frame: FrameReference::integration_origin(BurnFrame::Vnb),
            guidance: Arc::new(FixedGuidance {
                direction: [1.0, 0.0, 0.0],
                throttle: 1.0,
            }),
        })])
        .expect("finite burn plan should build")
        .into_inner();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
            plan,
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let derivatives = response
            .trajectory
            .derivatives_flat()
            .expect("finite burn trajectory should carry derivatives");
        let expected_gravity_x = -398600.4418 / (6678.0 * 6678.0);

        assert!(
            (derivatives[3] - expected_gravity_x).abs() < 1.0e-8,
            "VNB-aligned finite thrust should preserve the baseline radial gravity term, got {}",
            derivatives[3],
        );
        assert!(
            derivatives[4] > 0.003,
            "VNB-aligned finite thrust should accelerate along inertial velocity, got {}",
            derivatives[4]
        );
    }

    #[test]
    fn finite_burn_with_unknown_thruster_name_is_rejected() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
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
                DynamicsSpec::TwoBody,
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

        assert_eq!(final_state.state_layout(), StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg().expect("mass state should be present") <= 490.0 + 1.0e-6,
            "until-depletion burn should stop at dry mass, got {:?}",
            final_state.mass_kg()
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
        assert!(
            prepared
                .dynamics
                .environment
                .as_ref()
                .and_then(|environment| environment.nbody_ephemeris())
                .is_some()
        );
        assert_eq!(prepared.y0.len(), 6);
    }

    #[test]
    fn resolved_environment_propagation_runs_through_the_same_service_contract() {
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
        let shared_context = SharedPropagationContext::from_scenario(
            request.scenario_spec().as_ref(),
            &inputs.t_eval,
            ctx,
        )
        .expect("scenario should resolve");

        let response = PropagationService::prepare_with_shared_context(request, shared_context)
            .and_then(PropagationService::run)
            .expect("pre-resolved propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
    }

    #[test]
    fn scenario_backed_nbody_prepare_resolves_named_body_soi_and_frame_origin_runtime() {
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
            ManeuverPlan::new(vec![ManeuverCommand::Impulsive({
                let mut burn = ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::SoiEntry {
                            body: crate::dynamics::maneuvers::EventBodyRef::name("moon"),
                        },
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Vnb,
                );
                burn.frame = crate::dynamics::maneuvers::FrameReference {
                    basis: BurnFrame::Vnb,
                    origin: crate::dynamics::maneuvers::FrameOriginRef::Body("moon".into()),
                };
                burn
            })])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");
        let moon = BodyId::new("moon").expect("body id should build");
        let moon_position = environment
            .body_provider(&moon)
            .expect("prepared environment should expose moon provider")
            .position_at(0.0);
        let moon_soi = environment
            .soi_radius_km(&moon)
            .expect("prepared environment should expose moon SOI");

        let PreparedRuntimeCommand::Impulsive(impulsive) = &prepared.execution_plan.commands()[0]
        else {
            panic!("prepared runtime command should be impulsive");
        };
        let PreparedBurnTrigger::Event(trigger) = &impulsive.trigger else {
            panic!("prepared runtime command should keep an event trigger");
        };
        let mut soi_entry = crate::dynamics::maneuvers::event_conditions::build_event_fn(&trigger.condition)
            .expect("prepared SOI-entry trigger should build");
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
        .expect("prepared SOI-entry trigger should evaluate outside the SOI");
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
        .expect("prepared SOI-entry trigger should evaluate inside the SOI");
        assert!(outside_value > 0.0);
        assert!(inside_value < 0.0);

        let moon_origin = crate::dynamics::maneuvers::event_conditions::resolve_frame_origin(
            &impulsive.frame_resolver,
            &[
                moon_position[0] + moon_soi + 5.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
            0.0,
        );
        assert_eq!(moon_origin[0], moon_position[0]);
        assert_eq!(moon_origin[1], moon_position[1]);
        assert_eq!(moon_origin[2], moon_position[2]);
    }

    #[test]
    fn scenario_backed_prepare_enriches_runtime_for_named_event_and_frame_origin_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let moon = BodyId::new("moon").expect("body id should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("two-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::new(vec![ManeuverCommand::Impulsive({
                let mut burn = ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::SoiEntry {
                            body: crate::dynamics::maneuvers::EventBodyRef::name("moon"),
                        },
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Vnb,
                );
                burn.frame = FrameReference {
                    basis: BurnFrame::Vnb,
                    origin: FrameOriginRef::Body("moon".into()),
                };
                burn
            })])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("two-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("named maneuver runtime should prepare through environment resolution");
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");

        assert!(environment.body_provider(&moon).is_some());
        assert!(environment.soi_radius_km(&moon).is_some());
    }

    #[test]
    fn scenario_backed_nbody_prepare_resolves_symbolic_eclipse_runtime() {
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
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");
        let moon = BodyId::new("moon").expect("body id should build");
        let sun = BodyId::new("sun").expect("body id should build");
        let moon_position = environment
            .body_provider(&moon)
            .expect("prepared environment should expose moon provider")
            .position_at(0.0);
        let sun_position = environment
            .body_provider(&sun)
            .expect("prepared environment should expose sun provider")
            .position_at(0.0);
        let occulting_radius = environment
            .resolved_body(&moon)
            .expect("prepared environment should expose moon metadata")
            .radius_km;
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

        let prepared_entry = crate::dynamics::maneuvers::event_conditions::prepare_event_condition(
            &crate::dynamics::maneuvers::types::EventCondition::EclipseEntry {
                occulting_body: crate::dynamics::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::dynamics::maneuvers::types::EventBodyRef::name("sun"),
            },
            Some(environment),
        )
        .expect("prepared eclipse-entry trigger should resolve");
        let mut eclipse_entry = crate::dynamics::maneuvers::event_conditions::build_event_fn(&prepared_entry)
            .expect("prepared eclipse-entry trigger should build");
        let entry_value = (eclipse_entry.func)(0.0, &spacecraft_state)
            .expect("prepared eclipse-entry trigger should evaluate");
        assert!(entry_value.is_finite());

        let prepared_exit = crate::dynamics::maneuvers::event_conditions::prepare_event_condition(
            &crate::dynamics::maneuvers::types::EventCondition::EclipseExit {
                occulting_body: crate::dynamics::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::dynamics::maneuvers::types::EventBodyRef::name("sun"),
            },
            Some(environment),
        )
        .expect("prepared eclipse-exit trigger should resolve");
        let mut eclipse_exit = crate::dynamics::maneuvers::event_conditions::build_event_fn(&prepared_exit)
            .expect("prepared eclipse-exit trigger should build");
        let exit_value = (eclipse_exit.func)(0.0, &spacecraft_state)
            .expect("prepared eclipse-exit trigger should evaluate");
        assert!(exit_value.is_finite());
    }

    #[test]
    fn registered_model_analysis_uses_supplied_environment_for_central_body_frames() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("two-body scenario should build");
        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 30.0, 60.0], ctx)
                .expect("scenario should resolve");
        let model = crate::dynamics::dynamics::two_body::TwoBody::new(398600.4418);
        let mut burn = ImpulsiveBurnSpec::new(30.0, [0.0, 0.01, 0.0]);
        burn.frame = FrameReference::new(BurnFrame::Lvlh, FrameOriginRef::CentralBody);
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(burn)])
            .expect("analysis maneuver plan should validate")
            .into_inner();

        let response = PropagationService::propagate_registered_model_analysis(
            &model,
            &[6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            &plan,
            vec![0.0, 30.0, 60.0],
            integrator_config(),
            shared_context.clone(),
        )
        .expect("registered-model analysis should honor the supplied environment");

        let report = response
            .maneuver_report
            .expect("registered-model analysis should emit a maneuver report");
        assert_eq!(report.outcomes.len(), 1);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
    }

    #[test]
    fn propagation_service_architecture_surface_is_canonical() {
        let source = include_str!("service.rs");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("service source should contain production code before tests");

        assert!(
            production_surface.contains("pub fn propagate("),
            "propagation service should expose the canonical propagate entrypoint"
        );
        assert!(
            production_surface.contains("pub fn prepare_with_context("),
            "propagation service should expose the canonical prepare_with_context entrypoint"
        );
        assert!(
            production_surface.contains("pub fn run("),
            "propagation service should expose the canonical run entrypoint"
        );
        assert!(
            !production_surface.contains("pub(crate) fn prepare_with_model_spec("),
            "explicit model-spec preparation should not stay on the public service surface"
        );
        assert!(
            !production_surface.contains("pub(crate) fn propagate_with_model_spec("),
            "explicit model-spec execution should not stay on the public service surface"
        );
        assert!(
            !production_surface.contains("pub(crate) fn propagate_with_resolved_environment("),
            "resolved-environment execution should not stay on the public service surface"
        );
        assert!(
            !production_surface.contains("pub(crate) fn execute_resolved_request("),
            "resolved-environment execution should stay internal to the propagation component"
        );
        assert!(
            !production_surface.contains("pub(crate) fn resolve_scenario("),
            "scenario resolution should stay internal to the propagation component"
        );
        assert!(
            !production_surface.contains("fn analysis_environment("),
            "registered-model analysis should not synthesize a resolved environment"
        );
        assert!(
            !production_surface
                .contains("SharedPropagationContext::from_registered_model_analysis("),
            "registered-model analysis should not route through a synthetic shared environment seam"
        );
        assert!(
            production_surface.contains("struct PropagationContext"),
            "request-local propagation preparation should be encapsulated in a local PropagationContext"
        );
        assert!(
            production_surface.contains("PropagationContext::from_request("),
            "single-request preparation should lower into a local PropagationContext before building PreparedPropagation"
        );
        assert!(
            production_surface.contains("PropagationContext::from_registered_model_analysis("),
            "registered-model analysis should lower into the same local PropagationContext path"
        );
    }
}
