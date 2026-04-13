use std::sync::Arc;

use super::{
    SharedPropagationContext,
    event_dispatch::{EventAction, EventDispatcher, segment_output_grid},
    events::EventLocator,
    finite_burn::{
        FiniteBurnExecutor, FiniteBurnSegment, PreparedFiniteBurnDuration, PreparedFiniteGuidance,
        PreparedFiniteRuntime,
    },
    request::PropagationRequest,
    response::{EventRecord, IntegrationSegment, ResponseBuilder, build_maneuver_report},
};
use crate::{
    analysis::observability::run_observed,
    dynamics::{
        dynamics::{
            DynamicsRequest, ManeuverForceSpec, ModelSpec, PreparedDynamics, PropagationDynamics,
            cache::CacheStats,
            context::StateLayout,
            perturbations::{AccelDiagnostics, PerturbationConfig},
            prepare_dynamics,
            providers::{BodyQuery, EnvironmentQuery, ProviderCacheStats, ProviderQuery},
        },
        integrators::{IntegratorConfig, IntegratorMethod, validate_steps, validate_tol},
        maneuvers::{
            event_conditions::{
                PreparedEventCondition, PreparedFrameResolver, prepare_frame_resolver,
            },
            event_search::find_nth_event,
            guidance::SharedGuidanceLaw,
            segment::{apply_dv, propagate_segment, resolve_burn_origin, resolve_dv},
            types::{ManeuverCommand, ManeuverPlan},
        },
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::FrameOrigin,
    runtime::{
        context::Context,
        errors::LeibnizResult,
        validation::{Validatable, Validated, require_all_finite},
    },
};

// ── Public types ────────────────────────────────────────────────────────────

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

// Architecture decision: enrich ManeuverOutcome with computed properties
// per cleanup.md section 1 (anemic model enrichment).
impl ManeuverOutcome {
    /// Whether this maneuver was actually executed.
    pub fn is_executed(&self) -> bool {
        self.status == ManeuverOutcomeStatus::Executed
    }

    /// Total delta-v magnitude in m/s, computed from the delta-v vector.
    /// Returns `None` for finite burns (which track delta-v differently)
    /// or unexecuted maneuvers.
    pub fn total_delta_v_magnitude(&self) -> Option<f64> {
        self.delta_v_mps.map(crate::math::numerics::math::norm3)
    }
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

// ── Internal command types ──────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum PreparedCommandOutcome {
    ImpulsiveExecuted {
        burn: crate::dynamics::maneuvers::types::ImpulsiveBurnSpec,
        epoch: f64,
    },
    FiniteExecuted(FiniteBurnSegment),
    Unresolved {
        message: Option<String>,
    },
    Skipped {
        message: Option<String>,
    },
}

#[derive(Clone)]
pub(crate) enum PreparedBurnTrigger {
    Epoch(f64),
    Event(PreparedEventTrigger),
}

#[derive(Clone)]
pub(crate) struct PreparedEventTrigger {
    pub(crate) condition: PreparedEventCondition,
    pub(crate) occurrence: u32,
    pub(crate) window: Option<[f64; 2]>,
    pub(crate) offset: f64,
}

pub(crate) struct PreparedImpulsiveRuntime {
    pub(crate) command_index: usize,
    pub(crate) burn: crate::dynamics::maneuvers::types::ImpulsiveBurnSpec,
    pub(crate) trigger: PreparedBurnTrigger,
    pub(crate) frame_resolver: PreparedFrameResolver,
}

pub(crate) enum PreparedRuntimeCommand {
    Impulsive(PreparedImpulsiveRuntime),
    Finite(PreparedFiniteRuntime),
}

impl PreparedRuntimeCommand {
    pub(crate) fn command_index(&self) -> usize {
        match self {
            Self::Impulsive(command) => command.command_index,
            Self::Finite(command) => command.command_index,
        }
    }

    pub(crate) fn trigger(&self) -> &PreparedBurnTrigger {
        match self {
            Self::Impulsive(command) => &command.trigger,
            Self::Finite(command) => &command.trigger,
        }
    }
}

pub(crate) struct PreparedExecutionPlan {
    commands: Vec<PreparedRuntimeCommand>,
}

impl PreparedExecutionPlan {
    pub(crate) fn new(commands: Vec<PreparedRuntimeCommand>) -> Self {
        Self { commands }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    pub(crate) fn commands(&self) -> &[PreparedRuntimeCommand] {
        &self.commands
    }
}

#[derive(Debug, Clone)]
pub(crate) enum PreparedFrameOrigin {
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

    pub(crate) fn into_frame_origin(self) -> FrameOrigin {
        match self {
            Self::Fixed(origin) => origin,
        }
    }
}

// ── PropagationService ──────────────────────────────────────────────────────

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

    /// Coordination-only entry point. Orchestrates the integration loop,
    /// delegating to EventDispatcher, FiniteBurnExecutor, ResponseBuilder.
    fn run_prepared(prepared: PreparedPropagation<'_>) -> LeibnizResult<PropagationResponse> {
        run_observed("propagation.run", || {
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
            let steps = steps_per_segment.max(2);
            let coast_dynamics = dynamics.model.as_ref();
            let locators: Vec<EventLocator> = event.into_iter().collect();
            let dispatcher = EventDispatcher::new(locators, event_options);
            let mut builder = ResponseBuilder::new();

            // Execute the command queue (coast/burn orchestration)
            let command_outcomes = execute_command_queue(
                &execution_plan,
                coast_dynamics,
                y0,
                &t_eval,
                [t_start, t_end],
                integrator,
                steps,
                &dispatcher,
                &mut builder,
            )?;

            // Build maneuver report
            if !execution_plan.is_empty() {
                builder
                    .set_maneuver_report(build_maneuver_report(&execution_plan, &command_outcomes));
            }

            // Collect diagnostics
            if diagnostics.return_accel_diagnostics {
                if let Some(stitched) = stitch_for_diagnostics(builder.segments()) {
                    if let Some(diag) = super::diagnostics::collect_requested_accel_diagnostics(
                        diagnostics,
                        &stitched,
                        dynamics.model.as_ref(),
                    ) {
                        builder.set_diagnostics(diag);
                    }
                }
            }

            // Build metadata, frame, and assemble response
            let ctx = dynamics.model.context();
            let metadata = TrajectoryMetadata {
                epoch_et,
                state_layout: ctx.state_layout,
                accepted_steps: 0,
                rejected_steps: 0,
            };
            let frame = super::response::build_frame_from_context(&ctx, origin);
            let mut response = builder.build(metadata, frame, ctx.units)?;

            if matches!(
                output_sampling,
                crate::dynamics::propagation::options::OutputSampling::RequestedGrid
            ) && super::response::should_resample_maneuver_output_to_grid(
                &response.trajectory,
                &t_eval,
            ) {
                response.trajectory = response.trajectory.sample_at(&t_eval)?;
            }
            response.provider_cache_stats = dynamics
                .environment
                .as_ref()
                .map(|env| env.cache_stats())
                .unwrap_or_default();
            Ok(response)
        })
    }
}

// ── Command queue execution ─────────────────────────────────────────────────

/// Execute the maneuver command queue, orchestrating coast segments,
/// impulsive burns, and finite burns. Returns per-command outcomes.
fn execute_command_queue(
    execution_plan: &PreparedExecutionPlan,
    coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    y0: Vec<f64>,
    t_eval: &[f64],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps: usize,
    dispatcher: &EventDispatcher,
    builder: &mut ResponseBuilder,
) -> LeibnizResult<Vec<PreparedCommandOutcome>> {
    let [t_start, t_end] = t_span;
    let mut current_state = y0;
    let mut current_time = t_start;
    let mut next_segment_index = 0usize;
    let mut terminal_hit = false;
    let mut command_outcomes: Vec<Option<PreparedCommandOutcome>> =
        vec![None; execution_plan.commands().len()];

    // Build command queue
    let mut queue = Vec::with_capacity(execution_plan.commands().len());
    for command in execution_plan.commands() {
        let ci = command.command_index();
        match command.trigger() {
            PreparedBurnTrigger::Epoch(epoch)
                if *epoch >= t_start - 1e-12 && *epoch <= t_end + 1e-12 =>
            {
                queue.push(QueueEntry::Epoch {
                    command_index: ci,
                    epoch: *epoch,
                    command,
                });
            }
            PreparedBurnTrigger::Epoch(_) => {
                command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                    message: Some(
                        "epoch-triggered maneuver lies outside the requested propagation span"
                            .into(),
                    ),
                });
            }
            PreparedBurnTrigger::Event(_) => {
                queue.push(QueueEntry::Event {
                    command_index: ci,
                    command,
                });
            }
        }
    }

    for entry in queue {
        let ci = entry.command_index();
        if current_time >= t_end - 1e-12 || terminal_hit {
            let msg = if terminal_hit {
                "propagation stopped at a terminal event before the maneuver command could execute"
            } else {
                "propagation ended before the maneuver command could execute"
            };
            command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                message: Some(msg.into()),
            });
            continue;
        }

        let command = entry.command();
        let start_time = match resolve_command_start(
            &entry,
            command,
            coast_dynamics,
            &mut current_state,
            &mut current_time,
            t_end,
            t_eval,
            integrator,
            steps,
            dispatcher,
            builder,
            &mut next_segment_index,
            &mut terminal_hit,
            &mut command_outcomes,
        )? {
            Some(t) => t,
            None => continue, // command was skipped/unresolved
        };

        // Execute the maneuver
        match command {
            PreparedRuntimeCommand::Impulsive(imp) => {
                let origin = resolve_burn_origin(
                    &imp.frame_resolver,
                    &current_state,
                    start_time,
                    &imp.burn.frame,
                )?;
                let dv = resolve_dv(&current_state, &imp.burn.delta_v, &imp.burn.frame, &origin);
                apply_dv(&mut current_state, &dv);
                command_outcomes[ci] = Some(PreparedCommandOutcome::ImpulsiveExecuted {
                    burn: imp.burn.clone(),
                    epoch: start_time,
                });
            }
            PreparedRuntimeCommand::Finite(fin) => {
                let executor = FiniteBurnExecutor::new(fin, &fin.guidance, &integrator);
                let executed =
                    executor.execute(&current_state, current_time, fin.dynamics.model.as_ref())?;
                let n = executed.result.times.len();
                let dim = executed.result.dim;
                let final_state = if n > 0 && executed.result.states_flat.len() >= n * dim {
                    executed.result.states_flat[(n - 1) * dim..n * dim].to_vec()
                } else {
                    current_state.clone()
                };
                builder.push_segment(IntegrationSegment {
                    result: executed.result.clone(),
                    segment_index: next_segment_index,
                    is_burn_segment: true,
                });
                next_segment_index += 1;
                current_state = final_state;
                current_time = executed.end_epoch;
                command_outcomes[ci] = Some(PreparedCommandOutcome::FiniteExecuted(executed));
            }
        }
    }

    // Final coast segment
    if current_time < t_end - 1e-12 && !terminal_hit {
        coast_to(
            coast_dynamics,
            &current_state,
            current_time,
            t_end,
            t_eval,
            integrator,
            steps,
            dispatcher,
            builder,
            &mut next_segment_index,
        )?;
    }

    Ok(command_outcomes
        .into_iter()
        .enumerate()
        .map(|(ci, o)| {
            o.unwrap_or(PreparedCommandOutcome::Skipped {
                message: Some(format!(
                    "maneuver command {ci} did not record an execution outcome"
                )),
            })
        })
        .collect())
}

/// Resolve the start time for a command: coast to the appropriate epoch
/// or search for an event trigger. Returns `Some(start_time)` on success,
/// `None` if the command was skipped/unresolved (outcome already recorded).
#[allow(clippy::too_many_arguments)]
fn resolve_command_start<'a>(
    entry: &QueueEntry<'a>,
    command: &PreparedRuntimeCommand,
    coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    current_state: &mut Vec<f64>,
    current_time: &mut f64,
    t_end: f64,
    t_eval: &[f64],
    integrator: IntegratorConfig,
    steps: usize,
    dispatcher: &EventDispatcher,
    builder: &mut ResponseBuilder,
    next_segment_index: &mut usize,
    terminal_hit: &mut bool,
    command_outcomes: &mut [Option<PreparedCommandOutcome>],
) -> LeibnizResult<Option<f64>> {
    let ci = entry.command_index();
    match entry {
        QueueEntry::Epoch { epoch, .. } => {
            if *epoch < *current_time - 1e-12 {
                command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                    message: Some(format!(
                        "maneuver command {ci} fixed epoch {epoch} fell before the current execution time {}",
                        *current_time
                    )),
                });
                return Ok(None);
            }
            let (state, time, stopped) = coast_to(
                coast_dynamics,
                current_state,
                *current_time,
                *epoch,
                t_eval,
                integrator,
                steps,
                dispatcher,
                builder,
                next_segment_index,
            )?;
            *current_state = state;
            *current_time = time;
            if stopped {
                *terminal_hit = true;
                command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                    message: Some("propagation stopped at a terminal event before the maneuver command could execute".into()),
                });
                return Ok(None);
            }
            Ok(Some(*epoch))
        }
        QueueEntry::Event { .. } => {
            let PreparedBurnTrigger::Event(trigger) = command.trigger() else {
                unreachable!("event queue entries must carry event triggers")
            };
            let search_start = trigger
                .window
                .map(|w| w[0].max(*current_time))
                .unwrap_or(*current_time);
            let search_end = trigger.window.map(|w| w[1].min(t_end)).unwrap_or(t_end);
            if search_start >= search_end {
                command_outcomes[ci] = Some(PreparedCommandOutcome::Unresolved {
                    message: Some("event-triggered maneuver search window does not overlap the remaining propagation span".into()),
                });
                return Ok(None);
            }
            // Coast to search window start
            let (state, time, stopped) = coast_to(
                coast_dynamics,
                current_state,
                *current_time,
                search_start,
                t_eval,
                integrator,
                steps,
                dispatcher,
                builder,
                next_segment_index,
            )?;
            *current_state = state;
            *current_time = time;
            if stopped {
                *terminal_hit = true;
                command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                    message: Some("propagation stopped at a terminal event before the maneuver command could execute".into()),
                });
                return Ok(None);
            }
            // Search for the event
            let Some((event_time, _)) = find_nth_event(
                coast_dynamics,
                current_state,
                *current_time,
                search_end,
                &trigger.condition,
                trigger.occurrence,
                integrator,
                steps,
            )?
            else {
                command_outcomes[ci] = Some(PreparedCommandOutcome::Unresolved {
                    message: Some("event-triggered maneuver condition was not resolved within the search window".into()),
                });
                return Ok(None);
            };
            let offset_time = event_time + trigger.offset;
            if offset_time > search_end + 1e-12 || offset_time < *current_time - 1e-12 {
                command_outcomes[ci] = Some(PreparedCommandOutcome::Unresolved {
                    message: Some(
                        "event-triggered maneuver offset fell outside the valid execution window"
                            .into(),
                    ),
                });
                return Ok(None);
            }
            // Coast to the offset time
            let (state, time, stopped) = coast_to(
                coast_dynamics,
                current_state,
                *current_time,
                offset_time,
                t_eval,
                integrator,
                steps,
                dispatcher,
                builder,
                next_segment_index,
            )?;
            *current_state = state;
            *current_time = time;
            if stopped {
                *terminal_hit = true;
                command_outcomes[ci] = Some(PreparedCommandOutcome::Skipped {
                    message: Some("propagation stopped at a terminal event before the maneuver command could execute".into()),
                });
                return Ok(None);
            }
            Ok(Some(*current_time))
        }
    }
}

// ── Diagnostics helper ──────────────────────────────────────────────────────

/// Stitch segment results into a single IntegrationResult for diagnostics
/// sampling. Returns None if there are no segments.
fn stitch_for_diagnostics(
    segments: &[super::response::IntegrationSegment],
) -> Option<crate::dynamics::integrators::IntegrationResult> {
    if segments.is_empty() {
        return None;
    }
    let dim = segments[0].result.dim;
    let mut times: Vec<f64> = Vec::new();
    let mut states_flat: Vec<f64> = Vec::new();
    let mut derivatives_flat: Vec<f64> = Vec::new();
    let mut accepted_steps = 0usize;
    let mut rejected_steps = 0usize;

    for seg in segments {
        let r = &seg.result;
        let row_offset: usize = match (times.last().copied(), r.times.first().copied()) {
            (Some(prev), Some(curr)) if (curr - prev).abs() <= 1.0e-12 => {
                let state_start = states_flat.len().saturating_sub(dim);
                if r.states_flat.len() >= dim {
                    states_flat[state_start..].copy_from_slice(&r.states_flat[..dim]);
                }
                let deriv_start = derivatives_flat.len().saturating_sub(dim);
                if r.derivatives_flat.len() >= dim {
                    derivatives_flat[deriv_start..].copy_from_slice(&r.derivatives_flat[..dim]);
                }
                1
            }
            _ => 0,
        };
        if row_offset < r.times.len() {
            times.extend(r.times.iter().skip(row_offset));
            states_flat.extend(r.states_flat.iter().skip(row_offset * dim));
            derivatives_flat.extend(r.derivatives_flat.iter().skip(row_offset * dim));
        }
        accepted_steps += r.accepted_steps;
        rejected_steps += r.rejected_steps;
    }

    Some(crate::dynamics::integrators::IntegrationResult {
        dim,
        times,
        states_flat,
        derivatives_flat,
        internal_times: None,
        internal_states_flat: None,
        accepted_steps,
        rejected_steps,
        event_hit: false,
        event_time: None,
        event_state: None,
        event_edge: None,
        event_value: None,
    })
}

// ── Coast helper ────────────────────────────────────────────────────────────

/// Coast from `current_time` to `target_time`, tracking events via the
/// dispatcher's built-in integrator event detection. Records the resulting
/// segment into the builder.
///
/// Returns `(final_state, arrived_time, terminal_hit)`.
fn coast_to(
    coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    current_state: &[f64],
    current_time: f64,
    target_time: f64,
    requested_t_eval: &[f64],
    integrator: IntegratorConfig,
    steps: usize,
    dispatcher: &EventDispatcher,
    builder: &mut ResponseBuilder,
    next_segment_index: &mut usize,
) -> LeibnizResult<(Vec<f64>, f64, bool)> {
    if target_time - current_time <= 1.0e-14 {
        return Ok((current_state.to_vec(), current_time, false));
    }
    let segment_t_eval = segment_output_grid(requested_t_eval, current_time, target_time, steps);
    let mut event_fn = dispatcher.build_event_fn(coast_dynamics.dim())?;
    let options = dispatcher.options();
    let leg = propagate_segment(
        coast_dynamics,
        current_state,
        &segment_t_eval,
        integrator,
        event_fn.as_mut(),
        options,
    )?;
    let final_state = leg.final_state.clone();
    let terminal_hit = leg.event_hit && options.terminal;
    let arrived_time = if terminal_hit {
        leg.event_time.unwrap_or(target_time)
    } else {
        target_time
    };

    // Record event if detected
    if leg.event_hit {
        let direction = match leg.event_edge {
            Some(crate::dynamics::events::EventEdge::Rising) => 1,
            Some(crate::dynamics::events::EventEdge::Falling) => -1,
            _ => 0,
        };
        let action = if options.terminal {
            EventAction::Stop
        } else {
            EventAction::Continue
        };
        builder.push_event(EventRecord {
            event_index: 0,
            epoch_et: leg.event_time.unwrap_or(f64::NAN),
            state: leg.event_state.clone().unwrap_or_default(),
            direction,
            action_taken: action,
        });
    }

    let result = crate::dynamics::integrators::IntegrationResult {
        dim: leg.final_state.len(),
        times: leg.times,
        states_flat: leg.states_flat,
        derivatives_flat: leg.derivatives_flat,
        internal_times: None,
        internal_states_flat: None,
        accepted_steps: leg.accepted_steps,
        rejected_steps: leg.rejected_steps,
        event_hit: leg.event_hit,
        event_time: leg.event_time,
        event_state: leg.event_state,
        event_edge: leg.event_edge,
        event_value: leg.event_value,
    };

    builder.push_segment(IntegrationSegment {
        result,
        segment_index: *next_segment_index,
        is_burn_segment: false,
    });
    *next_segment_index += 1;

    Ok((final_state, arrived_time, terminal_hit))
}

// ── Queue entry for command processing ──────────────────────────────────────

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

// ── PreparedPropagation ─────────────────────────────────────────────────────

struct PreparedRequestParts {
    y0: Vec<f64>,
    state_layout: StateLayout,
    t_eval: Vec<f64>,
    integrator: crate::dynamics::integrators::IntegratorConfig,
    event: Option<EventLocator>,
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
    environment: Option<Arc<dyn EnvironmentQuery>>,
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
                output_sampling:
                    crate::dynamics::propagation::options::OutputSampling::RequestedGrid,
                maneuver_plan,
                spacecraft: None,
                reference_mass_kg: None,
                epoch_et: None,
                origin: PreparedFrameOrigin::for_registered_model_analysis(&model_spec),
            },
            model_spec,
            environment: shared_context.environment_arc(),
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
        let environment = shared_context.environment_arc();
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
    event: Option<EventLocator>,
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
        let event = inputs.event.clone();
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
        environment: Option<Arc<dyn EnvironmentQuery>>,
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

    fn prepare_trigger<E>(
        trigger: &crate::dynamics::maneuvers::types::BurnTrigger,
        environment: Option<&E>,
    ) -> LeibnizResult<PreparedBurnTrigger>
    where
        E: BodyQuery + ProviderQuery + ?Sized,
    {
        match trigger {
            crate::dynamics::maneuvers::types::BurnTrigger::Epoch(epoch) => {
                Ok(PreparedBurnTrigger::Epoch(*epoch))
            }
            crate::dynamics::maneuvers::types::BurnTrigger::Event(event) => {
                let env = environment.ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "event-triggered burns require a resolved environment",
                    )
                })?;
                Ok(PreparedBurnTrigger::Event(PreparedEventTrigger {
                    condition: event.condition.prepare(env)?,
                    occurrence: event.occurrence,
                    window: event.window,
                    offset: event.offset,
                }))
            }
        }
    }

    fn prepare_finite_burn_duration<E>(
        duration: &crate::dynamics::maneuvers::types::FiniteBurnDuration,
        environment: Option<&E>,
    ) -> LeibnizResult<PreparedFiniteBurnDuration>
    where
        E: BodyQuery + ProviderQuery + ?Sized,
    {
        match duration {
            crate::dynamics::maneuvers::types::FiniteBurnDuration::FixedSeconds(seconds) => {
                Ok(PreparedFiniteBurnDuration::FixedSeconds(*seconds))
            }
            crate::dynamics::maneuvers::types::FiniteBurnDuration::UntilEvent(condition) => {
                let env = environment.ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "event-based burn duration requires a resolved environment",
                    )
                })?;
                Ok(PreparedFiniteBurnDuration::UntilEvent(
                    condition.prepare(env)?,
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
        environment: Option<&Arc<dyn EnvironmentQuery>>,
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
                            trigger: Self::prepare_trigger(
                                &burn.trigger,
                                environment.map(|env| env.as_ref()),
                            )?,
                            frame_resolver: prepare_frame_resolver(
                                &burn.frame,
                                environment.map(|e| e.as_ref()),
                            )?,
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
                    let env_ref = environment.ok_or_else(|| {
                        crate::runtime::errors::LeibnizError::validation(
                            "finite burn preparation requires a resolved environment",
                        )
                    })?;
                    let frame_resolver =
                        prepare_frame_resolver(&finite_burn.frame, Some(env_ref.as_ref()))?;
                    let guidance = PreparedFiniteGuidance::new(
                        finite_burn.frame.clone(),
                        frame_resolver,
                        finite_burn.guidance.clone(),
                    );
                    let prepared_guidance: SharedGuidanceLaw =
                        std::sync::Arc::new(guidance.clone());
                    let throttles = Self::resolve_finite_burn_throttles(
                        command_index,
                        finite_burn,
                        &propulsion,
                    )?;
                    let force = ManeuverForceSpec::Thrust(
                        crate::dynamics::dynamics::request::ThrustForceConfig {
                            propulsion,
                            throttles,
                            guidance: prepared_guidance,
                            reference_mass_kg,
                        },
                    );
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
                        trigger: Self::prepare_trigger(
                            &finite_burn.trigger,
                            environment.map(|env| env.as_ref()),
                        )?,
                        duration: Self::prepare_finite_burn_duration(
                            &finite_burn.duration,
                            environment.map(|env| env.as_ref()),
                        )?,
                        guidance,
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
    #[test]
    fn maneuver_outcome_is_executed_returns_true_for_executed_status() {
        let outcome = super::ManeuverOutcome {
            command_index: 0,
            kind: super::ManeuverOutcomeKind::Impulsive,
            status: super::ManeuverOutcomeStatus::Executed,
            scheduled_epoch_et: Some(0.0),
            executed_epoch_et: Some(0.0),
            completed_epoch_et: Some(0.0),
            delta_v_mps: Some([0.0, 50.0, 0.0]),
            mass_delta_kg: None,
            message: None,
        };
        assert!(outcome.is_executed());
        assert_eq!(outcome.total_delta_v_magnitude(), Some(50.0));
    }

    #[test]
    fn maneuver_outcome_is_executed_returns_false_for_skipped_status() {
        let outcome = super::ManeuverOutcome {
            command_index: 0,
            kind: super::ManeuverOutcomeKind::Impulsive,
            status: super::ManeuverOutcomeStatus::Skipped,
            scheduled_epoch_et: None,
            executed_epoch_et: None,
            completed_epoch_et: None,
            delta_v_mps: None,
            mass_delta_kg: None,
            message: Some("skipped".into()),
        };
        assert!(!outcome.is_executed());
        assert_eq!(outcome.total_delta_v_magnitude(), None);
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
        // Verify legacy methods are removed
        assert!(
            !production_surface.contains("fn execute_prepared_runtime("),
            "execute_prepared_runtime should be removed per spec"
        );
        assert!(
            !production_surface.contains("PreparedPlanExecution"),
            "PreparedPlanExecution should be removed per spec"
        );
    }
}
