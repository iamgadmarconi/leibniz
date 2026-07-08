use std::sync::Arc;

use super::{
    SharedPropagationContext,
    event_dispatch::{EventAction, EventDispatcher, segment_output_grid},
    events::{EventLocator, EventOptions},
    finite_burn::{
        FiniteBurnExecutor, FiniteBurnSegment, PreparedFiniteBurnDuration, PreparedFiniteGuidance,
        PreparedFiniteRuntime,
    },
    request::PropagationRequest,
    response::{EventRecord, IntegrationSegment, ResponseBuilder, build_maneuver_report},
};
use crate::{
    dynamics::{
        attitude::{
            ActuatorCommandSource, ActuatorCommands, RigidBodySpec, ZohCommandSchedule,
            rigid_body::RigidBodyDynamics,
        },
        dynamics::{
            DynamicsRequest, ManeuverForceSpec, ModelSpec, PreparedDynamics, PropagationDynamics,
            cache::CacheStats,
            context::StateLayout,
            perturbations::{AccelDiagnostics, PerturbationConfig},
            prepare_dynamics,
            providers::{BodyQuery, EnvironmentQuery, ProviderCacheStats, ProviderQuery},
        },
        integrators::{EventFn, IntegratorConfig, IntegratorMethod, validate_steps, validate_tol},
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
    mission::spacecraft::SpacecraftState,
    runtime::{
        context::Context,
        errors::LeibnizResult,
        observability::run_observed,
        rigid_body_layout::RigidBodyLayout,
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

/// Which kind of maneuver a [`ManeuverOutcome`] describes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverOutcomeKind {
    /// An instantaneous delta-v.
    Impulsive,
    /// A finite-duration thrust arc.
    Finite,
}

/// Whether a scheduled maneuver command actually executed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverOutcomeStatus {
    /// The maneuver executed as planned.
    Executed,
    /// The maneuver's trigger could not be resolved within the span/window.
    Unresolved,
    /// The maneuver was skipped (e.g. it fell outside the propagation span).
    Skipped,
}

/// Per-command result of a maneuver within a propagation.
#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverOutcome {
    /// Index of the command within the request's maneuver plan.
    pub command_index: usize,
    /// Whether the command was impulsive or finite.
    pub kind: ManeuverOutcomeKind,
    /// Execution status of the command.
    pub status: ManeuverOutcomeStatus,
    /// Epoch (ET seconds) the command was scheduled for, if epoch-triggered.
    pub scheduled_epoch_et: Option<f64>,
    /// Epoch (ET seconds) execution began, if executed.
    pub executed_epoch_et: Option<f64>,
    /// Epoch (ET seconds) execution completed, if executed.
    pub completed_epoch_et: Option<f64>,
    /// Applied delta-v vector in m/s, for impulsive burns.
    pub delta_v_mps: Option<[f64; 3]>,
    /// Change in spacecraft mass in kg (negative for fuel consumed).
    pub mass_delta_kg: Option<f64>,
    /// Human-readable explanation for unresolved/skipped outcomes.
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

/// Aggregate report of every maneuver command's outcome for a propagation.
#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverExecutionReport {
    /// Per-command outcomes, in maneuver-plan order.
    pub outcomes: Vec<ManeuverOutcome>,
    /// Sum of executed delta-v magnitudes in m/s across all commands.
    pub executed_delta_v_mps: f64,
    /// Number of commands whose triggers could not be resolved.
    pub unresolved_command_count: usize,
}

/// Result of a single propagation.
pub struct PropagationResponse {
    /// The propagated trajectory (times, states, frame, units, metadata).
    pub trajectory: Trajectory,
    /// The terminal/last logged event, if any was detected.
    pub event: Option<EventOutcome>,
    /// The maneuver execution report, present when the plan had commands.
    pub maneuver_report: Option<ManeuverExecutionReport>,
    /// Optional acceleration diagnostics, when requested.
    pub accel_diagnostics: Option<AccelDiagnostics>,
    /// Cache statistics for the environment/ephemeris providers.
    pub provider_cache_stats: ProviderCacheStats,
    /// Cache statistics for the EGM gravity-coefficient cache.
    pub egm_cache_stats: CacheStats,
}

/// One propagation state sample emitted by an incremental simulation lane.
#[derive(Debug, Clone)]
pub struct PropagationTickSample {
    /// Monotonic sample index assigned by the lane runtime.
    pub sample_index: usize,
    /// Simulation time for the sample, seconds.
    pub time_s: f64,
    /// Typed spacecraft state materialized at `time_s`.
    pub state: SpacecraftState,
    /// Integrated trajectory interval that ended at this sample, when this
    /// sample advanced from a previous propagation time.
    pub interval: Option<PropagationTickInterval>,
}

/// One propagation trajectory interval emitted by an incremental simulation
/// lane.
#[derive(Debug, Clone)]
pub struct PropagationTickInterval {
    /// Monotonic interval index assigned by the lane runtime.
    pub interval_index: usize,
    /// Inclusive interval start time, seconds.
    pub start_time_s: f64,
    /// Inclusive interval end time, seconds.
    pub end_time_s: f64,
    /// Canonical trajectory segment over `[start_time_s, end_time_s]`.
    pub trajectory: Arc<Trajectory>,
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
        Ok(Self::Fixed(request.frame_origin()?))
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
    /// Validate, prepare, and run a propagation request end to end.
    ///
    /// # Errors
    /// Returns a [`LeibnizError`](crate::runtime::errors::LeibnizError) if the
    /// request fails validation, if environment/dynamics preparation fails, or
    /// if the integration itself fails.
    pub fn propagate(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PropagationResponse> {
        let prepared = Self::prepare_with_context(request, ctx)?;
        Self::run(prepared)
    }

    /// Validate a request and prepare it for execution against `ctx`.
    ///
    /// # Errors
    /// Returns a [`LeibnizError`](crate::runtime::errors::LeibnizError) if the
    /// request fails validation or if resolving the scenario environment and
    /// compiling the dynamics/maneuver plan fails.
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

    /// Execute an already-prepared propagation.
    ///
    /// # Errors
    /// Returns a [`LeibnizError`](crate::runtime::errors::LeibnizError) if the
    /// integration loop, event handling, or response assembly fails.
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
                attitude_commands,
                rigid_body_layout,
            } = prepared;
            let t_start = t_eval[0];
            let t_end = t_eval[t_eval.len() - 1];
            let steps = steps_per_segment.max(2);
            let coast_dynamics = dynamics.model.as_ref();
            let locators: Vec<EventLocator> = event.into_iter().collect();
            // Enable post-detection event enrichment: the integrator's built-in
            // `brent_try`-based detection stays the per-step hot path, and the
            // EventDispatcher's check_crossings/refine/characterize API runs
            // only once per detected event to characterize the follow-up action
            // from already-computed segment state (see `coast_to`).
            let dispatcher =
                EventDispatcher::new(locators, event_options).with_refined_events(true);
            let mut builder = ResponseBuilder::new();

            // Execute the command queue (coast/burn orchestration). M3: a
            // rigid-body propagation with a ZOH command schedule replaces the
            // queue with segmented coasts split at command discontinuities
            // (validation guarantees an empty maneuver plan on that path); a
            // rigid body WITHOUT a schedule coasts through the normal path.
            let command_outcomes = match (rigid_body_layout, attitude_commands.as_deref()) {
                (Some(layout), Some(schedule)) => {
                    if !execution_plan.is_empty() {
                        return Err(crate::runtime::errors::LeibnizError::validation(
                            "rigid-body ZOH propagation cannot carry maneuver commands",
                        ));
                    }
                    coast_rigid_body_segments(
                        coast_dynamics,
                        y0,
                        &t_eval,
                        [t_start, t_end],
                        integrator,
                        steps,
                        &dispatcher,
                        &mut builder,
                        layout,
                        schedule,
                    )?;
                    Vec::new()
                }
                _ => execute_command_queue(
                    &execution_plan,
                    coast_dynamics,
                    y0,
                    &t_eval,
                    [t_start, t_end],
                    integrator,
                    steps,
                    &dispatcher,
                    &mut builder,
                )?,
            };

            // Build maneuver report
            if !execution_plan.is_empty() {
                builder
                    .set_maneuver_report(build_maneuver_report(&execution_plan, &command_outcomes));
            }

            finalize_response_from_builder(
                builder,
                diagnostics,
                output_sampling,
                &t_eval,
                &dynamics,
                epoch_et,
                origin,
            )
        })
    }
}

fn finalize_response_from_builder(
    mut builder: ResponseBuilder,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    output_sampling: crate::dynamics::propagation::options::OutputSampling,
    t_eval: &[f64],
    dynamics: &PreparedDynamics<'_>,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
) -> LeibnizResult<PropagationResponse> {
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
    ) && super::response::should_resample_maneuver_output_to_grid(&response.trajectory, t_eval)
    {
        // Derivative-carrying resample: the run-surface trajectory contract is
        // that translational outputs keep their derivative columns (state rows
        // at grid times are bit-identical to a plain `sample_at`), so
        // downstream re-sampling — the comms link-budget evaluation, coverage
        // and access analyses — stays at cubic Hermite accuracy. Dropping the
        // derivatives here silently degraded those consumers to linear
        // interpolation of the output grid (~0.7 km at a 30 s LEO grid), which
        // invalidated the committed C10 comms golden.
        response.trajectory = response.trajectory.sample_at_carrying_derivatives(t_eval)?;
    }
    response.provider_cache_stats = dynamics
        .environment
        .as_ref()
        .map(|env| env.cache_stats())
        .unwrap_or_default();
    Ok(response)
}

/// Tolerance for matching lane-runtime sample/interval times against the
/// caller's tick grid (single-sourced with the simulation clock's
/// `ClockPlan::ENDPOINT_TOL_S`). Grid times are anchored expressions
/// (`t_start + n * dt`), but a caller-supplied `t_end` (e.g. the last output
/// sample) may differ from the anchored grid by a few ULP, which exceeds an
/// absolute 1e-12 match at large absolute times.
const LANE_GRID_MATCH_TOL_S: f64 = 1.0e-9;

/// Caller-supplied terminal event armed on ONE live-input tick coast
/// (K4 lane-dynamics safety arming; frozen convention 6 — events are located
/// by dynamics).
///
/// The runtime arms `margin` as the integrator's `EventFn::Custom` under
/// `options` (frozen RPO numerics: direction `-1`, terminal `true`,
/// `SAFETY_EVENT_XTOL_S`, `SAFETY_EVENT_GTOL`). On a refined hit at
/// `(t_e, y_e)` the coast stops there, `on_event` observes the hit, and the
/// coast continues from the RAW event state to the same tick end — with the
/// event re-armed when `on_event` returns `true` (the caller updated its
/// armed set; frozen stitching rule) or event-free when it returns `false`.
pub trait ArmedTickEventSource {
    /// Event-detection options for this tick (frozen safety-event numerics).
    fn options(&self) -> EventOptions;

    /// Evaluate the armed switching function (positive-safe margin) at
    /// `(t, y)`; violations are falling crossings.
    fn margin(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64>;

    /// Observe one located terminal hit at `(t_e, y_e)`; returns whether an
    /// armed event remains for the remainder of the tick.
    fn on_event(&mut self, t_e: f64, y_e: &[f64]) -> LeibnizResult<bool>;
}

/// Runtime adapter used by the simulation kernel to advance propagation as a
/// lane component instead of forcing every trajectory to run as one batch.
pub struct PropagationLaneRuntime {
    mode: PropagationLaneRuntimeMode,
    next_sample_index: usize,
    last_sample_time_s: Option<f64>,
    pending_sample: Option<PropagationTickSample>,
}

enum PropagationLaneRuntimeMode {
    Incremental(IncrementalPropagationLane),
    Batch(BatchPropagationLane),
}

impl PropagationLaneRuntime {
    /// Build a lane runtime from an already prepared propagation.
    ///
    /// Nominal coasts use the incremental path. Propagations that still rely
    /// on command-queue or rigid-body handoff semantics are kept behind the
    /// compatibility batch path until those lower-level semantics are exposed
    /// as resumable runtime state.
    pub fn new(prepared: PreparedPropagation<'static>) -> Self {
        let mode = if IncrementalPropagationLane::supports(&prepared) {
            PropagationLaneRuntimeMode::Incremental(IncrementalPropagationLane::new(prepared))
        } else {
            PropagationLaneRuntimeMode::Batch(BatchPropagationLane::new(prepared))
        };
        Self {
            mode,
            next_sample_index: 0,
            last_sample_time_s: None,
            pending_sample: None,
        }
    }

    /// Set a held actuator command source for the next incremental propagation interval.
    pub fn set_held_attitude_commands(&mut self, commands: ActuatorCommands) -> LeibnizResult<()> {
        match &mut self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => {
                runtime.set_held_attitude_commands(commands)
            }
            PropagationLaneRuntimeMode::Batch(_) => {
                Err(crate::runtime::errors::LeibnizError::runtime(
                    "batch propagation lanes cannot accept live actuator commands; \
                 command-coupled simulation requires an incremental rigid-body lane",
                ))
            }
        }
    }

    /// Apply an instantaneous inertial delta-v to the current propagation
    /// state at a tick boundary before advancing the next interval.
    pub fn apply_inertial_delta_v(
        &mut self,
        time_s: f64,
        delta_v_km_s: [f64; 3],
    ) -> LeibnizResult<()> {
        if let Some(pending) = &self.pending_sample {
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "propagation lane cannot apply a live impulse at {time_s} s while pending sample at {} s is un-emitted",
                pending.time_s
            )));
        }
        match &mut self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => {
                runtime.apply_inertial_delta_v(time_s, delta_v_km_s)
            }
            PropagationLaneRuntimeMode::Batch(_) => {
                Err(crate::runtime::errors::LeibnizError::runtime(
                    "batch propagation lanes cannot accept live translational impulses; \
                 command-coupled simulation requires an incremental trajectory lane",
                ))
            }
        }
    }

    /// Runtime end time, seconds.
    pub fn t_end_s(&self) -> f64 {
        match &self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => runtime.t_end_s(),
            PropagationLaneRuntimeMode::Batch(runtime) => runtime.t_end_s(),
        }
    }

    /// Typed truth state at `t_start` in the runtime's TRUTH layout, before
    /// the lane has advanced.
    ///
    /// K6: the kernel compiler seeds the tick-0 authoritative `ObjectState`
    /// with this state so the trace keeps ONE flat layout end-to-end. The
    /// runtime may promote the requested layout at prepare time (the single
    /// promotion seam is `Translational6` to `TranslationalMass7` for
    /// mass-sensitive dynamics — drag/SRP/finite burns), in which case the
    /// caller-supplied initial state and the emitted samples would otherwise
    /// disagree in dimension. Errors after the lane has advanced or run.
    pub fn initial_truth_state(&self) -> LeibnizResult<SpacecraftState> {
        if self.last_sample_time_s.is_some() || self.pending_sample.is_some() {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "initial truth state requested after the propagation lane advanced",
            ));
        }
        match &self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => runtime.initial_truth_state(),
            PropagationLaneRuntimeMode::Batch(runtime) => runtime.initial_truth_state(),
        }
    }

    /// Advance propagation state to `time_s` and return a newly emitted sample.
    ///
    /// Repeated calls for the same time are idempotent and return `Ok(None)`.
    pub fn advance_to(&mut self, time_s: f64) -> LeibnizResult<Option<PropagationTickSample>> {
        if self
            .pending_sample
            .as_ref()
            .is_some_and(|pending| (time_s - pending.time_s).abs() <= LANE_GRID_MATCH_TOL_S)
        {
            let sample = self.pending_sample.take().ok_or_else(|| {
                crate::runtime::errors::LeibnizError::runtime(
                    "pending propagation sample disappeared before emission",
                )
            })?;
            self.next_sample_index = sample.sample_index + 1;
            self.last_sample_time_s = Some(sample.time_s);
            return Ok(Some(sample));
        }
        if let Some(pending) = &self.pending_sample
            && time_s > pending.time_s + LANE_GRID_MATCH_TOL_S
        {
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "propagation lane cannot advance to {time_s} s before emitting pending sample at {} s",
                pending.time_s
            )));
        }
        if self
            .last_sample_time_s
            .is_some_and(|previous| (time_s - previous).abs() <= LANE_GRID_MATCH_TOL_S)
        {
            return Ok(None);
        }
        if let Some(pending) = &self.pending_sample {
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "propagation lane cannot sample {time_s} s while pending sample at {} s is un-emitted",
                pending.time_s
            )));
        }

        let state = match &mut self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => {
                runtime.advance_to(time_s, self.next_sample_index.saturating_sub(1))?
            }
            PropagationLaneRuntimeMode::Batch(runtime) => {
                runtime.advance_to(time_s, self.last_sample_time_s, self.next_sample_index)?
            }
        };
        let sample = PropagationTickSample {
            sample_index: self.next_sample_index,
            time_s,
            state: state.state,
            interval: state.interval,
        };
        self.next_sample_index += 1;
        self.last_sample_time_s = Some(time_s);
        Ok(Some(sample))
    }

    /// Advance propagation to a future interval boundary without emitting the
    /// boundary sample yet. The future sample is buffered for the next
    /// `advance_to` call at the same time.
    pub fn advance_interval_to(
        &mut self,
        end_time_s: f64,
    ) -> LeibnizResult<Option<PropagationTickInterval>> {
        self.advance_interval_to_impl(end_time_s, None)
    }

    /// [`Self::advance_interval_to`] with a caller-supplied armed terminal
    /// event over the coast (K4 lane-dynamics safety arming; see
    /// [`ArmedTickEventSource`]).
    ///
    /// The published interval still densely covers the whole coast span
    /// (event sub-segments are merged seamlessly), and the buffered boundary
    /// sample keeps the caller's exact `end_time_s`. Batch lanes reject armed
    /// tick events like they reject live commands.
    pub fn advance_interval_to_armed(
        &mut self,
        end_time_s: f64,
        armed: &mut dyn ArmedTickEventSource,
    ) -> LeibnizResult<Option<PropagationTickInterval>> {
        self.advance_interval_to_impl(end_time_s, Some(armed))
    }

    fn advance_interval_to_impl(
        &mut self,
        end_time_s: f64,
        armed: Option<&mut dyn ArmedTickEventSource>,
    ) -> LeibnizResult<Option<PropagationTickInterval>> {
        if let Some(pending) = &self.pending_sample {
            if (end_time_s - pending.time_s).abs() <= LANE_GRID_MATCH_TOL_S {
                return Ok(None);
            }
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "propagation lane cannot stage interval ending at {end_time_s} s while pending sample at {} s is un-emitted",
                pending.time_s
            )));
        }
        let Some(previous_time_s) = self.last_sample_time_s else {
            return Ok(None);
        };
        if end_time_s <= previous_time_s + LANE_GRID_MATCH_TOL_S {
            return Ok(None);
        }

        let state = match (&mut self.mode, armed) {
            (PropagationLaneRuntimeMode::Incremental(runtime), Some(armed)) => runtime
                .advance_to_armed(end_time_s, self.next_sample_index.saturating_sub(1), armed)?,
            (PropagationLaneRuntimeMode::Incremental(runtime), None) => {
                runtime.advance_to(end_time_s, self.next_sample_index.saturating_sub(1))?
            }
            (PropagationLaneRuntimeMode::Batch(_), Some(_)) => {
                return Err(crate::runtime::errors::LeibnizError::runtime(
                    "batch propagation lanes cannot arm in-segment tick events; \
                     event-armed simulation requires an incremental trajectory lane",
                ));
            }
            (PropagationLaneRuntimeMode::Batch(runtime), None) => {
                runtime.advance_to(end_time_s, Some(previous_time_s), self.next_sample_index)?
            }
        };
        let interval = state.interval;
        self.pending_sample = Some(PropagationTickSample {
            sample_index: self.next_sample_index,
            time_s: end_time_s,
            state: state.state,
            interval: None,
        });
        Ok(interval)
    }

    /// Advance to the terminal time and return the terminal sample if it has
    /// not already been emitted.
    pub fn advance_to_end(&mut self) -> LeibnizResult<Option<PropagationTickSample>> {
        self.advance_to(self.t_end_s())
    }

    /// Finish propagation and assemble the public response.
    pub fn finish(self) -> LeibnizResult<PropagationResponse> {
        match self.mode {
            PropagationLaneRuntimeMode::Incremental(runtime) => runtime.finish(),
            PropagationLaneRuntimeMode::Batch(runtime) => runtime.finish(),
        }
    }
}

struct PropagationStep {
    state: SpacecraftState,
    interval: Option<PropagationTickInterval>,
}

struct IncrementalPropagationLane {
    current_state: Vec<f64>,
    current_time_s: f64,
    t_start_s: f64,
    t_end_s: f64,
    requested_t_eval: Vec<f64>,
    integrator: IntegratorConfig,
    dynamics: PreparedDynamics<'static>,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    output_sampling: crate::dynamics::propagation::options::OutputSampling,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
    dispatcher: EventDispatcher,
    builder: ResponseBuilder,
    attitude_commands: Option<Arc<ZohCommandSchedule>>,
    rigid_body_layout: Option<RigidBodyLayout>,
    next_segment_index: usize,
    steps_per_segment: usize,
    stopped: bool,
}

impl IncrementalPropagationLane {
    fn supports(prepared: &PreparedPropagation<'_>) -> bool {
        prepared.execution_plan.is_empty()
    }

    fn new(prepared: PreparedPropagation<'static>) -> Self {
        let PreparedPropagation {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            dynamics,
            diagnostics,
            output_sampling,
            execution_plan: _,
            epoch_et,
            origin,
            attitude_commands,
            rigid_body_layout,
        } = prepared;
        let t_start_s = t_eval[0];
        let t_end_s = t_eval[t_eval.len() - 1];
        let steps_per_segment = t_eval.len().max(2);
        let locators: Vec<EventLocator> = event.into_iter().collect();
        let dispatcher = EventDispatcher::new(locators, event_options).with_refined_events(true);
        Self {
            current_state: y0,
            current_time_s: t_start_s,
            t_start_s,
            t_end_s,
            requested_t_eval: t_eval,
            integrator,
            dynamics,
            diagnostics,
            output_sampling,
            epoch_et,
            origin,
            dispatcher,
            builder: ResponseBuilder::new(),
            attitude_commands,
            rigid_body_layout,
            next_segment_index: 0,
            steps_per_segment,
            stopped: false,
        }
    }

    fn t_end_s(&self) -> f64 {
        self.t_end_s
    }

    fn advance_to(&mut self, time_s: f64, interval_index: usize) -> LeibnizResult<PropagationStep> {
        if time_s < self.t_start_s - 1.0e-12 || time_s > self.t_end_s + 1.0e-12 {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "propagation lane sample time {time_s} s is outside [{}, {}] s",
                self.t_start_s, self.t_end_s
            )));
        }

        let mut interval = None;
        if !self.stopped && time_s > self.current_time_s + 1.0e-12 {
            let outcome = self.coast_incremental_to(time_s)?;
            if let Some(result) = outcome.result.clone() {
                interval = Some(self.interval_from_result(interval_index, result)?);
            }
            self.current_state = outcome.final_state;
            self.current_time_s = outcome.arrived_time;
            self.stopped = outcome.terminal_hit;
        }

        Ok(PropagationStep {
            state: self.materialize_state_at(time_s)?,
            interval,
        })
    }

    /// [`Self::advance_to`] with a caller-supplied armed terminal event over
    /// the coast (see [`ArmedTickEventSource`]).
    fn advance_to_armed(
        &mut self,
        time_s: f64,
        interval_index: usize,
        armed: &mut dyn ArmedTickEventSource,
    ) -> LeibnizResult<PropagationStep> {
        if time_s < self.t_start_s - 1.0e-12 || time_s > self.t_end_s + 1.0e-12 {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "propagation lane sample time {time_s} s is outside [{}, {}] s",
                self.t_start_s, self.t_end_s
            )));
        }

        let mut interval = None;
        if !self.stopped && time_s > self.current_time_s + 1.0e-12 {
            let outcome = self.coast_incremental_armed_to(time_s, armed)?;
            if let Some(result) = outcome.result.clone() {
                interval = Some(self.interval_from_result(interval_index, result)?);
            }
            self.current_state = outcome.final_state;
            self.current_time_s = outcome.arrived_time;
            self.stopped = outcome.terminal_hit;
        }

        Ok(PropagationStep {
            state: self.materialize_state_at(time_s)?,
            interval,
        })
    }

    /// One tick coast under a caller-armed terminal event.
    ///
    /// Frozen K4 semantics (ported from the retired RPO armed-segment
    /// stepping path):
    /// - the event is armed as the integrator's `EventFn::Custom` with the
    ///   caller's options (direction `-1`, terminal `true`, safety xtol/gtol);
    /// - on a refined hit the coast stops at the RAW `(t_e, y_e)`, the caller
    ///   observes it, and integration continues from that state to the same
    ///   tick end — event re-armed while the caller's armed set is nonempty
    ///   (frozen stitching rule), event-free afterwards;
    /// - sub-segment results are merged into ONE dense interval covering the
    ///   full coast span with no duplicated seam rows;
    /// - the per-tick rigid-body handoff renormalization is applied ONCE to
    ///   the final handoff state (recorded dense rows stay raw), exactly like
    ///   the unarmed live-input coast.
    ///
    /// A hit refined to the tick boundary itself (within 1e-12 s) completes
    /// the tick at the event state (frozen degenerate rule).
    fn coast_incremental_armed_to(
        &mut self,
        target_time_s: f64,
        armed: &mut dyn ArmedTickEventSource,
    ) -> LeibnizResult<CoastToResult> {
        if self.attitude_commands.is_some() {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "armed tick events require a live-input propagation lane; \
                 batch ZOH command schedules are not supported",
            ));
        }
        if self.dispatcher.has_locators() {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "armed tick events cannot be combined with propagation event \
                 locators on the same lane",
            ));
        }

        let options = armed.options();
        let mut segments: Vec<IntegrationSegment> = Vec::new();
        let mut seg_start_state = self.current_state.clone();
        let mut seg_start_time = self.current_time_s;
        let mut armed_active = true;
        loop {
            if !armed_active {
                // Armed set exhausted: finish the tick through the shared
                // event-free coast (dense output on the segment grid; the
                // dispatcher has no locators here).
                let outcome = coast_to(
                    self.dynamics.model.as_ref(),
                    &seg_start_state,
                    seg_start_time,
                    target_time_s,
                    &self.requested_t_eval,
                    self.integrator,
                    self.steps_per_segment,
                    &self.dispatcher,
                    &mut self.builder,
                    &mut self.next_segment_index,
                )?;
                if let Some(result) = outcome.result.clone() {
                    segments.push(IntegrationSegment {
                        result,
                        segment_index: segments.len(),
                        is_burn_segment: false,
                    });
                }
                // The tick is complete at the coast's final state
                // (arrived_time == target: this lane has no locators).
                seg_start_state = outcome.final_state;
                break;
            }

            // Armed sub-segment: the integrator's built-in event detection
            // refines the first falling crossing to the caller's xtol. With
            // an event armed the integrator records per-step dense history;
            // on a terminal hit the last row is exactly (t_e, y_e).
            let segment_t_eval = segment_output_grid(
                &self.requested_t_eval,
                seg_start_time,
                target_time_s,
                self.steps_per_segment,
            );
            let leg = {
                let mut margin_fn = |t: f64, y: &[f64]| armed.margin(t, y);
                let mut event = EventFn::Custom(&mut margin_fn);
                propagate_segment(
                    self.dynamics.model.as_ref(),
                    &seg_start_state,
                    &segment_t_eval,
                    self.integrator,
                    Some(&mut event),
                    &options,
                )?
            };
            let event_hit = leg.event_hit;
            let event_time = leg.event_time;
            let event_state = leg.event_state;
            // Safety hits are lane-dynamics located events, NOT propagation
            // events: record the rows but scrub the event bookkeeping so the
            // stitched response never reports a phantom terminal event.
            let result = crate::dynamics::integrators::IntegrationResult {
                dim: leg.final_state.len(),
                times: leg.times,
                states_flat: leg.states_flat,
                derivatives_flat: leg.derivatives_flat,
                internal_times: None,
                internal_states_flat: None,
                accepted_steps: leg.accepted_steps,
                rejected_steps: leg.rejected_steps,
                event_hit: false,
                event_time: None,
                event_state: None,
                event_edge: None,
                event_value: None,
            };
            self.builder.push_segment(IntegrationSegment {
                result: result.clone(),
                segment_index: self.next_segment_index,
                is_burn_segment: false,
            });
            self.next_segment_index += 1;
            segments.push(IntegrationSegment {
                result,
                segment_index: segments.len(),
                is_burn_segment: false,
            });

            if event_hit {
                let t_e = event_time.ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "armed tick event hit without a refined event time",
                    )
                })?;
                let y_e = event_state.ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "armed tick event hit without a refined event state",
                    )
                })?;
                armed_active = armed.on_event(t_e, &y_e)?;
                seg_start_state = y_e;
                seg_start_time = t_e;
                if target_time_s - t_e <= 1.0e-12 {
                    // Degenerate: the hit refined to the tick boundary itself;
                    // the tick is already complete at the event state.
                    break;
                }
            } else {
                // No crossing: the tick is complete at the segment's final
                // state (the integrator lands exactly on target_time_s).
                seg_start_state = leg.final_state;
                break;
            }
        }

        let merged = stitch_for_interval(&segments)?;
        let mut final_state = seg_start_state;
        if let Some(layout) = self.rigid_body_layout {
            // Frozen per-tick handoff hook (identical to the unarmed
            // live-input coast): renormalize the quaternion block of the
            // handoff state only; recorded dense rows stay raw.
            renormalize_rigid_body_handoff(&mut final_state, layout)?;
        }
        Ok(CoastToResult {
            final_state,
            arrived_time: target_time_s,
            terminal_hit: false,
            result: Some(merged),
        })
    }

    fn finish(mut self) -> LeibnizResult<PropagationResponse> {
        if !self.stopped && self.current_time_s < self.t_end_s - 1.0e-12 {
            let outcome = self.coast_incremental_to(self.t_end_s)?;
            self.current_state = outcome.final_state;
            self.current_time_s = outcome.arrived_time;
            self.stopped = outcome.terminal_hit;
        }

        finalize_response_from_builder(
            self.builder,
            self.diagnostics,
            self.output_sampling,
            &self.requested_t_eval,
            &self.dynamics,
            self.epoch_et,
            self.origin,
        )
    }

    /// Typed truth state at `t_start` in the lane's truth layout (K6 tick-0
    /// seed source; see [`PropagationLaneRuntime::initial_truth_state`]).
    /// Valid only before the lane has coasted.
    fn initial_truth_state(&self) -> LeibnizResult<SpacecraftState> {
        if (self.current_time_s - self.t_start_s).abs() > 1.0e-12 {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "initial truth state requested after the propagation lane advanced",
            ));
        }
        self.materialize_state_at(self.t_start_s)
    }

    fn materialize_state_at(&self, time_s: f64) -> LeibnizResult<SpacecraftState> {
        let ctx = self.dynamics.model.context();
        let metadata = TrajectoryMetadata {
            epoch_et: self.epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: 0,
            rejected_steps: 0,
        };
        let frame = super::response::build_frame_from_context(&ctx, self.origin.clone());
        let trajectory = Trajectory::new_internal(
            vec![time_s],
            self.current_state.clone(),
            self.current_state.len(),
            frame,
            ctx.units,
            metadata,
            None,
        )?;
        trajectory.typed_state_at_index(0)
    }

    fn set_held_attitude_commands(&mut self, commands: ActuatorCommands) -> LeibnizResult<()> {
        if self.rigid_body_layout.is_none() {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "live actuator commands require a rigid-body propagation lane",
            ));
        }
        let rigid_body = self
            .dynamics
            .model
            .as_mut()
            .as_any_mut()
            .downcast_mut::<RigidBodyDynamics>()
            .ok_or_else(|| {
                crate::runtime::errors::LeibnizError::runtime(
                    "rigid-body propagation lane did not expose a mutable rigid-body model",
                )
            })?;
        rigid_body.set_command_source(Some(Arc::new(PropagationHeldCommands(commands))))
    }

    fn apply_inertial_delta_v(&mut self, time_s: f64, delta_v_km_s: [f64; 3]) -> LeibnizResult<()> {
        require_all_finite(&delta_v_km_s, "live translational impulse delta-v")?;
        if (time_s - self.current_time_s).abs() > 1.0e-12 {
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "propagation lane cannot apply live impulse at {time_s} s while current state is at {} s",
                self.current_time_s
            )));
        }
        if self.stopped {
            return Err(crate::runtime::errors::LeibnizError::runtime(
                "propagation lane cannot apply live impulse after a terminal propagation event",
            ));
        }
        if self.current_state.len() < 6 {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "live translational impulse requires at least 6 state entries, got {}",
                self.current_state.len()
            )));
        }
        apply_dv(&mut self.current_state, &delta_v_km_s);
        Ok(())
    }

    fn coast_incremental_to(&mut self, target_time_s: f64) -> LeibnizResult<CoastToResult> {
        if let (Some(layout), Some(schedule)) =
            (self.rigid_body_layout, self.attitude_commands.clone())
        {
            self.coast_rigid_body_incremental_to(target_time_s, layout, &schedule)
        } else {
            let mut outcome = coast_to(
                self.dynamics.model.as_ref(),
                &self.current_state,
                self.current_time_s,
                target_time_s,
                &self.requested_t_eval,
                self.integrator,
                self.steps_per_segment,
                &self.dispatcher,
                &mut self.builder,
                &mut self.next_segment_index,
            )?;
            if let Some(layout) = self.rigid_body_layout {
                // Live-held-command rigid-body lanes (no batch ZOH schedule)
                // advance one control tick per coast: every coast boundary is a
                // command-hold handoff, so apply the frozen
                // renormalize-between-segments hook here. Without it the
                // quaternion norm drifts unboundedly across ticks and the
                // strict norm gate in `materialize_state_at` eventually
                // hard-errors on long runs. Recorded dense rows stay
                // un-renormalized, matching the batch ZOH path.
                renormalize_rigid_body_handoff(&mut outcome.final_state, layout)?;
            }
            Ok(outcome)
        }
    }

    fn coast_rigid_body_incremental_to(
        &mut self,
        target_time_s: f64,
        layout: RigidBodyLayout,
        schedule: &ZohCommandSchedule,
    ) -> LeibnizResult<CoastToResult> {
        let mut targets: Vec<f64> = schedule
            .discontinuity_times()
            .iter()
            .copied()
            .filter(|&tick| tick > self.current_time_s && tick < target_time_s)
            .collect();
        targets.push(target_time_s);

        let mut final_outcome = None;
        let segment_count = targets.len();
        for (segment, target) in targets.into_iter().enumerate() {
            let segment_steps = segment_steps_for_span(
                self.current_time_s,
                target,
                self.t_start_s,
                self.t_end_s,
                self.requested_t_eval.len(),
                self.steps_per_segment,
            );
            schedule.begin_segment_hold(self.current_time_s);
            let coast_result = coast_to(
                self.dynamics.model.as_ref(),
                &self.current_state,
                self.current_time_s,
                target,
                &self.requested_t_eval,
                self.integrator,
                segment_steps,
                &self.dispatcher,
                &mut self.builder,
                &mut self.next_segment_index,
            );
            schedule.end_segment_hold();
            let outcome = coast_result?;
            self.current_state = outcome.final_state.clone();
            self.current_time_s = outcome.arrived_time;
            if outcome.terminal_hit {
                return Ok(outcome);
            }
            final_outcome = Some(outcome);
            if segment + 1 < segment_count {
                renormalize_rigid_body_handoff(&mut self.current_state, layout)?;
            }
        }
        final_outcome.ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "rigid-body incremental coast produced no segment",
            )
        })
    }

    fn interval_from_result(
        &self,
        interval_index: usize,
        result: crate::dynamics::integrators::IntegrationResult,
    ) -> LeibnizResult<PropagationTickInterval> {
        let start_time_s = result.times.first().copied().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::validation(
                "propagation interval requires at least one time sample",
            )
        })?;
        let end_time_s = result.times.last().copied().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::validation(
                "propagation interval requires at least one time sample",
            )
        })?;
        let ctx = self.dynamics.model.context();
        let metadata = TrajectoryMetadata {
            epoch_et: self.epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
        };
        let frame = super::response::build_frame_from_context(&ctx, self.origin.clone());
        let trajectory = Trajectory::new(
            result.times,
            result.states_flat,
            result.dim,
            frame,
            ctx.units,
            metadata,
            Some(result.derivatives_flat),
        )?;
        Ok(PropagationTickInterval {
            interval_index,
            start_time_s,
            end_time_s,
            trajectory: Arc::new(trajectory),
        })
    }
}

struct BatchPropagationLane {
    t_end_s: f64,
    prepared: Option<PreparedPropagation<'static>>,
    response: Option<PropagationResponse>,
}

impl BatchPropagationLane {
    fn new(prepared: PreparedPropagation<'static>) -> Self {
        let t_end_s = prepared.t_eval[prepared.t_eval.len() - 1];
        Self {
            t_end_s,
            prepared: Some(prepared),
            response: None,
        }
    }

    fn t_end_s(&self) -> f64 {
        self.t_end_s
    }

    fn ensure_response(&mut self) -> LeibnizResult<()> {
        if self.response.is_none() {
            let prepared = self.prepared.take().ok_or_else(|| {
                crate::runtime::errors::LeibnizError::runtime(
                    "batch propagation lane was executed more than once",
                )
            })?;
            self.response = Some(PropagationService::run(prepared)?);
        }
        Ok(())
    }

    /// Typed truth state at `t_start` in the lane's truth layout (K6 tick-0
    /// seed source; see [`PropagationLaneRuntime::initial_truth_state`]).
    /// Valid only before the batch propagation ran. `prepared.y0` already
    /// carries any prepare-time layout promotion, so this state is
    /// bit-identical to the first sample the lane will emit at `t_start`.
    fn initial_truth_state(&self) -> LeibnizResult<SpacecraftState> {
        let prepared = self.prepared.as_ref().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "initial truth state requested after the batch propagation lane ran",
            )
        })?;
        let ctx = prepared.dynamics.model.context();
        let metadata = TrajectoryMetadata {
            epoch_et: prepared.epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: 0,
            rejected_steps: 0,
        };
        let frame = super::response::build_frame_from_context(&ctx, prepared.origin.clone());
        let trajectory = Trajectory::new_internal(
            vec![prepared.t_eval[0]],
            prepared.y0.clone(),
            prepared.y0.len(),
            frame,
            ctx.units,
            metadata,
            None,
        )?;
        trajectory.typed_state_at_index(0)
    }

    fn advance_to(
        &mut self,
        time_s: f64,
        previous_time_s: Option<f64>,
        next_sample_index: usize,
    ) -> LeibnizResult<PropagationStep> {
        self.ensure_response()?;
        let response = self.response.as_ref().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "batch propagation response was not materialized",
            )
        })?;
        let state = response.trajectory.state_at(time_s)?;
        let interval = previous_time_s
            .filter(|previous| time_s > *previous + 1.0e-12)
            .map(|previous| {
                self.interval_from_trajectory(next_sample_index.saturating_sub(1), previous, time_s)
            })
            .transpose()?;
        Ok(PropagationStep { state, interval })
    }

    fn interval_from_trajectory(
        &self,
        interval_index: usize,
        start_time_s: f64,
        end_time_s: f64,
    ) -> LeibnizResult<PropagationTickInterval> {
        let response = self.response.as_ref().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "batch propagation response was not materialized",
            )
        })?;
        let trajectory = match response.trajectory.window(start_time_s, end_time_s) {
            Ok(trajectory) if trajectory.n_points() >= 2 => trajectory,
            Ok(_) | Err(_) => response.trajectory.sample_at(&[start_time_s, end_time_s])?,
        };
        Ok(PropagationTickInterval {
            interval_index,
            start_time_s,
            end_time_s,
            trajectory: Arc::new(trajectory),
        })
    }

    fn finish(mut self) -> LeibnizResult<PropagationResponse> {
        self.ensure_response()?;
        self.response.take().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "batch propagation lane did not materialize a response",
            )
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
            let outcome = coast_to(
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
            *current_state = outcome.final_state;
            *current_time = outcome.arrived_time;
            if outcome.terminal_hit {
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
            let outcome = coast_to(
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
            *current_state = outcome.final_state;
            *current_time = outcome.arrived_time;
            if outcome.terminal_hit {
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
            let outcome = coast_to(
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
            *current_state = outcome.final_state;
            *current_time = outcome.arrived_time;
            if outcome.terminal_hit {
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
/// sampling. Returns None when there is nothing to stitch (no segments) or
/// when the segments cannot be stitched cleanly (dimension mismatch or
/// non-monotonic bounds); in the latter case the subsequent
/// `ResponseBuilder::build` fails on the same segments, so skipping diagnostics
/// here does not change the observable outcome. Shares its stitching semantics
/// with `ResponseBuilder::build` via `stitch_integration_segments` so the two
/// consumers cannot drift apart.
fn stitch_for_diagnostics(
    segments: &[super::response::IntegrationSegment],
) -> Option<crate::dynamics::integrators::IntegrationResult> {
    super::response::stitch_integration_segments(segments).ok()
}

/// Merge armed-coast sub-segments into ONE dense interval result covering the
/// full tick span: times/states/derivatives concatenated with duplicated seam
/// rows collapsed (each sub-segment starts exactly at the previous refined
/// event row). K4 lane-dynamics safety arming.
fn stitch_for_interval(
    segments: &[super::response::IntegrationSegment],
) -> LeibnizResult<crate::dynamics::integrators::IntegrationResult> {
    super::response::stitch_integration_segments(segments)
}

// ── Coast helper ────────────────────────────────────────────────────────────

/// Coast from `current_time` to `target_time`, tracking events via the
/// dispatcher's built-in integrator event detection. Records the resulting
/// segment into the builder.
///
/// Returns the final state, arrival metadata, and the recorded segment result.
struct CoastToResult {
    final_state: Vec<f64>,
    arrived_time: f64,
    terminal_hit: bool,
    result: Option<crate::dynamics::integrators::IntegrationResult>,
}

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
) -> LeibnizResult<CoastToResult> {
    if target_time - current_time <= 1.0e-14 {
        return Ok(CoastToResult {
            final_state: current_state.to_vec(),
            arrived_time: current_time,
            terminal_hit: false,
            result: None,
        });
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
        // Built-in follow-up action (fast path, unchanged numerics).
        let mut action = if options.terminal {
            EventAction::Stop
        } else {
            EventAction::Continue
        };

        // Post-detection enrichment: route the already-computed bracket
        // (segment start state → final state) through the EventDispatcher's
        // check_crossings/refine/characterize API. This runs at most once per
        // detected event (never in the per-step loop) and only refines the
        // recorded follow-up *action* and locator index; the reported event
        // epoch/state remain the integrator's own refined values, so response
        // numerics are unchanged. Terminal events do not bracket (final state
        // sits on the surface) and keep the built-in `Stop` action.
        let mut event_index = 0;
        if dispatcher.refined_events_enabled() && !options.terminal {
            // For a non-terminal event the integrator continues past the
            // crossing, so `final_state` (== the integrator's refined event
            // state) sits exactly on the switching surface and would make the
            // enrichment bracket degenerate (no sign change). Bracket instead
            // against the segment's true end-of-coast state at `arrived_time`
            // (the last row of the dense output), which lies on the far side
            // of the surface so `check_crossings` can re-locate the crossing.
            let dim = coast_dynamics.dim();
            let segment_end_state = leg
                .states_flat
                .chunks_exact(dim)
                .next_back()
                .map_or(final_state.as_slice(), |row| row);
            let mut crossings = Vec::new();
            // Enrichment is best-effort: `refine` evaluates the dynamics RHS
            // on interpolated bracket states the integrator itself never
            // sampled, and a model that rejects such states (e.g. inside a
            // central body) must not turn a successful propagation into an
            // error. On failure, keep the integrator's own action.
            match dispatcher.enrich_event(
                coast_dynamics,
                current_time,
                current_state,
                arrived_time,
                segment_end_state,
                &mut crossings,
            ) {
                Ok(Some((refined, enriched_action))) => {
                    tracing::debug!(
                        "event enrichment: locator {} refined crossing at t={} (direction {})",
                        refined.event_index,
                        refined.t_event,
                        refined.direction
                    );
                    event_index = refined.event_index;
                    action = enriched_action;
                }
                Ok(None) => {}
                Err(e) => {
                    tracing::debug!("event enrichment failed; keeping integrator action: {e}");
                }
            }
        }

        builder.push_event(EventRecord {
            event_index,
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
        result: result.clone(),
        segment_index: *next_segment_index,
        is_burn_segment: false,
    });
    *next_segment_index += 1;

    Ok(CoastToResult {
        final_state,
        arrived_time,
        terminal_hit,
        result: Some(result),
    })
}

// ── Rigid-body ZOH coast segmentation ───────────────────────────────────────

struct PropagationHeldCommands(ActuatorCommands);

impl ActuatorCommandSource for PropagationHeldCommands {
    fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
        Some(&self.0)
    }

    fn discontinuity_times(&self) -> &[f64] {
        &[]
    }
}

fn segment_steps_for_span(
    start_time_s: f64,
    end_time_s: f64,
    span_start_s: f64,
    span_end_s: f64,
    requested_grid_len: usize,
    steps_cap: usize,
) -> usize {
    let span = span_end_s - span_start_s;
    let steps_cap = steps_cap.max(2);
    if span > 0.0 {
        (((end_time_s - start_time_s) / span) * requested_grid_len as f64).ceil() as usize
    } else {
        steps_cap
    }
    .clamp(2, steps_cap)
}

/// Coast a rigid-body propagation across the full span, splitting the
/// integration at every ZOH command discontinuity strictly inside the open
/// interval `(t_start, t_end)` so adaptive integrators never step across a
/// command discontinuity, and renormalizing the flat handoff state's
/// quaternion block between segments (the plan-frozen
/// renormalize-between-segments hook).
///
/// Exact ZOH semantics: the schedule's per-segment hold is set to each
/// segment's start time before the coast and cleared after it, so every
/// integrator stage evaluation inside a segment — including the final
/// stages evaluated exactly at the segment's closed right endpoint — sees
/// the segment's own command (a raw right-continuous lookup would hand
/// those endpoint stages the NEXT command; see `ZohCommandSchedule`).
///
/// Dense-output scaling: each segment's densification floor is
/// proportional to its share of the requested grid (`steps` caps it). A
/// flat per-segment floor of `t_eval.len()` would multiply total
/// dense-output rows by the segment count — `O(tick_count * t_eval.len())`
/// for a ZOH schedule — whereas the proportional floor keeps total rows at
/// `O(t_eval.len() + 2 * segment_count)`.
///
/// Recorded trajectory rows are deliberately NOT renormalized here:
/// `stitch_integration_segments` replaces each overlapping boundary row with
/// the NEXT segment's first row (which starts from the renormalized handoff),
/// and output-grid rows are renormalized by `Trajectory::sample_at` when the
/// response is resampled onto the requested grid.
///
/// Stops early when a terminal event fires inside a segment.
#[allow(clippy::too_many_arguments)]
fn coast_rigid_body_segments(
    coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    y0: Vec<f64>,
    requested_t_eval: &[f64],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps: usize,
    dispatcher: &EventDispatcher,
    builder: &mut ResponseBuilder,
    layout: RigidBodyLayout,
    schedule: &ZohCommandSchedule,
) -> LeibnizResult<()> {
    let [t_start, t_end] = t_span;
    // Consecutive sub-interval targets: every command discontinuity strictly
    // inside (t_start, t_end), then t_end, covering [t_start, t_end].
    let mut targets: Vec<f64> = schedule
        .discontinuity_times()
        .iter()
        .copied()
        .filter(|&tick| tick > t_start && tick < t_end)
        .collect();
    targets.push(t_end);

    let grid_len = requested_t_eval.len();

    let mut current_state = y0;
    let mut current_time = t_start;
    let mut next_segment_index = 0usize;
    let segment_count = targets.len();
    for (segment, target) in targets.into_iter().enumerate() {
        // Densification floor proportional to this segment's share of the
        // requested grid (at least the 2 segment endpoints, capped at the
        // full-grid floor the maneuver path uses).
        let segment_steps =
            segment_steps_for_span(current_time, target, t_start, t_end, grid_len, steps);
        // Per-segment ZOH hold: resolve the command ONCE at the segment
        // start and hold it for every stage evaluation over the CLOSED
        // segment (exact ZOH; cleared before the error propagates or the
        // next segment begins).
        schedule.begin_segment_hold(current_time);
        let coast_result = coast_to(
            coast_dynamics,
            &current_state,
            current_time,
            target,
            requested_t_eval,
            integrator,
            segment_steps,
            dispatcher,
            builder,
            &mut next_segment_index,
        );
        schedule.end_segment_hold();
        let outcome = coast_result?;
        current_state = outcome.final_state;
        current_time = outcome.arrived_time;
        if outcome.terminal_hit {
            break;
        }
        if segment + 1 < segment_count {
            renormalize_rigid_body_handoff(&mut current_state, layout)?;
        }
    }
    Ok(())
}

/// Renormalize the quaternion block of a rigid-body handoff state in place
/// (frozen scalar-first Hamilton convention, homed in
/// `math/numerics/quaternion.rs`).
fn renormalize_rigid_body_handoff(state: &mut [f64], layout: RigidBodyLayout) -> LeibnizResult<()> {
    let offset = layout.quat_offset();
    if state.len() < offset + 4 {
        return Err(crate::runtime::errors::LeibnizError::validation(format!(
            "rigid-body handoff state length {} is shorter than the layout \
             quaternion block end {}",
            state.len(),
            offset + 4
        )));
    }
    let q = [
        state[offset],
        state[offset + 1],
        state[offset + 2],
        state[offset + 3],
    ];
    let normalized = crate::math::numerics::quaternion::quat_normalize(q).ok_or_else(|| {
        crate::runtime::errors::LeibnizError::validation(
            "rigid-body quaternion norm degenerated at a command segment boundary",
        )
    })?;
    state[offset..offset + 4].copy_from_slice(&normalized);
    Ok(())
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
    /// M3: rigid-body composition spec (coupled layouts only).
    rigid_body: Option<RigidBodySpec>,
    /// M3: right-continuous ZOH actuator command schedule.
    attitude_commands: Option<Arc<ZohCommandSchedule>>,
}

struct PropagationContext {
    parts: PreparedRequestParts,
    model_spec: ModelSpec,
    environment: Option<Arc<dyn EnvironmentQuery>>,
    perturbations: Vec<PerturbationConfig>,
    /// Whether `model_spec` came from a base-model override (a PURE base such
    /// as `two_body(mu)` lane truth): the scenario-resolved environment then
    /// stays out of the compiled dynamics (no perturbation layering and no
    /// model/environment family coupling), matching the fallback truth this
    /// path replaced, while remaining available for command compilation.
    pure_base_model: bool,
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
                rigid_body: None,
                attitude_commands: None,
            },
            model_spec,
            environment: shared_context.environment_arc(),
            perturbations: Vec::new(),
            pure_base_model: false,
        })
    }

    fn from_request(
        validated: Validated<PropagationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let request = validated.as_ref();
        let requirements = request.environment_resolution_requirements()?;
        let shared_context = SharedPropagationContext::from_scenario_with_requirements(
            request.scenario_spec().as_ref(),
            request.t_eval(),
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
        let base_model_override = request.base_model_override().cloned();
        // A base-model override (e.g. `two_body(mu)` coupled truth) replaces the
        // scenario force model wholesale, so it defines a PURE base: the
        // scenario-derived orbital perturbations (drag/SRP/J2/third-body) must
        // NOT be layered on top. This matches the coupled ADCS/RPO fallback truth
        // it replaces, which builds a pure two-body base with `environment=None`
        // (see adcs/simulation/service.rs coupled prepare). Scenario dynamics
        // (no override) keep the full perturbation set as before.
        let has_base_model_override = base_model_override.is_some();
        let parts = PreparedPropagation::split_request(request, origin)?;
        let model_spec = base_model_override.unwrap_or_else(|| shared_context.model_spec().clone());
        let environment = shared_context.environment_arc();
        let perturbations = if has_base_model_override {
            Vec::new()
        } else if let Some(environment) = environment.as_ref() {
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
            pure_base_model: has_base_model_override,
        })
    }

    fn prepare(self) -> LeibnizResult<PreparedPropagation<'static>> {
        let PropagationContext {
            parts,
            model_spec,
            environment,
            perturbations,
            pure_base_model,
        } = self;
        let parts = PreparedPropagation::promote_runtime_mass_state(parts, &perturbations)?;
        // A pure base-model override compiles without the scenario-resolved
        // environment: an overridden `two_body(mu)` lane inside e.g. an n-body
        // scenario is deliberate (the override replaces the scenario force
        // model wholesale), so the model/environment family validation must
        // not reject it.
        let dynamics_environment = if pure_base_model {
            None
        } else {
            environment.clone()
        };
        let prepared = PreparedPropagation::prepare_compiled_dynamics(
            model_spec.clone(),
            dynamics_environment,
            perturbations.clone(),
            Vec::new(),
            parts.state_layout,
            parts.rigid_body.clone(),
            parts
                .attitude_commands
                .clone()
                .map(|schedule| schedule as Arc<dyn ActuatorCommandSource>),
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
    /// M3: ZOH command schedule for tick segmentation in `run_prepared`.
    attitude_commands: Option<Arc<ZohCommandSchedule>>,
    /// M3: rigid-body layout for quaternion renormalization between
    /// segments in `run_prepared`.
    rigid_body_layout: Option<RigidBodyLayout>,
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
        let (
            spacecraft,
            initial_state,
            _scenario,
            maneuver_plan,
            options,
            rigid_body,
            attitude_commands,
        ) = request.into_parts();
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
            rigid_body,
            attitude_commands,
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
            // M3: mass-sensitive rigid-body propagation (drag/SRP; finite
            // burns are rejected for rigid-body requests at validation)
            // carries its mass in-state — no promotion, only structural
            // checks. Non-mass-sensitive rigid-body requests never reach
            // this match (early return above).
            StateLayout::RigidBody(layout) => {
                if !layout.has_mass() {
                    return Err(crate::runtime::errors::LeibnizError::validation(
                        "mass-sensitive propagation (drag or SRP) over a rigid-body \
                         layout requires a has_mass rigid-body layout so the mass \
                         state lives in the flat state; rebuild the RigidBodyLayout \
                         with has_mass = true",
                    ));
                }
                if parts.y0.len() != layout.dim() {
                    return Err(crate::runtime::errors::LeibnizError::validation(format!(
                        "RigidBody runtime propagation expected a {}-element state vector, got {}",
                        layout.dim(),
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
        rigid_body: Option<RigidBodySpec>,
        attitude_commands: Option<Arc<dyn ActuatorCommandSource>>,
    ) -> LeibnizResult<PreparedDynamics<'static>> {
        let mut request = DynamicsRequest::new(
            model_spec,
            environment,
            perturbations,
            maneuver_forces,
            state_layout,
        );
        if let Some(spec) = rigid_body {
            request = request.with_rigid_body(spec);
        }
        if let Some(source) = attitude_commands {
            request = request.with_attitude_commands(source);
        }
        let validated_dynamics = Validatable::validate(request)?;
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
                        None,
                        None,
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
            rigid_body,
            attitude_commands,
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
            attitude_commands,
            rigid_body_layout: rigid_body.map(|spec| spec.layout),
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

    /// Minimal constant-velocity model: `x(t) = x0 + vx*t`. A `PlaneCrossing`
    /// event on component 0 has exactly one zero-crossing over a coast.
    struct LinearDriftModel;

    impl crate::dynamics::dynamics::DynamicsModel for LinearDriftModel {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
        fn name(&self) -> &'static str {
            "linear-drift-coast-test"
        }
        fn dim(&self) -> usize {
            6
        }
        fn rhs(
            &self,
            _t: f64,
            y: &[f64],
            dy: &mut [f64],
        ) -> crate::runtime::errors::LeibnizResult<()> {
            dy[0] = y[3];
            dy[1] = y[4];
            dy[2] = y[5];
            dy[3] = 0.0;
            dy[4] = 0.0;
            dy[5] = 0.0;
            Ok(())
        }
        fn context(&self) -> crate::dynamics::dynamics::context::DynamicsContext {
            crate::dynamics::dynamics::context::DynamicsContext::inertial_translational()
        }
    }

    /// End-to-end coverage of the production event-enrichment wiring: a
    /// non-terminal coast that crosses a plane must record an event whose
    /// follow-up action is the refined-event `ResetState`, produced by
    /// `coast_to` routing the already-computed segment bracket through the
    /// `EventDispatcher::enrich_event` (check_crossings / refine → shared
    /// `brent_try` / characterize) API. This exercises the non-test code path
    /// in `coast_to`, not just the dispatcher unit itself.
    #[test]
    fn coast_to_records_reset_state_for_non_terminal_plane_crossing() {
        use super::super::{
            event_dispatch::{EventAction, EventDispatcher},
            events::{EventLocator, EventOptions},
        };

        let model = LinearDriftModel;
        // Start at x = +1 with vx = -1 so x crosses 0 at t = 1 over [0, 2].
        let current_state = [1.0, 0.0, 0.0, -1.0, 0.0, 0.0];
        let integrator = super::IntegratorConfig::from_method_str(
            "rk45", 5, 1.0e-10, 1.0e-12, 1.0e6, 1.0e-15, 100_000,
        )
        .expect("valid integrator config");

        let dispatcher = EventDispatcher::new(
            vec![EventLocator::PlaneCrossing {
                component: 0,
                value: 0.0,
            }],
            EventOptions {
                direction: 0,
                terminal: false,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        )
        .with_refined_events(true);

        let mut builder = super::ResponseBuilder::new();
        let mut next_segment_index = 0usize;
        let outcome = super::coast_to(
            &model,
            &current_state,
            0.0,
            2.0,
            &[0.0, 2.0],
            integrator,
            8,
            &dispatcher,
            &mut builder,
            &mut next_segment_index,
        )
        .expect("coast should succeed");

        assert!(
            !outcome.terminal_hit,
            "non-terminal event must not stop the coast"
        );
        let events = builder.events();
        assert_eq!(events.len(), 1, "one plane crossing should be recorded");
        match &events[0].action_taken {
            EventAction::ResetState(state) => {
                assert_eq!(state.len(), 6);
                assert!(
                    state[0].abs() < 1.0e-6,
                    "refined ResetState should sit on the plane, got x = {}",
                    state[0]
                );
            }
            other => panic!("expected refined-event ResetState from wiring, got {other:?}"),
        }
    }
}

/// M3 rigid-body ZOH propagation tests (plan key tests for the
/// m3-propagation-zoh package): service-vs-manual-reference agreement,
/// conservation invariants, requested-grid resampling, request validation
/// combinations, and the mass-state promotion arm.
#[cfg(test)]
mod rigid_body_m3_tests {
    use std::sync::Arc;

    use super::{PreparedFrameOrigin, PreparedPropagation, PreparedRequestParts};
    use crate::{
        dynamics::{
            attitude::{
                ActuatorCommandSource, ActuatorCommands, ActuatorSuiteSpec, ReferenceOrbit,
                RigidBodySpec, ZohCommandSchedule,
            },
            cr3bp::Cr3bpDynamicSystem,
            dynamics::{
                DynamicsRequest, ModelSpec,
                perturbations::{DragConfig, PerturbationConfig},
                prepare_dynamics,
            },
            integrators::{self, IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, OutputSampling,
                PropagationOptions, PropagationRequest, PropagationService,
            },
        },
        environment::{atmosphere::AtmosphereConfig, bodies::BodyRegistry, frames::FrameOrigin},
        math::numerics::quaternion::{Quat, quat_from_axis_angle, quat_normalize, quat_rotate},
        mission::{
            attitude::{MassProperties, ReactionWheelSpec},
            scenario::{BodyId, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            rigid_body_layout::RigidBodyLayout,
            state_layout::StateLayout,
            units::{AreaM2, BodyRadiusKm, GravParam},
            validation::{Validatable, Validated},
        },
    };

    // ── Fixtures ────────────────────────────────────────────────────────────

    const LEO_RADIUS_KM: f64 = 6_778.0;
    const INERTIA_DIAG: [f64; 3] = [120.0, 100.0, 80.0];
    const WHEEL_AXIS: [f64; 3] = [0.0, 0.0, 1.0];
    const WHEEL_ROTOR_INERTIA_KG_M2: f64 = 0.05;
    const WHEEL_MAX_TORQUE_NM: f64 = 0.2;
    const OMEGA0_RAD_S: [f64; 3] = [0.01, -0.02, 0.03];

    struct StubSpice;

    impl crate::environment::spice::SpiceBackend for StubSpice {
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
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn context() -> Context<'static> {
        let spice: &'static StubSpice = Box::leak(Box::new(StubSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    /// Registry gravitational parameter for Earth (km^3/s^2). The scenario
    /// resolution builds the two-body base from the body catalog, so the
    /// manual reference model must use the same value bit-for-bit (this
    /// catalog value plays the plan's nominal mu = 398600.4418 role).
    fn earth_mu_km3_s2() -> f64 {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .mu_km3_s2
    }

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties() -> MassProperties {
        MassProperties::new(
            diag(INERTIA_DIAG[0], INERTIA_DIAG[1], INERTIA_DIAG[2]),
            [0.0; 3],
        )
        .expect("SPD inertia should build")
    }

    /// The plan fixture layout: coupled, no mass block, 1 wheel => dim 14.
    fn coupled_wheel_layout() -> RigidBodyLayout {
        RigidBodyLayout::new(true, false, 1, 0).expect("layout should build")
    }

    fn wheel_suite(max_momentum_nms: f64) -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: vec![
                ReactionWheelSpec::new(
                    "rw-z",
                    WHEEL_AXIS,
                    WHEEL_MAX_TORQUE_NM,
                    max_momentum_nms,
                    WHEEL_ROTOR_INERTIA_KG_M2,
                )
                .expect("wheel spec should build"),
            ],
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        }
    }

    fn wheel_spec(max_momentum_nms: f64) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout: coupled_wheel_layout(),
            torques: Vec::new(),
            reference_orbit: None,
            actuators: Some(wheel_suite(max_momentum_nms)),
        }
    }

    fn wheel_command(torque_nm: f64) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm: vec![torque_nm],
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: Vec::new(),
        }
    }

    fn wheel_schedule(ticks: Vec<f64>, torques: Vec<f64>) -> ZohCommandSchedule {
        ZohCommandSchedule::new(ticks, torques.into_iter().map(wheel_command).collect())
            .expect("schedule should build")
    }

    fn spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn earth_scenario() -> Validated<ScenarioSpec> {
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

    /// Exactly-unit initial attitude (axis [1, 2, 2] / 3 has unit norm).
    fn initial_quaternion() -> Quat {
        quat_from_axis_angle([1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0], 0.7)
            .expect("unit axis-angle quaternion should build")
    }

    fn rigid_body_state(layout: RigidBodyLayout) -> SpacecraftState {
        let circular_speed = (earth_mu_km3_s2() / LEO_RADIUS_KM).sqrt();
        SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            layout,
            Some(([LEO_RADIUS_KM, 0.0, 0.0], [0.0, circular_speed, 0.0])),
            None,
            initial_quaternion(),
            OMEGA0_RAD_S,
            vec![0.0; layout.wheel_count()],
            Vec::new(),
        )
        .expect("rigid-body state should build")
    }

    fn dop853() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-12,
            atol: 1.0e-13,
            max_step: 1.0e6,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        }
    }

    fn grid(t_end: f64, step: f64) -> Vec<f64> {
        let count = (t_end / step).round() as usize;
        (0..=count).map(|index| step * index as f64).collect()
    }

    fn options(t_eval: Vec<f64>) -> PropagationOptions {
        PropagationOptions::new(
            t_eval,
            dop853(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build")
    }

    fn rigid_body_request(
        spec: RigidBodySpec,
        schedule: Option<ZohCommandSchedule>,
        t_eval: Vec<f64>,
    ) -> PropagationRequest {
        let mut request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            rigid_body_state(spec.layout),
            options(t_eval),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary")
        .with_rigid_body(spec);
        if let Some(schedule) = schedule {
            request = request.with_attitude_commands(schedule);
        }
        request
    }

    /// Inertial angular momentum `H_I = C_BI(q) (J_eff omega + s h)` for the
    /// diagonal-inertia, single z-wheel fixture
    /// (`J_eff = J_total - I_ws s s^T`).
    fn h_inertial(row: &[f64], layout: RigidBodyLayout) -> [f64; 3] {
        let qo = layout.quat_offset();
        let oo = layout.omega_offset();
        let wo = layout.wheel_offset();
        let q = [row[qo], row[qo + 1], row[qo + 2], row[qo + 3]];
        let omega = [row[oo], row[oo + 1], row[oo + 2]];
        let h_wheel = row[wo];
        let j_eff = [
            INERTIA_DIAG[0],
            INERTIA_DIAG[1],
            INERTIA_DIAG[2] - WHEEL_ROTOR_INERTIA_KG_M2,
        ];
        let h_body = [
            j_eff[0] * omega[0] + WHEEL_AXIS[0] * h_wheel,
            j_eff[1] * omega[1] + WHEEL_AXIS[1] * h_wheel,
            j_eff[2] * omega[2] + WHEEL_AXIS[2] * h_wheel,
        ];
        quat_rotate(q, h_body)
    }

    fn quat_row_norm(row: &[f64], layout: RigidBodyLayout) -> f64 {
        let qo = layout.quat_offset();
        (row[qo].powi(2) + row[qo + 1].powi(2) + row[qo + 2].powi(2) + row[qo + 3].powi(2)).sqrt()
    }

    /// Fixed reference implementation (plan-frozen): prepare the SAME
    /// `DynamicsRequest` through `prepare_dynamics`, drive
    /// `integrators::dispatch` per ZOH segment with the SAME per-segment
    /// command hold the service applies (exact ZOH: the segment's command
    /// is resolved once at the segment start and held over the closed
    /// segment), and renormalize the quaternion block at each interior
    /// command boundary exactly like the service. Returns one state row per
    /// requested time; a later segment's first row overwrites the shared
    /// boundary row, mirroring `stitch_integration_segments`.
    fn manual_zoh_reference(
        spec: &RigidBodySpec,
        schedule: &ZohCommandSchedule,
        y0: Vec<f64>,
        t_eval: &[f64],
        integrator: IntegratorConfig,
    ) -> Vec<Vec<f64>> {
        let schedule_arc = Arc::new(schedule.clone());
        let request = DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: GravParam::new(earth_mu_km3_s2()),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::RigidBody(spec.layout),
        )
        .with_rigid_body(spec.clone())
        .with_attitude_commands(Arc::clone(&schedule_arc) as Arc<dyn ActuatorCommandSource>);
        let prepared = prepare_dynamics(
            Validatable::validate(request).expect("reference dynamics request should validate"),
        )
        .expect("reference dynamics should prepare");
        let model = prepared.model.as_ref();
        let dim = model.dim();

        let t_start = t_eval[0];
        let t_end = *t_eval.last().expect("t_eval must be non-empty");
        let mut edges = vec![t_start];
        edges.extend(
            schedule
                .tick_times_s()
                .iter()
                .copied()
                .filter(|&tick| tick > t_start && tick < t_end),
        );
        edges.push(t_end);

        let mut rows: Vec<Option<Vec<f64>>> = vec![None; t_eval.len()];
        let mut current = y0;
        for (segment, window) in edges.windows(2).enumerate() {
            let (start, end) = (window[0], window[1]);
            let mut segment_grid: Vec<f64> = vec![start];
            segment_grid.extend(t_eval.iter().copied().filter(|&t| t > start && t < end));
            segment_grid.push(end);
            let mut rhs = |t: f64, y: &[f64], dy: &mut [f64]| model.rhs(t, y, dy);
            schedule_arc.begin_segment_hold(start);
            let result = integrators::dispatch(
                integrator,
                &mut rhs,
                &current,
                &segment_grid,
                false,
                None,
                &EventOptions::default(),
            )
            .expect("reference segment integration should succeed");
            schedule_arc.end_segment_hold();
            for (row_index, &row_time) in result.times.iter().enumerate() {
                if let Some(index) = t_eval.iter().position(|&t| (t - row_time).abs() <= 1.0e-9) {
                    rows[index] =
                        Some(result.states_flat[row_index * dim..(row_index + 1) * dim].to_vec());
                }
            }
            let last = result.times.len() - 1;
            current = result.states_flat[last * dim..(last + 1) * dim].to_vec();
            if segment + 2 < edges.len() {
                let offset = spec.layout.quat_offset();
                let normalized = quat_normalize([
                    current[offset],
                    current[offset + 1],
                    current[offset + 2],
                    current[offset + 3],
                ])
                .expect("reference handoff quaternion should be non-degenerate");
                current[offset..offset + 4].copy_from_slice(&normalized);
            }
        }
        rows.into_iter()
            .enumerate()
            .map(|(index, row)| {
                row.unwrap_or_else(|| panic!("reference row {index} was never produced"))
            })
            .collect()
    }

    // ── Plan key test: ZOH service vs manual segment reference ─────────────

    #[test]
    fn rigid_body_service_zoh_matches_manual_segment_reference() {
        let layout = coupled_wheel_layout();
        let spec = wheel_spec(5.0);
        let schedule = wheel_schedule(vec![0.0, 50.0], vec![0.05, -0.05]);
        let t_eval = grid(100.0, 10.0);
        let y0 = rigid_body_state(layout).to_state_vector();

        let response = PropagationService::propagate(
            rigid_body_request(spec.clone(), Some(schedule.clone()), t_eval.clone()),
            context(),
        )
        .expect("rigid-body ZOH propagation should succeed");
        let trajectory = &response.trajectory;
        assert_eq!(
            trajectory.times(),
            t_eval.as_slice(),
            "the response must land on the requested grid"
        );
        assert_eq!(trajectory.dim(), layout.dim());

        let reference = manual_zoh_reference(&spec, &schedule, y0, &t_eval, dop853());
        let dim = layout.dim();
        for (sample, &t) in t_eval.iter().enumerate() {
            let row = &trajectory.states_flat()[sample * dim..(sample + 1) * dim];
            for (component, (&got, &want)) in row.iter().zip(&reference[sample]).enumerate() {
                assert!(
                    (got - want).abs() <= 1.0e-9,
                    "state component {component} at t = {t}: service {got} vs manual \
                     reference {want} differ by {:.3e} (tolerance 1e-9)",
                    (got - want).abs()
                );
            }
        }
    }

    // ── Conservation invariants through a wheel spin-up ─────────────────────

    #[test]
    fn rigid_body_service_conserves_h_and_wheel_momentum() {
        // Same fixture with the wheel momentum limit raised to 50 N*m*s so
        // the 0.05 N*m x 600 s = 30 N*m*s ramp stays clear of the momentum
        // saturation rule (the closed-form hdot = u bookkeeping under test
        // would otherwise clamp at the plan suite's 5 N*m*s limit).
        let layout = coupled_wheel_layout();
        let spec = wheel_spec(50.0);
        let schedule = wheel_schedule(vec![0.0], vec![0.05]);
        let t_eval = grid(600.0, 60.0);

        let response = PropagationService::propagate(
            rigid_body_request(spec, Some(schedule), t_eval.clone()),
            context(),
        )
        .expect("constant-torque rigid-body propagation should succeed");
        let trajectory = &response.trajectory;
        assert_eq!(trajectory.times(), t_eval.as_slice());

        let dim = layout.dim();
        let rows: Vec<&[f64]> = (0..t_eval.len())
            .map(|sample| &trajectory.states_flat()[sample * dim..(sample + 1) * dim])
            .collect();

        // Wheel momentum bookkeeping: h(600) = h0 + u * t = 0 + 0.05 * 600.
        let final_momentum = rows[rows.len() - 1][layout.wheel_offset()];
        assert!(
            (final_momentum - 30.0).abs() <= 1.0e-9,
            "final wheel momentum {final_momentum} must equal 0.05 * 600 = 30 within 1e-9"
        );

        // Total inertial angular momentum is conserved through the spin-up
        // (wheel torque is internal; the fixture carries no torque models).
        let h0 = h_inertial(rows[0], layout);
        let h0_norm = (h0[0].powi(2) + h0[1].powi(2) + h0[2].powi(2)).sqrt();
        assert!(h0_norm > 0.0, "the fixture must start with nonzero H_I");
        for (sample, row) in rows.iter().enumerate() {
            let h = h_inertial(row, layout);
            let drift = ((h[0] - h0[0]).powi(2) + (h[1] - h0[1]).powi(2) + (h[2] - h0[2]).powi(2))
                .sqrt()
                / h0_norm;
            assert!(
                drift <= 1.0e-10,
                "H_I relative drift {drift:.3e} at sample {sample} exceeds 1e-10"
            );
        }

        // The final quaternion stays unit to well within 1e-9.
        let final_norm = quat_row_norm(rows[rows.len() - 1], layout);
        assert!(
            (final_norm - 1.0).abs() <= 1.0e-9,
            "final quaternion norm {final_norm} must be unit within 1e-9"
        );
    }

    // ── Exact ZOH bookkeeping across interior command boundaries ────────────

    /// Plan M3 oracle (ZOH vs fixed-step reference, 1e-9): the propagated
    /// wheel momentum must reproduce the exact ZOH bookkeeping
    /// `h(t) = sum_j u_j * dt_j` through INTERIOR command boundaries.
    ///
    /// Mutation check: without the per-segment command hold, the DOP853
    /// final stages evaluated exactly at each segment's right endpoint
    /// (c = 1) integrate a boundary sliver of the NEXT command, leaving a
    /// wheel-momentum artifact of about 1e-7 N*m*s per interior boundary
    /// that no rtol/atol/max_step tightening removes; the 1e-10 tolerance
    /// here fails in that regime and passes only with the hold.
    #[test]
    fn rigid_body_service_zoh_holds_exact_wheel_momentum_bookkeeping() {
        let layout = coupled_wheel_layout();
        let spec = wheel_spec(50.0);
        let ticks = [0.0, 50.0, 100.0, 150.0];
        let torques = [0.05, -0.03, 0.02, -0.05];
        let schedule = wheel_schedule(ticks.to_vec(), torques.to_vec());
        // Grid step 20 s: the interior boundaries at 50 and 150 s fall off
        // the output grid, the one at 100 s falls on it.
        let t_eval = grid(200.0, 20.0);

        let response = PropagationService::propagate(
            rigid_body_request(spec, Some(schedule), t_eval.clone()),
            context(),
        )
        .expect("multi-boundary rigid-body ZOH propagation should succeed");
        let trajectory = &response.trajectory;
        assert_eq!(trajectory.times(), t_eval.as_slice());

        // Exact ZOH integral of the piecewise-constant torque profile
        // (command k held on [tick_k, tick_{k+1}), last held indefinitely).
        let exact_momentum = |t: f64| -> f64 {
            let mut h = 0.0;
            for (k, &tick) in ticks.iter().enumerate() {
                let end = ticks.get(k + 1).copied().unwrap_or(f64::INFINITY);
                if t > tick {
                    h += torques[k] * (t.min(end) - tick);
                }
            }
            h
        };

        let dim = layout.dim();
        for (sample, &t) in t_eval.iter().enumerate() {
            let h = trajectory.states_flat()[sample * dim + layout.wheel_offset()];
            let want = exact_momentum(t);
            assert!(
                (h - want).abs() <= 1.0e-10,
                "wheel momentum at t = {t}: {h} vs exact ZOH bookkeeping {want} \
                 (error {:.3e} > 1e-10; boundary stages leaked the next command)",
                (h - want).abs()
            );
        }
    }

    // ── Dense-output row scaling across many ZOH segments ───────────────────

    /// Per-segment output densification must scale with each segment's own
    /// share of the requested grid, not with the full grid length: a flat
    /// per-segment floor of `t_eval.len()` makes total dense-output rows
    /// grow as tick_count x t_eval.len() (tens of terabytes at the plan's
    /// 10 Hz-for-a-day regime). 50 ticks x 501 grid points must stay near
    /// 501 + 2 * 50 rows, not 50 * 501.
    #[test]
    fn rigid_body_zoh_dense_rows_scale_with_grid_share_not_tick_count() {
        use super::super::event_dispatch::EventDispatcher;

        let spec = wheel_spec(50.0);
        let layout = spec.layout;
        let tick_count = 50usize;
        let ticks: Vec<f64> = (0..tick_count).map(|k| 2.0 * k as f64).collect();
        let torques: Vec<f64> = (0..tick_count)
            .map(|k| if k % 2 == 0 { 0.05 } else { -0.05 })
            .collect();
        let schedule_arc = Arc::new(wheel_schedule(ticks, torques));
        let t_eval = grid(100.0, 0.2); // 501 requested points
        let y0 = rigid_body_state(layout).to_state_vector();

        // The same prepared dynamics stack the service builds.
        let request = DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: GravParam::new(earth_mu_km3_s2()),
            },
            None,
            Vec::new(),
            Vec::new(),
            StateLayout::RigidBody(layout),
        )
        .with_rigid_body(spec)
        .with_attitude_commands(Arc::clone(&schedule_arc) as Arc<dyn ActuatorCommandSource>);
        let prepared = prepare_dynamics(
            Validatable::validate(request).expect("dynamics request should validate"),
        )
        .expect("rigid-body dynamics should prepare");

        let dispatcher = EventDispatcher::new(Vec::new(), EventOptions::default());
        let mut builder = super::ResponseBuilder::new();
        super::coast_rigid_body_segments(
            prepared.model.as_ref(),
            y0,
            &t_eval,
            [0.0, 100.0],
            dop853(),
            t_eval.len().max(2),
            &dispatcher,
            &mut builder,
            layout,
            schedule_arc.as_ref(),
        )
        .expect("segmented rigid-body coast should succeed");

        assert_eq!(
            builder.segments().len(),
            tick_count,
            "one integration segment per ZOH interval"
        );
        let total_rows: usize = builder
            .segments()
            .iter()
            .map(|segment| segment.result.times.len())
            .sum();
        // Natural rows: 450 interior grid points + 2 endpoints per segment
        // = 550; allow slack for densification floors. The pre-fix flat
        // floor produced >= 50 * 501 = 25_050 rows.
        let bound = t_eval.len() + 3 * tick_count;
        assert!(
            total_rows <= bound,
            "dense-output rows ({total_rows}) exceed the grid-share bound \
             ({bound}); a flat per-segment floor multiplies rows by the \
             tick count"
        );
    }

    // ── Schedule/span overlap validation (time-base mismatch guard) ─────────

    /// A schedule whose tick times never intersect the closed requested
    /// span silently applies the wrong command history (all ticks before
    /// t_start: only the LAST command is held over the whole span; all
    /// ticks after t_end: the schedule is ignored entirely). Request
    /// validation must reject all three disjoint layouts and keep accepting
    /// ticks on the closed span boundary.
    #[test]
    fn rigid_body_request_rejects_schedule_disjoint_from_span() {
        fn expect_span_rejection(schedule: ZohCommandSchedule, what: &str) {
            let request = rigid_body_request(wheel_spec(5.0), Some(schedule), grid(100.0, 10.0));
            let err = match PropagationRequest::validate(&request) {
                Ok(()) => panic!("{what} must be rejected"),
                Err(err) => err,
            };
            assert!(
                matches!(err, LeibnizError::Validation(_)),
                "{what}: expected LeibnizError::Validation, got {err:?}"
            );
            let message = err.to_string();
            assert!(
                message.contains("intersect the propagation span") && message.contains("time base"),
                "{what}: unexpected error message: {message}"
            );
        }

        // Mission-relative ticks against an epoch-anchored span (all ticks
        // before t_start).
        expect_span_rejection(
            wheel_schedule(vec![-200.0, -100.0], vec![0.05, -0.05]),
            "a schedule entirely before the span",
        );
        // The opposite offset (all ticks after t_end).
        expect_span_rejection(
            wheel_schedule(vec![7.0e8, 7.0e8 + 10.0], vec![0.05, -0.05]),
            "a schedule entirely after the span",
        );
        // Straddling ticks with none inside the span.
        expect_span_rejection(
            wheel_schedule(vec![-100.0, 7.0e8], vec![0.05, -0.05]),
            "a straddling schedule with no tick inside the span",
        );

        // Ticks exactly on the closed span boundary stay valid.
        PropagationRequest::validate(&rigid_body_request(
            wheel_spec(5.0),
            Some(wheel_schedule(vec![0.0], vec![0.05])),
            grid(100.0, 10.0),
        ))
        .expect("a tick exactly at t_start intersects the closed span");
        PropagationRequest::validate(&rigid_body_request(
            wheel_spec(5.0),
            Some(wheel_schedule(vec![100.0], vec![0.05])),
            grid(100.0, 10.0),
        ))
        .expect("a tick exactly at t_end intersects the closed span");
    }

    // ── Requested-grid resampling across many command segments ──────────────

    #[test]
    fn rigid_body_response_resamples_to_requested_grid() {
        let layout = coupled_wheel_layout();
        let spec = wheel_spec(5.0);
        let schedule = wheel_schedule(
            vec![0.0, 20.0, 40.0, 60.0, 80.0],
            vec![0.05, -0.05, 0.05, -0.05, 0.05],
        );
        let t_eval = grid(100.0, 10.0);

        let response = PropagationService::propagate(
            rigid_body_request(spec, Some(schedule), t_eval.clone()),
            context(),
        )
        .expect("multi-tick rigid-body propagation should succeed");
        let trajectory = &response.trajectory;

        // Segment boundaries at 20/40/60/80 s densify the stitched output;
        // the response must land back on the requested grid exactly.
        assert_eq!(trajectory.times(), t_eval.as_slice());

        // Every output quaternion row is unit: `Trajectory::sample_at`
        // renormalizes rigid-body quaternion blocks during resampling.
        let dim = layout.dim();
        for sample in 0..t_eval.len() {
            let row = &trajectory.states_flat()[sample * dim..(sample + 1) * dim];
            let norm = quat_row_norm(row, layout);
            assert!(
                (norm - 1.0).abs() <= 1.0e-9,
                "quaternion row {sample} norm {norm} must be unit within 1e-9"
            );
        }
    }

    // ── Request validation combinations ─────────────────────────────────────

    #[test]
    fn rigid_body_request_validation_covers_m3_combinations() {
        fn expect_validation(request: &PropagationRequest, needle: &str, what: &str) {
            let err = match PropagationRequest::validate(request) {
                Ok(()) => panic!("{what} must be rejected"),
                Err(err) => err,
            };
            assert!(
                matches!(err, LeibnizError::Validation(_)),
                "{what}: expected LeibnizError::Validation, got {err:?}"
            );
            assert!(
                err.to_string().contains(needle),
                "{what}: error {err:?} must contain {needle:?}"
            );
        }

        let bare_layout = RigidBodyLayout::new(true, false, 0, 0).expect("layout should build");
        let bare_spec = RigidBodySpec {
            mass_properties: mass_properties(),
            layout: bare_layout,
            torques: Vec::new(),
            reference_orbit: None,
            actuators: None,
        };

        // (1) Rigid-body initial state without a composition spec.
        let no_spec = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            rigid_body_state(coupled_wheel_layout()),
            options(grid(100.0, 10.0)),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary");
        expect_validation(
            &no_spec,
            "with_rigid_body",
            "a rigid-body state without a spec",
        );

        // (2) Spec/state layout mismatch (the state carries a wheel block the
        // spec layout lacks).
        let mismatched = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            rigid_body_state(coupled_wheel_layout()),
            options(grid(100.0, 10.0)),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary")
        .with_rigid_body(bare_spec.clone());
        expect_validation(
            &mismatched,
            "matching the rigid-body spec layout",
            "a spec/state layout mismatch",
        );

        // (3) Attitude-only specs WITHOUT a reference orbit are rejected (they
        // propagate at the dynamics layer); K2 accepts them WITH a reference
        // orbit, which supplies the analytic translational context.
        let attitude_only_layout =
            RigidBodyLayout::new(false, false, 0, 0).expect("layout should build");
        let mu = earth_mu_km3_s2();
        let attitude_only_state = || {
            SpacecraftState::rigid_body(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                attitude_only_layout,
                None,
                None,
                initial_quaternion(),
                OMEGA0_RAD_S,
                Vec::new(),
                Vec::new(),
            )
            .expect("attitude-only state should build")
        };
        let attitude_only_no_orbit = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            attitude_only_state(),
            options(grid(100.0, 10.0)),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary")
        .with_rigid_body(RigidBodySpec {
            mass_properties: mass_properties(),
            layout: attitude_only_layout,
            torques: Vec::new(),
            reference_orbit: None,
            actuators: None,
        });
        expect_validation(
            &attitude_only_no_orbit,
            "reference orbit",
            "an attitude-only rigid-body spec without a reference orbit",
        );

        let attitude_only_with_orbit =
            PropagationRequest::from_scenario_spec_with_spacecraft_state(
                earth_scenario(),
                spacecraft(),
                attitude_only_state(),
                options(grid(100.0, 10.0)),
                ManeuverPlan::default(),
            )
            .expect("rigid-body construction defers request validation to the service boundary")
            .with_rigid_body(RigidBodySpec {
                mass_properties: mass_properties(),
                layout: attitude_only_layout,
                torques: Vec::new(),
                reference_orbit: Some(ReferenceOrbit::Kepler {
                    mu_km3_s2: mu,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (mu / 7000.0).sqrt(), 0.0],
                }),
                actuators: None,
            });
        PropagationRequest::validate(&attitude_only_with_orbit)
            .expect("attitude-only rigid body with a reference orbit should validate under K2");

        // (4) Non-empty maneuver plans stay translational-only; the message
        // names the offending layout.
        let with_plan = rigid_body_request(wheel_spec(5.0), None, grid(100.0, 10.0)).with_plan(
            ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
                10.0,
                [0.0, 0.01, 0.0],
            ))])
            .expect("plan should validate")
            .into_inner(),
        );
        expect_validation(
            &with_plan,
            "maneuver propagation requires a translational initial_state layout",
            "a rigid-body request with a maneuver plan",
        );

        // (5a) Attitude commands without an actuator suite.
        let commands_without_suite = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            rigid_body_state(bare_layout),
            options(grid(100.0, 10.0)),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary")
        .with_rigid_body(bare_spec)
        .with_attitude_commands(
            ZohCommandSchedule::new(vec![0.0], vec![ActuatorCommands::zeros(0, 0, 0, 0)])
                .expect("schedule should build"),
        );
        expect_validation(
            &commands_without_suite,
            "actuator suite",
            "attitude commands without an actuator suite",
        );

        // (5b) Schedule/suite wheel-count mismatch names field + both counts.
        let two_wheel_schedule = ZohCommandSchedule::new(
            vec![0.0],
            vec![ActuatorCommands {
                wheel_torques_nm: vec![0.05, -0.05],
                mtq_dipoles_a_m2: Vec::new(),
                rcs_throttles: Vec::new(),
                cmg_gimbal_rates_rad_s: Vec::new(),
            }],
        )
        .expect("schedule should build");
        let mismatched_counts =
            rigid_body_request(wheel_spec(5.0), Some(two_wheel_schedule), grid(100.0, 10.0));
        let err = match PropagationRequest::validate(&mismatched_counts) {
            Ok(()) => panic!("a schedule/suite wheel-count mismatch must be rejected"),
            Err(err) => err,
        };
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(
            message.contains("wheel_torques_nm")
                && message.contains("count 2")
                && message.contains("count 1"),
            "the mismatch must name the field and both counts: {message}"
        );

        // (6) CR3BP scenarios cannot host rigid bodies.
        let cr3bp_scenario = ScenarioSpec::new(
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
        let cr3bp_layout = coupled_wheel_layout();
        let cr3bp_state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("EM_ROT"),
            cr3bp_layout,
            Some(([0.8, 0.0, 0.05], [0.0, 0.2, 0.0])),
            None,
            initial_quaternion(),
            OMEGA0_RAD_S,
            vec![0.0],
            Vec::new(),
        )
        .expect("cr3bp rigid-body state should build");
        let cr3bp = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            cr3bp_scenario,
            spacecraft(),
            cr3bp_state,
            options(grid(100.0, 10.0)),
            ManeuverPlan::default(),
        )
        .expect("rigid-body construction defers request validation to the service boundary")
        .with_rigid_body(wheel_spec(5.0));
        expect_validation(&cr3bp, "two_body or n_body", "a cr3bp rigid-body request");

        // (7) The happy path validates.
        PropagationRequest::validate(&rigid_body_request(
            wheel_spec(5.0),
            Some(wheel_schedule(vec![0.0, 50.0], vec![0.05, -0.05])),
            grid(100.0, 10.0),
        ))
        .expect("the coupled 1-wheel ZOH fixture must validate");
    }

    // ── MTQ/truth-field pairing at the request boundary ─────────────────────

    /// Coupled layout with no wheel/gimbal blocks (dim 13) for MTQ fixtures.
    fn mtq_layout() -> RigidBodyLayout {
        RigidBodyLayout::new(true, false, 0, 0).expect("layout should build")
    }

    fn mtq_spec(
        magnetic_field: Option<crate::environment::magnetics::MagneticFieldConfig>,
    ) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout: mtq_layout(),
            torques: Vec::new(),
            reference_orbit: None,
            actuators: Some(ActuatorSuiteSpec {
                reaction_wheels: Vec::new(),
                magnetorquers: vec![
                    crate::mission::attitude::MagnetorquerSpec::new(
                        "mtq-x",
                        [1.0, 0.0, 0.0],
                        400.0,
                    )
                    .expect("magnetorquer spec should build"),
                ],
                magnetic_field,
                rcs: None,
                cmgs: Vec::new(),
            }),
        }
    }

    fn dipole_schedule(dipole_a_m2: f64) -> ZohCommandSchedule {
        ZohCommandSchedule::new(
            vec![0.0],
            vec![ActuatorCommands {
                wheel_torques_nm: Vec::new(),
                mtq_dipoles_a_m2: vec![dipole_a_m2],
                rcs_throttles: Vec::new(),
                cmg_gimbal_rates_rad_s: Vec::new(),
            }],
        )
        .expect("dipole schedule should build")
    }

    /// A direct rigid-body request with magnetorquers and a dipole schedule
    /// but NO magnetic field must fail validation naming the constraint —
    /// `ActuatorSuite::evaluate` silently skips the MTQ contribution without
    /// a field, so this configuration would otherwise propagate with zero
    /// magnetic torque (a B-dot detumble that never detumbles).
    #[test]
    fn rigid_body_mtq_without_field_is_rejected_at_the_request_boundary() {
        let request = rigid_body_request(
            mtq_spec(None),
            Some(dipole_schedule(50.0)),
            grid(100.0, 10.0),
        );
        let err = match PropagationRequest::validate(&request) {
            Ok(()) => panic!("an MTQ suite without a magnetic field must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains("magnetorquers") && message.contains("magnetic_field"),
            "the error must name the MTQ/field pairing constraint: {message}"
        );

        // The pairing gate also rejects a field-less MTQ suite WITHOUT a
        // dipole schedule (pre-unification suite-validation semantics: the
        // suite feeds the torque-evaluation path either way).
        let uncommanded = rigid_body_request(mtq_spec(None), None, grid(100.0, 10.0));
        assert!(
            PropagationRequest::validate(&uncommanded).is_err(),
            "a field-less MTQ suite must be rejected even without commands"
        );
    }

    /// The same request WITH a field validates and realizes nonzero
    /// magnetorquer torque: the commanded-dipole run diverges from the
    /// zero-dipole run (whose only rotational dynamics is torque-free Euler
    /// evolution).
    #[test]
    fn rigid_body_mtq_with_field_realizes_magnetic_torque() {
        let field = crate::environment::magnetics::MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2025.0,
            gmst0_rad: 0.3,
        };
        let layout = mtq_layout();
        let t_eval = grid(100.0, 10.0);
        let run = |dipole_a_m2: f64| -> Vec<f64> {
            let response = PropagationService::propagate(
                rigid_body_request(
                    mtq_spec(Some(field.clone())),
                    Some(dipole_schedule(dipole_a_m2)),
                    t_eval.clone(),
                ),
                context(),
            )
            .expect("MTQ propagation with a truth field should succeed");
            let trajectory = &response.trajectory;
            let dim = layout.dim();
            let last = trajectory.times().len() - 1;
            trajectory.states_flat()[last * dim..(last + 1) * dim].to_vec()
        };

        let with_dipole = run(200.0);
        let zero_dipole = run(0.0);
        let oo = layout.omega_offset();
        let omega_delta = (0..3)
            .map(|k| (with_dipole[oo + k] - zero_dipole[oo + k]).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            omega_delta > 1.0e-5,
            "a 200 A*m^2 dipole in a LEO dipole field must realize nonzero \
             magnetic torque (max angular-rate delta {omega_delta} rad/s)"
        );
    }

    // ── Segment-boundary quaternion renormalization hook ────────────────────

    #[test]
    fn renormalize_rigid_body_handoff_projects_and_rejects_degenerate() {
        let layout = coupled_wheel_layout();
        let mut state = vec![0.0; layout.dim()];
        let offset = layout.quat_offset();
        // A visibly non-unit quaternion block (norm 2).
        state[offset..offset + 4].copy_from_slice(&[2.0, 0.0, 0.0, 0.0]);
        super::renormalize_rigid_body_handoff(&mut state, layout)
            .expect("a non-degenerate quaternion renormalizes");
        assert_eq!(
            &state[offset..offset + 4],
            &[1.0, 0.0, 0.0, 0.0],
            "the quaternion block must be projected back onto the unit sphere"
        );

        // A degenerate (zero-norm) quaternion block errors with the frozen
        // boundary message.
        state[offset..offset + 4].copy_from_slice(&[0.0; 4]);
        let err = super::renormalize_rigid_body_handoff(&mut state, layout)
            .expect_err("a zero-norm quaternion must be rejected");
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        assert!(
            err.to_string()
                .contains("degenerated at a command segment boundary"),
            "unexpected error: {err}"
        );
    }

    // ── Mass-state promotion over rigid-body layouts ─────────────────────────

    #[test]
    fn promote_runtime_mass_state_handles_rigid_body_layouts() {
        fn parts(layout: RigidBodyLayout, y0: Vec<f64>) -> PreparedRequestParts {
            PreparedRequestParts {
                y0,
                state_layout: StateLayout::RigidBody(layout),
                t_eval: vec![0.0, 1.0],
                integrator: dop853(),
                event: None,
                event_options: EventOptions::default(),
                diagnostics: DiagnosticsOptions::default(),
                output_sampling: OutputSampling::RequestedGrid,
                maneuver_plan: ManeuverPlan::default(),
                spacecraft: None,
                reference_mass_kg: Some(500.0),
                epoch_et: None,
                origin: PreparedFrameOrigin::Fixed(FrameOrigin::Opaque("TEST".into())),
                rigid_body: None,
                attitude_commands: None,
            }
        }

        fn drag() -> Vec<PerturbationConfig> {
            vec![PerturbationConfig::Drag {
                body: BodyId::new("earth").expect("body id should build"),
                drag: DragConfig {
                    cd: 2.2,
                    area_m2: AreaM2::new(10.0),
                    body_radius_km: BodyRadiusKm::new(6378.137),
                    omega: [0.0, 0.0, 7.292_115_9e-5],
                },
                atmosphere: AtmosphereConfig::exponential(1.225, 0.0, 8.5),
            }]
        }

        // A mass-sensitive rigid-body request needs the mass block in-state.
        let no_mass_layout = coupled_wheel_layout();
        let err = match PreparedPropagation::promote_runtime_mass_state(
            parts(no_mass_layout, vec![0.0; no_mass_layout.dim()]),
            &drag(),
        ) {
            Ok(_) => panic!("a has_mass = false rigid-body layout with drag must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        assert!(
            err.to_string().contains("has_mass"),
            "the rejection must name has_mass: {err}"
        );

        // has_mass = true with the correct y0 length passes without mutation
        // (the mass already lives in the flat state; no promotion happens).
        let mass_layout = RigidBodyLayout::new(true, true, 1, 0).expect("layout should build");
        let y0: Vec<f64> = (0..mass_layout.dim())
            .map(|index| index as f64 + 1.0)
            .collect();
        let promoted = PreparedPropagation::promote_runtime_mass_state(
            parts(mass_layout, y0.clone()),
            &drag(),
        )
        .expect("a has_mass rigid-body layout with drag must pass");
        assert_eq!(promoted.y0, y0, "the in-state mass must not be re-promoted");
        assert_eq!(promoted.state_layout, StateLayout::RigidBody(mass_layout));

        // A wrong-length state vector is rejected structurally.
        let err = match PreparedPropagation::promote_runtime_mass_state(
            parts(mass_layout, vec![0.0; mass_layout.dim() - 1]),
            &drag(),
        ) {
            Ok(_) => panic!("a wrong-length rigid-body state vector must be rejected"),
            Err(err) => err,
        };
        assert!(matches!(err, LeibnizError::Validation(_)));

        // Without mass-sensitive perturbations rigid-body parts pass through
        // untouched.
        let untouched = PreparedPropagation::promote_runtime_mass_state(
            parts(no_mass_layout, vec![0.0; no_mass_layout.dim()]),
            &[],
        )
        .expect("non-mass-sensitive rigid-body requests pass through");
        assert_eq!(untouched.y0, vec![0.0; no_mass_layout.dim()]);
        assert_eq!(
            untouched.state_layout,
            StateLayout::RigidBody(no_mass_layout)
        );
    }

    // ── Live-held-command lane renormalization (the sole ADCS/RPO truth path) ─

    /// The live-command lane path (held commands, NO batch ZOH schedule)
    /// coasts one control tick per `advance_to`. Every tick boundary is a
    /// command-hold handoff and must renormalize the rigid-body quaternion in
    /// `current_state`, exactly like the batch path renormalizes between ZOH
    /// segments. Without the per-tick handoff renormalization the norm error
    /// random-walks across ticks (a loose integrator makes it visible within a
    /// few hundred ticks) until the strict 1e-9 state gate hard-errors.
    #[test]
    fn lane_runtime_live_held_commands_renormalize_quaternion_each_tick() {
        let layout = coupled_wheel_layout();
        let spec = wheel_spec(50.0);
        let tick_count = 50_usize;
        let dt_s = 1.0;
        let t_end_s = tick_count as f64 * dt_s;

        // Fixed-step RK4 (one 1 s step per tick) against a fast tumble
        // (|omega| ~ 0.7 rad/s): every un-renormalized tick leaves a
        // deterministic quaternion norm error far above the 1e-12 assertion,
        // so disabling the handoff renormalization fails this test within the
        // first ticks.
        let coarse = IntegratorConfig {
            method: IntegratorMethod::Rk4,
            order: 4,
            rtol: 1.0e-6,
            atol: 1.0e-6,
            max_step: 1.0,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        };
        let circular_speed = (earth_mu_km3_s2() / LEO_RADIUS_KM).sqrt();
        let tumbling_state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            layout,
            Some(([LEO_RADIUS_KM, 0.0, 0.0], [0.0, circular_speed, 0.0])),
            None,
            initial_quaternion(),
            [0.4, -0.3, 0.5],
            vec![0.0; layout.wheel_count()],
            Vec::new(),
        )
        .expect("tumbling rigid-body state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft(),
            tumbling_state,
            PropagationOptions::new(
                vec![0.0, t_end_s],
                coarse,
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )
            .expect("coarse options should build"),
            ManeuverPlan::default(),
        )
        .expect("live rigid-body request should build")
        .with_rigid_body(spec);

        let prepared = super::PropagationService::prepare_with_context(request, context())
            .expect("live rigid-body lane should prepare");
        let mut runtime = super::PropagationLaneRuntime::new(prepared);

        let mut max_norm_error: f64 = 0.0;
        let first = runtime
            .advance_to(0.0)
            .expect("tick-0 sample should emit")
            .expect("tick-0 sample should be present");
        assert_eq!(first.time_s, 0.0);
        for tick in 0..tick_count {
            // Live ZOH: hold an alternating wheel torque over [t_k, t_{k+1}].
            let torque_nm = if tick % 2 == 0 { 0.05 } else { -0.05 };
            runtime
                .set_held_attitude_commands(wheel_command(torque_nm))
                .expect("held commands should apply to the live rigid-body lane");
            let boundary_s = (tick + 1) as f64 * dt_s;
            runtime
                .advance_interval_to(boundary_s)
                .expect("interval advance should succeed");
            let sample = runtime
                .advance_to(boundary_s)
                .unwrap_or_else(|err| panic!("tick {tick}: live lane advance must not fail: {err}"))
                .expect("pending boundary sample should emit");
            let row = sample.state.to_state_vector();
            max_norm_error = max_norm_error.max((quat_row_norm(&row, layout) - 1.0).abs());
        }

        assert!(
            max_norm_error <= 1.0e-12,
            "held-command lane must renormalize the quaternion at every tick handoff; \
             max |norm - 1| across {tick_count} ticks was {max_norm_error:.3e} (expected <= 1e-12)"
        );
    }

    // ── Base-model override inside a non-two-body scenario ──────────────────

    /// A base-model override is a PURE base that replaces the scenario force
    /// model wholesale, so it must compile even when the scenario resolves a
    /// different dynamics family (`two_body(mu)` lane truth inside an n-body
    /// scenario). The model/environment family validation applies only to
    /// scenario-derived models.
    #[test]
    fn base_model_override_bypasses_environment_family_check() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("n-body scenario should build");
        let circular_speed = (earth_mu_km3_s2() / LEO_RADIUS_KM).sqrt();
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [LEO_RADIUS_KM, 0.0, 0.0],
            [0.0, circular_speed, 0.0],
        )
        .expect("translational state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft(),
            state,
            options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("request should build")
        .with_base_model_override(ModelSpec::TwoBody {
            mu: GravParam::new(earth_mu_km3_s2()),
        });

        let response = super::PropagationService::propagate(request, context())
            .expect("two-body override inside an n-body scenario must compile and run");
        assert_eq!(
            response.trajectory.times(),
            &[0.0, 60.0],
            "the overridden lane must land on the requested grid"
        );
    }
}

/// K4 armed-tick-event tests: the lane-dynamics safety-arming seam
/// (`ArmedTickEventSource` + `advance_interval_to_armed`) — refined hit
/// location, per-hit re-arming with seamless interval restitching, unarmed
/// parity, and the batch-lane rejection.
#[cfg(test)]
mod armed_tick_event_k4_tests {
    use super::{ArmedTickEventSource, PropagationLaneRuntime, PropagationService};
    use crate::{
        dynamics::{
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
                PropagationRequest,
            },
        },
        environment::bodies::BodyRegistry,
        mission::{
            scenario::{BodyId, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            validation::Validated,
        },
    };

    const R0_KM: f64 = 7_000.0;
    const TICK_END_S: f64 = 60.0;

    struct StubSpice;

    impl crate::environment::spice::SpiceBackend for StubSpice {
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
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn context() -> Context<'static> {
        let spice: &'static StubSpice = Box::leak(Box::new(StubSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn earth_mu_km3_s2() -> f64 {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .mu_km3_s2
    }

    fn earth_scenario() -> Validated<ScenarioSpec> {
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

    fn dop853() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-12,
            atol: 1.0e-13,
            max_step: 1.0e6,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        }
    }

    fn circular_request(maneuver_plan: ManeuverPlan) -> PropagationRequest {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let circular_speed = (earth_mu_km3_s2() / R0_KM).sqrt();
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [R0_KM, 0.0, 0.0],
            [0.0, circular_speed, 0.0],
        )
        .expect("translational state should build");
        let options = PropagationOptions::new(
            vec![0.0, TICK_END_S],
            dop853(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            earth_scenario(),
            spacecraft,
            state,
            options,
            maneuver_plan,
        )
        .expect("request should build")
    }

    fn lane_runtime(maneuver_plan: ManeuverPlan) -> PropagationLaneRuntime {
        let prepared =
            PropagationService::prepare_with_context(circular_request(maneuver_plan), context())
                .expect("prepare should succeed");
        PropagationLaneRuntime::new(prepared)
    }

    /// Armed source over min(x - threshold_i): each hit fires the currently
    /// largest threshold (the least margin) and disarms it, mirroring the
    /// frozen per-hit disarm rule.
    struct XThresholdArmedSource {
        thresholds: Vec<f64>,
        hits: Vec<(f64, Vec<f64>)>,
    }

    impl ArmedTickEventSource for XThresholdArmedSource {
        fn options(&self) -> EventOptions {
            // Frozen safety-event numerics.
            EventOptions {
                direction: -1,
                terminal: true,
                xtol: 1.0e-9,
                gtol: 1.0e-12,
            }
        }

        fn margin(&mut self, _t: f64, y: &[f64]) -> LeibnizResult<f64> {
            Ok(self
                .thresholds
                .iter()
                .map(|threshold| y[0] - threshold)
                .fold(f64::INFINITY, f64::min))
        }

        fn on_event(&mut self, t_e: f64, y_e: &[f64]) -> LeibnizResult<bool> {
            self.hits.push((t_e, y_e.to_vec()));
            let (fired, _) = self
                .thresholds
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .ok_or_else(|| LeibnizError::validation("hit with no armed thresholds"))?;
            self.thresholds.remove(fired);
            Ok(!self.thresholds.is_empty())
        }
    }

    /// Analytic falling-crossing time of `x(t) = R0 cos(n t)` through `x = c`.
    fn analytic_crossing_s(threshold_km: f64) -> f64 {
        let n = (earth_mu_km3_s2() / (R0_KM * R0_KM * R0_KM)).sqrt();
        (threshold_km / R0_KM).acos() / n
    }

    #[test]
    fn armed_tick_event_refines_hits_disarms_per_hit_and_restitches_the_interval() {
        let mut runtime = lane_runtime(ManeuverPlan::default());
        let seed = runtime
            .advance_to(0.0)
            .expect("t0 advance succeeds")
            .expect("t0 sample emits");
        assert_eq!(seed.time_s, 0.0);

        let mut source = XThresholdArmedSource {
            thresholds: vec![6_995.0, 6_990.0],
            hits: Vec::new(),
        };
        let interval = runtime
            .advance_interval_to_armed(TICK_END_S, &mut source)
            .expect("armed interval advance succeeds")
            .expect("interval is staged");

        // Two hits, in falling-threshold order, refined to the analytic
        // crossing times of the circular orbit.
        assert_eq!(source.hits.len(), 2, "both armed thresholds must fire");
        let (t_first, y_first) = &source.hits[0];
        let (t_second, y_second) = &source.hits[1];
        assert!(
            (t_first - analytic_crossing_s(6_995.0)).abs() < 1.0e-6,
            "first hit at {t_first} s vs analytic {} s",
            analytic_crossing_s(6_995.0)
        );
        assert!(
            (t_second - analytic_crossing_s(6_990.0)).abs() < 1.0e-6,
            "second hit at {t_second} s vs analytic {} s",
            analytic_crossing_s(6_990.0)
        );
        // Refined event states sit on the switching surface (xtol 1e-9 s at
        // ~7.5 km/s sweeps ~1e-8 km).
        assert!((y_first[0] - 6_995.0).abs() < 1.0e-6);
        assert!((y_second[0] - 6_990.0).abs() < 1.0e-6);

        // The merged interval densely covers the whole tick with strictly
        // monotonic rows (no duplicated seam rows) and contains the exact
        // refined event rows.
        assert_eq!(interval.start_time_s, 0.0);
        assert_eq!(interval.end_time_s, TICK_END_S);
        let times = interval.trajectory.times();
        assert_eq!(times.first().copied(), Some(0.0));
        assert_eq!(times.last().copied(), Some(TICK_END_S));
        assert!(
            times.windows(2).all(|pair| pair[1] > pair[0]),
            "merged interval rows must be strictly increasing"
        );
        for (t_hit, _) in &source.hits {
            assert!(
                times.iter().any(|t| (t - t_hit).abs() <= 1.0e-12),
                "merged interval must contain the refined event row at {t_hit} s"
            );
        }

        // The buffered boundary sample emits at exactly the caller's tick-end
        // expression (advisory 3: anchored grid times are bit-identical).
        let boundary = runtime
            .advance_to(TICK_END_S)
            .expect("boundary advance succeeds")
            .expect("boundary sample emits");
        assert_eq!(boundary.time_s, TICK_END_S);
    }

    #[test]
    fn armed_tick_event_without_crossing_matches_the_unarmed_coast() {
        let mut armed_runtime = lane_runtime(ManeuverPlan::default());
        let mut unarmed_runtime = lane_runtime(ManeuverPlan::default());
        armed_runtime.advance_to(0.0).expect("t0 advance succeeds");
        unarmed_runtime
            .advance_to(0.0)
            .expect("t0 advance succeeds");

        // x(60 s) ~ 6985.4 km stays far above 6900 km: no crossing.
        let mut source = XThresholdArmedSource {
            thresholds: vec![6_900.0],
            hits: Vec::new(),
        };
        let armed_interval = armed_runtime
            .advance_interval_to_armed(TICK_END_S, &mut source)
            .expect("armed interval advance succeeds")
            .expect("interval is staged");
        let unarmed_interval = unarmed_runtime
            .advance_interval_to(TICK_END_S)
            .expect("unarmed interval advance succeeds")
            .expect("interval is staged");
        assert!(source.hits.is_empty(), "no crossing must be located");
        assert_eq!(armed_interval.start_time_s, unarmed_interval.start_time_s);
        assert_eq!(armed_interval.end_time_s, unarmed_interval.end_time_s);

        let armed_boundary = armed_runtime
            .advance_to(TICK_END_S)
            .expect("boundary advance succeeds")
            .expect("boundary sample emits");
        let unarmed_boundary = unarmed_runtime
            .advance_to(TICK_END_S)
            .expect("boundary advance succeeds")
            .expect("boundary sample emits");
        let armed_state = armed_boundary.state.to_state_vector();
        let unarmed_state = unarmed_boundary.state.to_state_vector();
        assert_eq!(armed_state.len(), unarmed_state.len());
        for (a, b) in armed_state.iter().zip(unarmed_state.iter()) {
            assert!(
                (a - b).abs() <= 1.0e-9,
                "armed no-hit coast must match the unarmed coast ({a} vs {b})"
            );
        }
    }

    #[test]
    fn batch_lanes_reject_armed_tick_events() {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner();
        let mut runtime = lane_runtime(plan);
        runtime.advance_to(0.0).expect("t0 advance succeeds");

        let mut source = XThresholdArmedSource {
            thresholds: vec![6_995.0],
            hits: Vec::new(),
        };
        let err = runtime
            .advance_interval_to_armed(TICK_END_S, &mut source)
            .expect_err("batch lanes must reject armed tick events");
        assert!(
            err.to_string()
                .contains("batch propagation lanes cannot arm in-segment tick events"),
            "unexpected error: {err}"
        );
    }
}
