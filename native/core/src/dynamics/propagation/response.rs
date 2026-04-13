//! Response building logic extracted from the propagation service.
//!
//! Contains `RuntimeHistory` for accumulating integration segments,
//! `ResponseBuilder` for assembling the final `PropagationResponse`, and
//! trajectory/maneuver report construction helpers.

use crate::{
    dynamics::dynamics::{
        PropagationDynamics,
        context::StateFrame,
        perturbations::egm_service::egm_cache_snapshot,
    },
    dynamics::integrators::IntegrationResult,
    dynamics::trajectory::{Trajectory, TrajectoryMetadata},
    environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    runtime::errors::LeibnizResult,
};

use super::diagnostics::collect_requested_accel_diagnostics;
use super::service::{
    EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
    ManeuverOutcomeStatus, PreparedCommandOutcome, PreparedExecutionPlan,
    PreparedFrameOrigin, PreparedRuntimeCommand, PropagationResponse,
};

// ── RuntimeHistory ──────────────────────────────────────────────────────────

/// Accumulates integration time/state/derivative segments during the
/// maneuver runtime loop, validating dimensional consistency and time
/// monotonicity as segments are appended.
pub(crate) struct RuntimeHistory {
    pub(crate) dim: Option<usize>,
    pub(crate) times: Vec<f64>,
    pub(crate) states_flat: Vec<f64>,
    pub(crate) derivatives_flat: Vec<f64>,
}

impl RuntimeHistory {
    pub(crate) fn new() -> Self {
        Self {
            dim: None,
            times: Vec::new(),
            states_flat: Vec::new(),
            derivatives_flat: Vec::new(),
        }
    }

    pub(crate) fn append_segment(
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
                self.derivatives_flat[deriv_start..]
                    .copy_from_slice(&derivatives_flat[..dim]);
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

    pub(crate) fn into_integration_result(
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

// ── Trajectory and report construction helpers ──────────────────────────────

/// Consume an `IntegrationResult`, moving times/states/derivatives into a
/// `Trajectory` and returning the remaining fields.
pub(crate) fn build_trajectory_owned(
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

pub(crate) fn should_resample_maneuver_output_to_grid(
    trajectory: &Trajectory,
    t_eval: &[f64],
) -> bool {
    t_eval.len() >= 2 && trajectory.times() != t_eval
}

/// Build the output time grid for a segment of the integration, merging
/// the requested evaluation times with the segment boundaries.
pub(crate) fn segment_output_grid(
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

// ── Delta-V conversion helpers ──────────────────────────────────────────────

fn delta_v_vector_mps(delta_v_kmps: [f64; 3]) -> [f64; 3] {
    delta_v_kmps.map(|component| component * 1000.0)
}

fn delta_v_scalar_mps(delta_v_kmps: f64) -> f64 {
    delta_v_kmps * 1000.0
}

// ── Maneuver report assembly ────────────────────────────────────────────────

fn maneuver_outcome_kind(command: &PreparedRuntimeCommand) -> ManeuverOutcomeKind {
    match command {
        PreparedRuntimeCommand::Impulsive(_) => ManeuverOutcomeKind::Impulsive,
        PreparedRuntimeCommand::Finite(_) => ManeuverOutcomeKind::Finite,
    }
}

fn maneuver_scheduled_epoch_et(
    command: &PreparedRuntimeCommand,
) -> Option<f64> {
    match command.trigger() {
        super::service::PreparedBurnTrigger::Epoch(epoch) => Some(*epoch),
        super::service::PreparedBurnTrigger::Event(_) => None,
    }
}

pub(crate) fn build_maneuver_report(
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

// ── ResponseBuilder ─────────────────────────────────────────────────────────

// ── Accumulator types ──────────────────────────────────────────────────────

/// A single integration segment accumulated during propagation.
pub(crate) struct IntegrationSegment {
    pub(crate) times: Vec<f64>,
    pub(crate) states_flat: Vec<f64>,
    pub(crate) derivatives_flat: Vec<f64>,
    pub(crate) accepted_steps: usize,
    pub(crate) rejected_steps: usize,
}

/// A record of an event detected during propagation.
#[derive(Debug, Clone)]
pub(crate) struct EventRecord {
    pub(crate) time: f64,
    pub(crate) state: Vec<f64>,
    pub(crate) edge: crate::dynamics::events::EventEdge,
    pub(crate) value: f64,
}

/// Assembles a `PropagationResponse` from accumulated runtime data.
///
/// Architecture decision: extracted from run_prepared() to isolate
/// trajectory stitching, maneuver report assembly, and diagnostics
/// collection into a focused, independently-testable builder.
///
/// The builder supports two usage patterns:
/// 1. Batch assembly via `build(result, command_outcomes)` for the
///    common case where the full integration result is available.
/// 2. Incremental accumulation via `push_segment`, `push_maneuver_outcome`,
///    `push_event`, and `set_diagnostics` for streaming builds.
pub(crate) struct ResponseBuilder<'a> {
    dynamics: &'a crate::dynamics::dynamics::PreparedDynamics<'a>,
    execution_plan: &'a PreparedExecutionPlan,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    output_sampling: crate::dynamics::propagation::options::OutputSampling,
    t_eval: &'a [f64],
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
    // Accumulated state for the push_* pattern
    segments: Vec<IntegrationSegment>,
    maneuver_outcomes: Vec<PreparedCommandOutcome>,
    events: Vec<EventRecord>,
    accel_diagnostics_override: Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>,
}

impl<'a> ResponseBuilder<'a> {
    pub(crate) fn new(
        dynamics: &'a crate::dynamics::dynamics::PreparedDynamics<'a>,
        execution_plan: &'a PreparedExecutionPlan,
        diagnostics: super::diagnostics::DiagnosticsOptions,
        output_sampling: crate::dynamics::propagation::options::OutputSampling,
        t_eval: &'a [f64],
        epoch_et: Option<f64>,
        origin: PreparedFrameOrigin,
    ) -> Self {
        Self {
            dynamics,
            execution_plan,
            diagnostics,
            output_sampling,
            t_eval,
            epoch_et,
            origin,
            segments: Vec::new(),
            maneuver_outcomes: Vec::new(),
            events: Vec::new(),
            accel_diagnostics_override: None,
        }
    }

    /// Push a completed integration segment into the accumulator.
    pub(crate) fn push_segment(&mut self, segment: IntegrationSegment) {
        self.segments.push(segment);
    }

    /// Push a maneuver command outcome.
    pub(crate) fn push_maneuver_outcome(&mut self, outcome: PreparedCommandOutcome) {
        self.maneuver_outcomes.push(outcome);
    }

    /// Push a detected event record.
    pub(crate) fn push_event(&mut self, event: EventRecord) {
        self.events.push(event);
    }

    /// Override the acceleration diagnostics instead of computing them
    /// from the integration result.
    pub(crate) fn set_diagnostics(
        &mut self,
        diag: crate::dynamics::dynamics::perturbations::AccelDiagnostics,
    ) {
        self.accel_diagnostics_override = Some(diag);
    }

    /// Assemble the final `PropagationResponse` from the execution result.
    ///
    /// This is the batch-assembly path used by the standard propagation
    /// flow.  Accumulated push_* state is ignored when this path is taken.
    pub(crate) fn build(
        self,
        result: IntegrationResult,
        command_outcomes: Vec<PreparedCommandOutcome>,
    ) -> LeibnizResult<PropagationResponse> {
        let maneuver_report = (!self.execution_plan.is_empty())
            .then(|| build_maneuver_report(self.execution_plan, &command_outcomes));
        let accel_diagnostics = self.accel_diagnostics_override.or_else(|| {
            collect_requested_accel_diagnostics(
                self.diagnostics,
                &result,
                self.dynamics.model.as_ref(),
            )
        });
        let (mut trajectory, event) = build_trajectory_owned(
            result,
            self.dynamics.model.as_ref(),
            self.epoch_et,
            self.origin,
        )?;
        if matches!(
            self.output_sampling,
            crate::dynamics::propagation::options::OutputSampling::RequestedGrid
        ) && should_resample_maneuver_output_to_grid(&trajectory, self.t_eval)
        {
            trajectory = trajectory.sample_at(self.t_eval)?;
        }
        let provider_cache_stats = self
            .dynamics
            .environment
            .as_ref()
            .map(|env| env.cache_stats())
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
    }
}
