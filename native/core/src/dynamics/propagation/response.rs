//! Response building logic extracted from the propagation service.
//!
//! Contains `RuntimeHistory` for accumulating integration segments,
//! `ResponseBuilder` for assembling the final `PropagationResponse`, and
//! trajectory/maneuver report construction helpers.

use super::{
    diagnostics::collect_requested_accel_diagnostics,
    event_dispatch::EventAction,
    service::{
        EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
        ManeuverOutcomeStatus, PreparedCommandOutcome, PreparedExecutionPlan, PreparedFrameOrigin,
        PreparedRuntimeCommand, PropagationResponse,
    },
};
use crate::{
    dynamics::{
        dynamics::{
            PropagationDynamics, context::StateFrame,
            perturbations::egm_service::egm_cache_snapshot,
        },
        integrators::IntegrationResult,
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    runtime::errors::LeibnizResult,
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

fn maneuver_scheduled_epoch_et(command: &PreparedRuntimeCommand) -> Option<f64> {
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
            PreparedCommandOutcome::FiniteExecuted(segment) => {
                let dim = segment.result.dim;
                let n_states = segment.result.times.len();
                let start_state = if segment.result.states_flat.len() >= dim {
                    &segment.result.states_flat[..dim]
                } else {
                    &segment.result.states_flat
                };
                let end_state =
                    if n_states >= 1 && segment.result.states_flat.len() >= n_states * dim {
                        &segment.result.states_flat[(n_states - 1) * dim..n_states * dim]
                    } else {
                        start_state
                    };
                let achieved_delta_v = if start_state.len() >= 6 && end_state.len() >= 6 {
                    delta_v_scalar_mps(crate::math::numerics::math::norm3([
                        end_state[3] - start_state[3],
                        end_state[4] - start_state[4],
                        end_state[5] - start_state[5],
                    ]))
                } else {
                    0.0
                };
                (
                    ManeuverOutcomeStatus::Executed,
                    segment.result.times.first().copied(),
                    Some(segment.end_epoch),
                    None,
                    Some(-segment.fuel_consumed_kg),
                    None,
                    achieved_delta_v,
                )
            }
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
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct IntegrationSegment {
    pub(crate) segment_index: usize,
    pub(crate) is_burn_segment: bool,
    pub(crate) t_start: f64,
    pub(crate) t_end: f64,
    pub(crate) accepted_steps: usize,
    pub(crate) rejected_steps: usize,
    pub(crate) event_hit: bool,
}

/// A record of an event detected during propagation.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct EventRecord {
    pub(crate) epoch_et: f64,
    pub(crate) state: Vec<f64>,
    pub(crate) edge: crate::dynamics::events::EventEdge,
    pub(crate) value: f64,
    pub(crate) action_taken: EventAction,
}

impl EventRecord {
    fn to_outcome(&self) -> EventOutcome {
        EventOutcome {
            time: self.epoch_et,
            state: self.state.clone(),
            edge: self.edge,
            value: self.value,
        }
    }
}

/// Assembles a `PropagationResponse` from accumulated runtime data.
///
/// Architecture decision: extracted from run_prepared() to isolate the
/// accumulated trajectory and maneuver data from the orchestration inputs
/// that are now supplied at build time.
pub(crate) struct ResponseBuilder {
    segments: Vec<IntegrationSegment>,
    maneuver_outcomes: Vec<PreparedCommandOutcome>,
    events: Vec<EventRecord>,
    accel_diagnostics_override: Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>,
}

impl ResponseBuilder {
    pub(crate) fn new() -> Self {
        Self {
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

    /// Assemble the final `PropagationResponse` from accumulated data.
    pub(crate) fn build(
        self,
        result: IntegrationResult,
        dynamics: &crate::dynamics::dynamics::PreparedDynamics<'_>,
        execution_plan: &PreparedExecutionPlan,
        diagnostics: super::diagnostics::DiagnosticsOptions,
        output_sampling: crate::dynamics::propagation::options::OutputSampling,
        t_eval: &[f64],
        epoch_et: Option<f64>,
        origin: PreparedFrameOrigin,
    ) -> LeibnizResult<PropagationResponse> {
        let Self {
            segments,
            maneuver_outcomes,
            events,
            accel_diagnostics_override,
        } = self;
        if segments.is_empty() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "propagation response requires at least one recorded integration segment",
            ));
        }
        if segments
            .iter()
            .enumerate()
            .any(|(index, segment)| segment.segment_index != index)
        {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "propagation response received non-sequential segment metadata",
            ));
        }
        if segments
            .windows(2)
            .any(|pair| pair[1].t_start + 1.0e-12 < pair[0].t_end)
        {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "propagation response received non-monotonic segment time bounds",
            ));
        }
        if !execution_plan.is_empty() && maneuver_outcomes.len() != execution_plan.commands().len()
        {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "propagation response recorded {} maneuver outcomes for {} prepared commands",
                maneuver_outcomes.len(),
                execution_plan.commands().len()
            )));
        }
        Self::validate_segment_shapes(&segments)?;
        Self::validate_segment_step_totals(&segments, &result)?;
        Self::validate_event_records(&segments, &events, result.dim)?;

        let maneuver_report = (!execution_plan.is_empty())
            .then(|| build_maneuver_report(execution_plan, &maneuver_outcomes));
        let logged_event = Self::logged_event_outcome(&events);
        let accel_diagnostics = accel_diagnostics_override.or_else(|| {
            collect_requested_accel_diagnostics(diagnostics, &result, dynamics.model.as_ref())
        });
        let (mut trajectory, event) =
            build_trajectory_owned(result, dynamics.model.as_ref(), epoch_et, origin)?;
        let event = logged_event.or(event);
        if matches!(
            output_sampling,
            crate::dynamics::propagation::options::OutputSampling::RequestedGrid
        ) && should_resample_maneuver_output_to_grid(&trajectory, t_eval)
        {
            trajectory = trajectory.sample_at(t_eval)?;
        }
        let provider_cache_stats = dynamics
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

    fn logged_event_outcome(events: &[EventRecord]) -> Option<EventOutcome> {
        let logged = events
            .iter()
            .rev()
            .find(|event| matches!(event.action_taken, EventAction::Stop))
            .or_else(|| events.last())?;
        Some(logged.to_outcome())
    }

    fn validate_segment_shapes(segments: &[IntegrationSegment]) -> LeibnizResult<()> {
        for segment in segments {
            if !segment.t_start.is_finite() || !segment.t_end.is_finite() {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response received non-finite bounds for segment {}",
                    segment.segment_index
                )));
            }
            if segment.t_end + 1.0e-12 < segment.t_start {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response received inverted bounds for segment {}",
                    segment.segment_index
                )));
            }
        }
        Ok(())
    }

    fn validate_segment_step_totals(
        segments: &[IntegrationSegment],
        result: &IntegrationResult,
    ) -> LeibnizResult<()> {
        let accepted_steps = segments
            .iter()
            .map(|segment| segment.accepted_steps)
            .sum::<usize>();
        let rejected_steps = segments
            .iter()
            .map(|segment| segment.rejected_steps)
            .sum::<usize>();
        if accepted_steps != result.accepted_steps || rejected_steps != result.rejected_steps {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "propagation response segment step totals ({accepted_steps} accepted, {rejected_steps} rejected) do not match integration result ({}, {})",
                result.accepted_steps, result.rejected_steps
            )));
        }
        Ok(())
    }

    fn validate_event_records(
        segments: &[IntegrationSegment],
        events: &[EventRecord],
        result_dim: usize,
    ) -> LeibnizResult<()> {
        let mut previous_event_time = None;
        for event in events {
            if !event.epoch_et.is_finite() {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "propagation response received a non-finite logged event epoch",
                ));
            }
            if let Some(previous_time) = previous_event_time
                && event.epoch_et + 1.0e-12 < previous_time
            {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response logged non-monotonic event epochs: {previous_time} then {}",
                    event.epoch_et
                )));
            }
            previous_event_time = Some(event.epoch_et);
            if !event.state.is_empty() && event.state.len() != result_dim {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response logged event state length {} does not match trajectory dimension {result_dim}",
                    event.state.len()
                )));
            }
            if !segments.iter().any(|segment| {
                segment.event_hit
                    && event.epoch_et + 1.0e-12 >= segment.t_start
                    && event.epoch_et - 1.0e-12 <= segment.t_end
            }) {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response logged event at {} outside all event-hit segment bounds",
                    event.epoch_et,
                )));
            }
        }
        for segment in segments.iter().filter(|segment| segment.event_hit) {
            if !events.iter().any(|event| {
                event.epoch_et + 1.0e-12 >= segment.t_start
                    && event.epoch_et - 1.0e-12 <= segment.t_end
            }) {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "propagation response recorded an event-hit segment {} without a matching logged event",
                    segment.segment_index
                )));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::any::Any;

    use super::*;
    use crate::dynamics::dynamics::{
        AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PreparedDynamics,
    };

    struct DummyDynamics;

    impl DynamicsModel for DummyDynamics {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "dummy"
        }

        fn dim(&self) -> usize {
            6
        }

        fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::inertial_translational()
        }
    }

    impl AccelDiagnosticsProvider for DummyDynamics {}

    fn prepared_dynamics() -> PreparedDynamics<'static> {
        PreparedDynamics {
            model: Box::new(DummyDynamics),
            environment: None,
        }
    }

    fn sample_result() -> IntegrationResult {
        IntegrationResult {
            dim: 6,
            times: vec![0.0, 10.0],
            states_flat: vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 7100.0, 0.0, 0.0, 0.0, 7.4, 0.0,
            ],
            derivatives_flat: vec![0.0; 12],
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: 8,
            rejected_steps: 0,
            event_hit: false,
            event_time: None,
            event_state: None,
            event_edge: None,
            event_value: None,
        }
    }

    fn empty_plan() -> PreparedExecutionPlan {
        PreparedExecutionPlan::new(Vec::new())
    }

    #[test]
    fn build_requires_recorded_segments() {
        let dynamics = prepared_dynamics();
        let plan = empty_plan();
        let builder = ResponseBuilder::new();

        let error = match builder.build(
            sample_result(),
            &dynamics,
            &plan,
            super::super::diagnostics::DiagnosticsOptions::default(),
            crate::dynamics::propagation::options::OutputSampling::RuntimeAcceptedSteps,
            &[0.0, 10.0],
            None,
            PreparedFrameOrigin::Fixed(crate::environment::frames::FrameOrigin::Opaque(
                "TEST".into(),
            )),
        ) {
            Ok(_) => panic!("builder should reject an empty segment log"),
            Err(error) => error,
        };

        assert!(
            error
                .to_string()
                .contains("at least one recorded integration segment"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn build_prefers_last_terminal_logged_event() {
        let dynamics = prepared_dynamics();
        let plan = empty_plan();
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            segment_index: 0,
            is_burn_segment: false,
            t_start: 0.0,
            t_end: 10.0,
            accepted_steps: 8,
            rejected_steps: 0,
            event_hit: true,
        });
        builder.push_event(EventRecord {
            epoch_et: 4.0,
            state: vec![1.0; 6],
            edge: crate::dynamics::events::EventEdge::Rising,
            value: 0.0,
            action_taken: EventAction::Continue,
        });
        builder.push_event(EventRecord {
            epoch_et: 6.0,
            state: vec![2.0; 6],
            edge: crate::dynamics::events::EventEdge::Falling,
            value: 0.0,
            action_taken: EventAction::Stop,
        });

        let response = builder
            .build(
                sample_result(),
                &dynamics,
                &plan,
                super::super::diagnostics::DiagnosticsOptions::default(),
                crate::dynamics::propagation::options::OutputSampling::RuntimeAcceptedSteps,
                &[0.0, 10.0],
                None,
                PreparedFrameOrigin::Fixed(crate::environment::frames::FrameOrigin::Opaque(
                    "TEST".into(),
                )),
            )
            .expect("builder should assemble a response");

        let event = response
            .event
            .expect("logged event should surface on the response");
        assert_eq!(event.time, 6.0);
        assert_eq!(event.edge, crate::dynamics::events::EventEdge::Falling);
        assert_eq!(event.state, vec![2.0; 6]);
    }

    #[test]
    fn build_rejects_mismatched_segment_step_totals() {
        let dynamics = prepared_dynamics();
        let plan = empty_plan();
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            segment_index: 0,
            is_burn_segment: false,
            t_start: 0.0,
            t_end: 10.0,
            accepted_steps: 7,
            rejected_steps: 0,
            event_hit: false,
        });

        let error = match builder.build(
            sample_result(),
            &dynamics,
            &plan,
            super::super::diagnostics::DiagnosticsOptions::default(),
            crate::dynamics::propagation::options::OutputSampling::RuntimeAcceptedSteps,
            &[0.0, 10.0],
            None,
            PreparedFrameOrigin::Fixed(crate::environment::frames::FrameOrigin::Opaque(
                "TEST".into(),
            )),
        ) {
            Ok(_) => panic!("builder should reject inconsistent step totals"),
            Err(error) => error,
        };

        assert!(
            error.to_string().contains("segment step totals"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn build_rejects_event_hit_segment_without_logged_event() {
        let dynamics = prepared_dynamics();
        let plan = empty_plan();
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            segment_index: 0,
            is_burn_segment: false,
            t_start: 0.0,
            t_end: 10.0,
            accepted_steps: 8,
            rejected_steps: 0,
            event_hit: true,
        });

        let error = match builder.build(
            sample_result(),
            &dynamics,
            &plan,
            super::super::diagnostics::DiagnosticsOptions::default(),
            crate::dynamics::propagation::options::OutputSampling::RuntimeAcceptedSteps,
            &[0.0, 10.0],
            None,
            PreparedFrameOrigin::Fixed(crate::environment::frames::FrameOrigin::Opaque(
                "TEST".into(),
            )),
        ) {
            Ok(_) => panic!("builder should require a logged event for event-hit segments"),
            Err(error) => error,
        };

        assert!(
            error
                .to_string()
                .contains("without a matching logged event"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn build_rejects_logged_event_outside_segment_bounds() {
        let dynamics = prepared_dynamics();
        let plan = empty_plan();
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            segment_index: 0,
            is_burn_segment: false,
            t_start: 0.0,
            t_end: 10.0,
            accepted_steps: 8,
            rejected_steps: 0,
            event_hit: true,
        });
        builder.push_event(EventRecord {
            epoch_et: 12.0,
            state: vec![1.0; 6],
            edge: crate::dynamics::events::EventEdge::Rising,
            value: 0.0,
            action_taken: EventAction::Continue,
        });

        let error = match builder.build(
            sample_result(),
            &dynamics,
            &plan,
            super::super::diagnostics::DiagnosticsOptions::default(),
            crate::dynamics::propagation::options::OutputSampling::RuntimeAcceptedSteps,
            &[0.0, 10.0],
            None,
            PreparedFrameOrigin::Fixed(crate::environment::frames::FrameOrigin::Opaque(
                "TEST".into(),
            )),
        ) {
            Ok(_) => panic!("builder should reject out-of-bounds logged events"),
            Err(error) => error,
        };

        assert!(
            error
                .to_string()
                .contains("outside all event-hit segment bounds"),
            "unexpected error: {error}"
        );
    }
}
