//! Event detection and dispatch logic extracted from the propagation service.
//!
//! `EventDispatcher` orchestrates the maneuver command queue during
//! integration: coast segments, impulsive burns, finite burns, and event
//! tracking.  `EventState` encapsulates the scattered event tracking
//! variables that were previously individual locals.

use super::{
    events::{EventLocator, EventOptions},
    finite_burn::FiniteBurnExecutor,
    response::{EventRecord, IntegrationSegment},
    service::{
        PreparedBurnTrigger, PreparedCommandOutcome, PreparedExecutionPlan, PreparedRuntimeCommand,
    },
};
use crate::{
    dynamics::{
        integrators::IntegratorConfig,
        maneuvers::{
            event_search::find_nth_event,
            segment::{
                SegmentResult, apply_dv, propagate_segment, resolve_burn_origin, resolve_dv,
            },
        },
    },
    runtime::errors::LeibnizResult,
};

// ── Types ───────────────────────────────────────────────────────────────────

/// Accumulated event state tracked during the integration loop.
///
/// Architecture decision: extracted to encapsulate the scattered event
/// tracking variables (hit_event, hit_event_time, hit_event_state, etc.)
/// that were previously individual locals in execute_prepared_runtime.
#[derive(Debug, Clone)]
pub(crate) struct EventState {
    pub(crate) hit: bool,
    pub(crate) time: Option<f64>,
    pub(crate) state: Option<Vec<f64>>,
    pub(crate) edge: Option<crate::dynamics::events::EventEdge>,
    pub(crate) value: Option<f64>,
}

impl EventState {
    pub(crate) fn new() -> Self {
        Self {
            hit: false,
            time: None,
            state: None,
            edge: None,
            value: None,
        }
    }

    /// Update this event state from a completed segment result.
    /// Only records the event if the segment actually detected one.
    pub(crate) fn record_from_segment(&mut self, leg: &SegmentResult) {
        if leg.event_hit {
            self.hit = true;
            self.time = leg.event_time;
            self.state = leg.event_state.clone();
            self.edge = leg.event_edge;
            self.value = leg.event_value;
        }
    }

    /// Whether the propagation should stop (terminal event was hit).
    pub(crate) fn should_terminate(&self, terminal: bool) -> bool {
        self.hit && terminal
    }
}

/// A detected event crossing during propagation.
#[derive(Debug, Clone)]
pub(crate) struct EventCrossing {
    /// Time at which the zero-crossing occurred.
    pub(crate) time: f64,
    /// State vector at the crossing.
    pub(crate) state: Vec<f64>,
    /// Direction of the crossing.
    pub(crate) edge: crate::dynamics::events::EventEdge,
    /// Switching function value at the crossing (should be near zero).
    pub(crate) value: f64,
}

/// Action to take after processing an event.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum EventAction {
    /// Continue propagation past the event.
    Continue,
    /// Terminate the propagation.
    Stop,
    /// Replace the current propagation state and continue.
    ResetState(Vec<f64>),
}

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
    ) -> crate::dynamics::integrators::IntegrationResult {
        crate::dynamics::integrators::IntegrationResult {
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

// ── EventDispatcher ─────────────────────────────────────────────────────────

/// Orchestrates the maneuver command queue during integration.
///
/// Coordinates coast segments, impulsive/finite burns, and event state
/// tracking.  Extracted from `PropagationService::execute_prepared_runtime`
/// so that the service layer only performs coordination.
pub(crate) struct EventDispatcher<'event> {
    locators: Vec<EventLocator>,
    options: EventOptions,
    event_state: EventState,
    _marker: std::marker::PhantomData<&'event ()>,
}

impl<'event> EventDispatcher<'event> {
    pub(crate) fn new(locators: Vec<EventLocator>, options: EventOptions) -> Self {
        Self {
            locators,
            options,
            event_state: EventState::new(),
            _marker: std::marker::PhantomData,
        }
    }

    fn build_event_fn(
        &self,
        model_dim: usize,
    ) -> LeibnizResult<Option<crate::dynamics::integrators::EventFn<'static>>> {
        self.locators
            .first()
            .map(|locator| locator.build_event_fn(model_dim))
            .transpose()
    }

    /// Check for event crossings in a completed segment and record them.
    pub(crate) fn check_crossings(&mut self, leg: &SegmentResult) -> Option<EventCrossing> {
        if !leg.event_hit {
            return None;
        }
        self.event_state.record_from_segment(leg);
        Some(EventCrossing {
            time: leg.event_time.unwrap_or(f64::NAN),
            state: leg.event_state.clone().unwrap_or_default(),
            edge: leg
                .event_edge
                .unwrap_or(crate::dynamics::events::EventEdge::AtSurface),
            value: leg.event_value.unwrap_or(f64::NAN),
        })
    }

    /// Whether the propagation should stop (terminal event was hit).
    pub(crate) fn should_terminate(&self) -> bool {
        self.event_state.should_terminate(self.options.terminal)
    }

    /// Characterize whether propagation should continue or stop
    /// after the current event state.
    pub(crate) fn characterize(&self) -> EventAction {
        if self.should_terminate() {
            EventAction::Stop
        } else {
            EventAction::Continue
        }
    }

    /// Consume the dispatcher, returning the final event state.
    pub(crate) fn into_event_state(self) -> EventState {
        self.event_state
    }

    /// Coast to a target time, tracking events.  Returns the final state
    /// and updated time, or skips propagation if the gap is negligible.
    fn coast_segment(
        &mut self,
        coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
        current_state: &[f64],
        current_time: f64,
        target_time: f64,
        requested_t_eval: &[f64],
        integrator: IntegratorConfig,
        steps: usize,
        history: &mut RuntimeHistory,
        accepted_steps: &mut usize,
        rejected_steps: &mut usize,
        segments: &mut Vec<IntegrationSegment>,
        event_log: &mut Vec<EventRecord>,
        next_segment_index: &mut usize,
    ) -> LeibnizResult<(Vec<f64>, f64)> {
        if target_time - current_time <= 1.0e-14 {
            return Ok((current_state.to_vec(), current_time));
        }
        let segment_t_eval =
            segment_output_grid(requested_t_eval, current_time, target_time, steps);
        let mut event_fn = self.build_event_fn(coast_dynamics.dim())?;
        let leg = propagate_segment(
            coast_dynamics,
            current_state,
            &segment_t_eval,
            integrator,
            event_fn.as_mut(),
            &self.options,
        )?;
        let final_state = leg.final_state.clone();
        self.record_segment(
            &leg,
            false,
            history,
            accepted_steps,
            rejected_steps,
            segments,
            event_log,
            next_segment_index,
        )?;
        let arrived_time = if self.event_state.hit && self.options.terminal {
            self.event_state.time.unwrap_or(target_time)
        } else {
            target_time
        };
        Ok((final_state, arrived_time))
    }

    /// Execute the maneuver command queue, coordinating coast segments,
    /// impulsive burns, and finite burns.  Returns the accumulated
    /// integration result and per-command outcomes.
    pub(crate) fn execute_plan(
        mut self,
        coast_dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
        plan: &PreparedExecutionPlan,
        y0: &[f64],
        requested_t_eval: &[f64],
        t_span: [f64; 2],
        integrator: IntegratorConfig,
        steps_per_segment: usize,
    ) -> LeibnizResult<PreparedPlanExecution> {
        let t_start = t_span[0];
        let t_end = t_span[1];
        let steps = steps_per_segment.max(2);
        let mut current_state = y0.to_vec();
        let mut current_time = t_start;
        let mut history = RuntimeHistory::new();
        let mut accepted_steps = 0usize;
        let mut rejected_steps = 0usize;
        let mut segments = Vec::new();
        let mut event_log = Vec::new();
        let mut next_segment_index = 0usize;
        let mut command_outcomes: Vec<Option<PreparedCommandOutcome>> =
            std::iter::repeat_with(|| None)
                .take(plan.commands().len())
                .collect();

        // Build the command queue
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

        // Process each queued command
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
            if self.should_terminate() {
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

                    let (state, time) = self.coast_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        *epoch,
                        requested_t_eval,
                        integrator,
                        steps,
                        &mut history,
                        &mut accepted_steps,
                        &mut rejected_steps,
                        &mut segments,
                        &mut event_log,
                        &mut next_segment_index,
                    )?;
                    current_state = state;
                    current_time = time;
                    if self.should_terminate() {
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

                    // Coast to search window start
                    let (state, time) = self.coast_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        search_start,
                        requested_t_eval,
                        integrator,
                        steps,
                        &mut history,
                        &mut accepted_steps,
                        &mut rejected_steps,
                        &mut segments,
                        &mut event_log,
                        &mut next_segment_index,
                    )?;
                    current_state = state;
                    current_time = time;
                    if self.should_terminate() {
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

                    // Search for the event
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

                    // Coast to the offset time
                    let (state, time) = self.coast_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        offset_time,
                        requested_t_eval,
                        integrator,
                        steps,
                        &mut history,
                        &mut accepted_steps,
                        &mut rejected_steps,
                        &mut segments,
                        &mut event_log,
                        &mut next_segment_index,
                    )?;
                    current_state = state;
                    current_time = time;
                    if self.should_terminate() {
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

                    current_time
                }
            };

            // Execute the maneuver command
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
                    let executor = FiniteBurnExecutor::from_runtime(finite, &integrator);
                    let mut event_fn = self.build_event_fn(finite.dynamics.model.dim())?;
                    let executed = executor.execute(
                        &current_state,
                        current_time,
                        event_fn.as_mut(),
                        &self.options,
                        finite.dynamics.model.as_ref(),
                    )?;
                    let segment = super::finite_burn::segment_result_from_integration(
                        executed.result.clone(),
                    );
                    current_state = segment.final_state.clone();
                    current_time = executed.end_epoch;
                    self.record_segment(
                        &segment,
                        true,
                        &mut history,
                        &mut accepted_steps,
                        &mut rejected_steps,
                        &mut segments,
                        &mut event_log,
                        &mut next_segment_index,
                    )?;
                    record_command_outcome(
                        &mut command_outcomes,
                        command_index,
                        PreparedCommandOutcome::FiniteExecuted(executed),
                    );
                }
            }
        }

        // Final coast segment
        if current_time < t_end - 1.0e-12 && !self.should_terminate() {
            let segment_t_eval = segment_output_grid(requested_t_eval, current_time, t_end, steps);
            let mut event_fn = self.build_event_fn(coast_dynamics.dim())?;
            let leg = propagate_segment(
                coast_dynamics,
                &current_state,
                &segment_t_eval,
                integrator,
                event_fn.as_mut(),
                &self.options,
            )?;
            current_state = leg.final_state.clone();
            self.record_segment(
                &leg,
                false,
                &mut history,
                &mut accepted_steps,
                &mut rejected_steps,
                &mut segments,
                &mut event_log,
                &mut next_segment_index,
            )?;
        }

        let event_state = self.into_event_state();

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
                event_state.hit,
                event_state.time,
                event_state.state,
                event_state.edge,
                event_state.value,
            ),
            command_outcomes,
            segments,
            events: event_log,
        })
    }

    fn record_segment(
        &mut self,
        leg: &SegmentResult,
        is_burn_segment: bool,
        history: &mut RuntimeHistory,
        accepted_steps: &mut usize,
        rejected_steps: &mut usize,
        segments: &mut Vec<IntegrationSegment>,
        event_log: &mut Vec<EventRecord>,
        next_segment_index: &mut usize,
    ) -> LeibnizResult<()> {
        let action_taken = if let Some(crossing) = self.check_crossings(leg) {
            let action = self.characterize();
            event_log.push(EventRecord {
                epoch_et: crossing.time,
                state: crossing.state,
                edge: crossing.edge,
                value: crossing.value,
                action_taken: action.clone(),
            });
            Some(action)
        } else {
            None
        };

        *accepted_steps += leg.accepted_steps;
        *rejected_steps += leg.rejected_steps;
        history.append_segment(
            leg.times.clone(),
            leg.states_flat.clone(),
            leg.derivatives_flat.clone(),
        )?;
        segments.push(IntegrationSegment {
            segment_index: *next_segment_index,
            is_burn_segment,
            t_start: leg.times.first().copied().unwrap_or(f64::NAN),
            t_end: action_taken
                .filter(|action| matches!(action, EventAction::Stop))
                .and_then(|_| leg.event_time)
                .or_else(|| leg.times.last().copied())
                .unwrap_or(f64::NAN),
            accepted_steps: leg.accepted_steps,
            rejected_steps: leg.rejected_steps,
            event_hit: leg.event_hit,
        });
        *next_segment_index += 1;
        Ok(())
    }
}

// ── Internal helpers ────────────────────────────────────────────────────────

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

fn record_command_outcome(
    command_outcomes: &mut [Option<PreparedCommandOutcome>],
    command_index: usize,
    outcome: PreparedCommandOutcome,
) {
    command_outcomes[command_index] = Some(outcome);
}

/// Result of executing the full maneuver command queue.
pub(crate) struct PreparedPlanExecution {
    pub(crate) result: crate::dynamics::integrators::IntegrationResult,
    pub(crate) command_outcomes: Vec<PreparedCommandOutcome>,
    pub(crate) segments: Vec<IntegrationSegment>,
    pub(crate) events: Vec<EventRecord>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{events::EventEdge, propagation::events::EventOptions};

    fn event_segment(event_time: f64) -> SegmentResult {
        SegmentResult {
            times: vec![0.0, event_time],
            states_flat: vec![0.0; 12],
            derivatives_flat: vec![0.0; 12],
            final_state: vec![0.0; 6],
            accepted_steps: 4,
            rejected_steps: 0,
            event_hit: true,
            event_time: Some(event_time),
            event_state: Some(vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            event_edge: Some(EventEdge::Rising),
            event_value: Some(0.0),
        }
    }

    #[test]
    fn check_crossings_records_terminal_event() {
        let mut dispatcher = EventDispatcher::new(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        );

        let crossing = dispatcher
            .check_crossings(&event_segment(12.5))
            .expect("event crossing should be recorded");

        assert_eq!(crossing.time, 12.5);
        assert_eq!(dispatcher.characterize(), EventAction::Stop);
    }

    #[test]
    fn non_terminal_event_characterizes_continue() {
        let mut dispatcher = EventDispatcher::new(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: false,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        );

        dispatcher.check_crossings(&event_segment(3.0));

        assert_eq!(dispatcher.characterize(), EventAction::Continue);
    }

    #[test]
    fn dispatcher_routes_trigger_search_through_shared_event_search() {
        let source = include_str!("event_dispatch.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("event_search::find_nth_event"),
            "event dispatcher should reuse the shared maneuver event search helper"
        );
        assert!(
            !production_source.contains("fn find_nth_trigger_event("),
            "event dispatcher should not retain a local duplicate of nth-event search"
        );
    }
}
