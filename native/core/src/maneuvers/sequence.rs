use super::{
    event_conditions::EventContext,
    event_search::find_nth_event,
    prepared::{PreparedFiniteCommand, PreparedManeuverCommand, PreparedManeuverPlan},
    segment::{apply_dv, propagate_segment, resolve_burn_origin, resolve_dv},
    types::{
        BurnTrigger, FiniteBurnDuration, FiniteBurnExecution, ImpulsiveBurnSpec, ManeuverLeg,
        ManeuverTrajectory,
    },
};
/// Segment-based trajectory propagation with impulsive burns.
///
/// Supports both epoch-triggered and event-triggered burns. Epoch-triggered burns
/// use the original segment-partitioning approach. Event-triggered burns are resolved
/// via forward-marching propagation: propagate → detect Nth event → apply burn → repeat.
use crate::dynamics::DynamicsModel;
use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::{EventFn, IntegratorConfig},
    numerics::math::norm3,
    propagation::EventOptions,
};

/// Propagate a trajectory with impulsive burns applied at specified epochs or events.
///
/// The state vector layout is assumed to be `[x, y, z, vx, vy, vz, ...]`
/// with velocity in indices 3..6 for a model of dimension >= 6.
///
/// `model`: dynamics model (must have dim >= 6)
/// `y0`: initial state vector
/// `burns`: impulsive burns to apply (epoch or event triggered)
/// `t_span`: `[t_start, t_end]` integration interval
/// `integrator`: integrator configuration
/// `steps_per_segment`: number of output points per segment (minimum 2)
/// `event`: optional event function for user-level zero-crossing detection
/// `event_options`: direction, terminal flag, and tolerances for user events
pub(crate) fn propagate_with_maneuvers(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    event: Option<EventFn<'_>>,
    event_options: EventOptions,
) -> LeibnizResult<ManeuverTrajectory> {
    propagate_with_maneuvers_ctx(
        model,
        y0,
        burns,
        t_span,
        integrator,
        steps_per_segment,
        event,
        event_options,
        &EventContext::default(),
    )
}

/// Propagate with maneuvers, with an explicit `EventContext` for event-triggered burns.
pub(crate) fn propagate_with_maneuvers_ctx(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    user_event: Option<EventFn<'_>>,
    user_event_options: EventOptions,
    event_ctx: &EventContext,
) -> LeibnizResult<ManeuverTrajectory> {
    let dim = model.dim();
    if y0.len() != dim {
        return Err(LeibnizError::validation(format!(
            "initial state length ({}) does not match model dimension ({dim})",
            y0.len()
        )));
    }
    if dim < 6 {
        return Err(LeibnizError::validation(
            "model dimension must be >= 6 for maneuver propagation",
        ));
    }

    let t_start = t_span[0];
    let t_end = t_span[1];
    if t_end <= t_start {
        return Err(LeibnizError::validation(
            "t_span[1] must be greater than t_span[0]",
        ));
    }

    // Separate epoch-triggered and event-triggered burns
    let mut epoch_burns: Vec<ImpulsiveBurnSpec> = Vec::new();
    let mut event_burns: Vec<(usize, ImpulsiveBurnSpec)> = Vec::new(); // (original_index, burn)

    for (i, burn) in burns.iter().enumerate() {
        match &burn.trigger {
            BurnTrigger::Epoch(epoch) => {
                if *epoch >= t_start - 1.0e-12 && *epoch <= t_end + 1.0e-12 {
                    epoch_burns.push(burn.clone());
                }
            }
            BurnTrigger::Event(_) => {
                event_burns.push((i, burn.clone()));
            }
        }
    }

    // Sort epoch burns by epoch
    epoch_burns.sort_by(|a, b| {
        a.epoch()
            .unwrap_or(f64::NAN)
            .partial_cmp(&b.epoch().unwrap_or(f64::NAN))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // If no event-triggered burns, use the fast epoch-only path
    if event_burns.is_empty() {
        return super::epoch::propagate_epoch_only(
            model,
            y0,
            &epoch_burns,
            t_span,
            integrator,
            steps_per_segment,
            user_event,
            user_event_options,
            event_ctx,
        );
    }

    // Forward-marching resolution for mixed epoch/event burns
    super::event::propagate_with_events(
        model,
        y0,
        epoch_burns,
        event_burns,
        t_span,
        integrator,
        steps_per_segment,
        user_event,
        user_event_options,
        event_ctx,
    )
}

enum QueueEntry<'a> {
    Epoch {
        command_index: usize,
        epoch: f64,
        command: &'a PreparedManeuverCommand,
    },
    Event {
        command_index: usize,
        command: &'a PreparedManeuverCommand,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum PreparedCommandOutcome {
    ImpulsiveExecuted { burn: ImpulsiveBurnSpec, epoch: f64 },
    FiniteExecuted(FiniteBurnExecution),
    Unresolved { message: Option<String> },
    Skipped { message: Option<String> },
}

pub(crate) struct PreparedPlanExecution {
    pub(crate) trajectory: ManeuverTrajectory,
    pub(crate) command_outcomes: Vec<PreparedCommandOutcome>,
}

pub(crate) fn propagate_prepared_plan_ctx(
    coast_dynamics: &dyn DynamicsModel,
    plan: &PreparedManeuverPlan,
    y0: &[f64],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut user_event: Option<EventFn<'_>>,
    user_event_options: EventOptions,
    event_ctx: &EventContext,
) -> LeibnizResult<PreparedPlanExecution> {
    let dim = coast_dynamics.dim();
    if y0.len() != dim {
        return Err(LeibnizError::validation(format!(
            "initial state length ({}) does not match model dimension ({dim})",
            y0.len()
        )));
    }
    if dim < 6 {
        return Err(LeibnizError::validation(
            "model dimension must be >= 6 for maneuver propagation",
        ));
    }

    let t_start = t_span[0];
    let t_end = t_span[1];
    if t_end <= t_start {
        return Err(LeibnizError::validation(
            "t_span[1] must be greater than t_span[0]",
        ));
    }

    let steps = steps_per_segment.max(2);
    let mut current_state = y0.to_vec();
    let mut current_time = t_start;
    let mut legs = Vec::new();
    let mut applied_burns = Vec::new();
    let mut applied_burn_epochs = Vec::new();
    let mut finite_burns = Vec::new();
    let mut unresolved_burns = Vec::new();
    let mut accepted_steps = 0usize;
    let mut rejected_steps = 0usize;
    let mut command_outcomes: Vec<Option<PreparedCommandOutcome>> = std::iter::repeat_with(|| None)
        .take(plan.commands().len())
        .collect();

    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;
    let mut hit_event_edge: Option<crate::events::EventEdge> = None;
    let mut hit_event_value: Option<f64> = None;

    let mut epoch_commands = Vec::new();
    let mut event_commands = Vec::new();
    for command in plan.commands() {
        let command_index = command.command_index();
        match command.trigger() {
            BurnTrigger::Epoch(epoch) => {
                if *epoch >= t_start - 1.0e-12 && *epoch <= t_end + 1.0e-12 {
                    epoch_commands.push(QueueEntry::Epoch {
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
            BurnTrigger::Event(_) => event_commands.push(QueueEntry::Event {
                command_index,
                command,
            }),
        }
    }
    epoch_commands.sort_by(|left, right| {
        let QueueEntry::Epoch {
            epoch: left_epoch, ..
        } = left
        else {
            unreachable!("epoch command queue should only contain epoch entries")
        };
        let QueueEntry::Epoch {
            epoch: right_epoch, ..
        } = right
        else {
            unreachable!("epoch command queue should only contain epoch entries")
        };
        left_epoch
            .partial_cmp(right_epoch)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    epoch_commands.extend(event_commands);

    for entry in epoch_commands {
        let command_index = entry.command_index();
        if current_time >= t_end - 1.0e-12 {
            record_command_outcome(
                &mut command_outcomes,
                command_index,
                PreparedCommandOutcome::Skipped {
                    message: Some(
                        "propagation ended before the maneuver command could execute".to_string(),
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
                    return Err(LeibnizError::validation(format!(
                        "maneuver command {command_index} starts at epoch {epoch}, which overlaps an earlier active segment ending at {current_time}"
                    )));
                }

                if *epoch - current_time > 1.0e-14 {
                    let leg = propagate_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        *epoch,
                        integrator,
                        steps,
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
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
                        derivatives_flat: leg.derivatives_flat,
                    });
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
                let BurnTrigger::Event(trigger) = command.trigger() else {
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
                    unresolved_burns.push(command_index);
                    continue;
                }

                if search_start - current_time > 1.0e-14 {
                    let leg = propagate_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        search_start,
                        integrator,
                        steps,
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
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
                        derivatives_flat: leg.derivatives_flat,
                    });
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
                    event_ctx,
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
                    unresolved_burns.push(command_index);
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
                    unresolved_burns.push(command_index);
                    continue;
                }

                if offset_time - current_time > 1.0e-14 {
                    let leg = propagate_segment(
                        coast_dynamics,
                        &current_state,
                        current_time,
                        offset_time,
                        integrator,
                        steps,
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
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
                        derivatives_flat: leg.derivatives_flat,
                    });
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
            PreparedManeuverCommand::Impulsive(impulsive) => {
                let burn_origin =
                    resolve_burn_origin(&impulsive.burn.frame, start_time, event_ctx)?;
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
                applied_burns.push(impulsive.burn.clone());
                applied_burn_epochs.push(start_time);
            }
            PreparedManeuverCommand::Finite(finite) => {
                let executed = execute_finite_burn(
                    finite,
                    integrator,
                    steps,
                    user_event.as_mut(),
                    &user_event_options,
                    event_ctx,
                    current_time,
                    t_end,
                    &current_state,
                )?;
                current_state = executed.final_state;
                current_time = executed.metadata.end_time;
                if executed.event_hit {
                    hit_event = true;
                    hit_event_time = executed.event_time;
                    hit_event_state = executed.event_state.clone();
                    hit_event_edge = executed.event_edge;
                    hit_event_value = executed.event_value;
                }
                accepted_steps += executed.accepted_steps;
                rejected_steps += executed.rejected_steps;
                record_command_outcome(
                    &mut command_outcomes,
                    command_index,
                    PreparedCommandOutcome::FiniteExecuted(executed.metadata.clone()),
                );
                finite_burns.push(executed.metadata);
                legs.push(ManeuverLeg {
                    times: executed.leg.times,
                    states_flat: executed.leg.states_flat,
                    derivatives_flat: executed.leg.derivatives_flat,
                });
            }
        }
    }

    if current_time < t_end - 1.0e-12 && !(hit_event && user_event_options.terminal) {
        let leg = propagate_segment(
            coast_dynamics,
            &current_state,
            current_time,
            t_end,
            integrator,
            steps,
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
        legs.push(ManeuverLeg {
            times: leg.times,
            states_flat: leg.states_flat,
            derivatives_flat: leg.derivatives_flat,
        });
    }

    let total_delta_v = applied_burns.iter().map(ImpulsiveBurnSpec::magnitude).sum();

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
        trajectory: ManeuverTrajectory {
            legs,
            burns: applied_burns,
            burn_epochs: applied_burn_epochs,
            total_delta_v,
            final_state: current_state,
            event_hit: hit_event,
            event_time: hit_event_time,
            event_state: hit_event_state,
            event_edge: hit_event_edge,
            event_value: hit_event_value,
            accepted_steps,
            rejected_steps,
            unresolved_burns,
            finite_burns,
        },
        command_outcomes,
    })
}

impl QueueEntry<'_> {
    fn command_index(&self) -> usize {
        match self {
            Self::Epoch { command_index, .. } | Self::Event { command_index, .. } => *command_index,
        }
    }

    fn command(&self) -> &PreparedManeuverCommand {
        match self {
            Self::Epoch { command, .. } | Self::Event { command, .. } => command,
        }
    }
}

struct ExecutedFiniteBurn {
    leg: ManeuverLeg,
    final_state: Vec<f64>,
    metadata: FiniteBurnExecution,
    accepted_steps: usize,
    rejected_steps: usize,
    event_hit: bool,
    event_time: Option<f64>,
    event_state: Option<Vec<f64>>,
    event_edge: Option<crate::events::EventEdge>,
    event_value: Option<f64>,
}

fn execute_finite_burn(
    finite: &PreparedFiniteCommand,
    integrator: IntegratorConfig,
    steps: usize,
    user_event: Option<&mut EventFn<'_>>,
    user_event_options: &EventOptions,
    event_ctx: &EventContext,
    start_time: f64,
    t_end: f64,
    start_state: &[f64],
) -> LeibnizResult<ExecutedFiniteBurn> {
    let finite_end = match &finite.duration {
        FiniteBurnDuration::FixedSeconds(seconds) => (start_time + seconds).min(t_end),
        FiniteBurnDuration::UntilEvent(condition) => find_nth_event(
            finite.dynamics.model.as_ref(),
            start_state,
            start_time,
            t_end,
            condition,
            1,
            event_ctx,
            integrator,
            steps,
        )?
        .map(|(time, _)| time)
        .unwrap_or(t_end),
        FiniteBurnDuration::UntilDepletion => {
            find_depletion_time(finite, start_state, start_time, t_end, integrator, steps)?
                .unwrap_or(t_end)
        }
    };

    let leg = propagate_segment(
        finite.dynamics.model.as_ref(),
        start_state,
        start_time,
        finite_end,
        integrator,
        steps,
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
        norm3([
            end_state[3] - start_state[3],
            end_state[4] - start_state[4],
            end_state[5] - start_state[5],
        ])
    } else {
        0.0
    };

    Ok(ExecutedFiniteBurn {
        leg: ManeuverLeg {
            times: leg.times,
            states_flat: leg.states_flat,
            derivatives_flat: leg.derivatives_flat,
        },
        final_state: end_state,
        metadata: FiniteBurnExecution {
            command_index: finite.command_index,
            start_time,
            end_time: actual_end,
            actual_duration_s: (actual_end - start_time).max(0.0),
            fuel_consumed_kg,
            achieved_delta_v,
        },
        accepted_steps: leg.accepted_steps,
        rejected_steps: leg.rejected_steps,
        event_hit: leg.event_hit,
        event_time: leg.event_time,
        event_state: leg.event_state,
        event_edge: leg.event_edge,
        event_value: leg.event_value,
    })
}

fn find_depletion_time(
    finite: &PreparedFiniteCommand,
    start_state: &[f64],
    start_time: f64,
    t_end: f64,
    integrator: IntegratorConfig,
    steps: usize,
) -> LeibnizResult<Option<f64>> {
    if start_state.len() < 7 {
        return Ok(None);
    }

    let mut depletion = |_: f64, state: &[f64]| {
        Ok(state.get(6).copied().unwrap_or(finite.dry_mass_kg) - finite.dry_mass_kg)
    };
    let mut depletion_event = EventFn::Custom(&mut depletion);
    let depletion_options = EventOptions {
        direction: -1,
        terminal: true,
        xtol: 1.0e-12,
        gtol: 1.0e-12,
    };
    let leg = propagate_segment(
        finite.dynamics.model.as_ref(),
        start_state,
        start_time,
        t_end,
        integrator,
        steps,
        Some(&mut depletion_event),
        &depletion_options,
    )?;
    Ok(leg.event_time)
}

fn record_command_outcome(
    command_outcomes: &mut [Option<PreparedCommandOutcome>],
    command_index: usize,
    outcome: PreparedCommandOutcome,
) {
    command_outcomes[command_index] = Some(outcome);
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            DynamicsBuilder, DynamicsRequest, ManeuverForceSpec, ModelSpec,
            providers::ResolvedEnvironment, request::ThrustForceConfig, two_body::TwoBody,
        },
        events::SurfaceEvent,
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::{
            FixedGuidance, PreparedFiniteCommand, PreparedImpulsiveCommand,
            PreparedManeuverCommand, PreparedManeuverPlan,
            types::{BurnFrame, BurnTrigger, EventCondition, EventTrigger},
        },
        numerics::math::norm3,
        spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        state_layout::StateLayout,
        units::GravParam,
        validation::Validatable,
    };

    const MU_EARTH: f64 = 398_600.4418;

    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 0,
            rtol: 1.0e-12,
            atol: 1.0e-14,
            max_step: f64::INFINITY,
            min_step: 1.0e-15,
            max_steps: 100_000,
        }
    }

    fn propulsion_system() -> PropulsionSystem {
        PropulsionSystem {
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
        }
    }

    fn prepare_dynamics(
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
    ) -> crate::dynamics::PreparedDynamics {
        let validated = Validatable::validate(DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: GravParam::new(MU_EARTH),
            },
            ResolvedEnvironment::unresolved(),
            Vec::new(),
            maneuver_forces,
            state_layout,
        ))
        .expect("dynamics request should validate");
        DynamicsBuilder::prepare(validated).expect("dynamics request should prepare")
    }

    #[test]
    fn propagate_no_burns_preserves_orbit() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let period = 2.0 * std::f64::consts::PI * (r.powi(3) / MU_EARTH).sqrt();

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, period],
            test_integrator(),
            100,
            None,
            EventOptions::default(),
        )
        .unwrap();

        assert_eq!(traj.legs.len(), 1);
        assert_eq!(traj.burns.len(), 0);
        assert!(!traj.event_hit);

        let fs = &traj.final_state;
        let r_final = norm3([fs[0], fs[1], fs[2]]);
        assert!(
            (r_final - r).abs() < 0.01,
            "radius after full period: expected {r}, got {r_final}"
        );
    }

    #[test]
    fn propagate_hohmann_reaches_target_radius() {
        let r1 = 6578.0;
        let r2 = 42164.0;
        let model = TwoBody::new(MU_EARTH);
        let v_c1 = (MU_EARTH / r1).sqrt();
        let y0 = [r1, 0.0, 0.0, 0.0, v_c1, 0.0];

        let plan = super::super::impulsive::hohmann_transfer(r1, r2, MU_EARTH).unwrap();
        let burns = plan.impulsive_burns().cloned().collect::<Vec<_>>();
        let t_end = burns.last().unwrap().epoch().unwrap();

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, t_end],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let r_final = norm3([fs[0], fs[1], fs[2]]);
        assert!(
            (r_final - r2).abs() < 1.0,
            "final radius: expected {r2}, got {r_final}"
        );
    }

    #[test]
    fn segments_match_burn_count() {
        let r1 = 7000.0;
        let model = TwoBody::new(MU_EARTH);
        let v_c = (MU_EARTH / r1).sqrt();
        let y0 = [r1, 0.0, 0.0, 0.0, v_c, 0.0];

        let burns = vec![
            ImpulsiveBurnSpec::new(100.0, [0.0, 0.1, 0.0]),
            ImpulsiveBurnSpec::new(200.0, [0.0, -0.05, 0.0]),
        ];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        assert_eq!(traj.legs.len(), 3);
        assert_eq!(traj.burns.len(), 2);
    }

    #[test]
    fn terminal_event_stops_propagation() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (r.powi(3) / MU_EARTH).sqrt();

        let y0 = [0.0, -r, 0.0, v, 0.0, 0.0];

        let event = EventFn::Surface(SurfaceEvent::Plane {
            component: 1,
            value: 0.0,
            direction: Some(1),
        });

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            Some(event),
            EventOptions {
                direction: 1,
                terminal: true,
                ..EventOptions::default()
            },
        )
        .unwrap();

        assert!(traj.event_hit, "should have detected a y=0 crossing");
        assert!(traj.event_time.is_some());
        let et = traj.event_time.unwrap();
        let expected = period / 4.0;
        assert!(
            (et - expected).abs() < 1.0,
            "event time {et} should be near period/4 ({expected})"
        );
    }

    #[test]
    fn lvlh_prograde_burn_increases_speed() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns = vec![ImpulsiveBurnSpec::with_frame(
            0.0,
            [0.0, 0.1, 0.0],
            BurnFrame::Lvlh,
        )];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 100.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let v_final = norm3([fs[3], fs[4], fs[5]]);
        assert!(
            v_final > v,
            "prograde LVLH burn should increase speed: {v_final} vs {v}"
        );
    }

    #[test]
    fn vnb_velocity_burn_increases_speed() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns = vec![ImpulsiveBurnSpec::with_frame(
            0.0,
            [0.1, 0.0, 0.0],
            BurnFrame::Vnb,
        )];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 100.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let v_final = norm3([fs[3], fs[4], fs[5]]);
        assert!(
            v_final > v,
            "VNB velocity burn should increase speed: {v_final} vs {v}"
        );
    }

    #[test]
    fn inertial_frame_unchanged() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns_old = vec![ImpulsiveBurnSpec::new(100.0, [0.0, 0.1, 0.0])];
        let burns_new = vec![ImpulsiveBurnSpec::with_frame(
            100.0,
            [0.0, 0.1, 0.0],
            BurnFrame::Inertial,
        )];

        let traj_old = propagate_with_maneuvers(
            &model,
            &y0,
            &burns_old,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();
        let traj_new = propagate_with_maneuvers(
            &model,
            &y0,
            &burns_new,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        for i in 0..6 {
            assert!(
                (traj_old.final_state[i] - traj_new.final_state[i]).abs() < 1.0e-12,
                "component {i} differs"
            );
        }
    }

    #[test]
    fn sphere_event_detects_radius_crossing() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v * 1.2, 0.0];

        let target_r = 8000.0;
        let event = EventFn::Surface(SurfaceEvent::Sphere {
            radius: target_r,
            direction: Some(1),
        });

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, 10000.0],
            test_integrator(),
            200,
            Some(event),
            EventOptions {
                direction: 1,
                terminal: true,
                ..EventOptions::default()
            },
        )
        .unwrap();

        assert!(traj.event_hit);
        if let Some(ref es) = traj.event_state {
            let r_event = norm3([es[0], es[1], es[2]]);
            assert!(
                (r_event - target_r).abs() < 0.1,
                "event radius: expected {target_r}, got {r_event}"
            );
        }
    }

    // -----------------------------------------------------------------
    // Event-triggered burn tests
    // -----------------------------------------------------------------

    #[test]
    fn burn_at_apoapsis_event() {
        // Eccentric orbit: periapsis at r=7000, boosted velocity
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3; // eccentric
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let period = 2.0
            * std::f64::consts::PI
            * ((r / (2.0 - r * v * v / MU_EARTH)).powi(3) / MU_EARTH).sqrt();

        // Burn 0.1 km/s prograde at first apoapsis
        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Apoapsis,
                occurrence: 1,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.1, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1, "one burn should have been applied");
        assert!(
            traj.burn_epochs.len() == 1,
            "burn execution should record one resolved epoch"
        );
        let burn_time = traj.burn_epochs[0];
        // Apoapsis should be roughly at half-period
        assert!(
            burn_time > period * 0.3 && burn_time < period * 0.7,
            "burn at apoapsis should be near half-period: burn_time={burn_time}, period={period}"
        );
        assert!(traj.unresolved_burns.is_empty());
    }

    #[test]
    fn burn_at_periapsis_event() {
        // Start at apoapsis of an eccentric orbit
        let r_apo = 12000.0;
        let a = 9500.0; // semi-major axis
        let v_apo = (MU_EARTH * (2.0 / r_apo - 1.0 / a)).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [-r_apo, 0.0, 0.0, 0.0, -v_apo, 0.0]; // at apoapsis

        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Periapsis,
                occurrence: 1,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.5, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 2.0 * period],
            test_integrator(),
            300,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1);
        let burn_time = traj.burn_epochs[0];
        // Periapsis should be near half-period from apoapsis
        assert!(
            burn_time > period * 0.3 && burn_time < period * 0.7,
            "periapsis should be near half-period: t={burn_time}, P={period}"
        );
    }

    #[test]
    fn burn_at_second_apoapsis() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3;
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let a = r / (2.0 - r * v * v / MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        // Burn at 2nd apoapsis
        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Apoapsis,
                occurrence: 2,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.05, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 3.0 * period],
            test_integrator(),
            300,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1);
        let burn_time = traj.burn_epochs[0];
        // 2nd apoapsis should be near 1.5 * period
        assert!(
            burn_time > period * 1.2 && burn_time < period * 1.8,
            "2nd apoapsis should be near 1.5*P: t={burn_time}, P={period}"
        );
    }

    #[test]
    fn mixed_epoch_and_event_burns() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3;
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let a = r / (2.0 - r * v * v / MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        let burns = vec![
            // Epoch burn at t=100
            ImpulsiveBurnSpec::new(100.0, [0.0, 0.01, 0.0]),
            // Event burn at first apoapsis
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.05, 0.0],
                BurnFrame::Inertial,
            ),
        ];

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &burns,
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 2, "both burns should have been applied");
        assert!(traj.unresolved_burns.is_empty());
    }

    #[test]
    fn prepared_plan_execution_uses_finite_command_dynamics() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0, 500.0];
        let propulsion = propulsion_system();
        let thrust_force = ManeuverForceSpec::Thrust(ThrustForceConfig {
            propulsion: propulsion.clone(),
            throttles: vec![1.0],
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
            reference_mass_kg: 500.0,
        });
        let coast_dynamics = prepare_dynamics(Vec::new(), StateLayout::TranslationalMass7);
        let plan = PreparedManeuverPlan::new(vec![
            PreparedManeuverCommand::Finite(PreparedFiniteCommand {
                command_index: 0,
                trigger: BurnTrigger::Epoch(0.0),
                duration: FiniteBurnDuration::FixedSeconds(30.0),
                dynamics: prepare_dynamics(vec![thrust_force], StateLayout::TranslationalMass7),
                dry_mass_kg: 500.0 - propulsion.total_fuel_mass(),
            }),
            PreparedManeuverCommand::Impulsive(PreparedImpulsiveCommand {
                command_index: 1,
                burn: ImpulsiveBurnSpec::new(60.0, [0.0, 0.05, 0.0]),
            }),
        ]);
        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let execution = propagate_prepared_plan_ctx(
            coast_dynamics.model.as_ref(),
            &plan,
            &y0,
            [0.0, 120.0],
            test_integrator(),
            4,
            None,
            EventOptions::default(),
            &ctx,
        )
        .expect("mixed finite/impulsive plan should propagate");
        let traj = execution.trajectory;

        assert_eq!(traj.legs.len(), 3);
        assert!((traj.legs[0].times[traj.legs[0].times.len() - 1] - 30.0).abs() < 1.0e-12);
        assert!((traj.legs[1].times[traj.legs[1].times.len() - 1] - 60.0).abs() < 1.0e-12);
        assert!((traj.legs[2].times[traj.legs[2].times.len() - 1] - 120.0).abs() < 1.0e-12);
        assert_eq!(traj.burns.len(), 1);
        assert_eq!(traj.finite_burns.len(), 1);
        assert!((traj.finite_burns[0].actual_duration_s - 30.0).abs() < 1.0e-12);
        assert!(traj.finite_burns[0].fuel_consumed_kg > 0.0);
        assert!(traj.finite_burns[0].achieved_delta_v > 0.0);
    }
}
