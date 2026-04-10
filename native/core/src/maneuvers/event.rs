use super::{
    event_conditions::EventContext,
    event_search::find_nth_event,
    segment::{apply_dv, propagate_segment, resolve_burn_origin, resolve_dv},
    types::{BurnTrigger, ImpulsiveBurnSpec, ManeuverLeg, ManeuverTrajectory},
};
use crate::{
    dynamics::DynamicsModel,
    errors::LeibnizResult,
    integrators::{EventFn, IntegratorConfig},
    propagation::EventOptions,
};

/// Propagate with a mix of epoch-triggered and event-triggered burns.
///
/// Burns are processed as a unified queue: epoch burns first (sorted by epoch),
/// then event burns in user order. Each burn is fully resolved and applied
/// before the next is considered.
pub(super) fn propagate_with_events(
    model: &dyn DynamicsModel,
    y0: &[f64],
    epoch_burns: Vec<ImpulsiveBurnSpec>,
    event_burns: Vec<(usize, ImpulsiveBurnSpec)>,
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut user_event: Option<EventFn<'_>>,
    user_event_options: EventOptions,
    event_ctx: &EventContext,
) -> LeibnizResult<ManeuverTrajectory> {
    let t_start = t_span[0];
    let t_end = t_span[1];
    let steps = steps_per_segment.max(2);

    let mut current_state = y0.to_vec();
    let mut current_time = t_start;
    let mut legs = Vec::new();
    let mut applied_burns: Vec<ImpulsiveBurnSpec> = Vec::new();
    let mut applied_burn_epochs: Vec<f64> = Vec::new();
    let mut unresolved: Vec<usize> = Vec::new();
    let mut accepted_steps = 0usize;
    let mut rejected_steps = 0usize;

    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;
    let mut hit_event_edge: Option<crate::events::EventEdge> = None;
    let mut hit_event_value: Option<f64> = None;

    // Build unified queue: epoch burns first (already sorted), then event burns in user order
    enum QueueEntry {
        Epoch(ImpulsiveBurnSpec),
        Event(usize, ImpulsiveBurnSpec), // (original_index, burn)
    }

    let mut queue: Vec<QueueEntry> = Vec::new();
    for burn in epoch_burns {
        queue.push(QueueEntry::Epoch(burn));
    }
    for (orig_idx, burn) in event_burns {
        queue.push(QueueEntry::Event(orig_idx, burn));
    }

    // Apply epoch burns at t_start
    // (Process them before the main loop since they don't need propagation)
    while !queue.is_empty() {
        let is_start_epoch = match &queue[0] {
            QueueEntry::Epoch(burn) => {
                let ep = burn.epoch().unwrap_or(f64::NAN);
                (ep - t_start).abs() < 1.0e-12
            }
            _ => false,
        };
        if !is_start_epoch {
            break;
        }
        if let QueueEntry::Epoch(burn) = queue.remove(0) {
            let burn_origin = resolve_burn_origin(&burn.frame, t_start, event_ctx)?;
            let dv = resolve_dv(&current_state, &burn.delta_v, &burn.frame, &burn_origin);
            apply_dv(&mut current_state, &dv);
            applied_burns.push(burn);
            applied_burn_epochs.push(t_start);
        }
    }

    // Process queue front-to-back
    for entry in queue {
        if current_time >= t_end - 1.0e-12 {
            // Past the end — mark event burns as unresolved
            if let QueueEntry::Event(orig_idx, _) = entry {
                unresolved.push(orig_idx);
            }
            continue;
        }
        if hit_event && user_event_options.terminal {
            if let QueueEntry::Event(orig_idx, _) = entry {
                unresolved.push(orig_idx);
            }
            continue;
        }

        match entry {
            QueueEntry::Epoch(burn) => {
                let ep = burn.epoch().unwrap_or(f64::NAN);
                // Propagate to the epoch
                if ep - current_time > 1.0e-14 {
                    let leg = propagate_segment(
                        model,
                        &current_state,
                        current_time,
                        ep,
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

                    if leg.event_hit && user_event_options.terminal {
                        continue;
                    }
                }

                // Apply the burn. Frame origin is the dominant body at burn time.
                let burn_origin = resolve_burn_origin(&burn.frame, ep, event_ctx)?;
                let dv = resolve_dv(&current_state, &burn.delta_v, &burn.frame, &burn_origin);
                apply_dv(&mut current_state, &dv);
                current_time = ep;
                applied_burns.push(burn);
                applied_burn_epochs.push(ep);
            }
            QueueEntry::Event(orig_idx, burn) => {
                let trigger = match &burn.trigger {
                    BurnTrigger::Event(trig) => trig.clone(),
                    _ => unreachable!(),
                };

                let search_start = trigger
                    .window
                    .map(|w| w[0].max(current_time))
                    .unwrap_or(current_time);
                let search_end = trigger.window.map(|w| w[1].min(t_end)).unwrap_or(t_end);

                if search_start >= search_end {
                    unresolved.push(orig_idx);
                    continue;
                }

                // If we need to advance to the search window start, propagate there first
                if search_start - current_time > 1.0e-14 {
                    let leg = propagate_segment(
                        model,
                        &current_state,
                        current_time,
                        search_start,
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
                    current_time = search_start;
                    accepted_steps += leg.accepted_steps;
                    rejected_steps += leg.rejected_steps;
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
                        derivatives_flat: leg.derivatives_flat,
                    });

                    if leg.event_hit && user_event_options.terminal {
                        unresolved.push(orig_idx);
                        continue;
                    }
                }

                // Find the Nth event
                let found = find_nth_event(
                    model,
                    &current_state,
                    current_time,
                    search_end,
                    &trigger.condition,
                    trigger.occurrence,
                    event_ctx,
                    integrator,
                    steps,
                )?;

                if let Some((t_event, _state_at_event)) = found {
                    let t_with_offset = t_event + trigger.offset;
                    if t_with_offset > search_end + 1.0e-12 {
                        unresolved.push(orig_idx);
                        continue;
                    }

                    // Propagate from current_time to t_with_offset (collecting trajectory)
                    if t_with_offset - current_time > 1.0e-14 {
                        let leg = propagate_segment(
                            model,
                            &current_state,
                            current_time,
                            t_with_offset,
                            integrator,
                            steps,
                            user_event.as_mut(),
                            &user_event_options,
                        )?;

                        if leg.event_hit {
                            hit_event = true;
                            hit_event_time = leg.event_time;
                            hit_event_state = leg.event_state.clone();
                        }

                        current_state = leg.final_state;
                        accepted_steps += leg.accepted_steps;
                        rejected_steps += leg.rejected_steps;
                        legs.push(ManeuverLeg {
                            times: leg.times,
                            states_flat: leg.states_flat,
                            derivatives_flat: leg.derivatives_flat,
                        });

                        if leg.event_hit && user_event_options.terminal {
                            unresolved.push(orig_idx);
                            continue;
                        }
                    }

                    // Apply the burn. Frame origin uses event target body or dominant body.
                    let burn_origin = resolve_burn_origin(&burn.frame, t_with_offset, event_ctx)?;
                    let dv = resolve_dv(&current_state, &burn.delta_v, &burn.frame, &burn_origin);
                    apply_dv(&mut current_state, &dv);
                    current_time = t_with_offset;
                    applied_burns.push(burn);
                    applied_burn_epochs.push(t_with_offset);
                } else {
                    unresolved.push(orig_idx);
                }
            }
        }
    }

    // Final propagation to t_end if needed
    if current_time < t_end - 1.0e-12 && !(hit_event && user_event_options.terminal) {
        let leg = propagate_segment(
            model,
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

    let total_delta_v = applied_burns.iter().map(|b| b.magnitude()).sum();

    Ok(ManeuverTrajectory {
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
        unresolved_burns: unresolved,
        finite_burns: Vec::new(),
    })
}
