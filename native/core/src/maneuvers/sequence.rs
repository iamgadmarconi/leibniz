/// Segment-based trajectory propagation with impulsive burns.
///
/// Supports both epoch-triggered and event-triggered burns. Epoch-triggered burns
/// use the original segment-partitioning approach. Event-triggered burns are resolved
/// via forward-marching propagation: propagate → detect Nth event → apply burn → repeat.
use crate::dynamics::DynamicsModel;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{self, EventFn, IntegratorConfig};
use crate::propagation::EventOptions;

use crate::math::{cross3, dot3, mul_mat3_vec3, norm3, normalize3};

use super::event_conditions::{EventContext, build_event_fn};
use super::types::{
    BurnFrame, BurnTrigger, EventCondition, ImpulsiveBurnSpec, ManeuverLeg, ManeuverTrajectory,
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
pub fn propagate_with_maneuvers(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut event: Option<EventFn<'_>>,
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
pub fn propagate_with_maneuvers_ctx(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut user_event: Option<EventFn<'_>>,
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
            .unwrap()
            .partial_cmp(&b.epoch().unwrap())
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // If no event-triggered burns, use the fast epoch-only path
    if event_burns.is_empty() {
        return propagate_epoch_only(
            model,
            y0,
            &epoch_burns,
            t_span,
            integrator,
            steps_per_segment,
            user_event,
            user_event_options,
        );
    }

    // Forward-marching resolution for mixed epoch/event burns
    propagate_with_events(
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

/// Fast path: epoch-triggered burns only (original algorithm).
fn propagate_epoch_only(
    model: &dyn DynamicsModel,
    y0: &[f64],
    sorted_burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut event: Option<EventFn<'_>>,
    event_options: EventOptions,
) -> LeibnizResult<ManeuverTrajectory> {
    let dim = model.dim();
    let t_start = t_span[0];
    let t_end = t_span[1];

    let mut current_state = y0.to_vec();
    let mut legs = Vec::new();
    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;

    // Apply burns at t_start immediately
    for burn in sorted_burns {
        let ep = burn.epoch().unwrap();
        if (ep - t_start).abs() < 1.0e-12 {
            let dv = resolve_dv(
                &current_state,
                &burn.delta_v,
                burn.frame,
                &burn.frame_origin,
            );
            apply_dv(&mut current_state, &dv);
        }
    }

    // Collect interior burn epochs
    let mut interior_epochs: Vec<f64> = Vec::new();
    for burn in sorted_burns {
        let ep = burn.epoch().unwrap();
        if ep > t_start + 1.0e-12 && ep < t_end - 1.0e-12 {
            if interior_epochs.is_empty() || ep > *interior_epochs.last().unwrap() + 1.0e-12 {
                interior_epochs.push(ep);
            }
        }
    }

    let mut seg_bounds = vec![t_start];
    seg_bounds.extend_from_slice(&interior_epochs);
    seg_bounds.push(t_end);

    let steps = steps_per_segment.max(2);

    for seg_idx in 0..seg_bounds.len() - 1 {
        let seg_start = seg_bounds[seg_idx];
        let seg_end = seg_bounds[seg_idx + 1];

        if seg_end - seg_start < 1.0e-14 {
            continue;
        }

        let t_eval = linspace(seg_start, seg_end, steps);

        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = integrators::dispatch(
            integrator,
            &mut rhs_cb,
            &current_state,
            &t_eval,
            false,
            event.as_mut(),
            event_options.direction,
            event_options.terminal,
            event_options.xtol,
            event_options.gtol,
        )?;

        if result.event_hit {
            if let Some(ref es) = result.event_state {
                current_state = es.clone();
            } else {
                let n_states = result.times.len();
                current_state = result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec();
            }
            hit_event = true;
            hit_event_time = result.event_time;
            hit_event_state = result.event_state.clone();

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
            });

            if event_options.terminal {
                break;
            }
        } else {
            let n_states = result.times.len();
            current_state = result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec();

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
            });
        }

        // Apply burns at this segment boundary
        for burn in sorted_burns {
            let ep = burn.epoch().unwrap();
            if (ep - seg_end).abs() < 1.0e-12 && (ep - t_start).abs() > 1.0e-12 {
                let dv = resolve_dv(
                    &current_state,
                    &burn.delta_v,
                    burn.frame,
                    &burn.frame_origin,
                );
                apply_dv(&mut current_state, &dv);
            }
        }
    }

    let total_delta_v = sorted_burns.iter().map(|b| b.magnitude()).sum();

    Ok(ManeuverTrajectory {
        legs,
        burns: sorted_burns.to_vec(),
        total_delta_v,
        final_state: current_state,
        event_hit: hit_event,
        event_time: hit_event_time,
        event_state: hit_event_state,
        unresolved_burns: Vec::new(),
    })
}

// ---------------------------------------------------------------------------
// Queue-based burn execution
// ---------------------------------------------------------------------------

/// Propagate with a mix of epoch-triggered and event-triggered burns.
///
/// Burns are processed as a unified queue: epoch burns first (sorted by epoch),
/// then event burns in user order. Each burn is fully resolved and applied
/// before the next is considered.
fn propagate_with_events(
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
    let mut unresolved: Vec<usize> = Vec::new();

    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;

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
                let ep = burn.epoch().unwrap();
                (ep - t_start).abs() < 1.0e-12
            }
            _ => false,
        };
        if !is_start_epoch {
            break;
        }
        if let QueueEntry::Epoch(burn) = queue.remove(0) {
            let dv = resolve_dv(
                &current_state,
                &burn.delta_v,
                burn.frame,
                &burn.frame_origin,
            );
            apply_dv(&mut current_state, &dv);
            applied_burns.push(burn);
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
                let ep = burn.epoch().unwrap();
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
                    }

                    current_state = leg.final_state;
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
                    });

                    if leg.event_hit && user_event_options.terminal {
                        continue;
                    }
                }

                // Apply the burn. Frame origin is the dominant body at burn time.
                let burn_origin = compute_burn_origin(&current_state, ep, None, event_ctx);
                let dv = resolve_dv(&current_state, &burn.delta_v, burn.frame, &burn_origin);
                apply_dv(&mut current_state, &dv);
                current_time = ep;
                applied_burns.push(burn);
            }
            QueueEntry::Event(orig_idx, mut burn) => {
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
                    }

                    current_state = leg.final_state;
                    current_time = search_start;
                    legs.push(ManeuverLeg {
                        times: leg.times,
                        states_flat: leg.states_flat,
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

                if let Some((t_event, state_at_event)) = found {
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
                        legs.push(ManeuverLeg {
                            times: leg.times,
                            states_flat: leg.states_flat,
                        });

                        if leg.event_hit && user_event_options.terminal {
                            unresolved.push(orig_idx);
                            continue;
                        }
                    }

                    // Apply the burn. Frame origin uses event target body or dominant body.
                    burn.resolved_epoch = Some(t_with_offset);
                    let burn_origin = compute_burn_origin(
                        &current_state,
                        t_with_offset,
                        Some(&trigger.condition),
                        event_ctx,
                    );
                    let dv = resolve_dv(&current_state, &burn.delta_v, burn.frame, &burn_origin);
                    apply_dv(&mut current_state, &dv);
                    current_time = t_with_offset;
                    applied_burns.push(burn);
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
        legs.push(ManeuverLeg {
            times: leg.times,
            states_flat: leg.states_flat,
        });
    }

    let total_delta_v = applied_burns.iter().map(|b| b.magnitude()).sum();

    Ok(ManeuverTrajectory {
        legs,
        burns: applied_burns,
        total_delta_v,
        final_state: current_state,
        event_hit: hit_event,
        event_time: hit_event_time,
        event_state: hit_event_state,
        unresolved_burns: unresolved,
    })
}

// ---------------------------------------------------------------------------
// Single-event Nth-occurrence search
// ---------------------------------------------------------------------------

/// Find the Nth occurrence of an event condition in `[t_start, t_end]`.
///
/// First tries `predict_apsidal_time` for an analytical shortcut. Otherwise
/// does a single non-terminal propagation with `retain_internal_history=true`,
/// walks the internal step grid to count zero-crossings, and when the Nth
/// crossing is found, refines that single step with terminal event integration.
///
/// Returns `(t_event, state_at_event)` or `None` if the Nth occurrence is not found.
fn find_nth_event(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_start: f64,
    t_end: f64,
    condition: &EventCondition,
    occurrence: u32,
    ctx: &EventContext,
    integrator: IntegratorConfig,
    steps: usize,
) -> LeibnizResult<Option<(f64, Vec<f64>)>> {
    if t_end - t_start < 1.0e-14 || occurrence == 0 {
        return Ok(None);
    }

    // Compute the frame origin at t_start using dominant body detection
    let origin_at_start = compute_burn_origin(y0, t_start, None, ctx);

    // --- Analytical shortcut for apsidal events (two-body only) ---
    // Skipped in n-body mode: Keplerian prediction is inaccurate with perturbations.
    if ctx.central_body_index.is_none() {
        if let Some(t_predicted) = predict_apsidal_time(
            y0,
            ctx.mu,
            condition,
            occurrence,
            t_start,
            t_end,
            &origin_at_start,
        ) {
            // Get state at predicted time via Kepler propagation
            let r = [
                y0[0] - origin_at_start[0],
                y0[1] - origin_at_start[1],
                y0[2] - origin_at_start[2],
            ];
            let v = [
                y0[3] - origin_at_start[3],
                y0[4] - origin_at_start[4],
                y0[5] - origin_at_start[5],
            ];
            let dt = t_predicted - t_start;
            let (r_new, v_new) = crate::transfers::kepler::propagate_kep(r, v, dt, ctx.mu);
            // Add back the central body's state at the predicted time
            // Use the same body for reconstruction as at t_start (Kepler assumes single body)
            let origin_at_event = compute_burn_origin(y0, t_predicted, None, ctx);
            let mut state = y0.to_vec();
            state[0] = r_new[0] + origin_at_event[0];
            state[1] = r_new[1] + origin_at_event[1];
            state[2] = r_new[2] + origin_at_event[2];
            state[3] = v_new[0] + origin_at_event[3];
            state[4] = v_new[1] + origin_at_event[4];
            state[5] = v_new[2] + origin_at_event[5];
            return Ok(Some((t_predicted, state)));
        }
    } // end ctx.central_body_index.is_none()

    // --- Numerical path: single propagation with internal step history ---
    let t_eval = linspace(t_start, t_end, steps.max(10));
    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        &t_eval,
        true, // retain_internal_history
        None,
        0,
        false,
        1.0e-12,
        1.0e-12,
    )?;

    let dim = model.dim();
    let step_times = result.internal_times.as_ref().unwrap_or(&result.times);
    let step_states = result
        .internal_states_flat
        .as_ref()
        .unwrap_or(&result.states_flat);

    if step_times.len() < 2 {
        return Ok(None);
    }

    let built = build_event_fn(condition, ctx);
    let direction = built.direction;
    let mut func = built.func;

    let state0 = &step_states[0..dim];
    let mut g_prev = func(step_times[0], state0)?;
    let mut count: u32 = 0;

    for si in 1..step_times.len() {
        let t_i = step_times[si];
        let state_i = &step_states[si * dim..(si + 1) * dim];
        let g_new = func(t_i, state_i)?;

        let crossed = if direction == 0 {
            (g_prev < 0.0 && g_new >= 0.0) || (g_prev > 0.0 && g_new <= 0.0)
        } else if direction > 0 {
            g_prev < 0.0 && g_new >= 0.0
        } else {
            g_prev > 0.0 && g_new <= 0.0
        };

        if crossed {
            count += 1;
            if count == occurrence {
                // Refine this single step with terminal event integration
                let t_step_start = step_times[si - 1];
                let state_step_start = &step_states[(si - 1) * dim..si * dim];

                let built2 = build_event_fn(condition, ctx);
                let refine_direction = built2.direction;
                let mut refine_func = built2.func;

                let t_refine = linspace(t_step_start, t_i, 5);
                let mut event_fn = EventFn::Custom(&mut *refine_func);
                let mut rhs_cb2 = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

                let refine_result = integrators::dispatch(
                    integrator,
                    &mut rhs_cb2,
                    state_step_start,
                    &t_refine,
                    false,
                    Some(&mut event_fn),
                    refine_direction,
                    true,
                    1.0e-12,
                    1.0e-12,
                )?;

                if refine_result.event_hit {
                    let t_event = refine_result.event_time.unwrap();
                    let state_event = refine_result.event_state.unwrap_or_else(|| {
                        let n = refine_result.times.len();
                        refine_result.states_flat[(n - 1) * dim..n * dim].to_vec()
                    });
                    return Ok(Some((t_event, state_event)));
                }
                // Refinement didn't converge — fall through (return None)
                return Ok(None);
            }
        }
        g_prev = g_new;
    }

    Ok(None)
}

// ---------------------------------------------------------------------------
// Analytical apsidal prediction
// ---------------------------------------------------------------------------

/// For Periapsis/Apoapsis on elliptic orbits, analytically predict the time of
/// the Nth occurrence. Returns None for near-circular, hyperbolic, or non-apsidal.
fn predict_apsidal_time(
    state: &[f64],
    mu: f64,
    condition: &EventCondition,
    occurrence: u32,
    t_start: f64,
    t_end: f64,
    frame_origin: &[f64; 6],
) -> Option<f64> {
    let is_periapsis = match condition {
        EventCondition::Periapsis => true,
        EventCondition::Apoapsis => false,
        _ => return None,
    };

    if mu < 1.0e-10 {
        return None;
    }

    let r = [
        state[0] - frame_origin[0],
        state[1] - frame_origin[1],
        state[2] - frame_origin[2],
    ];
    let v = [
        state[3] - frame_origin[3],
        state[4] - frame_origin[4],
        state[5] - frame_origin[5],
    ];

    let r_mag = norm3(r);
    if r_mag < 1.0e-10 {
        return None;
    }

    // Orbital energy → semi-major axis
    let v_sq = dot3(v, v);
    let energy = 0.5 * v_sq - mu / r_mag;
    if energy >= 0.0 {
        return None; // hyperbolic/parabolic
    }

    let a = -mu / (2.0 * energy);
    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1.0e-20 {
        return None;
    }

    // Eccentricity
    let rv = dot3(r, v);
    let e_vec = [
        (v_sq - mu / r_mag) * r[0] / mu - rv * v[0] / mu,
        (v_sq - mu / r_mag) * r[1] / mu - rv * v[1] / mu,
        (v_sq - mu / r_mag) * r[2] / mu - rv * v[2] / mu,
    ];
    let e = norm3(e_vec);

    let n_motion = (mu / a.powi(3)).sqrt(); // mean motion
    let period = std::f64::consts::TAU / n_motion;

    // Near-circular guard: for e < 1e-6, analytical prediction is unreliable
    // and periapsis/apoapsis are physically meaningless. Fall back to numerical.
    if e < 1.0e-6 {
        return None;
    }

    // Compute current eccentric anomaly via ic2par
    let elements = crate::transfers::kepler::ic2par(r, v, mu);
    let ea_current = elements[5];
    let m_current = ea_current - e * ea_current.sin();

    // Target mean anomaly: 0 for periapsis, π for apoapsis
    let m_target = if is_periapsis {
        0.0
    } else {
        std::f64::consts::PI
    };

    // Time from current state to the NEXT target (must be in the future)
    let mut dm = (m_target - m_current).rem_euclid(std::f64::consts::TAU);
    // If dm is essentially zero, the spacecraft is already at the target apse.
    // Skip to the NEXT orbit to avoid returning t ≈ t_start.
    // Use a tight threshold: only skip if within ~0.1% of the orbit of the target.
    if dm < 1.0e-6 {
        dm += std::f64::consts::TAU;
    }
    let dt_first = dm / n_motion;
    let t_first = t_start + dt_first;

    let t_event = t_first + (occurrence as f64 - 1.0) * period;

    if t_event <= t_end + 1.0e-12 {
        Some(t_event)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// Segment propagation helper
// ---------------------------------------------------------------------------

struct SegmentResult {
    times: Vec<f64>,
    states_flat: Vec<f64>,
    final_state: Vec<f64>,
    event_hit: bool,
    event_time: Option<f64>,
    event_state: Option<Vec<f64>>,
}

fn propagate_segment(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_start: f64,
    t_end: f64,
    integrator: IntegratorConfig,
    steps: usize,
    event: Option<&mut EventFn<'_>>,
    event_options: &EventOptions,
) -> LeibnizResult<SegmentResult> {
    let dim = model.dim();
    let t_eval = linspace(t_start, t_end, steps);

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        &t_eval,
        false,
        event,
        event_options.direction,
        event_options.terminal,
        event_options.xtol,
        event_options.gtol,
    )?;

    let n_states = result.times.len();
    let final_state = if result.event_hit {
        result
            .event_state
            .clone()
            .unwrap_or_else(|| result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec())
    } else {
        result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec()
    };

    Ok(SegmentResult {
        times: result.times,
        states_flat: result.states_flat,
        final_state,
        event_hit: result.event_hit,
        event_time: result.event_time,
        event_state: result.event_state,
    })
}

// ---------------------------------------------------------------------------
// Shared utilities
// ---------------------------------------------------------------------------

/// Determine the frame origin for a burn in n-body mode.
///
/// Determine the frame origin for a burn in n-body mode.
///
/// Priority:
/// 1. If the burn's event condition references a specific body, use that body.
/// 2. Otherwise, use `resolve_frame_origin` (dominant SOI → central body → static).
fn compute_burn_origin(
    sc_state: &[f64],
    t: f64,
    event_condition: Option<&super::types::EventCondition>,
    ctx: &super::event_conditions::EventContext,
) -> [f64; 6] {
    // Priority 1: event's target body
    if let Some(cond) = event_condition {
        if let Some(bi) = cond.target_body_index() {
            return super::event_conditions::origin_for_body(ctx, bi, t);
        }
    }

    // Priority 2+3: dominant body or central body or static
    super::event_conditions::resolve_frame_origin(ctx, sc_state, t)
}

/// Rotate delta-V from the specified burn frame into the inertial frame.
fn resolve_dv(state: &[f64], dv: &[f64; 3], frame: BurnFrame, frame_origin: &[f64; 6]) -> [f64; 3] {
    match frame {
        BurnFrame::Inertial => *dv,
        BurnFrame::Lvlh => {
            let r = [
                state[0] - frame_origin[0],
                state[1] - frame_origin[1],
                state[2] - frame_origin[2],
            ];
            let v = [
                state[3] - frame_origin[3],
                state[4] - frame_origin[4],
                state[5] - frame_origin[5],
            ];
            let r_hat = normalize3(r).unwrap_or([1.0, 0.0, 0.0]);
            let h = cross3(r, v);
            let w_hat = normalize3(h).unwrap_or([0.0, 0.0, 1.0]);
            let s_hat = cross3(w_hat, r_hat);
            let dcm = [
                [r_hat[0], s_hat[0], w_hat[0]],
                [r_hat[1], s_hat[1], w_hat[1]],
                [r_hat[2], s_hat[2], w_hat[2]],
            ];
            mul_mat3_vec3(dcm, *dv)
        }
        BurnFrame::Vnb => {
            let v = [
                state[3] - frame_origin[3],
                state[4] - frame_origin[4],
                state[5] - frame_origin[5],
            ];
            let r = [
                state[0] - frame_origin[0],
                state[1] - frame_origin[1],
                state[2] - frame_origin[2],
            ];
            let v_hat = normalize3(v).unwrap_or([1.0, 0.0, 0.0]);
            let h = cross3(r, v);
            let n_hat = normalize3(h).unwrap_or([0.0, 0.0, 1.0]);
            let b_hat = cross3(v_hat, n_hat);
            let dcm = [
                [v_hat[0], n_hat[0], b_hat[0]],
                [v_hat[1], n_hat[1], b_hat[1]],
                [v_hat[2], n_hat[2], b_hat[2]],
            ];
            mul_mat3_vec3(dcm, *dv)
        }
    }
}

fn apply_dv(state: &mut [f64], dv: &[f64; 3]) {
    state[3] += dv[0];
    state[4] += dv[1];
    state[5] += dv[2];
}

fn linspace(start: f64, end: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let step = (end - start) / (n - 1) as f64;
    (0..n).map(|i| start + i as f64 * step).collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::two_body::TwoBody;
    use crate::events::SurfaceEvent;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};
    use crate::maneuvers::types::{BurnFrame, BurnTrigger, EventCondition, EventTrigger};
    use crate::math::norm3;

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
        let t_end = plan.burns.last().unwrap().epoch().unwrap();

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &plan.burns,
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
            traj.burns[0].resolved_epoch.is_some(),
            "burn should have a resolved epoch"
        );
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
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
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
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
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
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
}
