use super::{
    event_conditions::EventContext,
    segment::{apply_dv, linspace, resolve_burn_origin, resolve_dv},
    types::{ImpulsiveBurnSpec, ManeuverLeg, ManeuverTrajectory},
};
use crate::{
    dynamics::DynamicsModel,
    errors::LeibnizResult,
    integrators::{self, EventFn, IntegratorConfig},
    propagation::EventOptions,
};

/// Fast path: epoch-triggered burns only (original algorithm).
pub(super) fn propagate_epoch_only(
    model: &dyn DynamicsModel,
    y0: &[f64],
    sorted_burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut event: Option<EventFn<'_>>,
    event_options: EventOptions,
    event_ctx: &EventContext,
) -> LeibnizResult<ManeuverTrajectory> {
    let dim = model.dim();
    let t_start = t_span[0];
    let t_end = t_span[1];

    let mut current_state = y0.to_vec();
    let mut legs = Vec::new();
    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;
    let mut hit_event_edge: Option<crate::events::EventEdge> = None;
    let mut hit_event_value: Option<f64> = None;
    let mut accepted_steps = 0usize;
    let mut rejected_steps = 0usize;

    // Apply burns at t_start immediately
    for burn in sorted_burns {
        let Some(ep) = burn.epoch() else { continue };
        if (ep - t_start).abs() < 1.0e-12 {
            let burn_origin = resolve_burn_origin(&burn.frame, ep, event_ctx)?;
            let dv = resolve_dv(&current_state, &burn.delta_v, &burn.frame, &burn_origin);
            apply_dv(&mut current_state, &dv);
        }
    }

    // Collect interior burn epochs
    let mut interior_epochs: Vec<f64> = Vec::new();
    for burn in sorted_burns {
        let Some(ep) = burn.epoch() else { continue };
        if ep > t_start + 1.0e-12
            && ep < t_end - 1.0e-12
            && (interior_epochs.is_empty() || ep > *interior_epochs.last().unwrap() + 1.0e-12)
        {
            interior_epochs.push(ep);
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
            &event_options,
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
            hit_event_edge = result.event_edge;
            hit_event_value = result.event_value;
            accepted_steps += result.accepted_steps;
            rejected_steps += result.rejected_steps;

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
                derivatives_flat: result.derivatives_flat,
            });

            if event_options.terminal {
                break;
            }
        } else {
            let n_states = result.times.len();
            current_state = result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec();
            accepted_steps += result.accepted_steps;
            rejected_steps += result.rejected_steps;

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
                derivatives_flat: result.derivatives_flat,
            });
        }

        // Apply burns at this segment boundary
        for burn in sorted_burns {
            let Some(ep) = burn.epoch() else { continue };
            if (ep - seg_end).abs() < 1.0e-12 && (ep - t_start).abs() > 1.0e-12 {
                let burn_origin = resolve_burn_origin(&burn.frame, ep, event_ctx)?;
                let dv = resolve_dv(&current_state, &burn.delta_v, &burn.frame, &burn_origin);
                apply_dv(&mut current_state, &dv);
            }
        }
    }

    let total_delta_v = sorted_burns.iter().map(|b| b.magnitude()).sum();
    let burn_epochs = sorted_burns
        .iter()
        .filter_map(ImpulsiveBurnSpec::epoch)
        .collect();

    Ok(ManeuverTrajectory {
        legs,
        burns: sorted_burns.to_vec(),
        burn_epochs,
        total_delta_v,
        final_state: current_state,
        event_hit: hit_event,
        event_time: hit_event_time,
        event_state: hit_event_state,
        event_edge: hit_event_edge,
        event_value: hit_event_value,
        accepted_steps,
        rejected_steps,
        unresolved_burns: Vec::new(),
        finite_burns: Vec::new(),
    })
}
