use crate::dynamics::DynamicsModel;
use crate::errors::LeibnizResult;
use crate::integrators::{self, EventFn, IntegratorConfig};
use crate::math::{cross3, dot3, norm3};
use crate::propagation::EventOptions;

use super::event_conditions::{EventContext, build_event_fn};
use super::segment::{compute_burn_origin, linspace};
use super::types::EventCondition;

/// Find the Nth occurrence of an event condition in `[t_start, t_end]`.
///
/// First tries `predict_apsidal_time` for an analytical shortcut. Otherwise
/// does a single non-terminal propagation with `retain_internal_history=true`,
/// walks the internal step grid to count zero-crossings, and when the Nth
/// crossing is found, refines that single step with terminal event integration.
///
/// Returns `(t_event, state_at_event)` or `None` if the Nth occurrence is not found.
pub(super) fn find_nth_event(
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
    let no_event_options = EventOptions {
        direction: 0,
        terminal: false,
        xtol: 1.0e-12,
        gtol: 1.0e-12,
    };
    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        &t_eval,
        true, // retain_internal_history
        None,
        &no_event_options,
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

    let built = build_event_fn(condition, ctx)?;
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

                let built2 = build_event_fn(condition, ctx)?;
                let refine_direction = built2.direction;
                let mut refine_func = built2.func;

                let t_refine = linspace(t_step_start, t_i, 5);
                let mut event_fn = EventFn::Custom(&mut *refine_func);
                let mut rhs_cb2 = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

                let refine_event_options = EventOptions {
                    direction: refine_direction,
                    terminal: true,
                    xtol: 1.0e-12,
                    gtol: 1.0e-12,
                };
                let refine_result = integrators::dispatch(
                    integrator,
                    &mut rhs_cb2,
                    state_step_start,
                    &t_refine,
                    false,
                    Some(&mut event_fn),
                    &refine_event_options,
                )?;

                if refine_result.event_hit {
                    let t_event = refine_result.event_time.unwrap_or(f64::NAN);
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

/// For Periapsis/Apoapsis on elliptic orbits, analytically predict the time of
/// the Nth occurrence. Returns None for near-circular, hyperbolic, or non-apsidal.
pub(super) fn predict_apsidal_time(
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
