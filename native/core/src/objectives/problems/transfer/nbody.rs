//! N-body model factory and coast helpers.

use std::sync::Arc;

use crate::{
    dynamics::{DynamicsModel, n_body::NBody},
    errors::{LeibnizError, LeibnizResult},
    integrators::{self, IntegratorConfig},
    numerics::math::{dot3, join_state},
    objectives::types::{DynamicsMode, PlanningContext},
    propagation::EventOptions,
    transfers::{
        kepler::{ic2par_ta, propagate_kep, signed_time_to_periapsis},
        mga::BodyEphemerisTable,
    },
};

// ---------------------------------------------------------------------------
// Factory: NBody model from body ephemeris tables
// ---------------------------------------------------------------------------

/// Maximum number of samples on the re-sampled common time grid.
const MAX_COMMON_SAMPLES: usize = 50_000;

/// Construct an `NBody` dynamics model from body ephemeris tables.
///
/// Re-samples all body positions onto a common time grid via linear
/// interpolation (`BodyEphemerisTable::position_at`), then constructs
/// the `NBody` model in the flat layout it expects.
///
/// The common grid covers `[t_start, t_end]` clamped to the intersection
/// of all table time ranges.
pub(crate) fn build_nbody_from_ephemerides(
    ephemerides: &[BodyEphemerisTable],
    t_start: f64,
    t_end: f64,
    central_mu: f64,
) -> LeibnizResult<NBody> {
    if ephemerides.is_empty() {
        return Err(LeibnizError::validation(
            "at least one body ephemeris table required for n-body model",
        ));
    }

    // Clamp to the intersection of all table time ranges.
    let grid_start = ephemerides
        .iter()
        .filter_map(|t| t.times.first().copied())
        .fold(t_start, f64::max);
    let grid_end = ephemerides
        .iter()
        .filter_map(|t| t.times.last().copied())
        .fold(t_end, f64::min);

    if grid_end <= grid_start {
        return Err(LeibnizError::validation(
            "body ephemeris tables do not overlap in time",
        ));
    }

    // Determine step size: use smallest table step, capped at 1 hour.
    let smallest_step = ephemerides
        .iter()
        .filter(|t| t.times.len() >= 2)
        .flat_map(|t| t.times.windows(2).map(|w| w[1] - w[0]))
        .fold(3600.0_f64, f64::min);
    let step = smallest_step.max(1.0); // floor at 1 second

    let n_samples = ((grid_end - grid_start) / step).ceil() as usize + 1;
    let n_samples = n_samples.min(MAX_COMMON_SAMPLES);
    let actual_step = (grid_end - grid_start) / (n_samples - 1).max(1) as f64;

    // Build the common time grid.
    let times: Vec<f64> = (0..n_samples)
        .map(|i| grid_start + i as f64 * actual_step)
        .collect();

    // Build the flat positions array: [body0_pos0, body0_pos1, ..., body1_pos0, ...]
    let n_bodies = ephemerides.len();
    let mut positions = Vec::with_capacity(n_bodies * n_samples * 3);
    for table in ephemerides {
        for &t in &times {
            let p = table.position_at(t);
            positions.push(p[0]);
            positions.push(p[1]);
            positions.push(p[2]);
        }
    }

    let mus: Vec<f64> = ephemerides.iter().map(|t| t.mu).collect();

    NBody::new(central_mu, &mus, Arc::from(positions), Arc::from(times))
}

// ---------------------------------------------------------------------------
// N-body periapsis finder via event detection
// ---------------------------------------------------------------------------

/// Propagate to periapsis under arbitrary dynamics via event detection.
///
/// Detects the next ascending zero-crossing of `r · v` (negative → positive,
/// i.e. inbound-to-outbound transition at periapsis). **Requires an inbound
/// state** (`r · v ≤ 0`); outbound states are rejected immediately — callers
/// should fall back to Kepler propagation (which supports negative coast times).
pub(super) fn propagate_to_periapsis_nbody(
    r: [f64; 3],
    v: [f64; 3],
    model: &dyn DynamicsModel,
    integrator: IntegratorConfig,
    max_dt: f64,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    // Reject outbound states: for hyperbolic orbits r·v > 0 means periapsis
    // is behind us and no future ascending crossing exists. For elliptic
    // outbound states the Kepler fallback is more efficient (signed coast).
    let rdot_initial = dot3(r, v);
    if rdot_initial > 0.0 {
        return Err(LeibnizError::validation(
            "outbound state (r·v > 0): n-body periapsis finder requires inbound trajectory",
        ));
    }

    let y0 = join_state(r, v);
    let t_eval = [0.0, max_dt];

    // Event: r · v = 0, ascending (r·v crosses from negative to positive = periapsis).
    let mut rdot =
        |_t: f64, y: &[f64]| -> LeibnizResult<f64> { Ok(y[0] * y[3] + y[1] * y[4] + y[2] * y[5]) };
    let mut event_fn = integrators::EventFn::Custom(&mut rdot);

    let event_options = EventOptions {
        direction: 1, // ascending: r·v goes negative → positive at periapsis
        terminal: true,
        xtol: 1.0e-10,
        gtol: 1.0e-12,
    };

    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

    let result = integrators::dispatch(
        integrator,
        &mut rhs,
        &y0,
        &t_eval,
        false,
        Some(&mut event_fn),
        &event_options,
    )?;

    if result.event_hit {
        let t_peri = result.event_time.unwrap_or(0.0);
        if let Some(ref state) = result.event_state {
            let r_peri = [state[0], state[1], state[2]];
            let v_peri = [state[3], state[4], state[5]];
            return Ok((r_peri, v_peri, t_peri));
        }
    }

    Err(LeibnizError::validation(format!(
        "no periapsis found within {max_dt:.0} s search window"
    )))
}

// ---------------------------------------------------------------------------
// Helpers: dynamics-aware coast propagation
// ---------------------------------------------------------------------------

/// Propagate a coast arc using the appropriate dynamics for the context.
///
/// Two-body/CR3BP mode: analytical Kepler propagation (exact, fast).
/// N-body mode: numerical integration via the context's integrator config.
/// Falls back to Kepler if n-body construction or integration fails.
pub(super) fn propagate_coast(
    r: [f64; 3],
    v: [f64; 3],
    dt: f64,
    ctx: &PlanningContext,
    epoch: f64,
) -> ([f64; 3], [f64; 3]) {
    match ctx.dynamics_mode {
        DynamicsMode::NBody => {
            let Some(ephem) = ctx.body_ephemerides.as_deref() else {
                return propagate_kep(r, v, dt, ctx.mu);
            };
            let Ok(model) = build_nbody_from_ephemerides(ephem, epoch, epoch + dt, ctx.mu) else {
                return propagate_kep(r, v, dt, ctx.mu);
            };

            let y0 = join_state(r, v);
            let t_eval = [0.0, dt];
            let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

            let Ok(result) = integrators::dispatch(
                ctx.integrator,
                &mut rhs,
                &y0,
                &t_eval,
                false,
                None,
                &EventOptions::default(),
            ) else {
                return propagate_kep(r, v, dt, ctx.mu);
            };

            let n = result.times.len();
            let idx = (n - 1) * 6;
            (
                [
                    result.states_flat[idx],
                    result.states_flat[idx + 1],
                    result.states_flat[idx + 2],
                ],
                [
                    result.states_flat[idx + 3],
                    result.states_flat[idx + 4],
                    result.states_flat[idx + 5],
                ],
            )
        }
        _ => propagate_kep(r, v, dt, ctx.mu),
    }
}

// ---------------------------------------------------------------------------
// Helpers: n-body periapsis coast with fallback
// ---------------------------------------------------------------------------

/// Coast to periapsis using the best available dynamics.
///
/// In n-body mode, attempts event-based periapsis detection; falls back to
/// Kepler if ephemerides are unavailable or integration fails.
pub(super) fn coast_to_periapsis(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &PlanningContext,
) -> ([f64; 3], [f64; 3], f64) {
    let el = ic2par_ta(r, v, ctx.mu);
    let dt_kepler = signed_time_to_periapsis(&el, ctx.mu);

    match ctx.dynamics_mode {
        DynamicsMode::NBody => {
            let max_dt = dt_kepler.abs() * 1.5 + 3600.0;
            let Some(ephem) = ctx.body_ephemerides.as_deref() else {
                let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                return (rp, vp, dt_kepler);
            };
            let Ok(model) =
                build_nbody_from_ephemerides(ephem, ctx.epoch, ctx.epoch + max_dt, ctx.mu)
            else {
                let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                return (rp, vp, dt_kepler);
            };
            propagate_to_periapsis_nbody(r, v, &model, ctx.integrator, max_dt).unwrap_or_else(
                |_| {
                    let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                    (rp, vp, dt_kepler)
                },
            )
        }
        _ => {
            let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
            (rp, vp, dt_kepler)
        }
    }
}
