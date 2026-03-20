/// Transfer-scan helpers shared across body-relative recipes.
///
/// Provides `body_elements` (resolve a body's orbital elements at a reference
/// epoch) and `scan_body_transfer` (porkchop-grid search for the optimal
/// departure / arrival combination to a target body).
use crate::errors::{LeibnizError, LeibnizResult};
use crate::math::{norm3, orbital_period, position};
use crate::objectives::types::{EpochRef, PlanningContext, TimeWindow};
use crate::transfers::kepler::ic2par_ta;
use crate::transfers::lambert::porkchop::{
    LambertPorkchopRequest, build_departure_grid, find_best_cell, solve_porkchop,
};
use crate::transfers::{MultiRevBranch, TransferPath};

// ---------------------------------------------------------------------------
// Helper: resolve body elements at a given epoch reference
// ---------------------------------------------------------------------------

pub(super) fn body_elements(
    ctx: &PlanningContext,
    body: &str,
    epoch_ref: &EpochRef,
) -> LeibnizResult<[f64; 6]> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;

    let et = match epoch_ref {
        EpochRef::Fixed(t) => *t,
        EpochRef::AtManeuver => ctx.epoch,
    };

    let state = table.state_at(et);
    let (r, v) = crate::math::split_pos_vel(&state);

    // Use the Sun's mu for heliocentric body elements (the body orbits the Sun).
    // For now we use ctx.mu which should be set to the parent body's mu.
    let el = ic2par_ta(r, v, ctx.mu);

    Ok(el)
}

// ---------------------------------------------------------------------------
// Shared: porkchop scan for body transfers
// ---------------------------------------------------------------------------

/// Result of a porkchop scan for a body transfer.
pub(super) struct BodyTransferScan {
    /// Time offset from epoch to optimal departure (seconds).
    pub dep_offset: f64,
    /// Optimal time of flight (seconds).
    pub tof: f64,
    /// Target body position at arrival.
    pub target_position: [f64; 3],
    /// Target body velocity at arrival.
    pub target_velocity: [f64; 3],
    /// Best departure C3 from the scan.
    pub best_c3: Option<f64>,
}

/// Scan departure x arrival combinations via a porkchop grid to find the
/// optimal transfer to a body.
///
/// When `include_arrival_dv` is true the metric is sqrt(C3) + v_inf_arrival
/// (suitable for rendezvous / orbit insertion where arrival cost matters).
/// When false, the metric is just C3 (suitable for flyby where only the
/// departure burn matters).
pub(super) fn scan_body_transfer(
    ctx: &PlanningContext,
    body: &str,
    window: &TimeWindow,
    include_arrival_dv: bool,
) -> LeibnizResult<BodyTransferScan> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;

    let (r, v) = crate::math::split_pos_vel(&ctx.state);

    // Hohmann TOF estimate for arrival grid sizing
    let r1 = norm3(r);
    let body_now = table.state_at(ctx.epoch);
    let r2 = norm3(position(&body_now));
    let a_t = (r1 + r2) / 2.0;
    let hohmann_tof = std::f64::consts::PI * (a_t.powi(3) / ctx.mu).sqrt();

    // Departure grid span: ~5% of body's orbital period, clamped to
    // [one spacecraft orbit, remaining window].
    let sc_period = {
        let el = ic2par_ta(r, v, ctx.mu);
        orbital_period(el[0].abs(), ctx.mu)
    };
    let body_period = {
        let body_el = body_elements(ctx, body, &EpochRef::AtManeuver)?;
        orbital_period(body_el[0].abs(), ctx.mu)
    };
    let dep_span = (body_period * 0.05)
        .max(sc_period)
        .min(window.latest - ctx.epoch);

    // Build departure grid (pure geometry -- lives in transfers/)
    let (departure_states, departures) =
        build_departure_grid(r, v, ctx.mu, ctx.epoch, dep_span, 61);

    // Build arrival grid from body ephemeris (requires PlanningContext)
    let n_arr = 61;
    let mut arr_start = (ctx.epoch + hohmann_tof * 0.5)
        .max(window.earliest)
        .max(ctx.epoch + 1.0);
    let mut arr_end = (ctx.epoch + hohmann_tof * 2.0).min(window.latest);

    // If the Hohmann-based range doesn't overlap the user's window (e.g. the
    // transfer-time estimate is much shorter than the window offset), fall back
    // to spanning the user's window directly.
    if arr_end <= arr_start {
        arr_start = window.earliest.max(ctx.epoch + 1.0);
        arr_end = window.latest;
    }
    let arr_dt = (arr_end - arr_start) / (n_arr - 1).max(1) as f64;

    let mut arrival_states = Vec::with_capacity(n_arr);
    let mut arrivals = Vec::with_capacity(n_arr);
    for i in 0..n_arr {
        let t = arr_start + arr_dt * i as f64;
        let state = table.state_at(t);
        if state.iter().all(|x| x.is_finite()) {
            arrival_states.push(state);
            arrivals.push(t);
        }
    }

    if arrival_states.is_empty() {
        return Err(LeibnizError::validation(
            "no finite body states in the arrival window — ephemeris may not cover this range",
        ));
    }

    // Solve the Lambert porkchop grid
    let porkchop = solve_porkchop(LambertPorkchopRequest {
        departure_states,
        arrival_states: arrival_states.clone(),
        departures: departures.clone(),
        arrivals: arrivals.clone(),
        mu: ctx.mu,
        revolutions: 0,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })?;

    // Select optimal cell (pure geometry -- lives in transfers/)
    let best = find_best_cell(&porkchop, include_arrival_dv);

    let best_tof = arrivals[best.arr_idx] - departures[best.dep_idx];
    let best_dep_t = departures[best.dep_idx] - ctx.epoch;
    let arr_state = arrival_states[best.arr_idx];

    let target_pos = position(&arr_state);
    let target_vel = crate::math::velocity(&arr_state);

    Ok(BodyTransferScan {
        dep_offset: best_dep_t,
        tof: best_tof,
        target_position: target_pos,
        target_velocity: target_vel,
        best_c3: porkchop.best_c3_departure,
    })
}
