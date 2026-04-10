use std::f64::consts::PI;

/// Coast-to-event logic extracted from the planner.
///
/// Provides `coast_to_event` which propagates a spacecraft until the Nth
/// occurrence of an orbital event, using sampling + bisection root-finding.
use crate::errors::LeibnizResult;
use crate::{
    maneuvers::EventCondition,
    numerics::math::{dot3, join_state, norm3, sub3},
    objectives::types::{PlanningContext, StepResult},
    transfers::kepler::{ic2par_ta, propagate_kep},
};

/// Coast to the Nth occurrence of an orbital event via sampling + bisection.
///
/// Supports all EventCondition tiers. Tier 3 events (ClosestApproach, SOI, Eclipse)
/// require prepared time-varying body access on the planning context.
pub(super) fn coast_to_event(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &PlanningContext,
    event: &EventCondition,
    occurrence: u32,
) -> LeibnizResult<StepResult> {
    let el = ic2par_ta(r, v, ctx.mu);
    let period = if el[0].is_finite() && el[0] > 0.0 {
        2.0 * PI * (el[0].powi(3) / ctx.mu).sqrt()
    } else {
        // Hyperbolic or invalid — use a large search window
        86400.0
    };

    // Search window scales with occurrence count
    let max_dt = period * (occurrence as f64 + 1.0);
    let n_samples = 2000;
    let dt_step = max_dt / n_samples as f64;

    // Build event function g(t) and crossing direction
    let (ascending, event_fn) = build_coast_event_fn(r, v, ctx, event)?;

    // Scan for the target crossing
    let target_occ = occurrence.max(1) as usize;
    let found_dt = scan_for_crossing(&*event_fn, ascending, n_samples, dt_step, target_occ);

    let dt = found_dt.unwrap_or(0.0);

    let (r_f, v_f) = if dt.abs() < 1.0e-10 {
        (r, v)
    } else {
        propagate_kep(r, v, dt, ctx.mu)
    };

    Ok(StepResult {
        label: format!("Coast to {event:?}"),
        plan: crate::maneuvers::types::ManeuverPlan::default(),
        delta_v: 0.0,
        final_state: join_state(r_f, v_f),
        final_epoch: ctx.epoch + dt,
        metadata: None,
    })
}

/// Build the event function g(t) and crossing direction for a given event condition.
///
/// Returns `(ascending, event_fn)` where `ascending` indicates whether the
/// zero-crossing goes from negative to positive (true) or positive to negative (false).
fn build_coast_event_fn<'a>(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &'a PlanningContext,
    event: &'a EventCondition,
) -> LeibnizResult<(bool, Box<dyn Fn(f64) -> f64 + 'a>)> {
    Ok(match event {
        // Tier 1
        EventCondition::Periapsis => (
            true, // rdot: negative -> positive
            Box::new(move |dt| {
                let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                dot3(rr, vv)
            }),
        ),
        EventCondition::Apoapsis => (
            false, // rdot: positive -> negative
            Box::new(move |dt| {
                let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                dot3(rr, vv)
            }),
        ),
        EventCondition::AscendingNode => (
            true, // z: negative -> positive
            Box::new(move |dt| {
                let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                rr[2]
            }),
        ),
        EventCondition::DescendingNode => (
            false, // z: positive -> negative
            Box::new(move |dt| {
                let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                rr[2]
            }),
        ),

        // Tier 2
        EventCondition::TrueAnomaly { angle_deg } => {
            let target_rad = angle_deg.to_radians();
            (
                true,
                Box::new(move |dt| {
                    let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                    let el_t = ic2par_ta(rr, vv, ctx.mu);
                    let diff = el_t[5] - target_rad;
                    (diff + PI).rem_euclid(2.0 * PI) - PI
                }),
            )
        }
        EventCondition::Radius {
            radius_km,
            direction,
        } => {
            let target_r = *radius_km;
            let asc = matches!(
                direction,
                crate::maneuvers::CrossingDirection::Ascending
                    | crate::maneuvers::CrossingDirection::Either
            );
            (
                asc,
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    norm3(rr) - target_r
                }),
            )
        }

        // Tier 3 — body-relative events
        EventCondition::ClosestApproach { body } => {
            let epoch = ctx.epoch;
            if ctx.body_state_by_ref(body, epoch).is_none() {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "{event:?} requires prepared body state access"
                )));
            }
            (
                true, // d/dt(distance): negative -> positive
                Box::new(move |dt| {
                    let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                    let body_state = ctx
                        .body_state_by_ref(body, epoch + dt)
                        .expect("validated planning context must keep body state access");
                    let dr = sub3(rr, [body_state[0], body_state[1], body_state[2]]);
                    let dv = sub3(vv, [body_state[3], body_state[4], body_state[5]]);
                    dot3(dr, dv)
                }),
            )
        }
        EventCondition::SoiEntry { body } => {
            let epoch = ctx.epoch;
            if ctx.body_state_by_ref(body, epoch).is_none()
                || ctx.body_soi_radius_by_ref(body).is_none()
            {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "{event:?} requires prepared body state and SOI metadata"
                )));
            }
            (
                false, // distance drops below SOI
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    let body_state = ctx
                        .body_state_by_ref(body, epoch + dt)
                        .expect("validated planning context must keep body state access");
                    let soi_radius_km = ctx
                        .body_soi_radius_by_ref(body)
                        .expect("validated planning context must keep SOI metadata");
                    norm3(sub3(rr, [body_state[0], body_state[1], body_state[2]])) - soi_radius_km
                }),
            )
        }
        EventCondition::SoiExit { body } => {
            let epoch = ctx.epoch;
            if ctx.body_state_by_ref(body, epoch).is_none()
                || ctx.body_soi_radius_by_ref(body).is_none()
            {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "{event:?} requires prepared body state and SOI metadata"
                )));
            }
            (
                true, // distance rises above SOI
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    let body_state = ctx
                        .body_state_by_ref(body, epoch + dt)
                        .expect("validated planning context must keep body state access");
                    let soi_radius_km = ctx
                        .body_soi_radius_by_ref(body)
                        .expect("validated planning context must keep SOI metadata");
                    norm3(sub3(rr, [body_state[0], body_state[1], body_state[2]])) - soi_radius_km
                }),
            )
        }
        EventCondition::EclipseEntry {
            occulting_body,
            sun,
        } => {
            let epoch = ctx.epoch;
            if ctx.body_state_by_ref(occulting_body, epoch).is_none()
                || ctx.body_state_by_ref(sun, epoch).is_none()
                || ctx.body_radius_by_ref(occulting_body).is_none()
            {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "{event:?} requires prepared occulting-body and sun metadata"
                )));
            }
            (
                false, // shadow factor drops
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    let occ_state = ctx
                        .body_state_by_ref(occulting_body, epoch + dt)
                        .expect("validated planning context must keep occulting-body state access");
                    let sun_state = ctx
                        .body_state_by_ref(sun, epoch + dt)
                        .expect("validated planning context must keep sun state access");
                    let occ_r = ctx.body_radius_by_ref(occulting_body).expect(
                        "validated planning context must keep occulting-body radius metadata",
                    );
                    let occ_pos = [occ_state[0], occ_state[1], occ_state[2]];
                    let sun_pos = [sun_state[0], sun_state[1], sun_state[2]];
                    simple_shadow_factor(rr, sun_pos, occ_pos, occ_r) - 0.5
                }),
            )
        }
        EventCondition::EclipseExit {
            occulting_body,
            sun,
        } => {
            let epoch = ctx.epoch;
            if ctx.body_state_by_ref(occulting_body, epoch).is_none()
                || ctx.body_state_by_ref(sun, epoch).is_none()
                || ctx.body_radius_by_ref(occulting_body).is_none()
            {
                return Err(crate::errors::LeibnizError::validation(format!(
                    "{event:?} requires prepared occulting-body and sun metadata"
                )));
            }
            (
                true, // shadow factor rises
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    let occ_state = ctx
                        .body_state_by_ref(occulting_body, epoch + dt)
                        .expect("validated planning context must keep occulting-body state access");
                    let sun_state = ctx
                        .body_state_by_ref(sun, epoch + dt)
                        .expect("validated planning context must keep sun state access");
                    let occ_r = ctx.body_radius_by_ref(occulting_body).expect(
                        "validated planning context must keep occulting-body radius metadata",
                    );
                    let occ_pos = [occ_state[0], occ_state[1], occ_state[2]];
                    let sun_pos = [sun_state[0], sun_state[1], sun_state[2]];
                    simple_shadow_factor(rr, sun_pos, occ_pos, occ_r) - 0.5
                }),
            )
        }
    })
}

/// Scan uniformly-spaced samples for zero-crossings and bisect to refine.
///
/// Returns `Some(dt)` for the time at which the `target_occ`-th crossing
/// of the desired direction occurs, or `None` if not found within the window.
fn scan_for_crossing(
    event_fn: &dyn Fn(f64) -> f64,
    ascending: bool,
    n_samples: usize,
    dt_step: f64,
    target_occ: usize,
) -> Option<f64> {
    let mut found_count = 0usize;
    let mut prev = event_fn(dt_step * 0.5);

    for i in 1..n_samples {
        let t = dt_step * (i as f64 + 0.5);
        let curr = event_fn(t);
        let crossing = if ascending {
            prev < 0.0 && curr >= 0.0
        } else {
            prev > 0.0 && curr <= 0.0
        };
        if crossing {
            found_count += 1;
            if found_count >= target_occ {
                let mut lo = t - dt_step;
                let mut hi = t;
                for _ in 0..50 {
                    let mid = (lo + hi) / 2.0;
                    let val = event_fn(mid);
                    if (ascending && val < 0.0) || (!ascending && val > 0.0) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                return Some((lo + hi) / 2.0);
            }
        }
        prev = curr;
    }

    None
}

/// Simple conical shadow factor: 1.0 = full sun, 0.0 = full shadow.
fn simple_shadow_factor(sc: [f64; 3], sun: [f64; 3], occ: [f64; 3], occ_radius: f64) -> f64 {
    let sc_occ = sub3(sc, occ);
    let sun_occ = sub3(sun, occ);
    let d = norm3(sc_occ);
    let sun_d = norm3(sun_occ);
    if d < 1.0e-10 || sun_d < 1.0e-10 {
        return 1.0;
    }
    let cos_angle = dot3(sc_occ, sun_occ) / (d * sun_d);
    if cos_angle > 0.0 {
        return 1.0;
    }
    let angular_r = (occ_radius / d).asin();
    let separation = PI - cos_angle.acos();
    if separation > angular_r { 1.0 } else { 0.0 }
}
