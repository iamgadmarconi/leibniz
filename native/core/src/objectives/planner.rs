/// Recipe step walker: converts decomposed steps into concrete solutions.
///
/// The planner iterates over `RecipeStep`s from a recipe, dispatching each
/// to the appropriate problem solver. State is threaded from one step to
/// the next so that each sub-problem starts from the output of the prior one.
use crate::dynamics::DynamicsModel;
use crate::dynamics::two_body::TwoBody;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::IntegratorConfig;
use crate::maneuvers::EventCondition;
use crate::math::{join_state, position, split_pos_vel};
use crate::objectives::types::{
    DynamicsMode, PlanResult, PlanningContext, SolverStrategy, StepResult,
};
use crate::recipes::types::{CoastUntil, RecipeStep, StepKind};

use super::problems::element::solve_element_targeting;
use super::problems::transfer::{
    solve_bielliptic, solve_circularize, solve_escape, solve_hohmann, solve_lambert_arc,
    solve_match_plane, solve_plane_change, solve_tangential_burn,
};

/// Execute a sequence of recipe steps, threading state between them.
pub fn execute_steps(
    steps: &[RecipeStep],
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    let mut results = Vec::new();
    let mut current_ctx = ctx.clone();

    for step in steps.iter() {
        let result = execute_step(step, &current_ctx, integrator, strategy)?;

        // Thread state: next step starts from this step's final state/epoch
        current_ctx.state = result.final_state;
        current_ctx.epoch = result.final_epoch;

        results.push(result);
    }

    Ok(results)
}

/// Execute a single recipe step.
fn execute_step(
    step: &RecipeStep,
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<StepResult> {
    match &step.kind {
        StepKind::Coast { until } => execute_coast(until, ctx, integrator),

        StepKind::ElementTarget { targets, max_burns } => {
            let model = build_dynamics_model(ctx)?;
            solve_element_targeting(
                model.as_ref(),
                ctx,
                targets,
                *max_burns,
                integrator,
                strategy,
            )
        }

        StepKind::AnalyticalHohmann { target_radius } => solve_hohmann(ctx, *target_radius),

        StepKind::AnalyticalBiElliptic {
            target_radius,
            intermediate_radius,
        } => solve_bielliptic(ctx, *target_radius, *intermediate_radius),

        StepKind::AnalyticalPlaneChange {
            delta_inclination_rad,
        } => solve_plane_change(ctx, *delta_inclination_rad),

        StepKind::MatchPlane { target_h_hat } => solve_match_plane(ctx, *target_h_hat),

        StepKind::TangentialBurn { target_sma } => solve_tangential_burn(ctx, *target_sma),

        StepKind::CircularizeBurn => solve_circularize(ctx),

        StepKind::LambertArc {
            target_position,
            target_velocity,
            tof_bounds,
        } => {
            let target_pos = target_position.ok_or_else(|| {
                LeibnizError::validation("Lambert arc requires a target position")
            })?;
            // Estimate TOF from Hohmann transfer geometry, clamped to bounds
            let r1 = crate::math::norm3(position(&ctx.state));
            let r2 = crate::math::norm3(target_pos);
            let a_t = (r1 + r2) / 2.0;
            let hohmann_tof = std::f64::consts::PI * (a_t.powi(3) / ctx.mu).sqrt();
            let tof = hohmann_tof.clamp(tof_bounds[0], tof_bounds[1]);
            solve_lambert_arc(ctx, target_pos, *target_velocity, tof)
        }

        StepKind::Escape { c3, direction } => solve_escape(ctx, *c3, *direction),

        StepKind::Capture {
            v_inf: _,
            target_elements,
        } => {
            // Capture is essentially element targeting from a hyperbolic state
            let model = build_dynamics_model(ctx)?;
            solve_element_targeting(
                model.as_ref(),
                ctx,
                target_elements,
                2,
                integrator,
                strategy,
            )
        }

        StepKind::MgaTour { .. } => {
            // MGA tour delegation: requires the MGA optimizer infrastructure.
            // For now return a placeholder; full integration with the MGA module
            // will be added when the Python service layer wires up ephemeris.
            Err(LeibnizError::validation(
                "MGA tour objectives require the Python service layer for ephemeris",
            ))
        }

        StepKind::Scan {
            variable: _,
            bounds: _,
            resolution: _,
        } => {
            // Scan steps are informational for the planner. In the current
            // implementation, the Lambert arc step that follows handles the
            // actual optimization. Return a no-op result.
            Ok(StepResult {
                label: step.label.clone(),
                burns: vec![],
                delta_v: 0.0,
                final_state: ctx.state,
                final_epoch: ctx.epoch,
            })
        }
    }
}

/// Propagate (coast) until a condition is met. Returns the state at the
/// condition without adding any burns.
fn execute_coast(
    until: &CoastUntil,
    ctx: &PlanningContext,
    _integrator: IntegratorConfig,
) -> LeibnizResult<StepResult> {
    use crate::transfers::kepler::propagate_kep;

    let (r, v) = split_pos_vel(&ctx.state);

    match until {
        CoastUntil::Duration(dt) => {
            let (r_f, v_f) = propagate_kep(r, v, *dt, ctx.mu);
            Ok(StepResult {
                label: format!("Coast {dt:.1} s"),
                burns: vec![],
                delta_v: 0.0,
                final_state: join_state(r_f, v_f),
                final_epoch: ctx.epoch + dt,
            })
        }
        CoastUntil::Epoch(t) => {
            let dt = t - ctx.epoch;
            if dt < 0.0 {
                return Err(LeibnizError::validation("coast epoch is in the past"));
            }
            let (r_f, v_f) = propagate_kep(r, v, dt, ctx.mu);
            Ok(StepResult {
                label: format!("Coast to epoch {t:.1} s"),
                burns: vec![],
                delta_v: 0.0,
                final_state: join_state(r_f, v_f),
                final_epoch: *t,
            })
        }
        CoastUntil::Event(event, occurrence) => {
            return coast_to_event(r, v, ctx, event, *occurrence);
        }
    }
}

/// Coast to the Nth occurrence of an orbital event via sampling + bisection.
///
/// Supports all EventCondition tiers. Tier 3 events (ClosestApproach, SOI, Eclipse)
/// require body ephemerides in the planning context.
fn coast_to_event(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &PlanningContext,
    event: &EventCondition,
    occurrence: u32,
) -> LeibnizResult<StepResult> {
    use crate::maneuvers::EventCondition;
    use crate::math::{dot3, norm3, sub3};
    use crate::transfers::kepler::{ic2par_ta, propagate_kep};
    use std::f64::consts::PI;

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
    let (ascending, event_fn): (bool, Box<dyn Fn(f64) -> f64>) = match event {
        // Tier 1
        EventCondition::Periapsis => (
            true, // rdot: negative → positive
            Box::new(move |dt| {
                let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                dot3(rr, vv)
            }),
        ),
        EventCondition::Apoapsis => (
            false, // rdot: positive → negative
            Box::new(move |dt| {
                let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                dot3(rr, vv)
            }),
        ),
        EventCondition::AscendingNode => (
            true, // z: negative → positive
            Box::new(move |dt| {
                let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                rr[2]
            }),
        ),
        EventCondition::DescendingNode => (
            false, // z: positive → negative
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
        EventCondition::ClosestApproach { body_index } => {
            let idx = *body_index;
            let tables = ctx.body_ephemerides.clone();
            let epoch = ctx.epoch;
            (
                true, // d/dt(distance): negative → positive
                Box::new(move |dt| {
                    let (rr, vv) = propagate_kep(r, v, dt, ctx.mu);
                    if let Some(ref tabs) = tables {
                        if let Some(tab) = tabs.get(idx) {
                            let bp = tab.position_at(epoch + dt);
                            let dr = sub3(rr, bp);
                            let bv = tab.velocity_at(epoch + dt);
                            let dv = sub3(vv, bv);
                            dot3(dr, dv) // radial rate to body
                        } else {
                            0.0
                        }
                    } else {
                        0.0
                    }
                }),
            )
        }
        EventCondition::SoiEntry {
            body_index,
            soi_radius_km,
        } => {
            let idx = *body_index;
            let soi_r = *soi_radius_km;
            let tables = ctx.body_ephemerides.clone();
            let epoch = ctx.epoch;
            (
                false, // distance drops below SOI
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    if let Some(ref tabs) = tables {
                        if let Some(tab) = tabs.get(idx) {
                            let bp = tab.position_at(epoch + dt);
                            norm3(sub3(rr, bp)) - soi_r
                        } else {
                            0.0
                        }
                    } else {
                        0.0
                    }
                }),
            )
        }
        EventCondition::SoiExit {
            body_index,
            soi_radius_km,
        } => {
            let idx = *body_index;
            let soi_r = *soi_radius_km;
            let tables = ctx.body_ephemerides.clone();
            let epoch = ctx.epoch;
            (
                true, // distance rises above SOI
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    if let Some(ref tabs) = tables {
                        if let Some(tab) = tabs.get(idx) {
                            let bp = tab.position_at(epoch + dt);
                            norm3(sub3(rr, bp)) - soi_r
                        } else {
                            0.0
                        }
                    } else {
                        0.0
                    }
                }),
            )
        }
        EventCondition::EclipseEntry {
            occulting_body_index,
            sun_index,
        } => {
            let occ_idx = *occulting_body_index;
            let s_idx = *sun_index;
            let tables = ctx.body_ephemerides.clone();
            let epoch = ctx.epoch;
            (
                false, // shadow factor drops
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    if let Some(ref tabs) = tables {
                        let occ_pos = tabs
                            .get(occ_idx)
                            .map(|t| t.position_at(epoch + dt))
                            .unwrap_or([0.0; 3]);
                        let sun_pos = tabs
                            .get(s_idx)
                            .map(|t| t.position_at(epoch + dt))
                            .unwrap_or([0.0; 3]);
                        let occ_r = tabs.get(occ_idx).map(|t| t.radius_km).unwrap_or(0.0);
                        simple_shadow_factor(rr, sun_pos, occ_pos, occ_r) - 0.5
                    } else {
                        0.0
                    }
                }),
            )
        }
        EventCondition::EclipseExit {
            occulting_body_index,
            sun_index,
        } => {
            let occ_idx = *occulting_body_index;
            let s_idx = *sun_index;
            let tables = ctx.body_ephemerides.clone();
            let epoch = ctx.epoch;
            (
                true, // shadow factor rises
                Box::new(move |dt| {
                    let (rr, _) = propagate_kep(r, v, dt, ctx.mu);
                    if let Some(ref tabs) = tables {
                        let occ_pos = tabs
                            .get(occ_idx)
                            .map(|t| t.position_at(epoch + dt))
                            .unwrap_or([0.0; 3]);
                        let sun_pos = tabs
                            .get(s_idx)
                            .map(|t| t.position_at(epoch + dt))
                            .unwrap_or([0.0; 3]);
                        let occ_r = tabs.get(occ_idx).map(|t| t.radius_km).unwrap_or(0.0);
                        simple_shadow_factor(rr, sun_pos, occ_pos, occ_r) - 0.5
                    } else {
                        0.0
                    }
                }),
            )
        }
    };

    // Scan for crossings, collecting up to `occurrence` of them
    let target_occ = occurrence.max(1) as usize;
    let mut found_count = 0usize;
    let mut found_dt = None;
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
                // Bisect to refine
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
                found_dt = Some((lo + hi) / 2.0);
                break;
            }
        }
        prev = curr;
    }

    let dt = found_dt.unwrap_or(0.0);

    let (r_f, v_f) = if dt.abs() < 1.0e-10 {
        (r, v)
    } else {
        propagate_kep(r, v, dt, ctx.mu)
    };

    Ok(StepResult {
        label: format!("Coast to {event:?}"),
        burns: vec![],
        delta_v: 0.0,
        final_state: join_state(r_f, v_f),
        final_epoch: ctx.epoch + dt,
    })
}

/// Simple conical shadow factor: 1.0 = full sun, 0.0 = full shadow.
fn simple_shadow_factor(sc: [f64; 3], sun: [f64; 3], occ: [f64; 3], occ_radius: f64) -> f64 {
    use crate::math::{dot3, norm3, sub3};
    let sc_occ = sub3(sc, occ);
    let sun_occ = sub3(sun, occ);
    let d = norm3(sc_occ);
    let sun_d = norm3(sun_occ);
    if d < 1.0e-10 || sun_d < 1.0e-10 {
        return 1.0;
    }
    // Angle between sc-occ and sun-occ
    let cos_angle = dot3(sc_occ, sun_occ) / (d * sun_d);
    // If spacecraft is on the sun-side of the body, fully lit
    if cos_angle > 0.0 {
        return 1.0;
    }
    // Angular radius of the occulting body as seen from the spacecraft
    let angular_r = (occ_radius / d).asin();
    // Angular separation from the anti-sun direction
    let separation = std::f64::consts::PI - cos_angle.acos();
    if separation > angular_r {
        1.0 // outside shadow cone
    } else {
        0.0 // inside shadow cone
    }
}

/// Build a dynamics model from the planning context.
fn build_dynamics_model(ctx: &PlanningContext) -> LeibnizResult<Box<dyn DynamicsModel>> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { mu } => Ok(Box::new(TwoBody::new(mu))),
        DynamicsMode::Cr3bp { mu_star: _ } => {
            // Use TwoBody as a fallback for optimization problems.
            // CR3BP propagation will be used when the full service layer is involved.
            Ok(Box::new(TwoBody::new(ctx.mu)))
        }
        DynamicsMode::NBody => {
            // N-body requires the Python service layer to set up the full model.
            // Use two-body as the optimization model (the Python layer will
            // re-propagate in n-body once burns are determined).
            Ok(Box::new(TwoBody::new(ctx.mu)))
        }
    }
}

/// Merge step results into a final PlanResult.
pub fn merge_steps(steps: Vec<StepResult>, recipe_name: &str) -> PlanResult {
    let mut all_burns = Vec::new();
    let mut total_dv = 0.0;

    for step in &steps {
        all_burns.extend(step.burns.clone());
        total_dv += step.delta_v;
    }

    let converged = !all_burns.is_empty() || steps.iter().all(|s| s.delta_v == 0.0);

    PlanResult {
        burns: all_burns,
        total_delta_v: total_dv,
        converged,
        recipe_used: recipe_name.to_string(),
        steps_completed: steps,
        diagnostics: None,
    }
}
