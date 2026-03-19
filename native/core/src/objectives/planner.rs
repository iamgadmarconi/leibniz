/// Recipe step walker: converts decomposed steps into concrete solutions.
///
/// The planner iterates over `RecipeStep`s from a recipe, dispatching each
/// to the appropriate problem solver. State is threaded from one step to
/// the next so that each sub-problem starts from the output of the prior one.
use crate::dynamics::DynamicsModel;
use crate::dynamics::two_body::TwoBody;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::IntegratorConfig;
use crate::math::{join_state, position, split_pos_vel};
use crate::objectives::types::{
    DynamicsMode, PlanResult, PlanningContext, SolverStrategy, StepResult,
};
use crate::recipes::types::{CoastUntil, RecipeStep, StepKind};

use super::coast::coast_to_event;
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

    for (i, step) in steps.iter().enumerate() {
        eprintln!(
            "[PLANNER] step[{i}] '{}'  kind={:?}",
            step.label,
            std::mem::discriminant(&step.kind)
        );
        eprintln!("[PLANNER]   input  state={:?}", current_ctx.state);
        eprintln!(
            "[PLANNER]   input  epoch={:.3}  |r|={:.3}  |v|={:.6}  mu={:.4}",
            current_ctx.epoch,
            crate::math::norm3(position(&current_ctx.state)),
            crate::math::norm3(crate::math::velocity(&current_ctx.state)),
            current_ctx.mu
        );

        let result = execute_step(step, &current_ctx, integrator, strategy)?;

        eprintln!("[PLANNER]   output state={:?}", result.final_state);
        eprintln!(
            "[PLANNER]   output epoch={:.3}  |r|={:.3}  |v|={:.6}  dv={:.6}  burns={}",
            result.final_epoch,
            crate::math::norm3(position(&result.final_state)),
            crate::math::norm3(crate::math::velocity(&result.final_state)),
            result.delta_v,
            result.burns.len()
        );
        for (bi, b) in result.burns.iter().enumerate() {
            eprintln!(
                "[PLANNER]   burn[{bi}]: epoch={:.3} dv={:?} |dv|={:.6}",
                b.epoch().unwrap_or(0.0),
                b.delta_v,
                b.magnitude()
            );
        }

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
