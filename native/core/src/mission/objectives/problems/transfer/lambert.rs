//! Lambert arc solving.

use super::{
    super::targeting::{TransferShootingOperator, shooting_convergence, shooting_line_search},
    lambert_departure_metadata,
};
use crate::{
    dynamics::{
        correctors::newton,
        dynamics::DynamicsModel,
        integrators,
        maneuvers::types::ImpulsiveBurnSpec,
        propagation::EventOptions,
        transfers::{
            LambertRequest, LambertService, LambertSolution, MultiRevBranch, TransferPath,
        },
    },
    math::numerics::math::{join_state, norm3, split_pos_vel, sub3},
    mission::objectives::types::{DynamicsMode, PlanningContext, StepResult},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Lambert arc
// ---------------------------------------------------------------------------

/// Try all feasible Lambert solutions and return the lowest departure-Δv one.
///
/// Enumerates revolutions 0..=max_rev, both ShortWay/LongWay paths, and
/// Left/Right branches (for multi-rev). Selects the solution with minimum
/// `|v1_lambert - v1_current|`.
fn solve_lambert_best(
    r1: [f64; 3],
    r2: [f64; 3],
    tof: f64,
    mu: f64,
    v1_current: [f64; 3],
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<LambertSolution> {
    let max_rev = if max_revolutions == 0 {
        10
    } else {
        max_revolutions
    };
    let paths = [TransferPath::ShortWay, TransferPath::LongWay];

    let mut best: Option<(LambertSolution, f64)> = None;

    for rev in 0..=max_rev {
        let branches: &[MultiRevBranch] = if rev == 0 {
            &[MultiRevBranch::Right]
        } else {
            &[MultiRevBranch::Right, MultiRevBranch::Left]
        };

        let mut found_any_this_rev = false;

        for &path in &paths {
            for &branch in branches {
                let request = LambertRequest {
                    r1,
                    r2,
                    tof_seconds: tof,
                    revolutions: rev,
                    mu,
                    prograde,
                    path,
                    branch,
                };
                if let Ok(sol) = LambertService::solve(request) {
                    found_any_this_rev = true;
                    let dv = norm3(sub3(sol.v1, v1_current));
                    if best.as_ref().is_none_or(|(_, best_dv)| dv < *best_dv) {
                        best = Some((sol, dv));
                    }
                }
            }
        }

        // T_min increases monotonically — if no solution at this rev, stop.
        if rev > 0 && !found_any_this_rev {
            break;
        }
    }

    best.map(|(sol, _)| sol)
        .ok_or_else(|| LeibnizError::validation("no feasible Lambert solution found"))
}

/// Solve a Lambert arc to a target position, optionally matching arrival velocity.
///
/// In two-body mode, uses the Lambert solver directly (exact solution).
/// In n-body mode, uses the Lambert solution as initial guess and refines
/// via single-shooting differential correction to match arrival position
/// under multi-body dynamics.
///
/// When `max_revolutions > 0` (or `0` for auto-detect), enumerates multi-rev
/// solutions and both ShortWay/LongWay paths, selecting the lowest departure Δv.
pub fn solve_lambert_arc(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => solve_lambert_arc_twobody(
            ctx,
            target_position,
            target_velocity,
            tof,
            max_revolutions,
            prograde,
        ),
        DynamicsMode::NBody => solve_lambert_arc_nbody(
            ctx,
            target_position,
            target_velocity,
            tof,
            max_revolutions,
            prograde,
        ),
    }
}

/// Two-body Lambert arc (original implementation).
fn solve_lambert_arc_twobody(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    let solution = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu,
        v1,
        max_revolutions,
        prograde,
    )?;

    let dv1 = sub3(solution.v1, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let v_inf_arr = target_velocity.map(|vt| sub3(solution.v2, vt));

    if let Some(v_target) = target_velocity {
        let dv2 = sub3(v_target, solution.v2);
        burns.push(ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2));
    }

    StepResult::from_impulsive_burns(
        "Lambert arc".to_string(),
        burns,
        join_state(target_position, solution.v2),
        ctx.epoch + tof,
        Some(lambert_departure_metadata(dv1, v_inf_arr)),
    )
}

/// N-body Lambert arc: Lambert initial guess → single-shooting correction.
fn solve_lambert_arc_nbody(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    // Step 1: Two-body Lambert solution as initial guess (best multi-rev).
    let lambert = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu,
        v1,
        max_revolutions,
        prograde,
    )?;

    // Step 2: Build the n-body dynamics model from ephemerides.
    let model = ctx
        .build_nbody_model(ctx.epoch, ctx.epoch + tof)?
        .ok_or_else(|| {
            LeibnizError::validation("n-body Lambert arc requires prepared body access")
        })?;

    // Step 3: Refine with single-shooting differential correction.
    let operator = TransferShootingOperator {
        r0: r1,
        v0_guess: lambert.v1,
        r_target: target_position,
        tof,
        model: &model,
        integrator: ctx.integrator,
    };

    let correction = newton::solve(&operator, shooting_convergence(), shooting_line_search());

    // Use corrected velocity if converged, otherwise fall back to Lambert.
    let (v1_transfer, correction_applied) = match correction {
        Ok(result) if result.residual_norm < 1.0 => {
            ([result.params[0], result.params[1], result.params[2]], true)
        }
        _ => (lambert.v1, false),
    };

    // Step 4: Propagate the corrected arc under n-body to get arrival velocity.
    let v2_arrival = {
        let y0 = join_state(r1, v1_transfer);
        let t_eval = [0.0, tof];
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = integrators::dispatch(
            ctx.integrator,
            &mut rhs,
            &y0,
            &t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        let n = result.times.len();
        let dim = model.dim();
        let Some(last) = n.checked_sub(1) else {
            return Err(LeibnizError::runtime(
                "n-body Lambert propagation returned no integration steps",
            ));
        };
        let idx = last * dim;
        let last_state = result.states_flat.get(idx..idx + 6).ok_or_else(|| {
            LeibnizError::runtime(
                "n-body Lambert propagation state buffer is shorter than the reported step count",
            )
        })?;
        [last_state[3], last_state[4], last_state[5]]
    };

    // Departure burn
    let dv1 = sub3(v1_transfer, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let v_inf_arr = target_velocity.map(|vt| sub3(v2_arrival, vt));

    // Arrival matching burn
    if let Some(v_target) = target_velocity {
        let dv2 = sub3(v_target, v2_arrival);
        burns.push(ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2));
    }

    let tag = if correction_applied {
        "n-body corrected"
    } else {
        "two-body fallback"
    };
    StepResult::from_impulsive_burns(
        format!("Lambert arc [{tag}]"),
        burns,
        join_state(target_position, v2_arrival),
        ctx.epoch + tof,
        Some(lambert_departure_metadata(dv1, v_inf_arr)),
    )
}
