//! Lambert arc solving.

use super::{
    super::targeting::{TransferShootingOperator, shooting_convergence, shooting_line_search},
    lambert_departure_metadata,
    nbody::{final_translational_state, require_nbody_model},
    solve_corrected_velocity,
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        integrators,
        maneuvers::types::ImpulsiveBurnSpec,
        propagation::EventOptions,
        transfers::{
            LambertRequest, LambertService, LambertSolution, MultiRevBranch, TransferPath,
            TransferWorkBudget,
        },
    },
    math::numerics::math::{join_state, norm3, split_pos_vel, sub3},
    mission::objectives::types::{
        BPlaneInfo, DynamicsMode, EncounterGeometry, EncounterTarget, PreparedPlanningContext,
        SelectedEncounter, StepResult, TransferMetadata,
    },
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
    let budget = TransferWorkBudget::default();
    budget.validate_revolutions(max_rev)?;
    let revolution_choices = max_rev.checked_add(1).ok_or_else(|| {
        LeibnizError::validation("Lambert search revolution-count arithmetic overflow")
    })?;
    budget.checked_solver_evaluations(
        "Lambert family search",
        &[
            ("revolution choices", revolution_choices),
            ("transfer paths", 2),
            ("multi-revolution branches", 2),
        ],
    )?;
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
                    let dv = norm3(sub3(sol.v1(), v1_current));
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

/// Solve a Lambert arc to the selected encounter handoff, including the
/// arrival-matching impulse.
///
/// In two-body mode, uses the Lambert solver directly (exact solution).
/// In n-body mode, uses the Lambert solution as initial guess and refines
/// via single-shooting differential correction to match arrival position
/// under multi-body dynamics.
///
/// When `max_revolutions > 0` (or `0` for auto-detect), enumerates multi-rev
/// solutions and both ShortWay/LongWay paths, selecting the lowest departure Δv.
pub fn solve_lambert_arc(
    ctx: &PreparedPlanningContext,
    selected_encounter: &SelectedEncounter,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode() {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => {
            solve_lambert_arc_twobody(ctx, selected_encounter, max_revolutions, prograde)
        }
        DynamicsMode::NBody => {
            solve_lambert_arc_nbody(ctx, selected_encounter, max_revolutions, prograde)
        }
    }
}

/// Two-body Lambert arc (original implementation).
fn solve_lambert_arc_twobody(
    ctx: &PreparedPlanningContext,
    selected_encounter: &SelectedEncounter,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);
    let encounter = selected_encounter.target();
    let (target_position, target_velocity) = split_pos_vel(&encounter.handoff_state());
    let tof = selected_encounter.time_of_flight();

    let solution = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu(),
        v1,
        max_revolutions,
        prograde,
    )?;

    let dv1 = sub3(solution.v1(), v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let dv2 = sub3(target_velocity, solution.v2());
    burns.push(ImpulsiveBurnSpec::new(encounter.epoch(), dv2));

    StepResult::from_impulsive_burns(
        "Lambert arc".to_string(),
        burns,
        encounter.handoff_state(),
        encounter.epoch(),
        Some(encounter_metadata(dv1, solution.v2(), encounter)),
    )
}

/// N-body Lambert arc: Lambert initial guess → single-shooting correction.
fn solve_lambert_arc_nbody(
    ctx: &PreparedPlanningContext,
    selected_encounter: &SelectedEncounter,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);
    let encounter = selected_encounter.target();
    let (target_position, target_velocity) = split_pos_vel(&encounter.handoff_state());
    let tof = selected_encounter.time_of_flight();

    // Step 1: Two-body Lambert solution as initial guess (best multi-rev).
    let lambert = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu(),
        v1,
        max_revolutions,
        prograde,
    )?;

    // Step 2: Build the n-body dynamics model from ephemerides.
    let model = require_nbody_model(ctx, ctx.epoch, ctx.epoch + tof, "n-body Lambert arc")?;

    // Step 3: Refine with single-shooting differential correction.
    let operator = TransferShootingOperator {
        r0: r1,
        v0_guess: lambert.v1(),
        r_target: target_position,
        tof,
        model: &model,
        integrator: ctx.integrator,
    };

    let v1_transfer = solve_corrected_velocity(
        &operator,
        shooting_convergence(),
        shooting_line_search(),
        "n-body Lambert arc",
    )?;

    // Step 4: Propagate the corrected arc under n-body to get arrival velocity.
    let (r2_arrival, v2_arrival) = {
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
        final_translational_state(&result, "n-body Lambert propagation")?
    };

    // Departure burn
    let dv1 = sub3(v1_transfer, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let dv2 = sub3(target_velocity, v2_arrival);
    burns.push(ImpulsiveBurnSpec::new(encounter.epoch(), dv2));

    StepResult::from_impulsive_burns(
        "Lambert arc [n-body corrected]".to_string(),
        burns,
        join_state(r2_arrival, target_velocity),
        encounter.epoch(),
        Some(encounter_metadata(dv1, v2_arrival, encounter)),
    )
}

fn encounter_metadata(
    departure_delta_v: [f64; 3],
    transfer_arrival_velocity: [f64; 3],
    encounter: &EncounterTarget,
) -> TransferMetadata {
    let (_, body_velocity) = split_pos_vel(&encounter.body_state());
    let mut metadata = match encounter.geometry() {
        EncounterGeometry::Rendezvous => lambert_departure_metadata(
            departure_delta_v,
            Some(sub3(transfer_arrival_velocity, body_velocity)),
        ),
        EncounterGeometry::Hyperbolic {
            b_plane: _,
            inbound_v_inf,
            ..
        } => lambert_departure_metadata(departure_delta_v, Some(*inbound_v_inf)),
    };
    if let EncounterGeometry::Hyperbolic { b_plane, .. } = encounter.geometry() {
        metadata.b_plane = Some(BPlaneInfo {
            b_t: b_plane.b_t,
            b_r: b_plane.b_r,
            b_mag: b_plane.b_mag,
            theta: b_plane.beta,
        });
    }
    metadata
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
                two_body::TwoBody,
            },
            integrators::{IntegratorConfig, IntegratorMethod},
        },
        environment::bodies::BodyRegistryKey,
        math::numerics::math::{norm3, position, velocity},
        mission::objectives::{
            planner::{finalize_planning_result, merge_steps, propagate_planning_plan},
            types::{
                EncounterTarget, ObjectiveConstraints, PreparedPlanningContext, SelectedEncounter,
            },
        },
        runtime::units::GravitationalParameterKm3S2,
    };

    fn planning_context(state: [f64; 6], mu: f64, end_epoch: f64) -> PreparedPlanningContext {
        let mu = GravitationalParameterKm3S2::new(mu).expect("test mu should be physical");
        let environment: Arc<dyn EnvironmentQuery> = Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu },
            None,
            Vec::new(),
            None,
            None,
            None,
        ));
        PreparedPlanningContext::new(
            state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 0,
                rtol: 1.0e-12,
                atol: 1.0e-14,
                max_step: 86_400.0,
                min_step: 1.0e-6,
                max_steps: 100_000,
            },
            crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: end_epoch,
            },
            ModelSpec::TwoBody { mu },
            0.0,
            environment,
        )
        .expect("two-body planning context should be coherent")
    }

    #[test]
    fn lambert_plan_replay_includes_arrival_match_and_exactly_reproduces_final_state() {
        let mu: f64 = 1.327_124_400_18e11;
        let departure_radius: f64 = 1.496e8;
        let departure_speed = (mu / departure_radius).sqrt();
        let departure_state = join_state([departure_radius, 0.0, 0.0], [0.0, departure_speed, 0.0]);
        let arrival_epoch = 1.5e7;
        let target_state = join_state([0.0, 2.0e8, 0.0], [-6.0, 18.0, 0.75]);
        let context = planning_context(departure_state, mu, arrival_epoch + 1.0);
        let encounter = EncounterTarget::rendezvous(
            BodyRegistryKey::from_static("target"),
            arrival_epoch,
            target_state,
        )
        .expect("rendezvous target should be valid");
        let selected = SelectedEncounter::new(0.0, encounter)
            .expect("selected transfer epochs should be ordered");

        let candidate = solve_lambert_arc(&context, &selected, 0, true)
            .expect("Lambert candidate should solve");
        assert_eq!(
            candidate.plan.len(),
            2,
            "arrival matching burn must be executable"
        );
        let accepted = finalize_planning_result(
            merge_steps(vec![candidate], "Lambert replay").unwrap(),
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect("canonical replay should execute departure and arrival commands");
        let replayed = accepted.report.steps_completed.last().unwrap();
        let replay = propagate_planning_plan(
            &TwoBody::new(GravitationalParameterKm3S2::new(mu).unwrap()),
            &context.state,
            &accepted.plan,
            [context.epoch, arrival_epoch],
            context.integrator,
            200,
            &context,
        )
        .expect("independent canonical execution should succeed");
        let last_index = replay.response().trajectory.n_points() - 1;
        let replayed_state = replay
            .response()
            .trajectory
            .typed_state_at_index(last_index)
            .unwrap();
        let (replayed_position, replayed_velocity) =
            replayed_state.translational_components().unwrap();
        let independent_final_state = join_state(replayed_position, replayed_velocity);

        assert_eq!(replayed.final_epoch.to_bits(), arrival_epoch.to_bits());
        assert_eq!(replayed.final_state, independent_final_state);
        for (actual, expected) in velocity(&replayed.final_state)
            .iter()
            .zip(velocity(&target_state))
        {
            assert!((actual - expected).abs() <= 1.0e-10);
        }
        assert!(
            norm3(sub3(
                position(&replayed.final_state),
                position(&target_state)
            )) < 1.0,
            "canonical Lambert replay must reach the selected encounter position"
        );
        assert_eq!(replayed.plan, accepted.plan);
    }
}
