use std::sync::Arc;

use super::{
    coast::coast_to_event,
    problems::{
        element::{solve_element_targeting, validate_replayed_targets},
        transfer::{
            BallisticWorkReceipt, nbody::require_nbody_model, resolve_ballistic_handoff,
            solve_ballistic_periapsis_candidates, solve_bielliptic, solve_capture_and_circularize,
            solve_circularize, solve_escape, solve_hohmann, solve_hyperbolic_capture,
            solve_lambert_arc, solve_match_plane, solve_multi_burn_insertion,
            solve_tangential_burn,
        },
    },
    service::ObjectivePlanner,
};
/// Recipe step walker: converts decomposed steps into concrete solutions.
///
/// The planner iterates over `RecipeStep`s from a recipe, dispatching each
/// to the appropriate problem solver. State is threaded from one step to
/// the next so that each sub-problem starts from the output of the prior one.
use crate::{
    dynamics::dynamics::{DynamicsModel, ModelFactory, PropagationDynamics},
    dynamics::integrators::IntegratorConfig,
    dynamics::maneuvers::{
        event_conditions::build_event_fn,
        primer::propagate_plan_response,
        types::{BurnTrigger, ManeuverCommand, ManeuverPlan, ManeuverPlanWorkBudget},
    },
    environment::{bodies::BodyRegistryKey, frames::FrameAxes},
    math::numerics::math::{join_state, split_pos_vel},
    mission::objectives::types::{
        BurnTimingHint, CaptureTargetProvenance, DynamicsMode, ObjectiveConstraints,
        ObjectiveTreeBudget, PlanningResult, PreparedPlanningContext, SolverDiagnostics,
        SolverStrategy, StepResult, TimeWindow, TransferMetadata,
    },
    mission::recipes::types::{BallisticEncounterCompletion, CoastUntil, RecipeStep, StepKind},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Execute a sequence of recipe steps, threading state between them.
pub(crate) fn execute_steps(
    planner: &ObjectivePlanner,
    steps: &[RecipeStep],
    constraints: &ObjectiveConstraints,
    ctx: &PreparedPlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    let mut results = Vec::new();
    let mut current_ctx = ctx.clone();

    for step in steps {
        let step_results = if matches!(&step.kind, StepKind::BallisticEncounter { .. }) {
            // Ballistic insertion must design capture from the canonical
            // replayed transfer handoff, so this step owns its replay order.
            execute_step(
                planner,
                step,
                constraints,
                &current_ctx,
                integrator,
                strategy,
            )?
        } else {
            let candidate_results = execute_step(
                planner,
                step,
                constraints,
                &current_ctx,
                integrator,
                strategy,
            )?;
            let replayed = canonical_replay_steps(&current_ctx, &candidate_results)?;
            validate_replayed_step_targets(step, &replayed, &current_ctx)?;
            replayed
        };

        // Thread state: next step starts from this step's final state/epoch
        if let Some(last_result) = step_results.last() {
            current_ctx.state = last_result.final_state;
            current_ctx.epoch = last_result.final_epoch;
        }

        results.extend(step_results);
    }

    Ok(results)
}

/// Execute a single recipe step.
fn execute_step(
    planner: &ObjectivePlanner,
    step: &RecipeStep,
    constraints: &ObjectiveConstraints,
    ctx: &PreparedPlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    ensure_solver_supported(&step.kind, strategy)?;
    ensure_step_supported(ctx, &step.kind)?;

    match &step.kind {
        StepKind::Coast { until } => Ok(vec![execute_coast(until, ctx, integrator)?]),

        StepKind::ElementTarget { targets, max_burns } => Ok(vec![solve_element_targeting(
            ctx, targets, *max_burns, integrator, strategy,
        )?]),

        StepKind::AnalyticalHohmann { target_radius } => {
            Ok(vec![solve_hohmann(ctx, *target_radius)?])
        }

        StepKind::AnalyticalBiElliptic {
            target_radius,
            intermediate_radius,
        } => Ok(vec![solve_bielliptic(
            ctx,
            *target_radius,
            *intermediate_radius,
        )?]),

        StepKind::MatchPlane { target_h_hat } => Ok(vec![solve_match_plane(ctx, *target_h_hat)?]),

        StepKind::TangentialBurn { target_sma } => {
            Ok(vec![solve_tangential_burn(ctx, *target_sma)?])
        }

        StepKind::CircularizeBurn => Ok(vec![solve_circularize(ctx)?]),

        StepKind::LambertArc {
            selected_encounter,
            max_revolutions,
            prograde,
        } => {
            if ctx.epoch.to_bits() != selected_encounter.departure_epoch().to_bits() {
                return Err(LeibnizError::validation(format!(
                    "selected Lambert departure epoch {} does not match threaded epoch {}",
                    selected_encounter.departure_epoch(),
                    ctx.epoch
                )));
            }
            Ok(vec![solve_lambert_arc(
                ctx,
                selected_encounter,
                *max_revolutions,
                *prograde,
            )?])
        }

        StepKind::BallisticEncounter {
            selected_encounter,
            completion,
        } => solve_ballistic_encounter_step(
            ctx,
            selected_encounter,
            completion,
            constraints,
            integrator,
            strategy,
        ),

        StepKind::Escape {
            c3,
            direction,
            body,
        } => {
            let mut result = solve_escape(ctx, *c3, *direction)?;

            // Tag VNB escape burns with the departure body's state (for n-body
            // frame resolution), mirroring the capture pattern at lines 168-174.
            if let Some(body_name) = body
                && ctx.find_body(body_name).is_some()
            {
                retarget_step_plan_vnb_origins(&mut result, body_name)?;
            }

            Ok(vec![result])
        }

        StepKind::Capture {
            encounter,
            target_elements,
        } => Ok(vec![solve_capture_step(
            ctx,
            encounter,
            target_elements,
            integrator,
            strategy,
        )?]),

        StepKind::Sequence { objectives } => {
            execute_sequence_objectives(planner, objectives, constraints, ctx, strategy)
        }
    }
}

fn solve_ballistic_encounter_step(
    ctx: &PreparedPlanningContext,
    selected_encounter: &crate::mission::objectives::types::SelectedBallisticEncounter,
    completion: &BallisticEncounterCompletion,
    constraints: &ObjectiveConstraints,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    let batch = solve_ballistic_periapsis_candidates(ctx, selected_encounter, true)?;
    let (candidates, receipt) = batch.into_parts();
    let maximum_integration_steps = ctx.integrator.max_steps.max(integrator.max_steps);
    let _reserved_work = reserve_ballistic_downstream_work(
        receipt,
        completion,
        maximum_integration_steps,
        strategy,
    )?;
    let mut best: Option<(f64, Vec<StepResult>)> = None;
    let mut rejected = Vec::new();

    for candidate in candidates {
        let candidate_steps = (|| {
            // The executable transfer, rather than the Lambert boundary
            // value, owns the encounter handoff used by every downstream
            // operation.
            let transfer = canonical_replay_steps(ctx, &[candidate.transfer])?
                .into_iter()
                .next()
                .ok_or_else(|| {
                    LeibnizError::runtime("ballistic transfer replay returned no result step")
                })?;
            let encounter = resolve_ballistic_handoff(selected_encounter, &transfer.final_state)?;

            let steps_result: LeibnizResult<Vec<StepResult>> = match completion {
                BallisticEncounterCompletion::Flyby => Ok(vec![transfer]),
                BallisticEncounterCompletion::OrbitInsertion { target_elements } => {
                    let capture_ctx =
                        ctx.with_state_and_epoch(transfer.final_state, transfer.final_epoch);
                    let capture = solve_capture_step(
                        &capture_ctx,
                        &encounter,
                        target_elements,
                        integrator,
                        strategy,
                    )?;

                    // Replay transfer and capture together. This makes the
                    // same handoff authoritative for capture design, target
                    // validation, and final result projection.
                    let replayed = canonical_replay_steps(ctx, &[transfer, capture])?;
                    let replayed_transfer = replayed.first().ok_or_else(|| {
                        LeibnizError::runtime(
                            "ballistic insertion replay omitted the transfer step",
                        )
                    })?;
                    resolve_ballistic_handoff(selected_encounter, &replayed_transfer.final_state)?;
                    let replayed_capture = replayed.last().ok_or_else(|| {
                        LeibnizError::runtime("ballistic insertion replay omitted the capture step")
                    })?;
                    validate_body_relative_targets(
                        ctx,
                        selected_encounter.intent().body(),
                        replayed_capture,
                        target_elements,
                    )?;
                    Ok(replayed)
                }
            };
            let steps = steps_result?;
            Ok(steps)
        })();

        match candidate_steps {
            Ok(steps) => {
                if let Err(error) = consider_ballistic_candidate(&mut best, steps, constraints, ctx)
                {
                    match error {
                        LeibnizError::Validation(message) => {
                            if rejected.len() < 8 {
                                rejected.push(message);
                            }
                        }
                        error => return Err(error),
                    }
                }
            }
            Err(LeibnizError::Validation(message)) => {
                if rejected.len() < 8 {
                    rejected.push(message);
                }
            }
            Err(error) => return Err(error),
        }
    }

    best.map(|(_, steps)| steps).ok_or_else(|| {
        LeibnizError::validation(format!(
            "no ballistic encounter candidate satisfies the requested completion; first rejection: {}",
            rejected.first().map_or("none", String::as_str)
        ))
    })
}

const BALLISTIC_TRANSFER_COMMAND_COUNT: usize = 1;
const BALLISTIC_INSERTION_PHYSICAL_COMMAND_COUNT: usize = 3;
const BALLISTIC_INSERTION_REFINEMENT_COMMAND_COUNT: usize = 2;
const BALLISTIC_INSERTION_DESIGN_PROPAGATIONS_PER_CANDIDATE: usize = 3;

/// Conservative integration-segment count for canonical replay.
///
/// `canonical_replay_steps` propagates every `StepResult` independently. Each
/// fixed-epoch impulsive plan therefore owns one execution tick plus two
/// boundaries per command as counted by `ManeuverPlanWorkBudget`, matching
/// `ManeuverPlan::maximum_integration_segments()` for a materialized plan.
fn canonical_replay_integration_segments(step_command_counts: &[usize]) -> LeibnizResult<usize> {
    step_command_counts.iter().try_fold(0usize, |total, count| {
        let step_segments = ManeuverPlanWorkBudget
            .estimate_epoch_impulsive_execution(*count, 1)?
            .retained_segment_count();
        total.checked_add(step_segments).ok_or_else(|| {
            LeibnizError::validation(
                "ballistic canonical-replay integration-segment count overflowed",
            )
        })
    })
}

fn reserve_ballistic_downstream_work(
    receipt: BallisticWorkReceipt,
    completion: &BallisticEncounterCompletion,
    maximum_integration_steps: usize,
    strategy: SolverStrategy,
) -> LeibnizResult<BallisticWorkReceipt> {
    if maximum_integration_steps == 0 {
        return Err(LeibnizError::validation(
            "ballistic downstream work requires a positive integrator max_steps bound",
        ));
    }

    let transfer_replay_segments =
        canonical_replay_integration_segments(&[BALLISTIC_TRANSFER_COMMAND_COUNT])?;
    let (segments_per_candidate, winner_finalization_segments, capture_solver_work) =
        match completion {
            BallisticEncounterCompletion::Flyby => {
                (transfer_replay_segments, transfer_replay_segments, 0)
            }
            BallisticEncounterCompletion::OrbitInsertion { target_elements } => {
                let capture_solver_work =
                    ObjectiveTreeBudget::element_solver_work(2, target_elements.len(), strategy)?.1;
                // The physical insertion contributes at most three commands;
                // angular element refinement can append at most two more. The
                // combined replay executes the one-command transfer and the
                // capture as separate plans, so it owns 3 + 11 segments.
                let capture_command_count = BALLISTIC_INSERTION_PHYSICAL_COMMAND_COUNT
                    .checked_add(BALLISTIC_INSERTION_REFINEMENT_COMMAND_COUNT)
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "ballistic capture command-count arithmetic overflow",
                        )
                    })?;
                let combined_replay_segments = canonical_replay_integration_segments(&[
                    BALLISTIC_TRANSFER_COMMAND_COUNT,
                    capture_command_count,
                ])?;
                let segments_per_candidate = transfer_replay_segments
                    .checked_add(BALLISTIC_INSERTION_DESIGN_PROPAGATIONS_PER_CANDIDATE)
                    .and_then(|count| count.checked_add(combined_replay_segments))
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "ballistic insertion integration-segment count overflow",
                        )
                    })?;
                (
                    segments_per_candidate,
                    combined_replay_segments,
                    capture_solver_work,
                )
            }
        };
    let propagation_work_per_candidate = maximum_integration_steps
        .checked_mul(segments_per_candidate)
        .ok_or_else(|| {
            LeibnizError::validation(
                "ballistic per-candidate propagation work-count arithmetic overflow",
            )
        })?;
    let work_per_candidate = propagation_work_per_candidate
        .checked_add(capture_solver_work)
        .ok_or_else(|| {
            LeibnizError::validation(
                "ballistic per-candidate capture work-count arithmetic overflow",
            )
        })?;
    let winner_finalization_work = maximum_integration_steps
        .checked_mul(winner_finalization_segments)
        .ok_or_else(|| {
            LeibnizError::validation("ballistic winner-finalization work-count arithmetic overflow")
        })?;

    receipt
        .checked_charge_per_candidate("ballistic candidate replay and capture", work_per_candidate)?
        .checked_charge("ballistic winner finalization", winner_finalization_work)
}

fn consider_ballistic_candidate(
    best: &mut Option<(f64, Vec<StepResult>)>,
    steps: Vec<StepResult>,
    constraints: &ObjectiveConstraints,
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<()> {
    let candidate_plan = merge_steps(steps.clone(), "ballistic encounter candidate")?.plan;
    validate_result_constraints(&candidate_plan, &steps, constraints, ctx)?;
    retain_lower_total_delta_v(best, steps)
}

fn retain_lower_total_delta_v(
    best: &mut Option<(f64, Vec<StepResult>)>,
    steps: Vec<StepResult>,
) -> LeibnizResult<()> {
    let total_delta_v = steps.iter().map(|step| step.delta_v).sum::<f64>();
    if !total_delta_v.is_finite() || total_delta_v < 0.0 {
        return Err(LeibnizError::runtime(
            "ballistic candidate produced a non-finite or negative total delta-v",
        ));
    }
    if best
        .as_ref()
        .is_none_or(|(best_delta_v, _)| total_delta_v < *best_delta_v)
    {
        *best = Some((total_delta_v, steps));
    }
    Ok(())
}

fn validate_replayed_step_targets(
    step: &RecipeStep,
    replayed: &[StepResult],
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<()> {
    let StepKind::Capture {
        encounter,
        target_elements,
    } = &step.kind
    else {
        return Ok(());
    };
    let [capture] = replayed else {
        return Err(LeibnizError::runtime(format!(
            "capture recipe step replay returned {} results instead of one",
            replayed.len()
        )));
    };
    validate_body_relative_targets(ctx, encounter.body(), capture, target_elements)
}

fn validate_body_relative_targets(
    ctx: &PreparedPlanningContext,
    body_name: &BodyRegistryKey,
    capture: &StepResult,
    target_elements: &[crate::mission::objectives::types::ElementTarget],
) -> LeibnizResult<()> {
    let body = ctx.find_body(body_name).ok_or_else(|| {
        LeibnizError::validation(format!(
            "capture body '{body_name}' is missing prepared gravity and ephemeris data"
        ))
    })?;
    let body_state = body.state_at(capture.final_epoch)?;
    let relative_state =
        std::array::from_fn(|index| capture.final_state[index] - body_state[index]);
    validate_replayed_targets(&relative_state, target_elements, body.mu())
}

/// Solve a `StepKind::Capture` step.
///
/// The selected encounter supplies the mandatory body identity, authoritative
/// body state, and exact transfer handoff. The spacecraft state is transformed
/// into body-relative coordinates using the body's `mu`; the appropriate
/// insertion strategy is then selected from the target elements and the final
/// state is transformed back to the original frame.
fn solve_capture_step(
    ctx: &PreparedPlanningContext,
    encounter: &crate::mission::objectives::types::EncounterTarget,
    target_elements: &[crate::mission::objectives::types::ElementTarget],
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<StepResult> {
    encounter.require_handoff(ctx.epoch, &ctx.state)?;
    let body_name = encounter.body();

    let body_table = ctx.find_body(body_name).ok_or_else(|| {
        LeibnizError::validation(format!(
            "Capture body '{}' not found in ephemerides",
            body_name
        ))
    })?;

    let body_mu = body_table.mu();
    let prepared_body_state = body_table.state_at(ctx.epoch)?;
    for (index, (encounter_value, prepared_value)) in encounter
        .body_state()
        .into_iter()
        .zip(prepared_body_state)
        .enumerate()
    {
        if encounter_value.to_bits() != prepared_value.to_bits() {
            return Err(LeibnizError::validation(format!(
                "capture encounter body state for '{body_name}' diverges from the prepared provider at component {index}"
            )));
        }
    }
    let capture_ctx = ctx.centered_on_body(body_name)?;

    // Use analytical capture for hyperbolic approach, NLP for bound orbits
    let (r_rel, v_rel) = split_pos_vel(&capture_ctx.state);
    let r_rel_mag = crate::math::numerics::math::norm3(r_rel);
    let v_rel_mag = crate::math::numerics::math::norm3(v_rel);
    let energy = v_rel_mag.powi(2) / 2.0 - body_mu / r_rel_mag;

    let sma_target = target_elements.iter().find_map(|t| {
        if t.element == crate::mission::objectives::types::OrbitalElement::SemiMajorAxis {
            Some(t.value)
        } else {
            None
        }
    });

    let mut result = if energy > 0.0 {
        // Hyperbolic approach: select insertion strategy based on targets.
        let has_ecc = target_elements
            .iter()
            .any(|t| t.element == crate::mission::objectives::types::OrbitalElement::Eccentricity);
        let mut capture_result = if has_ecc && sma_target.is_some() {
            // Full multi-burn insertion when both SMA and eccentricity are targeted
            solve_multi_burn_insertion(&capture_ctx, target_elements)?
        } else if let Some(a_target) = sma_target {
            solve_capture_and_circularize(&capture_ctx, target_elements, a_target)?
        } else {
            solve_hyperbolic_capture(&capture_ctx, target_elements)?
        };

        // Tag VNB capture burns with the body's state at each burn's epoch
        retarget_step_plan_vnb_origins(&mut capture_result, body_name)?;

        // NLP only for remaining angular targets (if any)
        let angular_targets: Vec<_> = target_elements
            .iter()
            .filter(|t| {
                t.element != crate::mission::objectives::types::OrbitalElement::SemiMajorAxis
            })
            .copied()
            .collect();

        if !angular_targets.is_empty() {
            let mut phase2_ctx = capture_ctx;
            phase2_ctx.state = capture_result.final_state;
            phase2_ctx.epoch = capture_result.final_epoch;
            let refine =
                solve_element_targeting(&phase2_ctx, &angular_targets, 2, integrator, strategy)?;
            append_step_plan(&mut capture_result, &refine)?;
            capture_result.final_state = refine.final_state;
            capture_result.final_epoch = refine.final_epoch;
            capture_result.label = format!(
                "Capture + orbit adjust ({} commands, Δv {:.3} km/s)",
                capture_result.command_count(),
                capture_result.delta_v,
            );
        }

        capture_result
    } else {
        // Already in bound orbit → NLP element targeting directly
        solve_element_targeting(&capture_ctx, target_elements, 2, integrator, strategy)?
    };

    // Convert final state back to heliocentric
    let body_state_final = body_table.state_at(result.final_epoch)?;
    result.final_state = [
        result.final_state[0] + body_state_final[0],
        result.final_state[1] + body_state_final[1],
        result.final_state[2] + body_state_final[2],
        result.final_state[3] + body_state_final[3],
        result.final_state[4] + body_state_final[4],
        result.final_state[5] + body_state_final[5],
    ];
    result.metadata.get_or_insert_default().capture_target = Some(CaptureTargetProvenance {
        body: body_name.clone(),
        target_elements: target_elements.to_vec(),
    });

    Ok(result)
}

fn execute_sequence_objectives(
    planner: &ObjectivePlanner,
    objectives: &[crate::mission::objectives::types::ManeuverObjective],
    constraints: &ObjectiveConstraints,
    ctx: &PreparedPlanningContext,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    let mut results = Vec::new();
    let mut current_ctx = ctx.clone();

    for objective in objectives {
        let sub_result = planner.plan(objective, constraints, strategy, &current_ctx)?;
        if let Some(last_step) = sub_result.report.steps_completed.last() {
            current_ctx.state = last_step.final_state;
            current_ctx.epoch = last_step.final_epoch;
        }
        results.extend(sub_result.report.steps_completed);
    }

    // The caller threads state via the returned step results, so there is no
    // additional wrapper step here.
    Ok(results)
}

fn ensure_solver_supported(step: &StepKind, strategy: SolverStrategy) -> LeibnizResult<()> {
    if strategy != SolverStrategy::Analytical {
        return Ok(());
    }
    match step {
        StepKind::ElementTarget { .. } => Err(LeibnizError::validation(
            "analytical solver strategy does not support optimized element-targeting steps",
        )),
        StepKind::Capture {
            target_elements, ..
        } if !target_elements.is_empty() => Err(LeibnizError::validation(
            "analytical solver strategy does not support optimized element-targeting steps",
        )),
        StepKind::BallisticEncounter {
            completion: BallisticEncounterCompletion::OrbitInsertion { target_elements },
            ..
        } if !target_elements.is_empty() => Err(LeibnizError::validation(
            "analytical solver strategy does not support optimized element-targeting steps",
        )),
        _ => Ok(()),
    }
}

fn ensure_step_supported(ctx: &PreparedPlanningContext, step: &StepKind) -> LeibnizResult<()> {
    if matches!(ctx.dynamics_mode(), DynamicsMode::Cr3bp { .. })
        && !matches!(step, StepKind::Coast { .. } | StepKind::Sequence { .. })
    {
        return Err(LeibnizError::validation(
            "CR3BP objective planning does not support translational orbit-targeting or transfer steps",
        ));
    }

    if let StepKind::BallisticEncounter {
        selected_encounter, ..
    } = step
    {
        if !matches!(ctx.dynamics_mode(), DynamicsMode::NBody) {
            return Err(LeibnizError::validation(
                "ballistic encounter planning requires n-body dynamics with executable target-body gravity; two-body and CR3BP plans are rejected",
            ));
        }
        let target_body = selected_encounter.intent().body();
        let ephemeris = ctx.environment().nbody_ephemeris().ok_or_else(|| {
            LeibnizError::validation(
                "ballistic encounter planning requires prepared n-body force ephemerides",
            )
        })?;
        if !ephemeris.body_ids.contains(target_body) {
            return Err(LeibnizError::validation(format!(
                "ballistic encounter target '{target_body}' is absent from the prepared n-body force model"
            )));
        }
        ctx.centered_on_body(selected_encounter.intent().body())
            .map_err(|error| {
                LeibnizError::validation(format!(
                    "ballistic encounter target '{}' is not executable in the prepared n-body force model: {error}",
                    selected_encounter.intent().body()
                ))
            })?;
    }

    Ok(())
}

/// Propagate (coast) until a condition is met. Returns the state at the
/// condition without adding any burns.
///
/// In n-body mode, duration and epoch coasts use the n-body model from
/// ephemerides. Event coasts delegate to `coast_to_event` which handles
/// its own dynamics dispatch.
fn execute_coast(
    until: &CoastUntil,
    ctx: &PreparedPlanningContext,
    integrator: IntegratorConfig,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);

    match until {
        CoastUntil::Duration(dt) => {
            let (r_f, v_f) = coast_propagate(r, v, *dt, ctx, integrator)?;
            Ok(StepResult {
                label: format!("Coast {dt:.1} s"),
                plan: ManeuverPlan::default(),
                delta_v: 0.0,
                final_state: join_state(r_f, v_f),
                final_epoch: ctx.epoch + dt,
                metadata: None,
            })
        }
        CoastUntil::Epoch(t) => {
            let dt = t - ctx.epoch;
            if dt < 0.0 {
                return Err(LeibnizError::validation("coast epoch is in the past"));
            }
            let (r_f, v_f) = coast_propagate(r, v, dt, ctx, integrator)?;
            Ok(StepResult {
                label: format!("Coast to epoch {t:.1} s"),
                plan: ManeuverPlan::default(),
                delta_v: 0.0,
                final_state: join_state(r_f, v_f),
                final_epoch: *t,
                metadata: None,
            })
        }
        CoastUntil::Event(event, occurrence) => coast_to_event(r, v, ctx, event, *occurrence),
    }
}

/// Propagate a coast arc using the appropriate dynamics model.
///
/// In n-body mode, builds an NBody model from ephemerides and propagates
/// via the adaptive integrator. In two-body/CR3BP mode, uses analytical
/// Kepler propagation.
fn coast_propagate(
    r: [f64; 3],
    v: [f64; 3],
    dt: f64,
    ctx: &PreparedPlanningContext,
    integrator: IntegratorConfig,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    use crate::dynamics::transfers::kepler::propagate_kep;

    match ctx.dynamics_mode() {
        DynamicsMode::TwoBody { .. } => propagate_kep(r, v, dt, ctx.mu()),
        DynamicsMode::Cr3bp { .. } => {
            let model = build_dynamics_model(ctx)?;
            propagate_with_model(model.as_ref(), r, v, dt, integrator)
        }
        DynamicsMode::NBody => {
            let model =
                require_nbody_model(ctx, ctx.epoch, ctx.epoch + dt, "n-body coast propagation")?;
            propagate_with_model(&model, r, v, dt, integrator)
        }
    }
}

fn propagate_with_model(
    model: &dyn DynamicsModel,
    r: [f64; 3],
    v: [f64; 3],
    dt: f64,
    integrator: IntegratorConfig,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    let y0 = join_state(r, v);
    let t_eval = [0.0, dt];
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = crate::dynamics::integrators::dispatch(
        integrator,
        &mut rhs,
        &y0,
        &t_eval,
        false,
        None,
        &crate::dynamics::propagation::EventOptions::default(),
    )?;
    let n = result.times.len();
    let dim = 6;
    let Some(last) = n.checked_sub(1) else {
        return Err(LeibnizError::runtime(
            "propagation returned no integration steps",
        ));
    };
    let idx = last * dim;
    let last_state = result.states_flat.get(idx..idx + dim).ok_or_else(|| {
        LeibnizError::runtime("propagation state buffer is shorter than the reported step count")
    })?;
    Ok((
        [last_state[0], last_state[1], last_state[2]],
        [last_state[3], last_state[4], last_state[5]],
    ))
}

/// Build a dynamics model from the planning context.
pub(crate) fn build_dynamics_model(
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<Box<dyn PropagationDynamics + Sync>> {
    let mode = ctx.dynamics_mode();
    let model_spec = match (&mode, ctx.model_spec()) {
        (DynamicsMode::TwoBody { .. }, crate::dynamics::dynamics::ModelSpec::TwoBody { .. })
        | (DynamicsMode::Cr3bp { .. }, crate::dynamics::dynamics::ModelSpec::Cr3bp { .. })
        | (DynamicsMode::NBody, crate::dynamics::dynamics::ModelSpec::NBody { .. }) => {
            ctx.model_spec().clone()
        }
        (DynamicsMode::TwoBody { .. }, _) => {
            return Err(LeibnizError::validation(
                "prepared planning context is missing canonical two-body runtime",
            ));
        }
        (DynamicsMode::Cr3bp { .. }, _) => {
            return Err(LeibnizError::validation(
                "prepared planning context is missing canonical CR3BP runtime",
            ));
        }
        (DynamicsMode::NBody, _) => {
            return Err(LeibnizError::validation(
                "prepared planning context is missing canonical n-body runtime",
            ));
        }
    };

    if let crate::dynamics::dynamics::ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        velocities,
        sample_times,
    } = &model_spec
    {
        let frame = ctx.reference_frame().ok_or_else(|| {
            LeibnizError::validation("prepared n-body planning model is missing its state frame")
        })?;
        let FrameAxes::Inertial(axes) = &frame.axes else {
            return Err(LeibnizError::validation(
                "prepared n-body planning model requires inertial state axes",
            ));
        };
        return Ok(Box::new(
            crate::dynamics::dynamics::n_body::NBody::new_in_axes(
                *central_mu,
                mus,
                Arc::clone(positions),
                Arc::clone(velocities),
                Arc::clone(sample_times),
                *axes,
            )?,
        ));
    }

    ModelFactory::build_sync(&model_spec)
}

pub(crate) fn primer_analysis_mu(ctx: &PreparedPlanningContext) -> Option<f64> {
    match ctx.dynamics_mode() {
        DynamicsMode::TwoBody { .. } => Some(ctx.mu()),
        DynamicsMode::Cr3bp { .. } | DynamicsMode::NBody => None,
    }
}

fn retarget_step_plan_vnb_origins(
    result: &mut StepResult,
    body_name: &BodyRegistryKey,
) -> LeibnizResult<()> {
    let commands = result
        .plan
        .commands()
        .iter()
        .cloned()
        .map(|command| match command {
            ManeuverCommand::Impulsive(mut burn)
                if burn.frame.basis == crate::dynamics::maneuvers::types::BurnFrame::Vnb =>
            {
                burn.frame.origin =
                    crate::dynamics::maneuvers::types::FrameOriginRef::Body(body_name.clone());
                ManeuverCommand::Impulsive(burn)
            }
            other => other,
        })
        .collect();
    result.plan = ManeuverPlan::new(commands)?.into_inner();
    result.delta_v = result.plan.impulsive_delta_v_sum_km_s();
    Ok(())
}

fn append_step_plan(target: &mut StepResult, source: &StepResult) -> LeibnizResult<()> {
    let commands = target
        .plan
        .commands()
        .iter()
        .cloned()
        .chain(source.plan.commands().iter().cloned())
        .collect();
    target.plan = ManeuverPlan::new(commands)?.into_inner();
    target.delta_v = target.plan.impulsive_delta_v_sum_km_s();
    Ok(())
}

/// Merge step results into a final PlanningResult.
pub(crate) fn merge_steps(
    steps: Vec<StepResult>,
    recipe_name: &str,
) -> LeibnizResult<PlanningResult> {
    if steps.is_empty() {
        return Err(LeibnizError::runtime(format!(
            "planning recipe '{recipe_name}' completed without any result steps"
        )));
    }
    let mut all_commands = Vec::new();

    for step in &steps {
        all_commands.extend(step.plan.commands().iter().cloned());
    }

    let plan = ManeuverPlan::new(all_commands)?.into_inner();

    Ok(PlanningResult {
        plan,
        report: crate::mission::objectives::types::PlanningReport {
            converged: false,
            recipe_used: recipe_name.to_string(),
            steps_completed: steps,
            diagnostics: None,
            primer_refined: false,
            element_targets: None,
            capture_body: None,
        },
    })
}

const REPLAY_EPOCH_TOLERANCE_S: f64 = 1.0e-6;
const MIN_REPLAY_SPAN_S: f64 = 1.0e-3;
const BALLISTIC_REPLAY_STATE_TOLERANCE: f64 = 1.0e-7;

/// One normalized execution of an absolute-epoch planning plan on the
/// scenario-relative model clock owned by the prepared planning context.
pub(crate) struct PlanningPropagation {
    response: crate::dynamics::propagation::PropagationResponse,
    execution_plan: ManeuverPlan,
    model_t_span: [f64; 2],
    time_origin_epoch: f64,
}

impl PlanningPropagation {
    pub(crate) fn response(&self) -> &crate::dynamics::propagation::PropagationResponse {
        &self.response
    }

    pub(crate) fn execution_plan(&self) -> &ManeuverPlan {
        &self.execution_plan
    }

    pub(crate) fn model_t_span(&self) -> [f64; 2] {
        self.model_t_span
    }

    pub(crate) fn model_epoch(&self, absolute_epoch: f64) -> LeibnizResult<f64> {
        let model_epoch = absolute_epoch - self.time_origin_epoch;
        if !model_epoch.is_finite() {
            return Err(LeibnizError::validation(
                "planning epoch normalization produced a non-finite model time",
            ));
        }
        Ok(model_epoch)
    }

    pub(crate) fn restore_fixed_epoch_plan(
        &self,
        model_plan: &ManeuverPlan,
    ) -> LeibnizResult<ManeuverPlan> {
        let commands = model_plan
            .commands()
            .iter()
            .map(|command| {
                let ManeuverCommand::Impulsive(burn) = command else {
                    return Err(LeibnizError::validation(
                        "planning model-time restoration requires an impulsive-only plan",
                    ));
                };
                let model_epoch = burn.epoch().ok_or_else(|| {
                    LeibnizError::validation(
                        "planning model-time restoration requires fixed-epoch burns",
                    )
                })?;
                let absolute_epoch = model_epoch + self.time_origin_epoch;
                if !absolute_epoch.is_finite() {
                    return Err(LeibnizError::validation(
                        "planning model-time restoration produced a non-finite epoch",
                    ));
                }
                let mut restored = burn.clone();
                restored.trigger = BurnTrigger::Epoch(absolute_epoch);
                Ok(ManeuverCommand::Impulsive(restored))
            })
            .collect::<LeibnizResult<Vec<_>>>()?;
        ManeuverPlan::new(commands).map(|validated| validated.into_inner())
    }
}

/// Execute a planning plan through the canonical registered propagation seam
/// after rebasing its absolute epochs onto the prepared model's relative clock.
pub(crate) fn propagate_planning_plan(
    model: &(dyn PropagationDynamics + Sync),
    y0: &[f64],
    plan: &ManeuverPlan,
    absolute_t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<PlanningPropagation> {
    if absolute_t_span.iter().any(|time| !time.is_finite())
        || absolute_t_span[1] <= absolute_t_span[0]
    {
        return Err(LeibnizError::validation(
            "planning propagation interval must be finite and strictly increasing",
        ));
    }
    let time_origin_epoch = ctx.time_origin_epoch();
    let model_t_span = [
        absolute_t_span[0] - time_origin_epoch,
        absolute_t_span[1] - time_origin_epoch,
    ];
    if model_t_span.iter().any(|time| !time.is_finite()) {
        return Err(LeibnizError::validation(
            "planning propagation time-axis normalization produced non-finite model times",
        ));
    }
    let span_s = model_t_span[1] - model_t_span[0];
    let execution_plan = if time_origin_epoch == 0.0 {
        plan.clone()
    } else {
        plan.rebased_by_s(time_origin_epoch, span_s)?
    };
    let execution_plan = ManeuverPlan::new(execution_plan.commands().to_vec())?.into_inner();
    let response = propagate_plan_response(
        model,
        y0,
        &execution_plan,
        model_t_span,
        integrator,
        steps_per_segment,
        &ctx.shared_propagation_context(),
    )?;
    Ok(PlanningPropagation {
        response,
        execution_plan,
        model_t_span,
        time_origin_epoch,
    })
}

/// Rebuild every derived planning projection from the executable plan, then
/// approve all caller constraints as one atomic result.
pub(crate) fn finalize_planning_result(
    mut result: PlanningResult,
    ctx: &PreparedPlanningContext,
    constraints: &ObjectiveConstraints,
) -> LeibnizResult<PlanningResult> {
    let declared_plan = merge_steps(
        result.report.steps_completed.clone(),
        &result.report.recipe_used,
    )?
    .plan;
    if result.plan != declared_plan {
        return Err(LeibnizError::runtime(
            "planning result plan diverges from its reported step plans",
        ));
    }

    let replayed_steps = canonical_replay_steps(ctx, &result.report.steps_completed)?;
    validate_ballistic_replay_stability(&result.report.steps_completed, &replayed_steps)?;
    for replayed_step in &replayed_steps {
        if let Some(capture_target) = replayed_step
            .metadata
            .as_ref()
            .and_then(|metadata| metadata.capture_target.as_ref())
        {
            validate_body_relative_targets(
                ctx,
                &capture_target.body,
                replayed_step,
                &capture_target.target_elements,
            )?;
        }
    }
    let replayed_plan = merge_steps(replayed_steps.clone(), &result.report.recipe_used)?.plan;
    validate_result_constraints(&replayed_plan, &replayed_steps, constraints, ctx)?;

    result.plan = replayed_plan;
    result.report.steps_completed = replayed_steps;
    result.report.converged = true;
    Ok(result)
}

fn validate_ballistic_replay_stability(
    declared: &[StepResult],
    replayed: &[StepResult],
) -> LeibnizResult<()> {
    if declared.len() != replayed.len() {
        return Err(LeibnizError::runtime(
            "ballistic replay stability check received different step counts",
        ));
    }
    for (declared_step, replayed_step) in declared.iter().zip(replayed) {
        let is_ballistic_handoff = declared_step
            .metadata
            .as_ref()
            .and_then(|metadata| metadata.ballistic_handoff_authority)
            .is_some();
        if !is_ballistic_handoff {
            continue;
        }
        if (declared_step.final_epoch - replayed_step.final_epoch).abs() > REPLAY_EPOCH_TOLERANCE_S
        {
            return Err(LeibnizError::runtime(format!(
                "authoritative ballistic handoff epoch changed during final replay for step '{}'",
                declared_step.label
            )));
        }
        for (index, (expected, actual)) in declared_step
            .final_state
            .iter()
            .zip(replayed_step.final_state)
            .enumerate()
        {
            if (*expected - actual).abs() > BALLISTIC_REPLAY_STATE_TOLERANCE {
                return Err(LeibnizError::runtime(format!(
                    "authoritative ballistic handoff changed at state component {index} during final replay for step '{}'",
                    declared_step.label
                )));
            }
        }
    }
    Ok(())
}

fn canonical_replay_steps(
    ctx: &PreparedPlanningContext,
    steps: &[StepResult],
) -> LeibnizResult<Vec<StepResult>> {
    if steps.is_empty() {
        return Err(LeibnizError::runtime(
            "canonical planning replay requires at least one result step",
        ));
    }

    let model = build_dynamics_model(ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "canonical planning replay model construction failed: {error}"
        ))
    })?;
    let mut current_state = ctx.state;
    let mut current_epoch = ctx.epoch;
    let mut replayed = Vec::with_capacity(steps.len());

    for step in steps {
        if !step.final_epoch.is_finite()
            || step.final_epoch < current_epoch - REPLAY_EPOCH_TOLERANCE_S
        {
            return Err(LeibnizError::runtime(format!(
                "canonical planning replay step '{}' has invalid final epoch {} after {}",
                step.label, step.final_epoch, current_epoch
            )));
        }

        let final_state = if step.plan.is_empty()
            && (step.final_epoch - current_epoch).abs() <= REPLAY_EPOCH_TOLERANCE_S
        {
            current_state
        } else {
            let replay_end = step.final_epoch.max(current_epoch + MIN_REPLAY_SPAN_S);
            let propagation = propagate_planning_plan(
                model.as_ref(),
                &current_state,
                &step.plan,
                [current_epoch, replay_end],
                ctx.integrator,
                200,
                ctx,
            )
            .map_err(|error| {
                LeibnizError::runtime(format!(
                    "canonical planning replay failed for step '{}': {error}",
                    step.label
                ))
            })?;
            require_replay_executed_every_command(
                propagation.response(),
                propagation.execution_plan(),
                &step.label,
            )?;
            replay_state_at_epoch(
                propagation.response(),
                propagation.model_epoch(step.final_epoch)?,
                &step.label,
            )?
        };

        let mut canonical_step = step.clone();
        canonical_step.delta_v = canonical_step.plan.impulsive_delta_v_sum_km_s();
        canonical_step.final_state = final_state;
        current_state = final_state;
        current_epoch = canonical_step.final_epoch;
        replayed.push(canonical_step);
    }

    Ok(replayed)
}

fn require_replay_executed_every_command(
    response: &crate::dynamics::propagation::PropagationResponse,
    plan: &ManeuverPlan,
    label: &str,
) -> LeibnizResult<()> {
    if plan.is_empty() {
        return Ok(());
    }
    let report = response.maneuver_report.as_ref().ok_or_else(|| {
        LeibnizError::runtime(format!(
            "canonical planning replay for step '{label}' omitted its maneuver report"
        ))
    })?;
    if report.outcomes.len() != plan.len()
        || report
            .outcomes
            .iter()
            .any(|outcome| !outcome.is_completed())
    {
        return Err(LeibnizError::runtime(format!(
            "canonical planning replay for step '{label}' did not execute every command"
        )));
    }
    Ok(())
}

fn replay_state_at_epoch(
    response: &crate::dynamics::propagation::PropagationResponse,
    epoch: f64,
    label: &str,
) -> LeibnizResult<[f64; 6]> {
    let index = response
        .trajectory
        .times()
        .iter()
        .enumerate()
        .filter_map(|(index, time)| {
            ((*time - epoch).abs() <= REPLAY_EPOCH_TOLERANCE_S).then_some(index)
        })
        .last()
        .ok_or_else(|| {
            LeibnizError::runtime(format!(
                "canonical planning replay for step '{label}' omitted epoch {epoch}"
            ))
        })?;
    let state = response.trajectory.typed_state_at_index(index)?;
    let (position, velocity) = state.translational_components()?;
    let result = join_state(position, velocity);
    if result.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(format!(
            "canonical planning replay for step '{label}' returned a non-finite state"
        )));
    }
    Ok(result)
}

pub(crate) fn validate_complete_plan_limits(
    plan: &ManeuverPlan,
    constraints: &ObjectiveConstraints,
) -> LeibnizResult<()> {
    if let Some(max_burns) = constraints.max_burns
        && plan.len() > max_burns as usize
    {
        return Err(LeibnizError::validation(format!(
            "planning result requires {} burns, exceeding max_burns {max_burns}",
            plan.len()
        )));
    }

    let total_delta_v = plan.impulsive_delta_v_sum_km_s();
    if let Some(max_delta_v) = constraints.max_total_dv_km_s
        && total_delta_v > max_delta_v
    {
        return Err(LeibnizError::validation(format!(
            "planning result delta-v {total_delta_v} km/s exceeds max_total_dv_km_s {max_delta_v}"
        )));
    }

    Ok(())
}

fn validate_result_constraints(
    plan: &ManeuverPlan,
    steps: &[StepResult],
    constraints: &ObjectiveConstraints,
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<()> {
    validate_complete_plan_limits(plan, constraints)?;

    if let Some(window) = constraints.time_window {
        for step in steps {
            require_epoch_in_window(step.final_epoch, window, "step final epoch")?;
        }
        for command in plan.commands() {
            require_trigger_in_window(command_trigger(command), window, "objective time window")?;
        }
    }

    match &constraints.burn_timing {
        BurnTimingHint::Free => {}
        BurnTimingHint::AtEvent(expected) => {
            if plan.is_empty() {
                return Err(LeibnizError::validation(
                    "burn_timing=AtEvent cannot be satisfied by a plan with no burns",
                ));
            }
            let mut boundary_epoch = ctx.epoch;
            let mut boundary_state = ctx.state;
            for step in steps {
                for command in step.plan.commands() {
                    let satisfies = match command_trigger(command) {
                        BurnTrigger::Event(trigger) => trigger.condition == *expected,
                        BurnTrigger::Epoch(epoch) => {
                            (*epoch - boundary_epoch).abs() <= REPLAY_EPOCH_TOLERANCE_S
                                && state_satisfies_event(
                                    expected,
                                    boundary_epoch,
                                    &boundary_state,
                                    ctx,
                                )?
                        }
                    };
                    if !satisfies {
                        return Err(LeibnizError::validation(
                            "planning result contains a burn that does not satisfy burn_timing=AtEvent",
                        ));
                    }
                }
                boundary_epoch = step.final_epoch;
                boundary_state = step.final_state;
            }
        }
        BurnTimingHint::NearEpoch { epoch, tolerance_s } => {
            let window = TimeWindow {
                earliest: epoch - tolerance_s,
                latest: epoch + tolerance_s,
            };
            if plan.is_empty() {
                return Err(LeibnizError::validation(
                    "burn_timing=NearEpoch cannot be satisfied by a plan with no burns",
                ));
            }
            for command in plan.commands() {
                require_trigger_in_window(
                    command_trigger(command),
                    window,
                    "burn_timing=NearEpoch",
                )?;
            }
        }
        BurnTimingHint::WithinWindow(window) => {
            if plan.is_empty() {
                return Err(LeibnizError::validation(
                    "burn_timing=WithinWindow cannot be satisfied by a plan with no burns",
                ));
            }
            for command in plan.commands() {
                require_trigger_in_window(
                    command_trigger(command),
                    *window,
                    "burn_timing=WithinWindow",
                )?;
            }
        }
    }

    Ok(())
}

fn state_satisfies_event(
    expected: &crate::dynamics::maneuvers::types::EventCondition,
    epoch: f64,
    state: &[f64; 6],
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<bool> {
    const EVENT_SURFACE_TOLERANCE: f64 = 1.0e-6;
    const DIRECTION_PROBE_SECONDS: f64 = 1.0e-3;

    let prepared = expected.prepare(ctx.environment())?;
    let mut built = build_event_fn(&prepared);
    let direction = built.direction;
    let model_epoch = epoch - ctx.time_origin_epoch();
    let surface_value = (built.func)(model_epoch, state)?;
    if surface_value.abs() > EVENT_SURFACE_TOLERANCE {
        return Ok(false);
    }

    let model = build_dynamics_model(ctx)?;
    let mut derivative = vec![0.0; model.dim()];
    model.rhs(model_epoch, state, &mut derivative)?;
    let probe_state: Vec<f64> = state
        .iter()
        .zip(&derivative)
        .map(|(value, rate)| value + DIRECTION_PROBE_SECONDS * rate)
        .collect();
    let probe_value = (built.func)(model_epoch + DIRECTION_PROBE_SECONDS, &probe_state)?;

    Ok(match direction {
        crate::dynamics::events::CrossingDirection::Either => {
            (probe_value - surface_value).abs() > f64::EPSILON
        }
        crate::dynamics::events::CrossingDirection::Ascending => probe_value > surface_value,
        crate::dynamics::events::CrossingDirection::Descending => probe_value < surface_value,
    })
}

fn command_trigger(command: &ManeuverCommand) -> &BurnTrigger {
    match command {
        ManeuverCommand::Impulsive(burn) => &burn.trigger,
        ManeuverCommand::Finite(burn) => &burn.trigger,
    }
}

fn require_trigger_in_window(
    trigger: &BurnTrigger,
    window: TimeWindow,
    constraint: &str,
) -> LeibnizResult<()> {
    match trigger {
        BurnTrigger::Epoch(epoch) => require_epoch_in_window(*epoch, window, constraint),
        BurnTrigger::Event(trigger) => {
            let event_window = trigger.window.ok_or_else(|| {
                LeibnizError::validation(format!(
                    "{constraint} cannot prove an unbounded event-trigger epoch"
                ))
            })?;
            require_epoch_in_window(event_window[0] + trigger.offset, window, constraint)?;
            require_epoch_in_window(event_window[1] + trigger.offset, window, constraint)
        }
    }
}

fn require_epoch_in_window(epoch: f64, window: TimeWindow, constraint: &str) -> LeibnizResult<()> {
    if epoch < window.earliest || epoch > window.latest {
        return Err(LeibnizError::validation(format!(
            "{constraint} epoch {epoch} is outside [{}, {}]",
            window.earliest, window.latest
        )));
    }
    Ok(())
}

fn accept_primer_replacement(
    result: &PlanningResult,
    refined_plan: ManeuverPlan,
    final_epoch: f64,
    iterations: usize,
    constraint_violation: f64,
    ctx: &PreparedPlanningContext,
    constraints: &ObjectiveConstraints,
) -> LeibnizResult<PlanningResult> {
    if refined_plan.impulsive_burns().count() < 2 {
        return Err(LeibnizError::runtime(
            "primer replacement must retain at least two impulsive burns",
        ));
    }
    if !final_epoch.is_finite() || final_epoch < ctx.epoch {
        return Err(LeibnizError::runtime(
            "primer replacement final epoch must be finite and not precede the planning epoch",
        ));
    }

    if result.report.steps_completed.iter().any(|step| {
        step.metadata
            .as_ref()
            .and_then(|metadata| metadata.ballistic_handoff_authority)
            .is_some()
    }) {
        return Err(LeibnizError::runtime(
            "primer replacement cannot collapse an authoritative ballistic handoff until refinement preserves and revalidates a typed intermediate encounter checkpoint",
        ));
    }

    let capture_checkpoint_count = result
        .report
        .steps_completed
        .iter()
        .filter(|step| {
            step.metadata
                .as_ref()
                .and_then(|metadata| metadata.capture_target.as_ref())
                .is_some()
        })
        .count();
    let terminal_has_capture_checkpoint = result
        .report
        .steps_completed
        .last()
        .and_then(|step| step.metadata.as_ref())
        .and_then(|metadata| metadata.capture_target.as_ref())
        .is_some();
    if capture_checkpoint_count > 1
        || (capture_checkpoint_count == 1 && !terminal_has_capture_checkpoint)
    {
        return Err(LeibnizError::runtime(
            "primer replacement cannot collapse intermediate or multiple capture checkpoints; capture-target replay validation requires exactly one terminal capture checkpoint or none",
        ));
    }

    let label = format!("Primer-refined {}", result.report.recipe_used);
    let metadata = primer_replacement_metadata(result);
    let refined_step = StepResult::from_plan(
        label,
        refined_plan.clone(),
        ctx.state,
        final_epoch,
        metadata,
    );
    let mut refined = result.clone();
    refined.plan = refined_plan;
    refined.report.steps_completed = vec![refined_step];
    refined.report.primer_refined = true;
    refined.report.diagnostics = Some(SolverDiagnostics {
        iterations,
        f_evals: 0,
        termination: crate::math::optimization::TerminationReason::Converged,
        constraint_violation,
    });
    finalize_planning_result(refined, ctx, constraints)
}

/// Retain only the terminal capture request that final replay validates.
///
/// A collapsed primer step has no authoritative transfer or encounter
/// checkpoint from which to recompute departure, arrival, B-plane, or search
/// metadata. Carrying any of those fields forward would silently describe the
/// pre-refinement trajectory rather than the executable replacement.
fn primer_replacement_metadata(result: &PlanningResult) -> Option<TransferMetadata> {
    result
        .report
        .steps_completed
        .last()
        .and_then(|step| step.metadata.as_ref())
        .and_then(|metadata| metadata.capture_target.clone())
        .map(|capture_target| TransferMetadata {
            capture_target: Some(capture_target),
            ..TransferMetadata::default()
        })
}

/// Refine a plan using primer vector theory.
///
/// Requested refinement is all-or-error. Every model, propagation, analysis,
/// and optimization failure is returned with stage context. Successful
/// confirmation or replacement is replayed, constraint-checked, and returned
/// as one complete planning result.
pub(crate) fn refine_with_primer(
    result: &PlanningResult,
    ctx: &PreparedPlanningContext,
    integrator: IntegratorConfig,
    constraints: &ObjectiveConstraints,
) -> LeibnizResult<PlanningResult> {
    use crate::{
        dynamics::maneuvers::primer::{PrimerAnalysisSpec, PrimerOptimizationSpec},
        math::optimization::TerminationReason,
    };

    if result.plan.impulsive_burns().count() < 2 {
        return Err(LeibnizError::validation(
            "requested primer refinement requires at least two impulsive burns",
        ));
    }

    let model = build_dynamics_model(ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "primer refinement model construction failed: {error}"
        ))
    })?;

    let plan = result.plan.clone();

    let burn_epochs = plan
        .impulsive_burns()
        .map(|burn| {
            burn.epoch().ok_or_else(|| {
                LeibnizError::validation("primer refinement requires fixed-epoch impulsive burns")
            })
        })
        .collect::<LeibnizResult<Vec<_>>>()?;
    let first_epoch = *burn_epochs.first().ok_or_else(|| {
        LeibnizError::validation("primer refinement requires at least two impulsive burns")
    })?;
    let last_epoch = *burn_epochs.last().ok_or_else(|| {
        LeibnizError::validation("primer refinement requires at least two impulsive burns")
    })?;
    // Extend slightly past the last burn so the final coast arc is captured.
    let t_end = last_epoch + (last_epoch - first_epoch).max(1.0) * 0.01 + 1.0;
    let t_span = [ctx.epoch, t_end];

    let analysis_spec = PrimerAnalysisSpec {
        mu: primer_analysis_mu(ctx),
        steps_per_arc: 200,
        integrator,
        unit_tol: 1e-4,
        fd_step: 1.0,
    };
    let propagation = propagate_planning_plan(
        model.as_ref(),
        &ctx.state,
        &plan,
        t_span,
        integrator,
        200,
        ctx,
    )
    .map_err(|error| {
        LeibnizError::runtime(format!("primer refinement propagation failed: {error}"))
    })?;
    require_replay_executed_every_command(
        propagation.response(),
        propagation.execution_plan(),
        "primer input",
    )?;

    let analysis = crate::dynamics::maneuvers::primer::analyze_primer(
        model.as_ref(),
        propagation.response(),
        propagation.execution_plan(),
        &analysis_spec,
    )
    .map_err(|error| {
        LeibnizError::runtime(format!("primer refinement analysis failed: {error}"))
    })?;

    if analysis.is_optimal {
        let mut confirmed = result.clone();
        confirmed.report.primer_refined = true;
        confirmed.report.diagnostics = Some(SolverDiagnostics {
            iterations: 0,
            f_evals: 0,
            termination: TerminationReason::Converged,
            constraint_violation: 0.0,
        });
        return finalize_planning_result(confirmed, ctx, constraints);
    }

    let opt_spec = PrimerOptimizationSpec {
        analysis: analysis_spec,
        max_iterations: 10,
        dv_tol: 1e-6,
        magnitude_tol: 1e-3,
        steps_per_segment: 200,
    };
    let shared_context = ctx.shared_propagation_context();

    let primer_result = crate::dynamics::maneuvers::primer::optimize_primer(
        model.as_ref(),
        &ctx.state,
        propagation.execution_plan(),
        propagation.model_t_span(),
        &opt_spec,
        &shared_context,
    )
    .map_err(|error| {
        LeibnizError::runtime(format!("primer refinement optimization failed: {error}"))
    })?;
    if !primer_result.converged || !primer_result.analysis.is_optimal {
        return Err(LeibnizError::runtime(
            "primer refinement optimization did not satisfy Lawden conditions",
        ));
    }

    let refined_delta_v = primer_result.plan.impulsive_delta_v_sum_km_s();
    if refined_delta_v > result.plan.impulsive_delta_v_sum_km_s() + 1.0e-10 {
        return Err(LeibnizError::runtime(format!(
            "primer refinement increased delta-v to {refined_delta_v} km/s"
        )));
    }

    let absolute_plan = propagation.restore_fixed_epoch_plan(&primer_result.plan)?;
    accept_primer_replacement(
        result,
        absolute_plan,
        t_end,
        primer_result.iterations,
        primer_result.analysis.violations.len() as f64,
        ctx,
        constraints,
    )
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        BALLISTIC_REPLAY_STATE_TOLERANCE, BallisticWorkReceipt, accept_primer_replacement,
        build_dynamics_model, canonical_replay_integration_segments, canonical_replay_steps,
        consider_ballistic_candidate, ensure_solver_supported, execute_coast, execute_step,
        execute_steps, finalize_planning_result, merge_steps, propagate_planning_plan,
        refine_with_primer, reserve_ballistic_downstream_work, retain_lower_total_delta_v,
        validate_result_constraints,
    };
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec, NBodyEphemerisData,
                context::StateFrame,
                perturbations::ephemeris::EphemerisProvider,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::{
                primer::propagate_plan_response,
                types::{EventCondition, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            },
        },
        environment::{
            bodies::BodyRegistryKey,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        },
        math::numerics::math::{join_state, split_pos_vel},
        mission::{
            objectives::types::{
                AltitudeOrRadius, ArrivalType, BPlaneInfo, BallisticEncounterIntent,
                BallisticHandoffAuthority, BurnTimingHint, CaptureTargetProvenance, ElementRepr,
                ElementTarget, EncounterGeometry, EncounterTarget, ManeuverObjective,
                ObjectiveConstraints, ObjectiveTreeBudget, OrbitalElement, PreparedPlanningContext,
                SelectedBallisticEncounter, SolverStrategy, StepResult, TimeWindow, TourLeg,
                TransferMetadata, TransferSearchAssessment, WaitCondition,
            },
            recipes::{
                element::{match_plane_steps, validate_target_geometry},
                registry::RecipeRegistry,
                types::{BallisticEncounterCompletion, CoastUntil, RecipeStep, StepKind},
            },
        },
        runtime::{
            errors::LeibnizError,
            units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
        },
    };

    /// Canonical two-body fixture used only to exercise primer acceptance.
    /// Executable production planning remains owned by `solve_hohmann`.
    fn canonical_hohmann_test_plan(r1: f64, r2: f64, mu: f64) -> ManeuverPlan {
        let transfer_sma = (r1 + r2) / 2.0;
        let departure_dv = (mu * (2.0 / r1 - 1.0 / transfer_sma)).sqrt() - (mu / r1).sqrt();
        let arrival_dv = (mu * (2.0 / r2 - 1.0 / transfer_sma)).sqrt() - (mu / r2).sqrt();
        let time_of_flight = std::f64::consts::PI * (transfer_sma.powi(3) / mu).sqrt();

        ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(0.0, [0.0, departure_dv, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
                time_of_flight,
                [0.0, arrival_dv, 0.0],
            )),
        ])
        .expect("canonical Hohmann test fixture should validate")
        .into_inner()
    }

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    #[test]
    fn analytical_strategy_rejects_optimizer_backed_steps_before_execution() {
        let element_step = StepKind::ElementTarget {
            targets: vec![],
            max_burns: 1,
        };
        let error = ensure_solver_supported(&element_step, SolverStrategy::Analytical)
            .expect_err("Analytical must not dispatch SQP");
        assert!(error.to_string().contains("analytical solver strategy"));

        assert!(
            ensure_solver_supported(
                &StepKind::AnalyticalHohmann {
                    target_radius: 8_000.0,
                },
                SolverStrategy::Analytical,
            )
            .is_ok()
        );
    }

    #[test]
    fn target_orbit_preserves_or_explicitly_rejects_every_singular_element_intent() {
        let mismatched = ManeuverObjective::TargetOrbit {
            targets: vec![ElementTarget::new(OrbitalElement::SemiMajorAxis, 8_000.0).unwrap()],
            repr: ElementRepr::Equinoctial,
        };
        assert!(mismatched.validate().is_err());

        let singular = [7_000.0, 0.0, 0.3, 0.4, 0.0, 0.0];
        let aop = ElementTarget::new(OrbitalElement::ArgPeriapsis, 0.8).unwrap();
        assert!(validate_target_geometry(&[aop], ElementRepr::Keplerian, &singular).is_err());
        let eccentricity = ElementTarget::new(OrbitalElement::Eccentricity, 0.2).unwrap();
        validate_target_geometry(&[aop, eccentricity], ElementRepr::Keplerian, &singular)
            .expect("a requested non-circular final orbit makes argument of periapsis defined");

        let objective = ManeuverObjective::TargetOrbit {
            targets: vec![aop, eccentricity],
            repr: ElementRepr::Keplerian,
        };
        let context = two_body_context();
        let registry = RecipeRegistry::new();
        let (recipe, _) = registry.resolve(&objective, &context).unwrap();
        let steps = recipe.decompose(&objective, &context).unwrap();
        let StepKind::ElementTarget { targets, .. } = &steps[0].kind else {
            panic!("target-orbit recipe must retain an element-target step")
        };
        assert_eq!(targets, objective_targets(&objective));
    }

    fn objective_targets(objective: &ManeuverObjective) -> &[ElementTarget] {
        match objective {
            ManeuverObjective::TargetOrbit { targets, .. } => targets,
            _ => panic!("expected target-orbit objective"),
        }
    }

    #[test]
    fn apsis_and_plane_recipes_encode_required_burn_locations() {
        let mut context = two_body_context();
        context.state = [7_000.0, 0.0, 0.0, 0.0, 7.3, 1.5];
        let objective = ManeuverObjective::SetApoapsis {
            target: AltitudeOrRadius::Radius(8_000.0),
        };
        let registry = RecipeRegistry::new();
        let (recipe, _) = registry.resolve(&objective, &context).unwrap();
        let steps = recipe.decompose(&objective, &context).unwrap();
        assert!(matches!(
            steps.first().map(|step| &step.kind),
            Some(StepKind::Coast {
                until: CoastUntil::Event(EventCondition::Periapsis, 1)
            })
        ));
        assert!(matches!(
            steps.last().map(|step| &step.kind),
            Some(StepKind::TangentialBurn { .. })
        ));

        let target_h_hat = crate::math::numerics::math::orbit_normal(0.5, 0.7);
        let plane_steps = match_plane_steps(&context, target_h_hat).unwrap();
        assert!(matches!(
            plane_steps.first().map(|step| &step.kind),
            Some(StepKind::Coast {
                until: CoastUntil::Event(EventCondition::PlaneCrossing { .. }, 1)
            })
        ));
        assert!(matches!(
            plane_steps.last().map(|step| &step.kind),
            Some(StepKind::MatchPlane { .. })
        ));
        let error = crate::mission::objectives::problems::transfer::solve_match_plane(
            &context,
            target_h_hat,
        )
        .expect_err("a direct plane burn away from the node must fail");
        assert!(error.to_string().contains("intersection"));
    }

    #[test]
    fn mga_discovery_does_not_advertise_unexecutable_planner_recipe() {
        let objective = ManeuverObjective::MultiBodyTour {
            legs: vec![TourLeg {
                body: BodyRegistryKey::from_static("mars"),
                arrival: ArrivalType::Rendezvous,
                window: TimeWindow::new(10.0, 20.0).unwrap(),
            }],
        };
        objective.validate().unwrap();
        let context = two_body_context();
        let registry = RecipeRegistry::new();
        assert!(registry.resolve(&objective, &context).is_none());
        assert!(registry.list_applicable(&objective, &context).is_empty());

        let planner_source = include_str!("planner.rs")
            .split("#[cfg(test)]")
            .next()
            .unwrap();
        let recipe_source = include_str!("../recipes/composite.rs");
        assert!(!planner_source.contains("StepKind::MgaTour"));
        assert!(!recipe_source.contains("MultiBodyTourRecipe"));
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    fn step_result(
        label: &str,
        burns: impl IntoIterator<Item = ImpulsiveBurnSpec>,
        final_epoch: f64,
    ) -> StepResult {
        let plan = ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
            .expect("step plan should validate")
            .into_inner();
        StepResult {
            label: label.to_string(),
            plan: plan.clone(),
            delta_v: plan.impulsive_delta_v_sum_km_s(),
            final_state: [0.0; 6],
            final_epoch,
            metadata: None,
        }
    }

    fn erased_environment(dynamics: ResolvedDynamicsData) -> Arc<dyn EnvironmentQuery> {
        Arc::new(ResolvedEnvironment::new(
            dynamics,
            None,
            Vec::new(),
            None,
            None,
            None,
        ))
    }

    fn cr3bp_context() -> PreparedPlanningContext {
        PreparedPlanningContext::new(
            [0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: 10.0,
            },
            crate::dynamics::dynamics::ModelSpec::Cr3bp {
                mu: ratio(0.0121505856),
                scaling: Some(crate::dynamics::dynamics::Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            0.0,
            erased_environment(ResolvedDynamicsData::Cr3bp {
                mass_ratio: ratio(0.0121505856),
                scaling: Some(crate::dynamics::dynamics::Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            }),
        )
        .expect("CR3BP planning context should be internally consistent")
    }

    fn two_body_context() -> PreparedPlanningContext {
        PreparedPlanningContext::new(
            [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: 100.0,
            },
            crate::dynamics::dynamics::ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            0.0,
            erased_environment(ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            }),
        )
        .expect("two-body planning context should be internally consistent")
    }

    fn sun_mars_nbody_context_at_epoch(epoch: f64) -> PreparedPlanningContext {
        let registry = crate::environment::bodies::BodyRegistry::default_solar_system();
        let sun = registry.get("sun").expect("Sun should exist in catalog");
        let mars = registry.get("mars").expect("Mars should exist in catalog");
        let times = Arc::<[f64]>::from(vec![0.0, 100.0]);
        let environment = ResolvedEnvironment::from_nbody_ephemeris_for_test(NBodyEphemerisData {
            reference_frame: Frame::new(
                FrameOrigin::CentralBody(BodyRegistryKey::from_static("sun")),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            ),
            central_mu: sun.mu_km3_s2,
            third_body_mus: vec![mars.mu_km3_s2],
            third_body_positions_flat: Arc::from(vec![100_000.0, 0.0, 0.0, 101_000.0, 0.0, 0.0]),
            third_body_velocities_flat: Arc::from(vec![0.0, 24.0, 0.0, 0.0, 24.0, 0.0]),
            sample_times_rel: times.clone(),
            n_third_bodies: 1,
            all_positions_flat: vec![
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100_000.0, 0.0, 0.0, 101_000.0, 0.0, 0.0,
            ],
            all_velocities_flat: vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 24.0, 0.0, 0.0, 24.0, 0.0],
            all_n_bodies: 2,
            body_ids: vec![
                BodyRegistryKey::from_static("sun"),
                BodyRegistryKey::from_static("mars"),
            ],
            body_radii: vec![sun.radius_km, mars.radius_km],
            soi_radii: vec![
                registry.soi_km("sun").expect("Sun metadata"),
                registry.soi_km("mars").expect("Mars metadata"),
            ],
            sun_body_index: Some(0),
            central_body_index: Some(0),
        })
        .expect("Sun-centered N-body test environment should resolve");
        let model = environment
            .dynamics()
            .to_model_spec()
            .expect("resolved N-body model should be derivable");

        PreparedPlanningContext::new(
            [104_000.0, 0.0, 0.0, 0.0, 28.0, 0.0],
            epoch,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 10.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: epoch,
                latest: epoch + 100.0,
            },
            model,
            epoch,
            Arc::new(environment),
        )
        .expect("Sun-centered N-body planning context should be consistent")
    }

    fn sun_mars_nbody_context() -> PreparedPlanningContext {
        sun_mars_nbody_context_at_epoch(0.0)
    }

    fn sun_mars_two_body_context() -> PreparedPlanningContext {
        let times = Arc::<[f64]>::from(vec![0.0, 100.0]);
        let sun = BodyRegistryKey::from_static("sun");
        let mars = BodyRegistryKey::from_static("mars");
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            sun.clone(),
            vec![
                (
                    sun,
                    Arc::new(
                        EphemerisProvider::new_with_state_samples(
                            Arc::from(vec![0.0; 6]),
                            Arc::from(vec![0.0; 6]),
                            times.clone(),
                        )
                        .expect("Sun ephemeris should build"),
                    ),
                ),
                (
                    mars,
                    Arc::new(
                        EphemerisProvider::new_with_state_samples(
                            Arc::from(vec![100_000.0, 0.0, 0.0, 101_000.0, 0.0, 0.0]),
                            Arc::from(vec![0.0, 24.0, 0.0, 0.0, 24.0, 0.0]),
                            times,
                        )
                        .expect("Mars ephemeris should build"),
                    ),
                ),
            ],
        )
        .expect("Sun-centered two-body test environment should resolve");
        let model = environment
            .dynamics()
            .to_model_spec()
            .expect("resolved two-body model should be derivable");

        PreparedPlanningContext::new(
            [104_000.0, 0.0, 0.0, 0.0, 28.0, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 10.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: 100.0,
            },
            model,
            0.0,
            Arc::new(environment),
        )
        .expect("Sun-centered two-body planning context should be consistent")
    }

    fn ballistic_earth_context() -> (PreparedPlanningContext, SelectedBallisticEncounter) {
        let registry = crate::environment::bodies::BodyRegistry::default_solar_system();
        let sun = registry.get("sun").expect("Sun should exist in catalog");
        let earth = registry
            .get("earth")
            .expect("Earth should exist in catalog");
        let orbit_radius: f64 = 1.496e8;
        let circular_speed = (sun.mu_km3_s2 / orbit_radius).sqrt();
        let arrival_epoch =
            0.5 * std::f64::consts::PI * (orbit_radius.powi(3) / sun.mu_km3_s2).sqrt();
        let periapsis_km = earth.radius_km + 1_000.0;
        let v_inf: f64 = 3.0;
        let periapsis_speed = (v_inf.powi(2) + 2.0 * earth.mu_km3_s2 / periapsis_km).sqrt();
        let departure_state = join_state([orbit_radius, 0.0, 0.0], [0.0, circular_speed, 0.0]);
        let arrival_state = join_state([0.0, orbit_radius, 0.0], [-circular_speed, 0.0, 0.0]);
        let body_position = [-periapsis_km, orbit_radius, 0.0];
        let body_velocity = [-circular_speed, -periapsis_speed, 0.0];
        let body_state = join_state(body_position, body_velocity);
        let known_encounter = EncounterTarget::from_hyperbolic_handoff(
            earth.key.clone(),
            arrival_epoch,
            body_state,
            arrival_state,
            earth.mu_km3_s2,
            earth.radius_km,
        )
        .expect("known tangential Earth encounter should define a B-plane");
        let EncounterGeometry::Hyperbolic { inbound_v_inf, .. } = known_encounter.geometry() else {
            panic!("known Earth encounter should be hyperbolic");
        };
        let selected = SelectedBallisticEncounter::new(
            0.0,
            BallisticEncounterIntent::new(
                earth.key.clone(),
                arrival_epoch,
                body_state,
                *inbound_v_inf,
                periapsis_km,
                earth.mu_km3_s2,
                earth.radius_km,
            )
            .expect("ballistic Earth intent should be physical"),
        )
        .expect("ballistic Earth encounter should follow departure");

        let times = Arc::<[f64]>::from(vec![0.0, arrival_epoch, arrival_epoch + 1.0]);
        let earth_positions = times
            .iter()
            .flat_map(|epoch| {
                let dt = *epoch - arrival_epoch;
                std::array::from_fn::<_, 3, _>(|index| {
                    body_position[index] + body_velocity[index] * dt
                })
            })
            .collect::<Vec<_>>();
        let earth_velocities = times.iter().flat_map(|_| body_velocity).collect::<Vec<_>>();
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            sun.key.clone(),
            vec![
                (
                    sun.key.clone(),
                    Arc::new(
                        EphemerisProvider::new_with_state_samples(
                            Arc::from(vec![0.0; 9]),
                            Arc::from(vec![0.0; 9]),
                            times.clone(),
                        )
                        .expect("Sun ephemeris should build"),
                    ),
                ),
                (
                    earth.key.clone(),
                    Arc::new(
                        EphemerisProvider::new_with_state_samples(
                            Arc::from(earth_positions),
                            Arc::from(earth_velocities),
                            times,
                        )
                        .expect("Earth ephemeris should build"),
                    ),
                ),
            ],
        )
        .expect("Sun-centered two-body environment should resolve");
        let model = environment.dynamics().to_model_spec().unwrap();
        let context = PreparedPlanningContext::new(
            departure_state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-11,
                atol: 1.0e-13,
                max_step: 86_400.0,
                min_step: 1.0e-6,
                max_steps: 100_000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: arrival_epoch + 1.0,
            },
            model,
            0.0,
            Arc::new(environment),
        )
        .expect("ballistic Earth context should be consistent");

        (context, selected)
    }

    #[test]
    fn ballistic_encounter_rejects_two_body_plans_before_search() {
        let (context, selected) = ballistic_earth_context();
        let steps = [RecipeStep::ballistic_insertion(
            selected,
            vec![ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: 10_000.0,
            }],
        )];
        let error = execute_steps(
            &crate::mission::objectives::service::ObjectivePlanner::new(),
            &steps,
            &ObjectiveConstraints::default(),
            &context,
            context.integrator,
            SolverStrategy::Auto,
        )
        .expect_err("two-body dynamics cannot execute target-body gravity");

        assert!(error.to_string().contains("requires n-body dynamics"));
    }

    #[test]
    fn ballistic_encounter_rejects_target_absent_from_nbody_force_model() {
        let (_, selected) = ballistic_earth_context();
        let context = sun_mars_nbody_context();
        let steps = [RecipeStep::ballistic_flyby(selected)];
        let error = execute_steps(
            &crate::mission::objectives::service::ObjectivePlanner::new(),
            &steps,
            &ObjectiveConstraints::default(),
            &context,
            context.integrator,
            SolverStrategy::Auto,
        )
        .expect_err("a target absent from the force model must fail closed");

        assert!(
            error
                .to_string()
                .contains("absent from the prepared n-body force model")
        );
    }

    #[test]
    fn nbody_ballistic_insertion_replays_capture_from_exact_transfer_handoff() {
        let mut context = sun_mars_nbody_context();
        context.state = [120_000.0, 20_000.0, 0.0, 0.0, 30.0, 0.0];
        let mars_key = BodyRegistryKey::from_static("mars");
        let mars = context.find_body(&mars_key).unwrap();
        let arrival_epoch = 80.0;
        let body_state = mars.state_at(arrival_epoch).unwrap();
        let body_mu = mars.mu();
        let body_radius = mars.radius_km();
        let selected = SelectedBallisticEncounter::new(
            context.epoch,
            BallisticEncounterIntent::new(
                mars_key.clone(),
                arrival_epoch,
                body_state,
                [3.0, 1.0, 0.25],
                50_000.0,
                body_mu,
                body_radius,
            )
            .unwrap(),
        )
        .unwrap();
        let target_sma = 75_000.0;
        let target = ElementTarget::new(OrbitalElement::SemiMajorAxis, target_sma).unwrap();
        let recipe = [RecipeStep::ballistic_insertion(selected, vec![target])];

        let results = execute_steps(
            &crate::mission::objectives::service::ObjectivePlanner::new(),
            &recipe,
            &ObjectiveConstraints::default(),
            &context,
            context.integrator,
            SolverStrategy::Auto,
        )
        .expect("the prepared Mars force model should execute ballistic insertion");

        assert_eq!(results.len(), 2);
        let transfer_burns = results[0].plan.impulsive_burns().collect::<Vec<_>>();
        let capture_burns = results[1].plan.impulsive_burns().collect::<Vec<_>>();
        assert_eq!(transfer_burns.len(), 1);
        assert_eq!(capture_burns.len(), 1);
        assert_eq!(capture_burns[0].epoch(), Some(arrival_epoch));
        assert!(capture_burns[0].delta_v[0] < 0.0);

        let body_at_handoff = context
            .find_body(&mars_key)
            .unwrap()
            .state_at(arrival_epoch)
            .unwrap();
        let relative_handoff = std::array::from_fn::<_, 6, _>(|index| {
            results[0].final_state[index] - body_at_handoff[index]
        });
        let (r_handoff, v_handoff) = split_pos_vel(&relative_handoff);
        let radius = crate::math::numerics::math::norm3(r_handoff);
        let incoming_speed = crate::math::numerics::math::norm3(v_handoff);
        let captured_speed = (body_mu * (2.0 / radius - 1.0 / target_sma)).sqrt();
        let expected_capture_delta_v = captured_speed - incoming_speed;
        assert!((capture_burns[0].delta_v[0] - expected_capture_delta_v).abs() <= 1.0e-10);
        assert!(crate::math::numerics::math::dot3(r_handoff, v_handoff).abs() / radius <= 1.0e-8);

        let replayed = canonical_replay_steps(&context, &results)
            .expect("the emitted transfer and capture burns should replay together");
        for (declared, replayed) in results.iter().zip(&replayed) {
            for (expected, actual) in declared.final_state.iter().zip(replayed.final_state) {
                assert!((*expected - actual).abs() <= BALLISTIC_REPLAY_STATE_TOLERANCE);
            }
        }
        super::validate_body_relative_targets(
            &context,
            &mars_key,
            replayed.last().unwrap(),
            &[target],
        )
        .expect("the replayed capture must satisfy the requested Mars-relative orbit");
    }

    #[test]
    fn ballistic_insertion_ranks_transfer_plus_capture_cost() {
        let cost_step = |label: &str, delta_v: f64| StepResult {
            label: label.to_string(),
            plan: ManeuverPlan::default(),
            delta_v,
            final_state: [0.0; 6],
            final_epoch: 0.0,
            metadata: None,
        };
        let mut best = None;
        retain_lower_total_delta_v(
            &mut best,
            vec![
                cost_step("cheap transfer", 1.0),
                cost_step("costly capture", 10.0),
            ],
        )
        .unwrap();
        retain_lower_total_delta_v(
            &mut best,
            vec![
                cost_step("costlier transfer", 2.0),
                cost_step("cheap capture", 1.0),
            ],
        )
        .unwrap();

        let (total, steps) = best.expect("one insertion candidate should be retained");
        assert_eq!(total.to_bits(), 3.0_f64.to_bits());
        assert_eq!(steps[0].label, "costlier transfer");
    }

    #[test]
    fn ballistic_downstream_preflight_rejects_large_candidate_set_before_evaluation() {
        let completion = BallisticEncounterCompletion::OrbitInsertion {
            target_elements: vec![
                ElementTarget::new(OrbitalElement::SemiMajorAxis, 10_000.0).unwrap(),
            ],
        };
        assert_eq!(
            canonical_replay_integration_segments(&[1]).unwrap(),
            3,
            "one transfer burn owns one tick and two command boundaries"
        );
        assert_eq!(
            canonical_replay_integration_segments(&[1, 5]).unwrap(),
            14,
            "separate transfer and five-command capture plans own 3 + 11 segments"
        );

        let maximum_integration_steps = 100_000;
        let capture_solver_work =
            ObjectiveTreeBudget::element_solver_work(2, 1, SolverStrategy::Auto)
                .unwrap()
                .1;
        let small = BallisticWorkReceipt::new(1, 1)
            .expect("one candidate should fit the receipt result bound");
        let reserved = reserve_ballistic_downstream_work(
            small,
            &completion,
            maximum_integration_steps,
            SolverStrategy::Auto,
        )
        .expect("one candidate should fit the shared downstream-work ceiling");
        assert_eq!(
            reserved.solver_work_units(),
            1 + 20 * maximum_integration_steps
                + capture_solver_work
                + 14 * maximum_integration_steps,
            "candidate work must include transfer replay, three direct capture propagations, combined replay, and winner replay"
        );

        let old_undercount_boundary = BallisticWorkReceipt::new(1, 1)
            .expect("one candidate should fit the receipt result bound");
        let error = reserve_ballistic_downstream_work(
            old_undercount_boundary,
            &completion,
            1_500_000,
            SolverStrategy::Auto,
        )
        .expect_err(
            "the corrected 34-segment reservation must reject work that the old eight-propagation count admitted",
        );
        assert!(
            error
                .to_string()
                .contains("aggregate ballistic encounter operation"),
            "unexpected mutation-control error: {error}"
        );

        let formerly_unbounded = BallisticWorkReceipt::new(1, 100)
            .expect("one hundred candidates fit the materialized-result bound");
        let error = reserve_ballistic_downstream_work(
            formerly_unbounded,
            &completion,
            100_000,
            SolverStrategy::Auto,
        )
        .expect_err("replay and capture work for every candidate must be rejected before the loop");
        assert!(
            error
                .to_string()
                .contains("ballistic candidate replay and capture")
        );
    }

    #[test]
    fn ballistic_ranking_skips_cheaper_constraint_failure() {
        let context = two_body_context();
        let constraints = ObjectiveConstraints {
            max_burns: Some(1),
            ..ObjectiveConstraints::default()
        };
        let cheaper = vec![step_result(
            "cheaper but infeasible",
            [
                ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0]),
                ImpulsiveBurnSpec::new(20.0, [0.0, 0.01, 0.0]),
            ],
            30.0,
        )];
        let feasible = vec![step_result(
            "more expensive and feasible",
            [ImpulsiveBurnSpec::new(10.0, [0.0, 0.05, 0.0])],
            30.0,
        )];
        let mut best = None;

        let rejected = consider_ballistic_candidate(&mut best, cheaper, &constraints, &context)
            .expect_err("the cheaper two-burn candidate must be rejected");
        assert!(matches!(rejected, LeibnizError::Validation(_)));
        consider_ballistic_candidate(&mut best, feasible, &constraints, &context)
            .expect("the more expensive feasible candidate must remain eligible");

        let (_, selected) = best.expect("one feasible candidate should win");
        assert_eq!(selected[0].label, "more expensive and feasible");
    }

    #[test]
    fn capture_targets_are_checked_against_replayed_body_relative_state() {
        let (context, selected) = ballistic_earth_context();
        let body_key = selected.intent().body();
        let body = context.find_body(body_key).unwrap();
        let epoch = selected.intent().epoch();
        let body_state = body.state_at(epoch).unwrap();
        let radius = 10_000.0_f64;
        let speed = (body.mu() / radius).sqrt();
        let relative = [radius, 0.0, 0.0, 0.0, speed, 0.0];
        let final_state = std::array::from_fn(|index| body_state[index] + relative[index]);
        let mut capture = StepResult {
            label: "replayed capture".to_string(),
            plan: ManeuverPlan::default(),
            delta_v: 0.0,
            final_state,
            final_epoch: epoch,
            metadata: None,
        };
        let targets = [ElementTarget::new(OrbitalElement::SemiMajorAxis, radius).unwrap()];

        super::validate_body_relative_targets(&context, body_key, &capture, &targets)
            .expect("the exact replayed target orbit should pass");
        capture.final_state[4] -= 0.1;
        super::validate_body_relative_targets(&context, body_key, &capture, &targets)
            .expect_err("capture target drift after canonical replay must be rejected");
    }

    #[test]
    fn final_capture_replay_rejects_body_relative_target_drift() {
        let context = sun_mars_nbody_context();
        let body_key = BodyRegistryKey::from_static("mars");
        let body = context.find_body(&body_key).unwrap();
        let body_state = body.state_at(context.epoch).unwrap();
        let relative_state =
            std::array::from_fn::<_, 6, _>(|index| context.state[index] - body_state[index]);
        let (position, velocity) = split_pos_vel(&relative_state);
        let target_sma =
            crate::dynamics::transfers::kepler::ic2par_ta(position, velocity, body.mu()).unwrap()
                [0];
        let target = ElementTarget::new(OrbitalElement::SemiMajorAxis, target_sma).unwrap();
        let capture = StepResult {
            label: "direct capture replay".to_string(),
            plan: ManeuverPlan::default(),
            delta_v: 0.0,
            final_state: context.state,
            final_epoch: context.epoch,
            metadata: Some(TransferMetadata {
                capture_target: Some(CaptureTargetProvenance {
                    body: body_key,
                    target_elements: vec![target],
                }),
                ..TransferMetadata::default()
            }),
        };
        let result = merge_steps(vec![capture], "direct capture").unwrap();

        finalize_planning_result(result.clone(), &context, &ObjectiveConstraints::default())
            .expect("an unchanged canonical replay must retain the requested capture orbit");

        let mut drifted_context = context;
        drifted_context.state[4] -= 0.1;
        let error =
            finalize_planning_result(result, &drifted_context, &ObjectiveConstraints::default())
                .expect_err(
                    "a final replay that misses the requested capture orbit must be rejected",
                );
        assert!(
            error
                .to_string()
                .contains("canonical replay residual for SemiMajorAxis"),
            "unexpected mutation-control error: {error}"
        );
    }

    #[test]
    fn finalization_rejects_ballistic_handoff_reprojection_drift() {
        let context = two_body_context();
        let mut transfer = step_result(
            "Ballistic hyperbolic encounter",
            [ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0])],
            20.0,
        );
        transfer.metadata = Some(TransferMetadata {
            b_plane: Some(BPlaneInfo {
                b_t: 1.0,
                b_r: 0.0,
                b_mag: 1.0,
                theta: 0.0,
            }),
            ballistic_handoff_authority: Some(BallisticHandoffAuthority::StepFinalState),
            ..TransferMetadata::default()
        });
        let mut canonical = canonical_replay_steps(&context, &[transfer])
            .expect("ballistic transfer fixture should replay");
        canonical[0].final_state[0] += 1.0e-3;
        let result = merge_steps(canonical, "ballistic replay drift").unwrap();
        let error = finalize_planning_result(result, &context, &ObjectiveConstraints::default())
            .expect_err("finalization must not overwrite an authoritative ballistic handoff");

        assert!(
            error
                .to_string()
                .contains("authoritative ballistic handoff changed")
        );
    }

    #[test]
    fn merge_steps_preserves_step_plan_declaration_order() {
        let first = ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]);
        let second = ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0]);

        let result = merge_steps(
            vec![
                step_result("first", vec![first.clone()], 10.0),
                step_result("second", vec![second.clone()], 20.0),
            ],
            "sequence",
        )
        .expect("planner output should validate");

        assert_eq!(
            result.plan.impulsive_burns().cloned().collect::<Vec<_>>(),
            vec![first, second]
        );
    }

    #[test]
    fn merge_steps_rejects_non_monotone_fixed_epoch_step_plan() {
        let err = merge_steps(
            vec![
                step_result(
                    "later",
                    vec![ImpulsiveBurnSpec::new(20.0, [0.0, 0.1, 0.0])],
                    20.0,
                ),
                step_result(
                    "earlier",
                    vec![ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])],
                    10.0,
                ),
            ],
            "sequence",
        )
        .expect_err("planner output should reject non-monotone fixed epochs");

        assert!(err.to_string().contains("out of order"));
    }

    #[test]
    fn at_event_accepts_fixed_epoch_burn_after_authoritative_event_coast() {
        let context = sun_mars_nbody_context_at_epoch(0.0);
        let event_coast = StepResult {
            label: "Coast to Apoapsis".to_string(),
            plan: ManeuverPlan::default(),
            delta_v: 0.0,
            final_state: context.state,
            final_epoch: 10.0,
            metadata: None,
        };
        let burn = step_result(
            "Burn at apoapsis",
            [ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0])],
            10.0,
        );
        let merged = merge_steps(vec![event_coast.clone(), burn.clone()], "event timing")
            .expect("event-coast recipe result should merge");
        let constraints = ObjectiveConstraints {
            burn_timing: BurnTimingHint::AtEvent(EventCondition::Apoapsis),
            ..ObjectiveConstraints::default()
        };

        validate_result_constraints(&merged.plan, &[event_coast, burn], &constraints, &context)
            .expect("a fixed-epoch burn at the coasted event must retain AtEvent semantics");
    }

    #[test]
    fn constraint_failure_rejects_result_atomically_without_plan_or_report_divergence() {
        let context = two_body_context();
        let result = merge_steps(
            vec![step_result(
                "two-burn candidate",
                vec![
                    ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0]),
                    ImpulsiveBurnSpec::new(20.0, [0.0, 0.02, 0.0]),
                ],
                30.0,
            )],
            "constraint regression",
        )
        .expect("candidate result should assemble before postcondition checks");
        let original_plan = result.plan.clone();
        let original_steps = result.report.steps_completed.clone();

        let failures = [
            ObjectiveConstraints {
                max_burns: Some(1),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                max_total_dv_km_s: Some(0.01),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                time_window: Some(TimeWindow::new(0.0, 15.0).unwrap()),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                burn_timing: BurnTimingHint::NearEpoch {
                    epoch: 10.0,
                    tolerance_s: 0.1,
                },
                ..ObjectiveConstraints::default()
            },
        ];

        for constraints in failures {
            finalize_planning_result(result.clone(), &context, &constraints)
                .expect_err("an unsatisfied planning constraint must reject the whole result");
        }

        assert_eq!(result.plan, original_plan);
        assert_eq!(result.report.steps_completed.len(), original_steps.len());
        assert_eq!(
            result.report.steps_completed[0].plan,
            original_steps[0].plan
        );
        assert!(!result.report.converged);
    }

    #[test]
    fn accepted_plan_replay_matches_steps_report_and_final_state() {
        let context = two_body_context();
        let declared_step = step_result(
            "canonical replay",
            vec![
                ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0]),
                ImpulsiveBurnSpec::new(20.0, [0.0, -0.005, 0.0]),
            ],
            30.0,
        );
        assert_eq!(declared_step.final_state, [0.0; 6]);
        let accepted = finalize_planning_result(
            merge_steps(vec![declared_step], "canonical replay").unwrap(),
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect("a feasible candidate should be rebuilt from canonical execution");

        assert!(accepted.report.converged);
        assert_eq!(accepted.report.steps_completed.len(), 1);
        let replayed_step = &accepted.report.steps_completed[0];
        assert_eq!(replayed_step.plan, accepted.plan);
        assert_eq!(
            replayed_step.delta_v,
            accepted.plan.impulsive_delta_v_sum_km_s()
        );

        let model = build_dynamics_model(&context).unwrap();
        let response = propagate_plan_response(
            model.as_ref(),
            &context.state,
            &accepted.plan,
            [context.epoch, replayed_step.final_epoch],
            context.integrator,
            200,
            &context.shared_propagation_context(),
        )
        .expect("independent canonical execution should succeed");
        let final_state = response.trajectory.final_state().unwrap();
        let (position, velocity) = final_state.translational_components().unwrap();
        assert_eq!(
            replayed_step.final_state,
            [
                position[0],
                position[1],
                position[2],
                velocity[0],
                velocity[1],
                velocity[2],
            ]
        );
        assert_ne!(replayed_step.final_state, [0.0; 6]);
    }

    #[test]
    fn planning_replay_normalizes_nonzero_epoch_to_prepared_model_time() {
        let epoch = 1_000_000.0;
        let context = sun_mars_nbody_context_at_epoch(epoch);
        let absolute_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(epoch + 50.0, [0.0; 3]),
        )])
        .unwrap()
        .into_inner();
        let model = build_dynamics_model(&context).unwrap();

        let normalized = propagate_planning_plan(
            model.as_ref(),
            &context.state,
            &absolute_plan,
            [epoch, epoch + 100.0],
            context.integrator,
            100,
            &context,
        )
        .expect("planning execution should normalize onto prepared N-body model time");
        assert_eq!(normalized.model_t_span(), [0.0, 100.0]);
        assert_eq!(
            normalized
                .execution_plan()
                .impulsive_burns()
                .next()
                .and_then(ImpulsiveBurnSpec::epoch),
            Some(50.0)
        );
        let outcome = normalized
            .response()
            .maneuver_report
            .as_ref()
            .and_then(|report| report.outcomes.first())
            .expect("normalized burn should have an execution outcome");
        assert!(outcome.is_executed());
        assert_eq!(outcome.executed_epoch_et, Some(50.0));

        let relative_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(50.0, [0.0; 3]),
        )])
        .unwrap()
        .into_inner();
        let reference = propagate_plan_response(
            model.as_ref(),
            &context.state,
            &relative_plan,
            [0.0, 100.0],
            context.integrator,
            100,
            &context.shared_propagation_context(),
        )
        .expect("direct model-time reference should succeed");
        assert_eq!(
            normalized.response().trajectory.times(),
            reference.trajectory.times()
        );
        assert_eq!(
            normalized.response().trajectory.final_state().unwrap(),
            reference.trajectory.final_state().unwrap()
        );
    }

    #[test]
    fn primer_replacement_rejects_capture_checkpoint_before_follow_up_objective() {
        let context = two_body_context();
        let mut capture = step_result(
            "capture",
            [ImpulsiveBurnSpec::new(10.0, [0.0, 0.02, 0.0])],
            15.0,
        );
        capture.metadata = Some(TransferMetadata {
            capture_target: Some(CaptureTargetProvenance {
                body: BodyRegistryKey::from_static("moon"),
                target_elements: vec![
                    ElementTarget::new(OrbitalElement::SemiMajorAxis, 10_000.0)
                        .expect("capture target should validate"),
                ],
            }),
            ..TransferMetadata::default()
        });
        let follow_up = step_result(
            "follow-up objective",
            [ImpulsiveBurnSpec::new(20.0, [0.0, -0.01, 0.0])],
            30.0,
        );
        let source = merge_steps(
            vec![capture, follow_up],
            "capture followed by another objective",
        )
        .expect("source sequence should assemble");
        let replacement = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(20.0, [0.0, -0.01, 0.0])),
        ])
        .expect("replacement plan should validate")
        .into_inner();

        let error = accept_primer_replacement(
            &source,
            replacement,
            30.0,
            1,
            0.0,
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect_err("primer replacement must not erase an intermediate capture checkpoint");

        assert!(
            error
                .to_string()
                .contains("intermediate or multiple capture checkpoints"),
            "unexpected mutation-control error: {error}"
        );
    }

    #[test]
    fn primer_replacement_rejects_ballistic_handoff_without_typed_intermediate_checkpoint() {
        let context = two_body_context();
        let mut handoff = step_result(
            "ballistic handoff",
            [ImpulsiveBurnSpec::new(10.0, [0.0, 0.02, 0.0])],
            15.0,
        );
        handoff.metadata = Some(TransferMetadata {
            ballistic_handoff_authority: Some(BallisticHandoffAuthority::StepFinalState),
            search_assessment: Some(TransferSearchAssessment::BoundedDeterministicBallistic),
            ..TransferMetadata::default()
        });
        let capture = step_result(
            "terminal capture",
            [ImpulsiveBurnSpec::new(20.0, [0.0, -0.01, 0.0])],
            30.0,
        );
        let source = merge_steps(vec![handoff, capture], "ballistic insertion")
            .expect("source ballistic insertion should assemble");

        let error = accept_primer_replacement(
            &source,
            source.plan.clone(),
            30.0,
            1,
            0.0,
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect_err("primer replacement must retain a typed intermediate handoff checkpoint");

        assert!(
            error
                .to_string()
                .contains("cannot collapse an authoritative ballistic handoff"),
            "unexpected mutation-control error: {error}"
        );
    }

    #[test]
    fn primer_replacement_preserves_only_revalidated_terminal_capture_provenance() {
        let context = sun_mars_two_body_context();
        let mars = BodyRegistryKey::from_static("mars");
        let departure = ImpulsiveBurnSpec::new(0.0, [0.0; 3]);
        let insertion = ImpulsiveBurnSpec::new(10.0, [0.0; 3]);
        let replacement = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(departure.clone()),
            ManeuverCommand::Impulsive(insertion.clone()),
        ])
        .expect("replacement plan should validate")
        .into_inner();

        let mut source_steps = canonical_replay_steps(
            &context,
            &[
                step_result("pre-refinement transfer", [departure], 10.0),
                step_result("terminal capture", [insertion], 20.0),
            ],
        )
        .expect("source transfer and capture should replay");
        let terminal = source_steps
            .last()
            .expect("source capture step must be present");
        let body_state = context
            .find_body(&mars)
            .expect("Mars should remain prepared")
            .state_at(terminal.final_epoch)
            .expect("Mars state should cover the terminal epoch");
        let relative_state =
            std::array::from_fn::<_, 6, _>(|index| terminal.final_state[index] - body_state[index]);
        let (relative_position, relative_velocity) = split_pos_vel(&relative_state);
        let eccentricity = crate::dynamics::transfers::kepler::ic2par_ta(
            relative_position,
            relative_velocity,
            context
                .find_body(&mars)
                .expect("Mars should remain prepared")
                .mu(),
        )
        .expect("terminal Mars-relative state should define osculating elements")[1];
        let capture_target = CaptureTargetProvenance {
            body: mars,
            target_elements: vec![
                ElementTarget::new(OrbitalElement::Eccentricity, eccentricity)
                    .expect("replayed eccentricity should be a valid target"),
            ],
        };

        source_steps[0].metadata = Some(TransferMetadata {
            v_inf_departure: Some([1.0, 2.0, 3.0]),
            c3_departure: Some(14.0),
            b_plane: Some(BPlaneInfo {
                b_t: 1.0,
                b_r: 0.0,
                b_mag: 1.0,
                theta: 0.0,
            }),
            search_assessment: Some(TransferSearchAssessment::BoundedDeterministicBallistic),
            ..TransferMetadata::default()
        });
        source_steps[1].metadata = Some(TransferMetadata {
            v_inf_arrival: Some([4.0, 5.0, 6.0]),
            v_inf_arrival_mag: Some(77.0_f64.sqrt()),
            b_plane: Some(BPlaneInfo {
                b_t: 2.0,
                b_r: 0.0,
                b_mag: 2.0,
                theta: 0.0,
            }),
            capture_target: Some(capture_target.clone()),
            ..TransferMetadata::default()
        });
        let source = merge_steps(source_steps, "ballistic insertion")
            .expect("source ballistic insertion should assemble");

        let rebuilt = accept_primer_replacement(
            &source,
            replacement,
            20.0,
            2,
            0.0,
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect("one terminal capture checkpoint should survive primer replacement");
        let metadata = rebuilt.report.steps_completed[0]
            .metadata
            .as_ref()
            .expect("replacement should retain terminal capture provenance");

        assert_eq!(
            metadata,
            &TransferMetadata {
                capture_target: Some(capture_target),
                ..TransferMetadata::default()
            },
            "collapsed replacement must not project stale transfer geometry or search provenance"
        );
    }

    #[test]
    fn primer_refinement_failure_propagates_and_success_rebuilds_every_projection() {
        let mut context = two_body_context();
        let one_burn = merge_steps(
            vec![step_result(
                "one burn",
                vec![ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0])],
                20.0,
            )],
            "one burn",
        )
        .unwrap();
        let error = refine_with_primer(
            &one_burn,
            &context,
            context.integrator,
            &ObjectiveConstraints::default(),
        )
        .expect_err("requested refinement must expose an unsatisfied prerequisite");
        assert!(error.to_string().contains("at least two impulsive burns"));

        let source = merge_steps(
            vec![step_result(
                "source",
                vec![
                    ImpulsiveBurnSpec::new(10.0, [0.0, 0.02, 0.0]),
                    ImpulsiveBurnSpec::new(20.0, [0.0, -0.02, 0.0]),
                ],
                30.0,
            )],
            "replacement assembly",
        )
        .unwrap();
        let replacement = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(20.0, [0.0, -0.01, 0.0])),
        ])
        .unwrap()
        .into_inner();
        let rebuilt = accept_primer_replacement(
            &source,
            replacement.clone(),
            30.0,
            3,
            0.0,
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect("an accepted replacement should be one canonical unit of work");
        assert_eq!(rebuilt.plan, replacement);
        assert_eq!(rebuilt.report.steps_completed.len(), 1);
        assert_eq!(rebuilt.report.steps_completed[0].plan, rebuilt.plan);
        assert_eq!(
            rebuilt.report.steps_completed[0].delta_v,
            rebuilt.plan.impulsive_delta_v_sum_km_s()
        );
        assert_ne!(rebuilt.report.steps_completed[0].final_state, context.state);
        assert!(rebuilt.report.converged);
        assert!(rebuilt.report.primer_refined);
        let diagnostics = rebuilt.report.diagnostics.as_ref().unwrap();
        assert_eq!(diagnostics.iterations, 3);
        assert_eq!(
            diagnostics.termination,
            crate::math::optimization::TerminationReason::Converged
        );

        let r1 = 6_578.0;
        let r2 = 42_164.0;
        context.state = [r1, 0.0, 0.0, 0.0, (context.mu() / r1).sqrt(), 0.0];
        let hohmann = canonical_hohmann_test_plan(r1, r2, context.mu());
        let final_epoch = hohmann
            .impulsive_burns()
            .last()
            .and_then(ImpulsiveBurnSpec::epoch)
            .unwrap();
        let candidate = merge_steps(
            vec![StepResult::from_plan(
                "optimal Hohmann",
                hohmann,
                [0.0; 6],
                final_epoch,
                None,
            )],
            "optimal Hohmann",
        )
        .unwrap();
        let confirmed = refine_with_primer(
            &candidate,
            &context,
            context.integrator,
            &ObjectiveConstraints::default(),
        )
        .expect("a known optimal transfer should be confirmed and replayed");
        assert!(confirmed.report.primer_refined);
        assert!(confirmed.report.converged);
        assert_ne!(confirmed.report.steps_completed[0].final_state, [0.0; 6]);
    }

    #[test]
    fn build_dynamics_model_preserves_cr3bp_family_semantics() {
        let model = build_dynamics_model(&cr3bp_context())
            .expect("CR3BP planning should keep canonical CR3BP dynamics");

        assert!(matches!(model.context().frame, StateFrame::Cr3bpRotating));
    }

    #[test]
    fn nominal_scenario_centered_nbody_context_keeps_sun_identity() {
        let context = sun_mars_nbody_context();
        let sun = BodyRegistryKey::from_static("sun");

        assert_eq!(
            context.reference_frame(),
            Some(&Frame::new(
                FrameOrigin::CentralBody(sun.clone()),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            ))
        );
        assert_eq!(context.environment().central_body_id(), Some(&sun));
        assert_eq!(
            context
                .environment()
                .nbody_ephemeris()
                .unwrap()
                .central_body_id()
                .unwrap(),
            &sun
        );
        match context.model_spec() {
            ModelSpec::NBody { central_mu, .. } => assert_eq!(*central_mu, context.mu()),
            _ => panic!("nominal N-body context lost model identity"),
        }
        let model = crate::mission::objectives::problems::transfer::nbody::require_nbody_model(
            &context,
            0.0,
            100.0,
            "nominal N-body planning",
        )
        .expect("nominal scenario-centered N-body model should build");
        match model.inherent_model_spec() {
            ModelSpec::NBody { central_mu, .. } => assert_eq!(central_mu, context.mu()),
            _ => panic!("nominal N-body runtime lost model identity"),
        }
        assert_eq!(
            crate::dynamics::dynamics::DynamicsModel::context(&model).frame,
            StateFrame::InertialCartesian(InertialAxes::EclipJ2000)
        );
        let dispatched = build_dynamics_model(&context)
            .expect("generic planning dispatch should preserve N-body axes");
        assert_eq!(
            dispatched.context().frame,
            StateFrame::InertialCartesian(InertialAxes::EclipJ2000)
        );
    }

    #[test]
    fn orbit_insertion_capture_recenters_sun_nbody_context_on_mars() {
        let context = sun_mars_nbody_context();
        let mars = BodyRegistryKey::from_static("mars");
        let sun = BodyRegistryKey::from_static("sun");
        let centered = context
            .centered_on_body(&mars)
            .expect("OrbitInsertion capture must prepare Mars-centered dynamics");

        assert_eq!(centered.state, [4_000.0, 0.0, 0.0, 0.0, 4.0, 0.0]);
        assert_eq!(
            centered.reference_frame(),
            Some(&Frame::new(
                FrameOrigin::CentralBody(mars.clone()),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            ))
        );
        assert_eq!(centered.environment().central_body_id(), Some(&mars));
        let ephemeris = centered.environment().nbody_ephemeris().unwrap();
        assert_eq!(ephemeris.central_body_id().unwrap(), &mars);
        assert_eq!(ephemeris.central_mu, centered.mu());
        assert_eq!(ephemeris.third_body_mus, vec![context.mu()]);
        assert_eq!(ephemeris.body_ids[ephemeris.sun_body_index.unwrap()], sun);
        match centered.model_spec() {
            ModelSpec::NBody {
                central_mu, mus, ..
            } => {
                assert_eq!(*central_mu, centered.mu());
                assert_eq!(mus, &vec![context.mu()]);
            }
            _ => panic!("centered OrbitInsertion context lost N-body identity"),
        }

        let model = crate::mission::objectives::problems::transfer::nbody::require_nbody_model(
            &centered,
            0.0,
            100.0,
            "OrbitInsertion capture",
        )
        .expect("Mars-centered OrbitInsertion N-body runtime should build");
        match model.inherent_model_spec() {
            ModelSpec::NBody {
                central_mu, mus, ..
            } => {
                assert_eq!(central_mu, centered.mu());
                assert_eq!(mus, vec![context.mu()]);
            }
            _ => panic!("centered OrbitInsertion runtime lost N-body identity"),
        }
        assert_eq!(
            crate::dynamics::dynamics::DynamicsModel::context(&model).frame,
            StateFrame::InertialCartesian(InertialAxes::EclipJ2000)
        );
        let dispatched = build_dynamics_model(&centered)
            .expect("centered planning dispatch should preserve N-body axes");
        assert_eq!(
            dispatched.context().frame,
            StateFrame::InertialCartesian(InertialAxes::EclipJ2000)
        );
    }

    #[test]
    fn orbit_insertion_capture_recenters_two_body_environment_on_mars() {
        let context = sun_mars_two_body_context();
        let mars = BodyRegistryKey::from_static("mars");
        let sun = BodyRegistryKey::from_static("sun");
        let centered = context
            .centered_on_body(&mars)
            .expect("two-body OrbitInsertion capture must prepare Mars-centered dynamics");
        let mars_mu = crate::environment::bodies::BodyRegistry::default_solar_system()
            .get("mars")
            .unwrap()
            .mu_km3_s2;

        assert_eq!(centered.state, [4_000.0, 0.0, 0.0, 0.0, 4.0, 0.0]);
        assert_eq!(centered.mu(), mars_mu);
        assert_eq!(centered.environment().central_body_id(), Some(&mars));
        assert_eq!(
            centered.central_body_radius(),
            centered
                .environment()
                .resolved_body(&mars)
                .map(|body| body.radius_km)
        );
        match centered.model_spec() {
            ModelSpec::TwoBody { mu } => assert_eq!(mu.raw(), mars_mu),
            _ => panic!("centered capture lost two-body model identity"),
        }
        match centered.environment().dynamics() {
            ResolvedDynamicsData::TwoBody { mu } => assert_eq!(mu.raw(), mars_mu),
            _ => panic!("centered capture environment lost two-body identity"),
        }
        assert_eq!(
            centered
                .environment()
                .body_provider(&mars)
                .unwrap()
                .try_state_at(100.0)
                .unwrap(),
            [0.0; 6]
        );
        assert_eq!(
            centered
                .environment()
                .body_provider(&sun)
                .unwrap()
                .try_state_at(100.0)
                .unwrap(),
            [-101_000.0, 0.0, 0.0, 0.0, -24.0, 0.0]
        );

        let shared = centered.shared_propagation_context();
        match shared.model_spec() {
            ModelSpec::TwoBody { mu } => assert_eq!(mu.raw(), mars_mu),
            _ => panic!("shared propagation lost centered two-body model"),
        }
        assert_eq!(shared.environment_arc().central_body_id(), Some(&mars));
    }

    #[test]
    fn target_centered_two_body_model_rejects_incomplete_target_coverage() {
        let sun = BodyRegistryKey::from_static("sun");
        let mars = BodyRegistryKey::from_static("mars");
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            sun.clone(),
            vec![
                (
                    sun,
                    Arc::new(
                        EphemerisProvider::new(
                            Arc::from(vec![0.0; 6]),
                            Arc::from(vec![0.0, 100.0]),
                        )
                        .unwrap(),
                    ),
                ),
                (
                    mars.clone(),
                    Arc::new(
                        EphemerisProvider::new(
                            Arc::from(vec![100_000.0, 0.0, 0.0, 100_500.0, 0.0, 0.0]),
                            Arc::from(vec![0.0, 50.0]),
                        )
                        .unwrap(),
                    ),
                ),
            ],
        )
        .unwrap();
        let model = environment.dynamics().to_model_spec().unwrap();
        let context = PreparedPlanningContext::new(
            [104_000.0, 0.0, 0.0, 0.0, 4.0, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 10.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: 100.0,
            },
            model,
            0.0,
            Arc::new(environment),
        )
        .unwrap();

        let error = context
            .centered_on_body(&mars)
            .expect_err("target-centred model must cover every prepared provider");

        assert!(
            error
                .to_string()
                .contains("outside target 'mars' ephemeris coverage")
        );
    }

    #[test]
    fn planning_context_rejects_missing_nbody_runtime_instead_of_falling_back() {
        let err = PreparedPlanningContext::new(
            [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            TimeWindow {
                earliest: 0.0,
                latest: 60.0,
            },
            crate::dynamics::dynamics::ModelSpec::NBody {
                central_mu: 398600.4418,
                mus: Vec::new(),
                positions: Arc::from(Vec::<f64>::new()),
                velocities: Arc::from(Vec::<f64>::new()),
                sample_times: Arc::from(vec![0.0, 60.0]),
            },
            0.0,
            erased_environment(ResolvedDynamicsData::TwoBody {
                mu: grav(398600.4418),
            }),
        )
        .expect_err("missing n-body runtime should fail instead of falling back to two-body");

        assert!(err.to_string().contains("n-body"));
    }

    #[test]
    fn nbody_event_coast_rejects_ephemeris_coverage_gap() {
        let mut context = sun_mars_nbody_context();
        context.planning_window.latest = 200.0;

        let error = execute_coast(
            &CoastUntil::Event(EventCondition::Periapsis, 1),
            &context,
            context.integrator,
        )
        .expect_err("event coast must not extrapolate the prepared N-body ephemeris");

        assert!(error.to_string().contains("entire requested interval"));
    }

    #[test]
    fn cr3bp_lambert_steps_are_rejected_instead_of_using_two_body_fallback() {
        let planner = crate::mission::objectives::service::ObjectivePlanner::new();
        let err = execute_step(
            &planner,
            &RecipeStep {
                kind: StepKind::LambertArc {
                    selected_encounter: crate::mission::objectives::types::SelectedEncounter::new(
                        0.0,
                        crate::mission::objectives::types::EncounterTarget::rendezvous(
                            BodyRegistryKey::from_static("secondary"),
                            1.0,
                            [0.9, 0.0, 0.05, 0.0, 0.0, 0.0],
                        )
                        .unwrap(),
                    )
                    .unwrap(),
                    max_revolutions: 0,
                    prograde: true,
                },
            },
            &ObjectiveConstraints::default(),
            &cr3bp_context(),
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            SolverStrategy::Auto,
        )
        .expect_err("CR3BP Lambert planning should reject two-body fallback execution");

        assert!(err.to_string().to_ascii_lowercase().contains("cr3bp"));
    }

    #[test]
    fn sequence_objectives_are_expanded_through_recipe_decomposition() {
        let planner = crate::mission::objectives::service::ObjectivePlanner::new();
        let context = two_body_context();
        let objective = crate::mission::objectives::types::ManeuverObjective::Sequence {
            objectives: vec![
                crate::mission::objectives::types::ManeuverObjective::WaitFor {
                    condition: WaitCondition::Duration(10.0),
                },
                crate::mission::objectives::types::ManeuverObjective::WaitFor {
                    condition: WaitCondition::Duration(20.0),
                },
            ],
        };

        let result = planner
            .plan(
                &objective,
                &ObjectiveConstraints::default(),
                SolverStrategy::Auto,
                &context,
            )
            .expect("sequence objective should plan through recipe decomposition");

        assert_eq!(result.report.recipe_used, "Sequence");
        assert_eq!(result.report.steps_completed.len(), 2);
        assert!((result.report.steps_completed[0].final_epoch - 10.0).abs() < 1e-9);
        assert!((result.report.steps_completed[1].final_epoch - 30.0).abs() < 1e-9);
    }
}
