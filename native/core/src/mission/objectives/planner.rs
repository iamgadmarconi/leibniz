use super::{
    coast::coast_to_event,
    problems::{
        element::{solve_element_targeting, solve_element_targeting_with_primer_loop},
        transfer::{
            solve_bielliptic, solve_capture_and_circularize, solve_circularize, solve_escape,
            solve_hohmann, solve_hyperbolic_capture, solve_lambert_arc, solve_match_plane,
            solve_multi_burn_insertion, solve_plane_change, solve_tangential_burn,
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
    dynamics::maneuvers::types::{ManeuverCommand, ManeuverPlan},
    math::numerics::math::{join_state, position, split_pos_vel},
    mission::objectives::types::{
        DynamicsMode, ObjectiveConstraints, PlanningContext, PlanningResult, SolverStrategy,
        StepResult,
    },
    mission::recipes::types::{CoastUntil, RecipeStep, StepKind},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Execute a sequence of recipe steps, threading state between them.
pub(crate) fn execute_steps(
    planner: &ObjectivePlanner,
    steps: &[RecipeStep],
    constraints: &ObjectiveConstraints,
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
    let mut results = Vec::new();
    let mut current_ctx = ctx.clone();

    for step in steps {
        let step_results = execute_step(
            planner,
            step,
            constraints,
            &current_ctx,
            integrator,
            strategy,
        )?;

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
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<Vec<StepResult>> {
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

        StepKind::AnalyticalPlaneChange {
            delta_inclination_rad,
        } => Ok(vec![solve_plane_change(ctx, *delta_inclination_rad)?]),

        StepKind::MatchPlane { target_h_hat } => Ok(vec![solve_match_plane(ctx, *target_h_hat)?]),

        StepKind::TangentialBurn { target_sma } => {
            Ok(vec![solve_tangential_burn(ctx, *target_sma)?])
        }

        StepKind::CircularizeBurn => Ok(vec![solve_circularize(ctx)?]),

        StepKind::LambertArc {
            target_position,
            target_velocity,
            tof_bounds,
            max_revolutions,
            prograde,
        } => {
            let target_pos = target_position.ok_or_else(|| {
                LeibnizError::validation("Lambert arc requires a target position")
            })?;
            // Estimate TOF from Hohmann transfer geometry, clamped to bounds
            let r1 = crate::math::numerics::math::norm3(position(&ctx.state));
            let r2 = crate::math::numerics::math::norm3(target_pos);
            let a_t = (r1 + r2) / 2.0;
            let hohmann_tof = std::f64::consts::PI * (a_t.powi(3) / ctx.mu).sqrt();
            let tof = hohmann_tof.clamp(tof_bounds[0], tof_bounds[1]);
            Ok(vec![solve_lambert_arc(
                ctx,
                target_pos,
                *target_velocity,
                tof,
                *max_revolutions,
                *prograde,
            )?])
        }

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
            v_inf: _,
            target_elements,
            body,
        } => {
            // When a target body is specified, convert to body-relative
            // coordinates and switch to the body's mu for capture solving.
            if let Some(body_name) = body {
                let body_table = ctx.find_body(body_name).ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "Capture body '{}' not found in ephemerides",
                        body_name
                    ))
                })?;

                let body_mu = body_table.mu();
                let body_state = body_table.state_at(ctx.epoch);

                // Convert spacecraft state to body-relative
                let rel_state = [
                    ctx.state[0] - body_state[0],
                    ctx.state[1] - body_state[1],
                    ctx.state[2] - body_state[2],
                    ctx.state[3] - body_state[3],
                    ctx.state[4] - body_state[4],
                    ctx.state[5] - body_state[5],
                ];

                let mut capture_ctx = ctx.clone();
                capture_ctx.state = rel_state;
                capture_ctx.mu = body_mu;
                capture_ctx.dynamics_mode = match ctx.dynamics_mode {
                    DynamicsMode::NBody => DynamicsMode::NBody,
                    _ => DynamicsMode::TwoBody { mu: body_mu },
                };

                // Use analytical capture for hyperbolic approach, NLP for bound orbits
                let (r_rel, v_rel) = split_pos_vel(&capture_ctx.state);
                let r_rel_mag = crate::math::numerics::math::norm3(r_rel);
                let v_rel_mag = crate::math::numerics::math::norm3(v_rel);
                let energy = v_rel_mag.powi(2) / 2.0 - body_mu / r_rel_mag;

                let sma_target = target_elements.iter().find_map(|t| {
                    if t.element == crate::mission::objectives::types::OrbitalElement::SemiMajorAxis
                    {
                        Some(t.value)
                    } else {
                        None
                    }
                });

                let mut result = if energy > 0.0 {
                    // Hyperbolic approach: select insertion strategy based on targets.
                    let has_ecc = target_elements.iter().any(|t| {
                        t.element == crate::mission::objectives::types::OrbitalElement::Eccentricity
                    });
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
                            t.element
                                != crate::mission::objectives::types::OrbitalElement::SemiMajorAxis
                        })
                        .copied()
                        .collect();

                    if !angular_targets.is_empty() {
                        let mut phase2_ctx = capture_ctx;
                        phase2_ctx.state = capture_result.final_state;
                        phase2_ctx.epoch = capture_result.final_epoch;
                        let refine = solve_element_targeting(
                            &phase2_ctx,
                            &angular_targets,
                            2,
                            integrator,
                            strategy,
                        )?;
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
                let body_state_final = body_table.state_at(result.final_epoch);
                result.final_state = [
                    result.final_state[0] + body_state_final[0],
                    result.final_state[1] + body_state_final[1],
                    result.final_state[2] + body_state_final[2],
                    result.final_state[3] + body_state_final[3],
                    result.final_state[4] + body_state_final[4],
                    result.final_state[5] + body_state_final[5],
                ];

                Ok(vec![result])
            } else {
                // Generic capture (no body switch) — same frame/mu
                Ok(vec![solve_element_targeting(
                    ctx,
                    target_elements,
                    2,
                    integrator,
                    strategy,
                )?])
            }
        }

        StepKind::MgaTour { .. } => {
            // MGA tour planning is expected to execute through the transfer
            // service boundary. The planner-side wiring has not landed yet.
            Err(LeibnizError::validation(
                "MGA tour objectives are not yet wired to the transfer service boundary",
            ))
        }

        StepKind::Sequence { objectives } => {
            execute_sequence_objectives(planner, objectives, constraints, ctx, strategy)
        }

        StepKind::Scan {
            variable: _,
            bounds: _,
            resolution: _,
        } => {
            // Scan steps are informational for the planner. In the current
            // implementation, the Lambert arc step that follows handles the
            // actual optimization. Return a no-op result.
            Ok(vec![StepResult {
                label: step.label.clone(),
                plan: ManeuverPlan::default(),
                delta_v: 0.0,
                final_state: ctx.state,
                final_epoch: ctx.epoch,
                metadata: None,
            }])
        }
    }
}

fn execute_sequence_objectives(
    planner: &ObjectivePlanner,
    objectives: &[crate::mission::objectives::types::ManeuverObjective],
    constraints: &ObjectiveConstraints,
    ctx: &PlanningContext,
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

fn ensure_step_supported(ctx: &PlanningContext, step: &StepKind) -> LeibnizResult<()> {
    if matches!(ctx.dynamics_mode, DynamicsMode::Cr3bp { .. })
        && !matches!(
            step,
            StepKind::Coast { .. }
                | StepKind::Scan { .. }
                | StepKind::MgaTour { .. }
                | StepKind::Sequence { .. }
        )
    {
        return Err(LeibnizError::validation(
            "CR3BP objective planning does not support translational orbit-targeting or transfer steps",
        ));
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
    ctx: &PlanningContext,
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
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    use crate::dynamics::transfers::kepler::propagate_kep;

    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } => Ok(propagate_kep(r, v, dt, ctx.mu)),
        DynamicsMode::Cr3bp { .. } => {
            let model = build_dynamics_model(ctx)?;
            propagate_with_model(model.as_ref(), r, v, dt, integrator)
        }
        DynamicsMode::NBody => {
            let model = ctx
                .build_nbody_model(ctx.epoch, ctx.epoch + dt)?
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "n-body coast propagation requires prepared n-body runtime",
                    )
                })?;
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
    let idx = (n - 1) * dim;
    Ok((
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
    ))
}

/// Build a dynamics model from the planning context.
pub(crate) fn build_dynamics_model(
    ctx: &PlanningContext,
) -> LeibnizResult<Box<dyn PropagationDynamics + Sync>> {
    let model_spec = match (&ctx.dynamics_mode, ctx.model_spec()) {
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

    ModelFactory::build_sync(&model_spec)
}

pub(crate) fn primer_analysis_mu(ctx: &PlanningContext) -> Option<f64> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } => Some(ctx.mu),
        DynamicsMode::Cr3bp { .. } | DynamicsMode::NBody => None,
    }
}

fn retarget_step_plan_vnb_origins(result: &mut StepResult, body_name: &str) -> LeibnizResult<()> {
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
                    crate::dynamics::maneuvers::types::FrameOriginRef::Body(body_name.to_string());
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
    let mut all_commands = Vec::new();

    for step in &steps {
        all_commands.extend(step.plan.commands().iter().cloned());
    }

    let converged = !all_commands.is_empty() || steps.iter().all(|s| s.delta_v == 0.0);
    let plan = ManeuverPlan::new(all_commands)?.into_inner();

    Ok(PlanningResult {
        plan,
        report: crate::mission::objectives::types::PlanningReport {
            converged,
            recipe_used: recipe_name.to_string(),
            steps_completed: steps,
            diagnostics: None,
            primer_refined: false,
            element_targets: None,
            capture_body: None,
        },
    })
}

/// Refine a plan using primer vector theory.
///
/// First propagates the trajectory and runs primer analysis to check Lawden
/// optimality conditions. If the trajectory is already optimal, marks it as
/// refined (confirmed). If violations exist, runs iterative primer
/// optimization and accepts the result only if delta-v does not increase.
///
/// Returns the original result unchanged when there are fewer than 2 burns
/// or when primer analysis/optimization fails.
pub(crate) fn refine_with_primer(
    result: &PlanningResult,
    ctx: &PlanningContext,
    integrator: IntegratorConfig,
) -> PlanningResult {
    use crate::dynamics::maneuvers::primer::{
        PrimerAnalysisSpec, PrimerOptimizationSpec, propagate_plan_response,
    };

    if result.plan.impulsive_burns().count() < 2 {
        return result.clone();
    }

    let propagation_model = match build_dynamics_model(ctx) {
        Ok(m) => m,
        Err(e) => {
            tracing::debug!("primer refinement skipped: dynamics model build failed: {e}");
            return result.clone();
        }
    };
    let analysis_model = match build_dynamics_model(ctx) {
        Ok(m) => m,
        Err(e) => {
            tracing::debug!("primer refinement skipped: analysis model build failed: {e}");
            return result.clone();
        }
    };

    // Primer-in-the-loop NLP re-solve for element targeting problems.
    // When element targets are available, re-solve with adjusted burn count
    // based on primer violations instead of heuristic magnitude tweaking.
    if let Some(ref targets) = result.report.element_targets
        && !targets.is_empty()
        && !result.report.steps_completed.is_empty()
    {
        let last_step = result.report.steps_completed.last().unwrap();
        match solve_element_targeting_with_primer_loop(
            ctx,
            targets,
            last_step,
            integrator,
            SolverStrategy::Local,
            5,
        ) {
            Ok(refined_step) => {
                if refined_step.delta_v <= result.plan.impulsive_delta_v_sum_km_s() + 1e-10 {
                    let mut refined = result.clone();
                    refined.plan = refined_step.plan;
                    refined.report.primer_refined = true;
                    return refined;
                }
            }
            Err(e) => {
                tracing::debug!("primer-in-the-loop NLP re-solve failed: {e}");
            }
        }
    }

    let plan = result.plan.clone();

    // Determine propagation time span from burn epochs.
    let burns = plan.impulsive_burns().collect::<Vec<_>>();
    let first_epoch = burns.first().and_then(|b| b.epoch()).unwrap_or(ctx.epoch);
    let last_epoch = burns.last().and_then(|b| b.epoch()).unwrap_or(ctx.epoch);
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
    let shared_context = match ctx.environment.dynamics().to_model_spec() {
        Ok(_) => ctx.shared_propagation_context(),
        Err(e) => {
            tracing::debug!("primer refinement skipped: shared context model spec failed: {e}");
            return result.clone();
        }
    };

    // Phase 1: propagate and analyze — check if already optimal.
    let response = match propagate_plan_response(
        propagation_model.as_ref(),
        &ctx.state,
        &plan,
        t_span,
        integrator,
        200,
        &shared_context,
    ) {
        Ok(response) => response,
        Err(e) => {
            tracing::debug!("primer refinement skipped: propagation failed: {e}");
            return result.clone();
        }
    };

    let analysis = match crate::dynamics::maneuvers::primer::analyze_primer(
        analysis_model.as_ref(),
        &response,
        &plan,
        &analysis_spec,
    ) {
        Ok(a) => a,
        Err(e) => {
            tracing::debug!("primer refinement skipped: analysis failed: {e}");
            return result.clone();
        }
    };

    if analysis.is_optimal {
        let mut confirmed = result.clone();
        confirmed.report.primer_refined = true;
        return confirmed;
    }

    // Phase 2: violations exist — run iterative primer optimization.
    let opt_spec = PrimerOptimizationSpec {
        analysis: analysis_spec,
        max_iterations: 10,
        dv_tol: 1e-6,
        magnitude_tol: 1e-3,
        steps_per_segment: 200,
    };

    let primer_result = match crate::dynamics::maneuvers::primer::optimize_primer(
        analysis_model.as_ref(),
        &ctx.state,
        &plan,
        t_span,
        &opt_spec,
        &shared_context,
    ) {
        Ok(r) => r,
        Err(e) => {
            tracing::debug!("primer optimization failed: {e}");
            return result.clone();
        }
    };

    // Accept only if delta-v strictly improved. Accepting "equal delta-v"
    // with modified burn timing can violate trajectory constraints in
    // multi-step plans (e.g., Lambert arc + capture).
    if primer_result.plan.impulsive_delta_v_sum_km_s()
        < result.plan.impulsive_delta_v_sum_km_s() - 1e-6
    {
        let mut refined = result.clone();
        refined.plan = primer_result.plan;
        refined.report.primer_refined = true;
        refined
    } else {
        result.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::{build_dynamics_model, execute_step, merge_steps};
    use crate::{
        dynamics::{
            dynamics::context::StateFrame,
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        },
        mission::{
            objectives::types::{
                DynamicsMode, ObjectiveConstraints, PreparedPlanningContext, SolverStrategy,
                StepResult, TimeWindow, WaitCondition,
            },
            recipes::types::{RecipeStep, StepConstraints, StepKind},
        },
    };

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

    fn cr3bp_context() -> PreparedPlanningContext {
        PreparedPlanningContext {
            state: [0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
            epoch: 0.0,
            mu: 0.0121505856,
            dynamics_mode: DynamicsMode::Cr3bp {
                mu_star: 0.0121505856,
            },
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            planning_window: TimeWindow {
                earliest: 0.0,
                latest: 10.0,
            },
            model_spec: crate::dynamics::dynamics::ModelSpec::Cr3bp {
                mu: crate::runtime::units::GravParam::new(0.0121505856),
                scaling: Some(crate::dynamics::dynamics::Cr3bpScaling {
                    l_star: 384400.0,
                    t_star: 375200.0,
                }),
            },
            time_origin_epoch: 0.0,
            environment: std::sync::Arc::new(
                crate::dynamics::dynamics::providers::ResolvedEnvironment::new(
                    crate::dynamics::dynamics::providers::ResolvedDynamicsData::Cr3bp {
                        mass_ratio: 0.0121505856,
                        scaling: Some(crate::dynamics::dynamics::Cr3bpScaling {
                            l_star: 384400.0,
                            t_star: 375200.0,
                        }),
                    },
                    None,
                    Vec::new(),
                    None,
                    None,
                    None,
                ),
            ),
        }
    }

    fn two_body_context() -> PreparedPlanningContext {
        PreparedPlanningContext {
            state: [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            epoch: 0.0,
            mu: 398600.4418,
            dynamics_mode: DynamicsMode::TwoBody { mu: 398600.4418 },
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            planning_window: TimeWindow {
                earliest: 0.0,
                latest: 100.0,
            },
            model_spec: crate::dynamics::dynamics::ModelSpec::TwoBody {
                mu: crate::runtime::units::GravParam::new(398600.4418),
            },
            time_origin_epoch: 0.0,
            environment: std::sync::Arc::new(
                crate::dynamics::dynamics::providers::ResolvedEnvironment::new(
                    crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody {
                        mu: 398600.4418,
                    },
                    None,
                    Vec::new(),
                    None,
                    None,
                    None,
                ),
            ),
        }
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
    fn mga_tour_error_message_is_transport_neutral() {
        let planner = crate::mission::objectives::service::ObjectivePlanner::new();
        let constraints = ObjectiveConstraints::default();
        let err = execute_step(
            &planner,
            &RecipeStep {
                kind: StepKind::MgaTour { legs: Vec::new() },
                label: "mga".to_string(),
                constraints: StepConstraints::default(),
            },
            &constraints,
            &PreparedPlanningContext {
                state: [0.0; 6],
                epoch: 0.0,
                mu: 398600.4418,
                dynamics_mode: DynamicsMode::TwoBody { mu: 398600.4418 },
                integrator: IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 0,
                    rtol: 1.0e-10,
                    atol: 1.0e-12,
                    max_step: 3600.0,
                    min_step: 1.0e-6,
                    max_steps: 1000,
                },
                planning_window: TimeWindow {
                    earliest: 0.0,
                    latest: 10.0,
                },
                model_spec: crate::dynamics::dynamics::ModelSpec::TwoBody {
                    mu: crate::runtime::units::GravParam::new(398600.4418),
                },
                time_origin_epoch: 0.0,
                environment: std::sync::Arc::new(
                    crate::dynamics::dynamics::providers::ResolvedEnvironment::new(
                        crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody {
                            mu: 398600.4418,
                        },
                        None,
                        Vec::new(),
                        None,
                        None,
                        None,
                    ),
                ),
            },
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
        .expect_err("mga tour should remain unavailable");

        assert!(!err.to_string().contains("Python service layer"));
        assert!(
            err.to_string().contains("transfer service"),
            "planner MGA-tour failures should point at the transfer boundary rather than claim planner ownership"
        );
    }

    #[test]
    fn build_dynamics_model_preserves_cr3bp_family_semantics() {
        let model = build_dynamics_model(&cr3bp_context())
            .expect("CR3BP planning should keep canonical CR3BP dynamics");

        assert!(matches!(model.context().frame, StateFrame::Cr3bpRotating));
    }

    #[test]
    fn build_dynamics_model_rejects_missing_nbody_runtime_instead_of_falling_back() {
        let err = match build_dynamics_model(&PreparedPlanningContext {
            state: [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            epoch: 0.0,
            mu: 398600.4418,
            dynamics_mode: DynamicsMode::NBody,
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 3600.0,
                min_step: 1.0e-6,
                max_steps: 1000,
            },
            planning_window: TimeWindow {
                earliest: 0.0,
                latest: 60.0,
            },
            model_spec: crate::dynamics::dynamics::ModelSpec::TwoBody {
                mu: crate::runtime::units::GravParam::new(398600.4418),
            },
            time_origin_epoch: 0.0,
            environment: std::sync::Arc::new(
                crate::dynamics::dynamics::providers::ResolvedEnvironment::new(
                    crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody {
                        mu: 398600.4418,
                    },
                    None,
                    Vec::new(),
                    None,
                    None,
                    None,
                ),
            ),
        }) {
            Ok(_) => {
                panic!("missing n-body runtime should fail instead of falling back to two-body")
            }
            Err(err) => err,
        };

        assert!(err.to_string().contains("n-body"));
    }

    #[test]
    fn cr3bp_lambert_steps_are_rejected_instead_of_using_two_body_fallback() {
        let planner = crate::mission::objectives::service::ObjectivePlanner::new();
        let err = execute_step(
            &planner,
            &RecipeStep {
                kind: StepKind::LambertArc {
                    target_position: Some([0.9, 0.0, 0.05]),
                    target_velocity: None,
                    tof_bounds: [1.0, 2.0],
                    max_revolutions: 0,
                    prograde: true,
                },
                label: "lambert".to_string(),
                constraints: StepConstraints::default(),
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
