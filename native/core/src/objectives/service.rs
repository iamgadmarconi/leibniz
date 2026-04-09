use std::sync::Arc;

use super::{
    planner::{execute_steps, merge_steps, refine_with_primer},
    types::{
        ManeuverObjective, ObjectiveConstraints, PlanningContext, PlanningReport, PlanningResult,
        SolverStrategy,
    },
};
use crate::recipes::{
    RecipeRegistry,
    types::{RecipeInfo, StepKind},
};
/// ObjectivePlanner: stateful entry point for objective-based maneuver planning.
use crate::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
    integrators::{IntegratorConfig, IntegratorMethod},
    scenario::{DynamicsSpec, ScenarioSpec},
};

pub fn planning_context_from_scenario(
    scenario: &ScenarioSpec,
    state: [f64; 6],
    state_epoch: Option<f64>,
    ctx: Context<'_>,
) -> LeibnizResult<PlanningContext> {
    if let (Some(scenario_epoch), Some(spacecraft_epoch)) = (scenario.epoch_et, state_epoch)
        && (scenario_epoch - spacecraft_epoch).abs() > f64::EPSILON
    {
        return Err(LeibnizError::validation(
            "scenario epoch_et must match spacecraft state epoch when both are provided",
        ));
    }

    let epoch = state_epoch.or(scenario.epoch_et).unwrap_or(0.0);
    let resolve_times = [epoch, epoch + 1.0];
    let environment = ctx.resolve_environment(scenario, &resolve_times)?;

    let (mu, dynamics_mode) = match (&scenario.dynamics, environment.dynamics()) {
        (
            DynamicsSpec::TwoBody { .. },
            crate::dynamics::providers::ResolvedDynamicsData::TwoBody { mu },
        ) => (
            *mu,
            crate::objectives::types::DynamicsMode::TwoBody { mu: *mu },
        ),
        (
            DynamicsSpec::Cr3bp { .. },
            crate::dynamics::providers::ResolvedDynamicsData::Cr3bp { mass_ratio, .. },
        ) => (
            *mass_ratio,
            crate::objectives::types::DynamicsMode::Cr3bp {
                mu_star: *mass_ratio,
            },
        ),
        (DynamicsSpec::NBody, crate::dynamics::providers::ResolvedDynamicsData::NBody(data)) => (
            data.central_mu,
            crate::objectives::types::DynamicsMode::NBody,
        ),
        (DynamicsSpec::Hamiltonian { .. }, _) => {
            return Err(LeibnizError::validation(
                "objective planning does not support hamiltonian scenario dynamics",
            ));
        }
        (DynamicsSpec::Custom { .. }, _) => {
            return Err(LeibnizError::validation(
                "objective planning does not support custom scenario dynamics",
            ));
        }
        _ => {
            return Err(LeibnizError::runtime(
                "scenario-backed planner context could not resolve dynamics metadata",
            ));
        }
    };

    Ok(PlanningContext {
        state,
        epoch,
        mu,
        dynamics_mode,
        integrator: IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 0,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: f64::INFINITY,
            min_step: 1.0e-15,
            max_steps: 100_000,
        },
        body_ephemerides: planner_body_ephemerides(scenario, state_epoch, ctx)?,
        central_body_radius: environment.central_body().map(|body| body.radius_km),
    })
}

fn planner_body_ephemerides(
    scenario: &ScenarioSpec,
    state_epoch: Option<f64>,
    ctx: Context<'_>,
) -> LeibnizResult<Option<Arc<Vec<crate::transfers::mga::BodyEphemerisTable>>>> {
    if scenario.body_ids.is_empty() {
        return Ok(None);
    }
    let Some(epoch) = state_epoch.or(scenario.epoch_et) else {
        return Ok(None);
    };
    crate::transfers::scenario::scenario_body_ephemerides(scenario, epoch, ctx).map(Some)
}

pub struct ObjectivePlanner {
    registry: RecipeRegistry,
}

impl ObjectivePlanner {
    pub fn new() -> Self {
        Self {
            registry: RecipeRegistry::new(),
        }
    }

    /// Plan a maneuver to achieve the given objective.
    pub fn plan(
        &self,
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        strategy: SolverStrategy,
        context: &PlanningContext,
    ) -> LeibnizResult<PlanningResult> {
        // Handle Sequence objectives by recursively planning each sub-objective
        if let ManeuverObjective::Sequence { objectives } = objective {
            return self.plan_sequence(objectives, constraints, strategy, context);
        }

        // Resolve the best recipe
        let (recipe, _score) = self.registry.resolve(objective, context).ok_or_else(|| {
            LeibnizError::validation(format!("no recipe found for objective: {objective:?}"))
        })?;

        let recipe_name = recipe.name().to_string();
        // Decompose objective into steps
        let steps = recipe.decompose(objective, context)?;

        if steps.is_empty() {
            return Ok(PlanningResult {
                plan: crate::maneuvers::types::ManeuverPlan::default(),
                report: PlanningReport {
                    total_delta_v: 0.0,
                    converged: true,
                    recipe_used: recipe_name,
                    steps_completed: vec![],
                    diagnostics: None,
                    primer_refined: false,
                    element_targets: None,
                    capture_body: None,
                },
            });
        }

        // Execute steps
        let step_results = execute_steps(&steps, context, context.integrator, strategy)?;

        // Merge into final result
        let mut result = merge_steps(step_results, &recipe_name);

        // Extract capture body name from recipe steps for VNB frame resolution
        result.report.capture_body = steps.iter().find_map(|s| {
            if let StepKind::Capture { body: Some(b), .. } = &s.kind {
                Some(b.clone())
            } else {
                None
            }
        });

        // Attach element targets for primer-in-the-loop re-optimization
        let element_targets: Vec<_> = steps
            .iter()
            .filter_map(|step| {
                if let StepKind::ElementTarget { targets, .. } = &step.kind {
                    Some(targets.clone())
                } else {
                    None
                }
            })
            .flatten()
            .collect();
        if !element_targets.is_empty() {
            result.report.element_targets = Some(element_targets);
        }

        // Primer vector refinement (optional, requires ≥2 burns)
        if constraints.primer_refine {
            result = refine_with_primer(&result, context, context.integrator);
        }

        // Apply constraints: filter out burns exceeding budget
        if let Some(max_dv) = constraints.max_total_dv_km_s
            && result.report.total_delta_v > max_dv
        {
            result.report.converged = false;
        }
        if let Some(max_burns) = constraints.max_burns
            && result.plan.impulsive_burns().count() > max_burns as usize
        {
            let burns = result
                .plan
                .impulsive_burns()
                .take(max_burns as usize)
                .cloned()
                .collect();
            result.plan = crate::maneuvers::types::ManeuverPlan::from_burns(burns);
            result.report.total_delta_v = result.plan.total_delta_v();
        }

        Ok(result)
    }

    /// Plan a sequence of sub-objectives, threading state between them.
    fn plan_sequence(
        &self,
        objectives: &[ManeuverObjective],
        constraints: &ObjectiveConstraints,
        strategy: SolverStrategy,
        context: &PlanningContext,
    ) -> LeibnizResult<PlanningResult> {
        let mut all_step_results = Vec::new();
        let mut all_burns = Vec::new();
        let mut total_dv = 0.0;
        let mut current_ctx = context.clone();
        let mut recipe_names = Vec::new();

        for sub_objective in objectives {
            let sub_result = self.plan(sub_objective, constraints, strategy, &current_ctx)?;

            // Update context for next sub-objective
            if let Some(last_step) = sub_result.report.steps_completed.last() {
                current_ctx.state = last_step.final_state;
                current_ctx.epoch = last_step.final_epoch;
            }

            recipe_names.push(sub_result.report.recipe_used);
            total_dv += sub_result.report.total_delta_v;
            all_burns.extend(sub_result.plan.impulsive_burns().cloned());
            all_step_results.extend(sub_result.report.steps_completed);
        }

        let mut result = PlanningResult {
            plan: crate::maneuvers::types::ManeuverPlan::from_burns(all_burns),
            report: PlanningReport {
                total_delta_v: total_dv,
                converged: true,
                recipe_used: format!("Sequence({})", recipe_names.join(", ")),
                steps_completed: all_step_results,
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            },
        };

        // Primer vector refinement on the merged sequence result.
        if constraints.primer_refine {
            result = refine_with_primer(&result, context, context.integrator);
        }

        Ok(result)
    }

    /// List all recipes applicable to the given objective and context.
    pub fn list_available(
        &self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> Vec<RecipeInfo> {
        self.registry.list_applicable(objective, context)
    }

    /// Get mutable access to the recipe registry for adding custom recipes.
    pub fn registry_mut(&mut self) -> &mut RecipeRegistry {
        &mut self.registry
    }
}

impl Default for ObjectivePlanner {
    fn default() -> Self {
        Self::new()
    }
}
