/// ObjectivePlanner: stateful entry point for objective-based maneuver planning.
use crate::errors::{LeibnizError, LeibnizResult};
use crate::recipes::RecipeRegistry;
use crate::recipes::types::RecipeInfo;

use crate::recipes::types::StepKind;

use super::planner::{execute_steps, merge_steps, refine_with_primer};
use super::types::{
    ManeuverObjective, ObjectiveConstraints, PlanResult, PlanningContext, SolverStrategy,
};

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
    ) -> LeibnizResult<PlanResult> {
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
            return Ok(PlanResult {
                burns: vec![],
                total_delta_v: 0.0,
                converged: true,
                recipe_used: recipe_name,
                steps_completed: vec![],
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            });
        }

        // Execute steps
        let step_results = execute_steps(&steps, context, context.integrator, strategy)?;

        // Merge into final result
        let mut result = merge_steps(step_results, &recipe_name);

        // Extract capture body name from recipe steps for VNB frame resolution
        result.capture_body = steps.iter().find_map(|s| {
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
            result.element_targets = Some(element_targets);
        }

        // Primer vector refinement (optional, requires ≥2 burns)
        if constraints.primer_refine {
            result = refine_with_primer(&result, context, context.integrator);
        }

        // Apply constraints: filter out burns exceeding budget
        if let Some(max_dv) = constraints.max_total_dv_km_s {
            if result.total_delta_v > max_dv {
                result.converged = false;
            }
        }
        if let Some(max_burns) = constraints.max_burns {
            if result.burns.len() > max_burns as usize {
                result.burns.truncate(max_burns as usize);
                result.total_delta_v = result.burns.iter().map(|b| b.magnitude()).sum();
            }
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
    ) -> LeibnizResult<PlanResult> {
        let mut all_step_results = Vec::new();
        let mut all_burns = Vec::new();
        let mut total_dv = 0.0;
        let mut current_ctx = context.clone();
        let mut recipe_names = Vec::new();

        for sub_objective in objectives {
            let sub_result = self.plan(sub_objective, constraints, strategy, &current_ctx)?;

            // Update context for next sub-objective
            if let Some(last_step) = sub_result.steps_completed.last() {
                current_ctx.state = last_step.final_state;
                current_ctx.epoch = last_step.final_epoch;
            }

            recipe_names.push(sub_result.recipe_used);
            total_dv += sub_result.total_delta_v;
            all_burns.extend(sub_result.burns);
            all_step_results.extend(sub_result.steps_completed);
        }

        let mut result = PlanResult {
            burns: all_burns,
            total_delta_v: total_dv,
            converged: true,
            recipe_used: format!("Sequence({})", recipe_names.join(", ")),
            steps_completed: all_step_results,
            diagnostics: None,
            primer_refined: false,
            element_targets: None,
            capture_body: None,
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
