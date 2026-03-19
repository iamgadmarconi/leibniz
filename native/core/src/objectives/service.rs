/// ObjectivePlanner: stateful entry point for objective-based maneuver planning.
use crate::errors::{LeibnizError, LeibnizResult};
use crate::recipes::RecipeRegistry;
use crate::recipes::types::RecipeInfo;

use super::planner::{execute_steps, merge_steps};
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
            });
        }

        // Execute steps
        let step_results = execute_steps(&steps, context, context.integrator, strategy)?;

        // Merge into final result
        let mut result = merge_steps(step_results, &recipe_name);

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

        eprintln!(
            "[OBJ-SEQ] ===== begin sequence ({} sub-objectives) =====",
            objectives.len()
        );
        eprintln!("[OBJ-SEQ]   initial state: {:?}", context.state);
        eprintln!("[OBJ-SEQ]   initial epoch: {:.3} s", context.epoch);
        eprintln!("[OBJ-SEQ]   mu: {:.6} km³/s²", context.mu);
        eprintln!("[OBJ-SEQ]   dynamics: {:?}", context.dynamics_mode);
        eprintln!(
            "[OBJ-SEQ]   |r|={:.3} km  |v|={:.6} km/s",
            crate::math::norm3(crate::math::position(&context.state)),
            crate::math::norm3(crate::math::velocity(&context.state))
        );
        if let Some(ref tables) = context.body_ephemerides {
            for t in tables {
                let s0 = if !t.times.is_empty() {
                    t.state_at(t.times[0])
                } else {
                    [0.0; 6]
                };
                eprintln!(
                    "[OBJ-SEQ]   ephem '{}': mu={:.4}, radius={:.1} km, times=[{:.1}..{:.1}] ({} pts), state@t0={:?}",
                    t.body_id,
                    t.mu,
                    t.radius_km,
                    t.times.first().copied().unwrap_or(0.0),
                    t.times.last().copied().unwrap_or(0.0),
                    t.times.len(),
                    s0
                );
            }
        } else {
            eprintln!("[OBJ-SEQ]   body_ephemerides: NONE");
        }

        for (i, sub_objective) in objectives.iter().enumerate() {
            eprintln!("[OBJ-SEQ] --- sub-objective [{i}]: {sub_objective:?}");
            eprintln!("[OBJ-SEQ]   ctx state: {:?}", current_ctx.state);
            eprintln!(
                "[OBJ-SEQ]   ctx epoch: {:.3} s  |r|={:.3} km  |v|={:.6} km/s",
                current_ctx.epoch,
                crate::math::norm3(crate::math::position(&current_ctx.state)),
                crate::math::norm3(crate::math::velocity(&current_ctx.state))
            );

            let sub_result = self.plan(sub_objective, constraints, strategy, &current_ctx)?;

            eprintln!(
                "[OBJ-SEQ]   result: recipe='{}' dv={:.6} km/s  converged={} burns={} steps={}",
                sub_result.recipe_used,
                sub_result.total_delta_v,
                sub_result.converged,
                sub_result.burns.len(),
                sub_result.steps_completed.len()
            );

            // Update context for next sub-objective
            if let Some(last_step) = sub_result.steps_completed.last() {
                eprintln!("[OBJ-SEQ]   threaded state: {:?}", last_step.final_state);
                eprintln!(
                    "[OBJ-SEQ]   threaded epoch: {:.3} s  |r|={:.3} km  |v|={:.6} km/s",
                    last_step.final_epoch,
                    crate::math::norm3(crate::math::position(&last_step.final_state)),
                    crate::math::norm3(crate::math::velocity(&last_step.final_state))
                );
                current_ctx.state = last_step.final_state;
                current_ctx.epoch = last_step.final_epoch;
            }

            recipe_names.push(sub_result.recipe_used);
            total_dv += sub_result.total_delta_v;
            all_burns.extend(sub_result.burns);
            all_step_results.extend(sub_result.steps_completed);
        }
        eprintln!("[OBJ-SEQ] ===== end sequence: total_dv={total_dv:.6} km/s =====");

        Ok(PlanResult {
            burns: all_burns,
            total_delta_v: total_dv,
            converged: true,
            recipe_used: format!("Sequence({})", recipe_names.join(", ")),
            steps_completed: all_step_results,
            diagnostics: None,
        })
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
