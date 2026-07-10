/// Recipe for WaitFor objectives: produces a Coast step.
use super::registry::RecipeRegistry;
use super::types::{CoastUntil, Recipe, RecipeStep, StepKind, define_recipe, recipe_meta_methods};
use crate::{
    mission::objectives::types::{ManeuverObjective, PreparedPlanningContext, WaitCondition},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(WaitForRecipe));
}

// ---------------------------------------------------------------------------
// WaitFor
// ---------------------------------------------------------------------------

define_recipe!(
    WaitForRecipe,
    "Wait for condition",
    "Coast until a condition is met (event, duration, or epoch)",
    1.0
);

impl Recipe for WaitForRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::WaitFor { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::WaitFor { condition } = obj else {
            return Err(LeibnizError::validation(
                "WaitForRecipe received a non-wait objective",
            ));
        };

        let coast_until = match condition {
            WaitCondition::Event { event, occurrence } => {
                CoastUntil::Event(event.clone(), *occurrence)
            }
            WaitCondition::Duration(dt) => CoastUntil::Duration(*dt),
            WaitCondition::Epoch(t) => CoastUntil::Epoch(*t),
        };

        Ok(vec![RecipeStep {
            kind: StepKind::Coast { until: coast_until },
        }])
    }
}
