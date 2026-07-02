/// Recipe for WaitFor objectives: produces a Coast step.
use super::registry::RecipeRegistry;
use super::types::{
    CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind, define_recipe, recipe_meta_methods,
};
use crate::{
    mission::objectives::types::{ManeuverObjective, PlanningContext, WaitCondition},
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
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::WaitFor { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::WaitFor { condition } = obj else {
            return Err(LeibnizError::validation(
                "WaitForRecipe received a non-wait objective",
            ));
        };

        let (coast_until, label) = match condition {
            WaitCondition::Event { event, occurrence } => {
                let occ = *occurrence;
                let label = if occ > 1 {
                    format!("Wait for {event:?} (occurrence #{occ})")
                } else {
                    format!("Wait for {event:?}")
                };
                (CoastUntil::Event(event.clone(), occ), label)
            }
            WaitCondition::Duration(dt) => (CoastUntil::Duration(*dt), format!("Wait {dt:.1} s")),
            WaitCondition::Epoch(t) => {
                (CoastUntil::Epoch(*t), format!("Wait until epoch {t:.1} s"))
            }
        };

        Ok(vec![RecipeStep {
            kind: StepKind::Coast { until: coast_until },
            label,
            constraints: StepConstraints::default(),
        }])
    }
}
