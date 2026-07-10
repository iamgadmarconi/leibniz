/// Recipes for Tier 5 objectives: composite/sequence and multi-body tours.
use super::registry::RecipeRegistry;
use super::types::{Recipe, RecipeStep, define_recipe, recipe_meta_methods};
use crate::{
    mission::objectives::types::{ManeuverObjective, PreparedPlanningContext},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(SequenceRecipe));
}

// ---------------------------------------------------------------------------
// Sequence
// ---------------------------------------------------------------------------

define_recipe!(
    SequenceRecipe,
    "Sequence",
    "Execute a chain of sub-objectives in order",
    1.0
);

impl Recipe for SequenceRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Sequence { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Sequence { objectives } = obj else {
            return Err(LeibnizError::validation(
                "SequenceRecipe received a non-sequence objective",
            ));
        };

        Ok(vec![RecipeStep::sequence(objectives.clone())])
    }
}
