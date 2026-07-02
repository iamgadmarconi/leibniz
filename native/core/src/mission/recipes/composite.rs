/// Recipes for Tier 5 objectives: composite/sequence and multi-body tours.
use super::registry::RecipeRegistry;
use super::types::{
    Recipe, RecipeStep, StepConstraints, StepKind, define_recipe, recipe_meta_methods,
};
use crate::{
    mission::objectives::types::{ManeuverObjective, PlanningContext},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(SequenceRecipe));
    registry.register(Box::new(MultiBodyTourRecipe));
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
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Sequence { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Sequence { objectives } = obj else {
            return Err(LeibnizError::validation(
                "SequenceRecipe received a non-sequence objective",
            ));
        };

        Ok(vec![RecipeStep::sequence(
            objectives.clone(),
            format!("Sequence ({} objectives)", objectives.len()),
        )])
    }
}

// ---------------------------------------------------------------------------
// MultiBodyTour
// ---------------------------------------------------------------------------

define_recipe!(
    MultiBodyTourRecipe,
    "Multi-body tour",
    "Multi-gravity-assist trajectory via the MGA optimizer",
    1.0
);

impl Recipe for MultiBodyTourRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MultiBodyTour { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MultiBodyTour { legs } = obj else {
            return Err(LeibnizError::validation(
                "MultiBodyTourRecipe received a non-tour objective",
            ));
        };

        if legs.is_empty() {
            return Err(LeibnizError::validation(
                "multi-body tour requires at least one leg",
            ));
        }

        Ok(vec![RecipeStep {
            kind: StepKind::MgaTour { legs: legs.clone() },
            label: format!(
                "MGA tour: {}",
                legs.iter()
                    .map(|l| l.body.as_str())
                    .collect::<Vec<_>>()
                    .join(" → ")
            ),
            constraints: StepConstraints::default(),
        }])
    }
}
