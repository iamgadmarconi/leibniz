/// Recipes for Tier 5 objectives: composite/sequence and multi-body tours.
use super::registry::RecipeRegistry;
use super::types::{Recipe, RecipeStep, StepConstraints, StepKind, define_recipe};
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
    fn name(&self) -> &'static str {
        Self::NAME
    }
    fn description(&self) -> &'static str {
        Self::DESCRIPTION
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        Self::BASE_SCORE
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Sequence { .. })
    }
    fn decompose(
        &self,
        _obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        // Sequence decomposition is handled by the planner: it recursively
        // plans each sub-objective, passing the final state of one as the
        // initial state of the next. We return an empty step list here;
        // the planner checks for ManeuverObjective::Sequence and handles it.
        Ok(vec![])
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
    fn name(&self) -> &'static str {
        Self::NAME
    }
    fn description(&self) -> &'static str {
        Self::DESCRIPTION
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        Self::BASE_SCORE
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MultiBodyTour { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MultiBodyTour { legs } = obj else {
            unreachable!()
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
