use super::types::{Recipe, RecipeStep, StepConstraints, StepKind};
/// Recipes for Tier 5 objectives: composite/sequence and multi-body tours.
use crate::runtime::errors::{LeibnizError, LeibnizResult};
use crate::mission::objectives::types::{ManeuverObjective, PlanningContext};

// ---------------------------------------------------------------------------
// Sequence
// ---------------------------------------------------------------------------

pub struct SequenceRecipe;

impl Recipe for SequenceRecipe {
    fn name(&self) -> &'static str {
        "Sequence"
    }
    fn description(&self) -> &'static str {
        "Execute a chain of sub-objectives in order"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Sequence { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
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

pub struct MultiBodyTourRecipe;

impl Recipe for MultiBodyTourRecipe {
    fn name(&self) -> &'static str {
        "Multi-body tour"
    }
    fn description(&self) -> &'static str {
        "Multi-gravity-assist trajectory via the MGA optimizer"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MultiBodyTour { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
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
