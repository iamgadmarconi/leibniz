/// Recipes for Tier 4 objectives: escape and capture maneuvers.
use super::registry::RecipeRegistry;
use super::types::{Recipe, RecipeStep, StepKind, define_recipe, recipe_meta_methods};
use crate::{
    mission::objectives::types::{EncounterTarget, ManeuverObjective, PreparedPlanningContext},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(EscapeRecipe));
    registry.register(Box::new(CaptureRecipe));
}

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

define_recipe!(
    EscapeRecipe,
    "Escape",
    "Single burn at periapsis to achieve the desired escape energy (C3 or V∞)",
    1.0
);

impl Recipe for EscapeRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Escape { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Escape { energy, direction } = obj else {
            return Err(LeibnizError::validation(
                "EscapeRecipe received a non-escape objective",
            ));
        };

        let c3 = energy.to_c3()?;
        let dir = direction
            .map(|direction| direction.to_unit_vector())
            .transpose()?;

        Ok(vec![RecipeStep {
            kind: StepKind::Escape {
                c3,
                direction: dir,
                body: None, // set by planner from context if body is known
            },
        }])
    }
}

// ---------------------------------------------------------------------------
// Capture
// ---------------------------------------------------------------------------

define_recipe!(
    CaptureRecipe,
    "Capture",
    "Burn(s) to capture into a target orbit from a hyperbolic approach",
    1.0
);

impl Recipe for CaptureRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Capture { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Capture { body, target_orbit } = obj else {
            return Err(LeibnizError::validation(
                "CaptureRecipe received a non-capture objective",
            ));
        };
        let encounter_body = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "capture body '{body}' is missing prepared state or physical metadata"
            ))
        })?;
        let body_state = encounter_body.state_at(ctx.epoch)?;
        let encounter = EncounterTarget::from_hyperbolic_handoff(
            body.clone(),
            ctx.epoch,
            body_state,
            ctx.state,
            encounter_body.mu(),
            encounter_body.radius_km(),
        )?;

        Ok(vec![RecipeStep {
            kind: StepKind::Capture {
                encounter,
                target_elements: target_orbit.clone(),
            },
        }])
    }
}
