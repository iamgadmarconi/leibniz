/// Recipes for Tier 4 objectives: escape and capture maneuvers.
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
        matches!(obj, ManeuverObjective::Escape { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Escape { energy, direction } = obj else {
            return Err(LeibnizError::validation(
                "EscapeRecipe received a non-escape objective",
            ));
        };

        let c3 = energy.to_c3();
        let dir = direction.map(|d| {
            // Convert departure direction to a unit vector hint.
            // This is approximate; the optimizer will refine.
            let dec = d.declination_deg.unwrap_or(0.0).to_radians();
            let ra = d.raan_deg.unwrap_or(0.0).to_radians();
            [dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin()]
        });

        Ok(vec![RecipeStep {
            kind: StepKind::Escape {
                c3,
                direction: dir,
                body: None, // set by planner from context if body is known
            },
            label: format!("Escape burn (C3 = {c3:.2} km²/s²)"),
            constraints: StepConstraints::default(),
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
        matches!(obj, ManeuverObjective::Capture { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Capture { target_orbit } = obj else {
            return Err(LeibnizError::validation(
                "CaptureRecipe received a non-capture objective",
            ));
        };

        Ok(vec![RecipeStep {
            kind: StepKind::Capture {
                v_inf: None, // Will be computed from current state
                target_elements: target_orbit.clone(),
                body: None,
            },
            label: "Capture into target orbit".into(),
            constraints: StepConstraints::default(),
        }])
    }
}
