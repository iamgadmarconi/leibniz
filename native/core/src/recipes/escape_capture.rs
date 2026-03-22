use super::types::{CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind};
/// Recipes for Tier 4 objectives: escape and capture maneuvers.
use crate::errors::LeibnizResult;
use crate::{
    maneuvers::EventCondition,
    objectives::types::{ManeuverObjective, PlanningContext},
};

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

pub struct EscapeRecipe;

impl Recipe for EscapeRecipe {
    fn name(&self) -> &'static str {
        "Escape"
    }
    fn description(&self) -> &'static str {
        "Single burn at periapsis to achieve the desired escape energy (C3 or V∞)"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Escape { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Escape { energy, direction } = obj else {
            unreachable!()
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

pub struct CaptureRecipe;

impl Recipe for CaptureRecipe {
    fn name(&self) -> &'static str {
        "Capture"
    }
    fn description(&self) -> &'static str {
        "Burn(s) to capture into a target orbit from a hyperbolic approach"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Capture { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Capture { target_orbit } = obj else {
            unreachable!()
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
