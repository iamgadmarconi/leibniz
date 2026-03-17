/// Recipes for Tier 1 objectives: single and multi-element targeting.
use std::f64::consts::PI;

use crate::errors::LeibnizResult;
use crate::objectives::types::{
    CircularizeLocation, ElementTarget, ManeuverObjective, OrbitalElement, PlanningContext,
};
use crate::transfers::kepler::ic2par_ta;

use super::types::{Recipe, RecipeStep, StepConstraints, StepKind};

// ---------------------------------------------------------------------------
// Helper: compute Keplerian elements from PlanningContext
// ---------------------------------------------------------------------------

fn keplerian(ctx: &PlanningContext) -> [f64; 6] {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
    ic2par_ta(r, v, ctx.mu)
}

fn current_apoapsis(el: &[f64; 6]) -> f64 {
    el[0] * (1.0 + el[1])
}

fn current_periapsis(el: &[f64; 6]) -> f64 {
    el[0] * (1.0 - el[1])
}

// ---------------------------------------------------------------------------
// SetApoapsis
// ---------------------------------------------------------------------------

pub struct SetApoapsisRecipe;

impl Recipe for SetApoapsisRecipe {
    fn name(&self) -> &'static str {
        "Set apoapsis"
    }
    fn description(&self) -> &'static str {
        "Tangential burn at periapsis to raise/lower apoapsis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetApoapsis { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetApoapsis { target } = obj else {
            unreachable!()
        };
        let target_radius = ctx.resolve_radius(target);
        let el = keplerian(ctx);
        let r_pe = current_periapsis(&el);

        // New SMA from current periapsis and desired apoapsis
        let new_a = (r_pe + target_radius) / 2.0;

        // No automatic coast — user controls timing via mission script.
        Ok(vec![RecipeStep {
            kind: StepKind::TangentialBurn { target_sma: new_a },
            label: format!("Raise/lower apoapsis to {target_radius:.1} km"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetPeriapsis
// ---------------------------------------------------------------------------

pub struct SetPeriapsisRecipe;

impl Recipe for SetPeriapsisRecipe {
    fn name(&self) -> &'static str {
        "Set periapsis"
    }
    fn description(&self) -> &'static str {
        "Tangential burn at apoapsis to raise/lower periapsis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetPeriapsis { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriapsis { target } = obj else {
            unreachable!()
        };
        let target_radius = ctx.resolve_radius(target);
        let el = keplerian(ctx);
        let r_ap = current_apoapsis(&el);
        let new_a = (target_radius + r_ap) / 2.0;

        // No automatic coast — user controls timing via mission script.
        Ok(vec![RecipeStep {
            kind: StepKind::TangentialBurn { target_sma: new_a },
            label: format!("Raise/lower periapsis to {target_radius:.1} km"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetSemiMajorAxis
// ---------------------------------------------------------------------------

pub struct SetSemiMajorAxisRecipe;

impl Recipe for SetSemiMajorAxisRecipe {
    fn name(&self) -> &'static str {
        "Set semi-major axis"
    }
    fn description(&self) -> &'static str {
        "Burn to change the semi-major axis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetSemiMajorAxis { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetSemiMajorAxis { target_km } = obj else {
            unreachable!()
        };
        Ok(vec![RecipeStep {
            kind: StepKind::TangentialBurn {
                target_sma: *target_km,
            },
            label: format!("Set SMA to {target_km:.1} km"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetEccentricity
// ---------------------------------------------------------------------------

pub struct SetEccentricityRecipe;

impl Recipe for SetEccentricityRecipe {
    fn name(&self) -> &'static str {
        "Set eccentricity"
    }
    fn description(&self) -> &'static str {
        "Burn to change the eccentricity"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetEccentricity { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetEccentricity { target } = obj else {
            unreachable!()
        };
        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: vec![ElementTarget {
                    element: OrbitalElement::Eccentricity,
                    value: *target,
                }],
                max_burns: 1,
            },
            label: format!("Set eccentricity to {target:.4}"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetInclination
// ---------------------------------------------------------------------------

pub struct SetInclinationRecipe;

impl Recipe for SetInclinationRecipe {
    fn name(&self) -> &'static str {
        "Set inclination"
    }
    fn description(&self) -> &'static str {
        "Plane-change burn at a node to change inclination"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetInclination { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetInclination { target_deg } = obj else {
            unreachable!()
        };
        let el = keplerian(ctx);
        let current_inc = el[2].to_degrees();
        let delta_inc = (target_deg - current_inc).to_radians();

        // No automatic coast — the user controls timing via the mission script.
        // If they want to burn at a node (most efficient), they add a
        // "Wait For Ascending Node" condition before this objective.
        Ok(vec![RecipeStep {
            kind: StepKind::AnalyticalPlaneChange {
                delta_inclination_rad: delta_inc,
            },
            label: format!("Change inclination to {target_deg:.2}°"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetRaan
// ---------------------------------------------------------------------------

pub struct SetRaanRecipe;

impl Recipe for SetRaanRecipe {
    fn name(&self) -> &'static str {
        "Set RAAN"
    }
    fn description(&self) -> &'static str {
        "Optimized burn(s) to change the right ascension of ascending node"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetRaan { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetRaan { target_deg } = obj else {
            unreachable!()
        };
        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: vec![ElementTarget {
                    element: OrbitalElement::Raan,
                    value: target_deg.to_radians(),
                }],
                max_burns: 2,
            },
            label: format!("Set RAAN to {target_deg:.2}°"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetArgPeriapsis
// ---------------------------------------------------------------------------

pub struct SetArgPeriapsisRecipe;

impl Recipe for SetArgPeriapsisRecipe {
    fn name(&self) -> &'static str {
        "Set argument of periapsis"
    }
    fn description(&self) -> &'static str {
        "Optimized burn(s) to rotate the line of apsides"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetArgPeriapsis { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetArgPeriapsis { target_deg } = obj else {
            unreachable!()
        };
        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: vec![ElementTarget {
                    element: OrbitalElement::ArgPeriapsis,
                    value: target_deg.to_radians(),
                }],
                max_burns: 2,
            },
            label: format!("Set arg. periapsis to {target_deg:.2}°"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetPeriod
// ---------------------------------------------------------------------------

pub struct SetPeriodRecipe;

impl Recipe for SetPeriodRecipe {
    fn name(&self) -> &'static str {
        "Set orbital period"
    }
    fn description(&self) -> &'static str {
        "Tangential burn to achieve the desired orbital period"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetPeriod { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriod { target_seconds } = obj else {
            unreachable!()
        };
        // T = 2π√(a³/μ) → a = (μ (T/2π)²)^(1/3)
        let target_a = (ctx.mu * (target_seconds / (2.0 * PI)).powi(2)).cbrt();

        Ok(vec![RecipeStep {
            kind: StepKind::TangentialBurn {
                target_sma: target_a,
            },
            label: format!("Set period to {target_seconds:.1} s"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// Circularize
// ---------------------------------------------------------------------------

pub struct CircularizeRecipe;

impl Recipe for CircularizeRecipe {
    fn name(&self) -> &'static str {
        "Circularize"
    }
    fn description(&self) -> &'static str {
        "Single burn to circularize at an apsis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Circularize { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Circularize { at } = obj else {
            unreachable!()
        };

        // No automatic coast — user controls timing via mission script.
        // The "at" hint is informational; the burn always happens at current position.
        let label = match at {
            CircularizeLocation::Apoapsis => "Circularize (at apoapsis)",
            CircularizeLocation::Periapsis => "Circularize (at periapsis)",
            CircularizeLocation::Optimal => "Circularize",
        };

        Ok(vec![RecipeStep {
            kind: StepKind::CircularizeBurn,
            label: label.into(),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// TargetOrbit
// ---------------------------------------------------------------------------

pub struct TargetOrbitRecipe;

impl Recipe for TargetOrbitRecipe {
    fn name(&self) -> &'static str {
        "Target orbit"
    }
    fn description(&self) -> &'static str {
        "Multi-burn optimization to match a target orbit defined by element constraints"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::TargetOrbit { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.9
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::TargetOrbit { targets, .. } = obj else {
            unreachable!()
        };
        // Determine burn count from number of constraints
        let max_burns = if targets.len() <= 2 { 1 } else { 2 };

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: targets.clone(),
                max_burns,
            },
            label: format!("Target orbit ({} element constraints)", targets.len()),
            constraints: StepConstraints::default(),
        }])
    }
}
