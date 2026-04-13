/// Recipes for Tier 1 objectives: single and multi-element targeting.
use std::f64::consts::PI;

use super::{
    registry::RecipeRegistry,
    types::{Recipe, RecipeStep, StepConstraints, StepKind, define_recipe},
};
use crate::{
    dynamics::transfers::kepler::ic2par_ta,
    math::numerics::math::{orbit_normal, split_pos_vel},
    mission::objectives::types::{
        CircularizeLocation, ElementTarget, ManeuverObjective, OrbitalElement, PlanningContext,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(SetApoapsisRecipe));
    registry.register(Box::new(SetPeriapsisRecipe));
    registry.register(Box::new(SetSemiMajorAxisRecipe));
    registry.register(Box::new(SetEccentricityRecipe));
    registry.register(Box::new(SetInclinationRecipe));
    registry.register(Box::new(SetRaanRecipe));
    registry.register(Box::new(SetArgPeriapsisRecipe));
    registry.register(Box::new(SetPeriodRecipe));
    registry.register(Box::new(CircularizeRecipe));
    registry.register(Box::new(TargetOrbitRecipe));
}

// ---------------------------------------------------------------------------
// Degenerate constraint filtering
// ---------------------------------------------------------------------------

/// Filter out element targets that are singular for the current orbit geometry.
///
/// Keplerian elements have well-known singularities:
/// - **Circular** (e ≈ 0): AoP and TA are undefined (only arg. of latitude u = ω+ν is defined)
/// - **Equatorial** (i ≈ 0 or i ≈ π): RAAN is undefined (only longitude of periapsis ϖ = Ω+ω is defined)
///
/// Constraining undefined elements causes NaN in the NLP Jacobian, so we drop them.
pub fn filter_degenerate_targets(targets: &[ElementTarget], el: &[f64; 6]) -> Vec<ElementTarget> {
    let e = el[1];
    let i = el[2];
    let near_circular = e < 1.0e-4;
    let near_equatorial = i.abs() < 1.0e-6 || (i - std::f64::consts::PI).abs() < 1.0e-6;

    targets
        .iter()
        .filter(|t| {
            if near_circular
                && matches!(
                    t.element,
                    OrbitalElement::ArgPeriapsis | OrbitalElement::TrueAnomaly
                )
            {
                return false;
            }
            if near_equatorial && matches!(t.element, OrbitalElement::Raan) {
                return false;
            }
            true
        })
        .cloned()
        .collect()
}

// ---------------------------------------------------------------------------
// Helper: compute Keplerian elements from PlanningContext
// ---------------------------------------------------------------------------

fn keplerian(ctx: &PlanningContext) -> [f64; 6] {
    let (r, v) = split_pos_vel(&ctx.state);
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

define_recipe!(
    SetApoapsisRecipe,
    "Set apoapsis",
    "Tangential burn at periapsis to raise/lower apoapsis",
    1.0
);

impl Recipe for SetApoapsisRecipe {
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
        matches!(obj, ManeuverObjective::SetApoapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetApoapsis { target } = obj else {
            return Err(LeibnizError::validation(
                "SetApoapsisRecipe received a non-apoapsis objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        let el = keplerian(ctx);
        let r_pe = current_periapsis(&el);
        // New SMA from current periapsis and desired apoapsis
        let new_a = (r_pe + target_radius) / 2.0;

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

define_recipe!(
    SetPeriapsisRecipe,
    "Set periapsis",
    "Tangential burn at apoapsis to raise/lower periapsis",
    1.0
);

impl Recipe for SetPeriapsisRecipe {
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
        matches!(obj, ManeuverObjective::SetPeriapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriapsis { target } = obj else {
            return Err(LeibnizError::validation(
                "SetPeriapsisRecipe received a non-periapsis objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        let el = keplerian(ctx);
        let r_ap = current_apoapsis(&el);
        let new_a = (target_radius + r_ap) / 2.0;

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

define_recipe!(
    SetSemiMajorAxisRecipe,
    "Set semi-major axis",
    "Burn to change the semi-major axis",
    1.0
);

impl Recipe for SetSemiMajorAxisRecipe {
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
        matches!(obj, ManeuverObjective::SetSemiMajorAxis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetSemiMajorAxis { target_km } = obj else {
            return Err(LeibnizError::validation(
                "SetSemiMajorAxisRecipe received a non-SMA objective",
            ));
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

define_recipe!(
    SetEccentricityRecipe,
    "Set eccentricity",
    "Burn to change the eccentricity",
    1.0
);

impl Recipe for SetEccentricityRecipe {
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
        matches!(obj, ManeuverObjective::SetEccentricity { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetEccentricity { target } = obj else {
            return Err(LeibnizError::validation(
                "SetEccentricityRecipe received a non-eccentricity objective",
            ));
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

define_recipe!(
    SetInclinationRecipe,
    "Set inclination",
    "Plane-change burn at a node to change inclination",
    1.0
);

impl Recipe for SetInclinationRecipe {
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
        matches!(obj, ManeuverObjective::SetInclination { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetInclination { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetInclinationRecipe received a non-inclination objective",
            ));
        };
        let el = keplerian(ctx);
        let target_h_hat = orbit_normal(target_deg.to_radians(), el[3]);

        Ok(vec![RecipeStep {
            kind: StepKind::MatchPlane { target_h_hat },
            label: format!("Change inclination to {target_deg:.2}°"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// SetRaan
// ---------------------------------------------------------------------------

define_recipe!(
    SetRaanRecipe,
    "Set RAAN",
    "Optimized burn(s) to change the right ascension of ascending node",
    1.0
);

impl Recipe for SetRaanRecipe {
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
        matches!(obj, ManeuverObjective::SetRaan { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetRaan { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetRaanRecipe received a non-RAAN objective",
            ));
        };
        let el = keplerian(ctx);

        // Lock orbit geometry (a, e, i) at current values so the optimizer
        // only rotates the plane without distorting the orbit shape.
        let targets = vec![
            ElementTarget {
                element: OrbitalElement::Raan,
                value: target_deg.to_radians(),
            },
            ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: el[0],
            },
            ElementTarget {
                element: OrbitalElement::Eccentricity,
                value: el[1],
            },
            ElementTarget {
                element: OrbitalElement::Inclination,
                value: el[2],
            },
        ];

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets,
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

define_recipe!(
    SetArgPeriapsisRecipe,
    "Set argument of periapsis",
    "Optimized burn(s) to rotate the line of apsides",
    1.0
);

impl Recipe for SetArgPeriapsisRecipe {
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
        matches!(obj, ManeuverObjective::SetArgPeriapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetArgPeriapsis { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetArgPeriapsisRecipe received a non-argument-of-periapsis objective",
            ));
        };
        let el = keplerian(ctx);

        // Lock orbit geometry (a, e, i, RAAN) at current values so the
        // optimizer only rotates the line of apsides.
        let targets = vec![
            ElementTarget {
                element: OrbitalElement::ArgPeriapsis,
                value: target_deg.to_radians(),
            },
            ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: el[0],
            },
            ElementTarget {
                element: OrbitalElement::Eccentricity,
                value: el[1],
            },
            ElementTarget {
                element: OrbitalElement::Inclination,
                value: el[2],
            },
            ElementTarget {
                element: OrbitalElement::Raan,
                value: el[3],
            },
        ];

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets,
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

define_recipe!(
    SetPeriodRecipe,
    "Set orbital period",
    "Tangential burn to achieve the desired orbital period",
    1.0
);

impl Recipe for SetPeriodRecipe {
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
        matches!(obj, ManeuverObjective::SetPeriod { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriod { target_seconds } = obj else {
            return Err(LeibnizError::validation(
                "SetPeriodRecipe received a non-period objective",
            ));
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

define_recipe!(
    CircularizeRecipe,
    "Circularize",
    "Single burn to circularize at an apsis",
    1.0
);

impl Recipe for CircularizeRecipe {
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
        matches!(obj, ManeuverObjective::Circularize { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Circularize { at } = obj else {
            return Err(LeibnizError::validation(
                "CircularizeRecipe received a non-circularize objective",
            ));
        };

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

define_recipe!(
    TargetOrbitRecipe,
    "Target orbit",
    "Multi-burn optimization to match a target orbit defined by element constraints",
    0.9
);

impl Recipe for TargetOrbitRecipe {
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
        matches!(obj, ManeuverObjective::TargetOrbit { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::TargetOrbit { targets, .. } = obj else {
            return Err(LeibnizError::validation(
                "TargetOrbitRecipe received a non-target-orbit objective",
            ));
        };

        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu);
        let filtered = filter_degenerate_targets(targets, &el);

        let max_burns = if filtered.len() <= 2 { 1 } else { 2 };

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: filtered.clone(),
                max_burns,
            },
            label: format!("Target orbit ({} element constraints)", filtered.len()),
            constraints: StepConstraints::default(),
        }])
    }
}
