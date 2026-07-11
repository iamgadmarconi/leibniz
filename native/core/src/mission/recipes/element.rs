/// Recipes for Tier 1 objectives: single and multi-element targeting.
use std::f64::consts::PI;

use super::{
    registry::RecipeRegistry,
    types::{Recipe, RecipeStep, StepKind, define_recipe, recipe_meta_methods},
};
use crate::{
    dynamics::{maneuvers::EventCondition, transfers::kepler::ic2par_ta},
    math::numerics::math::{cross3, dot3, norm3, normalize3, orbit_normal, split_pos_vel},
    mission::objectives::types::{
        CircularizeLocation, ElementRepr, ElementTarget, ManeuverObjective, OrbitalElement,
        PreparedPlanningContext,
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
// Element-representation and geometry validation
// ---------------------------------------------------------------------------

/// Validate that no requested target loses meaning in the requested final
/// geometry. A target may make a currently singular element meaningful (for
/// example, targeting non-zero eccentricity together with argument of
/// periapsis), but an undefined final element is rejected rather than dropped.
pub(crate) fn validate_target_geometry(
    targets: &[ElementTarget],
    repr: ElementRepr,
    current: &[f64; 6],
) -> LeibnizResult<()> {
    repr.validate_targets(targets)?;
    if repr == ElementRepr::Equinoctial {
        return Ok(());
    }

    let final_eccentricity = targets
        .iter()
        .find(|target| target.element == OrbitalElement::Eccentricity)
        .map_or(current[1], |target| target.value);
    let final_inclination = targets
        .iter()
        .find(|target| target.element == OrbitalElement::Inclination)
        .map_or(current[2], |target| target.value);

    if final_eccentricity < 1.0e-4
        && targets.iter().any(|target| {
            matches!(
                target.element,
                OrbitalElement::ArgPeriapsis | OrbitalElement::TrueAnomaly
            )
        })
    {
        return Err(LeibnizError::validation(
            "Keplerian argument of periapsis and true anomaly require a non-circular target orbit",
        ));
    }
    if final_inclination.sin().abs() < 1.0e-6
        && targets
            .iter()
            .any(|target| target.element == OrbitalElement::Raan)
    {
        return Err(LeibnizError::validation(
            "Keplerian RAAN requires a non-equatorial target orbit",
        ));
    }
    Ok(())
}

pub(crate) fn infer_target_representation(targets: &[ElementTarget]) -> LeibnizResult<ElementRepr> {
    let has_keplerian = targets
        .iter()
        .any(|target| ElementRepr::Keplerian.supports(target.element));
    let has_equinoctial = targets
        .iter()
        .any(|target| ElementRepr::Equinoctial.supports(target.element));
    match (has_keplerian, has_equinoctial) {
        (true, true) => Err(LeibnizError::validation(
            "one target orbit cannot mix Keplerian and equinoctial elements",
        )),
        (false, true) => Ok(ElementRepr::Equinoctial),
        _ => Ok(ElementRepr::Keplerian),
    }
}

// ---------------------------------------------------------------------------
// Helper: compute Keplerian elements from PreparedPlanningContext
// ---------------------------------------------------------------------------

fn keplerian(ctx: &PreparedPlanningContext) -> LeibnizResult<[f64; 6]> {
    let (r, v) = split_pos_vel(&ctx.state);
    ic2par_ta(r, v, ctx.mu())
}

fn current_apoapsis(el: &[f64; 6]) -> f64 {
    el[0] * (1.0 + el[1])
}

fn current_periapsis(el: &[f64; 6]) -> f64 {
    el[0] * (1.0 - el[1])
}

fn require_bound_elliptic(el: &[f64; 6], operation: &str) -> LeibnizResult<()> {
    if !el[0].is_finite() || !el[1].is_finite() || el[0] <= 0.0 || !(0.0..1.0).contains(&el[1]) {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite bound elliptic osculating orbit"
        )));
    }
    Ok(())
}

fn coast_to_apsis_if_needed(
    ctx: &PreparedPlanningContext,
    el: &[f64; 6],
    event: EventCondition,
    label: &str,
) -> LeibnizResult<Option<RecipeStep>> {
    require_bound_elliptic(el, label)?;
    if el[1] < 1.0e-10 {
        return Ok(None);
    }
    let radius = norm3(split_pos_vel(&ctx.state).0);
    let target_radius = match event {
        EventCondition::Periapsis => current_periapsis(el),
        EventCondition::Apoapsis => current_apoapsis(el),
        _ => {
            return Err(LeibnizError::runtime(
                "apsis coast helper received a non-apsis event",
            ));
        }
    };
    if (radius - target_radius).abs() <= 1.0e-9 * target_radius.max(1.0) {
        return Ok(None);
    }
    Ok(Some(RecipeStep::coast(super::types::CoastUntil::Event(
        event, 1,
    ))))
}

/// Build a plane-match step sequence whose burn occurs at the actual
/// intersection of the current and target planes.
pub(crate) fn match_plane_steps(
    ctx: &PreparedPlanningContext,
    target_h_hat: [f64; 3],
) -> LeibnizResult<Vec<RecipeStep>> {
    let target_h_hat = normalize3(target_h_hat).ok_or_else(|| {
        LeibnizError::validation("target orbit normal must be finite and non-zero")
    })?;
    let (r, v) = split_pos_vel(&ctx.state);
    let r_hat = normalize3(r)
        .ok_or_else(|| LeibnizError::validation("plane matching requires non-zero position"))?;
    let current_h_hat = normalize3(cross3(r, v)).ok_or_else(|| {
        LeibnizError::validation("plane matching requires non-zero angular momentum")
    })?;

    let mut steps = Vec::new();
    if dot3(r_hat, target_h_hat).abs() > 1.0e-9
        && dot3(current_h_hat, target_h_hat).abs() < 1.0 - 1.0e-12
    {
        steps.push(RecipeStep::coast(super::types::CoastUntil::Event(
            EventCondition::PlaneCrossing {
                normal: target_h_hat,
            },
            1,
        )));
    }
    steps.push(RecipeStep {
        kind: StepKind::MatchPlane { target_h_hat },
    });
    Ok(steps)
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetApoapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetApoapsis { target } = obj else {
            return Err(LeibnizError::validation(
                "SetApoapsisRecipe received a non-apoapsis objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        let el = keplerian(ctx)?;
        let r_pe = current_periapsis(&el);
        if target_radius < r_pe {
            return Err(LeibnizError::validation(format!(
                "requested apoapsis {target_radius:.6} km is below the fixed periapsis {r_pe:.6} km"
            )));
        }
        // New SMA from current periapsis and desired apoapsis
        let new_a = (r_pe + target_radius) / 2.0;

        let mut steps = Vec::new();
        if let Some(coast) = coast_to_apsis_if_needed(
            ctx,
            &el,
            EventCondition::Periapsis,
            "Coast to periapsis before setting apoapsis",
        )? {
            steps.push(coast);
        }
        steps.push(RecipeStep {
            kind: StepKind::TangentialBurn { target_sma: new_a },
        });
        Ok(steps)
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetPeriapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriapsis { target } = obj else {
            return Err(LeibnizError::validation(
                "SetPeriapsisRecipe received a non-periapsis objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        let el = keplerian(ctx)?;
        let r_ap = current_apoapsis(&el);
        if target_radius > r_ap {
            return Err(LeibnizError::validation(format!(
                "requested periapsis {target_radius:.6} km is above the fixed apoapsis {r_ap:.6} km"
            )));
        }
        let new_a = (target_radius + r_ap) / 2.0;

        let mut steps = Vec::new();
        if let Some(coast) = coast_to_apsis_if_needed(
            ctx,
            &el,
            EventCondition::Apoapsis,
            "Coast to apoapsis before setting periapsis",
        )? {
            steps.push(coast);
        }
        steps.push(RecipeStep {
            kind: StepKind::TangentialBurn { target_sma: new_a },
        });
        Ok(steps)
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetSemiMajorAxis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PreparedPlanningContext,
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetEccentricity { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PreparedPlanningContext,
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetInclination { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetInclination { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetInclinationRecipe received a non-inclination objective",
            ));
        };
        let el = keplerian(ctx)?;
        let target_h_hat = orbit_normal(target_deg.to_radians(), el[3]);
        match_plane_steps(ctx, target_h_hat)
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetRaan { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetRaan { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetRaanRecipe received a non-RAAN objective",
            ));
        };
        let el = keplerian(ctx)?;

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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetArgPeriapsis { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetArgPeriapsis { target_deg } = obj else {
            return Err(LeibnizError::validation(
                "SetArgPeriapsisRecipe received a non-argument-of-periapsis objective",
            ));
        };
        let el = keplerian(ctx)?;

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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetPeriod { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::SetPeriod { target_seconds } = obj else {
            return Err(LeibnizError::validation(
                "SetPeriodRecipe received a non-period objective",
            ));
        };
        // T = 2π√(a³/μ) → a = (μ (T/2π)²)^(1/3)
        let target_a = (ctx.mu() * (target_seconds / (2.0 * PI)).powi(2)).cbrt();

        Ok(vec![RecipeStep {
            kind: StepKind::TangentialBurn {
                target_sma: target_a,
            },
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Circularize { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Circularize { at } = obj else {
            return Err(LeibnizError::validation(
                "CircularizeRecipe received a non-circularize objective",
            ));
        };

        let el = keplerian(ctx)?;
        require_bound_elliptic(&el, "circularization")?;
        let event = match at {
            CircularizeLocation::Apoapsis => EventCondition::Apoapsis,
            CircularizeLocation::Periapsis => EventCondition::Periapsis,
            CircularizeLocation::Optimal => {
                let r_pe = current_periapsis(&el);
                let r_ap = current_apoapsis(&el);
                let speed_at = |radius: f64| (ctx.mu() * (2.0 / radius - 1.0 / el[0])).sqrt();
                let circular_speed = |radius: f64| (ctx.mu() / radius).sqrt();
                let periapsis_dv = (circular_speed(r_pe) - speed_at(r_pe)).abs();
                let apoapsis_dv = (circular_speed(r_ap) - speed_at(r_ap)).abs();
                if apoapsis_dv <= periapsis_dv {
                    EventCondition::Apoapsis
                } else {
                    EventCondition::Periapsis
                }
            }
        };
        let label = match event {
            EventCondition::Apoapsis => "Circularize at apoapsis",
            EventCondition::Periapsis => "Circularize at periapsis",
            _ => unreachable!("circularization selects only an apsis"),
        };

        let mut steps = Vec::new();
        if let Some(coast) = coast_to_apsis_if_needed(ctx, &el, event, label)? {
            steps.push(coast);
        }
        steps.push(RecipeStep {
            kind: StepKind::CircularizeBurn,
        });
        Ok(steps)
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::TargetOrbit { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::TargetOrbit { targets, repr } = obj else {
            return Err(LeibnizError::validation(
                "TargetOrbitRecipe received a non-target-orbit objective",
            ));
        };

        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu())?;
        validate_target_geometry(targets, *repr, &el)?;

        let max_burns = if targets.len() <= 2 { 1 } else { 2 };

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: targets.clone(),
                max_burns,
            },
        }])
    }
}
