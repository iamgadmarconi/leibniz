/// Recipes for Tier 2 objectives: standard orbital transfers.
use std::f64::consts::PI;

use super::{
    registry::RecipeRegistry,
    types::{Recipe, RecipeStep, StepConstraints, StepKind, define_recipe},
};
use crate::{
    dynamics::transfers::kepler::ic2par_ta,
    math::numerics::math::{orbital_period, split_pos_vel},
    mission::objectives::types::{ManeuverObjective, PlanningContext},
    runtime::errors::LeibnizResult,
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(HohmannTransferRecipe));
    registry.register(Box::new(BiEllipticTransferRecipe));
    registry.register(Box::new(PhasingManeuverRecipe));
    registry.register(Box::new(GeneralTransferRecipe));
}

// ---------------------------------------------------------------------------
// Hohmann Transfer
// ---------------------------------------------------------------------------

define_recipe!(
    HohmannTransferRecipe,
    "Hohmann transfer",
    "Two-burn coplanar transfer between circular orbits",
    1.0
);

impl Recipe for HohmannTransferRecipe {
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
        matches!(obj, ManeuverObjective::HohmannTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::HohmannTransfer { target } = obj else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "HohmannTransferRecipe received a non-Hohmann objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        Ok(vec![RecipeStep {
            kind: StepKind::AnalyticalHohmann { target_radius },
            label: format!("Hohmann transfer to r = {target_radius:.1} km"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// Bi-Elliptic Transfer
// ---------------------------------------------------------------------------

define_recipe!(
    BiEllipticTransferRecipe,
    "Bi-elliptic transfer",
    "Three-burn transfer via an intermediate apoapsis",
    1.0
);

impl Recipe for BiEllipticTransferRecipe {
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
        matches!(obj, ManeuverObjective::BiEllipticTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::BiEllipticTransfer {
            target,
            intermediate,
        } = obj
        else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "BiEllipticTransferRecipe received a non-bi-elliptic objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        let intermediate_radius = ctx.resolve_radius(intermediate)?;
        Ok(vec![RecipeStep {
            kind: StepKind::AnalyticalBiElliptic {
                target_radius,
                intermediate_radius,
            },
            label: format!(
                "Bi-elliptic transfer to r = {target_radius:.1} km via r_b = {intermediate_radius:.1} km"
            ),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// Phasing Maneuver
// ---------------------------------------------------------------------------

define_recipe!(
    PhasingManeuverRecipe,
    "Phasing maneuver",
    "Two-burn maneuver to change phase angle by briefly changing the orbital period",
    1.0
);

impl Recipe for PhasingManeuverRecipe {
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
        matches!(obj, ManeuverObjective::PhasingManeuver { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::PhasingManeuver {
            target_phase_deg,
            n_revs,
        } = obj
        else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "PhasingManeuverRecipe received a non-phasing objective",
            ));
        };

        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu);
        let a = el[0];
        let current_period = orbital_period(a, ctx.mu);
        let k = n_revs.unwrap_or(1) as f64;

        // Phase shift requires changing the period for k revolutions
        // Δphase = 2π·k·(1 - T_phasing/T_current) → T_phasing = T_current·(1 - Δphase/(2π·k))
        let phase_rad = target_phase_deg.to_radians();
        let phasing_period = current_period * (1.0 - phase_rad / (2.0 * PI * k));
        let phasing_a = (ctx.mu * (phasing_period / (2.0 * PI)).powi(2)).cbrt();

        // Two burns: enter phasing orbit, then return to original orbit
        Ok(vec![
            RecipeStep {
                kind: StepKind::TangentialBurn {
                    target_sma: phasing_a,
                },
                label: "Enter phasing orbit".into(),
                constraints: StepConstraints::default(),
            },
            RecipeStep {
                kind: StepKind::Coast {
                    until: super::types::CoastUntil::Duration(phasing_period * k),
                },
                label: format!("Coast for {k} phasing revolutions"),
                constraints: StepConstraints::default(),
            },
            RecipeStep {
                kind: StepKind::TangentialBurn { target_sma: a },
                label: "Return to original orbit".into(),
                constraints: StepConstraints::default(),
            },
        ])
    }
}

// ---------------------------------------------------------------------------
// General Transfer
// ---------------------------------------------------------------------------

define_recipe!(
    GeneralTransferRecipe,
    "General transfer",
    "Multi-burn optimized transfer to an arbitrary target orbit",
    0.8
);

impl Recipe for GeneralTransferRecipe {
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
        matches!(obj, ManeuverObjective::GeneralTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::GeneralTransfer { target_orbit } = obj else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "GeneralTransferRecipe received a non-general-transfer objective",
            ));
        };
        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu);
        let filtered =
            crate::mission::recipes::element::filter_degenerate_targets(target_orbit, &el);
        let max_burns = if filtered.len() <= 3 { 2 } else { 3 };
        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: filtered.clone(),
                max_burns,
            },
            label: format!("General transfer ({} element targets)", filtered.len()),
            constraints: StepConstraints::default(),
        }])
    }
}
