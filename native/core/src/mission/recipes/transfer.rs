/// Recipes for Tier 2 objectives: standard orbital transfers.
use std::f64::consts::PI;

use super::types::{Recipe, RecipeStep, StepConstraints, StepKind};
use crate::{
    runtime::errors::LeibnizResult,
    math::numerics::math::{orbital_period, split_pos_vel},
    mission::objectives::types::{ManeuverObjective, PlanningContext},
    dynamics::transfers::kepler::ic2par_ta,
};

// ---------------------------------------------------------------------------
// Hohmann Transfer
// ---------------------------------------------------------------------------

pub struct HohmannTransferRecipe;

impl Recipe for HohmannTransferRecipe {
    fn name(&self) -> &'static str {
        "Hohmann transfer"
    }
    fn description(&self) -> &'static str {
        "Two-burn coplanar transfer between circular orbits"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::HohmannTransfer { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::HohmannTransfer { target } = obj else {
            unreachable!()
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

pub struct BiEllipticTransferRecipe;

impl Recipe for BiEllipticTransferRecipe {
    fn name(&self) -> &'static str {
        "Bi-elliptic transfer"
    }
    fn description(&self) -> &'static str {
        "Three-burn transfer via an intermediate apoapsis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::BiEllipticTransfer { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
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
            unreachable!()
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

pub struct PhasingManeuverRecipe;

impl Recipe for PhasingManeuverRecipe {
    fn name(&self) -> &'static str {
        "Phasing maneuver"
    }
    fn description(&self) -> &'static str {
        "Two-burn maneuver to change phase angle by briefly changing the orbital period"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::PhasingManeuver { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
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
            unreachable!()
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

pub struct GeneralTransferRecipe;

impl Recipe for GeneralTransferRecipe {
    fn name(&self) -> &'static str {
        "General transfer"
    }
    fn description(&self) -> &'static str {
        "Multi-burn optimized transfer to an arbitrary target orbit"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::GeneralTransfer { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.8
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::GeneralTransfer { target_orbit } = obj else {
            unreachable!()
        };
        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu);
        let filtered = crate::mission::recipes::element::filter_degenerate_targets(target_orbit, &el);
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
