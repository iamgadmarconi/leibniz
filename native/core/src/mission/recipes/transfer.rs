/// Recipes for Tier 2 objectives: standard orbital transfers.
use std::f64::consts::PI;

use super::{
    registry::RecipeRegistry,
    types::{Recipe, RecipeStep, StepKind, define_recipe, recipe_meta_methods},
};
use crate::{
    dynamics::transfers::kepler::ic2par_ta,
    math::numerics::math::{elliptic_orbital_period, split_pos_vel},
    mission::objectives::types::{ManeuverObjective, PreparedPlanningContext},
    runtime::errors::{LeibnizError, LeibnizResult},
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::HohmannTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::HohmannTransfer { target } = obj else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "HohmannTransferRecipe received a non-Hohmann objective",
            ));
        };
        let target_radius = ctx.resolve_radius(target)?;
        Ok(vec![RecipeStep {
            kind: StepKind::AnalyticalHohmann { target_radius },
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::BiEllipticTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::PhasingManeuver { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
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
        let el = ic2par_ta(r, v, ctx.mu())?;
        let a = el[0];
        let eccentricity = el[1];
        let current_period =
            elliptic_orbital_period(a, eccentricity, ctx.mu()).map_err(|error| {
                LeibnizError::validation(format!(
                    "phasing maneuver requires a finite elliptic initial orbit: {error}"
                ))
            })?;
        let k = n_revs.unwrap_or(1) as f64;

        // Phase shift requires changing the period for k revolutions
        // Δphase = 2π·k·(1 - T_phasing/T_current) → T_phasing = T_current·(1 - Δphase/(2π·k))
        let phase_rad = target_phase_deg.to_radians();
        let phasing_period = current_period * (1.0 - phase_rad / (2.0 * PI * k));
        if !phasing_period.is_finite() || phasing_period <= 0.0 {
            return Err(LeibnizError::validation(
                "phasing maneuver derived period must be finite and positive",
            ));
        }
        let phasing_a = (ctx.mu() * (phasing_period / (2.0 * PI)).powi(2)).cbrt();
        if !phasing_a.is_finite() || phasing_a <= 0.0 {
            return Err(LeibnizError::validation(
                "phasing maneuver derived semi-major axis must be finite and positive",
            ));
        }

        // Two burns: enter phasing orbit, then return to original orbit
        Ok(vec![
            RecipeStep {
                kind: StepKind::TangentialBurn {
                    target_sma: phasing_a,
                },
            },
            RecipeStep {
                kind: StepKind::Coast {
                    until: super::types::CoastUntil::Duration(phasing_period * k),
                },
            },
            RecipeStep {
                kind: StepKind::TangentialBurn { target_sma: a },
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
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::GeneralTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::GeneralTransfer { target_orbit } = obj else {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "GeneralTransferRecipe received a non-general-transfer objective",
            ));
        };
        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, ctx.mu())?;
        let repr = crate::mission::recipes::element::infer_target_representation(target_orbit)?;
        crate::mission::recipes::element::validate_target_geometry(target_orbit, repr, &el)?;
        let max_burns = if target_orbit.len() <= 3 { 2 } else { 3 };
        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: target_orbit.clone(),
                max_burns,
            },
        }])
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{PhasingManeuverRecipe, Recipe};
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::{IntegratorConfig, IntegratorMethod},
        },
        mission::objectives::types::{ManeuverObjective, PreparedPlanningContext, TimeWindow},
        runtime::units::GravitationalParameterKm3S2,
    };

    const MU: f64 = 398_600.441_8;

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn context(state: [f64; 6]) -> PreparedPlanningContext {
        let environment: Arc<dyn EnvironmentQuery> = Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: grav(MU) },
            None,
            Vec::new(),
            None,
            None,
            None,
        ));
        PreparedPlanningContext::new(
            state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 60.0,
                min_step: 1.0e-8,
                max_steps: 10_000,
            },
            TimeWindow::new(0.0, 100.0).unwrap(),
            ModelSpec::TwoBody { mu: grav(MU) },
            0.0,
            environment,
        )
        .expect("phasing test context should be internally consistent")
    }

    #[test]
    fn phasing_recipe_rejects_nonelliptic_and_nonpositive_periods() {
        let recipe = PhasingManeuverRecipe;
        let objective = ManeuverObjective::PhasingManeuver {
            target_phase_deg: 90.0,
            n_revs: Some(1),
        };
        let hyperbolic = context([7_000.0, 0.0, 0.0, 0.0, 12.0, 0.0]);
        let error = recipe
            .decompose(&objective, &hyperbolic)
            .expect_err("phasing must reject non-elliptic initial geometry");
        assert!(error.to_string().contains("elliptic"));

        let circular_speed = (MU / 7_000.0).sqrt();
        let circular = context([7_000.0, 0.0, 0.0, 0.0, circular_speed, 0.0]);
        let zero_period = ManeuverObjective::PhasingManeuver {
            target_phase_deg: 360.0,
            n_revs: Some(1),
        };
        let error = recipe
            .decompose(&zero_period, &circular)
            .expect_err("a zero derived phasing period must be rejected");
        assert!(error.to_string().contains("finite and positive"));
    }
}
