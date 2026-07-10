/// Recipes for Tier 3 objectives: body-relative maneuvers.
use super::registry::RecipeRegistry;
use super::types::{CoastUntil, Recipe, RecipeStep, StepKind, define_recipe, recipe_meta_methods};
use crate::{
    dynamics::transfers::{
        kepler::ic2par_ta,
        scan::{PlanningBodyTransferScanRequest, scan_state_to_body},
    },
    environment::bodies::BodyRegistryKey,
    math::numerics::math::{orbit_normal, split_pos_vel},
    mission::objectives::types::{
        ElementTarget, EncounterTarget, EpochRef, ManeuverObjective, OrbitalElement,
        PreparedPlanningContext, SelectedEncounter,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Self-registration
// ---------------------------------------------------------------------------

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(MatchElementRecipe));
    registry.register(Box::new(MatchPlaneRecipe));
    registry.register(Box::new(CoplanarTransferRecipe));
    registry.register(Box::new(RendezvousRecipe));
    registry.register(Box::new(FlybyRecipe));
    registry.register(Box::new(OrbitInsertionRecipe));
}

// ---------------------------------------------------------------------------
// Helper
// ---------------------------------------------------------------------------

fn body_elements(
    ctx: &PreparedPlanningContext,
    body: &BodyRegistryKey,
    epoch_ref: &EpochRef,
) -> LeibnizResult<[f64; 6]> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;
    let epoch = match epoch_ref {
        EpochRef::Fixed(value) => *value,
        EpochRef::AtManeuver => ctx.epoch,
    };
    let state = table.state_at(epoch)?;
    let (r, v) = crate::math::numerics::math::split_pos_vel(&state);
    ic2par_ta(r, v, ctx.mu())
}

// ---------------------------------------------------------------------------
// MatchElement
// ---------------------------------------------------------------------------

define_recipe!(
    MatchElementRecipe,
    "Match element of body",
    "Single burn to match a specific orbital element of a reference body",
    1.0
);

impl Recipe for MatchElementRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MatchElement { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MatchElement {
            body,
            element,
            epoch_ref,
        } = obj
        else {
            return Err(LeibnizError::validation(
                "MatchElementRecipe received a non-match-element objective",
            ));
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;

        // Inclination and RAAN are plane-change maneuvers — use the
        // analytical orbit-normal rotation instead of the NLP.
        if *element == OrbitalElement::Inclination || *element == OrbitalElement::Raan {
            let (r, v) = split_pos_vel(&ctx.state);
            let current_el = ic2par_ta(r, v, ctx.mu())?;

            let target_inc = if *element == OrbitalElement::Inclination {
                body_el[2]
            } else {
                current_el[2]
            };
            let target_raan = if *element == OrbitalElement::Raan {
                body_el[3]
            } else {
                current_el[3]
            };

            let target_h_hat = orbit_normal(target_inc, target_raan);

            return super::element::match_plane_steps(ctx, target_h_hat);
        }

        // Route to the same analytical solvers the dedicated element recipes use.
        match element {
            OrbitalElement::SemiMajorAxis => {
                let target_sma = body_el[0];
                Ok(vec![RecipeStep {
                    kind: StepKind::TangentialBurn { target_sma },
                }])
            }
            OrbitalElement::Eccentricity | OrbitalElement::ArgPeriapsis => {
                let (r, v) = split_pos_vel(&ctx.state);
                let current_el = ic2par_ta(r, v, ctx.mu())?;
                let value = if *element == OrbitalElement::Eccentricity {
                    body_el[1]
                } else {
                    body_el[4]
                };
                // Preserve geometry while changing the target element
                let mut targets = vec![ElementTarget {
                    element: *element,
                    value,
                }];
                targets.push(ElementTarget {
                    element: OrbitalElement::SemiMajorAxis,
                    value: current_el[0],
                });
                if *element != OrbitalElement::Eccentricity {
                    targets.push(ElementTarget {
                        element: OrbitalElement::Eccentricity,
                        value: current_el[1],
                    });
                }
                targets.push(ElementTarget {
                    element: OrbitalElement::Inclination,
                    value: current_el[2],
                });
                Ok(vec![RecipeStep {
                    kind: StepKind::ElementTarget {
                        targets,
                        max_burns: 2,
                    },
                }])
            }
            _ => Err(LeibnizError::validation(
                "equinoctial elements not supported for body matching",
            )),
        }
    }
}

// ---------------------------------------------------------------------------
// MatchPlane
// ---------------------------------------------------------------------------

define_recipe!(
    MatchPlaneRecipe,
    "Match orbital plane",
    "Analytical plane-change burn to match the orbital plane of a reference body",
    1.0
);

impl Recipe for MatchPlaneRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MatchPlane { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MatchPlane { body, epoch_ref } = obj else {
            return Err(LeibnizError::validation(
                "MatchPlaneRecipe received a non-match-plane objective",
            ));
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_h_hat = orbit_normal(body_el[2], body_el[3]);

        super::element::match_plane_steps(ctx, target_h_hat)
    }
}

// ---------------------------------------------------------------------------
// CoplanarTransfer
// ---------------------------------------------------------------------------

define_recipe!(
    CoplanarTransferRecipe,
    "Coplanar transfer to body orbit",
    "Match the orbital plane then Hohmann transfer to the body's semi-major axis",
    0.9
);

impl Recipe for CoplanarTransferRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::CoplanarTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::CoplanarTransfer { body, epoch_ref } = obj else {
            return Err(LeibnizError::validation(
                "CoplanarTransferRecipe received a non-coplanar-transfer objective",
            ));
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_a = body_el[0];
        let target_h_hat = orbit_normal(body_el[2], body_el[3]);

        let mut steps = super::element::match_plane_steps(ctx, target_h_hat)?;
        steps.push(RecipeStep {
            kind: StepKind::AnalyticalHohmann {
                target_radius: target_a,
            },
        });
        Ok(steps)
    }
}

// ---------------------------------------------------------------------------
// Rendezvous
// ---------------------------------------------------------------------------

define_recipe!(
    RendezvousRecipe,
    "Rendezvous",
    "Lambert-based transfer to rendezvous with a body",
    0.9
);

impl Recipe for RendezvousRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Rendezvous { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Rendezvous { body, window } = obj else {
            return Err(LeibnizError::validation(
                "RendezvousRecipe received a non-rendezvous objective",
            ));
        };

        let body_ephemeris = ctx.body_transfer_ephemeris(body, window.earliest, window.latest)?;
        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: true,
            body_ephemeris,
        })?;

        let target =
            EncounterTarget::rendezvous(body.clone(), scan.arrival_epoch, scan.target_state)?;
        let selected = SelectedEncounter::new(scan.departure_epoch, target)?;
        let mut steps = Vec::new();

        if scan.departure_epoch > ctx.epoch {
            steps.push(RecipeStep::coast(CoastUntil::Epoch(scan.departure_epoch)));
        }

        steps.push(RecipeStep::lambert(selected));

        Ok(steps)
    }
}

// ---------------------------------------------------------------------------
// Flyby
// ---------------------------------------------------------------------------

define_recipe!(
    FlybyRecipe,
    "Flyby",
    "Lambert-based transfer for a flyby encounter",
    0.9
);

impl Recipe for FlybyRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Flyby { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Flyby {
            body,
            periapsis_km,
            window,
        } = obj
        else {
            return Err(LeibnizError::validation(
                "FlybyRecipe received a non-flyby objective",
            ));
        };

        // Select the lowest-C3 departure, then bind it to one exact physical
        // encounter whose arrival handoff is replayed by the planner.
        let body_ephemeris = ctx.body_transfer_ephemeris(body, window.earliest, window.latest)?;
        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: false,
            body_ephemeris,
        })?;

        let encounter_body = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "flyby body '{body}' is missing prepared state or physical metadata"
            ))
        })?;
        let target = EncounterTarget::hyperbolic_periapsis(
            body.clone(),
            scan.arrival_epoch,
            scan.target_state,
            scan.inbound_v_inf,
            *periapsis_km,
            0.0,
            encounter_body.mu(),
            encounter_body.radius_km(),
        )?;
        let selected = SelectedEncounter::new(scan.departure_epoch, target)?;
        let mut steps = Vec::new();

        if scan.departure_epoch > ctx.epoch {
            steps.push(RecipeStep::coast(CoastUntil::Epoch(scan.departure_epoch)));
        }

        steps.push(RecipeStep::lambert(selected));

        Ok(steps)
    }
}

// ---------------------------------------------------------------------------
// OrbitInsertion
// ---------------------------------------------------------------------------

define_recipe!(
    OrbitInsertionRecipe,
    "Orbit insertion",
    "Lambert transfer followed by a capture burn into a target orbit around a body",
    0.9
);

impl Recipe for OrbitInsertionRecipe {
    recipe_meta_methods!();
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PreparedPlanningContext) -> bool {
        matches!(obj, ManeuverObjective::OrbitInsertion { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::OrbitInsertion {
            body,
            target_orbit,
            window,
        } = obj
        else {
            return Err(LeibnizError::validation(
                "OrbitInsertionRecipe received a non-orbit-insertion objective",
            ));
        };

        // Include arrival dv in metric: lower v_inf → cheaper capture
        let body_ephemeris = ctx.body_transfer_ephemeris(body, window.earliest, window.latest)?;
        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: true,
            body_ephemeris,
        })?;

        let encounter_body = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "insertion body '{body}' is missing prepared state or physical metadata"
            ))
        })?;
        let periapsis_km = insertion_periapsis(target_orbit)?;
        let encounter = EncounterTarget::hyperbolic_periapsis(
            body.clone(),
            scan.arrival_epoch,
            scan.target_state,
            scan.inbound_v_inf,
            periapsis_km,
            0.0,
            encounter_body.mu(),
            encounter_body.radius_km(),
        )?;
        let selected = SelectedEncounter::new(scan.departure_epoch, encounter.clone())?;
        let mut steps = Vec::new();

        if scan.departure_epoch > ctx.epoch {
            steps.push(RecipeStep::coast(CoastUntil::Epoch(scan.departure_epoch)));
        }

        steps.push(RecipeStep::lambert(selected));

        steps.push(RecipeStep {
            kind: StepKind::Capture {
                encounter,
                target_elements: target_orbit.clone(),
            },
        });

        Ok(steps)
    }
}

fn insertion_periapsis(target_orbit: &[ElementTarget]) -> LeibnizResult<f64> {
    let semi_major_axis = target_orbit
        .iter()
        .find_map(|target| {
            (target.element == OrbitalElement::SemiMajorAxis).then_some(target.value)
        })
        .ok_or_else(|| {
            LeibnizError::validation(
                "orbit insertion requires a semi-major-axis target to define encounter periapsis",
            )
        })?;
    let eccentricity = target_orbit
        .iter()
        .find_map(|target| (target.element == OrbitalElement::Eccentricity).then_some(target.value))
        .unwrap_or(0.0);
    let periapsis = semi_major_axis * (1.0 - eccentricity);
    if !periapsis.is_finite() || periapsis <= 0.0 {
        return Err(LeibnizError::validation(
            "orbit insertion target does not define a finite positive periapsis",
        ));
    }
    Ok(periapsis)
}

#[cfg(test)]
mod tests {
    #[test]
    fn body_transfer_recipes_require_prepared_exact_ephemerides_and_finite_c3() {
        let source = include_str!("body.rs");
        let production = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert_eq!(
            production.matches("ctx.body_transfer_ephemeris(").count(),
            3,
            "rendezvous, flyby, and insertion must all consume prepared exact ephemerides"
        );
        assert!(
            !production.contains("best_c3.unwrap_or"),
            "a missing C3 must not be reported as zero"
        );
        assert!(
            !production.contains("provider.state_at"),
            "recipes must not interpolate or clamp a propagation provider"
        );
    }
}
