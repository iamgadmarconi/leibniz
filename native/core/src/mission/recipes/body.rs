/// Recipes for Tier 3 objectives: body-relative maneuvers.
use super::registry::RecipeRegistry;
use super::types::{CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind, define_recipe};
use crate::{
    dynamics::transfers::{
        kepler::ic2par_ta,
        scan::{PlanningBodyTransferScanRequest, scan_state_to_body},
    },
    math::numerics::math::{orbit_normal, split_pos_vel},
    mission::objectives::types::{
        ElementTarget, EpochRef, ManeuverObjective, OrbitalElement, PlanningContext,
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
    ctx: &PlanningContext,
    body: &str,
    epoch_ref: &EpochRef,
) -> LeibnizResult<[f64; 6]> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;
    let epoch = match epoch_ref {
        EpochRef::Fixed(value) => *value,
        EpochRef::AtManeuver => ctx.epoch,
    };
    let state = table.state_at(epoch);
    let (r, v) = crate::math::numerics::math::split_pos_vel(&state);
    Ok(ic2par_ta(r, v, ctx.mu))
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
        matches!(obj, ManeuverObjective::MatchElement { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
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
            let current_el = ic2par_ta(r, v, ctx.mu);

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

            return Ok(vec![RecipeStep {
                kind: StepKind::MatchPlane { target_h_hat },
                label: format!("Match {element:?} of {body}"),
                constraints: StepConstraints::default(),
            }]);
        }

        // Route to the same analytical solvers the dedicated element recipes use.
        match element {
            OrbitalElement::SemiMajorAxis => {
                let target_sma = body_el[0];
                Ok(vec![RecipeStep {
                    kind: StepKind::TangentialBurn { target_sma },
                    label: format!("Match SMA of {body} ({target_sma:.1} km)"),
                    constraints: StepConstraints::default(),
                }])
            }
            OrbitalElement::Eccentricity | OrbitalElement::ArgPeriapsis => {
                let (r, v) = split_pos_vel(&ctx.state);
                let current_el = ic2par_ta(r, v, ctx.mu);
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
                    label: format!("Match {element:?} of {body}"),
                    constraints: StepConstraints::default(),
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
        matches!(obj, ManeuverObjective::MatchPlane { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MatchPlane { body, epoch_ref } = obj else {
            return Err(LeibnizError::validation(
                "MatchPlaneRecipe received a non-match-plane objective",
            ));
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_h_hat = orbit_normal(body_el[2], body_el[3]);

        Ok(vec![RecipeStep {
            kind: StepKind::MatchPlane { target_h_hat },
            label: format!("Match plane of {body}"),
            constraints: StepConstraints::default(),
        }])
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
        matches!(obj, ManeuverObjective::CoplanarTransfer { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::CoplanarTransfer { body, epoch_ref } = obj else {
            return Err(LeibnizError::validation(
                "CoplanarTransferRecipe received a non-coplanar-transfer objective",
            ));
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_a = body_el[0];
        let target_h_hat = orbit_normal(body_el[2], body_el[3]);

        Ok(vec![
            RecipeStep {
                kind: StepKind::MatchPlane { target_h_hat },
                label: format!("Match plane of {body}"),
                constraints: StepConstraints::default(),
            },
            RecipeStep {
                kind: StepKind::AnalyticalHohmann {
                    target_radius: target_a,
                },
                label: format!("Hohmann transfer to {body}'s SMA ({target_a:.1} km)"),
                constraints: StepConstraints::default(),
            },
        ])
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
        matches!(obj, ManeuverObjective::Rendezvous { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Rendezvous { body, window } = obj else {
            return Err(LeibnizError::validation(
                "RendezvousRecipe received a non-rendezvous objective",
            ));
        };

        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu,
            body: body.clone(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: true,
            time_origin_epoch: ctx.time_origin_epoch,
            environment: ctx.environment.clone(),
        })?;

        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep::coast(
                CoastUntil::Duration(scan.dep_offset),
                format!("Coast {:.1} s to optimal departure", scan.dep_offset),
            ));
        }

        steps.push(RecipeStep::lambert(
            Some(scan.target_position),
            Some(scan.target_velocity),
            [scan.tof * 0.9, scan.tof * 1.1],
            format!(
                "Lambert transfer to {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
        ));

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
        matches!(obj, ManeuverObjective::Flyby { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Flyby {
            body,
            periapsis_km: _,
            window,
        } = obj
        else {
            return Err(LeibnizError::validation(
                "FlybyRecipe received a non-flyby objective",
            ));
        };

        // Flyby: minimize departure C3 only (no arrival velocity matching)
        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu,
            body: body.clone(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: false,
            time_origin_epoch: ctx.time_origin_epoch,
            environment: ctx.environment.clone(),
        })?;

        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep::coast(
                CoastUntil::Duration(scan.dep_offset),
                format!("Coast {:.1} s to optimal departure", scan.dep_offset),
            ));
        }

        steps.push(RecipeStep::lambert(
            Some(scan.target_position),
            None, // flyby: don't match arrival velocity
            [scan.tof * 0.9, scan.tof * 1.1],
            format!(
                "Lambert transfer to flyby {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
        ));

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
        matches!(obj, ManeuverObjective::OrbitInsertion { .. })
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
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
        let scan = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: ctx.state,
            epoch: ctx.epoch,
            mu: ctx.mu,
            body: body.clone(),
            earliest_epoch: window.earliest,
            latest_epoch: window.latest,
            include_arrival_dv: true,
            time_origin_epoch: ctx.time_origin_epoch,
            environment: ctx.environment.clone(),
        })?;

        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep::coast(
                CoastUntil::Duration(scan.dep_offset),
                format!("Coast {:.1} s to optimal departure", scan.dep_offset),
            ));
        }

        steps.push(RecipeStep::lambert(
            Some(scan.target_position),
            None,
            [scan.tof * 0.9, scan.tof * 1.1],
            format!(
                "Lambert transfer to {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
        ));

        steps.push(RecipeStep {
            kind: StepKind::Capture {
                v_inf: None,
                target_elements: target_orbit.clone(),
                body: Some(body.clone()),
            },
            label: format!("Capture into orbit around {body}"),
            constraints: StepConstraints::default(),
        });

        Ok(steps)
    }
}
