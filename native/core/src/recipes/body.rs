/// Recipes for Tier 3 objectives: body-relative maneuvers.
use crate::errors::{LeibnizError, LeibnizResult};
use crate::maneuvers::EventCondition;
use crate::objectives::types::{
    ElementTarget, EpochRef, ManeuverObjective, OrbitalElement, PlanningContext,
};
use crate::transfers::kepler::ic2par_ta;

use super::types::{CoastUntil, Recipe, RecipeStep, ScanVariable, StepConstraints, StepKind};

// ---------------------------------------------------------------------------
// Helper: resolve body elements at a given epoch reference
// ---------------------------------------------------------------------------

fn body_elements(
    ctx: &PlanningContext,
    body: &str,
    epoch_ref: &EpochRef,
) -> LeibnizResult<[f64; 6]> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;

    let et = match epoch_ref {
        EpochRef::Fixed(t) => *t,
        EpochRef::AtManeuver => ctx.epoch,
    };

    let state = table.state_at(et);
    let r = [state[0], state[1], state[2]];
    let v = [state[3], state[4], state[5]];
    // Use the Sun's mu for heliocentric body elements (the body orbits the Sun).
    // For now we use ctx.mu which should be set to the parent body's mu.
    Ok(ic2par_ta(r, v, ctx.mu))
}

// ---------------------------------------------------------------------------
// MatchElement
// ---------------------------------------------------------------------------

pub struct MatchElementRecipe;

impl Recipe for MatchElementRecipe {
    fn name(&self) -> &'static str {
        "Match element of body"
    }
    fn description(&self) -> &'static str {
        "Single burn to match a specific orbital element of a reference body"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MatchElement { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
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
            unreachable!()
        };

        let el = body_elements(ctx, body, epoch_ref)?;
        let value = match element {
            OrbitalElement::SemiMajorAxis => el[0],
            OrbitalElement::Eccentricity => el[1],
            OrbitalElement::Inclination => el[2],
            OrbitalElement::Raan => el[3],
            OrbitalElement::ArgPeriapsis => el[4],
            OrbitalElement::TrueAnomaly => el[5],
            _ => {
                return Err(LeibnizError::validation(
                    "equinoctial elements not supported for body matching",
                ));
            }
        };

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: vec![ElementTarget {
                    element: *element,
                    value,
                }],
                max_burns: 1,
            },
            label: format!("Match {element:?} of {body}"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// MatchPlane
// ---------------------------------------------------------------------------

pub struct MatchPlaneRecipe;

impl Recipe for MatchPlaneRecipe {
    fn name(&self) -> &'static str {
        "Match orbital plane"
    }
    fn description(&self) -> &'static str {
        "Plane-change burn(s) to match the inclination and RAAN of a reference body"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::MatchPlane { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::MatchPlane { body, epoch_ref } = obj else {
            unreachable!()
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_inc = body_el[2]; // radians
        let target_raan = body_el[3]; // radians

        Ok(vec![RecipeStep {
            kind: StepKind::ElementTarget {
                targets: vec![
                    ElementTarget {
                        element: OrbitalElement::Inclination,
                        value: target_inc,
                    },
                    ElementTarget {
                        element: OrbitalElement::Raan,
                        value: target_raan,
                    },
                ],
                max_burns: 1,
            },
            label: format!("Match plane of {body}"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// CoplanarTransfer
// ---------------------------------------------------------------------------

pub struct CoplanarTransferRecipe;

impl Recipe for CoplanarTransferRecipe {
    fn name(&self) -> &'static str {
        "Coplanar transfer to body orbit"
    }
    fn description(&self) -> &'static str {
        "Match the orbital plane then Hohmann transfer to the body's semi-major axis"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::CoplanarTransfer { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.9
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::CoplanarTransfer { body, epoch_ref } = obj else {
            unreachable!()
        };

        let body_el = body_elements(ctx, body, epoch_ref)?;
        let target_inc = body_el[2];
        let target_raan = body_el[3];
        let target_a = body_el[0];

        Ok(vec![
            RecipeStep {
                kind: StepKind::ElementTarget {
                    targets: vec![
                        ElementTarget {
                            element: OrbitalElement::Inclination,
                            value: target_inc,
                        },
                        ElementTarget {
                            element: OrbitalElement::Raan,
                            value: target_raan,
                        },
                    ],
                    max_burns: 1,
                },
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

pub struct RendezvousRecipe;

impl Recipe for RendezvousRecipe {
    fn name(&self) -> &'static str {
        "Rendezvous"
    }
    fn description(&self) -> &'static str {
        "Lambert-based transfer to rendezvous with a body"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Rendezvous { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.9
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::Rendezvous { body, window } = obj else {
            unreachable!()
        };

        let table = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!("body '{body}' not found in ephemeris"))
        })?;

        // Use the arrival window to bound the time of flight
        let min_tof = (window.earliest - ctx.epoch).max(1.0);
        let max_tof = window.latest - ctx.epoch;

        // Get the body's state at the window midpoint for the Lambert target
        let mid_epoch = (window.earliest + window.latest) / 2.0;
        let target_state = table.state_at(mid_epoch);
        let target_pos = [target_state[0], target_state[1], target_state[2]];
        let target_vel = [target_state[3], target_state[4], target_state[5]];

        Ok(vec![
            RecipeStep {
                kind: StepKind::Scan {
                    variable: ScanVariable::ArrivalEpoch,
                    bounds: [window.earliest, window.latest],
                    resolution: 100,
                },
                label: format!("Scan arrival epochs for {body}"),
                constraints: StepConstraints::default(),
            },
            RecipeStep {
                kind: StepKind::LambertArc {
                    target_position: Some(target_pos),
                    target_velocity: Some(target_vel),
                    tof_bounds: [min_tof, max_tof],
                },
                label: format!("Lambert transfer to {body}"),
                constraints: StepConstraints::default(),
            },
        ])
    }
}

// ---------------------------------------------------------------------------
// Flyby
// ---------------------------------------------------------------------------

pub struct FlybyRecipe;

impl Recipe for FlybyRecipe {
    fn name(&self) -> &'static str {
        "Flyby"
    }
    fn description(&self) -> &'static str {
        "Lambert-based transfer for a flyby encounter"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::Flyby { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.9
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
            unreachable!()
        };

        let table = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!("body '{body}' not found in ephemeris"))
        })?;

        let min_tof = (window.earliest - ctx.epoch).max(1.0);
        let max_tof = window.latest - ctx.epoch;

        let mid_epoch = (window.earliest + window.latest) / 2.0;
        let target_state = table.state_at(mid_epoch);
        let target_pos = [target_state[0], target_state[1], target_state[2]];

        Ok(vec![RecipeStep {
            kind: StepKind::LambertArc {
                target_position: Some(target_pos),
                target_velocity: None, // flyby: don't match arrival velocity
                tof_bounds: [min_tof, max_tof],
            },
            label: format!("Lambert transfer to flyby {body}"),
            constraints: StepConstraints::default(),
        }])
    }
}

// ---------------------------------------------------------------------------
// OrbitInsertion
// ---------------------------------------------------------------------------

pub struct OrbitInsertionRecipe;

impl Recipe for OrbitInsertionRecipe {
    fn name(&self) -> &'static str {
        "Orbit insertion"
    }
    fn description(&self) -> &'static str {
        "Lambert transfer followed by a capture burn into a target orbit around a body"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::OrbitInsertion { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        0.9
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
            unreachable!()
        };

        let table = ctx.find_body(body).ok_or_else(|| {
            LeibnizError::validation(format!("body '{body}' not found in ephemeris"))
        })?;

        let min_tof = (window.earliest - ctx.epoch).max(1.0);
        let max_tof = window.latest - ctx.epoch;
        let mid_epoch = (window.earliest + window.latest) / 2.0;
        let target_state = table.state_at(mid_epoch);
        let target_pos = [target_state[0], target_state[1], target_state[2]];

        Ok(vec![
            RecipeStep {
                kind: StepKind::LambertArc {
                    target_position: Some(target_pos),
                    target_velocity: None,
                    tof_bounds: [min_tof, max_tof],
                },
                label: format!("Lambert transfer to {body}"),
                constraints: StepConstraints::default(),
            },
            RecipeStep {
                kind: StepKind::Capture {
                    v_inf: None,
                    target_elements: target_orbit.clone(),
                },
                label: format!("Capture into orbit around {body}"),
                constraints: StepConstraints::default(),
            },
        ])
    }
}
