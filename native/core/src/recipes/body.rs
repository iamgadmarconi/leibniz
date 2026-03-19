/// Recipes for Tier 3 objectives: body-relative maneuvers.
use crate::errors::{LeibnizError, LeibnizResult};
use crate::math::{orbit_normal, split_pos_vel};
use crate::objectives::types::{ElementTarget, ManeuverObjective, OrbitalElement, PlanningContext};
use crate::transfers::kepler::ic2par_ta;

use super::transfer_scan::{body_elements, scan_body_transfer};
use super::types::{CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind};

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

        let value = match element {
            OrbitalElement::SemiMajorAxis => body_el[0],
            OrbitalElement::Eccentricity => body_el[1],
            OrbitalElement::ArgPeriapsis => body_el[4],
            OrbitalElement::TrueAnomaly => body_el[5],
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
        "Analytical plane-change burn to match the orbital plane of a reference body"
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

        eprintln!(
            "[RENDEZVOUS] decompose: body='{}' window=[{:.1}..{:.1}]",
            body, window.earliest, window.latest
        );
        eprintln!(
            "[RENDEZVOUS]   ctx: |r|={:.3} |v|={:.6} epoch={:.3} mu={:.4}",
            crate::math::norm3(crate::math::position(&ctx.state)),
            crate::math::norm3(crate::math::velocity(&ctx.state)),
            ctx.epoch,
            ctx.mu
        );

        let scan = scan_body_transfer(ctx, body, window, true)?;

        eprintln!(
            "[RENDEZVOUS]   scan: dep_offset={:.1} tof={:.1} ({:.2} days) target_pos={:?} |pos|={:.3} c3={:?}",
            scan.dep_offset,
            scan.tof,
            scan.tof / 86400.0,
            scan.target_position,
            crate::math::norm3(scan.target_position),
            scan.best_c3
        );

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
            periapsis_km,
            window,
        } = obj
        else {
            unreachable!()
        };

        eprintln!(
            "[FLYBY] decompose: body='{}' periapsis_km={} window=[{:.1}..{:.1}]",
            body, periapsis_km, window.earliest, window.latest
        );
        eprintln!(
            "[FLYBY]   ctx: |r|={:.3} |v|={:.6} epoch={:.3} mu={:.4}",
            crate::math::norm3(crate::math::position(&ctx.state)),
            crate::math::norm3(crate::math::velocity(&ctx.state)),
            ctx.epoch,
            ctx.mu
        );

        // Flyby: minimize departure C3 only (no arrival velocity matching)
        let scan = scan_body_transfer(ctx, body, window, false)?;

        eprintln!(
            "[FLYBY]   scan result: dep_offset={:.1} tof={:.1} ({:.2} days)",
            scan.dep_offset,
            scan.tof,
            scan.tof / 86400.0
        );
        eprintln!(
            "[FLYBY]   target_pos={:?} |pos|={:.3}",
            scan.target_position,
            crate::math::norm3(scan.target_position)
        );
        eprintln!("[FLYBY]   c3={:?}", scan.best_c3);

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

        eprintln!(
            "[ORBIT-INS] decompose: body='{}' window=[{:.1}..{:.1}] target_orbit={:?}",
            body, window.earliest, window.latest, target_orbit
        );
        eprintln!(
            "[ORBIT-INS]   ctx: |r|={:.3} |v|={:.6} epoch={:.3} mu={:.4}",
            crate::math::norm3(crate::math::position(&ctx.state)),
            crate::math::norm3(crate::math::velocity(&ctx.state)),
            ctx.epoch,
            ctx.mu
        );

        // Include arrival dv in metric: lower v_inf → cheaper capture
        let scan = scan_body_transfer(ctx, body, window, true)?;

        eprintln!(
            "[ORBIT-INS]   scan: dep_offset={:.1} tof={:.1} ({:.2} days) target_pos={:?} |pos|={:.3} c3={:?}",
            scan.dep_offset,
            scan.tof,
            scan.tof / 86400.0,
            scan.target_position,
            crate::math::norm3(scan.target_position),
            scan.best_c3
        );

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
            },
            label: format!("Capture into orbit around {body}"),
            constraints: StepConstraints::default(),
        });

        Ok(steps)
    }
}
