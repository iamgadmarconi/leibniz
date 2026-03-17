/// Recipes for Tier 3 objectives: body-relative maneuvers.
use crate::errors::{LeibnizError, LeibnizResult};
use crate::math::{norm3, position, split_pos_vel};
use crate::objectives::types::{
    ElementTarget, EpochRef, ManeuverObjective, OrbitalElement, PlanningContext, TimeWindow,
};
use crate::transfers::kepler::ic2par_ta;
use crate::transfers::lambert::porkchop::{
    LambertPorkchopRequest, build_departure_grid, find_best_cell, solve_porkchop,
};
use crate::transfers::{MultiRevBranch, TransferPath};

use super::types::{CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind};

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
    let (r, v) = split_pos_vel(&state);

    // Use the Sun's mu for heliocentric body elements (the body orbits the Sun).
    // For now we use ctx.mu which should be set to the parent body's mu.
    let el = ic2par_ta(r, v, ctx.mu);
    Ok(el)
}

// ---------------------------------------------------------------------------
// Shared: porkchop scan for body transfers
// ---------------------------------------------------------------------------

/// Result of a porkchop scan for a body transfer.
struct BodyTransferScan {
    /// Time offset from epoch to optimal departure (seconds).
    dep_offset: f64,
    /// Optimal time of flight (seconds).
    tof: f64,
    /// Target body position at arrival.
    target_position: [f64; 3],
    /// Target body velocity at arrival.
    target_velocity: [f64; 3],
    /// Best departure C3 from the scan.
    best_c3: Option<f64>,
}

/// Scan departure × arrival combinations via a porkchop grid to find the
/// optimal transfer to a body.
///
/// When `include_arrival_dv` is true the metric is sqrt(C3) + v_inf_arrival
/// (suitable for rendezvous / orbit insertion where arrival cost matters).
/// When false, the metric is just C3 (suitable for flyby where only the
/// departure burn matters).
fn scan_body_transfer(
    ctx: &PlanningContext,
    body: &str,
    window: &TimeWindow,
    include_arrival_dv: bool,
) -> LeibnizResult<BodyTransferScan> {
    let table = ctx
        .find_body(body)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body}' not found in ephemeris")))?;

    let (r, v) = split_pos_vel(&ctx.state);

    // Hohmann TOF estimate for arrival grid sizing
    let r1 = norm3(r);
    let body_now = table.state_at(ctx.epoch);
    let r2 = norm3(position(&body_now));
    let a_t = (r1 + r2) / 2.0;
    let hohmann_tof = std::f64::consts::PI * (a_t.powi(3) / ctx.mu).sqrt();

    // Departure grid span: ~5% of body's orbital period, clamped to
    // [one spacecraft orbit, remaining window].
    let sc_period = {
        let el = ic2par_ta(r, v, ctx.mu);
        2.0 * std::f64::consts::PI * (el[0].abs().powi(3) / ctx.mu).sqrt()
    };
    let body_period = {
        let body_el = body_elements(ctx, body, &EpochRef::AtManeuver)?;
        2.0 * std::f64::consts::PI * (body_el[0].abs().powi(3) / ctx.mu).sqrt()
    };
    let dep_span = (body_period * 0.05)
        .max(sc_period)
        .min(window.latest - ctx.epoch);

    // Build departure grid (pure geometry — lives in transfers/)
    let (departure_states, departure_ets) =
        build_departure_grid(r, v, ctx.mu, ctx.epoch, dep_span, 61);

    // Build arrival grid from body ephemeris (requires PlanningContext)
    let n_arr = 61;
    let arr_start = (ctx.epoch + hohmann_tof * 0.5)
        .max(window.earliest)
        .max(ctx.epoch + 1.0);
    let arr_end = (ctx.epoch + hohmann_tof * 2.0).min(window.latest);
    let arr_dt = (arr_end - arr_start) / (n_arr - 1).max(1) as f64;

    let mut arrival_states = Vec::with_capacity(n_arr);
    let mut arrival_ets = Vec::with_capacity(n_arr);
    for i in 0..n_arr {
        let t = arr_start + arr_dt * i as f64;
        let state = table.state_at(t);
        if state.iter().all(|x| x.is_finite()) {
            arrival_states.push(state);
            arrival_ets.push(t);
        }
    }
    if arrival_states.is_empty() {
        return Err(LeibnizError::validation(
            "no finite body states in the arrival window — ephemeris may not cover this range",
        ));
    }

    // Solve the Lambert porkchop grid
    let porkchop = solve_porkchop(LambertPorkchopRequest {
        departure_states,
        arrival_states: arrival_states.clone(),
        departure_ets: departure_ets.clone(),
        arrival_ets: arrival_ets.clone(),
        mu: ctx.mu,
        revolutions: 0,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })?;

    // Select optimal cell (pure geometry — lives in transfers/)
    let best = find_best_cell(&porkchop, include_arrival_dv);

    let best_tof = arrival_ets[best.arr_idx] - departure_ets[best.dep_idx];
    let best_dep_t = departure_ets[best.dep_idx] - ctx.epoch;
    let arr_state = arrival_states[best.arr_idx];

    Ok(BodyTransferScan {
        dep_offset: best_dep_t,
        tof: best_tof,
        target_position: position(&arr_state),
        target_velocity: crate::math::velocity(&arr_state),
        best_c3: porkchop.best_c3_departure,
    })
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

        // Preserve the current SMA through the plane change so the
        // Hohmann step starts from the correct circular orbit radius.
        let (r, v) = split_pos_vel(&ctx.state);
        let current_el = ic2par_ta(r, v, ctx.mu);
        let current_sma = current_el[0];

        // Use 2 burns for the plane change: the initial and target planes
        // may have nodes near the equatorial crossing where RAAN is degenerate
        // (h_x = 0 forces RAAN to 0° or 180°). With 2 burns the optimizer
        // can split the maneuver across different orbital positions, giving
        // enough geometric freedom to control both inclination and RAAN.
        // SMA is included as a target to preserve the circular orbit shape.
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
                        ElementTarget {
                            element: OrbitalElement::SemiMajorAxis,
                            value: current_sma,
                        },
                        ElementTarget {
                            element: OrbitalElement::Eccentricity,
                            value: current_el[1],
                        },
                    ],
                    max_burns: 2,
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

        let scan = scan_body_transfer(ctx, body, window, true)?;
        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep {
                kind: StepKind::Coast {
                    until: CoastUntil::Duration(scan.dep_offset),
                },
                label: format!("Coast {:.1} s to optimal departure", scan.dep_offset),
                constraints: StepConstraints::default(),
            });
        }

        steps.push(RecipeStep {
            kind: StepKind::LambertArc {
                target_position: Some(scan.target_position),
                target_velocity: Some(scan.target_velocity),
                tof_bounds: [scan.tof * 0.9, scan.tof * 1.1],
            },
            label: format!(
                "Lambert transfer to {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
            constraints: StepConstraints::default(),
        });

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
            periapsis_km: _,
            window,
        } = obj
        else {
            unreachable!()
        };

        // Flyby: minimize departure C3 only (no arrival velocity matching)
        let scan = scan_body_transfer(ctx, body, window, false)?;
        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep {
                kind: StepKind::Coast {
                    until: CoastUntil::Duration(scan.dep_offset),
                },
                label: format!("Coast {:.1} s to optimal departure", scan.dep_offset),
                constraints: StepConstraints::default(),
            });
        }

        steps.push(RecipeStep {
            kind: StepKind::LambertArc {
                target_position: Some(scan.target_position),
                target_velocity: None, // flyby: don't match arrival velocity
                tof_bounds: [scan.tof * 0.9, scan.tof * 1.1],
            },
            label: format!(
                "Lambert transfer to flyby {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
            constraints: StepConstraints::default(),
        });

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

        // Include arrival dv in metric: lower v_inf → cheaper capture
        let scan = scan_body_transfer(ctx, body, window, true)?;
        let mut steps = Vec::new();

        if scan.dep_offset > 1.0 {
            steps.push(RecipeStep {
                kind: StepKind::Coast {
                    until: CoastUntil::Duration(scan.dep_offset),
                },
                label: format!("Coast {:.1} s to optimal departure", scan.dep_offset),
                constraints: StepConstraints::default(),
            });
        }

        steps.push(RecipeStep {
            kind: StepKind::LambertArc {
                target_position: Some(scan.target_position),
                target_velocity: None,
                tof_bounds: [scan.tof * 0.9, scan.tof * 1.1],
            },
            label: format!(
                "Lambert transfer to {body} (TOF {:.1} days, C3 {:.1} km²/s²)",
                scan.tof / 86400.0,
                scan.best_c3.unwrap_or(0.0),
            ),
            constraints: StepConstraints::default(),
        });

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
