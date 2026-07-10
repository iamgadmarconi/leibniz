//! Capture and insertion burns.

use std::f64::consts::PI;

use super::{
    super::targeting::{
        BPlaneTargetingOperator, bplane_convergence, bplane_from_state, shooting_line_search,
    },
    arrival_metadata, build_capture_burn,
    burns::solve_tangential_burn,
    capture_sma_from_targets,
    nbody::{propagate_to_apoapsis_nbody, propagate_to_periapsis_nbody, require_nbody_model},
    solve_corrected_velocity, tangential_burn,
};
use crate::{
    dynamics::{
        maneuvers::types::{BurnFrame, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        transfers::{
            flyby::bplane_from_rp_beta,
            kepler::{ic2par_true_anomaly, propagate_kep, signed_time_to_periapsis},
        },
    },
    math::numerics::math::{add3, join_state, norm3, split_pos_vel},
    mission::objectives::types::{
        DynamicsMode, OrbitalElement, PreparedPlanningContext, StepResult,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Hyperbolic capture
// ---------------------------------------------------------------------------

/// Capture from a hyperbolic approach into a bound orbit.
///
/// Dispatches between two-body (analytical) and n-body (B-plane targeting)
/// based on `ctx.dynamics_mode()`. In both modes the capture burn fires at
/// periapsis to exploit the Oberth effect.
pub fn solve_hyperbolic_capture(
    ctx: &PreparedPlanningContext,
    targets: &[crate::mission::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode() {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => {
            solve_hyperbolic_capture_twobody(ctx, targets)
        }
        DynamicsMode::NBody => solve_hyperbolic_capture_nbody(ctx, targets),
    }
}

/// Two-body analytical capture: coast to periapsis, retrograde burn to enter
/// the capture ellipse. This is the original implementation.
fn solve_hyperbolic_capture_twobody(
    ctx: &PreparedPlanningContext,
    targets: &[crate::mission::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu();
    let arrival_metadata = arrival_metadata(r, v, mu)?;

    // 1. Locate periapsis on the hyperbola
    let el = ic2par_true_anomaly(r, v, mu)?;
    let dt_to_peri = signed_time_to_periapsis(el, mu)?;

    // 2. Coast to periapsis (dt can be negative for outbound leg)
    let (r_peri, v_peri) = propagate_kep(r, v, dt_to_peri, mu)?;
    let peri_epoch = ctx.epoch + dt_to_peri;
    let r_peri_mag = norm3(r_peri);

    if r_peri_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "degenerate periapsis radius: {r_peri_mag:.6} km"
        )));
    }

    // 3. Design the capture orbit and compute the capture burn.
    let a_capture = capture_sma_from_targets(targets, r_peri_mag)?;
    let (burns, dv_abs, v_post) = build_capture_burn(r_peri, v_peri, peri_epoch, a_capture, mu)?;

    StepResult::from_impulsive_burns(
        format!("Capture burn at periapsis (Δv {:.3} km/s)", dv_abs),
        burns,
        join_state(r_peri, v_post),
        peri_epoch,
        Some(arrival_metadata),
    )
}

/// N-body capture: use the two-body solution as initial guess, then refine
/// via B-plane targeting differential correction to ensure the approach
/// trajectory is consistent with multi-body dynamics.
fn solve_hyperbolic_capture_nbody(
    ctx: &PreparedPlanningContext,
    targets: &[crate::mission::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu();

    // Compute the current B-plane from the approach state.
    let (bp_current, _v_inf_in) = bplane_from_state(r, v, mu)?;

    // Use the osculating two-body periapsis only to seed the N-body target.
    let el = ic2par_true_anomaly(r, v, mu)?;
    let dt_to_peri = signed_time_to_periapsis(el, mu)?;
    let (r_peri, _) = propagate_kep(r, v, dt_to_peri, mu)?;
    let r_peri_mag = norm3(r_peri);

    // Compute v_inf magnitude for B-plane targeting.
    let energy = norm3(v).powi(2) / 2.0 - mu / norm3(r);
    let v_inf_mag = (2.0 * energy).sqrt();

    // Target B-plane: preserve the current B-plane angle (orbit plane
    // orientation) but correct the B magnitude to hit the desired periapsis.
    let b_target = bplane_from_rp_beta(v_inf_mag, r_peri_mag, bp_current.beta, mu)?;

    // Run B-plane differential correction. This adjusts the approach velocity
    // so that, under the provided dynamics, the B-plane matches the target.
    // The operator propagates the approach arc before evaluating the B-plane,
    // following the GMAT DifferentialCorrector pattern.
    let dt_peri_abs = dt_to_peri.abs();
    let correction_window = dt_peri_abs * 1.5 + 3600.0;
    let nbody_model = require_nbody_model(
        ctx,
        ctx.epoch,
        ctx.epoch + correction_window,
        "n-body hyperbolic capture",
    )?;

    let operator = BPlaneTargetingOperator {
        r0: r,
        v0_guess: v,
        b_target,
        mu_body: mu,
        model: &nbody_model,
        integrator: ctx.integrator,
        propagation_time: dt_peri_abs,
    };

    let v_corrected = solve_corrected_velocity(
        &operator,
        bplane_convergence(),
        shooting_line_search(),
        "n-body hyperbolic capture",
    )?;
    let r_corrected = r;
    let arrival_metadata = arrival_metadata(r, v_corrected, mu)?;

    // Re-derive the capture burn from the corrected state under N-body
    // propagation. Rebuild the model for the corrected search window so the
    // ephemeris span cannot be shorter than the requested coast.
    let el_corrected = ic2par_true_anomaly(r_corrected, v_corrected, mu)?;
    let dt_kepler = signed_time_to_periapsis(el_corrected, mu)?;
    let max_dt = dt_kepler.abs() * 1.5 + 3600.0;
    let periapsis_model = require_nbody_model(
        ctx,
        ctx.epoch,
        ctx.epoch + max_dt,
        "n-body capture periapsis search",
    )?;
    let (r_peri_c, v_peri_c, dt_peri) = propagate_to_periapsis_nbody(
        r_corrected,
        v_corrected,
        &periapsis_model,
        ctx.integrator,
        max_dt,
    )?;

    let peri_epoch = ctx.epoch + dt_peri;
    let r_peri_c_mag = norm3(r_peri_c);

    if r_peri_c_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "degenerate periapsis radius after correction: {r_peri_c_mag:.6} km"
        )));
    }

    let a_capture = capture_sma_from_targets(targets, r_peri_c_mag)?;
    let (burns, dv_abs, v_post) =
        build_capture_burn(r_peri_c, v_peri_c, peri_epoch, a_capture, mu)?;

    StepResult::from_impulsive_burns(
        format!("Capture burn at periapsis [n-body corrected] (Δv {dv_abs:.3} km/s)"),
        burns,
        join_state(r_peri_c, v_post),
        peri_epoch,
        Some(arrival_metadata),
    )
}

/// Capture from hyperbolic approach and adjust SMA at periapsis.
///
/// Combines `solve_hyperbolic_capture` (coast to periapsis + retrograde burn)
/// with an analytical vis-viva burn to match `target_sma`. Both burns fire
/// at periapsis where the Oberth effect maximizes efficiency.
pub fn solve_capture_and_circularize(
    ctx: &PreparedPlanningContext,
    targets: &[crate::mission::objectives::types::ElementTarget],
    target_sma: f64,
) -> LeibnizResult<StepResult> {
    let capture = solve_hyperbolic_capture(ctx, targets)?;
    let arrival_metadata = capture.metadata.clone();

    let peri_ctx = ctx.with_state_and_epoch(capture.final_state, capture.final_epoch);
    let sma_burn = solve_tangential_burn(&peri_ctx, target_sma)?;

    let plan = ManeuverPlan::new(
        capture
            .plan
            .commands()
            .iter()
            .cloned()
            .chain(sma_burn.plan.commands().iter().cloned())
            .collect(),
    )?
    .into_inner();

    Ok(StepResult::from_plan(
        format!(
            "Capture + circularize ({} burns, Δv {:.3} km/s)",
            plan.impulsive_burns().count(),
            plan.impulsive_delta_v_sum_km_s(),
        ),
        plan,
        sma_burn.final_state,
        sma_burn.final_epoch,
        arrival_metadata,
    ))
}

/// Multi-burn orbit insertion from a hyperbolic approach.
///
/// Implements a physically realistic insertion sequence:
/// 1. **Burn 1 (periapsis):** Capture into a high-eccentricity ellipse whose
///    apoapsis matches the target orbit's apoapsis.
/// 2. **Coast to apoapsis:** Half-orbit coast (Kepler or n-body).
/// 3. **Burn 2 (apoapsis):** Lower periapsis to the target orbit's periapsis.
/// 4. **Optional Burn 3 (periapsis):** Circularize if the target eccentricity
///    is near zero.
///
/// Delegates to `solve_capture_and_circularize` when the target orbit
/// parameters are insufficient to define a multi-burn sequence.
pub fn solve_multi_burn_insertion(
    ctx: &PreparedPlanningContext,
    targets: &[crate::mission::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    use crate::mission::objectives::types::ElementTarget;

    let target_sma = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::SemiMajorAxis).then_some(t.value));
    let target_ecc = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::Eccentricity).then_some(t.value));

    // If no SMA target, use the simpler capture objective in the same dynamics mode.
    let a_target = match target_sma {
        Some(a) => a,
        None => return solve_hyperbolic_capture(ctx, targets),
    };

    let e_target = target_ecc.unwrap_or(0.0);
    let mu = ctx.mu();

    // Derive target orbit geometry.
    let r_peri_target = a_target * (1.0 - e_target);
    let r_apo_target = a_target * (1.0 + e_target);

    // --- Burn 1: Capture at periapsis ---
    // Use the hyperbolic capture solver to coast to periapsis and brake.
    // Target a capture ellipse whose apoapsis = target orbit's apoapsis.
    let a_capture = {
        // The capture periapsis is wherever the hyperbola's periapsis is.
        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_true_anomaly(r, v, mu)?;
        let r_peri_hyp = el.sma * (1.0 - el.ecc);
        (r_peri_hyp + r_apo_target) / 2.0
    };

    let capture_targets = vec![ElementTarget {
        element: OrbitalElement::SemiMajorAxis,
        value: a_capture,
    }];
    let capture = solve_hyperbolic_capture(ctx, &capture_targets)?;
    let arrival_metadata = capture.metadata.clone();

    let mut all_commands = capture.plan.commands().iter().cloned().collect::<Vec<_>>();
    let mut current_state = capture.final_state;
    let mut current_epoch = capture.final_epoch;

    // --- Coast to apoapsis ---
    let (r_cap, v_cap) = split_pos_vel(&current_state);
    let el_cap = ic2par_true_anomaly(r_cap, v_cap, mu)?;
    let a_actual = el_cap.sma;

    // Half-period coast to apoapsis
    if a_actual > 0.0 {
        let half_period = PI * (a_actual.powi(3) / mu).sqrt();

        let (r_apo, v_apo) = match ctx.dynamics_mode() {
            DynamicsMode::NBody => {
                let max_dt = half_period * 1.2;
                let nbody = require_nbody_model(
                    ctx,
                    current_epoch,
                    current_epoch + max_dt,
                    "n-body insertion apoapsis coast",
                )?;
                let (position, velocity, dt_apoapsis) =
                    propagate_to_apoapsis_nbody(r_cap, v_cap, &nbody, ctx.integrator, max_dt)?;
                current_epoch += dt_apoapsis;
                (position, velocity)
            }
            _ => {
                current_epoch += half_period;
                propagate_kep(r_cap, v_cap, half_period, mu)?
            }
        };

        current_state = join_state(r_apo, v_apo);

        // --- Burn 2 (apoapsis): adjust periapsis to target ---
        let r_apo_mag = norm3(r_apo);
        let v_apo_mag = norm3(v_apo);

        // Current orbit: r_apo_mag is the apoapsis. We want periapsis = r_peri_target.
        let a_final = (r_peri_target + r_apo_mag) / 2.0;
        let v_needed_sq = mu * (2.0 / r_apo_mag - 1.0 / a_final);
        if v_needed_sq > 0.0 {
            let v_needed = v_needed_sq.sqrt();
            let dv2_mag = v_needed - v_apo_mag;
            let dv2_abs = dv2_mag.abs();

            if dv2_abs > 1.0e-10 {
                let dv2 = tangential_burn(v_apo, dv2_mag)?;
                // frame_origin/frame_body set by planner post-solve (planner.rs:197-201).
                all_commands.push(ManeuverCommand::Impulsive(ImpulsiveBurnSpec::with_frame(
                    current_epoch,
                    [dv2_mag, 0.0, 0.0],
                    BurnFrame::Vnb,
                )));

                let v_post_apo = add3(v_apo, dv2);
                current_state = join_state(r_apo, v_post_apo);
            }
        }

        // --- Optional Burn 3 (periapsis): circularize ---
        if e_target < 0.01 {
            let (r_trans, v_trans) = split_pos_vel(&current_state);
            let el_transfer = ic2par_true_anomaly(r_trans, v_trans, mu)?;
            let a_trans = el_transfer.sma;

            if a_trans > 0.0 {
                // Coast to periapsis using the selected dynamics.
                let (r_peri2, v_peri2, dt_peri2) = match ctx.dynamics_mode() {
                    DynamicsMode::NBody => {
                        let dt_est = signed_time_to_periapsis(el_transfer, mu)?.abs();
                        let max_dt = dt_est * 1.5 + 3600.0;
                        let nbody = require_nbody_model(
                            ctx,
                            current_epoch,
                            current_epoch + max_dt,
                            "n-body insertion periapsis coast",
                        )?;
                        propagate_to_periapsis_nbody(
                            r_trans,
                            v_trans,
                            &nbody,
                            ctx.integrator,
                            max_dt,
                        )?
                    }
                    _ => {
                        let hp = PI * (a_trans.powi(3) / mu).sqrt();
                        let (rp, vp) = propagate_kep(r_trans, v_trans, hp, mu)?;
                        (rp, vp, hp)
                    }
                };
                current_epoch += dt_peri2;

                let r_peri2_mag = norm3(r_peri2);
                let v_circ = (mu / r_peri2_mag).sqrt();
                let v_peri2_mag = norm3(v_peri2);
                let dv3_mag = v_circ - v_peri2_mag;
                let dv3_abs = dv3_mag.abs();

                if dv3_abs > 1.0e-10 {
                    // frame_origin/frame_body set by planner post-solve (planner.rs:197-201).
                    all_commands.push(ManeuverCommand::Impulsive(ImpulsiveBurnSpec::with_frame(
                        current_epoch,
                        [dv3_mag, 0.0, 0.0],
                        BurnFrame::Vnb,
                    )));

                    let dv3_inertial = tangential_burn(v_peri2, dv3_mag)?;
                    let v_post = add3(v_peri2, dv3_inertial);
                    current_state = join_state(r_peri2, v_post);
                } else {
                    current_state = join_state(r_peri2, v_peri2);
                }
            }
        }
    }

    let plan = ManeuverPlan::new(all_commands)?.into_inner();

    Ok(StepResult::from_plan(
        format!(
            "Multi-burn insertion ({} burns, Δv {:.3} km/s)",
            plan.impulsive_burns().count(),
            plan.impulsive_delta_v_sum_km_s(),
        ),
        plan,
        current_state,
        current_epoch,
        arrival_metadata,
    ))
}
