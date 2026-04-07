//! Capture and insertion burns.

use std::f64::consts::PI;

use super::{
    super::targeting::{
        BPlaneTargetingOperator, bplane_convergence, bplane_from_state, shooting_line_search,
    },
    arrival_metadata, build_capture_burn,
    burns::solve_tangential_burn,
    capture_sma_from_targets,
    nbody::build_nbody_from_ephemerides,
    tangential_burn,
};
use crate::{
    correctors::newton,
    dynamics::{DynamicsModel, two_body::TwoBody},
    errors::{LeibnizError, LeibnizResult},
    integrators,
    maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    numerics::math::{add3, join_state, norm3, split_pos_vel},
    objectives::types::{DynamicsMode, OrbitalElement, PlanningContext, StepResult},
    propagation::EventOptions,
    transfers::{
        flyby::bplane_from_rp_beta,
        kepler::{ic2par_ta, propagate_kep, signed_time_to_periapsis},
    },
};

// ---------------------------------------------------------------------------
// Hyperbolic capture
// ---------------------------------------------------------------------------

/// Capture from a hyperbolic approach into a bound orbit.
///
/// Dispatches between two-body (analytical) and n-body (B-plane targeting)
/// based on `ctx.dynamics_mode`. In both modes the capture burn fires at
/// periapsis to exploit the Oberth effect.
pub fn solve_hyperbolic_capture(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => {
            solve_hyperbolic_capture_twobody(ctx, targets)
        }
        DynamicsMode::NBody => solve_hyperbolic_capture_nbody(ctx, targets),
    }
}

/// Two-body analytical capture: coast to periapsis, retrograde burn to enter
/// the capture ellipse. This is the original implementation.
fn solve_hyperbolic_capture_twobody(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu;

    // 1. Locate periapsis on the hyperbola
    let el = ic2par_ta(r, v, mu);
    let dt_to_peri = signed_time_to_periapsis(&el, mu);

    // 2. Coast to periapsis (dt can be negative for outbound leg)
    let (r_peri, v_peri) = propagate_kep(r, v, dt_to_peri, mu);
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

    Ok(StepResult {
        label: format!("Capture burn at periapsis (Δv {:.3} km/s)", dv_abs),
        burns,
        delta_v: dv_abs,
        final_state: join_state(r_peri, v_post),
        final_epoch: peri_epoch,
        metadata: arrival_metadata(r, v, mu),
    })
}

/// N-body capture: use the two-body solution as initial guess, then refine
/// via B-plane targeting differential correction to ensure the approach
/// trajectory is consistent with multi-body dynamics.
fn solve_hyperbolic_capture_nbody(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu;

    // The state is already body-relative (planner converts it). Compute the
    // two-body solution first as the baseline.
    let twobody_result = solve_hyperbolic_capture_twobody(ctx, targets)?;

    // Compute the current B-plane from the approach state.
    let (bp_current, _v_inf_in) = match bplane_from_state(r, v, mu) {
        Ok(bp) => bp,
        Err(_) => {
            // Not hyperbolic (e.g., already captured) — fall back to two-body
            return Ok(twobody_result);
        }
    };

    // Determine the target periapsis. The two-body solution already found it.
    let el = ic2par_ta(r, v, mu);
    let dt_to_peri = signed_time_to_periapsis(&el, mu);
    let (r_peri, _) = propagate_kep(r, v, dt_to_peri, mu);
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
    let twobody_model = TwoBody::new(mu);
    let nbody_model = ctx.body_ephemerides.as_deref().and_then(|ephem| {
        build_nbody_from_ephemerides(
            ephem,
            ctx.epoch,
            ctx.epoch + dt_peri_abs * 1.5 + 3600.0,
            ctx.mu,
        )
        .ok()
    });
    let model: &dyn DynamicsModel = match nbody_model {
        Some(ref m) => m,
        None => &twobody_model,
    };

    let operator = BPlaneTargetingOperator {
        r0: r,
        v0_guess: v,
        b_target,
        mu_body: mu,
        model,
        integrator: ctx.integrator,
        propagation_time: dt_peri_abs,
    };

    let correction = newton::solve(&operator, bplane_convergence(), shooting_line_search());

    // Use corrected velocity only if the residual is within tolerance.
    // Matches the Lambert n-body quality gate pattern.
    let v_corrected = match correction {
        Ok(result) if result.residual_norm < 1.0 => {
            [result.params[0], result.params[1], result.params[2]]
        }
        _ => v,
    };
    let correction_applied = v_corrected != v;
    let r_corrected = r;

    // Re-derive the capture burn from the (possibly corrected) state.
    // Reuse the n-body model built above for B-plane targeting — its time span
    // (1.5× margin + 3600s buffer) covers the post-correction periapsis.
    let el_corrected = ic2par_ta(r_corrected, v_corrected, mu);
    let dt_kepler = signed_time_to_periapsis(&el_corrected, mu);
    let kepler_fallback = || {
        let (rp, vp) = propagate_kep(r_corrected, v_corrected, dt_kepler, mu);
        (rp, vp, dt_kepler)
    };

    let (r_peri_c, v_peri_c, dt_peri) = match nbody_model {
        Some(ref m) => {
            let max_dt = dt_kepler.abs() * 1.5 + 3600.0;
            super::nbody::propagate_to_periapsis_nbody(
                r_corrected,
                v_corrected,
                m,
                ctx.integrator,
                max_dt,
            )
            .unwrap_or_else(|_| kepler_fallback())
        }
        None => kepler_fallback(),
    };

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

    let tag = if correction_applied {
        "n-body corrected"
    } else {
        "two-body fallback"
    };
    Ok(StepResult {
        label: format!("Capture burn at periapsis [{tag}] (Δv {dv_abs:.3} km/s)"),
        burns,
        delta_v: dv_abs,
        final_state: join_state(r_peri_c, v_post),
        final_epoch: peri_epoch,
        metadata: arrival_metadata(r, v_corrected, mu),
    })
}

/// Capture from hyperbolic approach and adjust SMA at periapsis.
///
/// Combines `solve_hyperbolic_capture` (coast to periapsis + retrograde burn)
/// with an analytical vis-viva burn to match `target_sma`. Both burns fire
/// at periapsis where the Oberth effect maximizes efficiency.
pub fn solve_capture_and_circularize(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
    target_sma: f64,
) -> LeibnizResult<StepResult> {
    let capture = solve_hyperbolic_capture(ctx, targets)?;

    let peri_ctx = PlanningContext {
        state: capture.final_state,
        epoch: capture.final_epoch,
        mu: ctx.mu,
        ..ctx.clone()
    };
    let sma_burn = solve_tangential_burn(&peri_ctx, target_sma)?;

    let mut burns = capture.burns;
    burns.extend(sma_burn.burns);
    let total_dv = capture.delta_v + sma_burn.delta_v;

    Ok(StepResult {
        label: format!(
            "Capture + circularize ({} burns, Δv {:.3} km/s)",
            burns.len(),
            total_dv,
        ),
        burns,
        delta_v: total_dv,
        final_state: sma_burn.final_state,
        final_epoch: sma_burn.final_epoch,
        metadata: None,
    })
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
/// Falls back to `solve_capture_and_circularize` when the target orbit
/// parameters are insufficient to define a multi-burn sequence.
pub fn solve_multi_burn_insertion(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    use crate::objectives::types::ElementTarget;

    let target_sma = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::SemiMajorAxis).then_some(t.value));
    let target_ecc = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::Eccentricity).then_some(t.value));

    // If no SMA target, fall back to simple capture.
    let a_target = match target_sma {
        Some(a) => a,
        None => return solve_hyperbolic_capture(ctx, targets),
    };

    let e_target = target_ecc.unwrap_or(0.0);
    let mu = ctx.mu;

    // Derive target orbit geometry.
    let r_peri_target = a_target * (1.0 - e_target);
    let r_apo_target = a_target * (1.0 + e_target);

    // --- Burn 1: Capture at periapsis ---
    // Use the hyperbolic capture solver to coast to periapsis and brake.
    // Target a capture ellipse whose apoapsis = target orbit's apoapsis.
    let a_capture = {
        // The capture periapsis is wherever the hyperbola's periapsis is.
        let (r, v) = split_pos_vel(&ctx.state);
        let el = ic2par_ta(r, v, mu);
        let r_peri_hyp = el[0] * (1.0 - el[1]);
        (r_peri_hyp + r_apo_target) / 2.0
    };

    let capture_targets = vec![ElementTarget {
        element: OrbitalElement::SemiMajorAxis,
        value: a_capture,
    }];
    let capture = solve_hyperbolic_capture(ctx, &capture_targets)?;

    let mut all_burns = capture.burns;
    let mut total_dv = capture.delta_v;
    let mut current_state = capture.final_state;
    let mut current_epoch = capture.final_epoch;

    // --- Coast to apoapsis ---
    let (r_cap, v_cap) = split_pos_vel(&current_state);
    let el_cap = ic2par_ta(r_cap, v_cap, mu);
    let a_actual = el_cap[0];

    // Half-period coast to apoapsis
    if a_actual > 0.0 {
        let half_period = PI * (a_actual.powi(3) / mu).sqrt();

        let (r_apo, v_apo) = match ctx.dynamics_mode {
            DynamicsMode::NBody => {
                if let Some(ephem) = ctx.body_ephemerides.as_deref() {
                    match build_nbody_from_ephemerides(
                        ephem,
                        current_epoch,
                        current_epoch + half_period * 1.2,
                        ctx.mu,
                    ) {
                        Ok(nbody) => {
                            // Use apoapsis event detection (r·v = 0, descending)
                            let y0 = join_state(r_cap, v_cap);
                            let t_eval = [0.0, half_period * 1.2];
                            let mut rdot_fn = |_t: f64, y: &[f64]| -> LeibnizResult<f64> {
                                Ok(y[0] * y[3] + y[1] * y[4] + y[2] * y[5])
                            };
                            let mut event_fn = integrators::EventFn::Custom(&mut rdot_fn);
                            let event_opts = EventOptions {
                                direction: -1, // descending: positive → negative = apoapsis
                                terminal: true,
                                xtol: 1.0e-10,
                                gtol: 1.0e-12,
                            };
                            let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| nbody.rhs(t, y, out);
                            let result = integrators::dispatch(
                                ctx.integrator,
                                &mut rhs,
                                &y0,
                                &t_eval,
                                false,
                                Some(&mut event_fn),
                                &event_opts,
                            )?;

                            if result.event_hit {
                                if let (Some(t_apo), Some(state)) =
                                    (result.event_time, result.event_state)
                                {
                                    current_epoch += t_apo;
                                    (
                                        [state[0], state[1], state[2]],
                                        [state[3], state[4], state[5]],
                                    )
                                } else {
                                    current_epoch += half_period;
                                    propagate_kep(r_cap, v_cap, half_period, mu)
                                }
                            } else {
                                current_epoch += half_period;
                                propagate_kep(r_cap, v_cap, half_period, mu)
                            }
                        }
                        Err(_) => {
                            current_epoch += half_period;
                            propagate_kep(r_cap, v_cap, half_period, mu)
                        }
                    }
                } else {
                    current_epoch += half_period;
                    propagate_kep(r_cap, v_cap, half_period, mu)
                }
            }
            _ => {
                current_epoch += half_period;
                propagate_kep(r_cap, v_cap, half_period, mu)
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
                let dv2 = tangential_burn(v_apo, dv2_mag);
                // frame_origin/frame_body set by planner post-solve (planner.rs:197-201).
                all_burns.push(ImpulsiveBurnSpec::with_frame(
                    current_epoch,
                    [dv2_mag, 0.0, 0.0],
                    BurnFrame::Vnb,
                ));
                total_dv += dv2_abs;

                let v_post_apo = add3(v_apo, dv2);
                current_state = join_state(r_apo, v_post_apo);
            }
        }

        // --- Optional Burn 3 (periapsis): circularize ---
        if e_target < 0.01 {
            let (r_trans, v_trans) = split_pos_vel(&current_state);
            let el_transfer = ic2par_ta(r_trans, v_trans, mu);
            let a_trans = el_transfer[0];

            if a_trans > 0.0 {
                // Coast to periapsis — use n-body event detection when available.
                let (r_peri2, v_peri2, dt_peri2) = match ctx.dynamics_mode {
                    DynamicsMode::NBody => {
                        let dt_est = signed_time_to_periapsis(&el_transfer, mu).abs();
                        let max_dt = dt_est * 1.5 + 3600.0;
                        ctx.body_ephemerides
                            .as_deref()
                            .and_then(|ephem| {
                                build_nbody_from_ephemerides(
                                    ephem,
                                    current_epoch,
                                    current_epoch + max_dt,
                                    ctx.mu,
                                )
                                .ok()
                            })
                            .and_then(|nbody| {
                                super::nbody::propagate_to_periapsis_nbody(
                                    r_trans,
                                    v_trans,
                                    &nbody,
                                    ctx.integrator,
                                    max_dt,
                                )
                                .ok()
                            })
                            .unwrap_or_else(|| {
                                let hp = PI * (a_trans.powi(3) / mu).sqrt();
                                let (rp, vp) = propagate_kep(r_trans, v_trans, hp, mu);
                                (rp, vp, hp)
                            })
                    }
                    _ => {
                        let hp = PI * (a_trans.powi(3) / mu).sqrt();
                        let (rp, vp) = propagate_kep(r_trans, v_trans, hp, mu);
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
                    all_burns.push(ImpulsiveBurnSpec::with_frame(
                        current_epoch,
                        [dv3_mag, 0.0, 0.0],
                        BurnFrame::Vnb,
                    ));
                    total_dv += dv3_abs;

                    let dv3_inertial = tangential_burn(v_peri2, dv3_mag);
                    let v_post = add3(v_peri2, dv3_inertial);
                    current_state = join_state(r_peri2, v_post);
                } else {
                    current_state = join_state(r_peri2, v_peri2);
                }
            }
        }
    }

    Ok(StepResult {
        label: format!(
            "Multi-burn insertion ({} burns, Δv {:.3} km/s)",
            all_burns.len(),
            total_dv,
        ),
        burns: all_burns,
        delta_v: total_dv,
        final_state: current_state,
        final_epoch: current_epoch,
        metadata: None,
    })
}
