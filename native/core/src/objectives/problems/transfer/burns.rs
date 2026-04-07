//! Tangential/Hohmann/bi-elliptic/plane change/escape burns.

use std::f64::consts::PI;

use super::{
    dla_rla,
    nbody::{coast_to_periapsis, propagate_coast},
    tangential_burn,
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    numerics::math::{
        add3, cross3, dot3, join_state, norm3, normalize3, position, rodrigues_rotation, scale3,
        split_pos_vel, sub3,
    },
    objectives::types::{PlanningContext, StepResult, TransferMetadata},
};

// ---------------------------------------------------------------------------
// Tangential burn (vis-viva)
// ---------------------------------------------------------------------------

/// Single tangential burn to change SMA to a target value.
/// Uses vis-viva directly — no optimizer, no propagation, no element singularities.
pub fn solve_tangential_burn(ctx: &PlanningContext, target_sma: f64) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let v_mag = norm3(v);

    if !r_mag.is_finite() || r_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "invalid radius: r={r:?}, r_mag={r_mag}"
        )));
    }
    if !v_mag.is_finite() {
        return Err(LeibnizError::validation(format!(
            "invalid velocity: v={v:?}, v_mag={v_mag}"
        )));
    }

    // vis-viva: v² = μ(2/r - 1/a)
    let v_needed_sq = ctx.mu * (2.0 / r_mag - 1.0 / target_sma);
    if v_needed_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "target SMA {target_sma:.1} km unreachable from r = {r_mag:.1} km (hyperbolic)"
        )));
    }
    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - v_mag;

    let dv = tangential_burn(v, dv_mag);
    let burns = vec![ImpulsiveBurnSpec::with_frame(
        ctx.epoch,
        [dv_mag, 0.0, 0.0],
        BurnFrame::Vnb,
    )];

    let v_final = add3(v, dv);

    Ok(StepResult {
        label: format!("Tangential burn (target SMA = {target_sma:.1} km, Δv = {dv_mag:+.4} km/s)"),
        burns,
        delta_v: dv_mag.abs(),
        final_state: join_state(r, v_final),
        final_epoch: ctx.epoch,
        metadata: None,
    })
}

/// Single burn to circularize at the current radius.
pub fn solve_circularize(ctx: &PlanningContext) -> LeibnizResult<StepResult> {
    let r = position(&ctx.state);
    let r_mag = norm3(r);
    // Target SMA = current radius (circular orbit at this altitude)
    solve_tangential_burn(ctx, r_mag)
}

// ---------------------------------------------------------------------------
// Hohmann
// ---------------------------------------------------------------------------

/// Solve a Hohmann transfer in the actual inertial frame.
///
/// Instead of using the canonical-frame burns from `impulsive::hohmann_transfer`,
/// we compute the scalar delta-v magnitudes from vis-viva and apply them along
/// the velocity direction at each burn point.
pub fn solve_hohmann(ctx: &PlanningContext, target_radius: f64) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r1 = norm3(r);
    let v_actual = norm3(v);
    let r2 = target_radius;
    let mu = ctx.mu;

    if r1 <= 0.0 || r2 <= 0.0 {
        return Err(LeibnizError::validation("radii must be positive"));
    }

    let a_t = (r1 + r2) / 2.0;

    // Vis-viva: speed needed at r1 for the transfer orbit SMA
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_t)).sqrt();
    // Use ACTUAL velocity, not circular assumption (orbit may be elliptical)
    let dv1_mag = v_t1 - v_actual;

    let tof = PI * (a_t.powi(3) / mu).sqrt();

    // Burn 1: tangential at current state
    let dv1 = tangential_burn(v, dv1_mag);
    let burn1 = ImpulsiveBurnSpec::with_frame(ctx.epoch, [dv1_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 2 epoch (on the transfer orbit, so add dv1 first)
    let v_after_burn1 = add3(v, dv1);
    let (r2_actual, v2_pre) = propagate_coast(r, v_after_burn1, tof, ctx, ctx.epoch);

    // Burn 2: circularize at actual arrival radius using actual arrival speed
    let v_c2_actual = (mu / norm3(r2_actual)).sqrt();
    let dv2_mag = v_c2_actual - norm3(v2_pre);
    let dv2 = tangential_burn(v2_pre, dv2_mag);
    let burn2 = ImpulsiveBurnSpec::with_frame(ctx.epoch + tof, [dv2_mag, 0.0, 0.0], BurnFrame::Vnb);

    let burns = vec![burn1, burn2];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    let v_final = add3(v2_pre, dv2);

    Ok(StepResult {
        label: format!("Hohmann transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r2_actual, v_final),
        final_epoch: ctx.epoch + tof,
        metadata: None,
    })
}

// ---------------------------------------------------------------------------
// Bi-elliptic
// ---------------------------------------------------------------------------

/// Solve a bi-elliptic transfer in the actual inertial frame.
pub fn solve_bielliptic(
    ctx: &PlanningContext,
    target_radius: f64,
    intermediate_radius: f64,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r1 = norm3(r);
    let v_actual = norm3(v);
    let r2 = target_radius;
    let r_b = intermediate_radius;
    let mu = ctx.mu;

    if r_b <= r1 || r_b <= r2 {
        return Err(LeibnizError::validation(
            "intermediate radius must exceed both initial and target",
        ));
    }

    let a_1 = (r1 + r_b) / 2.0;
    let a_2 = (r_b + r2) / 2.0;

    // Vis-viva: speed needed at r1 for the first transfer ellipse
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_1)).sqrt();

    let tof1 = PI * (a_1.powi(3) / mu).sqrt();
    let tof2 = PI * (a_2.powi(3) / mu).sqrt();

    // Burn 1: use actual velocity, not circular assumption
    let dv1_mag = v_t1 - v_actual;
    let dv1 = tangential_burn(v, dv1_mag);
    let burn1 = ImpulsiveBurnSpec::with_frame(ctx.epoch, [dv1_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 2
    let v_after1 = add3(v, dv1);
    let (r_at_b, v_at_b) = propagate_coast(r, v_after1, tof1, ctx, ctx.epoch);

    // Burn 2: transition from first to second transfer ellipse at actual state
    let v_t2_b = (mu * (2.0 / norm3(r_at_b) - 1.0 / a_2)).sqrt();
    let dv2_mag = v_t2_b - norm3(v_at_b);
    let dv2 = tangential_burn(v_at_b, dv2_mag);
    let burn2 =
        ImpulsiveBurnSpec::with_frame(ctx.epoch + tof1, [dv2_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 3
    let v_after2 = add3(v_at_b, dv2);
    let (r_at_r2, v_at_r2) = propagate_coast(r_at_b, v_after2, tof2, ctx, ctx.epoch + tof1);

    // Burn 3: circularize at actual arrival radius
    let v_c2_actual = (mu / norm3(r_at_r2)).sqrt();
    let dv3_mag = v_c2_actual - norm3(v_at_r2);
    let dv3 = tangential_burn(v_at_r2, dv3_mag);
    let burn3 =
        ImpulsiveBurnSpec::with_frame(ctx.epoch + tof1 + tof2, [dv3_mag, 0.0, 0.0], BurnFrame::Vnb);

    let v_final = add3(v_at_r2, dv3);

    let burns = vec![burn1, burn2, burn3];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    Ok(StepResult {
        label: format!("Bi-elliptic transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r_at_r2, v_final),
        final_epoch: ctx.epoch + tof1 + tof2,
        metadata: None,
    })
}

// ---------------------------------------------------------------------------
// Plane change
// ---------------------------------------------------------------------------

/// Solve a plane change in the actual inertial frame.
///
/// The delta-v has two components relative to the orbit:
/// - Along-track (velocity direction): v·(cos(Δi) - 1)
/// - Cross-track (orbit normal direction): v·sin(Δi)
pub fn solve_plane_change(ctx: &PlanningContext, delta_inc_rad: f64) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let v_mag = norm3(v);

    if v_mag < 1.0e-15 {
        return Err(LeibnizError::validation("velocity magnitude is zero"));
    }

    // Velocity unit vector (along-track)
    let v_hat = scale3(v, 1.0 / v_mag);

    // Orbit normal: h = r × v, then h_hat
    let h = cross3(r, v);
    let h_mag = norm3(h);
    let h_hat = if h_mag > 1.0e-15 {
        scale3(h, 1.0 / h_mag)
    } else {
        [0.0, 0.0, 1.0] // fallback for degenerate case
    };

    // Delta-v components in the orbit frame
    let dv_along = v_mag * (delta_inc_rad.cos() - 1.0);
    let dv_normal = v_mag * delta_inc_rad.sin();

    // Project into inertial frame: dv = dv_along * v_hat + dv_normal * h_hat
    let dv = [
        dv_along * v_hat[0] + dv_normal * h_hat[0],
        dv_along * v_hat[1] + dv_normal * h_hat[1],
        dv_along * v_hat[2] + dv_normal * h_hat[2],
    ];

    let burns = vec![ImpulsiveBurnSpec::with_frame(
        ctx.epoch,
        [dv_along, dv_normal, 0.0],
        BurnFrame::Vnb,
    )];
    let total_dv = norm3(dv);

    let v_final = add3(v, dv);

    Ok(StepResult {
        label: format!("Plane change Δi = {:.2}°", delta_inc_rad.to_degrees()),
        burns,
        delta_v: total_dv,
        final_state: join_state(r, v_final),
        final_epoch: ctx.epoch,
        metadata: None,
    })
}

// ---------------------------------------------------------------------------
// Full plane change (match orbital plane)
// ---------------------------------------------------------------------------

/// Analytical plane change to match a target orbital plane defined by its
/// normal vector.
///
/// Rotates the velocity vector so the resulting orbit normal aligns with the
/// target. Uses Rodrigues' rotation formula: v_new = R(k, θ) · v, where k is
/// the axis from the current to the target orbit normal and θ is the angle
/// between them.
///
/// `target_h_hat`: unit orbit-normal of the target plane.
pub fn solve_match_plane(
    ctx: &PlanningContext,
    target_h_hat: [f64; 3],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let v_mag = norm3(v);

    if v_mag < 1.0e-15 {
        return Err(LeibnizError::validation("velocity magnitude is zero"));
    }

    // Current orbit normal
    let h = cross3(r, v);
    let h1 = normalize3(h)
        .ok_or_else(|| LeibnizError::validation("degenerate orbit: angular momentum is zero"))?;

    // Angle between the two planes
    let cos_theta = dot3(h1, target_h_hat).clamp(-1.0, 1.0);

    // If planes are already aligned, no burn needed
    if (1.0 - cos_theta.abs()) < 1.0e-12 {
        // Check if anti-parallel (180° plane change)
        if cos_theta < 0.0 {
            // Can't do a 180° plane change analytically in a single burn
            // at an arbitrary position; fall back to the scalar formula.
            let dv_mag = 2.0 * v_mag;
            let v_hat = scale3(v, 1.0 / v_mag);
            let dv = scale3(v_hat, -dv_mag);
            let v_final = add3(v, dv);
            return Ok(StepResult {
                label: "Plane change 180°".to_string(),
                burns: vec![ImpulsiveBurnSpec::with_frame(
                    ctx.epoch,
                    [-dv_mag, 0.0, 0.0],
                    BurnFrame::Vnb,
                )],
                delta_v: dv_mag,
                final_state: join_state(r, v_final),
                final_epoch: ctx.epoch,
                metadata: None,
            });
        }
        return Ok(StepResult {
            label: "Plane change (already aligned)".to_string(),
            burns: vec![],
            delta_v: 0.0,
            final_state: ctx.state,
            final_epoch: ctx.epoch,
            metadata: None,
        });
    }

    let theta = cos_theta.acos();

    // Rotation axis: k = h1 × h2 (normalized)
    let k = normalize3(cross3(h1, target_h_hat))
        .ok_or_else(|| LeibnizError::validation("orbit normals are parallel"))?;

    let v_new = rodrigues_rotation(v, k, cos_theta, theta.sin());

    let dv = sub3(v_new, v);
    let total_dv = norm3(dv);

    // Decompose dv into VNB components
    let v_hat_vnb = scale3(v, 1.0 / v_mag);
    let b_hat_vnb = cross3(v_hat_vnb, h1);
    let dv_vnb = [dot3(dv, v_hat_vnb), dot3(dv, h1), dot3(dv, b_hat_vnb)];

    Ok(StepResult {
        label: format!("Match orbital plane (Δθ = {:.2}°)", theta.to_degrees()),
        burns: vec![ImpulsiveBurnSpec::with_frame(
            ctx.epoch,
            dv_vnb,
            BurnFrame::Vnb,
        )],
        delta_v: total_dv,
        final_state: join_state(r, v_new),
        final_epoch: ctx.epoch,
        metadata: None,
    })
}

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

/// Escape burn to achieve a target C3 (characteristic energy).
///
/// Coasts to periapsis before burning to exploit the Oberth effect. When an
/// `asymptote_direction` is provided (the **outbound** v-infinity direction,
/// per Battin §11.2), the burn aligns with the periapsis velocity of the
/// departure hyperbola via Rodrigues rotation.
///
/// In n-body mode, the coast to periapsis uses event detection under multi-body
/// dynamics. The burn sizing (vis-viva) is the same in both modes.
pub fn solve_escape(
    ctx: &PlanningContext,
    c3: f64,
    asymptote_direction: Option<[f64; 3]>,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu;

    // Check if already at periapsis (|r·v| < threshold).
    let rdot = dot3(r, v);
    let at_periapsis = rdot.abs() < 1.0e-8 * norm3(r);

    // Coast to periapsis for Oberth-optimal burn placement.
    let (r_peri, v_peri, dt_to_peri) = if at_periapsis {
        (r, v, 0.0)
    } else {
        coast_to_periapsis(r, v, ctx)
    };

    let peri_epoch = ctx.epoch + dt_to_peri;
    let r_peri_mag = norm3(r_peri);
    let v_peri_mag = norm3(v_peri);

    // Vis-viva: v² = 2μ/r + C3
    let v_needed_sq = 2.0 * mu / r_peri_mag + c3;
    if v_needed_sq <= 0.0 {
        return Ok(StepResult {
            label: "Escape (already on escape trajectory)".into(),
            burns: vec![],
            delta_v: 0.0,
            final_state: ctx.state,
            final_epoch: ctx.epoch,
            metadata: None,
        });
    }

    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - v_peri_mag;

    // Compute inertial delta-v at periapsis.
    //
    // When an asymptote direction is provided, the burn aligns with the
    // periapsis velocity of the departure hyperbola whose outbound asymptote
    // points along `asymptote_direction`. The rotation follows Battin §11.2:
    //
    //   S_hat = asymptote_direction / |asymptote_direction|
    //   e     = 1 + r_p * v_inf^2 / mu
    //   delta = arcsin(1/e)                     (half turn angle)
    //   h_hat = normalize(S_hat × v_parking)    (orbit plane normal)
    //   v_p   = R(h_hat, delta - π/2) · S_hat   (periapsis velocity direction)
    //   dv    = v_needed * v_p - v_peri          (delta-v vector)
    let dv_inertial = if let Some(dir) = asymptote_direction {
        let v_inf_sq = c3.max(0.0);
        let v_inf_mag = v_inf_sq.sqrt();
        if v_inf_mag > 1e-12 {
            if let (Some(s_hat), Some(v_park_hat)) = (normalize3(dir), normalize3(v_peri)) {
                let h_cross = cross3(s_hat, v_park_hat);
                if let Some(h_hat) = normalize3(h_cross) {
                    let e_dep = 1.0 + r_peri_mag * v_inf_sq / mu;
                    let delta = (1.0 / e_dep).clamp(0.0, 1.0).asin();
                    let angle = delta - PI / 2.0;
                    let v_dir = rodrigues_rotation(s_hat, h_hat, angle.cos(), angle.sin());
                    let v_hyp_peri = scale3(v_dir, v_needed);
                    sub3(v_hyp_peri, v_peri)
                } else {
                    tangential_burn(v_peri, dv_mag) // S ∥ v — degenerate
                }
            } else {
                tangential_burn(v_peri, dv_mag)
            }
        } else {
            tangential_burn(v_peri, dv_mag) // C3 ≈ 0
        }
    } else {
        tangential_burn(v_peri, dv_mag) // no asymptote — tangential
    };

    // Decompose into VNB components so that `burns` and `final_state` derive
    // from the same inertial delta-v vector.
    let v_hat = normalize3(v_peri).unwrap_or([1.0, 0.0, 0.0]);
    let h_vec = cross3(r_peri, v_peri);
    let n_hat = normalize3(h_vec).unwrap_or([0.0, 0.0, 1.0]);
    let b_hat = cross3(v_hat, n_hat);
    let dv_vnb = [
        dot3(dv_inertial, v_hat),
        dot3(dv_inertial, n_hat),
        dot3(dv_inertial, b_hat),
    ];

    // frame_origin/frame_body set by planner post-solve (planner.rs:117-121).
    let burns = vec![ImpulsiveBurnSpec::with_frame(
        peri_epoch,
        dv_vnb,
        BurnFrame::Vnb,
    )];
    let total_dv = norm3(dv_inertial);
    let v_post = add3(v_peri, dv_inertial);

    // Build departure metadata.
    let v_inf_mag = c3.max(0.0).sqrt();
    let v_inf_dep = asymptote_direction
        .and_then(normalize3)
        .map(|d| scale3(d, v_inf_mag));
    let e_dep = if r_peri_mag > 0.0 && v_inf_mag > 0.0 {
        Some(1.0 + r_peri_mag * c3.max(0.0) / mu)
    } else {
        None
    };
    let (dla, rla) = v_inf_dep.map(dla_rla).unwrap_or((None, None));

    Ok(StepResult {
        label: format!("Escape burn at periapsis (C3 = {c3:.2} km²/s²)"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r_peri, v_post),
        final_epoch: peri_epoch,
        metadata: Some(TransferMetadata {
            c3_departure: Some(c3),
            v_inf_departure: v_inf_dep,
            dla,
            rla,
            e_departure: e_dep,
            ..Default::default()
        }),
    })
}
