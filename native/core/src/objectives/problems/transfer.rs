/// Transfer problem implementations: analytical Hohmann/bi-elliptic and
/// Lambert-based transfers.
///
/// The analytical functions in `maneuvers::impulsive` compute burns in a
/// canonical frame (spacecraft at [r,0,0] moving along y). This module
/// re-derives the delta-v in the actual inertial frame by:
/// 1. Using vis-viva to get the scalar magnitude at each burn point.
/// 2. Propagating to each burn epoch to get the local velocity direction.
/// 3. Projecting the magnitude along that direction.
use std::f64::consts::PI;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::maneuvers::types::{BurnFrame, ImpulsiveBurnSpec};
use crate::math::{
    add3, cross3, dot3, join_state, norm3, normalize3, position, rodrigues_rotation, scale3,
    split_pos_vel, sub3,
};
use crate::objectives::types::{PlanningContext, StepResult};
use crate::transfers::kepler::propagate_kep;
use crate::transfers::{LambertRequest, LambertService, MultiRevBranch, TransferPath};

// ---------------------------------------------------------------------------
// Helpers: velocity-direction burn construction
// ---------------------------------------------------------------------------

/// Build a tangential burn in the actual inertial frame.
/// `dv_mag` is signed: positive = prograde, negative = retrograde.
fn tangential_burn(v: [f64; 3], dv_mag: f64) -> [f64; 3] {
    let v_norm = norm3(v);
    if v_norm < 1.0e-15 {
        return [dv_mag, 0.0, 0.0];
    }
    let inv = dv_mag / v_norm;
    [v[0] * inv, v[1] * inv, v[2] * inv]
}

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
    let burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv)];

    let v_final = add3(v, dv);

    Ok(StepResult {
        label: format!("Tangential burn (target SMA = {target_sma:.1} km, Δv = {dv_mag:+.4} km/s)"),
        burns,
        delta_v: dv_mag.abs(),
        final_state: join_state(r, v_final),
        final_epoch: ctx.epoch,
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
    let burn1 = ImpulsiveBurnSpec::new(ctx.epoch, dv1);

    // Propagate to burn 2 epoch (on the transfer orbit, so add dv1 first)
    let v_after_burn1 = add3(v, dv1);
    let (r2_actual, v2_pre) = propagate_kep(r, v_after_burn1, tof, mu);

    // Burn 2: circularize at actual arrival radius using actual arrival speed
    let v_c2_actual = (mu / norm3(r2_actual)).sqrt();
    let dv2_mag = v_c2_actual - norm3(v2_pre);
    let dv2 = tangential_burn(v2_pre, dv2_mag);
    let burn2 = ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2);

    let burns = vec![burn1, burn2];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    let v_final = add3(v2_pre, dv2);

    Ok(StepResult {
        label: format!("Hohmann transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r2_actual, v_final),
        final_epoch: ctx.epoch + tof,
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
    let burn1 = ImpulsiveBurnSpec::new(ctx.epoch, dv1);

    // Propagate to burn 2
    let v_after1 = add3(v, dv1);
    let (r_at_b, v_at_b) = propagate_kep(r, v_after1, tof1, mu);

    // Burn 2: transition from first to second transfer ellipse at actual state
    let v_t2_b = (mu * (2.0 / norm3(r_at_b) - 1.0 / a_2)).sqrt();
    let dv2_mag = v_t2_b - norm3(v_at_b);
    let dv2 = tangential_burn(v_at_b, dv2_mag);
    let burn2 = ImpulsiveBurnSpec::new(ctx.epoch + tof1, dv2);

    // Propagate to burn 3
    let v_after2 = add3(v_at_b, dv2);
    let (r_at_r2, v_at_r2) = propagate_kep(r_at_b, v_after2, tof2, mu);

    // Burn 3: circularize at actual arrival radius
    let v_c2_actual = (mu / norm3(r_at_r2)).sqrt();
    let dv3_mag = v_c2_actual - norm3(v_at_r2);
    let dv3 = tangential_burn(v_at_r2, dv3_mag);
    let burn3 = ImpulsiveBurnSpec::new(ctx.epoch + tof1 + tof2, dv3);

    let v_final = add3(v_at_r2, dv3);

    let burns = vec![burn1, burn2, burn3];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    Ok(StepResult {
        label: format!("Bi-elliptic transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r_at_r2, v_final),
        final_epoch: ctx.epoch + tof1 + tof2,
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

    let burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv)];
    let total_dv = norm3(dv);

    let v_final = add3(v, dv);

    Ok(StepResult {
        label: format!("Plane change Δi = {:.2}°", delta_inc_rad.to_degrees()),
        burns,
        delta_v: total_dv,
        final_state: join_state(r, v_final),
        final_epoch: ctx.epoch,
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
                burns: vec![ImpulsiveBurnSpec::new(ctx.epoch, dv)],
                delta_v: dv_mag,
                final_state: join_state(r, v_final),
                final_epoch: ctx.epoch,
            });
        }
        return Ok(StepResult {
            label: "Plane change (already aligned)".to_string(),
            burns: vec![],
            delta_v: 0.0,
            final_state: ctx.state,
            final_epoch: ctx.epoch,
        });
    }

    let theta = cos_theta.acos();

    // Rotation axis: k = h1 × h2 (normalized)
    let k = normalize3(cross3(h1, target_h_hat))
        .ok_or_else(|| LeibnizError::validation("orbit normals are parallel"))?;

    let v_new = rodrigues_rotation(v, k, cos_theta, theta.sin());

    let dv = sub3(v_new, v);
    let total_dv = norm3(dv);

    Ok(StepResult {
        label: format!("Match orbital plane (Δθ = {:.2}°)", theta.to_degrees()),
        burns: vec![ImpulsiveBurnSpec::new(ctx.epoch, dv)],
        delta_v: total_dv,
        final_state: join_state(r, v_new),
        final_epoch: ctx.epoch,
    })
}

// ---------------------------------------------------------------------------
// Lambert arc
// ---------------------------------------------------------------------------

/// Solve a Lambert arc to a target position, optionally matching arrival velocity.
pub fn solve_lambert_arc(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    let request = LambertRequest {
        r1,
        r2: target_position,
        tof_seconds: tof,
        revolutions: 0,
        mu: ctx.mu,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    };

    let solution = LambertService::solve(request)?;

    // Departure burn: difference in inertial frame (already correct)
    let dv1 = sub3(solution.v1, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    // Arrival matching burn (if velocity target specified)
    if let Some(v_target) = target_velocity {
        let dv2 = sub3(v_target, solution.v2);
        burns.push(ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2));
    }

    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    Ok(StepResult {
        label: "Lambert arc".into(),
        burns,
        delta_v: total_dv,
        final_state: join_state(target_position, solution.v2),
        final_epoch: ctx.epoch + tof,
    })
}

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

/// Compute escape burn in the actual inertial frame (tangential).
/// Analytical capture from a hyperbolic approach into a bound transfer orbit.
///
/// Applies a retrograde burn at the current position to enter an elliptical
/// transfer orbit. The transfer orbit is chosen with apoapsis at the current
/// radius and periapsis derived from the target elements (or a reasonable
/// default). The caller should follow up with element targeting from the
/// resulting bound orbit to match remaining constraints.
pub fn solve_hyperbolic_capture(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
) -> LeibnizResult<StepResult> {
    use crate::objectives::types::OrbitalElement;

    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let mu = ctx.mu;

    // Derive desired periapsis from target elements
    let target_sma = targets
        .iter()
        .find_map(|t| {
            if t.element == OrbitalElement::SemiMajorAxis {
                Some(t.value)
            } else {
                None
            }
        });
    let target_ecc = targets
        .iter()
        .find_map(|t| {
            if t.element == OrbitalElement::Eccentricity {
                Some(t.value)
            } else {
                None
            }
        });

    // Target periapsis: from explicit elements, or default low orbit
    let body_radius = ctx.central_body_radius.unwrap_or(0.0);
    let r_p_target = match (target_sma, target_ecc) {
        (Some(a), Some(e)) => a * (1.0 - e),
        (Some(a), None) => {
            // No eccentricity target — assume we want a reasonable periapsis.
            // Use the target SMA as a lower bound (circular-ish target).
            a * 0.8 // Slightly below SMA to allow eccentricity adjustment
        }
        _ => body_radius + 200.0, // Default low orbit
    };

    // Transfer orbit: apoapsis at current radius, periapsis at target
    // a_transfer = (r_apoapsis + r_periapsis) / 2
    let r_p_xfer = r_p_target.max(body_radius + 50.0); // Ensure above surface
    let a_xfer = (r_mag + r_p_xfer) / 2.0;

    // Vis-viva at current radius for the transfer orbit
    let v_xfer_sq = mu * (2.0 / r_mag - 1.0 / a_xfer);
    let v_xfer = if v_xfer_sq > 0.0 {
        v_xfer_sq.sqrt()
    } else {
        // Fallback: circularize at current radius
        (mu / r_mag).sqrt()
    };

    // Compute the velocity for the target capture ellipse at the current
    // position.  At apoapsis of the capture orbit the velocity is purely
    // tangential (perpendicular to the radius vector, in the orbital plane).
    // This ensures the orbit has the designed periapsis, unlike a simple
    // tangential burn which preserves the radial velocity component and
    // produces an unintended orbit shape.
    let h = cross3(r, v);
    let h_hat = normalize3(h).unwrap_or([0.0, 0.0, 1.0]);
    let t_hat = normalize3(cross3(h_hat, r)).unwrap_or_else(|| {
        // Fallback: velocity direction if r and h are degenerate
        normalize3(v).unwrap_or([1.0, 0.0, 0.0])
    });
    let v_desired = scale3(t_hat, v_xfer);
    let dv_inertial = sub3(v_desired, v);
    let dv_abs = norm3(dv_inertial);

    // Decompose into VNB so the integrator can resolve the burn direction
    // against the actual N-body state at burn time.
    let v_hat = normalize3(v).unwrap_or([1.0, 0.0, 0.0]);
    let n_hat = normalize3(cross3(r, v)).unwrap_or([0.0, 0.0, 1.0]);
    let b_hat = cross3(v_hat, n_hat);
    let dv_vnb = [
        dot3(dv_inertial, v_hat),
        dot3(dv_inertial, n_hat),
        dot3(dv_inertial, b_hat),
    ];

    let burns = if dv_abs > 1.0e-10 {
        vec![ImpulsiveBurnSpec::with_frame(ctx.epoch, dv_vnb, BurnFrame::Vnb)]
    } else {
        vec![]
    };

    let v_post = add3(v, dv_inertial);
    let (r_final, v_final) = propagate_kep(r, v_post, 1.0, mu);

    Ok(StepResult {
        label: format!("Capture burn (Δv {:.3} km/s)", dv_abs),
        burns,
        delta_v: dv_abs,
        final_state: join_state(r_final, v_final),
        final_epoch: ctx.epoch + 1.0,
    })
}

/// Capture from hyperbolic approach and adjust SMA at periapsis.
///
/// Combines `solve_hyperbolic_capture` (retrograde burn to enter a bound orbit)
/// with an analytical vis-viva burn at periapsis to match `target_sma`.
/// This avoids NLP for SMA changes, which is ill-conditioned at apoapsis
/// where the capture burn fires.
pub fn solve_capture_and_circularize(
    ctx: &PlanningContext,
    targets: &[crate::objectives::types::ElementTarget],
    target_sma: f64,
) -> LeibnizResult<StepResult> {
    use crate::transfers::kepler::{ic2par_ta, time_to_periapsis};

    let mut capture = solve_hyperbolic_capture(ctx, targets)?;
    let mut all_burns = std::mem::take(&mut capture.burns);
    let mut total_dv = capture.delta_v;
    let mut state = capture.final_state;
    let mut epoch = capture.final_epoch;

    // Coast to periapsis where SMA burns are most efficient
    let (r, v) = split_pos_vel(&state);
    let el = ic2par_ta(r, v, ctx.mu);
    let dt = time_to_periapsis(&el, ctx.mu);
    let period = crate::math::orbital_period(el[0].abs(), ctx.mu);

    if dt > 1.0 && dt < period {
        let (r_p, v_p) = propagate_kep(r, v, dt, ctx.mu);
        state = join_state(r_p, v_p);
        epoch += dt;
    }

    // Analytical tangential burn at periapsis to match target SMA
    let peri_ctx = PlanningContext { state, epoch, mu: ctx.mu, ..ctx.clone() };
    let sma_burn = solve_tangential_burn(&peri_ctx, target_sma)?;
    all_burns.extend(sma_burn.burns);
    total_dv += sma_burn.delta_v;
    state = sma_burn.final_state;
    epoch = sma_burn.final_epoch;

    Ok(StepResult {
        label: format!(
            "Capture + circularize ({} burns, Δv {:.3} km/s)",
            all_burns.len(), total_dv,
        ),
        burns: all_burns,
        delta_v: total_dv,
        final_state: state,
        final_epoch: epoch,
    })
}

pub fn solve_escape(
    ctx: &PlanningContext,
    c3: f64,
    _direction: Option<[f64; 3]>,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let v_mag = norm3(v);

    // Required velocity for escape: v² = 2μ/r + c3
    let v_needed_sq = 2.0 * ctx.mu / r_mag + c3;
    if v_needed_sq <= 0.0 {
        return Ok(StepResult {
            label: "Escape (already on escape trajectory)".into(),
            burns: vec![],
            delta_v: 0.0,
            final_state: ctx.state,
            final_epoch: ctx.epoch,
        });
    }

    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - v_mag;

    // Apply along velocity direction (already correct)
    let dv = tangential_burn(v, dv_mag);

    let burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv)];
    let total_dv = norm3(dv);

    Ok(StepResult {
        label: format!("Escape burn (C3 = {c3:.2} km²/s²)"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r, add3(v, dv)),
        final_epoch: ctx.epoch,
    })
}
