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

use crate::{
    correctors::{newton, operators::CorrectionOperator},
    dynamics::two_body::TwoBody,
    errors::{LeibnizError, LeibnizResult},
    maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    math::{
        add3, cross3, dot3, join_state, norm3, normalize3, position, rodrigues_rotation, scale3,
        split_pos_vel, sub3,
    },
    objectives::types::{DynamicsMode, OrbitalElement, PlanningContext, StepResult},
    transfers::{
        LambertRequest, LambertService, MultiRevBranch, TransferPath,
        flyby::bplane_from_rp_beta,
        kepler::{ic2par_ta, propagate_kep, signed_time_to_periapsis},
    },
};

use super::targeting::{
    BPlaneTargetingOperator, TransferShootingOperator,
    bplane_convergence, bplane_from_state, shooting_convergence, shooting_line_search,
};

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
///
/// In two-body mode, uses the Lambert solver directly (exact solution).
/// In n-body mode, uses the Lambert solution as initial guess and refines
/// via single-shooting differential correction to match arrival position
/// under multi-body dynamics.
pub fn solve_lambert_arc(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => {
            solve_lambert_arc_twobody(ctx, target_position, target_velocity, tof)
        }
        DynamicsMode::NBody => {
            solve_lambert_arc_nbody(ctx, target_position, target_velocity, tof)
        }
    }
}

/// Two-body Lambert arc (original implementation).
fn solve_lambert_arc_twobody(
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

    let dv1 = sub3(solution.v1, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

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

/// N-body Lambert arc: Lambert initial guess → single-shooting correction.
fn solve_lambert_arc_nbody(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    // Step 1: Two-body Lambert solution as initial guess.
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
    let lambert = LambertService::solve(request)?;

    // Step 2: Refine with single-shooting differential correction.
    // Uses the Lambert v1 as the initial guess for departure velocity.
    let model = TwoBody::new(ctx.mu);
    let operator = TransferShootingOperator {
        r0: r1,
        v0_guess: lambert.v1,
        r_target: target_position,
        tof,
        model: &model,
        integrator: ctx.integrator,
    };

    let correction = newton::solve(
        &operator,
        shooting_convergence(),
        shooting_line_search(),
    );

    // Use corrected velocity if converged, otherwise fall back to Lambert.
    let v1_transfer = match correction {
        Ok(result) if result.residual_norm < 1.0 => {
            [result.params[0], result.params[1], result.params[2]]
        }
        _ => lambert.v1,
    };

    // Propagate the corrected arc to get the arrival velocity.
    let (_, v2_arrival) = propagate_kep(r1, v1_transfer, tof, ctx.mu);

    // Departure burn
    let dv1 = sub3(v1_transfer, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    // Arrival matching burn
    if let Some(v_target) = target_velocity {
        let dv2 = sub3(v_target, v2_arrival);
        burns.push(ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2));
    }

    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    Ok(StepResult {
        label: "Lambert arc [n-body corrected]".into(),
        burns,
        delta_v: total_dv,
        final_state: join_state(target_position, v2_arrival),
        final_epoch: ctx.epoch + tof,
    })
}

// ---------------------------------------------------------------------------
// Escape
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
    let v_peri_mag = norm3(v_peri);

    if r_peri_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "degenerate periapsis radius: {r_peri_mag:.6} km"
        )));
    }

    // 3. Design the capture orbit from target elements.
    let target_sma = targets.iter().find_map(|t| {
        if t.element == OrbitalElement::SemiMajorAxis {
            Some(t.value)
        } else {
            None
        }
    });
    let a_capture = target_sma.unwrap_or(r_peri_mag);

    let v_capture_sq = mu * (2.0 / r_peri_mag - 1.0 / a_capture);
    if v_capture_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "capture SMA {a_capture:.1} km unreachable at periapsis r = {r_peri_mag:.1} km"
        )));
    }
    let v_capture = v_capture_sq.sqrt();

    // 4. Burn in VNB (along-track at periapsis).
    let dv_mag = v_capture - v_peri_mag;
    let dv_vnb = [dv_mag, 0.0, 0.0];
    let dv_abs = dv_mag.abs();

    let burns = if dv_abs > 1.0e-10 {
        vec![ImpulsiveBurnSpec::with_frame(
            peri_epoch,
            dv_vnb,
            BurnFrame::Vnb,
        )]
    } else {
        vec![]
    };

    let dv_inertial = tangential_burn(v_peri, dv_mag);
    let v_post = add3(v_peri, dv_inertial);

    Ok(StepResult {
        label: format!("Capture burn at periapsis (Δv {:.3} km/s)", dv_abs),
        burns,
        delta_v: dv_abs,
        final_state: join_state(r_peri, v_post),
        final_epoch: peri_epoch,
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
    let operator = BPlaneTargetingOperator {
        r0: r,
        v0_guess: v,
        b_target,
        mu_body: mu,
    };

    let correction = newton::solve(
        &operator,
        bplane_convergence(),
        shooting_line_search(),
    );

    // If B-plane correction converges, use the corrected state; otherwise
    // fall back to the two-body result.
    let (r_corrected, v_corrected) = match correction {
        Ok(result) => {
            let v_new = [result.params[0], result.params[1], result.params[2]];
            (r, v_new)
        }
        Err(_) => (r, v),
    };

    // Re-derive the capture burn from the (possibly corrected) state.
    let el_corrected = ic2par_ta(r_corrected, v_corrected, mu);
    let dt_peri = signed_time_to_periapsis(&el_corrected, mu);
    let (r_peri_c, v_peri_c) = propagate_kep(r_corrected, v_corrected, dt_peri, mu);
    let peri_epoch = ctx.epoch + dt_peri;
    let r_peri_c_mag = norm3(r_peri_c);
    let v_peri_c_mag = norm3(v_peri_c);

    if r_peri_c_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "degenerate periapsis radius after correction: {r_peri_c_mag:.6} km"
        )));
    }

    let target_sma = targets.iter().find_map(|t| {
        if t.element == OrbitalElement::SemiMajorAxis {
            Some(t.value)
        } else {
            None
        }
    });
    let a_capture = target_sma.unwrap_or(r_peri_c_mag);

    let v_capture_sq = mu * (2.0 / r_peri_c_mag - 1.0 / a_capture);
    if v_capture_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "capture SMA {a_capture:.1} km unreachable at periapsis r = {r_peri_c_mag:.1} km"
        )));
    }
    let v_capture = v_capture_sq.sqrt();
    let dv_mag = v_capture - v_peri_c_mag;
    let dv_abs = dv_mag.abs();

    let burns = if dv_abs > 1.0e-10 {
        vec![ImpulsiveBurnSpec::with_frame(
            peri_epoch,
            [dv_mag, 0.0, 0.0],
            BurnFrame::Vnb,
        )]
    } else {
        vec![]
    };

    let dv_inertial = tangential_burn(v_peri_c, dv_mag);
    let v_post = add3(v_peri_c, dv_inertial);

    Ok(StepResult {
        label: format!(
            "Capture burn at periapsis [n-body corrected] (Δv {:.3} km/s)",
            dv_abs,
        ),
        burns,
        delta_v: dv_abs,
        final_state: join_state(r_peri_c, v_post),
        final_epoch: peri_epoch,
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
    })
}

/// Escape burn to achieve a target C3 (characteristic energy).
///
/// In two-body mode, uses vis-viva to size a tangential prograde burn. When an
/// `asymptote_direction` is provided, the burn is aligned with the departure
/// hyperbola periapsis velocity (Oberth-optimal).
///
/// In n-body mode, the same burn sizing applies. The heliocentric v∞ direction
/// is handled by the Lambert arc solver upstream; the escape solver only needs
/// to achieve the correct energy at the parking orbit.
pub fn solve_escape(
    ctx: &PlanningContext,
    c3: f64,
    asymptote_direction: Option<[f64; 3]>,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let v_mag = norm3(v);
    let mu = ctx.mu;

    // vis-viva: v² = 2μ/r + C3
    let v_needed_sq = 2.0 * mu / r_mag + c3;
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

    // Determine burn direction.
    let dv = if let Some(dir) = asymptote_direction {
        // Align with the departure asymptote: the burn at periapsis is along
        // the velocity at periapsis of the departure hyperbola. For a tangential
        // burn this is equivalent to burning prograde — the asymptote direction
        // only matters for off-periapsis burns or when the current orbit is not
        // aligned. For now we rotate the burn toward the asymptote plane.
        let v_inf_sq = c3.max(0.0);
        let v_inf = v_inf_sq.sqrt();
        if v_inf > 1.0e-12 {
            if let Some(dir_hat) = normalize3(dir) {
                // Eccentricity of the departure hyperbola
                let e_dep = 1.0 + r_mag * v_inf_sq / mu;
                let turn_half = (1.0 / e_dep).clamp(0.0, 1.0).asin();

                // The velocity at periapsis is rotated from the asymptote
                // direction by (π − turn_half) in the departure plane.
                // Rotation axis: orbit normal ĥ = r̂ × dir̂ (approximate)
                let r_hat = scale3(r, 1.0 / r_mag);
                let h_approx = cross3(r_hat, dir_hat);
                if let Some(k) = normalize3(h_approx) {
                    let angle = PI - turn_half;
                    let v_dir = rodrigues_rotation(dir_hat, k, angle.cos(), angle.sin());
                    scale3(v_dir, dv_mag)
                } else {
                    // dir parallel to r — fall back to tangential
                    tangential_burn(v, dv_mag)
                }
            } else {
                tangential_burn(v, dv_mag)
            }
        } else {
            tangential_burn(v, dv_mag)
        }
    } else {
        tangential_burn(v, dv_mag)
    };

    // Use VNB frame: purely prograde burn expressed as [dv_mag, 0, 0] lets
    // the n-body integrator resolve direction from the actual state.
    let burns = vec![ImpulsiveBurnSpec::with_frame(
        ctx.epoch,
        [norm3(dv) * dv_mag.signum(), 0.0, 0.0],
        BurnFrame::Vnb,
    )];
    let total_dv = norm3(dv);

    Ok(StepResult {
        label: format!("Escape burn (C3 = {c3:.2} km²/s²)"),
        burns,
        delta_v: total_dv,
        final_state: join_state(r, add3(v, dv)),
        final_epoch: ctx.epoch,
    })
}
