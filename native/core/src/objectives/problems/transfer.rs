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
use crate::maneuvers::types::ImpulsiveBurnSpec;
use crate::math::{cross3, norm3, scale3, sub3};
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
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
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

    let v_final = [v[0] + dv[0], v[1] + dv[1], v[2] + dv[2]];

    Ok(StepResult {
        label: format!("Tangential burn (target SMA = {target_sma:.1} km, Δv = {dv_mag:+.4} km/s)"),
        burns,
        delta_v: dv_mag.abs(),
        final_state: [r[0], r[1], r[2], v_final[0], v_final[1], v_final[2]],
        final_epoch: ctx.epoch,
    })
}

/// Single burn to circularize at the current radius.
pub fn solve_circularize(ctx: &PlanningContext) -> LeibnizResult<StepResult> {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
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
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
    let r1 = norm3(r);
    let r2 = target_radius;
    let mu = ctx.mu;

    if r1 <= 0.0 || r2 <= 0.0 {
        return Err(LeibnizError::validation("radii must be positive"));
    }

    let a_t = (r1 + r2) / 2.0;

    // Scalar magnitudes from vis-viva
    let v_c1 = (mu / r1).sqrt();
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_t)).sqrt();
    let v_c2 = (mu / r2).sqrt();
    let v_t2 = (mu * (2.0 / r2 - 1.0 / a_t)).sqrt();
    let dv1_mag = v_t1 - v_c1; // signed: positive = raise, negative = lower
    let dv2_mag = v_c2 - v_t2; // circularize at target

    let tof = PI * (a_t.powi(3) / mu).sqrt();

    // Burn 1: tangential at current state
    let dv1 = tangential_burn(v, dv1_mag);
    let burn1 = ImpulsiveBurnSpec::new(ctx.epoch, dv1);

    // Propagate to burn 2 epoch (on the transfer orbit, so add dv1 first)
    let v_after_burn1 = [v[0] + dv1[0], v[1] + dv1[1], v[2] + dv1[2]];
    let (r2_actual, v2_pre) = propagate_kep(r, v_after_burn1, tof, mu);

    // Burn 2: tangential at arrival
    let dv2 = tangential_burn(v2_pre, dv2_mag);
    let burn2 = ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2);

    let burns = vec![burn1, burn2];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    let v_final = [v2_pre[0] + dv2[0], v2_pre[1] + dv2[1], v2_pre[2] + dv2[2]];

    Ok(StepResult {
        label: format!("Hohmann transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: [
            r2_actual[0],
            r2_actual[1],
            r2_actual[2],
            v_final[0],
            v_final[1],
            v_final[2],
        ],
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
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
    let r1 = norm3(r);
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

    let v_c1 = (mu / r1).sqrt();
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_1)).sqrt();
    let v_t1_b = (mu * (2.0 / r_b - 1.0 / a_1)).sqrt();
    let v_t2_b = (mu * (2.0 / r_b - 1.0 / a_2)).sqrt();
    let v_t2_r2 = (mu * (2.0 / r2 - 1.0 / a_2)).sqrt();
    let v_c2 = (mu / r2).sqrt();

    let tof1 = PI * (a_1.powi(3) / mu).sqrt();
    let tof2 = PI * (a_2.powi(3) / mu).sqrt();

    let dv1_mag = v_t1 - v_c1;
    let dv2_mag = v_t2_b - v_t1_b; // transition at intermediate (note: directions may oppose)
    let dv3_mag = v_c2 - v_t2_r2;

    // Burn 1
    let dv1 = tangential_burn(v, dv1_mag);
    let burn1 = ImpulsiveBurnSpec::new(ctx.epoch, dv1);

    // Propagate to burn 2
    let v_after1 = [v[0] + dv1[0], v[1] + dv1[1], v[2] + dv1[2]];
    let (r_at_b, v_at_b) = propagate_kep(r, v_after1, tof1, mu);

    // Burn 2: at intermediate radius, the velocity direction reverses (half orbit)
    // so dv2 is applied along the velocity direction at that point
    let dv2 = tangential_burn(v_at_b, dv2_mag);
    let burn2 = ImpulsiveBurnSpec::new(ctx.epoch + tof1, dv2);

    // Propagate to burn 3
    let v_after2 = [v_at_b[0] + dv2[0], v_at_b[1] + dv2[1], v_at_b[2] + dv2[2]];
    let (r_at_r2, v_at_r2) = propagate_kep(r_at_b, v_after2, tof2, mu);

    // Burn 3
    let dv3 = tangential_burn(v_at_r2, dv3_mag);
    let burn3 = ImpulsiveBurnSpec::new(ctx.epoch + tof1 + tof2, dv3);

    let v_final = [
        v_at_r2[0] + dv3[0],
        v_at_r2[1] + dv3[1],
        v_at_r2[2] + dv3[2],
    ];

    let burns = vec![burn1, burn2, burn3];
    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    Ok(StepResult {
        label: format!("Bi-elliptic transfer to r = {target_radius:.1} km"),
        burns,
        delta_v: total_dv,
        final_state: [
            r_at_r2[0], r_at_r2[1], r_at_r2[2], v_final[0], v_final[1], v_final[2],
        ],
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
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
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

    let v_final = [v[0] + dv[0], v[1] + dv[1], v[2] + dv[2]];

    Ok(StepResult {
        label: format!("Plane change Δi = {:.2}°", delta_inc_rad.to_degrees()),
        burns,
        delta_v: total_dv,
        final_state: [r[0], r[1], r[2], v_final[0], v_final[1], v_final[2]],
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
    let r1 = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v1 = [ctx.state[3], ctx.state[4], ctx.state[5]];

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
        final_state: [
            target_position[0],
            target_position[1],
            target_position[2],
            solution.v2[0],
            solution.v2[1],
            solution.v2[2],
        ],
        final_epoch: ctx.epoch + tof,
    })
}

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

/// Compute escape burn in the actual inertial frame (tangential).
pub fn solve_escape(
    ctx: &PlanningContext,
    c3: f64,
    _direction: Option<[f64; 3]>,
) -> LeibnizResult<StepResult> {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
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
        final_state: [
            ctx.state[0],
            ctx.state[1],
            ctx.state[2],
            ctx.state[3] + dv[0],
            ctx.state[4] + dv[1],
            ctx.state[5] + dv[2],
        ],
        final_epoch: ctx.epoch,
    })
}
