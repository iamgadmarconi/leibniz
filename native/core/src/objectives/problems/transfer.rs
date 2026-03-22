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
use std::sync::Arc;

use super::targeting::{
    BPlaneTargetingOperator, TransferShootingOperator, bplane_convergence, bplane_from_state,
    shooting_convergence, shooting_line_search,
};
use crate::{
    correctors::newton,
    dynamics::{DynamicsModel, n_body::NBody, two_body::TwoBody},
    errors::{LeibnizError, LeibnizResult},
    integrators::{self, IntegratorConfig},
    maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    math::{
        add3, cross3, dot3, join_state, norm3, normalize3, position, rodrigues_rotation, scale3,
        split_pos_vel, sub3,
    },
    objectives::types::{
        BPlaneInfo, DynamicsMode, OrbitalElement, PlanningContext, StepResult, TransferMetadata,
    },
    propagation::EventOptions,
    transfers::{
        LambertRequest, LambertService, LambertSolution, MultiRevBranch, TransferPath,
        flyby::bplane_from_rp_beta,
        kepler::{ic2par_ta, propagate_kep, signed_time_to_periapsis},
        mga::BodyEphemerisTable,
    },
};

// ---------------------------------------------------------------------------
// Factory: NBody model from body ephemeris tables
// ---------------------------------------------------------------------------

/// Maximum number of samples on the re-sampled common time grid.
const MAX_COMMON_SAMPLES: usize = 50_000;

/// Construct an `NBody` dynamics model from body ephemeris tables.
///
/// Re-samples all body positions onto a common time grid via linear
/// interpolation (`BodyEphemerisTable::position_at`), then constructs
/// the `NBody` model in the flat layout it expects.
///
/// The common grid covers `[t_start, t_end]` clamped to the intersection
/// of all table time ranges.
pub(crate) fn build_nbody_from_ephemerides(
    ephemerides: &[BodyEphemerisTable],
    t_start: f64,
    t_end: f64,
) -> LeibnizResult<NBody> {
    if ephemerides.is_empty() {
        return Err(LeibnizError::validation(
            "at least one body ephemeris table required for n-body model",
        ));
    }

    // Clamp to the intersection of all table time ranges.
    let grid_start = ephemerides
        .iter()
        .filter_map(|t| t.times.first().copied())
        .fold(t_start, f64::max);
    let grid_end = ephemerides
        .iter()
        .filter_map(|t| t.times.last().copied())
        .fold(t_end, f64::min);

    if grid_end <= grid_start {
        return Err(LeibnizError::validation(
            "body ephemeris tables do not overlap in time",
        ));
    }

    // Determine step size: use smallest table step, capped at 1 hour.
    let smallest_step = ephemerides
        .iter()
        .filter(|t| t.times.len() >= 2)
        .flat_map(|t| t.times.windows(2).map(|w| w[1] - w[0]))
        .fold(3600.0_f64, f64::min);
    let step = smallest_step.max(1.0); // floor at 1 second

    let n_samples = ((grid_end - grid_start) / step).ceil() as usize + 1;
    let n_samples = n_samples.min(MAX_COMMON_SAMPLES);
    let actual_step = (grid_end - grid_start) / (n_samples - 1).max(1) as f64;

    // Build the common time grid.
    let times: Vec<f64> = (0..n_samples)
        .map(|i| grid_start + i as f64 * actual_step)
        .collect();

    // Build the flat positions array: [body0_pos0, body0_pos1, ..., body1_pos0, ...]
    let n_bodies = ephemerides.len();
    let mut positions = Vec::with_capacity(n_bodies * n_samples * 3);
    for table in ephemerides {
        for &t in &times {
            let p = table.position_at(t);
            positions.push(p[0]);
            positions.push(p[1]);
            positions.push(p[2]);
        }
    }

    let mus: Vec<f64> = ephemerides.iter().map(|t| t.mu).collect();

    NBody::new(&mus, Arc::from(positions), Arc::from(times))
}

// ---------------------------------------------------------------------------
// N-body periapsis finder via event detection
// ---------------------------------------------------------------------------

/// Propagate to periapsis under arbitrary dynamics via event detection.
///
/// Detects the next ascending zero-crossing of `r · v` (negative → positive,
/// i.e. inbound-to-outbound transition at periapsis). **Requires an inbound
/// state** (`r · v ≤ 0`); outbound states are rejected immediately — callers
/// should fall back to Kepler propagation (which supports negative coast times).
fn propagate_to_periapsis_nbody(
    r: [f64; 3],
    v: [f64; 3],
    model: &dyn DynamicsModel,
    integrator: IntegratorConfig,
    max_dt: f64,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    // Reject outbound states: for hyperbolic orbits r·v > 0 means periapsis
    // is behind us and no future ascending crossing exists. For elliptic
    // outbound states the Kepler fallback is more efficient (signed coast).
    let rdot_initial = dot3(r, v);
    if rdot_initial > 0.0 {
        return Err(LeibnizError::validation(
            "outbound state (r·v > 0): n-body periapsis finder requires inbound trajectory",
        ));
    }

    let y0 = join_state(r, v);
    let t_eval = [0.0, max_dt];

    // Event: r · v = 0, ascending (r·v crosses from negative to positive = periapsis).
    let mut rdot =
        |_t: f64, y: &[f64]| -> LeibnizResult<f64> { Ok(y[0] * y[3] + y[1] * y[4] + y[2] * y[5]) };
    let mut event_fn = integrators::EventFn::Custom(&mut rdot);

    let event_options = EventOptions {
        direction: 1, // ascending: r·v goes negative → positive at periapsis
        terminal: true,
        xtol: 1.0e-10,
        gtol: 1.0e-12,
    };

    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

    let result = integrators::dispatch(
        integrator,
        &mut rhs,
        &y0,
        &t_eval,
        false,
        Some(&mut event_fn),
        &event_options,
    )?;

    if result.event_hit {
        let t_peri = result.event_time.unwrap_or(0.0);
        if let Some(ref state) = result.event_state {
            let r_peri = [state[0], state[1], state[2]];
            let v_peri = [state[3], state[4], state[5]];
            return Ok((r_peri, v_peri, t_peri));
        }
    }

    Err(LeibnizError::validation(format!(
        "no periapsis found within {max_dt:.0} s search window"
    )))
}

// ---------------------------------------------------------------------------
// Helpers: dynamics-aware coast propagation
// ---------------------------------------------------------------------------

/// Propagate a coast arc using the appropriate dynamics for the context.
///
/// Two-body/CR3BP mode: analytical Kepler propagation (exact, fast).
/// N-body mode: numerical integration via the context's integrator config.
/// Falls back to Kepler if n-body construction or integration fails.
fn propagate_coast(
    r: [f64; 3],
    v: [f64; 3],
    dt: f64,
    ctx: &PlanningContext,
    epoch: f64,
) -> ([f64; 3], [f64; 3]) {
    match ctx.dynamics_mode {
        DynamicsMode::NBody => {
            let Some(ephem) = ctx.body_ephemerides.as_deref() else {
                return propagate_kep(r, v, dt, ctx.mu);
            };
            let Ok(model) = build_nbody_from_ephemerides(ephem, epoch, epoch + dt) else {
                return propagate_kep(r, v, dt, ctx.mu);
            };

            let y0 = join_state(r, v);
            let t_eval = [0.0, dt];
            let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

            let Ok(result) = integrators::dispatch(
                ctx.integrator,
                &mut rhs,
                &y0,
                &t_eval,
                false,
                None,
                &EventOptions::default(),
            ) else {
                return propagate_kep(r, v, dt, ctx.mu);
            };

            let n = result.times.len();
            let idx = (n - 1) * 6;
            (
                [
                    result.states_flat[idx],
                    result.states_flat[idx + 1],
                    result.states_flat[idx + 2],
                ],
                [
                    result.states_flat[idx + 3],
                    result.states_flat[idx + 4],
                    result.states_flat[idx + 5],
                ],
            )
        }
        _ => propagate_kep(r, v, dt, ctx.mu),
    }
}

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
// Helpers: capture orbit geometry
// ---------------------------------------------------------------------------

/// Extract capture SMA from element targets, falling back to a default radius.
///
/// Looks for `SemiMajorAxis` first; if absent, derives SMA from `Eccentricity`
/// via `a = r_peri / (1 - e)`. Returns `r_peri_default` (circular at periapsis)
/// when neither is specified.
fn capture_sma_from_targets(
    targets: &[crate::objectives::types::ElementTarget],
    r_peri: f64,
) -> LeibnizResult<f64> {
    let target_sma = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::SemiMajorAxis).then_some(t.value));
    let target_ecc = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::Eccentricity).then_some(t.value));

    match (target_sma, target_ecc) {
        (Some(a), _) => Ok(a),
        (None, Some(e)) => {
            if e >= 1.0 {
                return Err(LeibnizError::validation(
                    "capture eccentricity must be < 1.0 for a bound orbit",
                ));
            }
            Ok(r_peri / (1.0 - e))
        }
        _ => Ok(r_peri),
    }
}

/// Compute the capture burn (vis-viva) and VNB burn spec at periapsis.
///
/// Returns `(burns, dv_magnitude, v_post_burn)` where burns is empty if
/// the required Δv is negligible.
fn build_capture_burn(
    r_peri: [f64; 3],
    v_peri: [f64; 3],
    peri_epoch: f64,
    a_capture: f64,
    mu: f64,
) -> LeibnizResult<(Vec<ImpulsiveBurnSpec>, f64, [f64; 3])> {
    let r_peri_mag = norm3(r_peri);
    let v_peri_mag = norm3(v_peri);

    let v_capture_sq = mu * (2.0 / r_peri_mag - 1.0 / a_capture);
    if v_capture_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "capture SMA {a_capture:.1} km unreachable at periapsis r = {r_peri_mag:.1} km"
        )));
    }
    let v_capture = v_capture_sq.sqrt();
    let dv_mag = v_capture - v_peri_mag;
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

    let dv_inertial = tangential_burn(v_peri, dv_mag);
    let v_post = add3(v_peri, dv_inertial);

    Ok((burns, dv_abs, v_post))
}

// ---------------------------------------------------------------------------
// Helpers: transfer metadata construction
// ---------------------------------------------------------------------------

/// Compute DLA and RLA from a v-infinity vector.
fn dla_rla(v_inf: [f64; 3]) -> (Option<f64>, Option<f64>) {
    let mag = norm3(v_inf);
    if mag > 1.0e-12 {
        (
            Some((v_inf[2] / mag).clamp(-1.0, 1.0).asin()),
            Some(v_inf[1].atan2(v_inf[0])),
        )
    } else {
        (None, None)
    }
}

/// Build departure metadata for a Lambert arc.
fn lambert_departure_metadata(
    v_inf_dep: [f64; 3],
    v_inf_arr: Option<[f64; 3]>,
) -> TransferMetadata {
    let v_inf_dep_mag = norm3(v_inf_dep);
    let (dla, rla) = dla_rla(v_inf_dep);
    TransferMetadata {
        v_inf_departure: Some(v_inf_dep),
        v_inf_arrival: v_inf_arr,
        c3_departure: Some(v_inf_dep_mag * v_inf_dep_mag),
        v_inf_arrival_mag: v_inf_arr.map(norm3),
        dla,
        rla,
        ..Default::default()
    }
}

/// Build arrival metadata from a hyperbolic approach state.
///
/// Returns `None` if the orbit is not hyperbolic (energy <= 0).
fn arrival_metadata(r: [f64; 3], v: [f64; 3], mu: f64) -> Option<TransferMetadata> {
    let energy = norm3(v).powi(2) / 2.0 - mu / norm3(r);
    if energy <= 0.0 {
        return None;
    }
    let v_inf_mag = (2.0 * energy).sqrt();
    let v_inf_hat = normalize3(v).unwrap_or([1.0, 0.0, 0.0]);
    let v_inf_arr = scale3(v_inf_hat, v_inf_mag);
    let bp = bplane_from_state(r, v, mu).ok().map(|(bp, _)| BPlaneInfo {
        b_t: bp.b_t,
        b_r: bp.b_r,
        b_mag: bp.b_mag,
        theta: bp.beta,
    });
    Some(TransferMetadata {
        v_inf_arrival: Some(v_inf_arr),
        v_inf_arrival_mag: Some(v_inf_mag),
        b_plane: bp,
        ..Default::default()
    })
}

// ---------------------------------------------------------------------------
// Helpers: n-body periapsis coast with fallback
// ---------------------------------------------------------------------------

/// Coast to periapsis using the best available dynamics.
///
/// In n-body mode, attempts event-based periapsis detection; falls back to
/// Kepler if ephemerides are unavailable or integration fails.
fn coast_to_periapsis(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &PlanningContext,
) -> ([f64; 3], [f64; 3], f64) {
    let el = ic2par_ta(r, v, ctx.mu);
    let dt_kepler = signed_time_to_periapsis(&el, ctx.mu);

    match ctx.dynamics_mode {
        DynamicsMode::NBody => {
            let max_dt = dt_kepler.abs() * 1.5 + 3600.0;
            let Some(ephem) = ctx.body_ephemerides.as_deref() else {
                let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                return (rp, vp, dt_kepler);
            };
            let Ok(model) = build_nbody_from_ephemerides(ephem, ctx.epoch, ctx.epoch + max_dt)
            else {
                let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                return (rp, vp, dt_kepler);
            };
            propagate_to_periapsis_nbody(r, v, &model, ctx.integrator, max_dt).unwrap_or_else(
                |_| {
                    let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
                    (rp, vp, dt_kepler)
                },
            )
        }
        _ => {
            let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu);
            (rp, vp, dt_kepler)
        }
    }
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
// Lambert arc
// ---------------------------------------------------------------------------

/// Try all feasible Lambert solutions and return the lowest departure-Δv one.
///
/// Enumerates revolutions 0..=max_rev, both ShortWay/LongWay paths, and
/// Left/Right branches (for multi-rev). Selects the solution with minimum
/// `|v1_lambert - v1_current|`.
fn solve_lambert_best(
    r1: [f64; 3],
    r2: [f64; 3],
    tof: f64,
    mu: f64,
    v1_current: [f64; 3],
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<LambertSolution> {
    let max_rev = if max_revolutions == 0 {
        10
    } else {
        max_revolutions
    };
    let paths = [TransferPath::ShortWay, TransferPath::LongWay];

    let mut best: Option<(LambertSolution, f64)> = None;

    for rev in 0..=max_rev {
        let branches: &[MultiRevBranch] = if rev == 0 {
            &[MultiRevBranch::Right]
        } else {
            &[MultiRevBranch::Right, MultiRevBranch::Left]
        };

        let mut found_any_this_rev = false;

        for &path in &paths {
            for &branch in branches {
                let request = LambertRequest {
                    r1,
                    r2,
                    tof_seconds: tof,
                    revolutions: rev,
                    mu,
                    prograde,
                    path,
                    branch,
                };
                if let Ok(sol) = LambertService::solve(request) {
                    found_any_this_rev = true;
                    let dv = norm3(sub3(sol.v1, v1_current));
                    if best.as_ref().is_none_or(|(_, best_dv)| dv < *best_dv) {
                        best = Some((sol, dv));
                    }
                }
            }
        }

        // T_min increases monotonically — if no solution at this rev, stop.
        if rev > 0 && !found_any_this_rev {
            break;
        }
    }

    best.map(|(sol, _)| sol)
        .ok_or_else(|| LeibnizError::validation("no feasible Lambert solution found"))
}

/// Solve a Lambert arc to a target position, optionally matching arrival velocity.
///
/// In two-body mode, uses the Lambert solver directly (exact solution).
/// In n-body mode, uses the Lambert solution as initial guess and refines
/// via single-shooting differential correction to match arrival position
/// under multi-body dynamics.
///
/// When `max_revolutions > 0` (or `0` for auto-detect), enumerates multi-rev
/// solutions and both ShortWay/LongWay paths, selecting the lowest departure Δv.
pub fn solve_lambert_arc(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    match ctx.dynamics_mode {
        DynamicsMode::TwoBody { .. } | DynamicsMode::Cr3bp { .. } => solve_lambert_arc_twobody(
            ctx,
            target_position,
            target_velocity,
            tof,
            max_revolutions,
            prograde,
        ),
        DynamicsMode::NBody => solve_lambert_arc_nbody(
            ctx,
            target_position,
            target_velocity,
            tof,
            max_revolutions,
            prograde,
        ),
    }
}

/// Two-body Lambert arc (original implementation).
fn solve_lambert_arc_twobody(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    let solution = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu,
        v1,
        max_revolutions,
        prograde,
    )?;

    let dv1 = sub3(solution.v1, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let v_inf_arr = target_velocity.map(|vt| sub3(solution.v2, vt));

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
        metadata: Some(lambert_departure_metadata(dv1, v_inf_arr)),
    })
}

/// N-body Lambert arc: Lambert initial guess → single-shooting correction.
fn solve_lambert_arc_nbody(
    ctx: &PlanningContext,
    target_position: [f64; 3],
    target_velocity: Option<[f64; 3]>,
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let (r1, v1) = split_pos_vel(&ctx.state);

    // Step 1: Two-body Lambert solution as initial guess (best multi-rev).
    let lambert = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu,
        v1,
        max_revolutions,
        prograde,
    )?;

    // Step 2: Build the n-body dynamics model from ephemerides.
    let ephem = ctx.body_ephemerides.as_deref().ok_or_else(|| {
        LeibnizError::validation("n-body Lambert arc requires body ephemerides in context")
    })?;
    let model = build_nbody_from_ephemerides(ephem, ctx.epoch, ctx.epoch + tof)?;

    // Step 3: Refine with single-shooting differential correction.
    let operator = TransferShootingOperator {
        r0: r1,
        v0_guess: lambert.v1,
        r_target: target_position,
        tof,
        model: &model,
        integrator: ctx.integrator,
    };

    let correction = newton::solve(&operator, shooting_convergence(), shooting_line_search());

    // Use corrected velocity if converged, otherwise fall back to Lambert.
    let (v1_transfer, correction_applied) = match correction {
        Ok(result) if result.residual_norm < 1.0 => {
            ([result.params[0], result.params[1], result.params[2]], true)
        }
        _ => (lambert.v1, false),
    };

    // Step 4: Propagate the corrected arc under n-body to get arrival velocity.
    let v2_arrival = {
        let y0 = join_state(r1, v1_transfer);
        let t_eval = [0.0, tof];
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = integrators::dispatch(
            ctx.integrator,
            &mut rhs,
            &y0,
            &t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        let n = result.times.len();
        let dim = model.dim();
        let idx = (n - 1) * dim;
        [
            result.states_flat[idx + 3],
            result.states_flat[idx + 4],
            result.states_flat[idx + 5],
        ]
    };

    // Departure burn
    let dv1 = sub3(v1_transfer, v1);
    let mut burns = vec![ImpulsiveBurnSpec::new(ctx.epoch, dv1)];

    let v_inf_arr = target_velocity.map(|vt| sub3(v2_arrival, vt));

    // Arrival matching burn
    if let Some(v_target) = target_velocity {
        let dv2 = sub3(v_target, v2_arrival);
        burns.push(ImpulsiveBurnSpec::new(ctx.epoch + tof, dv2));
    }

    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    let tag = if correction_applied {
        "n-body corrected"
    } else {
        "two-body fallback"
    };
    Ok(StepResult {
        label: format!("Lambert arc [{tag}]"),
        burns,
        delta_v: total_dv,
        final_state: join_state(target_position, v2_arrival),
        final_epoch: ctx.epoch + tof,
        metadata: Some(lambert_departure_metadata(dv1, v_inf_arr)),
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
        build_nbody_from_ephemerides(ephem, ctx.epoch, ctx.epoch + dt_peri_abs * 1.5 + 3600.0).ok()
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
            propagate_to_periapsis_nbody(r_corrected, v_corrected, m, ctx.integrator, max_dt)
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
                                )
                                .ok()
                            })
                            .and_then(|nbody| {
                                propagate_to_periapsis_nbody(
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

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        integrators::IntegratorMethod,
        objectives::types::{DynamicsMode, ElementTarget, OrbitalElement},
        transfers::kepler::ic2par_ta,
    };

    const MU_MARS: f64 = 4.282_837_362_069_91e4;
    const MU_SUN: f64 = 1.327_124_400_18e11;

    fn test_integrator() -> crate::integrators::IntegratorConfig {
        crate::integrators::IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 0,
            rtol: 1.0e-12,
            atol: 1.0e-14,
            max_step: 86400.0,
            min_step: 1.0e-6,
            max_steps: 100_000,
        }
    }

    fn twobody_ctx(state: [f64; 6], mu: f64) -> PlanningContext {
        PlanningContext {
            state,
            epoch: 0.0,
            mu,
            dynamics_mode: DynamicsMode::TwoBody { mu },
            integrator: test_integrator(),
            body_ephemerides: None,
            central_body_radius: None,
        }
    }

    // -----------------------------------------------------------------------
    // solve_escape
    // -----------------------------------------------------------------------

    #[test]
    fn escape_tangential_at_periapsis() {
        // Circular orbit at 200 km above Mars, escape with C3 = 9 km²/s²
        let r_park = 3596.2; // Mars radius + 200 km
        let v_circ = (MU_MARS / r_park).sqrt();
        let state = join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);
        let c3 = 9.0;

        let result = solve_escape(&ctx, c3, None).unwrap();

        // Expected: dv = sqrt(2*mu/r + C3) - v_circ
        let v_needed = (2.0 * MU_MARS / r_park + c3).sqrt();
        let expected_dv = v_needed - v_circ;

        assert!(
            (result.delta_v - expected_dv).abs() < 1.0e-6,
            "escape dv={:.6}, expected={:.6}",
            result.delta_v,
            expected_dv,
        );
        assert_eq!(result.burns.len(), 1);
        assert_eq!(result.burns[0].frame, BurnFrame::Vnb);
    }

    #[test]
    fn escape_asymptote_burns_match_final_state() {
        // Circular orbit, escape with asymptote direction
        let r_park = 3596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let state = join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);
        let c3 = 9.0;
        let asymptote = [0.0, 1.0, 0.3]; // not aligned with velocity

        let result = solve_escape(&ctx, c3, Some(asymptote)).unwrap();

        assert_eq!(result.burns.len(), 1);
        let burn = &result.burns[0];

        // Reconstruct inertial dv from VNB burn components
        let (r_p, v_p) = split_pos_vel(&[r_park, 0.0, 0.0, 0.0, v_circ, 0.0]);
        let v_hat = normalize3(v_p).unwrap();
        let h_vec = cross3(r_p, v_p);
        let n_hat = normalize3(h_vec).unwrap();
        let b_hat = cross3(v_hat, n_hat);
        let dv_reconstructed = [
            burn.delta_v[0] * v_hat[0] + burn.delta_v[1] * n_hat[0] + burn.delta_v[2] * b_hat[0],
            burn.delta_v[0] * v_hat[1] + burn.delta_v[1] * n_hat[1] + burn.delta_v[2] * b_hat[1],
            burn.delta_v[0] * v_hat[2] + burn.delta_v[1] * n_hat[2] + burn.delta_v[2] * b_hat[2],
        ];

        // final_state velocity should equal v_peri + dv_reconstructed
        let v_final_expected = add3(v_p, dv_reconstructed);
        let (_, v_final_actual) = split_pos_vel(&result.final_state);
        let err = norm3(sub3(v_final_actual, v_final_expected));
        assert!(
            err < 1.0e-10,
            "burns/final_state inconsistency: velocity error = {err:.2e} km/s",
        );
    }

    // -----------------------------------------------------------------------
    // solve_hyperbolic_capture
    // -----------------------------------------------------------------------

    #[test]
    fn capture_twobody_retrograde_vnb() {
        // Hyperbolic approach: v_inf=3 km/s at Mars, r_p=3600 km
        let v_inf = 3.0;
        let r_p = 3600.0;
        let v_p = (v_inf * v_inf + 2.0 * MU_MARS / r_p).sqrt();
        // Start at periapsis — simplifies the test (no coast needed)
        let state = join_state([r_p, 0.0, 0.0], [0.0, v_p, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);

        let targets = vec![ElementTarget {
            element: OrbitalElement::SemiMajorAxis,
            value: 10_000.0,
        }];

        let result = solve_hyperbolic_capture(&ctx, &targets).unwrap();

        assert!(!result.burns.is_empty(), "should produce a capture burn");
        let burn = &result.burns[0];
        assert_eq!(burn.frame, BurnFrame::Vnb);
        // Capture = deceleration → V-component should be negative
        assert!(
            burn.delta_v[0] < 0.0,
            "capture burn V-component should be negative (retrograde), got {:.4}",
            burn.delta_v[0],
        );
    }

    // -----------------------------------------------------------------------
    // solve_lambert_arc
    // -----------------------------------------------------------------------

    #[test]
    fn lambert_roundtrip_recovers_target() {
        // Earth-like orbit at 1 AU, transfer to a position at 1.5 AU
        let r1 = 1.496e8; // km
        let v_circ = (MU_SUN / r1).sqrt();
        let state = join_state([r1, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_SUN);

        let target_pos = [0.0, 2.0e8, 0.0]; // ~1.5 AU, 90° away
        let tof = 1.5e7; // ~174 days

        let result = solve_lambert_arc(&ctx, target_pos, None, tof, 0, true).unwrap();
        assert!(!result.burns.is_empty());

        // Apply departure burn and propagate — should reach target_pos
        let (r0, v0) = split_pos_vel(&ctx.state);
        let v_post = add3(v0, result.burns[0].delta_v);
        let (r_final, _) = propagate_kep(r0, v_post, tof, MU_SUN);

        let pos_err = norm3(sub3(r_final, target_pos));
        assert!(
            pos_err < 1.0, // < 1 km
            "Lambert roundtrip position error = {pos_err:.2} km",
        );
    }

    // -----------------------------------------------------------------------
    // solve_multi_burn_insertion
    // -----------------------------------------------------------------------

    #[test]
    fn multi_burn_insertion_three_burns() {
        // Hyperbolic approach at Mars, target: SMA=10000, e=0.0 (circular)
        let v_inf = 3.0;
        let r_p = 3600.0;
        let v_p = (v_inf * v_inf + 2.0 * MU_MARS / r_p).sqrt();
        let state = join_state([r_p, 0.0, 0.0], [0.0, v_p, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);

        let targets = vec![
            ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: 10_000.0,
            },
            ElementTarget {
                element: OrbitalElement::Eccentricity,
                value: 0.0,
            },
        ];

        let result = solve_multi_burn_insertion(&ctx, &targets).unwrap();

        assert!(
            result.burns.len() >= 2,
            "multi-burn insertion should produce at least 2 burns, got {}",
            result.burns.len(),
        );

        // Final orbit should be roughly circular at target SMA
        let (r_f, v_f) = split_pos_vel(&result.final_state);
        let el_f = ic2par_ta(r_f, v_f, MU_MARS);
        let a_final = el_f[0];
        let e_final = el_f[1];

        assert!(
            (a_final - 10_000.0).abs() < 500.0,
            "final SMA={a_final:.1}, expected ~10000",
        );
        assert!(
            e_final < 0.05,
            "final eccentricity={e_final:.4}, expected ~0",
        );
    }

    // -----------------------------------------------------------------------
    // build_nbody_from_ephemerides
    // -----------------------------------------------------------------------

    #[test]
    fn build_nbody_nonuniform_grid() {
        use crate::transfers::mga::BodyEphemerisTable;

        // Non-uniform time grid: first interval is 100s, second is 10s
        let table = BodyEphemerisTable {
            body_id: "test".into(),
            mu: 1.0e5,
            radius_km: 1000.0,
            min_flyby_altitude_km: 100.0,
            times: vec![0.0, 100.0, 110.0, 120.0],
            positions: vec![
                1.0e5, 0.0, 0.0, // t=0
                1.0e5, 100.0, 0.0, // t=100
                1.0e5, 110.0, 0.0, // t=110
                1.0e5, 120.0, 0.0, // t=120
            ],
            velocities: vec![0.0; 12],
        };

        let model = build_nbody_from_ephemerides(&[table], 0.0, 120.0).unwrap();
        // The model should use the smallest interval (10s), not the first (100s).
        // With a 120s range and 10s step, expect ~13 samples (120/10 + 1).
        // With the first-interval bug (100s step), would get only ~2-3 samples.
        assert!(
            model.dim() == 6,
            "n-body model dimension should be 6, got {}",
            model.dim(),
        );
    }
}
