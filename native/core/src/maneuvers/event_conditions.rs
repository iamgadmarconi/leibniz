/// Event condition functions for event-triggered burns.
///
/// Each `EventCondition` maps to a scalar function g(t, y) whose zero-crossings
/// define the orbital event. The integrator's existing Brent refinement detects
/// these crossings.
use std::sync::Arc;

use super::types::{EventBodyRef, EventCondition};
use crate::{
    dynamics::perturbations::ephemeris::EphemerisProvider,
    errors::{LeibnizError, LeibnizResult},
    numerics::math::{cross3, dot3, norm3},
};

/// A built event function: the closure g(t, y) -> f64 and the integrator direction.
pub struct BuiltEventFn {
    /// Scalar event function. Zero-crossings are the event.
    pub func: Box<dyn FnMut(f64, &[f64]) -> LeibnizResult<f64>>,
    /// Integrator direction: +1 = ascending, -1 = descending, 0 = either.
    pub direction: i32,
}

/// Gravitational parameter context needed for some event conditions.
#[derive(Debug, Clone)]
pub struct EventContext {
    /// Gravitational parameter (km^3/s^2) of the central body.
    pub mu: f64,
    /// Static frame origin state [x,y,z,vx,vy,vz] of the central body.
    /// Used for body-centered integrations (two-body, CR3BP). Zero by default.
    pub fallback_origin_state: [f64; 6],
    /// For n-body mode: index of the central body in `body_positions`.
    /// When set, event functions compute a dynamic frame origin at each time step.
    pub central_body_index: Option<usize>,
    /// For Tier 3 multi-body events: provides body positions at a given time.
    pub body_positions: Option<BodyPositionProvider>,
    /// For eclipse events: body radii indexed by body_index.
    pub body_radii: Option<Vec<f64>>,
    /// SOI radii (km) for each body, indexed by body_index.
    /// Used by `dominant_body_at` to determine which body's SOI the spacecraft is in.
    pub soi_radii: Option<Vec<f64>>,
    /// Body names aligned with the sampled ephemeris tables.
    pub body_names: Option<Vec<String>>,
}

impl EventContext {
    /// Build an EventContext for n-body propagation with body-position data.
    pub fn for_nbody(
        body_mus: &[f64],
        sample_times: Vec<f64>,
        positions_flat: Vec<f64>,
        n_bodies: usize,
        central_body_index: Option<usize>,
        soi_radii: Option<Vec<f64>>,
        body_radii: Option<Vec<f64>>,
        body_names: Option<Vec<String>>,
    ) -> Self {
        let cb_idx = central_body_index.unwrap_or(0);
        let mu = body_mus.get(cb_idx).copied().unwrap_or(398_600.4418);
        Self {
            mu,
            fallback_origin_state: [0.0; 6],
            central_body_index: Some(cb_idx),
            body_positions: Some(BodyPositionProvider::from_samples(
                sample_times,
                positions_flat,
                n_bodies,
            )),
            body_radii,
            soi_radii,
            body_names,
        }
    }
}

impl Default for EventContext {
    fn default() -> Self {
        Self {
            mu: 398_600.4418,
            fallback_origin_state: [0.0; 6],
            central_body_index: None,
            body_positions: None,
            body_radii: None,
            soi_radii: None,
            body_names: None,
        }
    }
}

/// Provider of body positions for Tier 3 events.
/// Returns [x, y, z] in integration frame for a given (body_index, time).
#[derive(Clone)]
pub struct BodyPositionProvider {
    /// Sample times for interpolation.
    pub sample_times: Vec<f64>,
    /// Flattened positions: [n_bodies * n_samples * 3].
    pub positions_flat: Vec<f64>,
    /// Number of bodies.
    pub n_bodies: usize,
    providers: Option<Vec<Arc<EphemerisProvider>>>,
}

impl std::fmt::Debug for BodyPositionProvider {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BodyPositionProvider")
            .field("n_bodies", &self.n_bodies)
            .field("n_samples", &self.sample_times.len())
            .finish()
    }
}

impl BodyPositionProvider {
    pub fn from_samples(sample_times: Vec<f64>, positions_flat: Vec<f64>, n_bodies: usize) -> Self {
        Self {
            sample_times,
            positions_flat,
            n_bodies,
            providers: None,
        }
    }

    pub fn from_providers(providers: Vec<Arc<EphemerisProvider>>) -> Self {
        Self {
            sample_times: Vec::new(),
            positions_flat: Vec::new(),
            n_bodies: providers.len(),
            providers: Some(providers),
        }
    }

    /// Interpolate body position at time t.
    pub fn position_at(&self, body_index: usize, t: f64) -> [f64; 3] {
        if let Some(providers) = &self.providers {
            return providers
                .get(body_index)
                .map(|provider| provider.position_at(t))
                .unwrap_or([0.0; 3]);
        }

        let n_samples = self.sample_times.len();
        if n_samples == 0 {
            return [0.0; 3];
        }

        // Find interpolation bracket
        let ts = &self.sample_times;
        if t <= ts[0] {
            let base = body_index * n_samples * 3;
            return [
                self.positions_flat[base],
                self.positions_flat[base + 1],
                self.positions_flat[base + 2],
            ];
        }
        if t >= ts[n_samples - 1] {
            let base = body_index * n_samples * 3 + (n_samples - 1) * 3;
            return [
                self.positions_flat[base],
                self.positions_flat[base + 1],
                self.positions_flat[base + 2],
            ];
        }

        // Binary search for bracket
        let idx = match ts.binary_search_by(|v| v.total_cmp(&t)) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        let i0 = idx.min(n_samples - 2);
        let i1 = i0 + 1;
        let dt = ts[i1] - ts[i0];
        let frac = if dt.abs() > 1e-30 {
            (t - ts[i0]) / dt
        } else {
            0.0
        };

        let base0 = body_index * n_samples * 3 + i0 * 3;
        let base1 = body_index * n_samples * 3 + i1 * 3;
        [
            self.positions_flat[base0]
                + frac * (self.positions_flat[base1] - self.positions_flat[base0]),
            self.positions_flat[base0 + 1]
                + frac * (self.positions_flat[base1 + 1] - self.positions_flat[base0 + 1]),
            self.positions_flat[base0 + 2]
                + frac * (self.positions_flat[base1 + 2] - self.positions_flat[base0 + 2]),
        ]
    }

    /// Interpolate body velocity at time t via central differences.
    pub fn velocity_at(&self, body_index: usize, t: f64) -> [f64; 3] {
        let dt = 1.0; // 1-second central difference
        let p_plus = self.position_at(body_index, t + dt);
        let p_minus = self.position_at(body_index, t - dt);
        [
            (p_plus[0] - p_minus[0]) / (2.0 * dt),
            (p_plus[1] - p_minus[1]) / (2.0 * dt),
            (p_plus[2] - p_minus[2]) / (2.0 * dt),
        ]
    }
}

/// Find the dominant body (innermost SOI) at a spacecraft position and time.
///
/// Checks which body's SOI the spacecraft is inside, preferring the smallest
/// (most nested) SOI. Falls back to `fallback_idx`.
fn find_dominant_body(
    sc_pos: [f64; 3],
    t: f64,
    provider: &BodyPositionProvider,
    soi_radii: &[f64],
    fallback_idx: usize,
) -> usize {
    let mut best_idx = fallback_idx;
    let mut best_soi = f64::MAX;

    for (bi, &soi_r) in soi_radii.iter().enumerate() {
        if soi_r <= 0.0 || bi >= provider.n_bodies {
            continue;
        }
        let body_pos = provider.position_at(bi, t);
        let dx = sc_pos[0] - body_pos[0];
        let dy = sc_pos[1] - body_pos[1];
        let dz = sc_pos[2] - body_pos[2];
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if dist < soi_r && soi_r < best_soi {
            best_soi = soi_r;
            best_idx = bi;
        }
    }

    best_idx
}

/// Interpolate a body's full state [x,y,z,vx,vy,vz] at time t.
fn body_state_at(provider: &BodyPositionProvider, body_index: usize, t: f64) -> [f64; 6] {
    let pos = provider.position_at(body_index, t);
    let vel = provider.velocity_at(body_index, t);
    [pos[0], pos[1], pos[2], vel[0], vel[1], vel[2]]
}

/// Compute the frame origin at time t, using dominant-body SOI detection
/// when available, otherwise falling back to the central body or static origin.
///
/// This is the single entry point for all frame-origin lookups in n-body mode.
/// Used by event functions (Tier 1/2) and burn application (LVLH/VNB).
pub(crate) fn resolve_frame_origin(ctx: &EventContext, sc_state: &[f64], t: f64) -> [f64; 6] {
    let provider = match &ctx.body_positions {
        Some(bp) => bp,
        None => return ctx.fallback_origin_state,
    };

    // With SOI radii: find the dominant body
    if let Some(ref radii) = ctx.soi_radii {
        let fallback = ctx.central_body_index.unwrap_or(0);
        let dom = find_dominant_body(
            [sc_state[0], sc_state[1], sc_state[2]],
            t,
            provider,
            radii,
            fallback,
        );
        return body_state_at(provider, dom, t);
    }

    // Without SOI radii: use the central body
    if let Some(ci) = ctx.central_body_index {
        return body_state_at(provider, ci, t);
    }

    ctx.fallback_origin_state
}

/// Compute the frame origin for a specific body at a given time.
pub(crate) fn origin_for_body(ctx: &EventContext, body_index: usize, t: f64) -> [f64; 6] {
    match &ctx.body_positions {
        Some(bp) => body_state_at(bp, body_index, t),
        None => ctx.fallback_origin_state,
    }
}

pub(crate) fn origin_for_central_body(ctx: &EventContext, t: f64) -> [f64; 6] {
    match ctx.central_body_index {
        Some(body_index) => origin_for_body(ctx, body_index, t),
        None => ctx.fallback_origin_state,
    }
}

pub(crate) fn origin_for_named_body(
    ctx: &EventContext,
    body_name: &str,
    t: f64,
) -> LeibnizResult<[f64; 6]> {
    let body_index = resolve_body_ref(ctx, &EventBodyRef::Name(body_name.to_owned()))?;
    Ok(origin_for_body(ctx, body_index, t))
}

fn resolve_body_ref(ctx: &EventContext, body_ref: &EventBodyRef) -> LeibnizResult<usize> {
    match body_ref {
        EventBodyRef::Index(index) => Ok(*index),
        EventBodyRef::Name(body_name) => {
            let names = ctx.body_names.as_ref().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "body '{body_name}' requires body names in EventContext"
                ))
            })?;
            let target = body_name.to_ascii_lowercase();
            names
                .iter()
                .position(|name| name.to_ascii_lowercase() == target)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "body '{body_name}' not found in EventContext"
                    ))
                })
        }
    }
}

fn resolve_soi_radius(ctx: &EventContext, body_index: usize) -> LeibnizResult<f64> {
    let soi_radii = ctx.soi_radii.as_ref().ok_or_else(|| {
        LeibnizError::event_config("SOI events require prepared SOI radii in EventContext")
    })?;
    let soi_radius = *soi_radii.get(body_index).ok_or_else(|| {
        LeibnizError::event_config(format!(
            "SOI radius missing for prepared body index {body_index}"
        ))
    })?;
    if soi_radius <= 0.0 {
        let body_name = ctx
            .body_names
            .as_ref()
            .and_then(|names| names.get(body_index))
            .map(String::as_str)
            .unwrap_or("unknown");
        return Err(LeibnizError::event_config(format!(
            "SOI radius for prepared body '{body_name}' is unavailable"
        )));
    }
    Ok(soi_radius)
}

/// Compute the relative position and velocity of the spacecraft w.r.t. the frame origin.
#[inline]
fn relative_state(y: &[f64], origin: &[f64; 6]) -> ([f64; 3], [f64; 3]) {
    let r = [y[0] - origin[0], y[1] - origin[1], y[2] - origin[2]];
    let v = [y[3] - origin[3], y[4] - origin[4], y[5] - origin[5]];
    (r, v)
}

/// Radial velocity: r_dot = (r · v) / |r|.
/// Positive when moving away from the central body.
#[inline]
fn radial_velocity(r: [f64; 3], v: [f64; 3]) -> f64 {
    let r_mag = norm3(r);
    if r_mag < 1e-30 {
        return 0.0;
    }
    dot3(r, v) / r_mag
}

/// Build a `BuiltEventFn` for the given condition and context.
pub fn build_event_fn(
    condition: &EventCondition,
    ctx: &EventContext,
) -> LeibnizResult<BuiltEventFn> {
    match condition {
        EventCondition::Periapsis
        | EventCondition::Apoapsis
        | EventCondition::AscendingNode
        | EventCondition::DescendingNode => Ok(build_tier1_event(condition, ctx)),

        EventCondition::TrueAnomaly { .. } | EventCondition::Radius { .. } => {
            Ok(build_tier2_event(condition, ctx))
        }

        EventCondition::ClosestApproach { .. }
        | EventCondition::SoiEntry { .. }
        | EventCondition::SoiExit { .. }
        | EventCondition::EclipseEntry { .. }
        | EventCondition::EclipseExit { .. } => build_tier3_event(condition, ctx),
    }
}

/// Tier 1 events: orbital geometry events that use the dominant body for frame
/// origin at each evaluation (Periapsis, Apoapsis, AscendingNode, DescendingNode).
fn build_tier1_event(condition: &EventCondition, ctx: &EventContext) -> BuiltEventFn {
    let c = ctx.clone();

    match condition {
        EventCondition::Periapsis => BuiltEventFn {
            func: Box::new(move |t, y| {
                let o = resolve_frame_origin(&c, y, t);
                let (r, v) = relative_state(y, &o);
                Ok(radial_velocity(r, v))
            }),
            direction: 1,
        },

        EventCondition::Apoapsis => BuiltEventFn {
            func: Box::new(move |t, y| {
                let o = resolve_frame_origin(&c, y, t);
                let (r, v) = relative_state(y, &o);
                Ok(radial_velocity(r, v))
            }),
            direction: -1,
        },

        EventCondition::AscendingNode => BuiltEventFn {
            func: Box::new(move |t, y| {
                let o = resolve_frame_origin(&c, y, t);
                Ok(y[2] - o[2])
            }),
            direction: 1,
        },

        EventCondition::DescendingNode => BuiltEventFn {
            func: Box::new(move |t, y| {
                let o = resolve_frame_origin(&c, y, t);
                Ok(y[2] - o[2])
            }),
            direction: -1,
        },

        _ => unreachable!("build_tier1_event called with non-Tier-1 condition"),
    }
}

/// Tier 2 events: parameterized orbital geometry events (TrueAnomaly, Radius).
fn build_tier2_event(condition: &EventCondition, ctx: &EventContext) -> BuiltEventFn {
    match condition {
        EventCondition::TrueAnomaly { angle_deg } => {
            let mu = ctx.mu;
            let target_rad = angle_deg.to_radians();
            let c = ctx.clone();
            BuiltEventFn {
                func: Box::new(move |t, y| {
                    let o = resolve_frame_origin(&c, y, t);
                    let (r, v) = relative_state(y, &o);
                    let nu = true_anomaly_from_rv(r, v, mu);
                    let diff = nu - target_rad;
                    Ok(diff.sin().atan2(diff.cos()))
                }),
                direction: 1,
            }
        }

        EventCondition::Radius {
            radius_km,
            direction,
        } => {
            let target = *radius_km;
            let dir = direction.to_direction_int();
            let c = ctx.clone();
            BuiltEventFn {
                func: Box::new(move |t, y| {
                    let o = resolve_frame_origin(&c, y, t);
                    let (r, _) = relative_state(y, &o);
                    Ok(norm3(r) - target)
                }),
                direction: dir,
            }
        }

        _ => unreachable!("build_tier2_event called with non-Tier-2 condition"),
    }
}

/// Tier 3 events: multi-body events requiring body position providers
/// (ClosestApproach, SoiEntry, SoiExit, EclipseEntry, EclipseExit).
fn build_tier3_event(
    condition: &EventCondition,
    ctx: &EventContext,
) -> LeibnizResult<BuiltEventFn> {
    use crate::errors::LeibnizError;
    match condition {
        EventCondition::ClosestApproach { body } => {
            // g(t, y) = d/dt(|r_sc - r_body|)
            // Zero-crossing from negative to positive = closest approach.
            let bp = ctx
                .body_positions
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config(
                        "ClosestApproach requires body_positions in EventContext",
                    )
                })?
                .clone();
            let bi = resolve_body_ref(ctx, body)?;
            Ok(BuiltEventFn {
                func: Box::new(move |t, y| {
                    let bp_pos = bp.position_at(bi, t);
                    let bp_vel = bp.velocity_at(bi, t);
                    let dr = [y[0] - bp_pos[0], y[1] - bp_pos[1], y[2] - bp_pos[2]];
                    let dv = [y[3] - bp_vel[0], y[4] - bp_vel[1], y[5] - bp_vel[2]];
                    let dist = norm3(dr);
                    if dist < 1e-30 {
                        return Ok(0.0);
                    }
                    // d/dt(|dr|) = (dr · dv) / |dr|
                    Ok(dot3(dr, dv) / dist)
                }),
                direction: 1,
            })
        }

        EventCondition::SoiEntry { body } => {
            let bp = ctx
                .body_positions
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config("SoiEntry requires body_positions in EventContext")
                })?
                .clone();
            let bi = resolve_body_ref(ctx, body)?;
            let soi_r = resolve_soi_radius(ctx, bi)?;
            Ok(BuiltEventFn {
                func: Box::new(move |t, y| {
                    let bp_pos = bp.position_at(bi, t);
                    let dr = [y[0] - bp_pos[0], y[1] - bp_pos[1], y[2] - bp_pos[2]];
                    Ok(norm3(dr) - soi_r)
                }),
                direction: -1, // positive → negative = entering SOI
            })
        }

        EventCondition::SoiExit { body } => {
            let bp = ctx
                .body_positions
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config("SoiExit requires body_positions in EventContext")
                })?
                .clone();
            let bi = resolve_body_ref(ctx, body)?;
            let soi_r = resolve_soi_radius(ctx, bi)?;
            Ok(BuiltEventFn {
                func: Box::new(move |t, y| {
                    let bp_pos = bp.position_at(bi, t);
                    let dr = [y[0] - bp_pos[0], y[1] - bp_pos[1], y[2] - bp_pos[2]];
                    Ok(norm3(dr) - soi_r)
                }),
                direction: 1, // negative → positive = exiting SOI
            })
        }

        EventCondition::EclipseEntry {
            occulting_body,
            sun,
        } => {
            let bp = ctx
                .body_positions
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config(
                        "EclipseEntry requires body_positions in EventContext",
                    )
                })?
                .clone();
            let radii = ctx
                .body_radii
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config("EclipseEntry requires body_radii in EventContext")
                })?
                .clone();
            let occ_i = resolve_body_ref(ctx, occulting_body)?;
            let sun_i = resolve_body_ref(ctx, sun)?;
            Ok(BuiltEventFn {
                func: Box::new(move |t, y| {
                    let shadow = conical_shadow_factor(y, &bp, &radii, occ_i, sun_i, t);
                    Ok(shadow - 0.5)
                }),
                direction: -1, // drops below 0.5
            })
        }

        EventCondition::EclipseExit {
            occulting_body,
            sun,
        } => {
            let bp = ctx
                .body_positions
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config(
                        "EclipseExit requires body_positions in EventContext",
                    )
                })?
                .clone();
            let radii = ctx
                .body_radii
                .as_ref()
                .ok_or_else(|| {
                    LeibnizError::event_config("EclipseExit requires body_radii in EventContext")
                })?
                .clone();
            let occ_i = resolve_body_ref(ctx, occulting_body)?;
            let sun_i = resolve_body_ref(ctx, sun)?;
            Ok(BuiltEventFn {
                func: Box::new(move |t, y| {
                    let shadow = conical_shadow_factor(y, &bp, &radii, occ_i, sun_i, t);
                    Ok(shadow - 0.5)
                }),
                direction: 1, // rises above 0.5
            })
        }

        _ => unreachable!("build_tier3_event called with non-Tier-3 condition"),
    }
}

// ---------------------------------------------------------------------------
// Helper: true anomaly from position and velocity
// ---------------------------------------------------------------------------

/// Compute true anomaly (radians, 0..2π) from position and velocity vectors.
pub(crate) fn true_anomaly_from_rv(r: [f64; 3], v: [f64; 3], mu: f64) -> f64 {
    let r_mag = norm3(r);
    if r_mag < 1e-30 || mu < 1e-30 {
        return 0.0;
    }

    // Eccentricity vector: e = (v × h) / mu - r_hat
    let h = cross3(r, v);
    let v_cross_h = cross3(v, h);
    let e = [
        v_cross_h[0] / mu - r[0] / r_mag,
        v_cross_h[1] / mu - r[1] / r_mag,
        v_cross_h[2] / mu - r[2] / r_mag,
    ];
    let e_mag = norm3(e);

    if e_mag < 1e-12 {
        // Near-circular orbit: use argument of latitude
        let n = [-h[1], h[0], 0.0]; // node vector (simplified)
        let n_mag = norm3(n);
        if n_mag < 1e-12 {
            // Equatorial: use angle from x-axis
            return r[1].atan2(r[0]).rem_euclid(std::f64::consts::TAU);
        }
        let cos_u = dot3(n, r) / (n_mag * r_mag);
        let sin_u = dot3(cross3(n, r), h) / (n_mag * r_mag * norm3(h));
        return sin_u.atan2(cos_u).rem_euclid(std::f64::consts::TAU);
    }

    let cos_nu = dot3(e, r) / (e_mag * r_mag);
    let sin_nu = dot3(cross3(e, r), h) / (e_mag * r_mag * norm3(h));
    sin_nu.atan2(cos_nu).rem_euclid(std::f64::consts::TAU)
}

// ---------------------------------------------------------------------------
// Helper: conical shadow factor for eclipse detection
// ---------------------------------------------------------------------------

/// Simplified conical shadow factor. Returns 1.0 (full sunlight) to 0.0 (full shadow).
fn conical_shadow_factor(
    y: &[f64],
    bp: &BodyPositionProvider,
    radii: &[f64],
    occulting_body_index: usize,
    sun_index: usize,
    t: f64,
) -> f64 {
    let sc = [y[0], y[1], y[2]];
    let sun_pos = bp.position_at(sun_index, t);
    let occ_pos = bp.position_at(occulting_body_index, t);

    // Sun radius (km) — approximate
    let r_sun = if sun_index < radii.len() {
        radii[sun_index]
    } else {
        695_700.0
    };
    let r_occ = if occulting_body_index < radii.len() {
        radii[occulting_body_index]
    } else {
        6371.0
    };

    // Vector from occulting body to spacecraft
    let d_sc = [sc[0] - occ_pos[0], sc[1] - occ_pos[1], sc[2] - occ_pos[2]];
    // Vector from occulting body to sun
    let d_sun = [
        sun_pos[0] - occ_pos[0],
        sun_pos[1] - occ_pos[1],
        sun_pos[2] - occ_pos[2],
    ];

    let dist_sc = norm3(d_sc);
    let dist_sun = norm3(d_sun);
    if dist_sc < 1e-10 || dist_sun < 1e-10 {
        return 1.0;
    }

    // Apparent angular radii
    let alpha_sun = (r_sun / dist_sun).clamp(-1.0, 1.0).asin();
    let alpha_occ = (r_occ / dist_sc).clamp(-1.0, 1.0).asin();

    // Angular separation between sun and occulting body as seen from spacecraft
    let _cos_sep = dot3(
        [d_sun[0] - d_sc[0], d_sun[1] - d_sc[1], d_sun[2] - d_sc[2]],
        [-d_sc[0], -d_sc[1], -d_sc[2]],
    );
    // Actually: angle between (sun - sc) and (occ - sc)
    let sun_from_sc = [sun_pos[0] - sc[0], sun_pos[1] - sc[1], sun_pos[2] - sc[2]];
    let occ_from_sc = [occ_pos[0] - sc[0], occ_pos[1] - sc[1], occ_pos[2] - sc[2]];
    let sun_dist = norm3(sun_from_sc);
    let occ_dist = norm3(occ_from_sc);
    if sun_dist < 1e-10 || occ_dist < 1e-10 {
        return 1.0;
    }
    let cos_theta = dot3(sun_from_sc, occ_from_sc) / (sun_dist * occ_dist);
    let theta = cos_theta.clamp(-1.0, 1.0).acos();

    // Check if spacecraft is on the sunlit side of the occulting body
    let dot_check = dot3(sun_from_sc, occ_from_sc);
    if dot_check < 0.0 {
        // Sun and occulting body on opposite sides — no eclipse
        return 1.0;
    }

    if theta >= alpha_sun + alpha_occ {
        // No overlap
        1.0
    } else if alpha_occ >= alpha_sun + theta {
        // Total eclipse (annular or total)
        0.0
    } else {
        // Partial eclipse: linear interpolation
        let overlap = alpha_sun + alpha_occ - theta;
        let total_span = 2.0 * alpha_sun;
        if total_span < 1e-30 {
            return 1.0;
        }
        (1.0 - overlap / total_span).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::maneuvers::CrossingDirection;

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn periapsis_event_sign() {
        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };
        let mut built = build_event_fn(&EventCondition::Periapsis, &ctx).unwrap();

        // At periapsis of a circular orbit: r_dot should be ~0
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let y = [r, 0.0, 0.0, 0.0, v, 0.0];
        let g = (built.func)(0.0, &y).unwrap();
        // For a circular orbit, r_dot ≈ 0 everywhere
        assert!(g.abs() < 1e-10);
    }

    #[test]
    fn ascending_node_positive_z() {
        let ctx = EventContext::default();
        let built = build_event_fn(&EventCondition::AscendingNode, &ctx).unwrap();
        assert_eq!(built.direction, 1);
    }

    #[test]
    fn radius_crossing_event() {
        let ctx = EventContext::default();
        let built = build_event_fn(
            &EventCondition::Radius {
                radius_km: 8000.0,
                direction: CrossingDirection::Ascending,
            },
            &ctx,
        )
        .unwrap();
        assert_eq!(built.direction, 1);

        let mut f = built.func;
        // Below target
        let y_below = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let g = f(0.0, &y_below).unwrap();
        assert!(g < 0.0);

        // Above target
        let y_above = [9000.0, 0.0, 0.0, 0.0, 7.0, 0.0];
        let g = f(0.0, &y_above).unwrap();
        assert!(g > 0.0);
    }

    #[test]
    fn true_anomaly_at_periapsis() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.1;
        let r_vec = [r, 0.0, 0.0];
        let v_vec = [0.0, v, 0.0];
        let nu = true_anomaly_from_rv(r_vec, v_vec, MU_EARTH);
        // At periapsis (e-vector points along +x), true anomaly should be 0
        assert!(nu.abs() < 0.01 || (nu - std::f64::consts::TAU).abs() < 0.01);
    }
}
