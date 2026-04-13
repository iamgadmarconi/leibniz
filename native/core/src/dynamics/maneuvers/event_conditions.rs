use std::sync::Arc;

use super::types::{EventBodyRef, EventCondition, FrameOriginRef, FrameReference};
use crate::{
    dynamics::dynamics::{perturbations::ephemeris::EphemerisProvider, providers::ResolvedEnvironment},
    runtime::errors::{LeibnizError, LeibnizResult},
    math::numerics::math::{cross3, dot3, norm3},
};

pub(crate) struct BuiltEventFn {
    pub(crate) func: Box<dyn FnMut(f64, &[f64]) -> LeibnizResult<f64>>,
    pub(crate) direction: i32,
}

#[derive(Clone)]
pub(crate) enum PreparedBodyStateSource {
    Provider(Arc<EphemerisProvider>),
}

impl std::fmt::Debug for PreparedBodyStateSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Provider(_) => f.write_str("PreparedBodyStateSource::Provider(..)"),
        }
    }
}

impl PreparedBodyStateSource {
    pub(crate) fn position_at(&self, t: f64) -> [f64; 3] {
        match self {
            Self::Provider(provider) => provider.position_at(t),
        }
    }

    pub(crate) fn velocity_at(&self, t: f64) -> [f64; 3] {
        match self {
            Self::Provider(provider) => {
                let dt = 1.0;
                let p_plus = provider.position_at(t + dt);
                let p_minus = provider.position_at(t - dt);
                [
                    (p_plus[0] - p_minus[0]) / (2.0 * dt),
                    (p_plus[1] - p_minus[1]) / (2.0 * dt),
                    (p_plus[2] - p_minus[2]) / (2.0 * dt),
                ]
            }
        }
    }

    pub(crate) fn state_at(&self, t: f64) -> [f64; 6] {
        let pos = self.position_at(t);
        let vel = self.velocity_at(t);
        [pos[0], pos[1], pos[2], vel[0], vel[1], vel[2]]
    }
}

#[derive(Debug, Clone)]
struct PreparedDominantBody {
    state: PreparedBodyStateSource,
    soi_radius_km: Option<f64>,
}

#[derive(Debug, Clone)]
pub(crate) struct PreparedDominantBodyResolver {
    fallback_origin_state: [f64; 6],
    central_body_index: Option<usize>,
    bodies: Arc<[PreparedDominantBody]>,
}

impl PreparedDominantBodyResolver {
    fn state_at(&self, sc_state: &[f64], t: f64) -> [f64; 6] {
        let Some(provider) = self.bodies.get(0) else {
            return self.fallback_origin_state;
        };

        if self.bodies.iter().any(|body| {
            body.soi_radius_km
                .is_some_and(|radius| radius.is_finite() && radius > 0.0)
        }) {
            let dominant = find_dominant_body(
                [sc_state[0], sc_state[1], sc_state[2]],
                t,
                &self.bodies,
                self.central_body_index.unwrap_or(0),
            );
            return self
                .bodies
                .get(dominant)
                .map(|body| body.state.state_at(t))
                .unwrap_or(self.fallback_origin_state);
        }

        if let Some(index) = self.central_body_index {
            return self
                .bodies
                .get(index)
                .map(|body| body.state.state_at(t))
                .unwrap_or(self.fallback_origin_state);
        }

        provider.state.state_at(t)
    }
}

#[derive(Debug, Clone)]
pub(crate) enum PreparedFrameResolver {
    Fixed([f64; 6]),
    Body(PreparedBodyStateSource),
    Dominant(PreparedDominantBodyResolver),
}

impl PreparedFrameResolver {
    pub(crate) fn state_at(&self, sc_state: &[f64], t: f64) -> [f64; 6] {
        match self {
            Self::Fixed(origin) => *origin,
            Self::Body(body) => body.state_at(t),
            Self::Dominant(resolver) => resolver.state_at(sc_state, t),
        }
    }
}

#[derive(Clone)]
pub(crate) enum PreparedEventCondition {
    Periapsis {
        frame: PreparedFrameResolver,
    },
    Apoapsis {
        frame: PreparedFrameResolver,
    },
    AscendingNode {
        frame: PreparedFrameResolver,
    },
    DescendingNode {
        frame: PreparedFrameResolver,
    },
    TrueAnomaly {
        frame: PreparedFrameResolver,
        mu: f64,
        target_rad: f64,
    },
    Radius {
        frame: PreparedFrameResolver,
        radius_km: f64,
        direction: i32,
    },
    ClosestApproach {
        body: PreparedBodyStateSource,
    },
    SoiEntry {
        body: PreparedBodyStateSource,
        soi_radius_km: f64,
    },
    SoiExit {
        body: PreparedBodyStateSource,
        soi_radius_km: f64,
    },
    EclipseEntry {
        occulting_body: PreparedBodyStateSource,
        occulting_radius_km: f64,
        sun: PreparedBodyStateSource,
    },
    EclipseExit {
        occulting_body: PreparedBodyStateSource,
        occulting_radius_km: f64,
        sun: PreparedBodyStateSource,
    },
}

pub(crate) fn prepare_frame_resolver(
    frame: &FrameReference,
    environment: Option<&ResolvedEnvironment>,
) -> LeibnizResult<PreparedFrameResolver> {
    match &frame.origin {
        FrameOriginRef::IntegrationOrigin => Ok(PreparedFrameResolver::Fixed([0.0; 6])),
        FrameOriginRef::CentralBody => {
            let environment = environment.ok_or_else(|| {
                LeibnizError::validation(
                    "central-body frame origin requires a scenario-backed prepared environment",
                )
            })?;
            let provider = environment
                .central_body_provider()
                .cloned()
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "prepared environment does not expose a central-body provider",
                    )
                })?;
            Ok(PreparedFrameResolver::Body(
                PreparedBodyStateSource::Provider(provider),
            ))
        }
        FrameOriginRef::Body(body_name) => {
            let environment = environment.ok_or_else(|| {
                LeibnizError::validation(format!(
                    "frame origin body '{body_name}' requires a scenario-backed prepared environment"
                ))
            })?;
            let body = resolve_body_source(&EventBodyRef::Name(body_name.clone()), environment)?;
            Ok(PreparedFrameResolver::Body(body))
        }
    }
}

pub(crate) fn prepare_event_condition(
    condition: &EventCondition,
    environment: Option<&ResolvedEnvironment>,
) -> LeibnizResult<PreparedEventCondition> {
    condition.prepare(environment)
}

pub(crate) fn build_event_fn(condition: &PreparedEventCondition) -> LeibnizResult<BuiltEventFn> {
    condition.build_fn()
}

impl EventCondition {
    pub(crate) fn prepare(
        &self,
        environment: Option<&ResolvedEnvironment>,
    ) -> LeibnizResult<PreparedEventCondition> {
        match self {
            EventCondition::Periapsis => Ok(PreparedEventCondition::Periapsis {
                frame: prepare_default_event_frame(
                    self,
                    require_environment(self, environment)?,
                )?,
            }),
            EventCondition::Apoapsis => Ok(PreparedEventCondition::Apoapsis {
                frame: prepare_default_event_frame(
                    self,
                    require_environment(self, environment)?,
                )?,
            }),
            EventCondition::AscendingNode => Ok(PreparedEventCondition::AscendingNode {
                frame: prepare_default_event_frame(
                    self,
                    require_environment(self, environment)?,
                )?,
            }),
            EventCondition::DescendingNode => Ok(PreparedEventCondition::DescendingNode {
                frame: prepare_default_event_frame(
                    self,
                    require_environment(self, environment)?,
                )?,
            }),
            EventCondition::TrueAnomaly { angle_deg } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::TrueAnomaly {
                    frame: prepare_default_event_frame(self, env)?,
                    mu: prepared_event_mu(self, env)?,
                    target_rad: angle_deg.to_radians(),
                })
            }
            EventCondition::Radius {
                radius_km,
                direction,
            } => Ok(PreparedEventCondition::Radius {
                frame: prepare_default_event_frame(
                    self,
                    require_environment(self, environment)?,
                )?,
                radius_km: *radius_km,
                direction: direction.to_direction_int(),
            }),
            EventCondition::ClosestApproach { body } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::ClosestApproach {
                    body: resolve_body_source(body, env)?,
                })
            }
            EventCondition::SoiEntry { body } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::SoiEntry {
                    body: resolve_body_source(body, env)?,
                    soi_radius_km: resolve_body_soi_radius(body, env)?,
                })
            }
            EventCondition::SoiExit { body } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::SoiExit {
                    body: resolve_body_source(body, env)?,
                    soi_radius_km: resolve_body_soi_radius(body, env)?,
                })
            }
            EventCondition::EclipseEntry {
                occulting_body,
                sun,
            } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::EclipseEntry {
                    occulting_body: resolve_body_source(occulting_body, env)?,
                    occulting_radius_km: resolve_body_radius(occulting_body, env)?,
                    sun: resolve_body_source(sun, env)?,
                })
            }
            EventCondition::EclipseExit {
                occulting_body,
                sun,
            } => {
                let env = require_environment(self, environment)?;
                Ok(PreparedEventCondition::EclipseExit {
                    occulting_body: resolve_body_source(occulting_body, env)?,
                    occulting_radius_km: resolve_body_radius(occulting_body, env)?,
                    sun: resolve_body_source(sun, env)?,
                })
            }
        }
    }
}

impl PreparedEventCondition {
    pub(crate) fn build_fn(&self) -> LeibnizResult<BuiltEventFn> {
        match self {
            Self::Periapsis { frame } => {
                let frame = frame.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        let (r, v) = relative_state(y, &origin);
                        Ok(radial_velocity(r, v))
                    }),
                    direction: 1,
                })
            }
            Self::Apoapsis { frame } => {
                let frame = frame.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        let (r, v) = relative_state(y, &origin);
                        Ok(radial_velocity(r, v))
                    }),
                    direction: -1,
                })
            }
            Self::AscendingNode { frame } => {
                let frame = frame.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        Ok(y[2] - origin[2])
                    }),
                    direction: 1,
                })
            }
            Self::DescendingNode { frame } => {
                let frame = frame.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        Ok(y[2] - origin[2])
                    }),
                    direction: -1,
                })
            }
            Self::TrueAnomaly {
                frame,
                mu,
                target_rad,
            } => {
                let frame = frame.clone();
                let mu = *mu;
                let target_rad = *target_rad;
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        let (r, v) = relative_state(y, &origin);
                        let nu = true_anomaly_from_rv(r, v, mu);
                        let diff = nu - target_rad;
                        Ok(diff.sin().atan2(diff.cos()))
                    }),
                    direction: 1,
                })
            }
            Self::Radius {
                frame,
                radius_km,
                direction,
            } => {
                let frame = frame.clone();
                let radius_km = *radius_km;
                let direction = *direction;
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t);
                        let (r, _) = relative_state(y, &origin);
                        Ok(norm3(r) - radius_km)
                    }),
                    direction,
                })
            }
            Self::ClosestApproach { body } => {
                let body = body.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let body_pos = body.position_at(t);
                        let body_vel = body.velocity_at(t);
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        let dv = [y[3] - body_vel[0], y[4] - body_vel[1], y[5] - body_vel[2]];
                        let dist = norm3(dr);
                        if dist < 1.0e-30 {
                            return Ok(0.0);
                        }
                        Ok(dot3(dr, dv) / dist)
                    }),
                    direction: 1,
                })
            }
            Self::SoiEntry {
                body,
                soi_radius_km,
            } => {
                let body = body.clone();
                let soi_radius_km = *soi_radius_km;
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let body_pos = body.position_at(t);
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        Ok(norm3(dr) - soi_radius_km)
                    }),
                    direction: -1,
                })
            }
            Self::SoiExit {
                body,
                soi_radius_km,
            } => {
                let body = body.clone();
                let soi_radius_km = *soi_radius_km;
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let body_pos = body.position_at(t);
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        Ok(norm3(dr) - soi_radius_km)
                    }),
                    direction: 1,
                })
            }
            Self::EclipseEntry {
                occulting_body,
                occulting_radius_km,
                sun,
            } => {
                let occulting_body = occulting_body.clone();
                let occulting_radius_km = *occulting_radius_km;
                let sun = sun.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let shadow =
                            conical_shadow_factor(y, &occulting_body, occulting_radius_km, &sun, t);
                        Ok(shadow - 0.5)
                    }),
                    direction: -1,
                })
            }
            Self::EclipseExit {
                occulting_body,
                occulting_radius_km,
                sun,
            } => {
                let occulting_body = occulting_body.clone();
                let occulting_radius_km = *occulting_radius_km;
                let sun = sun.clone();
                Ok(BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let shadow =
                            conical_shadow_factor(y, &occulting_body, occulting_radius_km, &sun, t);
                        Ok(shadow - 0.5)
                    }),
                    direction: 1,
                })
            }
        }
    }
}

pub(crate) fn resolve_frame_origin(
    resolver: &PreparedFrameResolver,
    sc_state: &[f64],
    t: f64,
) -> [f64; 6] {
    resolver.state_at(sc_state, t)
}

fn require_environment<'a>(
    condition: &EventCondition,
    environment: Option<&'a ResolvedEnvironment>,
) -> LeibnizResult<&'a ResolvedEnvironment> {
    environment.ok_or_else(|| {
        LeibnizError::validation(format!(
            "{condition:?} requires a scenario-backed prepared environment"
        ))
    })
}

fn prepare_default_event_frame(
    condition: &EventCondition,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<PreparedFrameResolver> {
    let bodies = environment
        .body_order()
        .iter()
        .filter_map(|body_id| {
            environment
                .body_provider(body_id)
                .cloned()
                .map(|provider| PreparedDominantBody {
                    state: PreparedBodyStateSource::Provider(provider),
                    soi_radius_km: environment.soi_radius_km(body_id),
                })
        })
        .collect::<Vec<_>>();

    if bodies.is_empty() {
        return Err(LeibnizError::validation(format!(
            "{condition:?} requires a prepared environment with resolved body providers"
        )));
    }

    let central_body_index = environment.central_body_id().and_then(|central_body_id| {
        environment
            .body_order()
            .iter()
            .filter(|body_id| environment.body_provider(body_id).is_some())
            .position(|body_id| body_id == central_body_id)
    });

    Ok(PreparedFrameResolver::Dominant(
        PreparedDominantBodyResolver {
            fallback_origin_state: [0.0; 6],
            central_body_index,
            bodies: Arc::from(bodies),
        },
    ))
}

fn prepared_event_mu(
    condition: &EventCondition,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<f64> {
    match environment.dynamics() {
        crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody { mu } => Ok(*mu),
        crate::dynamics::dynamics::providers::ResolvedDynamicsData::NBody(data) => Ok(data.central_mu),
        crate::dynamics::dynamics::providers::ResolvedDynamicsData::Cr3bp { mass_ratio, .. } => {
            Ok(*mass_ratio)
        }
        crate::dynamics::dynamics::providers::ResolvedDynamicsData::None => {
            Err(LeibnizError::validation(format!(
                "{condition:?} requires a prepared environment with resolved gravitational semantics"
            )))
        }
    }
}

fn resolve_body_source(
    body_ref: &EventBodyRef,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<PreparedBodyStateSource> {
    let body_id = resolve_body_id(body_ref, environment)?;
    environment
        .body_provider(body_id)
        .cloned()
        .map(PreparedBodyStateSource::Provider)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not expose a body provider for '{}'",
                body_id.as_str()
            ))
        })
}

fn resolve_body_radius(
    body_ref: &EventBodyRef,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<f64> {
    let body_id = resolve_body_id(body_ref, environment)?;
    environment
        .resolved_body(body_id)
        .map(|body| body.radius_km)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not expose body radius metadata for '{}'",
                body_id.as_str()
            ))
        })
}

fn resolve_body_soi_radius(
    body_ref: &EventBodyRef,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<f64> {
    let body_id = resolve_body_id(body_ref, environment)?;
    let soi_radius = environment.soi_radius_km(body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "prepared environment does not expose SOI metadata for '{}'",
            body_id.as_str()
        ))
    })?;
    if !soi_radius.is_finite() || soi_radius <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "SOI radius for '{}' is unavailable in the prepared environment",
            body_id.as_str()
        )));
    }
    Ok(soi_radius)
}

fn resolve_body_id<'a>(
    body_ref: &EventBodyRef,
    environment: &'a ResolvedEnvironment,
) -> LeibnizResult<&'a crate::mission::scenario::BodyId> {
    match body_ref {
        EventBodyRef::Index(index) => environment.body_order().get(*index).ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not contain body index {index}"
            ))
        }),
        EventBodyRef::Name(body_name) => environment.body_id_by_name(body_name).ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not contain body '{body_name}'"
            ))
        }),
    }
}

fn find_dominant_body(
    sc_pos: [f64; 3],
    t: f64,
    bodies: &[PreparedDominantBody],
    fallback_idx: usize,
) -> usize {
    let mut best_idx = fallback_idx;
    let mut best_soi = f64::MAX;

    for (index, body) in bodies.iter().enumerate() {
        let Some(soi_radius_km) = body.soi_radius_km else {
            continue;
        };
        if soi_radius_km <= 0.0 {
            continue;
        }
        let body_pos = body.state.position_at(t);
        let dx = sc_pos[0] - body_pos[0];
        let dy = sc_pos[1] - body_pos[1];
        let dz = sc_pos[2] - body_pos[2];
        let distance = (dx * dx + dy * dy + dz * dz).sqrt();
        if distance < soi_radius_km && soi_radius_km < best_soi {
            best_soi = soi_radius_km;
            best_idx = index;
        }
    }

    best_idx
}

#[inline]
fn relative_state(y: &[f64], origin: &[f64; 6]) -> ([f64; 3], [f64; 3]) {
    let r = [y[0] - origin[0], y[1] - origin[1], y[2] - origin[2]];
    let v = [y[3] - origin[3], y[4] - origin[4], y[5] - origin[5]];
    (r, v)
}

#[inline]
fn radial_velocity(r: [f64; 3], v: [f64; 3]) -> f64 {
    let r_mag = norm3(r);
    if r_mag < 1.0e-30 {
        return 0.0;
    }
    dot3(r, v) / r_mag
}

pub(crate) fn true_anomaly_from_rv(r: [f64; 3], v: [f64; 3], mu: f64) -> f64 {
    let r_mag = norm3(r);
    if r_mag < 1.0e-30 || mu < 1.0e-30 {
        return 0.0;
    }

    let h = cross3(r, v);
    let v_cross_h = cross3(v, h);
    let e = [
        v_cross_h[0] / mu - r[0] / r_mag,
        v_cross_h[1] / mu - r[1] / r_mag,
        v_cross_h[2] / mu - r[2] / r_mag,
    ];
    let e_mag = norm3(e);

    if e_mag < 1.0e-12 {
        let n = [-h[1], h[0], 0.0];
        let n_mag = norm3(n);
        if n_mag < 1.0e-12 {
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

fn conical_shadow_factor(
    y: &[f64],
    occulting_body: &PreparedBodyStateSource,
    occulting_radius_km: f64,
    sun: &PreparedBodyStateSource,
    t: f64,
) -> f64 {
    let sc = [y[0], y[1], y[2]];
    let sun_pos = sun.position_at(t);
    let occ_pos = occulting_body.position_at(t);
    let r_sun = 695_700.0;

    let d_sc = [sc[0] - occ_pos[0], sc[1] - occ_pos[1], sc[2] - occ_pos[2]];
    let d_sun = [
        sun_pos[0] - occ_pos[0],
        sun_pos[1] - occ_pos[1],
        sun_pos[2] - occ_pos[2],
    ];

    let dist_sc = norm3(d_sc);
    let dist_sun = norm3(d_sun);
    if dist_sc < 1.0e-10 || dist_sun < 1.0e-10 {
        return 1.0;
    }

    let alpha_sun = (r_sun / dist_sun).clamp(-1.0, 1.0).asin();
    let alpha_occ = (occulting_radius_km / dist_sc).clamp(-1.0, 1.0).asin();
    let sun_from_sc = [sun_pos[0] - sc[0], sun_pos[1] - sc[1], sun_pos[2] - sc[2]];
    let occ_from_sc = [occ_pos[0] - sc[0], occ_pos[1] - sc[1], occ_pos[2] - sc[2]];
    let sun_dist = norm3(sun_from_sc);
    let occ_dist = norm3(occ_from_sc);
    if sun_dist < 1.0e-10 || occ_dist < 1.0e-10 {
        return 1.0;
    }
    let cos_theta = dot3(sun_from_sc, occ_from_sc) / (sun_dist * occ_dist);
    let theta = cos_theta.clamp(-1.0, 1.0).acos();

    if dot3(sun_from_sc, occ_from_sc) < 0.0 {
        return 1.0;
    }

    if theta >= alpha_sun + alpha_occ {
        1.0
    } else if alpha_occ >= alpha_sun + theta {
        0.0
    } else {
        let overlap = alpha_sun + alpha_occ - theta;
        let total_span = 2.0 * alpha_sun;
        if total_span < 1.0e-30 {
            return 1.0;
        }
        (1.0 - overlap / total_span).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        environment::bodies::BodyRegistry,
        dynamics::dynamics::{
            perturbations::ephemeris::EphemerisProvider,
            providers::{ResolvedDynamicsData, ResolvedEnvironment},
        },
        dynamics::maneuvers::{
            BurnFrame, CrossingDirection, EventBodyRef, EventCondition, FrameOriginRef,
            FrameReference,
        },
    };

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn periapsis_event_sign() {
        let mut built = build_event_fn(&PreparedEventCondition::Periapsis {
            frame: PreparedFrameResolver::Fixed([0.0; 6]),
        })
        .expect("periapsis event should build");

        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let y = [r, 0.0, 0.0, 0.0, v, 0.0];
        let g = (built.func)(0.0, &y).expect("periapsis event should evaluate");
        assert!(g.abs() < 1.0e-10);
    }

    #[test]
    fn ascending_node_positive_z() {
        let built = build_event_fn(&PreparedEventCondition::AscendingNode {
            frame: PreparedFrameResolver::Fixed([0.0; 6]),
        })
        .expect("ascending node event should build");
        assert_eq!(built.direction, 1);
    }

    #[test]
    fn radius_crossing_event() {
        let built = build_event_fn(&PreparedEventCondition::Radius {
            frame: PreparedFrameResolver::Fixed([0.0; 6]),
            radius_km: 8000.0,
            direction: CrossingDirection::Ascending.to_direction_int(),
        })
        .expect("radius event should build");
        assert_eq!(built.direction, 1);

        let mut f = built.func;
        let y_below = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let g = f(0.0, &y_below).expect("radius event should evaluate below target");
        assert!(g < 0.0);

        let y_above = [9000.0, 0.0, 0.0, 0.0, 7.0, 0.0];
        let g = f(0.0, &y_above).expect("radius event should evaluate above target");
        assert!(g > 0.0);
    }

    #[test]
    fn true_anomaly_at_periapsis() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.1;
        let nu = true_anomaly_from_rv([r, 0.0, 0.0], [0.0, v, 0.0], MU_EARTH);
        assert!(nu.abs() < 0.01 || (nu - std::f64::consts::TAU).abs() < 0.01);
    }

    #[test]
    fn prepare_frame_resolver_rejects_central_body_origin_without_environment() {
        let err = match prepare_frame_resolver(
            &FrameReference::new(BurnFrame::Vnb, FrameOriginRef::CentralBody),
            None,
        ) {
            Ok(_) => panic!("central-body frame origin should require a prepared environment"),
            Err(err) => err.to_string(),
        };

        assert!(err.contains("scenario-backed prepared environment"));
    }

    #[test]
    fn prepare_event_condition_rejects_periapsis_without_environment() {
        let err = match prepare_event_condition(&EventCondition::Periapsis, None) {
            Ok(_) => panic!("periapsis should require a prepared environment"),
            Err(err) => err.to_string(),
        };

        assert!(err.contains("scenario-backed prepared environment"));
    }

    #[test]
    fn prepare_event_condition_rejects_true_anomaly_without_environment() {
        let err =
            match prepare_event_condition(&EventCondition::TrueAnomaly { angle_deg: 45.0 }, None) {
                Ok(_) => panic!("true anomaly should require a prepared environment"),
                Err(err) => err.to_string(),
            };

        assert!(err.contains("scenario-backed prepared environment"));
    }

    fn zero_body_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0, 60.0]),
            )
            .expect("test provider should build"),
        )
    }

    #[test]
    fn prepare_event_condition_resolves_named_sun_outside_body_order() {
        let earth = BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone();
        let environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: MU_EARTH },
            Some(earth),
            Vec::new(),
            Some(zero_body_provider()),
            Some(zero_body_provider()),
            None,
        );

        let prepared = prepare_event_condition(
            &EventCondition::EclipseEntry {
                occulting_body: EventBodyRef::Name("earth".into()),
                sun: EventBodyRef::Name("sun".into()),
            },
            Some(&environment),
        )
        .expect("named sun should resolve through environment accessors");

        match prepared {
            PreparedEventCondition::EclipseEntry { .. } => {}
            _ => panic!("expected eclipse entry condition"),
        }
    }
}
