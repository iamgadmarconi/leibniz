use std::sync::Arc;

use super::types::{
    EventBodyRef, EventCondition, FrameOriginRef, FrameReference, OrbitalEventFrameRef,
};
use crate::{
    dynamics::{
        dynamics::{
            perturbations::ephemeris::EphemerisProvider,
            providers::{BodyQuery, ProviderWorldQuery},
        },
        events::CrossingDirection,
    },
    math::numerics::math::{cross3, dot3, norm3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) struct BuiltEventFn {
    pub(crate) func: Box<dyn FnMut(f64, &[f64]) -> LeibnizResult<f64> + Send>,
    pub(crate) direction: CrossingDirection,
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
    pub(crate) fn position_at(&self, t: f64) -> LeibnizResult<[f64; 3]> {
        match self {
            Self::Provider(provider) => provider.try_position_at(t),
        }
    }

    pub(crate) fn velocity_at(&self, t: f64) -> LeibnizResult<[f64; 3]> {
        match self {
            Self::Provider(provider) => provider.try_velocity_at(t),
        }
    }

    pub(crate) fn state_at(&self, t: f64) -> LeibnizResult<[f64; 6]> {
        match self {
            Self::Provider(provider) => provider.try_state_at(t),
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) enum PreparedFrameResolver {
    Fixed([f64; 6]),
    Body(PreparedBodyStateSource),
}

impl PreparedFrameResolver {
    pub(crate) fn state_at(&self, sc_state: &[f64], t: f64) -> LeibnizResult<[f64; 6]> {
        validate_event_input(t, sc_state)?;
        let state = match self {
            Self::Fixed(origin) => Ok(*origin),
            Self::Body(body) => body.state_at(t),
        }?;
        if state.iter().any(|component| !component.is_finite()) {
            return Err(LeibnizError::integration(
                "event frame origin state must be finite",
            ));
        }
        Ok(state)
    }
}

/// One immutable body-centered frame for an entire orbital-event search.
///
/// The body identity, ephemeris provider, and gravitational parameter are
/// resolved together. Event evaluation can therefore never switch the frame
/// origin independently of the gravitational semantics used by anomaly and
/// apsis geometry.
#[derive(Clone)]
pub(crate) struct PreparedOrbitalEventFrame {
    body_id: crate::mission::scenario::BodyRegistryKey,
    state: PreparedFrameResolver,
    mu_km3_s2: f64,
}

impl std::fmt::Debug for PreparedOrbitalEventFrame {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedOrbitalEventFrame")
            .field("body_id", &self.body_id)
            .field("mu_km3_s2", &self.mu_km3_s2)
            .finish_non_exhaustive()
    }
}

impl PreparedOrbitalEventFrame {
    fn state_at(&self, sc_state: &[f64], t: f64) -> LeibnizResult<[f64; 6]> {
        self.state.state_at(sc_state, t).map_err(|error| {
            LeibnizError::integration(format!(
                "orbital event frame '{}' could not resolve its bound state: {error}",
                self.body_id
            ))
        })
    }

    const fn mu_km3_s2(&self) -> f64 {
        self.mu_km3_s2
    }

    #[cfg(test)]
    pub(crate) fn fixed_for_test(origin: [f64; 6], mu_km3_s2: f64) -> Self {
        Self {
            body_id: crate::mission::scenario::BodyRegistryKey::from_static("test-body"),
            state: PreparedFrameResolver::Fixed(origin),
            mu_km3_s2,
        }
    }
}

#[derive(Clone)]
pub(crate) struct PreparedEventCondition {
    data: PreparedEventConditionData,
}

impl PreparedEventCondition {
    pub(crate) fn new(data: PreparedEventConditionData) -> Self {
        Self { data }
    }

    pub(crate) fn data(&self) -> &PreparedEventConditionData {
        &self.data
    }
}

#[derive(Clone)]
pub(crate) enum PreparedEventConditionData {
    Periapsis {
        frame: PreparedOrbitalEventFrame,
    },
    Apoapsis {
        frame: PreparedOrbitalEventFrame,
    },
    AscendingNode {
        frame: PreparedOrbitalEventFrame,
    },
    DescendingNode {
        frame: PreparedOrbitalEventFrame,
    },
    PlaneCrossing {
        frame: PreparedOrbitalEventFrame,
        normal_hat: [f64; 3],
    },
    TrueAnomaly {
        frame: PreparedOrbitalEventFrame,
        target_rad: f64,
    },
    Radius {
        frame: PreparedOrbitalEventFrame,
        radius_km: f64,
        direction: CrossingDirection,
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

impl std::fmt::Debug for PreparedEventCondition {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedEventCondition")
            .field("data", &self.data)
            .finish()
    }
}

impl std::fmt::Debug for PreparedEventConditionData {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Periapsis { frame } => f
                .debug_struct("PreparedEventConditionData::Periapsis")
                .field("frame", frame)
                .finish(),
            Self::Apoapsis { frame } => f
                .debug_struct("PreparedEventConditionData::Apoapsis")
                .field("frame", frame)
                .finish(),
            Self::AscendingNode { frame } => f
                .debug_struct("PreparedEventConditionData::AscendingNode")
                .field("frame", frame)
                .finish(),
            Self::DescendingNode { frame } => f
                .debug_struct("PreparedEventConditionData::DescendingNode")
                .field("frame", frame)
                .finish(),
            Self::PlaneCrossing { frame, normal_hat } => f
                .debug_struct("PreparedEventConditionData::PlaneCrossing")
                .field("frame", frame)
                .field("normal_hat", normal_hat)
                .finish(),
            Self::TrueAnomaly { frame, target_rad } => f
                .debug_struct("PreparedEventConditionData::TrueAnomaly")
                .field("frame", frame)
                .field("target_rad", target_rad)
                .finish(),
            Self::Radius {
                frame,
                radius_km,
                direction,
            } => f
                .debug_struct("PreparedEventConditionData::Radius")
                .field("frame", frame)
                .field("radius_km", radius_km)
                .field("direction", direction)
                .finish(),
            Self::ClosestApproach { body } => f
                .debug_struct("PreparedEventConditionData::ClosestApproach")
                .field("body", body)
                .finish(),
            Self::SoiEntry {
                body,
                soi_radius_km,
            } => f
                .debug_struct("PreparedEventConditionData::SoiEntry")
                .field("body", body)
                .field("soi_radius_km", soi_radius_km)
                .finish(),
            Self::SoiExit {
                body,
                soi_radius_km,
            } => f
                .debug_struct("PreparedEventConditionData::SoiExit")
                .field("body", body)
                .field("soi_radius_km", soi_radius_km)
                .finish(),
            Self::EclipseEntry {
                occulting_body,
                occulting_radius_km,
                sun,
            } => f
                .debug_struct("PreparedEventConditionData::EclipseEntry")
                .field("occulting_body", occulting_body)
                .field("occulting_radius_km", occulting_radius_km)
                .field("sun", sun)
                .finish(),
            Self::EclipseExit {
                occulting_body,
                occulting_radius_km,
                sun,
            } => f
                .debug_struct("PreparedEventConditionData::EclipseExit")
                .field("occulting_body", occulting_body)
                .field("occulting_radius_km", occulting_radius_km)
                .field("sun", sun)
                .finish(),
        }
    }
}

pub(crate) fn prepare_frame_resolver(
    frame: &FrameReference,
    environment: Option<&dyn ProviderWorldQuery>,
) -> LeibnizResult<PreparedFrameResolver> {
    match &frame.origin {
        FrameOriginRef::IntegrationOrigin => Ok(PreparedFrameResolver::Fixed([0.0; 6])),
        FrameOriginRef::CentralBody => {
            let env = environment.ok_or_else(|| {
                LeibnizError::validation(
                    "central-body frame resolver requires a resolved environment",
                )
            })?;
            let provider = env.central_body_provider().cloned().ok_or_else(|| {
                LeibnizError::validation(
                    "prepared environment does not expose a central-body provider",
                )
            })?;
            Ok(PreparedFrameResolver::Body(
                PreparedBodyStateSource::Provider(provider),
            ))
        }
        FrameOriginRef::Body(body_name) => {
            let env = environment.ok_or_else(|| {
                LeibnizError::validation(
                    "named-body frame resolver requires a resolved environment",
                )
            })?;
            let body = resolve_body_source(&EventBodyRef::Name(body_name.clone()), env)?;
            Ok(PreparedFrameResolver::Body(body))
        }
    }
}

pub(crate) fn build_event_fn(condition: &PreparedEventCondition) -> BuiltEventFn {
    condition.data().build_fn()
}

impl EventCondition {
    pub(crate) fn prepare(
        &self,
        environment: &dyn ProviderWorldQuery,
    ) -> LeibnizResult<PreparedEventCondition> {
        self.prepare_with_orbital_frame(environment, None)
    }

    fn prepare_with_orbital_frame(
        &self,
        environment: &dyn ProviderWorldQuery,
        orbital_frame: Option<&OrbitalEventFrameRef>,
    ) -> LeibnizResult<PreparedEventCondition> {
        match self {
            EventCondition::Periapsis => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::Periapsis {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                },
            )),
            EventCondition::Apoapsis => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::Apoapsis {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                },
            )),
            EventCondition::AscendingNode => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::AscendingNode {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                },
            )),
            EventCondition::DescendingNode => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::DescendingNode {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                },
            )),
            EventCondition::PlaneCrossing { normal } => {
                let magnitude = norm3(*normal);
                if !magnitude.is_finite() || magnitude <= 0.0 {
                    return Err(LeibnizError::validation(
                        "event plane normal must be finite and non-zero",
                    ));
                }
                Ok(PreparedEventCondition::new(
                    PreparedEventConditionData::PlaneCrossing {
                        frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                        normal_hat: [
                            normal[0] / magnitude,
                            normal[1] / magnitude,
                            normal[2] / magnitude,
                        ],
                    },
                ))
            }
            EventCondition::TrueAnomaly { angle_deg } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::TrueAnomaly {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                    target_rad: angle_deg.to_radians(),
                },
            )),
            EventCondition::Radius {
                radius_km,
                direction,
            } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::Radius {
                    frame: prepare_orbital_event_frame(self, orbital_frame, environment)?,
                    radius_km: *radius_km,
                    direction: *direction,
                },
            )),
            EventCondition::ClosestApproach { body } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::ClosestApproach {
                    body: resolve_body_source(body, environment)?,
                },
            )),
            EventCondition::SoiEntry { body } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::SoiEntry {
                    body: resolve_body_source(body, environment)?,
                    soi_radius_km: resolve_body_soi_radius(body, environment)?,
                },
            )),
            EventCondition::SoiExit { body } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::SoiExit {
                    body: resolve_body_source(body, environment)?,
                    soi_radius_km: resolve_body_soi_radius(body, environment)?,
                },
            )),
            EventCondition::EclipseEntry {
                occulting_body,
                sun,
            } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::EclipseEntry {
                    occulting_body: resolve_body_source(occulting_body, environment)?,
                    occulting_radius_km: resolve_body_radius(occulting_body, environment)?,
                    sun: resolve_body_source(sun, environment)?,
                },
            )),
            EventCondition::EclipseExit {
                occulting_body,
                sun,
            } => Ok(PreparedEventCondition::new(
                PreparedEventConditionData::EclipseExit {
                    occulting_body: resolve_body_source(occulting_body, environment)?,
                    occulting_radius_km: resolve_body_radius(occulting_body, environment)?,
                    sun: resolve_body_source(sun, environment)?,
                },
            )),
            EventCondition::InOrbitalFrame { condition, frame } => {
                if orbital_frame.is_some() || !condition.is_unframed_orbital() {
                    return Err(LeibnizError::validation(
                        "an explicit orbital event frame must wrap exactly one unframed apsis, node, plane-crossing, true-anomaly, or radius condition",
                    ));
                }
                condition.prepare_with_orbital_frame(environment, Some(frame))
            }
        }
    }
}

impl PreparedEventConditionData {
    /// Builds the scalar event function and its crossing direction directly
    /// from this prepared variant.
    ///
    /// The direction/sign convention is derived from the variant itself, so
    /// there is no separate `EventCondition` discriminant to keep in sync.
    pub(crate) fn build_fn(&self) -> BuiltEventFn {
        match self {
            PreparedEventConditionData::Periapsis { frame } => {
                let frame = frame.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, v) = relative_state(y, &origin)?;
                        radial_velocity("periapsis", r, v)
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
            PreparedEventConditionData::Apoapsis { frame } => {
                let frame = frame.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, v) = relative_state(y, &origin)?;
                        radial_velocity("apoapsis", r, v)
                    }),
                    direction: CrossingDirection::Descending,
                }
            }
            PreparedEventConditionData::AscendingNode { frame } => {
                let frame = frame.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, v) = relative_state(y, &origin)?;
                        validate_orbital_geometry("ascending node", r, v)?;
                        finite_event_value("ascending node", r[2])
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
            PreparedEventConditionData::DescendingNode { frame } => {
                let frame = frame.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, v) = relative_state(y, &origin)?;
                        validate_orbital_geometry("descending node", r, v)?;
                        finite_event_value("descending node", r[2])
                    }),
                    direction: CrossingDirection::Descending,
                }
            }
            PreparedEventConditionData::PlaneCrossing { frame, normal_hat } => {
                let frame = frame.clone();
                let normal_hat = *normal_hat;
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, _) = relative_state(y, &origin)?;
                        validate_relative_radius("plane crossing", r)?;
                        finite_event_value("plane crossing", dot3(r, normal_hat))
                    }),
                    direction: CrossingDirection::Either,
                }
            }
            PreparedEventConditionData::TrueAnomaly { frame, target_rad } => {
                let frame = frame.clone();
                let target_rad = *target_rad;
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, v) = relative_state(y, &origin)?;
                        let nu = true_anomaly_from_rv(r, v, frame.mu_km3_s2())?;
                        let diff = nu - target_rad;
                        finite_event_value("true anomaly", diff.sin().atan2(diff.cos()))
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
            PreparedEventConditionData::Radius {
                frame,
                radius_km,
                direction,
            } => {
                let frame = frame.clone();
                let radius_km = *radius_km;
                let direction = *direction;
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        let origin = frame.state_at(y, t)?;
                        let (r, _) = relative_state(y, &origin)?;
                        validate_relative_radius("radius", r)?;
                        finite_event_value("radius", norm3(r) - radius_km)
                    }),
                    direction,
                }
            }
            PreparedEventConditionData::ClosestApproach { body } => {
                let body = body.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        validate_event_input(t, y)?;
                        let body_pos = body.position_at(t)?;
                        let body_vel = body.velocity_at(t)?;
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        let dv = [y[3] - body_vel[0], y[4] - body_vel[1], y[5] - body_vel[2]];
                        let dist = validate_relative_radius("closest approach", dr)?;
                        finite_event_value("closest approach", dot3(dr, dv) / dist)
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
            PreparedEventConditionData::SoiEntry {
                body,
                soi_radius_km,
            } => {
                let body = body.clone();
                let soi_radius_km = *soi_radius_km;
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        validate_event_input(t, y)?;
                        let body_pos = body.position_at(t)?;
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        validate_relative_radius("SOI entry", dr)?;
                        finite_event_value("SOI entry", norm3(dr) - soi_radius_km)
                    }),
                    direction: CrossingDirection::Descending,
                }
            }
            PreparedEventConditionData::SoiExit {
                body,
                soi_radius_km,
            } => {
                let body = body.clone();
                let soi_radius_km = *soi_radius_km;
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        validate_event_input(t, y)?;
                        let body_pos = body.position_at(t)?;
                        let dr = [y[0] - body_pos[0], y[1] - body_pos[1], y[2] - body_pos[2]];
                        validate_relative_radius("SOI exit", dr)?;
                        finite_event_value("SOI exit", norm3(dr) - soi_radius_km)
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
            PreparedEventConditionData::EclipseEntry {
                occulting_body,
                occulting_radius_km,
                sun,
            } => {
                let occulting_body = occulting_body.clone();
                let occulting_radius_km = *occulting_radius_km;
                let sun = sun.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        validate_event_input(t, y)?;
                        finite_event_value(
                            "eclipse entry",
                            eclipse_visible_sun_fraction(
                                y,
                                &occulting_body,
                                occulting_radius_km,
                                &sun,
                                t,
                            )? - 0.5,
                        )
                    }),
                    direction: CrossingDirection::Descending,
                }
            }
            PreparedEventConditionData::EclipseExit {
                occulting_body,
                occulting_radius_km,
                sun,
            } => {
                let occulting_body = occulting_body.clone();
                let occulting_radius_km = *occulting_radius_km;
                let sun = sun.clone();
                BuiltEventFn {
                    func: Box::new(move |t, y| {
                        validate_event_input(t, y)?;
                        finite_event_value(
                            "eclipse exit",
                            eclipse_visible_sun_fraction(
                                y,
                                &occulting_body,
                                occulting_radius_km,
                                &sun,
                                t,
                            )? - 0.5,
                        )
                    }),
                    direction: CrossingDirection::Ascending,
                }
            }
        }
    }
}

pub(crate) fn resolve_frame_origin(
    resolver: &PreparedFrameResolver,
    sc_state: &[f64],
    t: f64,
) -> LeibnizResult<[f64; 6]> {
    resolver.state_at(sc_state, t)
}

fn prepare_orbital_event_frame(
    condition: &EventCondition,
    frame_ref: Option<&OrbitalEventFrameRef>,
    environment: &dyn ProviderWorldQuery,
) -> LeibnizResult<PreparedOrbitalEventFrame> {
    let resolve = |body_id: &crate::mission::scenario::BodyRegistryKey| {
        let provider = environment.body_provider(body_id)?.clone();
        let mu_km3_s2 = environment.resolved_body(body_id)?.mu_km3_s2;
        (mu_km3_s2.is_finite() && mu_km3_s2 > 0.0).then(|| PreparedOrbitalEventFrame {
            body_id: body_id.clone(),
            state: PreparedFrameResolver::Body(PreparedBodyStateSource::Provider(provider)),
            mu_km3_s2,
        })
    };

    if let Some(OrbitalEventFrameRef::Body(body_ref)) = frame_ref {
        let body_id = resolve_body_id(body_ref, environment)?;
        return resolve(body_id).ok_or_else(|| {
            LeibnizError::validation(format!(
                "{condition:?} requires explicit orbital event body '{body_id}' to have matching ephemeris and a finite positive gravitational parameter"
            ))
        });
    }

    let central_body_id = environment.central_body_id().ok_or_else(|| {
        LeibnizError::validation(format!(
            "{condition:?} requires an explicitly declared central body; bind the event to an explicit body instead"
        ))
    })?;
    resolve(central_body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "{condition:?} requires declared central body '{central_body_id}' to have matching ephemeris and a finite positive gravitational parameter"
        ))
    })
}

fn resolve_body_source(
    body_ref: &EventBodyRef,
    environment: &dyn ProviderWorldQuery,
) -> LeibnizResult<PreparedBodyStateSource> {
    // A prepared ephemeris provider is sufficient for state-only event
    // conditions. Named providers such as the Sun need not appear in the
    // propagation body's ordered metadata catalog.
    let body_id = match body_ref {
        EventBodyRef::Index(index) => environment.body_order().get(*index).ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not contain body index {index}"
            ))
        })?,
        EventBodyRef::Name(body_name) => body_name,
    };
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
    environment: &(impl BodyQuery + ?Sized),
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
    environment: &(impl BodyQuery + ?Sized),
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
    body_ref: &'a EventBodyRef,
    environment: &'a (impl BodyQuery + ?Sized),
) -> LeibnizResult<&'a crate::mission::scenario::BodyRegistryKey> {
    match body_ref {
        EventBodyRef::Index(index) => environment.body_order().get(*index).ok_or_else(|| {
            LeibnizError::validation(format!(
                "prepared environment does not contain body index {index}"
            ))
        }),
        EventBodyRef::Name(body_name) => environment
            .resolved_body(body_name)
            .map(|_| body_name)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "prepared environment does not contain body '{body_name}'"
                ))
            }),
    }
}

fn validate_event_input(t: f64, state: &[f64]) -> LeibnizResult<()> {
    if !t.is_finite() {
        return Err(LeibnizError::integration(format!(
            "event evaluation epoch must be finite, got {t}"
        )));
    }
    if state.len() < 6 {
        return Err(LeibnizError::dimension_mismatch(
            "event evaluation state",
            6,
            state.len(),
        ));
    }
    if state.iter().any(|component| !component.is_finite()) {
        return Err(LeibnizError::integration(
            "event evaluation state must be finite",
        ));
    }
    Ok(())
}

fn finite_event_value(label: &str, value: f64) -> LeibnizResult<f64> {
    if !value.is_finite() {
        return Err(LeibnizError::integration(format!(
            "{label} event evaluation produced non-finite value {value}"
        )));
    }
    Ok(value)
}

/// Computes the spacecraft state relative to `origin`.
#[inline]
fn relative_state(y: &[f64], origin: &[f64; 6]) -> LeibnizResult<([f64; 3], [f64; 3])> {
    validate_event_input(0.0, y)?;
    let r = [y[0] - origin[0], y[1] - origin[1], y[2] - origin[2]];
    let v = [y[3] - origin[3], y[4] - origin[4], y[5] - origin[5]];
    Ok((r, v))
}

const MIN_EVENT_GEOMETRY_NORM: f64 = 1.0e-30;

fn validate_relative_radius(label: &str, r: [f64; 3]) -> LeibnizResult<f64> {
    let r_mag = norm3(r);
    if !r_mag.is_finite() || r_mag <= MIN_EVENT_GEOMETRY_NORM {
        return Err(LeibnizError::integration(format!(
            "{label} event geometry requires a finite non-zero relative radius"
        )));
    }
    Ok(r_mag)
}

fn validate_orbital_geometry(
    label: &str,
    r: [f64; 3],
    v: [f64; 3],
) -> LeibnizResult<(f64, [f64; 3], f64)> {
    let r_mag = validate_relative_radius(label, r)?;
    let h = cross3(r, v);
    let h_mag = norm3(h);
    if !h_mag.is_finite() || h_mag <= MIN_EVENT_GEOMETRY_NORM {
        return Err(LeibnizError::integration(format!(
            "{label} event geometry requires finite non-zero angular momentum"
        )));
    }
    Ok((r_mag, h, h_mag))
}

#[inline]
fn radial_velocity(label: &str, r: [f64; 3], v: [f64; 3]) -> LeibnizResult<f64> {
    let (r_mag, _, _) = validate_orbital_geometry(label, r, v)?;
    finite_event_value(label, dot3(r, v) / r_mag)
}

pub(crate) fn true_anomaly_from_rv(r: [f64; 3], v: [f64; 3], mu: f64) -> LeibnizResult<f64> {
    if !mu.is_finite() || mu <= 0.0 {
        return Err(LeibnizError::integration(
            "true anomaly event geometry requires a finite positive gravitational parameter",
        ));
    }
    let (r_mag, h, h_mag) = validate_orbital_geometry("true anomaly", r, v)?;
    let v_cross_h = cross3(v, h);
    let e = [
        v_cross_h[0] / mu - r[0] / r_mag,
        v_cross_h[1] / mu - r[1] / r_mag,
        v_cross_h[2] / mu - r[2] / r_mag,
    ];
    let e_mag = norm3(e);
    if !e_mag.is_finite() {
        return Err(LeibnizError::integration(
            "true anomaly event geometry produced a non-finite eccentricity vector",
        ));
    }

    if e_mag <= 1.0e-12 {
        return Err(LeibnizError::integration(
            "true anomaly is undefined for a circular orbit; use a separately defined angular event",
        ));
    }

    let cos_nu = dot3(e, r) / (e_mag * r_mag);
    let sin_nu = dot3(cross3(e, r), h) / (e_mag * r_mag * h_mag);
    finite_event_value(
        "true anomaly",
        sin_nu.atan2(cos_nu).rem_euclid(std::f64::consts::TAU),
    )
}

/// Shared solar radius (km) used by the single eclipse home
/// (`environment::eclipse`); matches the SRP force/torque models.
const SHARED_SUN_RADIUS_KM: f64 = 696_340.0;

/// Thin adapter routing the eclipse-crossing event through the shared eclipse
/// home (`environment::eclipse::conical_shadow_fraction`). Returns the
/// visible-Sun fraction `nu` in [0, 1] (1.0 fully lit, 0.0 full umbra) at the
/// spacecraft position `y[0..3]`, using the shared conical umbra/penumbra
/// geometry and solar radius so the event boundary agrees with the SRP models.
fn eclipse_visible_sun_fraction(
    y: &[f64],
    occulting_body: &PreparedBodyStateSource,
    occulting_radius_km: f64,
    sun: &PreparedBodyStateSource,
    t: f64,
) -> LeibnizResult<f64> {
    let sc = [y[0], y[1], y[2]];
    let sun_pos = sun.position_at(t)?;
    let occ_pos = occulting_body.position_at(t)?;
    crate::environment::eclipse::conical_shadow_fraction(
        sc,
        sun_pos,
        occ_pos,
        SHARED_SUN_RADIUS_KM,
        occulting_radius_km,
    )
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            dynamics::{
                perturbations::{ephemeris::EphemerisProvider, rotation::RotationProvider},
                providers::{BodyQuery, ProviderQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            maneuvers::{EventBodyRef, EventCondition},
        },
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::scenario::BodyRegistryKey,
        runtime::units::GravitationalParameterKm3S2,
    };

    const MU_EARTH: f64 = 398_600.4418;

    fn earth_mu() -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(MU_EARTH)
            .expect("Earth gravitational parameter should be valid")
    }

    struct ProviderWorldWithoutCentralBody {
        body_id: BodyRegistryKey,
        body: CelestialBody,
        provider: Arc<EphemerisProvider>,
    }

    impl BodyQuery for ProviderWorldWithoutCentralBody {
        fn central_body(&self) -> Option<&CelestialBody> {
            None
        }

        fn central_body_id(&self) -> Option<&BodyRegistryKey> {
            None
        }

        fn body_order(&self) -> &[BodyRegistryKey] {
            std::slice::from_ref(&self.body_id)
        }

        fn resolved_body(&self, id: &BodyRegistryKey) -> Option<&CelestialBody> {
            (id == &self.body_id).then_some(&self.body)
        }

        fn soi_radius_km(&self, _id: &BodyRegistryKey) -> Option<f64> {
            None
        }
    }

    impl ProviderQuery for ProviderWorldWithoutCentralBody {
        fn body_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>> {
            (id == &self.body_id).then_some(&self.provider)
        }

        fn rotation_provider(&self, _id: &BodyRegistryKey) -> Option<&Arc<RotationProvider>> {
            None
        }

        fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            None
        }

        fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            None
        }
    }

    #[test]
    fn periapsis_event_sign() {
        let mut built = build_event_fn(&PreparedEventCondition::new(
            PreparedEventConditionData::Periapsis {
                frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
            },
        ));

        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let y = [r, 0.0, 0.0, 0.0, v, 0.0];
        let g = (built.func)(0.0, &y).unwrap();
        assert!(g.abs() < 1.0e-10);
    }

    #[test]
    fn ascending_node_positive_z() {
        let built = build_event_fn(&PreparedEventCondition::new(
            PreparedEventConditionData::AscendingNode {
                frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
            },
        ));
        assert_eq!(built.direction, CrossingDirection::Ascending);
    }

    #[test]
    fn arbitrary_plane_crossing_uses_validated_plane_normal() {
        let mut built = build_event_fn(&PreparedEventCondition::new(
            PreparedEventConditionData::PlaneCrossing {
                frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
                normal_hat: [0.0, 1.0, 0.0],
            },
        ));
        assert_eq!(built.direction, CrossingDirection::Either);
        assert!((built.func)(0.0, &[1.0, -2.0, 3.0, 0.0, 0.0, 0.0]).unwrap() < 0.0);
        assert!((built.func)(0.0, &[1.0, 2.0, 3.0, 0.0, 0.0, 0.0]).unwrap() > 0.0);
        assert!(
            (built.func)(0.0, &[1.0, 0.0, 3.0, 0.0, 0.0, 0.0])
                .unwrap()
                .abs()
                < 1.0e-12
        );
    }

    #[test]
    fn radius_crossing_event() {
        let built = build_event_fn(&PreparedEventCondition::new(
            PreparedEventConditionData::Radius {
                frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
                radius_km: 8000.0,
                direction: CrossingDirection::Ascending,
            },
        ));
        assert_eq!(built.direction, CrossingDirection::Ascending);

        let mut f = built.func;
        let y_below = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let g = f(0.0, &y_below).unwrap();
        assert!(g < 0.0);

        let y_above = [9000.0, 0.0, 0.0, 0.0, 7.0, 0.0];
        let g = f(0.0, &y_above).unwrap();
        assert!(g > 0.0);
    }

    #[test]
    fn event_function_rejects_short_or_nonfinite_state_without_panic() {
        let mut built = build_event_fn(&PreparedEventCondition::new(
            PreparedEventConditionData::Radius {
                frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
                radius_km: 8_000.0,
                direction: CrossingDirection::Ascending,
            },
        ));

        assert!((built.func)(0.0, &[7_000.0]).is_err());
        assert!((built.func)(0.0, &[7_000.0, 0.0, f64::NAN, 0.0, 7.5, 0.0]).is_err());
    }

    #[test]
    fn prepared_body_state_source_preserves_authoritative_velocity_samples() {
        let provider = Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::from(vec![0.0, 0.0, 0.0, 2.0, 3.0, 4.0]),
                Arc::from(vec![2.0, 3.0, 4.0, 2.0, 3.0, 4.0]),
                Arc::from(vec![0.0, 1.0]),
            )
            .unwrap(),
        );
        let source = PreparedBodyStateSource::Provider(provider);

        assert_eq!(source.state_at(0.5).unwrap()[3..], [2.0, 3.0, 4.0]);
    }

    #[test]
    fn event_ephemeris_outside_prepared_coverage_is_error_not_endpoint_clamp() {
        let provider = Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::from(vec![0.0, 0.0, 0.0, 10.0, 0.0, 0.0]),
                Arc::from(vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0]),
                Arc::from(vec![0.0, 1.0]),
            )
            .unwrap(),
        );
        let mut event = PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame {
                body_id: crate::mission::scenario::BodyRegistryKey::from_static("test-body"),
                state: PreparedFrameResolver::Body(PreparedBodyStateSource::Provider(provider)),
                mu_km3_s2: MU_EARTH,
            },
            radius_km: 7_000.0,
            direction: CrossingDirection::Ascending,
        }
        .build_fn();

        let error = (event.func)(1.5, &[7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0])
            .expect_err("event evaluation outside provider coverage must fail");

        assert!(
            error
                .to_string()
                .contains("outside closed sampled interval")
        );
    }

    #[test]
    fn single_position_sample_cannot_supply_event_velocity() {
        let provider = Arc::new(
            EphemerisProvider::new(Arc::from(vec![0.0, 0.0, 0.0]), Arc::from(vec![0.0])).unwrap(),
        );
        let mut event = PreparedEventConditionData::ClosestApproach {
            body: PreparedBodyStateSource::Provider(provider),
        }
        .build_fn();

        let error = (event.func)(0.0, &[7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0])
            .expect_err("closest approach requires an authoritative body velocity");

        assert!(
            error
                .to_string()
                .contains("velocity requires authoritative velocity data")
        );
    }

    #[test]
    fn true_anomaly_at_periapsis() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.1;
        let nu = true_anomaly_from_rv([r, 0.0, 0.0], [0.0, v, 0.0], MU_EARTH)
            .expect("valid orbital geometry should have an anomaly");
        assert!(nu.abs() < 0.01 || (nu - std::f64::consts::TAU).abs() < 0.01);
    }

    #[test]
    fn true_anomaly_rejects_circular_orbit_instead_of_substituting_longitude() {
        let radius_km = 7_000.0;
        let circular_speed_km_s = (MU_EARTH / radius_km).sqrt();

        let error = true_anomaly_from_rv(
            [radius_km, 0.0, 0.0],
            [0.0, circular_speed_km_s, 0.0],
            MU_EARTH,
        )
        .expect_err("true anomaly must be undefined for a circular orbit");

        assert!(error.to_string().contains("undefined for a circular orbit"));
    }

    fn constant_state_provider(position: [f64; 3], velocity: [f64; 3]) -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::from([
                    position[0],
                    position[1],
                    position[2],
                    position[0] + velocity[0] * 60.0,
                    position[1] + velocity[1] * 60.0,
                    position[2] + velocity[2] * 60.0,
                ]),
                Arc::from([
                    velocity[0],
                    velocity[1],
                    velocity[2],
                    velocity[0],
                    velocity[1],
                    velocity[2],
                ]),
                Arc::from([0.0, 60.0]),
            )
            .expect("constant state provider should be valid"),
        )
    }

    #[test]
    fn orbital_event_frame_binds_body_state_and_gm_for_entire_search() {
        let earth_id = crate::mission::scenario::BodyRegistryKey::from_static("earth");
        let moon_id = crate::mission::scenario::BodyRegistryKey::from_static("moon");
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            earth_id.clone(),
            vec![
                (
                    moon_id,
                    constant_state_provider([7_000.0, 1_000.0, 0.0], [0.0; 3]),
                ),
                (
                    earth_id.clone(),
                    constant_state_provider([0.0; 3], [0.0; 3]),
                ),
            ],
        )
        .expect("two-body event environment should prepare");
        let expected_mu = environment
            .resolved_body(&earth_id)
            .expect("central body metadata should be present")
            .mu_km3_s2;

        let prepared = EventCondition::TrueAnomaly { angle_deg: 0.0 }
            .prepare(&environment)
            .expect("true-anomaly event should bind one complete frame");
        let PreparedEventConditionData::TrueAnomaly { frame, .. } = prepared.data() else {
            panic!("expected a prepared true-anomaly event");
        };
        assert_eq!(frame.body_id, earth_id);
        assert_eq!(frame.mu_km3_s2(), expected_mu);

        let state = [
            7_000.0,
            0.0,
            0.0,
            0.0,
            1.1 * (expected_mu / 7_000.0).sqrt(),
            0.0,
        ];
        assert_eq!(frame.state_at(&state, 0.0).unwrap(), [0.0; 6]);
        assert_eq!(frame.state_at(&state, 60.0).unwrap(), [0.0; 6]);
        let mut event = build_event_fn(&prepared);
        assert!((event.func)(0.0, &state).unwrap().abs() < 1.0e-12);
    }

    #[test]
    fn earth_moon_lunar_periapsis_uses_explicit_moon_frame() {
        let earth_id = crate::mission::scenario::BodyRegistryKey::from_static("earth");
        let moon_id = crate::mission::scenario::BodyRegistryKey::from_static("moon");
        let moon_position = [384_400.0, 10_000.0, 0.0];
        let moon_velocity = [0.0, 1.0, 0.0];
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            earth_id,
            vec![
                (
                    moon_id.clone(),
                    constant_state_provider(moon_position, moon_velocity),
                ),
                (
                    crate::mission::scenario::BodyRegistryKey::from_static("earth"),
                    constant_state_provider([0.0; 3], [0.0; 3]),
                ),
            ],
        )
        .expect("Earth-Moon event environment should prepare");
        let moon_at_event =
            std::array::from_fn::<_, 3, _>(|axis| moon_position[axis] + moon_velocity[axis] * 30.0);
        let state = [
            moon_at_event[0] + 1_800.0,
            moon_at_event[1],
            moon_at_event[2],
            moon_velocity[0],
            moon_velocity[1] + 1.6,
            moon_velocity[2],
        ];

        let lunar = EventCondition::Periapsis
            .about_body("moon")
            .expect("periapsis supports an explicit event body")
            .prepare(&environment)
            .expect("lunar periapsis frame should resolve");
        let central = EventCondition::Periapsis
            .prepare(&environment)
            .expect("central-body periapsis frame should resolve");
        let mut lunar_fn = build_event_fn(&lunar);
        let mut central_fn = build_event_fn(&central);

        assert!((lunar_fn.func)(30.0, &state).unwrap().abs() < 1.0e-12);
        assert!((central_fn.func)(30.0, &state).unwrap() > 0.01);
        let PreparedEventConditionData::Periapsis { frame } = lunar.data() else {
            panic!("expected lunar periapsis condition");
        };
        assert_eq!(&frame.body_id, &moon_id);
        assert_eq!(
            frame.mu_km3_s2(),
            environment
                .resolved_body(&moon_id)
                .expect("Moon metadata should be present")
                .mu_km3_s2
        );
    }

    #[test]
    fn undefined_orbital_event_geometry_is_error_and_never_a_root() {
        let mut apsis = PreparedEventConditionData::Periapsis {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
        }
        .build_fn();
        assert!((apsis.func)(0.0, &[0.0; 6]).is_err());

        let mut anomaly = PreparedEventConditionData::TrueAnomaly {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], MU_EARTH),
            target_rad: 0.0,
        }
        .build_fn();
        assert!((anomaly.func)(0.0, &[7_000.0, 0.0, 0.0, 1.0, 0.0, 0.0]).is_err());

        let mut closest = PreparedEventConditionData::ClosestApproach {
            body: PreparedBodyStateSource::Provider(constant_state_provider([0.0; 3], [0.0; 3])),
        }
        .build_fn();
        assert!((closest.func)(0.0, &[0.0; 6]).is_err());
    }

    // Architecture decision: Option wrapper removed from prepare_event_condition
    // and prepare_frame_resolver — the environment is now required at the type level.
    // Tests that verified Option::None rejection are no longer applicable.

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
            ResolvedDynamicsData::TwoBody { mu: earth_mu() },
            Some(earth),
            Vec::new(),
            Some(zero_body_provider()),
            Some(zero_body_provider()),
            None,
        );

        let prepared = EventCondition::EclipseEntry {
            occulting_body: EventBodyRef::Name("earth".into()),
            sun: EventBodyRef::Name("sun".into()),
        }
        .prepare(&environment)
        .expect("named sun should resolve through environment accessors");

        match prepared.data() {
            PreparedEventConditionData::EclipseEntry { .. } => {}
            _ => panic!("expected eclipse entry condition"),
        }

        let mut built = prepared.data().build_fn();
        let error = (built.func)(0.0, &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0])
            .expect_err("coincident Sun/body geometry must remain an event-evaluation error");
        assert!(error.to_string().contains("body-to-Sun"), "{error}");
    }

    #[test]
    fn orbital_event_requires_complete_declared_central_body_frame() {
        let earth = BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone();
        let environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: earth_mu() },
            Some(earth),
            Vec::new(),
            Some(zero_body_provider()),
            None,
            None,
        );

        let error = EventCondition::Periapsis
            .prepare(&environment)
            .expect_err("a named central body without ephemeris must not fall back");

        assert!(error.to_string().contains("declared central body 'earth'"));
    }

    #[test]
    fn orbital_event_central_frame_requires_explicit_central_body_declaration() {
        let earth_id = BodyRegistryKey::from_static("earth");
        let earth = BodyRegistry::default_solar_system()
            .get(earth_id.as_str())
            .expect("earth should exist in the default catalog")
            .clone();
        let environment = ProviderWorldWithoutCentralBody {
            body_id: earth_id.clone(),
            body: earth,
            provider: zero_body_provider(),
        };

        let bare_error = EventCondition::Periapsis
            .prepare(&environment)
            .expect_err("a sole registered body must not become an implicit central body");
        assert!(
            bare_error
                .to_string()
                .contains("requires an explicitly declared central body"),
            "{bare_error}"
        );

        let central_error = EventCondition::InOrbitalFrame {
            condition: Box::new(EventCondition::Periapsis),
            frame: OrbitalEventFrameRef::CentralBody,
        }
        .prepare(&environment)
        .expect_err("an explicit CentralBody reference still requires a declaration");
        assert!(
            central_error
                .to_string()
                .contains("requires an explicitly declared central body"),
            "{central_error}"
        );

        let explicit = EventCondition::Periapsis
            .about_body(earth_id.clone())
            .expect("periapsis supports an explicit event body")
            .prepare(&environment)
            .expect("an explicitly named prepared body should remain supported");
        let PreparedEventConditionData::Periapsis { frame } = explicit.data() else {
            panic!("expected a prepared periapsis condition");
        };
        assert_eq!(frame.body_id, earth_id);
    }

    // The former `build_fn_rejects_mismatched_event_condition_and_prepared_variant`
    // test asserted a `debug_assert_eq!` between the stored `EventCondition`
    // discriminant and the prepared variant. That duplicated discriminant (and
    // the release-invisible assertion guarding it) has been removed: `build_fn`
    // now lives on `PreparedEventConditionData`, so the two can no longer diverge.
}
