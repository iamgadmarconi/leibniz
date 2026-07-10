use native_core::{
    dynamics::maneuvers::types::{
        BurnFrame as CoreBurnFrame, BurnTrigger, CrossingDirection, EventBodyRef,
        EventCondition as CoreEventCondition, EventTrigger as CoreEventTrigger, FrameOriginRef,
        FrameReference, ImpulsiveBurnSpec, OrbitalEventFrameRef,
    },
    environment::bodies::BodyRegistryKey,
};
use pyo3::{exceptions::PyValueError, prelude::*};

// ---------------------------------------------------------------------------
// BurnFrame
// ---------------------------------------------------------------------------

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
// Variant names are part of the public Python API; keep the flight-dynamics
// acronym spellings (LVLH, VNB) rather than the clippy-preferred casing.
#[expect(
    clippy::upper_case_acronyms,
    reason = "The Python API preserves the canonical SOI domain acronym in this exported enum variant."
)]
pub enum BurnFrame {
    Inertial = 0,
    LVLH = 1,
    VNB = 2,
}

// ---------------------------------------------------------------------------
// Frame string parsing
// ---------------------------------------------------------------------------

pub(crate) fn parse_frame(s: &str) -> PyResult<CoreBurnFrame> {
    match s.to_ascii_lowercase().as_str() {
        "inertial" => Ok(CoreBurnFrame::Inertial),
        "lvlh" | "rsw" => Ok(CoreBurnFrame::Lvlh),
        "vnb" => Ok(CoreBurnFrame::Vnb),
        other => Err(PyValueError::new_err(format!(
            "unknown burn frame '{other}'; expected 'inertial', 'lvlh'/'rsw', or 'vnb'"
        ))),
    }
}

pub(crate) fn parse_frame_origin(
    body: Option<&str>,
    frame_origin: Option<&str>,
) -> PyResult<FrameOriginRef> {
    match frame_origin.map(|value| value.to_ascii_lowercase()) {
        Some(origin) if origin == "central_body" => {
            if body.is_some() {
                return Err(PyValueError::new_err(
                    "body and frame_origin='central_body' are mutually exclusive",
                ));
            }
            Ok(FrameOriginRef::CentralBody)
        }
        Some(origin) if origin == "integration_origin" => {
            if body.is_some() {
                return Err(PyValueError::new_err(
                    "body and frame_origin='integration_origin' are mutually exclusive",
                ));
            }
            Ok(FrameOriginRef::IntegrationOrigin)
        }
        Some(origin) if origin == "body" => {
            let body = body.ok_or_else(|| {
                PyValueError::new_err("frame_origin='body' requires an explicit body")
            })?;
            Ok(FrameOriginRef::Body(BodyRegistryKey::new(body).map_err(
                |error| PyValueError::new_err(error.to_string()),
            )?))
        }
        Some(other) => Err(PyValueError::new_err(format!(
            "unknown frame_origin '{other}'; expected 'integration_origin', 'central_body', or 'body'"
        ))),
        None => Ok(match body {
            Some(body) => FrameOriginRef::Body(
                BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            ),
            None => FrameOriginRef::IntegrationOrigin,
        }),
    }
}

// ---------------------------------------------------------------------------
// EventConditionKind (internal, not exposed to Python)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) enum EventConditionKind {
    Periapsis,
    Apoapsis,
    AscendingNode,
    DescendingNode,
    PlaneCrossing {
        normal: [f64; 3],
    },
    TrueAnomaly {
        angle_deg: f64,
    },
    Radius {
        radius_km: f64,
        direction: CrossingDirection,
    },
    ClosestApproach {
        body_name: BodyRegistryKey,
    },
    SoiEntry {
        body_name: BodyRegistryKey,
    },
    SoiExit {
        body_name: BodyRegistryKey,
    },
    EclipseEntry {
        occulting_body_name: BodyRegistryKey,
        sun_name: BodyRegistryKey,
    },
    EclipseExit {
        occulting_body_name: BodyRegistryKey,
        sun_name: BodyRegistryKey,
    },
}

// ---------------------------------------------------------------------------
// PyEventTrigger
// ---------------------------------------------------------------------------

#[pyclass(name = "PyEventTrigger", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyEventTrigger {
    pub(crate) kind: EventConditionKind,
    pub(crate) orbital_frame: OrbitalEventFrameRef,
    pub(crate) occurrence: u32,
    pub(crate) offset: f64,
    pub(crate) window: Option<[f64; 2]>,
}

impl PyEventTrigger {
    /// Shared helper for simple (no extra data) factory constructors.
    fn new_simple(
        kind: EventConditionKind,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self {
            kind,
            orbital_frame: OrbitalEventFrameRef::CentralBody,
            occurrence: occurrence.unwrap_or(1),
            offset: offset.unwrap_or(0.0),
            window,
        }
    }

    fn new_orbital(
        kind: EventConditionKind,
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        let mut trigger = Self::new_simple(kind, occurrence, offset, window);
        if let Some(body) = body {
            trigger.orbital_frame = OrbitalEventFrameRef::body(
                BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            );
        }
        Ok(trigger)
    }

    pub(crate) fn to_core_condition(&self) -> PyResult<CoreEventCondition> {
        let condition = match &self.kind {
            EventConditionKind::Periapsis => CoreEventCondition::Periapsis,
            EventConditionKind::Apoapsis => CoreEventCondition::Apoapsis,
            EventConditionKind::AscendingNode => CoreEventCondition::AscendingNode,
            EventConditionKind::DescendingNode => CoreEventCondition::DescendingNode,
            EventConditionKind::PlaneCrossing { normal } => {
                CoreEventCondition::PlaneCrossing { normal: *normal }
            }
            EventConditionKind::TrueAnomaly { angle_deg } => CoreEventCondition::TrueAnomaly {
                angle_deg: *angle_deg,
            },
            EventConditionKind::Radius {
                radius_km,
                direction,
            } => CoreEventCondition::Radius {
                radius_km: *radius_km,
                direction: *direction,
            },
            EventConditionKind::ClosestApproach { body_name } => {
                CoreEventCondition::ClosestApproach {
                    body: EventBodyRef::name(body_name.clone()),
                }
            }
            EventConditionKind::SoiEntry { body_name } => CoreEventCondition::SoiEntry {
                body: EventBodyRef::name(body_name.clone()),
            },
            EventConditionKind::SoiExit { body_name } => CoreEventCondition::SoiExit {
                body: EventBodyRef::name(body_name.clone()),
            },
            EventConditionKind::EclipseEntry {
                occulting_body_name,
                sun_name,
            } => CoreEventCondition::EclipseEntry {
                occulting_body: EventBodyRef::name(occulting_body_name.clone()),
                sun: EventBodyRef::name(sun_name.clone()),
            },
            EventConditionKind::EclipseExit {
                occulting_body_name,
                sun_name,
            } => CoreEventCondition::EclipseExit {
                occulting_body: EventBodyRef::name(occulting_body_name.clone()),
                sun: EventBodyRef::name(sun_name.clone()),
            },
        };
        match &self.kind {
            EventConditionKind::Periapsis
            | EventConditionKind::Apoapsis
            | EventConditionKind::AscendingNode
            | EventConditionKind::DescendingNode
            | EventConditionKind::PlaneCrossing { .. }
            | EventConditionKind::TrueAnomaly { .. }
            | EventConditionKind::Radius { .. } => condition
                .in_orbital_frame(self.orbital_frame.clone())
                .map_err(|error| PyValueError::new_err(error.to_string())),
            EventConditionKind::ClosestApproach { .. }
            | EventConditionKind::SoiEntry { .. }
            | EventConditionKind::SoiExit { .. }
            | EventConditionKind::EclipseEntry { .. }
            | EventConditionKind::EclipseExit { .. } => Ok(condition),
        }
    }

    /// Convert to the core event trigger while preserving symbolic body references.
    pub(crate) fn to_core_trigger(&self) -> PyResult<CoreEventTrigger> {
        Ok(CoreEventTrigger {
            condition: self.to_core_condition()?,
            occurrence: self.occurrence,
            window: self.window,
            offset: self.offset,
        })
    }
}

#[pymethods]
impl PyEventTrigger {
    #[staticmethod]
    #[pyo3(signature = (*, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn periapsis(
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Self::new_orbital(
            EventConditionKind::Periapsis,
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (*, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn apoapsis(
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Self::new_orbital(
            EventConditionKind::Apoapsis,
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (*, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn ascending_node(
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Self::new_orbital(
            EventConditionKind::AscendingNode,
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (*, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn descending_node(
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Self::new_orbital(
            EventConditionKind::DescendingNode,
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (normal, *, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn plane_crossing(
        normal: [f64; 3],
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        let norm_squared: f64 = normal.iter().map(|component| component * component).sum();
        if normal.iter().any(|component| !component.is_finite())
            || !norm_squared.is_finite()
            || norm_squared <= 0.0
        {
            return Err(PyValueError::new_err(
                "plane-crossing normal must be finite and non-zero",
            ));
        }
        Self::new_orbital(
            EventConditionKind::PlaneCrossing { normal },
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (angle_deg, *, body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn true_anomaly(
        angle_deg: f64,
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Self::new_orbital(
            EventConditionKind::TrueAnomaly { angle_deg },
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (radius_km, *, direction="either", body=None, occurrence=None, offset=None, window=None))]
    pub(crate) fn radius(
        radius_km: f64,
        direction: &str,
        body: Option<&str>,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        if radius_km <= 0.0 {
            return Err(PyValueError::new_err("radius_km must be positive"));
        }
        let dir = match direction.to_ascii_lowercase().as_str() {
            "either" => CrossingDirection::Either,
            "ascending" => CrossingDirection::Ascending,
            "descending" => CrossingDirection::Descending,
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown direction '{other}'; expected 'either', 'ascending', or 'descending'"
                )));
            }
        };
        Self::new_orbital(
            EventConditionKind::Radius {
                radius_km,
                direction: dir,
            },
            body,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn closest_approach(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Ok(Self::new_simple(
            EventConditionKind::ClosestApproach {
                body_name: BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            },
            occurrence,
            offset,
            window,
        ))
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn soi_entry(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Ok(Self::new_simple(
            EventConditionKind::SoiEntry {
                body_name: BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            },
            occurrence,
            offset,
            window,
        ))
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn soi_exit(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Ok(Self::new_simple(
            EventConditionKind::SoiExit {
                body_name: BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            },
            occurrence,
            offset,
            window,
        ))
    }

    #[staticmethod]
    #[pyo3(signature = (body, sun, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn eclipse_entry(
        body: &str,
        sun: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Ok(Self::new_simple(
            EventConditionKind::EclipseEntry {
                occulting_body_name: BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
                sun_name: BodyRegistryKey::new(sun)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            },
            occurrence,
            offset,
            window,
        ))
    }

    #[staticmethod]
    #[pyo3(signature = (body, sun, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn eclipse_exit(
        body: &str,
        sun: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        Ok(Self::new_simple(
            EventConditionKind::EclipseExit {
                occulting_body_name: BodyRegistryKey::new(body)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
                sun_name: BodyRegistryKey::new(sun)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            },
            occurrence,
            offset,
            window,
        ))
    }

    fn __repr__(&self) -> String {
        let kind_name = match &self.kind {
            EventConditionKind::Periapsis => "Periapsis".to_owned(),
            EventConditionKind::Apoapsis => "Apoapsis".to_owned(),
            EventConditionKind::AscendingNode => "AscendingNode".to_owned(),
            EventConditionKind::DescendingNode => "DescendingNode".to_owned(),
            EventConditionKind::PlaneCrossing { normal } => {
                format!("PlaneCrossing({normal:?})")
            }
            EventConditionKind::TrueAnomaly { angle_deg } => {
                format!("TrueAnomaly({angle_deg})")
            }
            EventConditionKind::Radius { radius_km, .. } => {
                format!("Radius({radius_km} km)")
            }
            EventConditionKind::ClosestApproach { body_name } => {
                format!("ClosestApproach({body_name})")
            }
            EventConditionKind::SoiEntry { body_name, .. } => {
                format!("SoiEntry({body_name})")
            }
            EventConditionKind::SoiExit { body_name, .. } => {
                format!("SoiExit({body_name})")
            }
            EventConditionKind::EclipseEntry {
                occulting_body_name,
                sun_name,
            } => {
                format!("EclipseEntry({occulting_body_name}, sun={sun_name})")
            }
            EventConditionKind::EclipseExit {
                occulting_body_name,
                sun_name,
            } => {
                format!("EclipseExit({occulting_body_name}, sun={sun_name})")
            }
        };
        let mut details = kind_name;
        if let OrbitalEventFrameRef::Body(body) = &self.orbital_frame {
            match body {
                EventBodyRef::Index(index) => details.push_str(&format!(", body_index={index}")),
                EventBodyRef::Name(name) => details.push_str(&format!(", body={name}")),
            }
        }
        if self.occurrence > 1 {
            details.push_str(&format!(", occurrence={}", self.occurrence));
        }
        format!("PyEventTrigger({details})")
    }
}

// ---------------------------------------------------------------------------
// PyBurnTrigger
// ---------------------------------------------------------------------------

#[pyclass(name = "PyBurnTrigger", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyBurnTrigger {
    pub(crate) inner: BurnTrigger,
}

impl PyBurnTrigger {
    pub(crate) fn to_core(&self) -> BurnTrigger {
        self.inner.clone()
    }
}

#[pymethods]
impl PyBurnTrigger {
    #[staticmethod]
    pub(crate) fn epoch(epoch: f64) -> PyResult<Self> {
        if !epoch.is_finite() || epoch < 0.0 {
            return Err(PyValueError::new_err(
                "epoch must be finite and non-negative",
            ));
        }
        Ok(Self {
            inner: BurnTrigger::Epoch(epoch),
        })
    }

    #[staticmethod]
    pub(crate) fn event(trigger: PyEventTrigger) -> PyResult<Self> {
        Ok(Self {
            inner: BurnTrigger::Event(trigger.to_core_trigger()?),
        })
    }

    #[getter]
    fn kind(&self) -> &'static str {
        match &self.inner {
            BurnTrigger::Epoch(_) => "epoch",
            BurnTrigger::Event(_) => "event",
        }
    }

    fn __repr__(&self) -> String {
        match &self.inner {
            BurnTrigger::Epoch(epoch) => format!("PyBurnTrigger(epoch={epoch})"),
            BurnTrigger::Event(trigger) => format!(
                "PyBurnTrigger(event=occurrence:{} offset:{})",
                trigger.occurrence, trigger.offset
            ),
        }
    }
}

// ---------------------------------------------------------------------------
// PyImpulsiveBurn
// ---------------------------------------------------------------------------

#[pyclass(name = "PyImpulsiveBurn", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyImpulsiveBurn {
    pub(crate) dv: [f64; 3],
    pub(crate) frame: CoreBurnFrame,
    pub(crate) trigger: PyBurnTrigger,
    pub(crate) frame_origin: FrameOriginRef,
}

#[pymethods]
impl PyImpulsiveBurn {
    #[new]
    #[pyo3(signature = (dv, frame, trigger, *, body=None, frame_origin=None))]
    pub(crate) fn new(
        dv: [f64; 3],
        frame: &str,
        trigger: PyBurnTrigger,
        body: Option<&str>,
        frame_origin: Option<&str>,
    ) -> PyResult<Self> {
        let parsed_frame = parse_frame(frame)?;
        let parsed_origin = parse_frame_origin(body, frame_origin)?;

        Ok(Self {
            dv,
            frame: parsed_frame,
            trigger,
            frame_origin: parsed_origin,
        })
    }

    #[getter]
    fn delta_v(&self) -> [f64; 3] {
        self.dv
    }

    #[getter]
    fn frame(&self) -> BurnFrame {
        match self.frame {
            CoreBurnFrame::Inertial => BurnFrame::Inertial,
            CoreBurnFrame::Lvlh => BurnFrame::LVLH,
            CoreBurnFrame::Vnb => BurnFrame::VNB,
        }
    }

    fn __repr__(&self) -> String {
        format!("PyImpulsiveBurn(dv={:?}, frame={:?})", self.dv, self.frame)
    }
}

impl PyImpulsiveBurn {
    /// Convert to the core `ImpulsiveBurnSpec`.
    pub(crate) fn to_core(&self) -> PyResult<ImpulsiveBurnSpec> {
        Ok(ImpulsiveBurnSpec {
            trigger: self.trigger.to_core(),
            delta_v: self.dv,
            frame: FrameReference::new(self.frame, self.frame_origin.clone()),
        })
    }
}

#[cfg(test)]
mod tests {
    use native_core::dynamics::maneuvers::types::{
        BurnTrigger, EventBodyRef, EventCondition as CoreEventCondition, OrbitalEventFrameRef,
    };

    use super::*;

    #[test]
    fn to_core_preserves_named_frame_origin_without_body_lookup() {
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "vnb",
            PyBurnTrigger::epoch(120.0).expect("epoch trigger should build"),
            Some("moon"),
            None,
        )
        .expect("burn should build");

        let spec = burn
            .to_core()
            .expect("frame-origin conversion should not need body_names");

        assert_eq!(spec.frame.basis, CoreBurnFrame::Vnb);
        assert_eq!(spec.frame.origin, FrameOriginRef::Body("moon".into()));
        assert_eq!(spec.epoch(), Some(120.0));
        assert!(
            !format!("{spec:?}").contains("resolved_epoch"),
            "binding DTO round-trip must not leak runtime-only maneuver state"
        );
    }

    #[test]
    fn to_core_preserves_central_body_frame_origin() {
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "vnb",
            PyBurnTrigger::epoch(120.0).expect("epoch trigger should build"),
            None,
            Some("central_body"),
        )
        .expect("burn should build");

        let spec = burn.to_core().expect("burn should convert");

        assert_eq!(spec.frame.origin, FrameOriginRef::CentralBody);
    }

    #[test]
    fn to_core_preserves_symbolic_event_body_refs() {
        let trigger = PyEventTrigger::closest_approach("moon", None, None, None)
            .expect("closest-approach trigger should build");
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "lvlh",
            PyBurnTrigger::event(trigger).expect("event trigger should build"),
            None,
            None,
        )
        .expect("event-triggered burn should build");

        let spec = burn
            .to_core()
            .expect("event-trigger conversion should preserve symbolic body refs");

        assert_eq!(spec.frame.origin, FrameOriginRef::IntegrationOrigin);
        assert!(spec.epoch().is_none());
        match spec.trigger {
            BurnTrigger::Event(event) => match event.condition {
                CoreEventCondition::ClosestApproach { body } => {
                    assert_eq!(body, EventBodyRef::Name("moon".into()));
                }
                other => panic!("expected closest-approach trigger, got {other:?}"),
            },
            other => panic!("expected event trigger, got {other:?}"),
        }
    }

    #[test]
    fn soi_trigger_to_core_preserves_symbolic_body_without_context() {
        let trigger =
            PyEventTrigger::soi_entry("moon", None, None, None).expect("SOI trigger should build");
        let core = trigger
            .to_core_trigger()
            .expect("symbolic SOI trigger should convert without context");

        match core.condition {
            CoreEventCondition::SoiEntry { body } => {
                assert_eq!(body, EventBodyRef::Name("moon".into()));
            }
            other => panic!("expected symbolic SOI entry trigger, got {other:?}"),
        }
    }

    #[test]
    fn radius_trigger_rejects_unknown_direction_strings() {
        let err = PyEventTrigger::radius(7000.0, "sideways", None, None, None, None)
            .expect_err("unknown radius directions should fail");

        assert!(err.to_string().contains("direction"));
    }

    #[test]
    fn plane_crossing_trigger_validates_and_preserves_normal() {
        assert!(PyEventTrigger::plane_crossing([0.0; 3], None, None, None, None).is_err());
        let trigger = PyEventTrigger::plane_crossing([0.0, 2.0, 0.0], None, None, None, None)
            .expect("finite non-zero plane normal should build");
        match trigger
            .to_core_condition()
            .expect("plane crossing should lower")
        {
            CoreEventCondition::PlaneCrossing { normal } => {
                assert_eq!(normal, [0.0, 2.0, 0.0]);
            }
            other => panic!("expected plane-crossing event, got {other:?}"),
        }
    }

    #[test]
    fn orbital_trigger_preserves_explicit_noncentral_body_frame() {
        let trigger = PyEventTrigger::periapsis(Some("moon"), None, None, None)
            .expect("named lunar periapsis should build");
        let condition = trigger
            .to_core_condition()
            .expect("named lunar periapsis should lower");

        match condition {
            CoreEventCondition::InOrbitalFrame { condition, frame } => {
                assert_eq!(*condition, CoreEventCondition::Periapsis);
                assert_eq!(
                    frame,
                    OrbitalEventFrameRef::Body(EventBodyRef::Name("moon".into()))
                );
            }
            other => panic!("expected explicit orbital event frame, got {other:?}"),
        }
    }

    #[test]
    fn eclipse_trigger_to_core_preserves_explicit_sun_reference() {
        let trigger = PyEventTrigger::eclipse_entry("moon", "sun", None, None, None)
            .expect("eclipse trigger should build");
        let core = trigger
            .to_core_trigger()
            .expect("eclipse trigger should preserve explicit symbolic body refs");

        match core.condition {
            CoreEventCondition::EclipseEntry {
                occulting_body,
                sun,
            } => {
                assert_eq!(occulting_body, EventBodyRef::Name("moon".into()));
                assert_eq!(sun, EventBodyRef::Name("sun".into()));
            }
            other => panic!("expected eclipse-entry trigger, got {other:?}"),
        }
    }

    #[test]
    fn event_triggered_burn_requires_explicit_body_when_frame_origin_requests_body() {
        let trigger = PyEventTrigger::closest_approach("moon", None, None, None)
            .expect("closest-approach trigger should build");
        let err = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "lvlh",
            PyBurnTrigger::event(trigger).expect("event trigger should build"),
            None,
            Some("body"),
        )
        .expect_err("frame_origin='body' should require an explicit body");

        assert!(err.to_string().contains("explicit body"));
    }
}
