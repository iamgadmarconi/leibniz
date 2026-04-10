use native_core::maneuvers::types::{
    BurnFrame as CoreBurnFrame, BurnTrigger, CrossingDirection, EventBodyRef,
    EventCondition as CoreEventCondition, EventTrigger as CoreEventTrigger, FrameOriginRef,
    FrameReference, ImpulsiveBurnSpec,
};
use pyo3::{exceptions::PyValueError, prelude::*};

// ---------------------------------------------------------------------------
// BurnFrame (kept as-is for backward compatibility)
// ---------------------------------------------------------------------------

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnFrame {
    Inertial = 0,
    LVLH = 1,
    VNB = 2,
}

impl BurnFrame {
    #[expect(dead_code)]
    pub(crate) fn to_core(self) -> CoreBurnFrame {
        match self {
            Self::Inertial => CoreBurnFrame::Inertial,
            Self::LVLH => CoreBurnFrame::Lvlh,
            Self::VNB => CoreBurnFrame::Vnb,
        }
    }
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

// ---------------------------------------------------------------------------
// EventConditionKind (internal, not exposed to Python)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) enum EventConditionKind {
    Periapsis,
    Apoapsis,
    AscendingNode,
    DescendingNode,
    TrueAnomaly {
        angle_deg: f64,
    },
    Radius {
        radius_km: f64,
        direction: CrossingDirection,
    },
    ClosestApproach {
        body_name: String,
    },
    SoiEntry {
        body_name: String,
    },
    SoiExit {
        body_name: String,
    },
    EclipseEntry {
        body_name: String,
    },
    EclipseExit {
        body_name: String,
    },
}

// ---------------------------------------------------------------------------
// PyEventTrigger
// ---------------------------------------------------------------------------

#[pyclass(name = "PyEventTrigger", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyEventTrigger {
    pub(crate) kind: EventConditionKind,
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
            occurrence: occurrence.unwrap_or(1),
            offset: offset.unwrap_or(0.0),
            window,
        }
    }

    pub(crate) fn to_core_condition(&self) -> CoreEventCondition {
        match &self.kind {
            EventConditionKind::Periapsis => CoreEventCondition::Periapsis,
            EventConditionKind::Apoapsis => CoreEventCondition::Apoapsis,
            EventConditionKind::AscendingNode => CoreEventCondition::AscendingNode,
            EventConditionKind::DescendingNode => CoreEventCondition::DescendingNode,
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
            EventConditionKind::EclipseEntry { body_name } => CoreEventCondition::EclipseEntry {
                occulting_body: EventBodyRef::name(body_name.clone()),
                sun: EventBodyRef::name("sun"),
            },
            EventConditionKind::EclipseExit { body_name } => CoreEventCondition::EclipseExit {
                occulting_body: EventBodyRef::name(body_name.clone()),
                sun: EventBodyRef::name("sun"),
            },
        }
    }

    /// Convert to the core event trigger while preserving symbolic body references.
    pub(crate) fn to_core_trigger(&self) -> PyResult<CoreEventTrigger> {
        Ok(CoreEventTrigger {
            condition: self.to_core_condition(),
            occurrence: self.occurrence,
            window: self.window,
            offset: self.offset,
        })
    }
}

#[pymethods]
impl PyEventTrigger {
    #[staticmethod]
    #[pyo3(signature = (*, occurrence=None, offset=None, window=None))]
    pub(crate) fn periapsis(
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(EventConditionKind::Periapsis, occurrence, offset, window)
    }

    #[staticmethod]
    #[pyo3(signature = (*, occurrence=None, offset=None, window=None))]
    pub(crate) fn apoapsis(
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(EventConditionKind::Apoapsis, occurrence, offset, window)
    }

    #[staticmethod]
    #[pyo3(signature = (*, occurrence=None, offset=None, window=None))]
    pub(crate) fn ascending_node(
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::AscendingNode,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (*, occurrence=None, offset=None, window=None))]
    pub(crate) fn descending_node(
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::DescendingNode,
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (angle_deg, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn true_anomaly(
        angle_deg: f64,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::TrueAnomaly { angle_deg },
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (radius_km, *, direction="either", occurrence=None, offset=None, window=None))]
    pub(crate) fn radius(
        radius_km: f64,
        direction: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> PyResult<Self> {
        if radius_km <= 0.0 {
            return Err(PyValueError::new_err("radius_km must be positive"));
        }
        let dir = match direction.to_ascii_lowercase().as_str() {
            "ascending" => CrossingDirection::Ascending,
            "descending" => CrossingDirection::Descending,
            _ => CrossingDirection::Either,
        };
        Ok(Self::new_simple(
            EventConditionKind::Radius {
                radius_km,
                direction: dir,
            },
            occurrence,
            offset,
            window,
        ))
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn closest_approach(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::ClosestApproach {
                body_name: body.to_owned(),
            },
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn soi_entry(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::SoiEntry {
                body_name: body.to_owned(),
            },
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn soi_exit(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::SoiExit {
                body_name: body.to_owned(),
            },
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn eclipse_entry(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::EclipseEntry {
                body_name: body.to_owned(),
            },
            occurrence,
            offset,
            window,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, occurrence=None, offset=None, window=None))]
    pub(crate) fn eclipse_exit(
        body: &str,
        occurrence: Option<u32>,
        offset: Option<f64>,
        window: Option<[f64; 2]>,
    ) -> Self {
        Self::new_simple(
            EventConditionKind::EclipseExit {
                body_name: body.to_owned(),
            },
            occurrence,
            offset,
            window,
        )
    }

    fn __repr__(&self) -> String {
        let kind_name = match &self.kind {
            EventConditionKind::Periapsis => "Periapsis".to_owned(),
            EventConditionKind::Apoapsis => "Apoapsis".to_owned(),
            EventConditionKind::AscendingNode => "AscendingNode".to_owned(),
            EventConditionKind::DescendingNode => "DescendingNode".to_owned(),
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
            EventConditionKind::EclipseEntry { body_name } => {
                format!("EclipseEntry({body_name})")
            }
            EventConditionKind::EclipseExit { body_name } => {
                format!("EclipseExit({body_name})")
            }
        };
        if self.occurrence > 1 {
            format!(
                "PyEventTrigger({kind_name}, occurrence={})",
                self.occurrence
            )
        } else {
            format!("PyEventTrigger({kind_name})")
        }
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

    pub(crate) fn body_name(&self) -> Option<&str> {
        let BurnTrigger::Event(trigger) = &self.inner else {
            return None;
        };

        match &trigger.condition {
            CoreEventCondition::ClosestApproach { body }
            | CoreEventCondition::SoiEntry { body }
            | CoreEventCondition::SoiExit { body } => body_name_from_ref(body),
            CoreEventCondition::EclipseEntry { occulting_body, .. }
            | CoreEventCondition::EclipseExit { occulting_body, .. } => {
                body_name_from_ref(occulting_body)
            }
            _ => None,
        }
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

fn body_name_from_ref(body: &EventBodyRef) -> Option<&str> {
    match body {
        EventBodyRef::Name(name) => Some(name.as_str()),
        EventBodyRef::Index(_) => None,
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
        let parsed_origin = match frame_origin.map(|value| value.to_ascii_lowercase()) {
            Some(origin) if origin == "central_body" => {
                if body.is_some() {
                    return Err(PyValueError::new_err(
                        "body and frame_origin='central_body' are mutually exclusive",
                    ));
                }
                FrameOriginRef::CentralBody
            }
            Some(origin) if origin == "integration_origin" => {
                if body.is_some() {
                    return Err(PyValueError::new_err(
                        "body and frame_origin='integration_origin' are mutually exclusive",
                    ));
                }
                FrameOriginRef::IntegrationOrigin
            }
            Some(origin) if origin == "body" => FrameOriginRef::Body(
                body.map(str::to_owned)
                    .or_else(|| trigger.body_name().map(str::to_owned))
                    .ok_or_else(|| {
                        PyValueError::new_err(
                            "frame_origin='body' requires an explicit body or body-backed trigger",
                        )
                    })?,
            ),
            Some(other) => {
                return Err(PyValueError::new_err(format!(
                    "unknown frame_origin '{other}'; expected 'integration_origin', 'central_body', or 'body'"
                )));
            }
            None => match body {
                Some(body) => FrameOriginRef::Body(body.to_owned()),
                None => trigger
                    .body_name()
                    .map(|name| FrameOriginRef::Body(name.to_owned()))
                    .unwrap_or(FrameOriginRef::IntegrationOrigin),
            },
        };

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
    pub(crate) fn to_core_spec(&self) -> PyResult<ImpulsiveBurnSpec> {
        Ok(ImpulsiveBurnSpec {
            trigger: self.trigger.to_core(),
            delta_v: self.dv,
            frame: FrameReference::new(self.frame, self.frame_origin.clone()),
        })
    }
}

#[cfg(test)]
mod tests {
    use native_core::maneuvers::types::{
        BurnTrigger, EventBodyRef, EventCondition as CoreEventCondition,
    };

    use super::*;

    #[test]
    fn to_core_spec_preserves_named_frame_origin_without_body_lookup() {
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "vnb",
            PyBurnTrigger::epoch(120.0).expect("epoch trigger should build"),
            Some("moon"),
            None,
        )
        .expect("burn should build");

        let spec = burn
            .to_core_spec()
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
    fn to_core_spec_preserves_central_body_frame_origin() {
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "vnb",
            PyBurnTrigger::epoch(120.0).expect("epoch trigger should build"),
            None,
            Some("central_body"),
        )
        .expect("burn should build");

        let spec = burn.to_core_spec().expect("burn should convert");

        assert_eq!(spec.frame.origin, FrameOriginRef::CentralBody);
    }

    #[test]
    fn to_core_spec_preserves_symbolic_event_body_refs() {
        let trigger = PyEventTrigger::closest_approach("moon", None, None, None);
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "lvlh",
            PyBurnTrigger::event(trigger).expect("event trigger should build"),
            None,
            None,
        )
        .expect("event-triggered burn should build");

        let spec = burn
            .to_core_spec()
            .expect("event-trigger conversion should preserve symbolic body refs");

        assert_eq!(spec.frame.origin, FrameOriginRef::Body("moon".into()));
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
        let trigger = PyEventTrigger::soi_entry("moon", None, None, None);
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
}
