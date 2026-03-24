use native_core::maneuvers::types::{
    BurnFrame as CoreBurnFrame, CrossingDirection, EventCondition as CoreEventCondition,
    EventTrigger as CoreEventTrigger, ImpulsiveBurnSpec,
};
use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnFrame {
    Inertial = 0,
    LVLH = 1,
    VNB = 2,
}

impl BurnFrame {
    pub(crate) fn to_core(self) -> CoreBurnFrame {
        match self {
            Self::Inertial => CoreBurnFrame::Inertial,
            Self::LVLH => CoreBurnFrame::Lvlh,
            Self::VNB => CoreBurnFrame::Vnb,
        }
    }
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventCondition {
    Periapsis = 0,
    Apoapsis = 1,
    AscendingNode = 2,
    DescendingNode = 3,
    TrueAnomaly = 4,
    Radius = 5,
    ClosestApproach = 6,
    SoiEntry = 7,
    SoiExit = 8,
    EclipseEntry = 9,
    EclipseExit = 10,
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct EventTrigger {
    pub(crate) trigger: CoreEventTrigger,
}

#[pymethods]
impl EventTrigger {
    #[new]
    #[pyo3(signature = (condition, occurrence=1, offset=0.0, threshold=None, direction="either", window=None, body_index=None, soi_radius_km=None, sun_index=None))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        condition: &str,
        occurrence: u32,
        offset: f64,
        threshold: Option<f64>,
        direction: &str,
        window: Option<[f64; 2]>,
        body_index: Option<usize>,
        soi_radius_km: Option<f64>,
        sun_index: Option<usize>,
    ) -> PyResult<Self> {
        let dir = match direction.to_ascii_lowercase().as_str() {
            "ascending" => CrossingDirection::Ascending,
            "descending" => CrossingDirection::Descending,
            _ => CrossingDirection::Either,
        };
        let cond = match condition.to_ascii_lowercase().as_str() {
            "periapsis" => CoreEventCondition::Periapsis,
            "apoapsis" => CoreEventCondition::Apoapsis,
            "ascending_node" => CoreEventCondition::AscendingNode,
            "descending_node" => CoreEventCondition::DescendingNode,
            "true_anomaly" => CoreEventCondition::TrueAnomaly {
                angle_deg: threshold.unwrap_or(0.0),
            },
            "radius" => CoreEventCondition::Radius {
                radius_km: threshold
                    .ok_or_else(|| PyValueError::new_err("radius event requires 'threshold'"))?,
                direction: dir,
            },
            "closest_approach" => CoreEventCondition::ClosestApproach {
                body_index: body_index.ok_or_else(|| {
                    PyValueError::new_err("closest_approach requires 'body_index'")
                })?,
            },
            "soi_entry" => CoreEventCondition::SoiEntry {
                body_index: body_index
                    .ok_or_else(|| PyValueError::new_err("soi_entry requires 'body_index'"))?,
                soi_radius_km: soi_radius_km
                    .ok_or_else(|| PyValueError::new_err("soi_entry requires 'soi_radius_km'"))?,
            },
            "soi_exit" => CoreEventCondition::SoiExit {
                body_index: body_index
                    .ok_or_else(|| PyValueError::new_err("soi_exit requires 'body_index'"))?,
                soi_radius_km: soi_radius_km
                    .ok_or_else(|| PyValueError::new_err("soi_exit requires 'soi_radius_km'"))?,
            },
            "eclipse_entry" => CoreEventCondition::EclipseEntry {
                occulting_body_index: body_index
                    .ok_or_else(|| PyValueError::new_err("eclipse_entry requires 'body_index'"))?,
                sun_index: sun_index.unwrap_or(0),
            },
            "eclipse_exit" => CoreEventCondition::EclipseExit {
                occulting_body_index: body_index
                    .ok_or_else(|| PyValueError::new_err("eclipse_exit requires 'body_index'"))?,
                sun_index: sun_index.unwrap_or(0),
            },
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown event condition '{other}'"
                )));
            }
        };
        Ok(Self {
            trigger: CoreEventTrigger {
                condition: cond,
                occurrence,
                window,
                offset,
            },
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "EventTrigger(condition={:?}, occurrence={})",
            self.trigger.condition, self.trigger.occurrence
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ImpulsiveBurn {
    pub(crate) spec: ImpulsiveBurnSpec,
}

#[pymethods]
impl ImpulsiveBurn {
    /// Create an epoch-triggered burn.
    #[staticmethod]
    #[pyo3(signature = (epoch, dv, frame=BurnFrame::Inertial, frame_origin=None, frame_body=None))]
    fn at_epoch(
        epoch: f64,
        dv: [f64; 3],
        frame: BurnFrame,
        frame_origin: Option<[f64; 6]>,
        frame_body: Option<String>,
    ) -> Self {
        let mut spec = ImpulsiveBurnSpec::with_frame(epoch, dv, frame.to_core());
        if let Some(origin) = frame_origin {
            spec.frame_origin = origin;
        }
        spec.frame_body = frame_body;
        Self { spec }
    }

    /// Create an event-triggered burn.
    #[staticmethod]
    #[pyo3(signature = (trigger, dv, frame=BurnFrame::Inertial, frame_origin=None, frame_body=None))]
    fn on_event(
        trigger: &EventTrigger,
        dv: [f64; 3],
        frame: BurnFrame,
        frame_origin: Option<[f64; 6]>,
        frame_body: Option<String>,
    ) -> Self {
        let mut spec =
            ImpulsiveBurnSpec::event_triggered(trigger.trigger.clone(), dv, frame.to_core());
        if let Some(origin) = frame_origin {
            spec.frame_origin = origin;
        }
        spec.frame_body = frame_body;
        Self { spec }
    }

    #[getter]
    fn delta_v(&self) -> [f64; 3] {
        self.spec.delta_v
    }

    #[getter]
    fn frame(&self) -> BurnFrame {
        match self.spec.frame {
            CoreBurnFrame::Inertial => BurnFrame::Inertial,
            CoreBurnFrame::Lvlh => BurnFrame::LVLH,
            CoreBurnFrame::Vnb => BurnFrame::VNB,
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "ImpulsiveBurn(dv={:?}, frame={:?})",
            self.spec.delta_v, self.spec.frame
        )
    }
}
