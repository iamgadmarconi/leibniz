use native_core::mission::objectives::types::{
    AltitudeOrRadius, BurnTimingHint, CircularizeLocation, ManeuverObjective, ObjectiveConstraints,
    SolverStrategy,
};
use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(name = "PyManeuverObjective", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverObjective {
    pub(crate) inner: ManeuverObjective,
}

#[pymethods]
impl PyManeuverObjective {
    #[staticmethod]
    #[pyo3(signature = (target_km, is_altitude = false))]
    fn set_apoapsis(target_km: f64, is_altitude: bool) -> Self {
        Self {
            inner: ManeuverObjective::SetApoapsis {
                target: if is_altitude {
                    AltitudeOrRadius::Altitude(target_km)
                } else {
                    AltitudeOrRadius::Radius(target_km)
                },
            },
        }
    }

    #[staticmethod]
    #[pyo3(signature = (target_km, is_altitude = false))]
    fn set_periapsis(target_km: f64, is_altitude: bool) -> Self {
        Self {
            inner: ManeuverObjective::SetPeriapsis {
                target: if is_altitude {
                    AltitudeOrRadius::Altitude(target_km)
                } else {
                    AltitudeOrRadius::Radius(target_km)
                },
            },
        }
    }

    #[staticmethod]
    #[pyo3(signature = (at = None))]
    fn circularize(at: Option<&str>) -> PyResult<Self> {
        let at = match at.unwrap_or("optimal").to_ascii_lowercase().as_str() {
            "apoapsis" => CircularizeLocation::Apoapsis,
            "periapsis" => CircularizeLocation::Periapsis,
            "optimal" => CircularizeLocation::Optimal,
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown circularize location '{other}'"
                )));
            }
        };

        Ok(Self {
            inner: ManeuverObjective::Circularize { at },
        })
    }

    #[staticmethod]
    fn sequence(objectives: Vec<PyManeuverObjective>) -> Self {
        Self {
            inner: ManeuverObjective::Sequence {
                objectives: objectives
                    .into_iter()
                    .map(|objective| objective.inner)
                    .collect(),
            },
        }
    }

    fn __repr__(&self) -> String {
        format!("PyManeuverObjective({:?})", self.inner)
    }
}

#[pyclass(name = "PyObjectiveConstraints", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyObjectiveConstraints {
    pub(crate) inner: ObjectiveConstraints,
}

#[pymethods]
impl PyObjectiveConstraints {
    #[new]
    #[pyo3(signature = (max_burns = None, max_total_dv_km_s = None, primer_refine = false))]
    fn new(max_burns: Option<u32>, max_total_dv_km_s: Option<f64>, primer_refine: bool) -> Self {
        Self {
            inner: ObjectiveConstraints {
                max_burns,
                max_total_dv_km_s,
                time_window: None,
                burn_timing: BurnTimingHint::Free,
                primer_refine,
            },
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "PyObjectiveConstraints(max_burns={:?}, max_total_dv_km_s={:?}, primer_refine={})",
            self.inner.max_burns, self.inner.max_total_dv_km_s, self.inner.primer_refine
        )
    }
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PySolverStrategy {
    Auto = 0,
    Analytical = 1,
    Local = 2,
    Global = 3,
    Hybrid = 4,
}

impl PySolverStrategy {
    pub(crate) fn to_core(self) -> SolverStrategy {
        match self {
            Self::Auto => SolverStrategy::Auto,
            Self::Analytical => SolverStrategy::Analytical,
            Self::Local => SolverStrategy::Local,
            Self::Global => SolverStrategy::Global,
            Self::Hybrid => SolverStrategy::Hybrid,
        }
    }
}
