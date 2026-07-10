use native_core::{
    environment::bodies::BodyRegistryKey,
    mission::objectives::{
        AltitudeOrRadius, ArrivalType, BurnTimingHint, C3OrVinf, CircularizeLocation,
        DepartureDirection, ElementRepr, ElementTarget, EpochRef, ManeuverObjective,
        ObjectiveConstraints, ObjectiveTreeBudget, OrbitalElement, SolverStrategy, TimeWindow,
        TourLeg, WaitCondition,
    },
};
use pyo3::{
    exceptions::{PyTypeError, PyValueError},
    prelude::*,
    types::{PyAny, PyDict, PyList, PyListMethods},
};

use crate::types::dynamics::burn::PyEventTrigger;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn altitude_or_radius(target_km: f64, is_altitude: bool) -> AltitudeOrRadius {
    if is_altitude {
        AltitudeOrRadius::Altitude(target_km)
    } else {
        AltitudeOrRadius::Radius(target_km)
    }
}

fn body_registry_key(value: &str) -> PyResult<BodyRegistryKey> {
    BodyRegistryKey::new(value).map_err(|error| PyValueError::new_err(error.to_string()))
}

fn objective(inner: ManeuverObjective) -> PyResult<PyManeuverObjective> {
    Ok(PyManeuverObjective {
        inner: inner
            .validated()
            .map_err(|error| PyValueError::new_err(error.to_string()))?,
    })
}

fn tour_leg(inner: TourLeg) -> PyResult<PyTourLeg> {
    inner
        .validate()
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
    Ok(PyTourLeg { inner })
}

fn parse_circularize_location(at: Option<&str>) -> PyResult<CircularizeLocation> {
    match at.unwrap_or("optimal").to_ascii_lowercase().as_str() {
        "apoapsis" => Ok(CircularizeLocation::Apoapsis),
        "periapsis" => Ok(CircularizeLocation::Periapsis),
        "optimal" => Ok(CircularizeLocation::Optimal),
        other => Err(PyValueError::new_err(format!(
            "unknown circularize location '{other}'; expected 'optimal', 'apoapsis', or 'periapsis'"
        ))),
    }
}

fn parse_orbital_element(name: &str) -> PyResult<OrbitalElement> {
    match name.to_ascii_lowercase().as_str() {
        "semi_major_axis" | "sma" | "a" => Ok(OrbitalElement::SemiMajorAxis),
        "eccentricity" | "ecc" | "e" => Ok(OrbitalElement::Eccentricity),
        "inclination" | "inc" | "i" => Ok(OrbitalElement::Inclination),
        "raan" | "longitude_of_ascending_node" => Ok(OrbitalElement::Raan),
        "arg_periapsis" | "argp" | "aop" => Ok(OrbitalElement::ArgPeriapsis),
        "true_anomaly" | "ta" | "nu" => Ok(OrbitalElement::TrueAnomaly),
        "semi_latus_rectum" | "p" => Ok(OrbitalElement::SemiLatusRectum),
        "h" => Ok(OrbitalElement::H),
        "k" => Ok(OrbitalElement::K),
        // 'p' alone is ambiguous with semi_latus_rectum; require explicit equinoctial spelling.
        "p_equi" | "equinoctial_p" => Ok(OrbitalElement::P),
        "q" | "q_equi" | "equinoctial_q" => Ok(OrbitalElement::Q),
        other => Err(PyValueError::new_err(format!(
            "unknown orbital element '{other}'; expected one of \
             semi_major_axis, eccentricity, inclination, raan, arg_periapsis, true_anomaly, \
             semi_latus_rectum, h, k, p_equi, q"
        ))),
    }
}

fn parse_element_repr(value: Option<&str>) -> PyResult<ElementRepr> {
    match value.unwrap_or("keplerian").to_ascii_lowercase().as_str() {
        "keplerian" => Ok(ElementRepr::Keplerian),
        "equinoctial" => Ok(ElementRepr::Equinoctial),
        other => Err(PyValueError::new_err(format!(
            "unknown element representation '{other}'; expected 'keplerian' or 'equinoctial'"
        ))),
    }
}

fn build_element_targets(targets: &Bound<'_, PyAny>) -> PyResult<Vec<ElementTarget>> {
    let target_count = targets.len()?;
    ObjectiveTreeBudget::validate_element_target_count(target_count)
        .map_err(|error| PyValueError::new_err(error.to_string()))?;

    let mut parsed = Vec::with_capacity(target_count);
    for item in targets.try_iter()? {
        if parsed.len() == target_count {
            return Err(PyValueError::new_err(
                "element target sequence yielded more entries than its reported length",
            ));
        }
        let item = item?;
        let (name, value) = if let Ok(pair) = item.extract::<(String, f64)>() {
            pair
        } else if let Ok(dict) = item.cast::<PyDict>() {
            let name = dict
                .get_item("element")?
                .ok_or_else(|| {
                    PyValueError::new_err("element target dict must include an 'element' key")
                })?
                .extract::<String>()?;
            let value = dict
                .get_item("value")?
                .ok_or_else(|| {
                    PyValueError::new_err("element target dict must include a 'value' key")
                })?
                .extract::<f64>()?;
            (name, value)
        } else {
            return Err(PyTypeError::new_err(
                "element target entries must be (str, float) pairs or mappings with 'element' and 'value' keys",
            ));
        };
        parsed.push(
            ElementTarget::new(parse_orbital_element(&name)?, value)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
        );
    }
    if parsed.len() != target_count {
        return Err(PyValueError::new_err(format!(
            "element target sequence reported {target_count} entries but yielded {}",
            parsed.len()
        )));
    }
    Ok(parsed)
}

fn parse_epoch_ref(epoch_ref: Option<&str>, epoch: Option<f64>) -> PyResult<EpochRef> {
    match epoch_ref
        .unwrap_or("at_maneuver")
        .to_ascii_lowercase()
        .as_str()
    {
        "at_maneuver" => {
            if epoch.is_some() {
                return Err(PyValueError::new_err(
                    "epoch must be omitted when epoch_ref='at_maneuver'",
                ));
            }
            Ok(EpochRef::AtManeuver)
        }
        "fixed" => {
            let epoch = epoch
                .ok_or_else(|| PyValueError::new_err("epoch is required when epoch_ref='fixed'"))?;
            Ok(EpochRef::Fixed(epoch))
        }
        other => Err(PyValueError::new_err(format!(
            "unknown epoch_ref '{other}'; expected 'at_maneuver' or 'fixed'"
        ))),
    }
}

fn build_time_window(window: (f64, f64)) -> PyResult<TimeWindow> {
    let (earliest, latest) = window;
    TimeWindow::new(earliest, latest).map_err(|error| PyValueError::new_err(error.to_string()))
}

fn build_c3_or_vinf(c3: Option<f64>, vinf: Option<f64>) -> PyResult<C3OrVinf> {
    match (c3, vinf) {
        (Some(_), Some(_)) => Err(PyValueError::new_err("specify either c3 or vinf, not both")),
        (Some(c3), None) => {
            if c3 < 0.0 {
                return Err(PyValueError::new_err("c3 must be non-negative"));
            }
            Ok(C3OrVinf::C3(c3))
        }
        (None, Some(vinf)) => {
            if vinf < 0.0 {
                return Err(PyValueError::new_err("vinf must be non-negative"));
            }
            Ok(C3OrVinf::VInfinity(vinf))
        }
        (None, None) => Err(PyValueError::new_err("escape requires either c3 or vinf")),
    }
}

// ---------------------------------------------------------------------------
// PyTourLeg — supporting type for MultiBodyTour
// ---------------------------------------------------------------------------

#[pyclass(name = "PyTourLeg", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyTourLeg {
    pub(crate) inner: TourLeg,
}

#[pymethods]
impl PyTourLeg {
    #[staticmethod]
    fn flyby(body: &str, periapsis_km: f64, window: (f64, f64)) -> PyResult<Self> {
        if periapsis_km <= 0.0 {
            return Err(PyValueError::new_err("periapsis_km must be positive"));
        }
        tour_leg(TourLeg {
            body: body_registry_key(body)?,
            arrival: ArrivalType::Flyby { periapsis_km },
            window: build_time_window(window)?,
        })
    }

    #[staticmethod]
    fn rendezvous(body: &str, window: (f64, f64)) -> PyResult<Self> {
        tour_leg(TourLeg {
            body: body_registry_key(body)?,
            arrival: ArrivalType::Rendezvous,
            window: build_time_window(window)?,
        })
    }

    #[staticmethod]
    fn orbit_insertion(
        body: &str,
        target_orbit: &Bound<'_, PyAny>,
        window: (f64, f64),
    ) -> PyResult<Self> {
        tour_leg(TourLeg {
            body: body_registry_key(body)?,
            arrival: ArrivalType::OrbitInsertion {
                orbit: build_element_targets(target_orbit)?,
            },
            window: build_time_window(window)?,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "PyTourLeg(body={}, arrival={:?})",
            self.inner.body, self.inner.arrival
        )
    }
}

// ---------------------------------------------------------------------------
// PyManeuverObjective
// ---------------------------------------------------------------------------

#[pyclass(name = "PyManeuverObjective", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverObjective {
    pub(crate) inner: ManeuverObjective,
}

#[pymethods]
impl PyManeuverObjective {
    // -- Tier 1: Element targeting --------------------------------------------

    #[staticmethod]
    #[pyo3(signature = (target_km, *, is_altitude = false))]
    fn set_apoapsis(target_km: f64, is_altitude: bool) -> PyResult<Self> {
        objective(ManeuverObjective::SetApoapsis {
            target: altitude_or_radius(target_km, is_altitude),
        })
    }

    #[staticmethod]
    #[pyo3(signature = (target_km, *, is_altitude = false))]
    fn set_periapsis(target_km: f64, is_altitude: bool) -> PyResult<Self> {
        objective(ManeuverObjective::SetPeriapsis {
            target: altitude_or_radius(target_km, is_altitude),
        })
    }

    #[staticmethod]
    fn set_semi_major_axis(target_km: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetSemiMajorAxis { target_km })
    }

    #[staticmethod]
    fn set_eccentricity(target: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetEccentricity { target })
    }

    #[staticmethod]
    fn set_inclination(target_deg: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetInclination { target_deg })
    }

    #[staticmethod]
    fn set_raan(target_deg: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetRaan { target_deg })
    }

    #[staticmethod]
    fn set_arg_periapsis(target_deg: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetArgPeriapsis { target_deg })
    }

    #[staticmethod]
    fn set_period(target_seconds: f64) -> PyResult<Self> {
        objective(ManeuverObjective::SetPeriod { target_seconds })
    }

    #[staticmethod]
    #[pyo3(signature = (at = None))]
    fn circularize(at: Option<&str>) -> PyResult<Self> {
        objective(ManeuverObjective::Circularize {
            at: parse_circularize_location(at)?,
        })
    }

    #[staticmethod]
    #[pyo3(signature = (targets, *, repr = None))]
    fn target_orbit(targets: &Bound<'_, PyAny>, repr: Option<&str>) -> PyResult<Self> {
        objective(ManeuverObjective::TargetOrbit {
            targets: build_element_targets(targets)?,
            repr: parse_element_repr(repr)?,
        })
    }

    // -- Tier 2: Standard transfers -------------------------------------------

    #[staticmethod]
    #[pyo3(signature = (target_km, *, is_altitude = false))]
    fn hohmann_transfer(target_km: f64, is_altitude: bool) -> PyResult<Self> {
        objective(ManeuverObjective::HohmannTransfer {
            target: altitude_or_radius(target_km, is_altitude),
        })
    }

    #[staticmethod]
    #[pyo3(signature = (target_km, intermediate_km, *, is_altitude = false, intermediate_is_altitude = false))]
    fn bielliptic_transfer(
        target_km: f64,
        intermediate_km: f64,
        is_altitude: bool,
        intermediate_is_altitude: bool,
    ) -> PyResult<Self> {
        objective(ManeuverObjective::BiEllipticTransfer {
            target: altitude_or_radius(target_km, is_altitude),
            intermediate: altitude_or_radius(intermediate_km, intermediate_is_altitude),
        })
    }

    #[staticmethod]
    #[pyo3(signature = (target_phase_deg, *, n_revs = None))]
    fn phasing_maneuver(target_phase_deg: f64, n_revs: Option<u32>) -> PyResult<Self> {
        objective(ManeuverObjective::PhasingManeuver {
            target_phase_deg,
            n_revs,
        })
    }

    #[staticmethod]
    fn general_transfer(target_orbit: &Bound<'_, PyAny>) -> PyResult<Self> {
        objective(ManeuverObjective::GeneralTransfer {
            target_orbit: build_element_targets(target_orbit)?,
        })
    }

    // -- Tier 3: Body-relative ------------------------------------------------

    #[staticmethod]
    #[pyo3(signature = (body, element, *, epoch_ref = None, epoch = None))]
    fn match_element(
        body: &str,
        element: &str,
        epoch_ref: Option<&str>,
        epoch: Option<f64>,
    ) -> PyResult<Self> {
        objective(ManeuverObjective::MatchElement {
            body: body_registry_key(body)?,
            element: parse_orbital_element(element)?,
            epoch_ref: parse_epoch_ref(epoch_ref, epoch)?,
        })
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, epoch_ref = None, epoch = None))]
    fn match_plane(body: &str, epoch_ref: Option<&str>, epoch: Option<f64>) -> PyResult<Self> {
        objective(ManeuverObjective::MatchPlane {
            body: body_registry_key(body)?,
            epoch_ref: parse_epoch_ref(epoch_ref, epoch)?,
        })
    }

    #[staticmethod]
    #[pyo3(signature = (body, *, epoch_ref = None, epoch = None))]
    fn coplanar_transfer(
        body: &str,
        epoch_ref: Option<&str>,
        epoch: Option<f64>,
    ) -> PyResult<Self> {
        objective(ManeuverObjective::CoplanarTransfer {
            body: body_registry_key(body)?,
            epoch_ref: parse_epoch_ref(epoch_ref, epoch)?,
        })
    }

    #[staticmethod]
    fn rendezvous(body: &str, window: (f64, f64)) -> PyResult<Self> {
        objective(ManeuverObjective::Rendezvous {
            body: body_registry_key(body)?,
            window: build_time_window(window)?,
        })
    }

    #[staticmethod]
    fn flyby(body: &str, periapsis_km: f64, window: (f64, f64)) -> PyResult<Self> {
        if periapsis_km <= 0.0 {
            return Err(PyValueError::new_err("periapsis_km must be positive"));
        }
        objective(ManeuverObjective::Flyby {
            body: body_registry_key(body)?,
            periapsis_km,
            window: build_time_window(window)?,
        })
    }

    #[staticmethod]
    fn orbit_insertion(
        body: &str,
        target_orbit: &Bound<'_, PyAny>,
        window: (f64, f64),
    ) -> PyResult<Self> {
        objective(ManeuverObjective::OrbitInsertion {
            body: body_registry_key(body)?,
            target_orbit: build_element_targets(target_orbit)?,
            window: build_time_window(window)?,
        })
    }

    // -- Tier 4: Escape / Capture ---------------------------------------------

    #[staticmethod]
    #[pyo3(signature = (*, c3 = None, vinf = None, declination_deg = None, raan_deg = None))]
    fn escape(
        c3: Option<f64>,
        vinf: Option<f64>,
        declination_deg: Option<f64>,
        raan_deg: Option<f64>,
    ) -> PyResult<Self> {
        let direction = if declination_deg.is_some() || raan_deg.is_some() {
            Some(DepartureDirection {
                declination_deg,
                raan_deg,
            })
        } else {
            None
        };
        objective(ManeuverObjective::Escape {
            energy: build_c3_or_vinf(c3, vinf)?,
            direction,
        })
    }

    #[staticmethod]
    fn capture(body: &str, target_orbit: &Bound<'_, PyAny>) -> PyResult<Self> {
        objective(ManeuverObjective::Capture {
            body: body_registry_key(body)?,
            target_orbit: build_element_targets(target_orbit)?,
        })
    }

    // -- Conditions -----------------------------------------------------------

    #[staticmethod]
    #[pyo3(signature = (trigger, *, occurrence = 1))]
    fn wait_for_event(trigger: PyEventTrigger, occurrence: u32) -> PyResult<Self> {
        objective(ManeuverObjective::WaitFor {
            condition: WaitCondition::Event {
                event: trigger.to_core_condition()?,
                occurrence,
            },
        })
    }

    #[staticmethod]
    fn wait_for_duration(seconds: f64) -> PyResult<Self> {
        if !seconds.is_finite() || seconds < 0.0 {
            return Err(PyValueError::new_err(
                "wait_for_duration seconds must be finite and non-negative",
            ));
        }
        objective(ManeuverObjective::WaitFor {
            condition: WaitCondition::Duration(seconds),
        })
    }

    #[staticmethod]
    fn wait_for_epoch(epoch_seconds: f64) -> PyResult<Self> {
        if !epoch_seconds.is_finite() {
            return Err(PyValueError::new_err(
                "wait_for_epoch epoch_seconds must be finite",
            ));
        }
        objective(ManeuverObjective::WaitFor {
            condition: WaitCondition::Epoch(epoch_seconds),
        })
    }

    // -- Composite ------------------------------------------------------------

    #[staticmethod]
    fn sequence(objectives: &Bound<'_, PyList>) -> PyResult<Self> {
        let mut budget = ObjectiveTreeBudget::sequence_root(objectives.len())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        for item in objectives.iter() {
            let child = item.extract::<PyRef<'_, PyManeuverObjective>>()?;
            budget = budget
                .checked_add_sequence_child(&child.inner, SolverStrategy::Auto)
                .map_err(|error| PyValueError::new_err(error.to_string()))?;
        }
        let objectives = objectives
            .iter()
            .map(|item| {
                item.extract::<PyRef<'_, PyManeuverObjective>>()
                    .map(|objective| objective.inner.clone())
                    .map_err(PyErr::from)
            })
            .collect::<PyResult<Vec<_>>>()?;
        objective(ManeuverObjective::Sequence { objectives })
    }

    #[staticmethod]
    fn multi_body_tour(legs: &Bound<'_, PyList>) -> PyResult<Self> {
        let mut budget = ObjectiveTreeBudget::tour_root(legs.len())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        for item in legs.iter() {
            let leg = item.extract::<PyRef<'_, PyTourLeg>>()?;
            budget = budget
                .checked_add_tour_leg(&leg.inner, SolverStrategy::Auto)
                .map_err(|error| PyValueError::new_err(error.to_string()))?;
        }
        let legs = legs
            .iter()
            .map(|item| {
                item.extract::<PyRef<'_, PyTourLeg>>()
                    .map(|leg| leg.inner.clone())
                    .map_err(PyErr::from)
            })
            .collect::<PyResult<Vec<_>>>()?;
        objective(ManeuverObjective::MultiBodyTour { legs })
    }

    fn __repr__(&self) -> String {
        format!("PyManeuverObjective({:?})", self.inner)
    }
}

// ---------------------------------------------------------------------------
// PyObjectiveConstraints
// ---------------------------------------------------------------------------

#[pyclass(name = "PyObjectiveConstraints", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyObjectiveConstraints {
    pub(crate) inner: ObjectiveConstraints,
}

#[pymethods]
impl PyObjectiveConstraints {
    #[new]
    #[pyo3(signature = (
        max_burns = None,
        max_total_dv_km_s = None,
        primer_refine = false,
        time_window = None,
        burn_timing = None,
        burn_timing_event = None,
        burn_timing_near_epoch = None,
        burn_timing_near_epoch_tolerance_s = None,
        burn_timing_window = None,
    ))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        max_burns: Option<u32>,
        max_total_dv_km_s: Option<f64>,
        primer_refine: bool,
        time_window: Option<(f64, f64)>,
        burn_timing: Option<&str>,
        burn_timing_event: Option<PyEventTrigger>,
        burn_timing_near_epoch: Option<f64>,
        burn_timing_near_epoch_tolerance_s: Option<f64>,
        burn_timing_window: Option<(f64, f64)>,
    ) -> PyResult<Self> {
        let burn_timing = build_burn_timing(
            burn_timing,
            burn_timing_event,
            burn_timing_near_epoch,
            burn_timing_near_epoch_tolerance_s,
            burn_timing_window,
        )?;
        let time_window = match time_window {
            Some(window) => Some(build_time_window(window)?),
            None => None,
        };
        let inner = ObjectiveConstraints {
            max_burns,
            max_total_dv_km_s,
            time_window,
            burn_timing,
            primer_refine,
        }
        .validated()
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { inner })
    }

    fn __repr__(&self) -> String {
        format!(
            "PyObjectiveConstraints(max_burns={:?}, max_total_dv_km_s={:?}, primer_refine={}, \
             time_window={:?}, burn_timing={:?})",
            self.inner.max_burns,
            self.inner.max_total_dv_km_s,
            self.inner.primer_refine,
            self.inner.time_window,
            self.inner.burn_timing,
        )
    }
}

fn build_burn_timing(
    kind: Option<&str>,
    event: Option<PyEventTrigger>,
    near_epoch: Option<f64>,
    near_epoch_tolerance_s: Option<f64>,
    window: Option<(f64, f64)>,
) -> PyResult<BurnTimingHint> {
    match kind.unwrap_or("free").to_ascii_lowercase().as_str() {
        "free" => Ok(BurnTimingHint::Free),
        "at_event" => {
            let event = event.ok_or_else(|| {
                PyValueError::new_err("burn_timing='at_event' requires burn_timing_event")
            })?;
            Ok(BurnTimingHint::AtEvent(event.to_core_condition()?))
        }
        "near_epoch" => {
            let epoch = near_epoch.ok_or_else(|| {
                PyValueError::new_err("burn_timing='near_epoch' requires burn_timing_near_epoch")
            })?;
            let tolerance_s = near_epoch_tolerance_s.ok_or_else(|| {
                PyValueError::new_err(
                    "burn_timing='near_epoch' requires burn_timing_near_epoch_tolerance_s",
                )
            })?;
            if !tolerance_s.is_finite() || tolerance_s <= 0.0 {
                return Err(PyValueError::new_err(
                    "burn_timing_near_epoch_tolerance_s must be a positive finite value",
                ));
            }
            Ok(BurnTimingHint::NearEpoch { epoch, tolerance_s })
        }
        "within_window" => {
            let window = window.ok_or_else(|| {
                PyValueError::new_err("burn_timing='within_window' requires burn_timing_window")
            })?;
            Ok(BurnTimingHint::WithinWindow(build_time_window(window)?))
        }
        other => Err(PyValueError::new_err(format!(
            "unknown burn_timing '{other}'; expected 'free', 'at_event', 'near_epoch', or 'within_window'"
        ))),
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn python_objective_builders_delegate_to_core_invariants() {
        assert!(
            objective(ManeuverObjective::SetPeriod {
                target_seconds: -1.0,
            })
            .is_err()
        );
        assert!(
            objective(ManeuverObjective::WaitFor {
                condition: WaitCondition::Event {
                    event: native_core::dynamics::maneuvers::types::EventCondition::Periapsis,
                    occurrence: 0,
                },
            })
            .is_err()
        );
        assert!(
            objective(ManeuverObjective::Capture {
                body: BodyRegistryKey::from_static("mars"),
                target_orbit: vec![ElementTarget {
                    element: OrbitalElement::Eccentricity,
                    value: 1.0,
                }],
            })
            .is_err()
        );
        assert!(build_time_window((10.0, 10.0)).is_err());
    }

    #[test]
    fn python_target_builders_preflight_payload_length_before_extraction() {
        Python::initialize();
        Python::attach(|py| {
            let entries = (0..=native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS)
                .map(|_| ("eccentricity", 0.1))
                .collect::<Vec<_>>();
            let targets = PyList::new(py, entries).expect("target list should build");

            let error = PyManeuverObjective::target_orbit(targets.as_any(), None)
                .expect_err("oversized target list must fail at the Python boundary");
            assert!(error.to_string().contains("element-target count"));

            let error = PyTourLeg::orbit_insertion("mars", targets.as_any(), (0.0, 1.0))
                .expect_err("oversized tour insertion must fail at the Python boundary");
            assert!(error.to_string().contains("element-target count"));
        });
    }

    #[test]
    fn python_target_builders_accept_mapping_entries_without_facade_copy() {
        Python::initialize();
        Python::attach(|py| {
            let target = PyDict::new(py);
            target.set_item("element", "eccentricity").unwrap();
            target.set_item("value", 0.1).unwrap();
            let targets = PyList::new(py, [target]).expect("target list should build");

            let objective = PyManeuverObjective::target_orbit(targets.as_any(), None)
                .expect("mapping target should lower directly in the native adapter");
            let ManeuverObjective::TargetOrbit { targets, .. } = objective.inner else {
                panic!("target-orbit builder returned the wrong objective variant");
            };
            assert_eq!(targets.len(), 1);
            assert_eq!(targets[0].element, OrbitalElement::Eccentricity);
        });
    }

    #[test]
    fn python_sequence_aggregates_borrowed_child_budgets_before_cloning() {
        Python::initialize();
        Python::attach(|py| {
            let child = PyManeuverObjective {
                inner: ManeuverObjective::Sequence {
                    objectives: vec![
                        ManeuverObjective::SetPeriod {
                            target_seconds: 1.0,
                        };
                        native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES / 2
                    ],
                },
            };
            let child = Py::new(py, child).expect("child should enter Python");
            let children =
                PyList::new(py, [child.clone_ref(py), child]).expect("sequence list should build");

            let error = PyManeuverObjective::sequence(&children)
                .expect_err("shared child budgets must be aggregated before deep cloning");
            assert!(error.to_string().contains("objective tree node count"));
        });
    }
}
