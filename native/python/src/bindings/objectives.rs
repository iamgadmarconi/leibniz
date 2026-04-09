use std::sync::Arc;

use native_core::{
    integrators::{IntegratorConfig, IntegratorMethod},
    maneuvers::{CrossingDirection, EventBodyRef, EventCondition, ImpulsiveBurnSpec},
    objectives::{ObjectivePlanner, types::*},
    transfers::mga::BodyEphemerisTable,
};
/// PyO3 bindings for objective-based maneuver planning.
use pyo3::exceptions::PyValueError;
use pyo3::{
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::{
    bindings::py_errors::to_py_err,
    types::{objectives::ObjectivePlanResult, result::ObjectiveRecipeInfo},
};

// ---------------------------------------------------------------------------
// Parsing helpers
// ---------------------------------------------------------------------------

fn get_str<'py>(dict: &Bound<'py, PyDict>, key: &str) -> PyResult<String> {
    let val = dict
        .get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("missing key: {key}")))?;
    if val.is_none() {
        return Err(PyValueError::new_err(format!("'{key}' is None")));
    }
    val.extract::<String>()
}

fn get_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<f64> {
    let val = dict
        .get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("missing key: {key}")))?;
    if val.is_none() {
        return Err(PyValueError::new_err(format!("'{key}' is None")));
    }
    val.extract::<f64>()
}

fn get_f64_or(dict: &Bound<'_, PyDict>, key: &str, default: f64) -> PyResult<f64> {
    match dict.get_item(key)? {
        Some(v) if !v.is_none() => v.extract::<f64>(),
        _ => Ok(default),
    }
}

fn get_opt_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<f64>> {
    match dict.get_item(key)? {
        Some(v) if !v.is_none() => Ok(Some(v.extract::<f64>()?)),
        _ => Ok(None),
    }
}

fn get_opt_u32(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<u32>> {
    match dict.get_item(key)? {
        Some(v) if !v.is_none() => Ok(Some(v.extract::<u32>()?)),
        _ => Ok(None),
    }
}

fn get_state(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<[f64; 6]> {
    let list = dict
        .get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("missing key: {key}")))?;
    let vals: Vec<f64> = list.extract()?;
    if vals.len() != 6 {
        return Err(PyValueError::new_err(format!(
            "{key} must have exactly 6 elements"
        )));
    }
    Ok([vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]])
}

fn parse_altitude_or_radius(dict: &Bound<'_, PyDict>) -> PyResult<AltitudeOrRadius> {
    let is_altitude = match dict.get_item("is_altitude")? {
        Some(v) if !v.is_none() => v.extract::<bool>().unwrap_or(false),
        _ => false,
    };
    let value = get_f64(dict, "target_km")?;
    Ok(if is_altitude {
        AltitudeOrRadius::Altitude(value)
    } else {
        AltitudeOrRadius::Radius(value)
    })
}

fn parse_time_window(dict: &Bound<'_, PyDict>) -> PyResult<TimeWindow> {
    Ok(TimeWindow {
        earliest: get_f64(dict, "earliest")?,
        latest: get_f64(dict, "latest")?,
    })
}

fn parse_element_target(dict: &Bound<'_, PyDict>) -> PyResult<ElementTarget> {
    let elem_str = get_str(dict, "element")?;
    let element = parse_orbital_element(&elem_str)?;
    let value = get_f64(dict, "value")?;
    // Frontend sends angular elements in degrees; domain expects radians.
    let value = match element {
        OrbitalElement::Inclination
        | OrbitalElement::Raan
        | OrbitalElement::ArgPeriapsis
        | OrbitalElement::TrueAnomaly => value.to_radians(),
        _ => value,
    };
    Ok(ElementTarget { element, value })
}

fn parse_orbital_element(s: &str) -> PyResult<OrbitalElement> {
    match s {
        "semi_major_axis" | "a" => Ok(OrbitalElement::SemiMajorAxis),
        "eccentricity" | "e" => Ok(OrbitalElement::Eccentricity),
        "inclination" | "i" => Ok(OrbitalElement::Inclination),
        "raan" => Ok(OrbitalElement::Raan),
        "arg_periapsis" | "aop" => Ok(OrbitalElement::ArgPeriapsis),
        "true_anomaly" | "ta" => Ok(OrbitalElement::TrueAnomaly),
        "semi_latus_rectum" | "p" => Ok(OrbitalElement::SemiLatusRectum),
        "h" => Ok(OrbitalElement::H),
        "k" => Ok(OrbitalElement::K),
        "p_equinoctial" => Ok(OrbitalElement::P),
        "q" => Ok(OrbitalElement::Q),
        _ => Err(PyValueError::new_err(format!(
            "unknown orbital element: {s}"
        ))),
    }
}

fn parse_element_targets(list: &Bound<'_, PyList>) -> PyResult<Vec<ElementTarget>> {
    let mut targets = Vec::new();
    for item in list.iter() {
        let d = item.cast::<PyDict>()?;
        targets.push(parse_element_target(d)?);
    }
    Ok(targets)
}

fn parse_epoch_ref(dict: &Bound<'_, PyDict>) -> PyResult<EpochRef> {
    match dict.get_item("epoch_ref")? {
        Some(v) if !v.is_none() => {
            let s: String = v.extract()?;
            if s == "at_maneuver" {
                Ok(EpochRef::AtManeuver)
            } else {
                Ok(EpochRef::Fixed(s.parse::<f64>().map_err(|_| {
                    PyValueError::new_err("epoch_ref must be 'at_maneuver' or a float")
                })?))
            }
        }
        _ => Ok(EpochRef::AtManeuver),
    }
}

fn parse_wait_condition(dict: &Bound<'_, PyDict>) -> PyResult<WaitCondition> {
    let cond_str = get_str(dict, "condition")?;
    match cond_str.as_str() {
        "duration" => {
            let seconds = get_f64(dict, "seconds")?;
            Ok(WaitCondition::Duration(seconds))
        }
        "epoch" => {
            let seconds = get_f64(dict, "seconds")?;
            Ok(WaitCondition::Epoch(seconds))
        }
        _ => {
            let occurrence = get_opt_u32(dict, "occurrence")?.unwrap_or(1);
            let event = parse_event_condition(&cond_str, dict)?;
            Ok(WaitCondition::Event { event, occurrence })
        }
    }
}

fn parse_event_condition(cond: &str, dict: &Bound<'_, PyDict>) -> PyResult<EventCondition> {
    match cond {
        "periapsis" => Ok(EventCondition::Periapsis),
        "apoapsis" => Ok(EventCondition::Apoapsis),
        "ascending_node" => Ok(EventCondition::AscendingNode),
        "descending_node" => Ok(EventCondition::DescendingNode),
        "true_anomaly" => {
            let angle = get_f64(dict, "threshold")?;
            Ok(EventCondition::TrueAnomaly { angle_deg: angle })
        }
        "radius" => {
            let radius = get_f64(dict, "threshold")?;
            let dir_str = dict
                .get_item("direction")?
                .map(|v| v.extract::<String>().unwrap_or_default())
                .unwrap_or_default();
            let direction = match dir_str.as_str() {
                "ascending" => CrossingDirection::Ascending,
                "descending" => CrossingDirection::Descending,
                _ => CrossingDirection::Either,
            };
            Ok(EventCondition::Radius {
                radius_km: radius,
                direction,
            })
        }
        "closest_approach" => {
            let idx = get_opt_u32(dict, "body_index")?.unwrap_or(0) as usize;
            Ok(EventCondition::ClosestApproach {
                body: EventBodyRef::index(idx),
            })
        }
        "soi_entry" => {
            let idx = get_opt_u32(dict, "body_index")?.unwrap_or(0) as usize;
            let soi_r = get_f64(dict, "soi_radius_km")?;
            Ok(EventCondition::SoiEntry {
                body: EventBodyRef::index(idx),
                soi_radius_km: soi_r,
            })
        }
        "soi_exit" => {
            let idx = get_opt_u32(dict, "body_index")?.unwrap_or(0) as usize;
            let soi_r = get_f64(dict, "soi_radius_km")?;
            Ok(EventCondition::SoiExit {
                body: EventBodyRef::index(idx),
                soi_radius_km: soi_r,
            })
        }
        "eclipse_entry" => {
            let occ = get_opt_u32(dict, "body_index")?.unwrap_or(0) as usize;
            let sun = get_opt_u32(dict, "sun_index")?.unwrap_or(0) as usize;
            Ok(EventCondition::EclipseEntry {
                occulting_body: EventBodyRef::index(occ),
                sun: EventBodyRef::index(sun),
            })
        }
        "eclipse_exit" => {
            let occ = get_opt_u32(dict, "body_index")?.unwrap_or(0) as usize;
            let sun = get_opt_u32(dict, "sun_index")?.unwrap_or(0) as usize;
            Ok(EventCondition::EclipseExit {
                occulting_body: EventBodyRef::index(occ),
                sun: EventBodyRef::index(sun),
            })
        }
        other => Err(PyValueError::new_err(format!(
            "unknown wait condition: {other}"
        ))),
    }
}

// ---------------------------------------------------------------------------
// Parse ManeuverObjective from Python dict
// ---------------------------------------------------------------------------

fn parse_objective(dict: &Bound<'_, PyDict>) -> PyResult<ManeuverObjective> {
    let obj_type = get_str(dict, "type")?;
    match obj_type.as_str() {
        "set_apoapsis" => Ok(ManeuverObjective::SetApoapsis {
            target: parse_altitude_or_radius(dict)?,
        }),
        "set_periapsis" => Ok(ManeuverObjective::SetPeriapsis {
            target: parse_altitude_or_radius(dict)?,
        }),
        "set_semi_major_axis" => Ok(ManeuverObjective::SetSemiMajorAxis {
            target_km: get_f64(dict, "target_km")?,
        }),
        "set_eccentricity" => Ok(ManeuverObjective::SetEccentricity {
            target: get_f64(dict, "target")?,
        }),
        "set_inclination" => Ok(ManeuverObjective::SetInclination {
            target_deg: get_f64(dict, "target_deg")?,
        }),
        "set_raan" => Ok(ManeuverObjective::SetRaan {
            target_deg: get_f64(dict, "target_deg")?,
        }),
        "set_arg_periapsis" => Ok(ManeuverObjective::SetArgPeriapsis {
            target_deg: get_f64(dict, "target_deg")?,
        }),
        "set_period" => Ok(ManeuverObjective::SetPeriod {
            target_seconds: get_f64(dict, "target_seconds")?,
        }),
        "circularize" => {
            let at_str = dict
                .get_item("at")?
                .map(|v| v.extract::<String>().unwrap_or_default())
                .unwrap_or_default();
            let at = match at_str.as_str() {
                "apoapsis" => CircularizeLocation::Apoapsis,
                "periapsis" => CircularizeLocation::Periapsis,
                _ => CircularizeLocation::Optimal,
            };
            Ok(ManeuverObjective::Circularize { at })
        }
        "target_orbit" => {
            let targets_list = dict
                .get_item("targets")?
                .ok_or_else(|| PyValueError::new_err("missing 'targets'"))?;
            let targets = parse_element_targets(targets_list.cast::<PyList>()?)?;
            let repr_str = dict
                .get_item("repr")?
                .map(|v| v.extract::<String>().unwrap_or_default())
                .unwrap_or_default();
            let repr = if repr_str == "equinoctial" {
                ElementRepr::Equinoctial
            } else {
                ElementRepr::Keplerian
            };
            Ok(ManeuverObjective::TargetOrbit { targets, repr })
        }
        "hohmann_transfer" => Ok(ManeuverObjective::HohmannTransfer {
            target: parse_altitude_or_radius(dict)?,
        }),
        "bielliptic_transfer" => {
            let target = parse_altitude_or_radius(dict)?;
            let is_alt = dict
                .get_item("intermediate_is_altitude")?
                .map(|v| v.extract::<bool>().unwrap_or(true))
                .unwrap_or(true);
            let int_val = get_f64(dict, "intermediate_km")?;
            let intermediate = if is_alt {
                AltitudeOrRadius::Altitude(int_val)
            } else {
                AltitudeOrRadius::Radius(int_val)
            };
            Ok(ManeuverObjective::BiEllipticTransfer {
                target,
                intermediate,
            })
        }
        "phasing_maneuver" => Ok(ManeuverObjective::PhasingManeuver {
            target_phase_deg: get_f64(dict, "target_phase_deg")?,
            n_revs: get_opt_u32(dict, "n_revs")?,
        }),
        "general_transfer" => {
            let targets_list = dict
                .get_item("target_orbit")?
                .ok_or_else(|| PyValueError::new_err("missing 'target_orbit'"))?;
            let target_orbit = parse_element_targets(targets_list.cast::<PyList>()?)?;
            Ok(ManeuverObjective::GeneralTransfer { target_orbit })
        }
        "match_element" => Ok(ManeuverObjective::MatchElement {
            body: get_str(dict, "body")?,
            element: parse_orbital_element(&get_str(dict, "element_name")?)?,
            epoch_ref: parse_epoch_ref(dict)?,
        }),
        "match_plane" => Ok(ManeuverObjective::MatchPlane {
            body: get_str(dict, "body")?,
            epoch_ref: parse_epoch_ref(dict)?,
        }),
        "coplanar_transfer" => Ok(ManeuverObjective::CoplanarTransfer {
            body: get_str(dict, "body")?,
            epoch_ref: parse_epoch_ref(dict)?,
        }),
        "rendezvous" => {
            let window_dict = dict
                .get_item("window")?
                .ok_or_else(|| PyValueError::new_err("missing 'window'"))?;
            Ok(ManeuverObjective::Rendezvous {
                body: get_str(dict, "body")?,
                window: parse_time_window(window_dict.cast::<PyDict>()?)?,
            })
        }
        "flyby" => {
            let window_dict = dict
                .get_item("window")?
                .ok_or_else(|| PyValueError::new_err("missing 'window'"))?;
            Ok(ManeuverObjective::Flyby {
                body: get_str(dict, "body")?,
                periapsis_km: get_f64(dict, "periapsis_km")?,
                window: parse_time_window(window_dict.cast::<PyDict>()?)?,
            })
        }
        "orbit_insertion" => {
            let window_dict = dict
                .get_item("window")?
                .ok_or_else(|| PyValueError::new_err("missing 'window'"))?;
            let targets_list = dict
                .get_item("target_orbit")?
                .ok_or_else(|| PyValueError::new_err("missing 'target_orbit'"))?;
            Ok(ManeuverObjective::OrbitInsertion {
                body: get_str(dict, "body")?,
                target_orbit: parse_element_targets(targets_list.cast::<PyList>()?)?,
                window: parse_time_window(window_dict.cast::<PyDict>()?)?,
            })
        }
        "escape" => {
            let energy_type = dict
                .get_item("energy_type")?
                .map(|v| v.extract::<String>().unwrap_or_default())
                .unwrap_or_else(|| "c3".into());
            let energy_val = get_f64(dict, "energy_value")?;
            let energy = if energy_type == "vinf" {
                C3OrVinf::VInfinity(energy_val)
            } else {
                C3OrVinf::C3(energy_val)
            };
            let direction = match (
                get_opt_f64(dict, "declination_deg")?,
                get_opt_f64(dict, "raan_deg")?,
            ) {
                (None, None) => None,
                (dec, ra) => Some(DepartureDirection {
                    declination_deg: dec,
                    raan_deg: ra,
                }),
            };
            Ok(ManeuverObjective::Escape { energy, direction })
        }
        "capture" => {
            let targets_list = dict
                .get_item("target_orbit")?
                .ok_or_else(|| PyValueError::new_err("missing 'target_orbit'"))?;
            Ok(ManeuverObjective::Capture {
                target_orbit: parse_element_targets(targets_list.cast::<PyList>()?)?,
            })
        }
        "wait_for" => {
            let condition = parse_wait_condition(dict)?;
            Ok(ManeuverObjective::WaitFor { condition })
        }
        "sequence" => {
            let objectives_list = dict
                .get_item("objectives")?
                .ok_or_else(|| PyValueError::new_err("missing 'objectives'"))?
                .cast::<PyList>()?
                .clone();
            let mut objectives = Vec::new();
            for item in objectives_list.iter() {
                objectives.push(parse_objective(item.cast::<PyDict>()?)?);
            }
            Ok(ManeuverObjective::Sequence { objectives })
        }
        other => Err(PyValueError::new_err(format!(
            "unknown objective type: {other}"
        ))),
    }
}

// ---------------------------------------------------------------------------
// Parse context, constraints, strategy
// ---------------------------------------------------------------------------

fn parse_context(dict: &Bound<'_, PyDict>) -> PyResult<PlanningContext> {
    let state = get_state(dict, "state")?;
    let epoch = get_f64(dict, "epoch")?;
    let mu = get_f64(dict, "mu")?;

    let dynamics_str = dict
        .get_item("dynamics_mode")?
        .map(|v| v.extract::<String>().unwrap_or_default())
        .unwrap_or_else(|| "two_body".into());
    let dynamics_mode = match dynamics_str.as_str() {
        "cr3bp" => DynamicsMode::Cr3bp {
            mu_star: get_opt_f64(dict, "mu_star")?.unwrap_or(0.0),
        },
        "n_body" | "nbody" => DynamicsMode::NBody,
        _ => DynamicsMode::TwoBody { mu },
    };

    let integrator = IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 0,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: f64::INFINITY,
        min_step: 1.0e-15,
        max_steps: 100_000,
    };

    let central_body_radius = get_opt_f64(dict, "central_body_radius")?;

    // Parse body ephemerides if provided
    let body_ephemerides = match dict.get_item("body_ephemerides")? {
        Some(list) if !list.is_none() => {
            let py_list = list.cast::<PyList>()?;
            let mut tables = Vec::new();
            for item in py_list.iter() {
                let d = item.cast::<PyDict>()?;
                tables.push(parse_body_ephemeris(d)?);
            }
            Some(Arc::new(tables))
        }
        _ => None,
    };

    Ok(PlanningContext {
        state,
        epoch,
        mu,
        dynamics_mode,
        integrator,
        body_ephemerides,
        central_body_radius,
    })
}

fn parse_body_ephemeris(dict: &Bound<'_, PyDict>) -> PyResult<BodyEphemerisTable> {
    Ok(BodyEphemerisTable {
        body_id: get_str(dict, "body_id")?,
        mu: get_f64(dict, "mu")?,
        radius_km: get_f64(dict, "radius_km")?,
        min_flyby_altitude_km: get_opt_f64(dict, "min_flyby_altitude_km")?.unwrap_or(200.0),
        times: dict
            .get_item("times")?
            .ok_or_else(|| PyValueError::new_err("missing 'times'"))?
            .extract::<Vec<f64>>()?,
        positions: dict
            .get_item("positions")?
            .ok_or_else(|| PyValueError::new_err("missing 'positions'"))?
            .extract::<Vec<f64>>()?,
        velocities: dict
            .get_item("velocities")?
            .ok_or_else(|| PyValueError::new_err("missing 'velocities'"))?
            .extract::<Vec<f64>>()?,
    })
}

fn parse_constraints(dict: &Bound<'_, PyDict>) -> PyResult<ObjectiveConstraints> {
    let primer_refine = match dict.get_item("primer_refine")? {
        Some(v) if !v.is_none() => v.extract::<bool>().unwrap_or(false),
        _ => false,
    };
    Ok(ObjectiveConstraints {
        max_burns: get_opt_u32(dict, "max_burns")?,
        max_total_dv_km_s: get_opt_f64(dict, "max_total_dv_km_s")?,
        time_window: match dict.get_item("time_window")? {
            Some(v) if !v.is_none() => Some(parse_time_window(v.cast::<PyDict>()?)?),
            _ => None,
        },
        burn_timing: BurnTimingHint::Free,
        primer_refine,
    })
}

fn parse_strategy(s: &str) -> SolverStrategy {
    match s {
        "analytical" => SolverStrategy::Analytical,
        "local" => SolverStrategy::Local,
        "global" => SolverStrategy::Global,
        "hybrid" => SolverStrategy::Hybrid,
        _ => SolverStrategy::Auto,
    }
}

/// Parse optional prior burns from the context dict.
/// These are existing maneuvers that should be applied before planning.
fn parse_prior_burns(context: &Bound<'_, PyDict>) -> PyResult<Vec<ImpulsiveBurnSpec>> {
    let list = match context.get_item("prior_burns")? {
        Some(v) if !v.is_none() => v.cast::<PyList>()?.clone(),
        _ => return Ok(vec![]),
    };

    let mut burns = Vec::new();
    for item in list.iter() {
        let d = item.cast::<PyDict>()?;
        let epoch = get_f64_or(d, "epoch", 0.0)?;
        let dv_list: Vec<f64> = d
            .get_item("delta_v")?
            .ok_or_else(|| PyValueError::new_err("prior burn missing 'delta_v'"))?
            .extract()?;
        if dv_list.len() != 3 {
            return Err(PyValueError::new_err(
                "prior burn delta_v must have 3 elements",
            ));
        }
        burns.push(ImpulsiveBurnSpec::new(
            epoch,
            [dv_list[0], dv_list[1], dv_list[2]],
        ));
    }
    Ok(burns)
}

// ---------------------------------------------------------------------------
// Python-facing functions
// ---------------------------------------------------------------------------

#[pyfunction]
fn plan_objective(
    py: Python<'_>,
    objective: &Bound<'_, PyDict>,
    context: &Bound<'_, PyDict>,
    constraints: &Bound<'_, PyDict>,
    strategy: &str,
) -> PyResult<ObjectivePlanResult> {
    let obj = parse_objective(objective)?;
    let mut ctx = parse_context(context)?;
    let cons = parse_constraints(constraints)?;
    let strat = parse_strategy(strategy);

    // Advance context through prior burns if provided
    let prior_burns = parse_prior_burns(context)?;
    if !prior_burns.is_empty() {
        ctx.advance_through_burns(&prior_burns);
    }

    let result = py
        .detach(move || ObjectivePlanner::new().plan(&obj, &cons, strat, &ctx))
        .map_err(to_py_err)?;

    Ok(ObjectivePlanResult::from_core(&result))
}

#[pyfunction]
fn list_available_recipes(
    py: Python<'_>,
    objective: &Bound<'_, PyDict>,
    context: &Bound<'_, PyDict>,
) -> PyResult<Py<PyAny>> {
    let obj = parse_objective(objective)?;
    let ctx = parse_context(context)?;

    let service = ObjectivePlanner::new();
    let recipes = service.list_available(&obj, &ctx);

    let out: Vec<ObjectiveRecipeInfo> = recipes
        .iter()
        .map(|info| ObjectiveRecipeInfo {
            name: info.name.clone(),
            description: info.description.clone(),
            score: info.score,
        })
        .collect();

    Ok(out.into_pyobject(py)?.into_any().unbind())
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(plan_objective, m)?)?;
    m.add_function(wrap_pyfunction!(list_available_recipes, m)?)?;
    Ok(())
}
