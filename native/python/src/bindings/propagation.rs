use numpy::PyReadonlyArray1;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::common::{
    PyIntegrateReturn, PyIntegrateReturnWithDiag, extract_params, pack_result,
    pack_result_with_diag, to_py_err,
};
use crate::bindings::propagation_inputs::{
    make_integrator_config, parse_jit_request, parse_native_request, parse_nbody_request,
};
use crate::bindings::py_arrays::read_vec1_bounded;
use native_core::dynamics;
use native_core::jit;
use native_core::maneuvers::event_conditions::EventContext;
use native_core::maneuvers::sequence::{propagate_with_maneuvers, propagate_with_maneuvers_ctx};
use native_core::maneuvers::types::{
    BurnFrame, BurnTrigger, CrossingDirection, EventCondition, EventTrigger, ImpulsiveBurnSpec,
};
use native_core::propagation::{DiagnosticsOptions, EventOptions, PropagationService};

const DEFAULT_MAX_STEPS: usize = native_core::propagation::MAX_INTEGRATOR_STEPS;
const DEFAULT_DIAG_MAX_POINTS: usize = native_core::propagation::DEFAULT_ACCEL_DIAGNOSTIC_POINTS;

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = DEFAULT_MAX_STEPS,
    order = 4,
    perturbations = None,
    sun_positions_flat = None,
    sun_sample_times = None,
    central_body_positions_flat = None,
    central_body_sample_times = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
    return_accel_diagnostics = false,
    diag_max_points = DEFAULT_DIAG_MAX_POINTS,
))]
fn integrate_native<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    perturbations: Option<&Bound<'py, PyList>>,
    sun_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    central_body_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let request = parse_native_request(
        model_id,
        params,
        y0,
        t_eval,
        method,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        order,
        perturbations,
        sun_positions_flat,
        sun_sample_times,
        central_body_positions_flat,
        central_body_sample_times,
        rot_matrices_flat,
        rot_sample_times,
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
        DiagnosticsOptions {
            return_accel_diagnostics,
            max_points: diag_max_points,
        },
    )?;
    let result = PropagationService::run(request).map_err(to_py_err)?;
    pack_result_with_diag(py, result.result, result.accel_diagnostics)
}

#[pyfunction]
#[pyo3(signature = (
    equations,
    constants,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = DEFAULT_MAX_STEPS,
    order = 4,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
))]
fn integrate_jit<'py>(
    py: Python<'py>,
    equations: Vec<String>,
    constants: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PyIntegrateReturn<'py>> {
    let request = parse_jit_request(
        equations,
        constants,
        y0,
        t_eval,
        method,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        order,
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    )?;
    let result = PropagationService::run(request).map_err(to_py_err)?;
    pack_result(py, result.result)
}

#[pyfunction]
#[pyo3(signature = (
    body_mus,
    body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = DEFAULT_MAX_STEPS,
    order = 4,
    perturbations = None,
    sun_body_index = None,
    central_body_index = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
    return_accel_diagnostics = false,
    diag_max_points = DEFAULT_DIAG_MAX_POINTS,
))]
fn integrate_nbody<'py>(
    py: Python<'py>,
    body_mus: PyReadonlyArray1<'py, f64>,
    body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    perturbations: Option<&Bound<'py, PyList>>,
    sun_body_index: Option<usize>,
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let request = parse_nbody_request(
        body_mus,
        body_positions_flat,
        sample_times,
        n_bodies,
        y0,
        t_eval,
        method,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        order,
        perturbations,
        sun_body_index,
        central_body_index,
        rot_matrices_flat,
        rot_sample_times,
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
        DiagnosticsOptions {
            return_accel_diagnostics,
            max_points: diag_max_points,
        },
    )?;
    let result = PropagationService::run(request).map_err(to_py_err)?;
    pack_result_with_diag(py, result.result, result.accel_diagnostics)
}

#[pyfunction]
#[pyo3(signature = ())]
fn list_models<'py>(py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
    let models = dynamics::list_models();
    let list = PyList::empty(py);
    for m in &models {
        let dict = PyDict::new(py);
        dict.set_item("id", m.id.as_str())?;
        dict.set_item("name", m.display_name)?;
        dict.set_item("dim", m.dim)?;
        dict.set_item("params", PyList::new(py, m.param_names)?)?;
        dict.set_item("states", PyList::new(py, m.state_names)?)?;
        dict.set_item("description", m.description)?;
        dict.set_item("input_kind", m.input_kind.as_str())?;
        list.append(dict)?;
    }
    Ok(list)
}

#[pyfunction]
#[pyo3(signature = (equations, constants))]
fn validate_equations(equations: Vec<String>, constants: &Bound<'_, PyDict>) -> PyResult<bool> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    jit::JitSystem::compile(&expr_refs, &const_map).map_err(to_py_err)?;
    Ok(true)
}

fn parse_burns(burns: &Bound<'_, PyList>) -> PyResult<(Vec<ImpulsiveBurnSpec>, bool)> {
    let mut out = Vec::with_capacity(burns.len());
    let mut has_event_triggers = false;
    for item in burns.iter() {
        let dict = item.downcast::<PyDict>().map_err(|_| {
            pyo3::exceptions::PyValueError::new_err(
                "each burn must be a dict with 'epoch' or 'trigger', and 'delta_v'",
            )
        })?;

        // Parse delta_v (required for all burns)
        let dv_any = dict.get_item("delta_v")?.ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("burn missing 'delta_v' (list of 3 floats)")
        })?;
        let dv_list = dv_any.downcast::<PyList>().map_err(|_| {
            pyo3::exceptions::PyValueError::new_err("delta_v must be a list of 3 floats")
        })?;
        if dv_list.len() != 3 {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "delta_v must have exactly 3 elements [vx, vy, vz]",
            ));
        }
        let vx: f64 = dv_list.get_item(0)?.extract().unwrap_or(0.0);
        let vy: f64 = dv_list.get_item(1)?.extract().unwrap_or(0.0);
        let vz: f64 = dv_list.get_item(2)?.extract().unwrap_or(0.0);

        // Parse frame
        let frame_str: String = dict
            .get_item("frame")?
            .and_then(|v| v.extract().ok())
            .unwrap_or_else(|| "inertial".to_string());
        let frame = match frame_str.to_ascii_lowercase().as_str() {
            "inertial" => BurnFrame::Inertial,
            "lvlh" | "rsw" => BurnFrame::Lvlh,
            "vnb" => BurnFrame::Vnb,
            other => {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "unknown burn frame '{other}', expected 'inertial', 'lvlh', or 'vnb'"
                )));
            }
        };

        // Parse optional frame_origin
        let mut frame_origin = [0.0f64; 6];
        if let Some(origin_any) = dict.get_item("frame_origin")? {
            if let Ok(origin_list) = origin_any.downcast::<PyList>() {
                let n = origin_list.len().min(6);
                for j in 0..n {
                    frame_origin[j] = origin_list.get_item(j)?.extract().unwrap_or(0.0);
                }
            }
        }

        // Determine trigger: epoch-based or event-based
        let trigger_dict = dict.get_item("trigger")?;
        let epoch_val: Option<f64> = dict.get_item("epoch")?.and_then(|v| v.extract().ok());

        let spec = if let Some(trigger_any) = trigger_dict {
            // Event-triggered burn
            has_event_triggers = true;
            let trigger = trigger_any
                .downcast::<PyDict>()
                .map_err(|_| pyo3::exceptions::PyValueError::new_err("trigger must be a dict"))?;
            let event_trigger = parse_event_trigger(trigger)?;
            let mut s = ImpulsiveBurnSpec::event_triggered(event_trigger, [vx, vy, vz], frame);
            s.frame_origin = frame_origin;
            s
        } else if let Some(epoch) = epoch_val {
            // Epoch-triggered burn (backwards compatible)
            let mut s = ImpulsiveBurnSpec::with_frame(epoch, [vx, vy, vz], frame);
            s.frame_origin = frame_origin;
            s
        } else {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "burn must have either 'epoch' (float) or 'trigger' (dict)",
            ));
        };

        out.push(spec);
    }
    Ok((out, has_event_triggers))
}

fn parse_event_trigger(dict: &Bound<'_, PyDict>) -> PyResult<EventTrigger> {
    let condition_str: String = dict
        .get_item("condition")?
        .and_then(|v| v.extract().ok())
        .ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("trigger missing 'condition' (string)")
        })?;

    let occurrence: u32 = dict
        .get_item("occurrence")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1);

    let offset: f64 = dict
        .get_item("offset")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(0.0);

    let threshold: Option<f64> = dict.get_item("threshold")?.and_then(|v| v.extract().ok());

    let direction_str: String = dict
        .get_item("direction")?
        .and_then(|v| v.extract().ok())
        .unwrap_or_else(|| "either".to_string());
    let direction = match direction_str.to_ascii_lowercase().as_str() {
        "ascending" => CrossingDirection::Ascending,
        "descending" => CrossingDirection::Descending,
        _ => CrossingDirection::Either,
    };

    let body_index: Option<usize> = dict.get_item("body_index")?.and_then(|v| v.extract().ok());

    let soi_radius_km: Option<f64> = dict
        .get_item("soi_radius_km")?
        .and_then(|v| v.extract().ok());

    let sun_index: Option<usize> = dict.get_item("sun_index")?.and_then(|v| v.extract().ok());

    // Parse optional window [t_min, t_max]
    let window: Option<[f64; 2]> = dict.get_item("window")?.and_then(|v| {
        let list = v.downcast::<PyList>().ok()?;
        if list.len() == 2 {
            let a: f64 = list.get_item(0).ok()?.extract().ok()?;
            let b: f64 = list.get_item(1).ok()?.extract().ok()?;
            Some([a, b])
        } else {
            None
        }
    });

    let condition = match condition_str.to_ascii_lowercase().as_str() {
        "periapsis" => EventCondition::Periapsis,
        "apoapsis" => EventCondition::Apoapsis,
        "ascending_node" => EventCondition::AscendingNode,
        "descending_node" => EventCondition::DescendingNode,
        "true_anomaly" => EventCondition::TrueAnomaly {
            angle_deg: threshold.unwrap_or(0.0),
        },
        "radius" => EventCondition::Radius {
            radius_km: threshold.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(
                    "radius event requires 'threshold' (radius_km)",
                )
            })?,
            direction,
        },
        "closest_approach" => EventCondition::ClosestApproach {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(
                    "closest_approach event requires 'body_index'",
                )
            })?,
        },
        "soi_entry" => EventCondition::SoiEntry {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_entry event requires 'body_index'")
            })?,
            soi_radius_km: soi_radius_km.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_entry event requires 'soi_radius_km'")
            })?,
        },
        "soi_exit" => EventCondition::SoiExit {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_exit event requires 'body_index'")
            })?,
            soi_radius_km: soi_radius_km.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_exit event requires 'soi_radius_km'")
            })?,
        },
        "eclipse_entry" => EventCondition::EclipseEntry {
            occulting_body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("eclipse_entry event requires 'body_index'")
            })?,
            sun_index: sun_index.unwrap_or(0),
        },
        "eclipse_exit" => EventCondition::EclipseExit {
            occulting_body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("eclipse_exit event requires 'body_index'")
            })?,
            sun_index: sun_index.unwrap_or(0),
        },
        other => {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "unknown event condition '{other}'"
            )));
        }
    };

    Ok(EventTrigger {
        condition,
        occurrence,
        window,
        offset,
    })
}

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    burns,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = DEFAULT_MAX_STEPS,
    order = 4,
    steps_per_segment = 100,
))]
fn integrate_native_with_maneuvers<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    burns: &Bound<'py, PyList>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    steps_per_segment: usize,
) -> PyResult<Py<pyo3::types::PyTuple>> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::parse_model_spec(model_id, &params_map).map_err(to_py_err)?;

    use native_core::dynamics::catalog::{ModelFactory, ModelId};
    let model_id_parsed = ModelId::parse(model_id);
    let supported = model_id_parsed
        .map(|id| matches!(id, ModelId::TwoBody | ModelId::Cr3bp))
        .unwrap_or(false);
    if !supported {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "maneuver propagation supports only 'two_body' and 'cr3bp' models",
        ));
    }

    let model = ModelFactory::build(&model_spec).map_err(to_py_err)?;
    let y0_vec = read_vec1_bounded("y0", y0, true, 4096)?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, 250_000)?;

    if t_vec.len() < 2 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must have at least 2 points",
        ));
    }
    let t_start = t_vec[0];
    let t_end = t_vec[t_vec.len() - 1];
    if t_end <= t_start {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must be strictly increasing",
        ));
    }

    let (burn_specs, has_events) = parse_burns(burns)?;
    let integrator =
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?;

    // Build EventContext with mu from the model params
    let mu: f64 = params
        .get_item("mu")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(398_600.4418);
    let event_ctx = EventContext {
        mu,
        ..EventContext::default()
    };

    let traj = if has_events {
        propagate_with_maneuvers_ctx(
            model.as_ref(),
            &y0_vec,
            &burn_specs,
            [t_start, t_end],
            integrator,
            steps_per_segment.max(2),
            None,
            EventOptions::default(),
            &event_ctx,
        )
        .map_err(to_py_err)?
    } else {
        propagate_with_maneuvers(
            model.as_ref(),
            &y0_vec,
            &burn_specs,
            [t_start, t_end],
            integrator,
            steps_per_segment.max(2),
            None,
            EventOptions::default(),
        )
        .map_err(to_py_err)?
    };

    // Build resolved epochs in original input order (not queue/applied order).
    // For each original burn, find its resolved epoch from the applied burns.
    let resolved_epochs: Vec<Option<f64>> = burn_specs
        .iter()
        .map(|orig| {
            // Epoch burns: resolved epoch is always the trigger epoch
            if let BurnTrigger::Epoch(ep) = &orig.trigger {
                return Some(*ep);
            }
            // Event burns: find the matching applied burn by delta_v and frame
            traj.burns
                .iter()
                .find(|ab| {
                    ab.delta_v == orig.delta_v && ab.frame == orig.frame && ab.is_event_trigger()
                })
                .and_then(|ab| ab.resolved_epoch)
        })
        .collect();

    let result = traj.to_integration_result(model.as_ref());
    let base = pack_result(py, result)?;
    // Append resolved_epochs as a 9th element
    let epochs_list =
        pyo3::types::PyList::new(py, resolved_epochs.iter().map(|e| e.unwrap_or(f64::NAN)))?;
    let tup = pyo3::types::PyTuple::new(py, &[base.0.as_any(), base.1.as_any(), base.2.as_any()])?;
    // Build full result tuple with all fields including resolved epochs
    let full = pyo3::types::PyTuple::new(
        py,
        &[
            tup.get_item(0)?,
            tup.get_item(1)?,
            tup.get_item(2)?,
            base.3.into_pyobject(py)?.to_owned().into_any(),
            base.4.into_pyobject(py)?.to_owned().into_any(),
            base.5.into_pyobject(py)?.to_owned().into_any(),
            base.6.into_pyobject(py)?.to_owned().into_any(),
            base.7
                .map(|v| v.into_any())
                .unwrap_or_else(|| py.None().into_bound(py)),
            epochs_list.into_any(),
        ],
    )?;
    Ok(full.unbind())
}

#[pyfunction]
#[pyo3(signature = (
    body_mus,
    body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    burns,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = DEFAULT_MAX_STEPS,
    order = 4,
    steps_per_segment = 100,
    central_body_index = None,
    soi_radii = None,
))]
fn integrate_nbody_with_maneuvers<'py>(
    py: Python<'py>,
    body_mus: PyReadonlyArray1<'py, f64>,
    body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    burns: &Bound<'py, PyList>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    steps_per_segment: usize,
    central_body_index: Option<usize>,
    soi_radii: Option<Vec<f64>>,
) -> PyResult<Py<pyo3::types::PyTuple>> {
    let mus = read_vec1_bounded(
        "body_mus",
        body_mus,
        true,
        native_core::propagation::MAX_NBODY_BODIES,
    )?;
    let positions = read_vec1_bounded(
        "body_positions_flat",
        body_positions_flat,
        true,
        native_core::propagation::MAX_NBODY_POSITION_SCALARS,
    )?;
    let sample_times_vec = read_vec1_bounded(
        "sample_times",
        sample_times,
        true,
        native_core::propagation::MAX_NBODY_SAMPLE_POINTS,
    )?;
    if mus.len() != n_bodies {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }

    let y0_vec = read_vec1_bounded("y0", y0, true, 4096)?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, 250_000)?;

    if t_vec.len() < 2 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must have at least 2 points",
        ));
    }
    let t_start = t_vec[0];
    let t_end = t_vec[t_vec.len() - 1];
    if t_end <= t_start {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must be strictly increasing",
        ));
    }

    let positions_arc = std::sync::Arc::<[f64]>::from(positions.clone());
    let sample_times_arc = std::sync::Arc::<[f64]>::from(sample_times_vec.clone());

    let model_spec =
        dynamics::build_n_body_model_spec(mus.clone(), positions_arc, sample_times_arc)
            .map_err(to_py_err)?;

    let model = dynamics::catalog::ModelFactory::build(&model_spec).map_err(to_py_err)?;

    let (burn_specs, has_events) = parse_burns(burns)?;
    let integrator =
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?;

    // Build EventContext for n-body mode with the central body index from Python.
    let event_ctx = if has_events {
        use native_core::maneuvers::event_conditions::BodyPositionProvider;
        let bp = BodyPositionProvider {
            sample_times: sample_times_vec,
            positions_flat: positions,
            n_bodies,
        };
        let cb_idx = central_body_index.unwrap_or(0);
        EventContext {
            mu: mus.get(cb_idx).copied().unwrap_or(398_600.4418),
            frame_origin: [0.0; 6],
            central_body_index: Some(cb_idx),
            body_positions: Some(bp),
            body_radii: None,
            soi_radii,
        }
    } else {
        EventContext::default()
    };

    let traj = if has_events {
        propagate_with_maneuvers_ctx(
            model.as_ref(),
            &y0_vec,
            &burn_specs,
            [t_start, t_end],
            integrator,
            steps_per_segment.max(2),
            None,
            EventOptions::default(),
            &event_ctx,
        )
        .map_err(to_py_err)?
    } else {
        propagate_with_maneuvers(
            model.as_ref(),
            &y0_vec,
            &burn_specs,
            [t_start, t_end],
            integrator,
            steps_per_segment.max(2),
            None,
            EventOptions::default(),
        )
        .map_err(to_py_err)?
    };

    // Extract resolved burn epochs
    let resolved_epochs: Vec<Option<f64>> = traj.burns.iter().map(|b| b.resolved_epoch).collect();

    let result = traj.to_integration_result(model.as_ref());
    let base = pack_result(py, result)?;
    let epochs_list =
        pyo3::types::PyList::new(py, resolved_epochs.iter().map(|e| e.unwrap_or(f64::NAN)))?;
    let tup = pyo3::types::PyTuple::new(py, &[base.0.as_any(), base.1.as_any(), base.2.as_any()])?;
    // Build full result tuple with all fields including resolved epochs
    let full = pyo3::types::PyTuple::new(
        py,
        &[
            tup.get_item(0)?,
            tup.get_item(1)?,
            tup.get_item(2)?,
            base.3.into_pyobject(py)?.to_owned().into_any(),
            base.4.into_pyobject(py)?.to_owned().into_any(),
            base.5.into_pyobject(py)?.to_owned().into_any(),
            base.6.into_pyobject(py)?.to_owned().into_any(),
            base.7
                .map(|v| v.into_any())
                .unwrap_or_else(|| py.None().into_bound(py)),
            epochs_list.into_any(),
        ],
    )?;
    Ok(full.unbind())
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_native, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_jit, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_native_with_maneuvers, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody_with_maneuvers, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    m.add_function(wrap_pyfunction!(validate_equations, m)?)?;
    Ok(())
}
