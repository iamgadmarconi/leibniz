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
use native_core::maneuvers::sequence::propagate_with_maneuvers;
use native_core::maneuvers::types::{BurnFrame, ImpulsiveBurnSpec};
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

fn parse_burns(burns: &Bound<'_, PyList>) -> PyResult<Vec<ImpulsiveBurnSpec>> {
    let mut out = Vec::with_capacity(burns.len());
    for item in burns.iter() {
        let dict = item.downcast::<PyDict>().map_err(|_| {
            pyo3::exceptions::PyValueError::new_err(
                "each burn must be a dict with 'epoch' and 'delta_v'",
            )
        })?;
        let epoch: f64 = dict
            .get_item("epoch")?
            .and_then(|v| v.extract().ok())
            .ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("burn missing 'epoch' (float)")
            })?;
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

        // Parse optional frame_origin [x, y, z, vx, vy, vz] of the reference body
        let mut frame_origin = [0.0f64; 6];
        if let Some(origin_any) = dict.get_item("frame_origin")? {
            if let Ok(origin_list) = origin_any.downcast::<PyList>() {
                let n = origin_list.len().min(6);
                for j in 0..n {
                    frame_origin[j] = origin_list.get_item(j)?.extract().unwrap_or(0.0);
                }
            }
        }

        let mut spec = ImpulsiveBurnSpec::with_frame(epoch, [vx, vy, vz], frame);
        spec.frame_origin = frame_origin;
        out.push(spec);
    }
    Ok(out)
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
) -> PyResult<PyIntegrateReturn<'py>> {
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

    let burn_specs = parse_burns(burns)?;
    let integrator =
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?;

    let traj = propagate_with_maneuvers(
        model.as_ref(),
        &y0_vec,
        &burn_specs,
        [t_start, t_end],
        integrator,
        steps_per_segment.max(2),
        None,
        EventOptions::default(),
    )
    .map_err(to_py_err)?;

    let result = traj.to_integration_result(model.as_ref());
    pack_result(py, result)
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
) -> PyResult<PyIntegrateReturn<'py>> {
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

    let positions_arc = std::sync::Arc::<[f64]>::from(positions);
    let sample_times_arc = std::sync::Arc::<[f64]>::from(sample_times_vec);

    let model_spec = dynamics::build_n_body_model_spec(mus, positions_arc, sample_times_arc)
        .map_err(to_py_err)?;

    let model = dynamics::catalog::ModelFactory::build(&model_spec).map_err(to_py_err)?;

    let burn_specs = parse_burns(burns)?;
    let integrator =
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?;

    let traj = propagate_with_maneuvers(
        model.as_ref(),
        &y0_vec,
        &burn_specs,
        [t_start, t_end],
        integrator,
        steps_per_segment.max(2),
        None,
        EventOptions::default(),
    )
    .map_err(to_py_err)?;

    let result = traj.to_integration_result(model.as_ref());
    pack_result(py, result)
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
