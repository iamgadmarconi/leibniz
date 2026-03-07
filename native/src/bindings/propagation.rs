use numpy::PyReadonlyArray1;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::common::{
    PyIntegrateReturn, PyIntegrateReturnWithDiag, extract_params, pack_result,
    pack_result_with_diag,
};
use crate::bindings::propagation_inputs::{
    parse_jit_command, parse_native_command, parse_nbody_command,
};
use crate::dynamics;
use crate::jit;
use crate::propagation::{DiagnosticsOptions, PropagationService};

const DEFAULT_MAX_STEPS: usize = crate::propagation::MAX_INTEGRATOR_STEPS;
const DEFAULT_DIAG_MAX_POINTS: usize = crate::propagation::DEFAULT_ACCEL_DIAGNOSTIC_POINTS;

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
    cb_positions_flat = None,
    cb_sample_times = None,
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
    cb_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    cb_sample_times: Option<PyReadonlyArray1<'py, f64>>,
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
    let request = parse_native_command(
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
        cb_positions_flat,
        cb_sample_times,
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
    )?
    .into_request()?;
    let result = PropagationService::run(request)?;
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
    let request = parse_jit_command(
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
    )?
    .into_request()?;
    let result = PropagationService::run(request)?;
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
    let request = parse_nbody_command(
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
    )?
    .into_request()?;
    let result = PropagationService::run(request)?;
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
    jit::JitSystem::compile(&expr_refs, &const_map)?;
    Ok(true)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_native, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_jit, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    m.add_function(wrap_pyfunction!(validate_equations, m)?)?;
    Ok(())
}
