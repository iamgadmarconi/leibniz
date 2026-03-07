use numpy::{PyArray1, PyArray2};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use crate::bindings::py_arrays::flat_to_pyarray2;
use native_core::dynamics::perturbations::AccelDiagnostics;
use native_core::integrators::IntegrationResult;

pub(crate) type PyIntegrateReturn<'py> = (
    Bound<'py, PyArray1<f64>>,
    Bound<'py, PyArray2<f64>>,
    Bound<'py, PyArray2<f64>>,
    usize,
    usize,
    bool,
    Option<f64>,
    Option<Bound<'py, PyArray1<f64>>>,
);

pub(crate) type PyIntegrateReturnWithDiag<'py> = (
    Bound<'py, PyArray1<f64>>,
    Bound<'py, PyArray2<f64>>,
    Bound<'py, PyArray2<f64>>,
    usize,
    usize,
    bool,
    Option<f64>,
    Option<Bound<'py, PyArray1<f64>>>,
    Option<Bound<'py, PyDict>>,
);

pub(crate) fn pack_result<'py>(
    py: Python<'py>,
    result: IntegrationResult,
) -> PyResult<PyIntegrateReturn<'py>> {
    let n_pts = result.times.len();
    let dim = result.dim;
    let times_obj = PyArray1::from_vec(py, result.times);
    let states_obj = flat_to_pyarray2(py, result.states_flat, n_pts, dim)?;
    let derivs_obj = flat_to_pyarray2(py, result.derivatives_flat, n_pts, dim)?;
    let event_state_obj = result.event_state.map(|v| PyArray1::from_vec(py, v));
    Ok((
        times_obj,
        states_obj,
        derivs_obj,
        result.accepted_steps,
        result.rejected_steps,
        result.event_hit,
        result.event_time,
        event_state_obj,
    ))
}

fn accel_diagnostics_to_pydict<'py>(
    py: Python<'py>,
    diag: &AccelDiagnostics,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("frame", "propagation")?;
    d.set_item("units", "model_acceleration_units")?;
    d.set_item("sample_source", "internal_accepted_steps")?;
    d.set_item("sample_times", diag.sample_times.clone())?;
    d.set_item("term_ids", diag.term_ids.clone())?;
    d.set_item("values_flat", diag.values_flat.clone())?;
    Ok(d)
}

pub(crate) fn pack_result_with_diag<'py>(
    py: Python<'py>,
    result: IntegrationResult,
    accel_diag: Option<AccelDiagnostics>,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let n_pts = result.times.len();
    let dim = result.dim;
    let times_obj = PyArray1::from_vec(py, result.times);
    let states_obj = flat_to_pyarray2(py, result.states_flat, n_pts, dim)?;
    let derivs_obj = flat_to_pyarray2(py, result.derivatives_flat, n_pts, dim)?;
    let event_state_obj = result.event_state.map(|v| PyArray1::from_vec(py, v));
    let accel_diag_obj = accel_diag
        .as_ref()
        .map(|d| accel_diagnostics_to_pydict(py, d))
        .transpose()?;
    Ok((
        times_obj,
        states_obj,
        derivs_obj,
        result.accepted_steps,
        result.rejected_steps,
        result.event_hit,
        result.event_time,
        event_state_obj,
        accel_diag_obj,
    ))
}
