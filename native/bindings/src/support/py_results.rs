use native_core::dynamics::integrators::IntegrationResult;
use numpy::{PyArray1, PyArray2};
use pyo3::prelude::*;

use crate::support::py_arrays::flat_to_pyarray2;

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
