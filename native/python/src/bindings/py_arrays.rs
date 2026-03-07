use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bindings::py_errors::to_py_err;
use native_core::propagation;

pub(crate) fn validate_len_limit(name: &str, len: usize, max_len: usize) -> PyResult<()> {
    if len > max_len {
        return Err(PyValueError::new_err(format!(
            "{name} length {len} exceeds the supported limit of {max_len}"
        )));
    }
    Ok(())
}

pub(crate) fn validate_non_empty(name: &str, len: usize) -> PyResult<()> {
    if len == 0 {
        return Err(PyValueError::new_err(format!("{name} must be non-empty")));
    }
    Ok(())
}

pub(crate) fn validate_finite_slice(name: &str, values: &[f64]) -> PyResult<()> {
    if values.iter().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(format!(
            "{name} must contain only finite values"
        )));
    }
    Ok(())
}

pub(crate) fn validate_strictly_increasing(name: &str, values: &[f64]) -> PyResult<()> {
    for w in values.windows(2) {
        if w[1] <= w[0] {
            return Err(PyValueError::new_err(format!(
                "{name} must be strictly increasing (forward integration only)"
            )));
        }
    }
    Ok(())
}

pub(crate) fn read_vec1(
    name: &str,
    arr: PyReadonlyArray1<'_, f64>,
    require_non_empty: bool,
) -> PyResult<Vec<f64>> {
    read_vec1_impl(name, arr, require_non_empty, None)
}

pub(crate) fn read_vec1_bounded(
    name: &str,
    arr: PyReadonlyArray1<'_, f64>,
    require_non_empty: bool,
    max_len: usize,
) -> PyResult<Vec<f64>> {
    read_vec1_impl(name, arr, require_non_empty, Some(max_len))
}

pub(crate) fn read_opt_vec1_bounded(
    name: &str,
    values: Option<PyReadonlyArray1<'_, f64>>,
    max_len: usize,
) -> PyResult<Option<Vec<f64>>> {
    values
        .map(|arr| read_vec1_bounded(name, arr, false, max_len))
        .transpose()
}

fn read_vec1_impl(
    name: &str,
    arr: PyReadonlyArray1<'_, f64>,
    require_non_empty: bool,
    max_len: Option<usize>,
) -> PyResult<Vec<f64>> {
    if let Some(max_len) = max_len {
        let len = arr.len()?;
        validate_len_limit(name, len, max_len)?;
    }
    let vec: Vec<f64> = arr.as_array().iter().copied().collect();
    if require_non_empty && vec.is_empty() {
        validate_non_empty(name, vec.len())?;
    }
    validate_finite_slice(name, &vec)?;
    Ok(vec)
}

pub(crate) fn read_opt_vec1(
    name: &str,
    values: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<Option<Vec<f64>>> {
    values.map(|arr| read_vec1(name, arr, false)).transpose()
}

pub(crate) fn validate_time_array(t: &[f64], name: &str) -> PyResult<()> {
    if name == "t_eval" {
        return propagation::validate_t_eval(t).map_err(to_py_err);
    }
    if t.len() < 2 {
        return Err(PyValueError::new_err(format!(
            "{name} must have at least two entries"
        )));
    }
    validate_strictly_increasing(name, t)?;
    Ok(())
}

pub(crate) fn flat_to_pyarray2<'py>(
    py: Python<'py>,
    flat: Vec<f64>,
    rows: usize,
    cols: usize,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let arr = Array2::from_shape_vec((rows, cols), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(arr.into_pyarray(py))
}
