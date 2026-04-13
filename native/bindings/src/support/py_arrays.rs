use native_core::dynamics::propagation;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1, PyReadonlyArray2, ndarray::Array2};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::support::py_errors::to_py_err;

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

// ---------------------------------------------------------------------------
// Centralized NumPy array parsing helpers (cleanup.md §5)
// Architecture decision: all NumPy array parsing for binding modules lives
// here. No binding module outside `support/` should contain inline shape
// validation for NumPy arrays.
// ---------------------------------------------------------------------------

/// Parse a 2D ``(N, 3)`` array into a `Vec<[f64; 3]>`.
pub(crate) fn parse_positions_2d(
    name: &str,
    arr: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<[f64; 3]>> {
    let view = arr.as_array();
    let shape = view.shape();
    if shape.len() != 2 || shape[1] != 3 {
        return Err(PyValueError::new_err(format!(
            "{name} must be (N, 3), got shape {:?}",
            shape
        )));
    }
    let slice = view
        .as_slice()
        .ok_or_else(|| PyValueError::new_err(format!("{name} must be C-contiguous")))?;
    let n = shape[0];
    Ok((0..n)
        .map(|i| {
            let b = i * 3;
            [slice[b], slice[b + 1], slice[b + 2]]
        })
        .collect())
}

/// Parse a 1D array of exactly 3 elements into `[f64; 3]`.
pub(crate) fn parse_vec3(
    label: &str,
    values: PyReadonlyArray1<'_, f64>,
) -> PyResult<[f64; 3]> {
    let slice = values.as_slice()?;
    if slice.len() != 3 {
        return Err(PyValueError::new_err(format!(
            "{label} must have exactly 3 elements"
        )));
    }
    Ok([slice[0], slice[1], slice[2]])
}

/// Validate that a 2D array has the expected column count and at least one row.
fn validate_2d_shape(
    label: &str,
    shape: &[usize],
    expected_dim: usize,
) -> PyResult<()> {
    if shape.len() != 2 || shape[1] != expected_dim {
        return Err(PyValueError::new_err(format!(
            "{label} must have shape (n, {expected_dim}), got shape {shape:?}",
        )));
    }
    if shape[0] == 0 {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least one row"
        )));
    }
    Ok(())
}

/// Validate that all values in a row are finite.
fn validate_row_finite(label: &str, row: impl Iterator<Item = f64>) -> PyResult<()> {
    if row.into_iter().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(format!(
            "{label} must contain only finite values"
        )));
    }
    Ok(())
}

/// Parse a 2D ``(N, expected_dim)`` array into `Vec<Vec<f64>>`, validating
/// shape and finiteness.
pub(crate) fn parse_state_samples(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
    expected_dim: usize,
) -> PyResult<Vec<Vec<f64>>> {
    let arr = values.as_array();
    validate_2d_shape(label, arr.shape(), expected_dim)?;
    let mut out = Vec::with_capacity(arr.shape()[0]);
    for row in arr.outer_iter() {
        let sample: Vec<f64> = row.iter().copied().collect();
        validate_row_finite(label, sample.iter().copied())?;
        out.push(sample);
    }
    Ok(out)
}

/// Parse a 2D ``(N, 6)`` array into `Vec<[f64; 6]>`, validating shape and
/// finiteness. Specialized for orbital state vectors.
pub(crate) fn parse_state_samples_6(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<[f64; 6]>> {
    let arr = values.as_array();
    validate_2d_shape(label, arr.shape(), 6)?;
    let mut out = Vec::with_capacity(arr.shape()[0]);
    for row in arr.outer_iter() {
        validate_row_finite(label, row.iter().copied())?;
        let mut sample = [0.0_f64; 6];
        for (idx, value) in row.iter().copied().enumerate() {
            sample[idx] = value;
        }
        out.push(sample);
    }
    Ok(out)
}

/// Validate that a 1D array contains only finite values, returning the
/// data as a `Vec<f64>`.
pub(crate) fn validate_finite_array(
    name: &str,
    arr: PyReadonlyArray1<'_, f64>,
) -> PyResult<Vec<f64>> {
    let vec: Vec<f64> = arr.as_array().iter().copied().collect();
    validate_finite_slice(name, &vec)?;
    Ok(vec)
}
