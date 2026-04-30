use native_core::dynamics::propagation;
use numpy::{
    IntoPyArray, PyArray2, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3, ndarray::Array2,
};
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

fn parse_matrix_2d_impl(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
    expected_dim: Option<usize>,
    min_dim: Option<usize>,
    require_non_empty: bool,
) -> PyResult<(Vec<f64>, usize, usize)> {
    let arr = values.as_array();
    let shape = arr.shape();
    if shape.len() != 2 {
        return Err(PyValueError::new_err(format!(
            "{label} must be a 2D array, got shape {shape:?}",
        )));
    }

    let rows = shape[0];
    let cols = shape[1];
    if let Some(expected_dim) = expected_dim
        && cols != expected_dim
    {
        return Err(PyValueError::new_err(format!(
            "{label} must have shape (n, {expected_dim}), got shape {shape:?}",
        )));
    }
    if let Some(min_dim) = min_dim
        && cols < min_dim
    {
        return Err(PyValueError::new_err(format!(
            "{label} must have at least {min_dim} columns, got shape {shape:?}",
        )));
    }
    if require_non_empty && rows == 0 {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least one row"
        )));
    }

    let slice = arr
        .as_slice()
        .ok_or_else(|| PyValueError::new_err(format!("{label} must be C-contiguous")))?;
    validate_finite_slice(label, slice)?;
    Ok((slice.to_vec(), rows, cols))
}

pub(crate) fn parse_matrix_2d_flat(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
) -> PyResult<(Vec<f64>, usize, usize)> {
    parse_matrix_2d_impl(label, values, None, None, false)
}

pub(crate) fn parse_matrix_2d_flat_with_cols(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
    expected_dim: usize,
) -> PyResult<(Vec<f64>, usize)> {
    let (flat, rows, _) = parse_matrix_2d_impl(label, values, Some(expected_dim), None, false)?;
    Ok((flat, rows))
}

pub(crate) fn parse_matrix_2d_flat_min_cols(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
    min_dim: usize,
) -> PyResult<(Vec<f64>, usize, usize)> {
    parse_matrix_2d_impl(label, values, None, Some(min_dim), false)
}

pub(crate) fn parse_matrix_rows_2d(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<Vec<f64>>> {
    let (flat, rows, cols) = parse_matrix_2d_impl(label, values, None, None, false)?;
    if cols == 0 {
        return Ok(vec![Vec::new(); rows]);
    }
    Ok(flat
        .chunks_exact(cols)
        .take(rows)
        .map(|row| row.to_vec())
        .collect())
}

pub(crate) fn validate_state_row_list(
    name: &str,
    rows: Vec<Vec<f64>>,
    max_rows: usize,
) -> PyResult<Vec<Vec<f64>>> {
    validate_len_limit(name, rows.len(), max_rows)?;
    for row in &rows {
        validate_finite_slice(name, row)?;
    }
    Ok(rows)
}

pub(crate) fn parse_state_row_list(
    name: &str,
    values: Option<&Bound<'_, pyo3::types::PyList>>,
    max_rows: usize,
) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(list) = values else {
        return Ok(None);
    };
    let rows: Vec<Vec<f64>> = list.extract()?;
    Ok(Some(validate_state_row_list(name, rows, max_rows)?))
}

/// Parse a 2D ``(N, 3)`` array into a `Vec<[f64; 3]>`.
pub(crate) fn parse_positions_2d(
    name: &str,
    arr: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<[f64; 3]>> {
    let (slice, n, _) = parse_matrix_2d_impl(name, arr, Some(3), None, false)?;
    Ok((0..n)
        .map(|i| {
            let b = i * 3;
            [slice[b], slice[b + 1], slice[b + 2]]
        })
        .collect())
}

/// Parse a 2D array with at least 3 columns into a `Vec<[f64; 3]>`,
/// taking the first three values from each row.
pub(crate) fn parse_vec3_prefix_2d(
    name: &str,
    arr: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<[f64; 3]>> {
    let (slice, n, cols) = parse_matrix_2d_impl(name, arr, None, Some(3), false)?;
    Ok((0..n)
        .map(|i| {
            let b = i * cols;
            [slice[b], slice[b + 1], slice[b + 2]]
        })
        .collect())
}

/// Parse a 3D ``(N, 3, 3)`` array into basis matrices.
pub(crate) fn parse_basis_matrices_3d(
    label: &str,
    values: &PyReadonlyArray3<'_, f64>,
) -> PyResult<Vec<[[f64; 3]; 3]>> {
    let arr = values.as_array();
    let shape = arr.shape();
    if shape.len() != 3 || shape[1] != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err(format!(
            "{label} must have shape (n, 3, 3), got shape {shape:?}",
        )));
    }

    let slice = arr
        .as_slice()
        .ok_or_else(|| PyValueError::new_err(format!("{label} must be C-contiguous")))?;
    validate_finite_slice(label, slice)?;
    let n = shape[0];
    Ok((0..n)
        .map(|i| {
            let b = i * 9;
            [
                [slice[b], slice[b + 1], slice[b + 2]],
                [slice[b + 3], slice[b + 4], slice[b + 5]],
                [slice[b + 6], slice[b + 7], slice[b + 8]],
            ]
        })
        .collect())
}

/// Parse a 1D array of exactly 3 elements into `[f64; 3]`.
pub(crate) fn parse_vec3(label: &str, values: PyReadonlyArray1<'_, f64>) -> PyResult<[f64; 3]> {
    let slice = values.as_slice()?;
    if slice.len() != 3 {
        return Err(PyValueError::new_err(format!(
            "{label} must have exactly 3 elements"
        )));
    }
    validate_finite_slice(label, slice)?;
    Ok([slice[0], slice[1], slice[2]])
}

/// Parse a 2D ``(N, expected_dim)`` array into `Vec<Vec<f64>>`, validating
/// shape and finiteness.
pub(crate) fn parse_state_samples(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
    expected_dim: usize,
) -> PyResult<Vec<Vec<f64>>> {
    let (flat, rows, _) = parse_matrix_2d_impl(label, values, Some(expected_dim), None, true)?;
    let mut out = Vec::with_capacity(rows);
    for row in flat.chunks_exact(expected_dim) {
        out.push(row.to_vec());
    }
    Ok(out)
}

/// Parse a 2D ``(N, 6)`` array into `Vec<[f64; 6]>`, validating shape and
/// finiteness. Specialized for orbital state vectors.
pub(crate) fn parse_state_samples_6(
    label: &str,
    values: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<[f64; 6]>> {
    let (flat, rows, _) = parse_matrix_2d_impl(label, values, Some(6), None, true)?;
    let mut out = Vec::with_capacity(rows);
    for row in flat.chunks_exact(6) {
        out.push([row[0], row[1], row[2], row[3], row[4], row[5]]);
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

/// Parse a 1D NumPy array into a `[f64; N]` fixed array.
///
/// Requires at least `min_components` elements. Values beyond N are ignored;
/// missing trailing components are zero-filled.
pub(crate) fn parse_fixed_array<const N: usize>(
    label: &str,
    arr: PyReadonlyArray1<'_, f64>,
    min_components: usize,
) -> PyResult<[f64; N]> {
    let slice = arr.as_slice()?;
    if slice.len() < min_components {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least {min_components} components, got {}",
            slice.len()
        )));
    }
    validate_finite_slice(label, slice)?;
    let mut full = [0.0; N];
    for (idx, value) in slice.iter().take(N).enumerate() {
        full[idx] = *value;
    }
    Ok(full)
}

/// Parse a 1D NumPy array into a `[f64; 6]` state vector.
///
/// Requires at least `min_components` elements (typically 3 for position).
/// Values beyond 6 are ignored; missing trailing components are zero-filled.
pub(crate) fn parse_state_vector_6(
    label: &str,
    arr: PyReadonlyArray1<'_, f64>,
    min_components: usize,
) -> PyResult<[f64; 6]> {
    let slice = arr.as_slice()?;
    if slice.len() < min_components {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least {min_components} components, got {}",
            slice.len()
        )));
    }
    validate_finite_slice(label, slice)?;
    let mut full = [0.0; 6];
    for (idx, value) in slice.iter().take(6).enumerate() {
        full[idx] = *value;
    }
    Ok(full)
}

#[cfg(test)]
mod tests {
    use numpy::{IntoPyArray, PyArray2, PyArrayMethods, ndarray::Array3};
    use pyo3::Python;

    use super::{
        parse_basis_matrices_3d, parse_matrix_rows_2d, parse_positions_2d, validate_state_row_list,
    };

    #[test]
    fn parse_positions_2d_rejects_non_finite_values() {
        Python::initialize();
        Python::attach(|py| {
            let positions = PyArray2::from_vec2(py, &[vec![1.0, f64::NAN, 3.0]])
                .expect("positions should allocate");

            let err = parse_positions_2d("positions", &positions.readonly())
                .expect_err("non-finite positions should be rejected");

            assert!(err.to_string().contains("finite"));
        });
    }

    #[test]
    fn parse_basis_matrices_3d_rejects_wrong_shape() {
        Python::initialize();
        Python::attach(|py| {
            let basis = Array3::from_shape_vec((1, 2, 3), vec![0.0; 6])
                .expect("basis array should build")
                .into_pyarray(py);

            let err = parse_basis_matrices_3d("frame_basis", &basis.readonly())
                .expect_err("non-(n,3,3) basis arrays should be rejected");

            assert!(err.to_string().contains("(n, 3, 3)"));
        });
    }

    #[test]
    fn parse_matrix_rows_2d_preserves_rows_for_variable_width_samples() {
        Python::initialize();
        Python::attach(|py| {
            let states =
                PyArray2::from_vec2(py, &[vec![1.0, 2.0, 3.0, 4.0], vec![5.0, 6.0, 7.0, 8.0]])
                    .expect("state matrix should allocate");

            let rows = parse_matrix_rows_2d("trajectory_states", &states.readonly())
                .expect("generic row parsing should succeed");

            assert_eq!(
                rows,
                vec![vec![1.0, 2.0, 3.0, 4.0], vec![5.0, 6.0, 7.0, 8.0]]
            );
        });
    }

    #[test]
    fn validate_state_row_list_rejects_non_finite_rows() {
        let err =
            validate_state_row_list("trajectory_states", vec![vec![1.0, f64::INFINITY, 3.0]], 8)
                .expect_err("non-finite state rows should be rejected");

        assert!(err.to_string().contains("finite"));
    }
}
