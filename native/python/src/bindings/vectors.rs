use numpy::ndarray::Array3;
use numpy::{IntoPyArray, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use crate::bindings::frame_input::{
    extract_frame_params, py_ephemeris_to_bundle, py_states_to_vec,
};
use crate::bindings::py_errors::to_py_err;
use crate::bindings::spice::PySpiceBackend;
use native_core::frames;
use native_core::vectors::{frame_xyz_basis, lvlh_basis, FrameVectorsRequest};

fn basis_to_array3(basis: &[[[f64; 3]; 3]]) -> Array3<f64> {
    let n = basis.len();
    let mut arr = Array3::zeros((n, 3, 3));
    for (i, b) in basis.iter().enumerate() {
        for (j, row) in b.iter().enumerate() {
            for (k, &v) in row.iter().enumerate() {
                arr[[i, j, k]] = v;
            }
        }
    }
    arr
}

#[pyfunction]
#[pyo3(signature = (
    body_ephemeris,
    frame_type,
    reference_body,
    sample_times_et = None,
    frame_params = None
))]
fn compute_frame_xyz_basis<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    frame_type: &str,
    reference_body: &str,
    sample_times_et: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<Bound<'py, PyDict>> {
    let bundle = py_ephemeris_to_bundle(body_ephemeris)?;
    let n_times = bundle
        .bodies()
        .first()
        .map(|b| b.positions.len())
        .unwrap_or(0);
    let times: Vec<f64> = sample_times_et
        .map(|a| a.as_slice().unwrap_or_default().to_vec())
        .unwrap_or_else(|| (0..n_times).map(|i| i as f64).collect());

    if !times.is_empty() && times.len() != n_times {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "sample_times_et length {} does not match ephemeris length {}",
            times.len(),
            n_times
        )));
    }

    let ctx = frames::FrameContext {
        body_ephemeris: &bundle,
        trajectory_states: None,
        sample_times_et: Some(&times),
        trajectory_times_et: None,
    };

    let frame_params_map = extract_frame_params(frame_params)?;
    let spice_backend = PySpiceBackend::new(py).map_err(to_py_err)?;

    let result = frame_xyz_basis(
        Some(&spice_backend),
        frame_type,
        reference_body,
        &frame_params_map,
        &ctx,
    )
    .map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item("frame_type", result.frame_type)?;
    out.set_item("basis", basis_to_array3(&result.basis).into_pyarray(py))?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (
    trajectory_states,
    trajectory_times_et = None,
    ref_positions = None,
    ref_velocities = None,
    sample_times_et = None
))]
fn compute_lvlh_basis<'py>(
    py: Python<'py>,
    trajectory_states: PyReadonlyArray2<'py, f64>,
    trajectory_times_et: Option<PyReadonlyArray1<'py, f64>>,
    ref_positions: Option<PyReadonlyArray2<'py, f64>>,
    ref_velocities: Option<PyReadonlyArray2<'py, f64>>,
    sample_times_et: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<Bound<'py, PyDict>> {
    let arr = trajectory_states.as_array();
    let shape = arr.shape();
    let n_rows = shape[0];
    let n_cols = shape[1];
    let states_slice = trajectory_states.as_slice()?;
    let states: Vec<Vec<f64>> = (0..n_rows)
        .map(|i| {
            (0..n_cols)
                .map(|j| states_slice[i * n_cols + j])
                .collect()
        })
        .collect();

    let traj_times = trajectory_times_et
        .map(|a| a.as_slice().unwrap_or_default().to_vec());

    let ref_pos: Option<Vec<[f64; 3]>> = ref_positions.and_then(|a| {
        let arr = a.as_array();
        let shape = arr.shape();
        let rows = shape[0];
        let cols = shape.get(1).copied().unwrap_or(0);
        if cols < 3 {
            return None;
        }
        let s = a.as_slice().ok()?;
        Some(
            (0..rows)
                .map(|i| [s[i * cols], s[i * cols + 1], s[i * cols + 2]])
                .collect(),
        )
    });

    let ref_vel: Option<Vec<[f64; 3]>> = ref_velocities.and_then(|a| {
        let arr = a.as_array();
        let shape = arr.shape();
        let rows = shape[0];
        let cols = shape.get(1).copied().unwrap_or(0);
        if cols < 3 {
            return None;
        }
        let s = a.as_slice().ok()?;
        Some(
            (0..rows)
                .map(|i| [s[i * cols], s[i * cols + 1], s[i * cols + 2]])
                .collect(),
        )
    });

    let sample_times = sample_times_et.map(|a| a.as_slice().unwrap_or_default().to_vec());

    let result = lvlh_basis(
        &states,
        traj_times.as_deref(),
        ref_pos.as_deref(),
        ref_vel.as_deref(),
        sample_times.as_deref(),
    )
    .map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item("basis", basis_to_array3(&result.basis).into_pyarray(py))?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (
    body_ephemeris,
    frame_type,
    reference_body,
    trajectory_states = None,
    sample_times_et = None,
    trajectory_times_et = None,
    frame_params = None
))]
fn compute_frame_vectors<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    frame_type: &str,
    reference_body: &str,
    trajectory_states: Option<&Bound<'py, pyo3::types::PyList>>,
    sample_times_et: Option<PyReadonlyArray1<'py, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<Bound<'py, PyDict>> {
    let bundle = py_ephemeris_to_bundle(body_ephemeris)?;
    let states = py_states_to_vec(trajectory_states)?;
    let n_times = bundle
        .bodies()
        .first()
        .map(|b| b.positions.len())
        .unwrap_or(0);
    let times: Vec<f64> = sample_times_et
        .map(|a| a.as_slice().unwrap_or_default().to_vec())
        .unwrap_or_else(|| (0..n_times).map(|i| i as f64).collect());
    let traj_times = trajectory_times_et.map(|a| a.as_slice().unwrap_or_default().to_vec());

    if !times.is_empty() && times.len() != n_times {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "sample_times_et length {} does not match ephemeris length {}",
            times.len(),
            n_times
        )));
    }

    let request = FrameVectorsRequest {
        body_ephemeris: bundle,
        trajectory_states: states,
        sample_times_et: Some(times),
        trajectory_times_et: traj_times,
    };

    let frame_params_map = extract_frame_params(frame_params)?;
    let spice_backend = PySpiceBackend::new(py).map_err(to_py_err)?;

    let result = request
        .compute(
            Some(&spice_backend),
            frame_type,
            reference_body,
            frame_params_map,
        )
        .map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item("frame_type", result.frame_xyz.frame_type)?;
    out.set_item(
        "frame_xyz",
        basis_to_array3(&result.frame_xyz.basis).into_pyarray(py),
    )?;

    if let Some(lvlh) = result.lvlh {
        out.set_item("lvlh", basis_to_array3(&lvlh.basis).into_pyarray(py))?;
    } else {
        out.set_item("lvlh", py.None())?;
    }
    Ok(out)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_xyz_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_lvlh_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_vectors, m)?)?;
    Ok(())
}
