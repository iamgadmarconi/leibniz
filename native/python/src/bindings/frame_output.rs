use numpy::ndarray::{Array2, Array3};
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArray3};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyDict;

use native_core::frames;
use native_core::frames::groundtrack::GroundTrackTerminator;

fn rows_to_pyarray2<'py>(
    py: Python<'py>,
    rows: &[Vec<f64>],
    label: &str,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let n_rows = rows.len();
    let n_cols = rows.first().map_or(0, Vec::len);
    if rows.iter().any(|row| row.len() != n_cols) {
        return Err(PyValueError::new_err(format!(
            "{label} must be a rectangular 2D array"
        )));
    }
    let mut flat = Vec::with_capacity(n_rows * n_cols);
    for row in rows {
        flat.extend_from_slice(row);
    }
    let arr = Array2::from_shape_vec((n_rows, n_cols), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(arr.into_pyarray(py))
}

fn ephemeris_bundle_to_pyarray3<'py>(
    py: Python<'py>,
    body_ephemeris: &frames::FrameBundle,
) -> PyResult<(Vec<String>, Bound<'py, PyArray3<f64>>)> {
    let body_names = body_ephemeris.body_names();
    let n_bodies = body_names.len();
    let n_times = if let Some(first_name) = body_names.first() {
        body_ephemeris
            .body_positions(first_name)
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "transformed ephemeris is missing body '{}'",
                    first_name
                ))
            })?
            .len()
    } else {
        0
    };

    let mut flat = Vec::with_capacity(n_bodies * n_times * 3);
    for name in &body_names {
        let positions = body_ephemeris.body_positions(name).ok_or_else(|| {
            PyValueError::new_err(format!("transformed ephemeris is missing body '{}'", name))
        })?;
        if positions.len() != n_times {
            return Err(PyValueError::new_err(format!(
                "transformed ephemeris body '{}' length {} does not match expected {}",
                name,
                positions.len(),
                n_times
            )));
        }
        for position in positions {
            flat.extend_from_slice(position);
        }
    }

    let arr = Array3::from_shape_vec((n_bodies, n_times, 3), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok((body_names, arr.into_pyarray(py)))
}

pub(crate) fn groundtrack_to_pydict<'py>(
    py: Python<'py>,
    gt: &GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item("lon", gt.lon.clone())?;
    out.set_item("lat", gt.lat.clone())?;
    out.set_item("subsolar_lon", gt.subsolar_lon.clone())?;
    out.set_item("subsolar_lat", gt.subsolar_lat.clone())?;
    Ok(out)
}

fn groundtrack_to_pydict_arrays<'py>(
    py: Python<'py>,
    gt: &GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item(
        "lon",
        rows_to_pyarray2(py, &gt.lon, "ground_track_terminator['lon']")?,
    )?;
    out.set_item(
        "lat",
        rows_to_pyarray2(py, &gt.lat, "ground_track_terminator['lat']")?,
    )?;
    out.set_item(
        "subsolar_lon",
        PyArray1::from_vec(py, gt.subsolar_lon.clone()),
    )?;
    out.set_item(
        "subsolar_lat",
        PyArray1::from_vec(py, gt.subsolar_lat.clone()),
    )?;
    Ok(out)
}

pub(crate) fn pack_frame_result_arrays<'py>(
    py: Python<'py>,
    result: frames::FrameResult,
) -> PyResult<Bound<'py, PyDict>> {
    let (body_names, body_ephemeris) = ephemeris_bundle_to_pyarray3(py, &result.body_ephemeris)?;
    let out = PyDict::new(py);
    out.set_item("body_names", body_names)?;
    out.set_item("body_ephemeris", body_ephemeris)?;

    match result.trajectory_states.as_ref() {
        Some(states) => out.set_item(
            "trajectory_states",
            rows_to_pyarray2(py, states, "trajectory_states")?,
        )?,
        None => out.set_item("trajectory_states", py.None())?,
    }
    match result.ground_track_terminator.as_ref() {
        Some(gt) => out.set_item(
            "ground_track_terminator",
            groundtrack_to_pydict_arrays(py, gt)?,
        )?,
        None => out.set_item("ground_track_terminator", py.None())?,
    }

    Ok(out)
}
