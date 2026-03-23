use native_core::{
    frames,
    frames::{
        BatchFrameItemResult, BatchFrameResponse,
        groundtrack::{GroundTrack, GroundTrackTerminator},
    },
};
use numpy::{
    IntoPyArray, PyArray1, PyArray2, PyArray3,
    ndarray::{Array2, Array3},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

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

fn terminator_to_pydict_arrays<'py>(
    py: Python<'py>,
    gt: &GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item("lon", rows_to_pyarray2(py, &gt.lon, "ground_track['lon']")?)?;
    out.set_item("lat", rows_to_pyarray2(py, &gt.lat, "ground_track['lat']")?)?;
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

fn ground_track_to_pydict_arrays<'py>(
    py: Python<'py>,
    gt: &GroundTrack,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item("sc_lat", PyArray1::from_vec(py, gt.sc_lat.clone()))?;
    out.set_item("sc_lon", PyArray1::from_vec(py, gt.sc_lon.clone()))?;
    out.set_item("sc_r", PyArray1::from_vec(py, gt.sc_r.clone()))?;
    match &gt.terminator {
        Some(term) => {
            let term_dict = terminator_to_pydict_arrays(py, term)?;
            // Flatten terminator keys into the top-level dict for frontend compatibility
            for key in ["lon", "lat", "subsolar_lon", "subsolar_lat"] {
                if let Ok(val) = term_dict.get_item(key) {
                    if let Some(v) = val {
                        out.set_item(key, v)?;
                    }
                }
            }
        }
        None => {
            out.set_item("lon", py.None())?;
            out.set_item("lat", py.None())?;
            out.set_item("subsolar_lon", py.None())?;
            out.set_item("subsolar_lat", py.None())?;
        }
    }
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
    match result.ground_track.as_ref() {
        Some(gt) => out.set_item("ground_track", ground_track_to_pydict_arrays(py, gt)?)?,
        None => out.set_item("ground_track", py.None())?,
    }

    Ok(out)
}

pub(crate) fn pack_batch_frame_result<'py>(
    py: Python<'py>,
    response: BatchFrameResponse,
) -> PyResult<Bound<'py, PyDict>> {
    let (body_names, body_ephemeris) = ephemeris_bundle_to_pyarray3(py, &response.body_ephemeris)?;

    let out = PyDict::new(py);
    out.set_item("body_names", body_names)?;
    out.set_item("body_ephemeris", body_ephemeris)?;

    // Pack per-trajectory results as a list of (ndarray | None)
    let traj_list = pyo3::types::PyList::empty(py);
    let mut errors = pyo3::types::PyList::empty(py);
    for item in &response.trajectory_results {
        match item {
            BatchFrameItemResult::Ok(Some(states), _) => {
                traj_list.append(rows_to_pyarray2(py, states, "trajectory_states")?)?;
                errors.append(py.None())?;
            }
            BatchFrameItemResult::Ok(None, _) => {
                traj_list.append(py.None())?;
                errors.append(py.None())?;
            }
            BatchFrameItemResult::Err(e) => {
                traj_list.append(py.None())?;
                errors.append(e.to_string())?;
            }
        }
    }
    out.set_item("trajectory_states_list", traj_list)?;
    out.set_item("errors", errors)?;

    // Pack per-trajectory ground tracks
    let gt_list = pyo3::types::PyList::empty(py);
    for gt in &response.ground_tracks {
        match gt {
            Some(g) => gt_list.append(ground_track_to_pydict_arrays(py, g)?)?,
            None => gt_list.append(py.None())?,
        }
    }
    out.set_item("ground_tracks", gt_list)?;

    out.set_item("wall_time_ms", response.wall_time_ms)?;
    out.set_item("success_count", response.success_count())?;
    out.set_item("failure_count", response.failure_count())?;

    Ok(out)
}
