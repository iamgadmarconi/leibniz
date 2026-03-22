use native_core::coverage::{
    access::{self as core_access, AccessConfig},
    footprint::{self as core_footprint, FootprintConfig},
    grid::{self as core_grid},
    types::AccessWindow,
};
use numpy::{PyArray1, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::types::coverage::{CoverageGrid, GroundStation, Sensor};

// ---------------------------------------------------------------------------
// Input helpers
// ---------------------------------------------------------------------------

/// Read an (N, 3) numpy array into `Vec<[f64; 3]>`.
fn read_positions_2d(name: &str, arr: &PyReadonlyArray2<'_, f64>) -> PyResult<Vec<[f64; 3]>> {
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

/// Read a 1D numpy array into `Vec<f64>`.
fn read_times(arr: &PyReadonlyArray1<'_, f64>) -> PyResult<Vec<f64>> {
    Ok(arr.as_array().iter().copied().collect())
}

// ---------------------------------------------------------------------------
// Output helpers
// ---------------------------------------------------------------------------

/// Convert an `AccessWindow` to a Python dict (angles in degrees).
fn access_window_to_dict<'py>(py: Python<'py>, w: &AccessWindow) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("station_id", &w.station_id)?;
    d.set_item("aos_s", w.aos_epoch_s)?;
    d.set_item("los_s", w.los_epoch_s)?;
    d.set_item("tca_s", w.tca_epoch_s)?;
    d.set_item("duration_s", w.duration_s())?;
    d.set_item("max_elevation_deg", w.max_elevation_rad.to_degrees())?;
    d.set_item("aos_azimuth_deg", w.aos_azimuth_rad.to_degrees())?;
    d.set_item("los_azimuth_deg", w.los_azimuth_rad.to_degrees())?;
    d.set_item("tca_range_km", w.tca_range_km)?;
    Ok(d)
}

// ---------------------------------------------------------------------------
// Binding functions
// ---------------------------------------------------------------------------

/// Compute ground station access windows for a satellite trajectory.
#[pyfunction]
#[pyo3(signature = (stations, positions, times, body_radius_km, brent_tol_s = 1e-3, tca_tol_s = 1.0))]
fn compute_access_windows<'py>(
    py: Python<'py>,
    stations: Vec<GroundStation>,
    positions: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
    brent_tol_s: f64,
    tca_tol_s: f64,
) -> PyResult<Bound<'py, PyList>> {
    let pos = read_positions_2d("positions", &positions)?;
    let t = read_times(&times)?;
    let config = AccessConfig {
        brent_tol_s,
        brent_max_iter: 50,
        tca_tol_s,
        tca_max_iter: 50,
    };

    let station_specs: Vec<_> = stations.iter().map(|s| s.spec.clone()).collect();
    let windows =
        core_access::find_access_windows_multi(&station_specs, &pos, &t, body_radius_km, &config);

    let list = PyList::empty(py);
    for w in &windows {
        list.append(access_window_to_dict(py, w)?)?;
    }
    Ok(list)
}

/// Compute elevation angle series from a ground station.
#[pyfunction]
fn compute_elevation_series<'py>(
    py: Python<'py>,
    station: GroundStation,
    positions: PyReadonlyArray2<'py, f64>,
    body_radius_km: f64,
) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let pos = read_positions_2d("positions", &positions)?;
    let elevations = core_access::compute_elevation_series(&station.spec, &pos, body_radius_km);
    let degrees: Vec<f64> = elevations.iter().map(|e| e.to_degrees()).collect();
    Ok(PyArray1::from_vec(py, degrees))
}

/// Compute instantaneous sensor footprint.
#[pyfunction]
#[pyo3(signature = (sensor, position, velocity, body_radius_km, epoch_s = 0.0, n_boundary = 64))]
fn compute_footprint<'py>(
    py: Python<'py>,
    sensor: Sensor,
    position: [f64; 3],
    velocity: [f64; 3],
    body_radius_km: f64,
    epoch_s: f64,
    n_boundary: usize,
) -> PyResult<Option<Bound<'py, PyDict>>> {
    let config = FootprintConfig {
        n_circular_boundary: n_boundary,
        n_rect_edge: n_boundary / 4,
    };

    let fp = core_footprint::compute_footprint(
        &sensor.spec,
        position,
        velocity,
        body_radius_km,
        epoch_s,
        &config,
    );

    let Some(fp) = fp else { return Ok(None) };

    let d = PyDict::new(py);
    d.set_item("epoch_s", fp.epoch_s)?;
    d.set_item("center_lat_deg", fp.center.lat_rad.to_degrees())?;
    d.set_item("center_lon_deg", fp.center.lon_rad.to_degrees())?;
    d.set_item("area_km2", fp.area_km2)?;

    let blat: Vec<f64> = fp.boundary.iter().map(|p| p.lat_rad.to_degrees()).collect();
    let blon: Vec<f64> = fp.boundary.iter().map(|p| p.lon_rad.to_degrees()).collect();
    d.set_item("boundary_lat_deg", PyArray1::from_vec(py, blat))?;
    d.set_item("boundary_lon_deg", PyArray1::from_vec(py, blon))?;

    Ok(Some(d))
}

/// Compute sensor swath strip over a trajectory.
#[pyfunction]
fn compute_swath<'py>(
    py: Python<'py>,
    sensor: Sensor,
    positions: PyReadonlyArray2<'py, f64>,
    velocities: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;

    let strip = core_footprint::compute_swath(&sensor.spec, &pos, &vel, &t, body_radius_km);

    let d = PyDict::new(py);
    d.set_item("epochs", PyArray1::from_vec(py, strip.epochs))?;
    d.set_item(
        "center_lat_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.center_lat)),
    )?;
    d.set_item(
        "center_lon_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.center_lon)),
    )?;
    d.set_item(
        "left_lat_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.left_lat)),
    )?;
    d.set_item(
        "left_lon_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.left_lon)),
    )?;
    d.set_item(
        "right_lat_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.right_lat)),
    )?;
    d.set_item(
        "right_lon_deg",
        PyArray1::from_vec(py, to_degrees_vec(strip.right_lon)),
    )?;
    d.set_item(
        "swath_width_km",
        PyArray1::from_vec(py, strip.swath_width_km),
    )?;
    Ok(d)
}

/// Compute coverage grid for a satellite trajectory.
#[pyfunction]
#[pyo3(signature = (sensor, positions, velocities, times, body_radius_km, grid = None))]
fn compute_coverage_grid<'py>(
    py: Python<'py>,
    sensor: Sensor,
    positions: PyReadonlyArray2<'py, f64>,
    velocities: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
    grid: Option<CoverageGrid>,
) -> PyResult<Bound<'py, PyDict>> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;
    let grid_spec = grid.map(|g| g.spec).unwrap_or_default();

    let result =
        core_grid::compute_coverage_grid(&sensor.spec, &pos, &vel, &t, body_radius_km, &grid_spec);

    // Build cells as columnar arrays (parallel arrays for numpy)
    let n = result.cells.len();
    let mut lat_deg = Vec::with_capacity(n);
    let mut lon_deg = Vec::with_capacity(n);
    let mut num_passes = Vec::with_capacity(n);
    let mut total_dwell_s = Vec::with_capacity(n);
    let mut mean_revisit_s = Vec::with_capacity(n);
    let mut max_gap_s = Vec::with_capacity(n);

    for cell in &result.cells {
        lat_deg.push(cell.lat_deg);
        lon_deg.push(cell.lon_deg);
        num_passes.push(cell.num_passes);
        total_dwell_s.push(cell.total_dwell_s);
        mean_revisit_s.push(cell.mean_revisit_s);
        max_gap_s.push(cell.max_gap_s);
    }

    let cells_dict = PyDict::new(py);
    cells_dict.set_item("lat_deg", PyArray1::from_vec(py, lat_deg))?;
    cells_dict.set_item("lon_deg", PyArray1::from_vec(py, lon_deg))?;
    cells_dict.set_item("num_passes", PyArray1::from_vec(py, num_passes))?;
    cells_dict.set_item("total_dwell_s", PyArray1::from_vec(py, total_dwell_s))?;
    cells_dict.set_item("mean_revisit_s", PyArray1::from_vec(py, mean_revisit_s))?;
    cells_dict.set_item("max_gap_s", PyArray1::from_vec(py, max_gap_s))?;

    let summary = PyDict::new(py);
    summary.set_item("coverage_fraction", result.summary.coverage_fraction)?;
    summary.set_item("mean_revisit_s", result.summary.mean_revisit_s)?;
    summary.set_item("max_gap_s", result.summary.max_gap_s)?;
    summary.set_item("total_passes", result.summary.total_passes)?;
    summary.set_item("n_cells", result.summary.n_cells)?;
    summary.set_item("n_covered_cells", result.summary.n_covered_cells)?;

    let out = PyDict::new(py);
    out.set_item("cells", cells_dict)?;
    out.set_item("n_lat", result.n_lat)?;
    out.set_item("n_lon", result.n_lon)?;
    out.set_item("summary", summary)?;
    Ok(out)
}

fn to_degrees_vec(radians: Vec<f64>) -> Vec<f64> {
    radians.into_iter().map(f64::to_degrees).collect()
}

/// Register coverage binding functions on the Python module.
pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_elevation_series, m)?)?;
    m.add_function(wrap_pyfunction!(compute_footprint, m)?)?;
    m.add_function(wrap_pyfunction!(compute_swath, m)?)?;
    m.add_function(wrap_pyfunction!(compute_coverage_grid, m)?)?;
    Ok(())
}
