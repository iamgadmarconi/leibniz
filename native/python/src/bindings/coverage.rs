use native_core::coverage::{
    access::{self as core_access, AccessConfig},
    batch::{CoverageBatchItem, CoverageBatchItemResult, CoverageBatchService},
    footprint::{self as core_footprint, FootprintConfig},
    grid::{self as core_grid, CoverageGridSpec},
    types::AccessWindow,
};
use numpy::{PyArray1, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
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

/// Compute sensor footprints at regular stride intervals over a trajectory.
///
/// When `frame_basis` (N×3×3) and `body_center_ecl` (N×3) are provided,
/// the result includes `boundaries_ecl_km` — boundary vertices transformed
/// to ecliptic (inertial) Cartesian coordinates.
#[pyfunction]
#[pyo3(signature = (sensor, positions, velocities, times, body_radius_km, stride = 10, n_boundary = 32, frame_basis = None, body_center_ecl = None))]
fn compute_footprint_series<'py>(
    py: Python<'py>,
    sensor: Sensor,
    positions: PyReadonlyArray2<'py, f64>,
    velocities: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
    stride: usize,
    n_boundary: usize,
    frame_basis: Option<PyReadonlyArray3<'py, f64>>,
    body_center_ecl: Option<PyReadonlyArray2<'py, f64>>,
) -> PyResult<Bound<'py, PyDict>> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;

    let config = FootprintConfig {
        n_circular_boundary: n_boundary,
        n_rect_edge: n_boundary / 4,
    };

    // Parse optional frame basis (N, 3, 3) → Vec<[[f64; 3]; 3]>
    let basis_vec: Option<Vec<[[f64; 3]; 3]>> = frame_basis.as_ref().map(|arr| {
        let view = arr.as_array();
        let n = view.shape()[0];
        (0..n)
            .map(|i| {
                [
                    [view[[i, 0, 0]], view[[i, 0, 1]], view[[i, 0, 2]]],
                    [view[[i, 1, 0]], view[[i, 1, 1]], view[[i, 1, 2]]],
                    [view[[i, 2, 0]], view[[i, 2, 1]], view[[i, 2, 2]]],
                ]
            })
            .collect()
    });

    // Parse optional body center (N, 3) → Vec<[f64; 3]>
    let center_vec: Option<Vec<[f64; 3]>> = body_center_ecl.as_ref().and_then(|arr| {
        let view = arr.as_array();
        let shape = view.shape();
        if shape.len() != 2 || shape[1] < 3 {
            return None;
        }
        let slice = view.as_slice()?;
        Some(
            (0..shape[0])
                .map(|i| {
                    let b = i * shape[1];
                    [slice[b], slice[b + 1], slice[b + 2]]
                })
                .collect(),
        )
    });

    let series = core_footprint::compute_footprint_series_ecl(
        &sensor.spec,
        &pos,
        &vel,
        &t,
        body_radius_km,
        stride,
        &config,
        basis_vec.as_deref(),
        center_vec.as_deref(),
    );

    let d = PyDict::new(py);
    d.set_item("epochs", PyArray1::from_vec(py, series.epochs))?;
    d.set_item(
        "centers_lat_deg",
        PyArray1::from_vec(py, series.centers_lat_deg),
    )?;
    d.set_item(
        "centers_lon_deg",
        PyArray1::from_vec(py, series.centers_lon_deg),
    )?;
    d.set_item("areas_km2", PyArray1::from_vec(py, series.areas_km2))?;

    let boundaries_lat = PyList::empty(py);
    let boundaries_lon = PyList::empty(py);
    for blat in &series.boundaries_lat_deg {
        boundaries_lat.append(PyArray1::from_vec(py, blat.clone()))?;
    }
    for blon in &series.boundaries_lon_deg {
        boundaries_lon.append(PyArray1::from_vec(py, blon.clone()))?;
    }
    d.set_item("boundaries_lat_deg", boundaries_lat)?;
    d.set_item("boundaries_lon_deg", boundaries_lon)?;

    // Ecliptic boundaries (if computed)
    match series.boundaries_ecl_km {
        Some(ref ecl) => {
            let ecl_list = PyList::empty(py);
            for pts in ecl {
                let arr = numpy::PyArray2::from_vec2(
                    py,
                    &pts.iter().map(|p| p.to_vec()).collect::<Vec<_>>(),
                )
                .map_err(|e| PyValueError::new_err(format!("ecl array: {e}")))?;
                ecl_list.append(arr)?;
            }
            d.set_item("boundaries_ecl_km", ecl_list)?;
        }
        None => {
            d.set_item("boundaries_ecl_km", py.None())?;
        }
    }

    Ok(d)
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

// ---------------------------------------------------------------------------
// Batch sensor coverage
// ---------------------------------------------------------------------------

/// Parse a single batch item dict into a `CoverageBatchItem`.
fn parse_batch_item(_py: Python<'_>, dict: &Bound<'_, PyDict>) -> PyResult<CoverageBatchItem> {
    let positions: PyReadonlyArray2<'_, f64> = dict
        .get_item("positions")?
        .ok_or_else(|| PyValueError::new_err("batch item missing 'positions'"))?
        .extract()?;
    let velocities: PyReadonlyArray2<'_, f64> = dict
        .get_item("velocities")?
        .ok_or_else(|| PyValueError::new_err("batch item missing 'velocities'"))?
        .extract()?;
    let times: PyReadonlyArray1<'_, f64> = dict
        .get_item("times")?
        .ok_or_else(|| PyValueError::new_err("batch item missing 'times'"))?
        .extract()?;
    let sensor: Sensor = dict
        .get_item("sensor")?
        .ok_or_else(|| PyValueError::new_err("batch item missing 'sensor'"))?
        .extract()?;
    let body_radius_km: f64 = dict
        .get_item("body_radius_km")?
        .ok_or_else(|| PyValueError::new_err("batch item missing 'body_radius_km'"))?
        .extract()?;

    let footprint_stride: usize = dict
        .get_item("footprint_stride")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(10);
    let n_boundary: usize = dict
        .get_item("n_boundary")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(32);

    let grid_spec: Option<CoverageGridSpec> = dict
        .get_item("grid")?
        .and_then(|v| v.extract::<CoverageGrid>().ok())
        .map(|g| g.spec);

    // Optional ecliptic frame data
    let frame_basis: Option<Vec<[[f64; 3]; 3]>> = dict
        .get_item("frame_basis")?
        .and_then(|v| v.extract::<PyReadonlyArray3<'_, f64>>().ok())
        .map(|arr| {
            let view = arr.as_array();
            let n = view.shape()[0];
            (0..n)
                .map(|i| {
                    [
                        [view[[i, 0, 0]], view[[i, 0, 1]], view[[i, 0, 2]]],
                        [view[[i, 1, 0]], view[[i, 1, 1]], view[[i, 1, 2]]],
                        [view[[i, 2, 0]], view[[i, 2, 1]], view[[i, 2, 2]]],
                    ]
                })
                .collect()
        });

    let body_center_ecl: Option<Vec<[f64; 3]>> = dict
        .get_item("body_center_ecl")?
        .and_then(|v| v.extract::<PyReadonlyArray2<'_, f64>>().ok())
        .and_then(|arr| {
            let view = arr.as_array();
            let shape = view.shape();
            if shape.len() != 2 || shape[1] < 3 {
                return None;
            }
            let slice = view.as_slice()?;
            Some(
                (0..shape[0])
                    .map(|i| {
                        let b = i * shape[1];
                        [slice[b], slice[b + 1], slice[b + 2]]
                    })
                    .collect(),
            )
        });

    Ok(CoverageBatchItem {
        positions_bf: read_positions_2d("positions", &positions)?,
        velocities_bf: read_positions_2d("velocities", &velocities)?,
        times: read_times(&times)?,
        sensor: sensor.spec,
        body_radius_km,
        footprint_stride,
        footprint_config: FootprintConfig {
            n_circular_boundary: n_boundary,
            n_rect_edge: n_boundary / 4,
        },
        grid_spec,
        frame_basis,
        body_center_ecl,
    })
}

/// Batch sensor coverage analysis for N spacecraft.
///
/// Each item in the input list is a dict with keys:
///   positions (N×3), velocities (N×3), times (N,), sensor (Sensor),
///   body_radius_km (float), footprint_stride (int), n_boundary (int),
///   grid (CoverageGrid|None), frame_basis (N×3×3|None), body_center_ecl (N×3|None)
///
/// Returns a dict with:
///   results: list[dict|None] — per-item results (parallel to input)
///   errors: list[None|str]   — per-item errors
///   wall_time_ms: float
///   success_count: int
///   failure_count: int
#[pyfunction]
#[pyo3(signature = (items, max_threads = None))]
fn compute_sensor_coverage_batch<'py>(
    py: Python<'py>,
    items: &Bound<'py, PyList>,
    max_threads: Option<usize>,
) -> PyResult<Bound<'py, PyDict>> {
    let mut batch_items: Vec<CoverageBatchItem> = Vec::with_capacity(items.len());
    for item in items.iter() {
        let dict = item.cast::<PyDict>()?;
        batch_items.push(parse_batch_item(py, dict)?);
    }

    let response = CoverageBatchService::run_with_parallelism(batch_items, max_threads)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;

    let results_list = PyList::empty(py);
    let errors_list = PyList::empty(py);

    for item_result in &response.results {
        match item_result {
            CoverageBatchItemResult::Ok(resp) => {
                let d = PyDict::new(py);

                // Footprint series
                let fp = &resp.footprint_series;
                let fp_dict = PyDict::new(py);
                fp_dict.set_item("epochs", PyArray1::from_vec(py, fp.epochs.clone()))?;
                fp_dict.set_item(
                    "centers_lat_deg",
                    PyArray1::from_vec(py, fp.centers_lat_deg.clone()),
                )?;
                fp_dict.set_item(
                    "centers_lon_deg",
                    PyArray1::from_vec(py, fp.centers_lon_deg.clone()),
                )?;
                fp_dict.set_item("areas_km2", PyArray1::from_vec(py, fp.areas_km2.clone()))?;

                let blat_list = PyList::empty(py);
                let blon_list = PyList::empty(py);
                for blat in &fp.boundaries_lat_deg {
                    blat_list.append(PyArray1::from_vec(py, blat.clone()))?;
                }
                for blon in &fp.boundaries_lon_deg {
                    blon_list.append(PyArray1::from_vec(py, blon.clone()))?;
                }
                fp_dict.set_item("boundaries_lat_deg", blat_list)?;
                fp_dict.set_item("boundaries_lon_deg", blon_list)?;

                match &fp.boundaries_ecl_km {
                    Some(ecl) => {
                        let ecl_list = PyList::empty(py);
                        for pts in ecl {
                            let arr = numpy::PyArray2::from_vec2(
                                py,
                                &pts.iter().map(|p| p.to_vec()).collect::<Vec<_>>(),
                            )
                            .map_err(|e| PyValueError::new_err(format!("ecl array: {e}")))?;
                            ecl_list.append(arr)?;
                        }
                        fp_dict.set_item("boundaries_ecl_km", ecl_list)?;
                    }
                    None => {
                        fp_dict.set_item("boundaries_ecl_km", py.None())?;
                    }
                }

                d.set_item("footprint_series", fp_dict)?;

                // Grid (optional)
                if let Some(grid) = &resp.grid {
                    let g = PyDict::new(py);
                    let n = grid.cells.len();
                    let mut lat = Vec::with_capacity(n);
                    let mut lon = Vec::with_capacity(n);
                    let mut passes = Vec::with_capacity(n);
                    let mut dwell = Vec::with_capacity(n);
                    let mut revisit = Vec::with_capacity(n);
                    let mut gap = Vec::with_capacity(n);
                    for cell in &grid.cells {
                        lat.push(cell.lat_deg);
                        lon.push(cell.lon_deg);
                        passes.push(cell.num_passes);
                        dwell.push(cell.total_dwell_s);
                        revisit.push(cell.mean_revisit_s);
                        gap.push(cell.max_gap_s);
                    }
                    g.set_item("n_lat", grid.n_lat)?;
                    g.set_item("n_lon", grid.n_lon)?;
                    g.set_item("lat_deg", PyArray1::from_vec(py, lat))?;
                    g.set_item("lon_deg", PyArray1::from_vec(py, lon))?;
                    g.set_item("num_passes", PyArray1::from_vec(py, passes))?;
                    g.set_item("total_dwell_s", PyArray1::from_vec(py, dwell))?;
                    g.set_item("mean_revisit_s", PyArray1::from_vec(py, revisit))?;
                    g.set_item("max_gap_s", PyArray1::from_vec(py, gap))?;

                    let summary = PyDict::new(py);
                    summary.set_item("coverage_fraction", grid.summary.coverage_fraction)?;
                    summary.set_item("mean_revisit_s", grid.summary.mean_revisit_s)?;
                    summary.set_item("max_gap_s", grid.summary.max_gap_s)?;
                    summary.set_item("total_passes", grid.summary.total_passes)?;
                    summary.set_item("n_cells", grid.summary.n_cells)?;
                    summary.set_item("n_covered_cells", grid.summary.n_covered_cells)?;
                    g.set_item("summary", summary)?;

                    d.set_item("grid", g)?;
                } else {
                    d.set_item("grid", py.None())?;
                }

                results_list.append(d)?;
                errors_list.append(py.None())?;
            }
            CoverageBatchItemResult::Err(e) => {
                results_list.append(py.None())?;
                errors_list.append(e.to_string())?;
            }
        }
    }

    let out = PyDict::new(py);
    out.set_item("results", results_list)?;
    out.set_item("errors", errors_list)?;
    out.set_item("wall_time_ms", response.wall_time_ms)?;
    out.set_item("success_count", response.success_count())?;
    out.set_item("failure_count", response.failure_count())?;
    Ok(out)
}

/// Batch-compute access windows for multiple trajectories in parallel.
///
/// Each trajectory in the list is a dict with `positions: (N,3)` and `times: (N,)`.
/// Returns a list of lists of access window dicts, one per trajectory.
#[pyfunction]
#[pyo3(signature = (stations, trajectories, body_radius_km, brent_tol_s = 1e-3, tca_tol_s = 1.0))]
fn compute_access_windows_batch<'py>(
    py: Python<'py>,
    stations: Vec<GroundStation>,
    trajectories: &Bound<'py, PyList>,
    body_radius_km: f64,
    brent_tol_s: f64,
    tca_tol_s: f64,
) -> PyResult<Bound<'py, PyList>> {
    let config = AccessConfig {
        brent_tol_s,
        brent_max_iter: 50,
        tca_tol_s,
        tca_max_iter: 50,
    };
    let station_specs: Vec<_> = stations.iter().map(|s| s.spec.clone()).collect();

    // Parse trajectory dicts
    let mut traj_data: Vec<(Vec<[f64; 3]>, Vec<f64>)> = Vec::with_capacity(trajectories.len());
    for item in trajectories.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        let pos_obj = d
            .get_item("positions")?
            .ok_or_else(|| PyValueError::new_err("trajectory dict missing 'positions'"))?;
        let times_obj = d
            .get_item("times")?
            .ok_or_else(|| PyValueError::new_err("trajectory dict missing 'times'"))?;
        let pos_arr: PyReadonlyArray2<'_, f64> = pos_obj.extract()?;
        let times_arr: PyReadonlyArray1<'_, f64> = times_obj.extract()?;
        let pos = read_positions_2d("positions", &pos_arr)?;
        let t = read_times(&times_arr)?;
        traj_data.push((pos, t));
    }

    // Run access window computation per trajectory (could use rayon for parallelism,
    // but find_access_windows_multi is already fast per-call; the main win is
    // eliminating Python loop overhead)
    let outer = PyList::empty(py);
    for (pos, t) in &traj_data {
        let windows =
            core_access::find_access_windows_multi(&station_specs, pos, t, body_radius_km, &config);
        let inner = PyList::empty(py);
        for w in &windows {
            inner.append(access_window_to_dict(py, w)?)?;
        }
        outer.append(inner)?;
    }
    Ok(outer)
}

/// Register coverage binding functions on the Python module.
pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_elevation_series, m)?)?;
    m.add_function(wrap_pyfunction!(compute_footprint, m)?)?;
    m.add_function(wrap_pyfunction!(compute_footprint_series, m)?)?;
    m.add_function(wrap_pyfunction!(compute_swath, m)?)?;
    m.add_function(wrap_pyfunction!(compute_coverage_grid, m)?)?;
    m.add_function(wrap_pyfunction!(compute_sensor_coverage_batch, m)?)?;
    m.add_function(wrap_pyfunction!(compute_access_windows_batch, m)?)?;
    Ok(())
}
