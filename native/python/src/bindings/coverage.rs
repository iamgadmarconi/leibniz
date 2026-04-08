use native_core::coverage::{
    access::{self as core_access, AccessConfig},
    batch::{CoverageBatchItem, CoverageBatchService},
    footprint::{self as core_footprint, FootprintConfig},
    grid::{self as core_grid, CoverageGridSpec},
};
use numpy::{PyArray1, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::types::{
    coverage::{CoverageGrid, GroundStation, Sensor},
    coverage_result::{
        AccessWindowResult, CoverageBatchResult, CoverageGridResult, FootprintResult,
        FootprintSeriesResult, SwathResult,
    },
};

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

fn read_times(arr: &PyReadonlyArray1<'_, f64>) -> PyResult<Vec<f64>> {
    Ok(arr.as_array().iter().copied().collect())
}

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
) -> PyResult<Vec<AccessWindowResult>> {
    let pos = read_positions_2d("positions", &positions)?;
    let t = read_times(&times)?;
    let config = AccessConfig {
        brent_tol_s,
        brent_max_iter: 50,
        tca_tol_s,
        tca_max_iter: 50,
    };
    let station_specs: Vec<_> = stations.iter().map(|s| s.spec.clone()).collect();
    let windows = py.detach(move || {
        core_access::find_access_windows_multi(&station_specs, &pos, &t, body_radius_km, &config)
    });
    Ok(windows.iter().map(AccessWindowResult::from_core).collect())
}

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

#[pyfunction]
#[pyo3(signature = (sensor, position, velocity, body_radius_km, epoch_s = 0.0, n_boundary = 64))]
fn compute_footprint(
    sensor: Sensor,
    position: [f64; 3],
    velocity: [f64; 3],
    body_radius_km: f64,
    epoch_s: f64,
    n_boundary: usize,
) -> PyResult<Option<FootprintResult>> {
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
    Ok(Some(FootprintResult {
        epoch_s: fp.epoch_s,
        center_lat_deg: fp.center.lat_rad.to_degrees(),
        center_lon_deg: fp.center.lon_rad.to_degrees(),
        area_km2: fp.area_km2,
        boundary_lat_deg: fp.boundary.iter().map(|p| p.lat_rad.to_degrees()).collect(),
        boundary_lon_deg: fp.boundary.iter().map(|p| p.lon_rad.to_degrees()).collect(),
    }))
}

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
) -> PyResult<FootprintSeriesResult> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;
    let config = FootprintConfig {
        n_circular_boundary: n_boundary,
        n_rect_edge: n_boundary / 4,
    };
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
    let sensor_spec = sensor.spec;
    let series = py.detach(move || {
        core_footprint::compute_footprint_series_ecl(
            &sensor_spec,
            &pos,
            &vel,
            &t,
            body_radius_km,
            stride,
            &config,
            basis_vec.as_deref(),
            center_vec.as_deref(),
        )
    });
    Ok(FootprintSeriesResult::from_core(series))
}

#[pyfunction]
fn compute_swath<'py>(
    sensor: Sensor,
    positions: PyReadonlyArray2<'py, f64>,
    velocities: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
) -> PyResult<SwathResult> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;
    let strip = core_footprint::compute_swath(&sensor.spec, &pos, &vel, &t, body_radius_km);
    Ok(SwathResult::from_core(strip))
}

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
) -> PyResult<CoverageGridResult> {
    let pos = read_positions_2d("positions", &positions)?;
    let vel = read_positions_2d("velocities", &velocities)?;
    let t = read_times(&times)?;
    let grid_spec = grid.map(|g| g.spec).unwrap_or_default();
    let sensor_spec = sensor.spec;
    let result = py.detach(move || {
        core_grid::compute_coverage_grid(&sensor_spec, &pos, &vel, &t, body_radius_km, &grid_spec)
    });
    Ok(CoverageGridResult::from_core(&result))
}

fn parse_batch_item(_py: Python<'_>, dict: &Bound<'_, PyDict>) -> PyResult<CoverageBatchItem> {
    let positions: PyReadonlyArray2<'_, f64> = dict
        .get_item("positions")?
        .ok_or_else(|| PyValueError::new_err("missing positions"))?
        .extract()?;
    let velocities: PyReadonlyArray2<'_, f64> = dict
        .get_item("velocities")?
        .ok_or_else(|| PyValueError::new_err("missing velocities"))?
        .extract()?;
    let times: PyReadonlyArray1<'_, f64> = dict
        .get_item("times")?
        .ok_or_else(|| PyValueError::new_err("missing times"))?
        .extract()?;
    let sensor: Sensor = dict
        .get_item("sensor")?
        .ok_or_else(|| PyValueError::new_err("missing sensor"))?
        .extract()?;
    let body_radius_km: f64 = dict
        .get_item("body_radius_km")?
        .ok_or_else(|| PyValueError::new_err("missing body_radius_km"))?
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

#[pyfunction]
#[pyo3(signature = (items, max_threads = None))]
fn compute_sensor_coverage_batch<'py>(
    py: Python<'py>,
    items: &Bound<'py, PyList>,
    max_threads: Option<usize>,
) -> PyResult<CoverageBatchResult> {
    let mut batch_items: Vec<CoverageBatchItem> = Vec::with_capacity(items.len());
    for item in items.iter() {
        let dict = item.cast::<PyDict>()?;
        batch_items.push(parse_batch_item(py, dict)?);
    }
    let response = py
        .detach(move || CoverageBatchService::run_with_parallelism(batch_items, max_threads))
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(CoverageBatchResult::from_batch(
        &response.results,
        response.wall_time_ms as f64,
    ))
}

#[pyfunction]
#[pyo3(signature = (stations, trajectories, body_radius_km, brent_tol_s = 1e-3, tca_tol_s = 1.0))]
fn compute_access_windows_batch<'py>(
    py: Python<'py>,
    stations: Vec<GroundStation>,
    trajectories: &Bound<'py, PyList>,
    body_radius_km: f64,
    brent_tol_s: f64,
    tca_tol_s: f64,
) -> PyResult<Vec<Vec<AccessWindowResult>>> {
    let config = AccessConfig {
        brent_tol_s,
        brent_max_iter: 50,
        tca_tol_s,
        tca_max_iter: 50,
    };
    let station_specs: Vec<_> = stations.iter().map(|s| s.spec.clone()).collect();
    let mut traj_data: Vec<(Vec<[f64; 3]>, Vec<f64>)> = Vec::with_capacity(trajectories.len());
    for item in trajectories.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        let pos_arr: PyReadonlyArray2<'_, f64> = d
            .get_item("positions")?
            .ok_or_else(|| PyValueError::new_err("missing positions"))?
            .extract()?;
        let times_arr: PyReadonlyArray1<'_, f64> = d
            .get_item("times")?
            .ok_or_else(|| PyValueError::new_err("missing times"))?
            .extract()?;
        traj_data.push((
            read_positions_2d("positions", &pos_arr)?,
            read_times(&times_arr)?,
        ));
    }
    let raw_results = py.detach(move || {
        traj_data
            .iter()
            .map(|(pos, t)| {
                core_access::find_access_windows_multi(
                    &station_specs,
                    pos,
                    t,
                    body_radius_km,
                    &config,
                )
            })
            .collect::<Vec<_>>()
    });
    Ok(raw_results
        .iter()
        .map(|windows| windows.iter().map(AccessWindowResult::from_core).collect())
        .collect())
}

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
