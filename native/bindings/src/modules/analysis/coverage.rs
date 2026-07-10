use native_core::{
    analysis::{
        budget::{
            AnalysisBudget, MAX_ACCESS_REFINEMENT_ITERATIONS, MAX_ANALYSIS_SAMPLES,
            MAX_ANALYSIS_WORK, MAX_COVERAGE_CELLS, MAX_FOOTPRINT_BOUNDARY_POINTS,
            MAX_FOOTPRINT_VERTICES,
        },
        coverage::{
            CoverageGridRequest, CoverageSampleSeries, CoverageSampleShape, FootprintSeriesRequest,
            batch::{CoverageBatchItem, CoverageBatchService, MAX_BATCH_COVERAGE_SIZE},
            footprint::{self as core_footprint, FootprintConfig},
        },
    },
    runtime::parallelism::ParallelismLimit,
};
use numpy::{PyArray1, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyBool, PyDict, PyList, PyModule},
};

use crate::{
    support::{
        py_arrays::{
            parse_basis_matrices_3d, parse_positions_2d, parse_vec3_prefix_2d,
            validate_finite_array,
        },
        py_errors::to_py_err,
        time_span::absolute_time_span,
    },
    types::{
        analysis::{
            budget::PyAnalysisBudget,
            coverage::{CoverageGrid, GroundStation, Sensor},
            coverage_result::{
                CoverageBatchResult, FootprintResult, FootprintSeriesResult, SwathResult,
            },
        },
        dynamics::trajectory::Trajectory as PyTrajectory,
        mission::scenario_spec::PyScenarioSpec,
    },
};

fn validate_analysis_sample_count(
    label: &str,
    count: usize,
    budget: AnalysisBudget,
) -> PyResult<()> {
    if count == 0 {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least one sample"
        )));
    }
    if count > budget.max_samples() {
        return Err(PyValueError::new_err(format!(
            "{label} sample count {count} exceeds the supported limit of {}",
            budget.max_samples()
        )));
    }
    Ok(())
}

fn footprint_config(n_boundary: usize) -> PyResult<FootprintConfig> {
    FootprintConfig::from_boundary_points(n_boundary).map_err(to_py_err)
}

fn validate_body_radius(body_radius_km: f64) -> PyResult<()> {
    if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
        return Err(PyValueError::new_err(
            "body_radius_km must be finite and greater than zero",
        ));
    }
    Ok(())
}

fn preflight_sample_cardinality(
    positions: &PyReadonlyArray2<'_, f64>,
    velocities: &PyReadonlyArray2<'_, f64>,
    times: &PyReadonlyArray1<'_, f64>,
    frame_basis: Option<&PyReadonlyArray3<'_, f64>>,
    body_center_ecl: Option<&PyReadonlyArray2<'_, f64>>,
    budget: AnalysisBudget,
) -> PyResult<CoverageSampleShape> {
    let positions_view = positions.as_array();
    let velocities_view = velocities.as_array();
    CoverageSampleShape::validate(
        positions_view.nrows(),
        velocities_view.nrows(),
        times.as_array().len(),
        frame_basis.map(|array| array.as_array().shape()[0]),
        body_center_ecl.map(|array| array.as_array().nrows()),
        budget,
    )
    .map_err(to_py_err)
}

fn preflight_sample_shape(
    positions: &PyReadonlyArray2<'_, f64>,
    velocities: &PyReadonlyArray2<'_, f64>,
    times: &PyReadonlyArray1<'_, f64>,
    frame_basis: Option<&PyReadonlyArray3<'_, f64>>,
    body_center_ecl: Option<&PyReadonlyArray2<'_, f64>>,
    budget: AnalysisBudget,
) -> PyResult<CoverageSampleShape> {
    let shape = preflight_sample_cardinality(
        positions,
        velocities,
        times,
        frame_basis,
        body_center_ecl,
        budget,
    )?;
    let positions_view = positions.as_array();
    let velocities_view = velocities.as_array();
    if positions_view.ncols() < 3 {
        return Err(PyValueError::new_err(format!(
            "positions must have at least 3 columns, got shape {:?}",
            positions_view.shape()
        )));
    }
    if velocities_view.ncols() < 3 {
        return Err(PyValueError::new_err(format!(
            "velocities must have at least 3 columns, got shape {:?}",
            velocities_view.shape()
        )));
    }

    if let Some(basis) = frame_basis {
        let shape = basis.as_array().shape().to_vec();
        if shape.len() != 3 || shape[1] != 3 || shape[2] != 3 {
            return Err(PyValueError::new_err(format!(
                "frame_basis must have shape (n, 3, 3), got {shape:?}"
            )));
        }
    }
    if let Some(centers) = body_center_ecl
        && centers.as_array().ncols() < 3
    {
        return Err(PyValueError::new_err(format!(
            "body_center_ecl must have at least 3 columns, got shape {:?}",
            centers.as_array().shape()
        )));
    }

    Ok(shape)
}

fn validate_sample_values(
    positions: &PyReadonlyArray2<'_, f64>,
    velocities: &PyReadonlyArray2<'_, f64>,
    times: &PyReadonlyArray1<'_, f64>,
    frame_basis: Option<&PyReadonlyArray3<'_, f64>>,
    body_center_ecl: Option<&PyReadonlyArray2<'_, f64>>,
) -> PyResult<()> {
    if positions.as_array().iter().any(|value| !value.is_finite()) {
        return Err(PyValueError::new_err(
            "positions must contain only finite values",
        ));
    }
    if velocities.as_array().iter().any(|value| !value.is_finite()) {
        return Err(PyValueError::new_err(
            "velocities must contain only finite values",
        ));
    }

    let times_view = times.as_array();
    let mut previous = None;
    for (index, time) in times_view.iter().copied().enumerate() {
        if !time.is_finite() {
            return Err(PyValueError::new_err(format!(
                "times[{index}] must be finite"
            )));
        }
        if previous.is_some_and(|value| time <= value) {
            return Err(PyValueError::new_err(format!(
                "times must be strictly increasing at index {index}"
            )));
        }
        previous = Some(time);
    }

    if let Some(basis) = frame_basis {
        if basis.as_array().iter().any(|value| !value.is_finite()) {
            return Err(PyValueError::new_err(
                "frame_basis must contain only finite values",
            ));
        }
    }
    if let Some(centers) = body_center_ecl {
        if centers.as_array().iter().any(|value| !value.is_finite()) {
            return Err(PyValueError::new_err(
                "body_center_ecl must contain only finite values",
            ));
        }
    }

    Ok(())
}

fn preflight_sample_arrays(
    positions: &PyReadonlyArray2<'_, f64>,
    velocities: &PyReadonlyArray2<'_, f64>,
    times: &PyReadonlyArray1<'_, f64>,
    frame_basis: Option<&PyReadonlyArray3<'_, f64>>,
    body_center_ecl: Option<&PyReadonlyArray2<'_, f64>>,
    budget: AnalysisBudget,
) -> PyResult<CoverageSampleShape> {
    let shape = preflight_sample_shape(
        positions,
        velocities,
        times,
        frame_basis,
        body_center_ecl,
        budget,
    )?;
    validate_sample_values(positions, velocities, times, frame_basis, body_center_ecl)?;
    Ok(shape)
}

#[pyfunction]
#[pyo3(signature = (station, positions, *, budget=None))]
fn compute_elevation_series<'py>(
    py: Python<'py>,
    station: GroundStation,
    positions: PyReadonlyArray2<'py, f64>,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    validate_analysis_sample_count("positions", positions.as_array().nrows(), budget)?;
    use native_core::analysis::coverage::station;
    let pos = parse_positions_2d("positions", &positions)?;
    let spec = station.spec;
    let degrees = py
        .detach(move || {
            let elevations = station::compute_elevation_series_with_budget(&spec, &pos, budget)?;
            Ok::<_, native_core::runtime::errors::LeibnizError>(
                elevations
                    .iter()
                    .map(|e| e.to_degrees())
                    .collect::<Vec<f64>>(),
            )
        })
        .map_err(to_py_err)?;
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
    let config = footprint_config(n_boundary)?;
    let fp = core_footprint::compute_footprint(
        &sensor.spec,
        position,
        velocity,
        body_radius_km,
        epoch_s,
        &config,
    )
    .map_err(to_py_err)?;
    let Some(fp) = fp else { return Ok(None) };
    Ok(Some(FootprintResult {
        epoch_s: fp.epoch_s,
        center_lat_deg: fp.center.lat_rad().to_degrees(),
        center_lon_deg: fp.center.lon_rad().to_degrees(),
        area_km2: fp.area_km2,
        boundary_lat_deg: fp
            .boundary
            .iter()
            .map(|p| p.lat_rad().to_degrees())
            .collect(),
        boundary_lon_deg: fp
            .boundary
            .iter()
            .map(|p| p.lon_rad().to_degrees())
            .collect(),
    }))
}

#[pyfunction]
#[pyo3(signature = (sensor, positions, velocities, times, body_radius_km, stride = 10, n_boundary = 32, frame_basis = None, body_center_ecl = None, *, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    budget: Option<PyAnalysisBudget>,
) -> PyResult<FootprintSeriesResult> {
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let shape = preflight_sample_shape(
        &positions,
        &velocities,
        &times,
        frame_basis.as_ref(),
        body_center_ecl.as_ref(),
        budget,
    )?;
    let config = footprint_config(n_boundary)?;
    config
        .checked_series_vertices_with_budget(shape.sample_count(), stride, budget)
        .map_err(to_py_err)?;
    validate_body_radius(body_radius_km)?;
    validate_sample_values(
        &positions,
        &velocities,
        &times,
        frame_basis.as_ref(),
        body_center_ecl.as_ref(),
    )?;
    let pos = parse_positions_2d("positions", &positions)?;
    let vel = parse_positions_2d("velocities", &velocities)?;
    let t = validate_finite_array("times", times)?;
    let basis_vec = frame_basis
        .as_ref()
        .map(|arr| parse_basis_matrices_3d("frame_basis", arr))
        .transpose()?;
    let center_vec = body_center_ecl
        .as_ref()
        .map(|arr| parse_vec3_prefix_2d("body_center_ecl", arr))
        .transpose()?;
    let samples = CoverageSampleSeries::new_with_budget(pos, vel, t, basis_vec, center_vec, budget)
        .map_err(to_py_err)?;
    let sensor_spec = sensor.spec;
    let series = py
        .detach(move || {
            let request = FootprintSeriesRequest::new_with_budget(
                &sensor_spec,
                &samples,
                body_radius_km,
                stride,
                &config,
                budget,
            )?;
            core_footprint::compute_footprint_series(&request)
        })
        .map_err(to_py_err)?;
    FootprintSeriesResult::from_core(series).map_err(to_py_err)
}

#[pyfunction]
#[pyo3(signature = (sensor, positions, velocities, times, body_radius_km, *, budget=None))]
fn compute_swath<'py>(
    py: Python<'py>,
    sensor: Sensor,
    positions: PyReadonlyArray2<'py, f64>,
    velocities: PyReadonlyArray2<'py, f64>,
    times: PyReadonlyArray1<'py, f64>,
    body_radius_km: f64,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<SwathResult> {
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    preflight_sample_shape(&positions, &velocities, &times, None, None, budget)?;
    validate_body_radius(body_radius_km)?;
    validate_sample_values(&positions, &velocities, &times, None, None)?;
    let pos = parse_positions_2d("positions", &positions)?;
    let vel = parse_positions_2d("velocities", &velocities)?;
    let t = validate_finite_array("times", times)?;
    let samples = CoverageSampleSeries::without_projection_with_budget(pos, vel, t, budget)
        .map_err(to_py_err)?;
    let spec = sensor.spec;
    let strip = py
        .detach(move || {
            core_footprint::compute_swath_with_budget(&spec, &samples, body_radius_km, budget)
        })
        .map_err(to_py_err)?;
    Ok(SwathResult::from_core(strip))
}

#[pyfunction]
#[pyo3(signature = (scenario, trajectory, sensor, ctx, *, reference_body=None, time_span=None, grid=None, sample_step_s=30.0, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn compute_scenario_coverage_grid(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory: &PyTrajectory,
    sensor: Sensor,
    ctx: &crate::types::runtime::context::PyContext,
    reference_body: Option<&str>,
    time_span: Option<(f64, f64)>,
    grid: Option<CoverageGrid>,
    sample_step_s: f64,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<crate::types::analysis::coverage_result::CoverageGridResult> {
    let grid = grid.map(|value| value.spec).unwrap_or_default();
    let request_time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory.inner)?,
    };
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let sample_grid = native_core::analysis::budget::SampleGrid::with_budget(
        request_time_span,
        sample_step_s,
        budget,
    )
    .map_err(to_py_err)?;
    let dimensions = grid.dimensions_with_budget(budget).map_err(to_py_err)?;
    budget
        .checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            ("cells", dimensions.n_cells()),
            ("FOV and surface-horizon leaves", 2),
        ])
        .map_err(to_py_err)?;

    let scenario = scenario.clone_ref().to_core()?;
    let trajectory = trajectory.inner.clone();
    let sensor = sensor.spec;
    let reference_body = reference_body
        .map(native_core::mission::scenario::BodyRegistryKey::new)
        .transpose()
        .map_err(to_py_err)?;
    let ctx = ctx.get();

    let result = py
        .detach(move || {
            let request = CoverageGridRequest {
                scenario,
                trajectory,
                sensor,
                reference_body,
                grid,
                time_span: Some(request_time_span),
                sample_step_s,
            };
            native_core::analysis::coverage::CoverageService::coverage_grid_with_budget(
                &request, budget, ctx,
            )
        })
        .map_err(to_py_err)?;

    Ok(crate::types::analysis::coverage_result::CoverageGridResult::from_core(&result))
}

fn optional_batch_usize(dict: &Bound<'_, PyDict>, key: &str, default: usize) -> PyResult<usize> {
    match dict.get_item(key)? {
        None => Ok(default),
        Some(value) if value.is_none() => Ok(default),
        Some(value) if value.is_instance_of::<PyBool>() => Err(PyValueError::new_err(format!(
            "{key} must be a non-negative integer, not bool"
        ))),
        Some(value) => value.extract::<usize>().map_err(|error| {
            PyValueError::new_err(format!("{key} must be a non-negative integer: {error}"))
        }),
    }
}

fn reject_legacy_batch_grid(dict: &Bound<'_, PyDict>) -> PyResult<()> {
    if let Some(value) = dict.get_item("grid")?
        && !value.is_none()
    {
        return Err(PyValueError::new_err(
            "grid is not supported by compute_sensor_coverage_batch; use compute_scenario_coverage_grid or compute_coverage_grid so coverage enters the canonical access-based kernel",
        ));
    }
    Ok(())
}

fn parse_batch_item(
    _py: Python<'_>,
    dict: &Bound<'_, PyDict>,
    budget: AnalysisBudget,
) -> PyResult<CoverageBatchItem> {
    reject_legacy_batch_grid(dict)?;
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
    let footprint_stride = optional_batch_usize(dict, "footprint_stride", 10)?;
    let n_boundary = optional_batch_usize(dict, "n_boundary", 32)?;
    let frame_basis_array: Option<PyReadonlyArray3<'_, f64>> = match dict.get_item("frame_basis")? {
        Some(value) if !value.is_none() => Some(value.extract()?),
        _ => None,
    };
    let body_center_array: Option<PyReadonlyArray2<'_, f64>> =
        match dict.get_item("body_center_ecl")? {
            Some(value) if !value.is_none() => Some(value.extract()?),
            _ => None,
        };
    preflight_sample_arrays(
        &positions,
        &velocities,
        &times,
        frame_basis_array.as_ref(),
        body_center_array.as_ref(),
        budget,
    )?;
    let frame_basis = frame_basis_array
        .as_ref()
        .map(|arr| parse_basis_matrices_3d("frame_basis", &arr))
        .transpose()?;
    let body_center_ecl = body_center_array
        .as_ref()
        .map(|arr| parse_vec3_prefix_2d("body_center_ecl", &arr))
        .transpose()?;
    let samples = CoverageSampleSeries::new_with_budget(
        parse_positions_2d("positions", &positions)?,
        parse_positions_2d("velocities", &velocities)?,
        validate_finite_array("times", times)?,
        frame_basis,
        body_center_ecl,
        budget,
    )
    .map_err(to_py_err)?;
    Ok(CoverageBatchItem {
        samples,
        sensor: sensor.spec,
        body_radius_km,
        footprint_stride,
        footprint_config: footprint_config(n_boundary)?,
    })
}

/// Validate one batch item without copying any NumPy payload into Rust-owned
/// vectors. Returns its checked sample, total-work, and footprint-vertex counts.
fn preflight_batch_item(
    dict: &Bound<'_, PyDict>,
    budget: AnalysisBudget,
) -> PyResult<(usize, usize, usize)> {
    reject_legacy_batch_grid(dict)?;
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

    let frame_basis: Option<PyReadonlyArray3<'_, f64>> = match dict.get_item("frame_basis")? {
        Some(value) if !value.is_none() => Some(value.extract()?),
        _ => None,
    };
    let body_center_ecl: Option<PyReadonlyArray2<'_, f64>> =
        match dict.get_item("body_center_ecl")? {
            Some(value) if !value.is_none() => Some(value.extract()?),
            _ => None,
        };
    let shape = preflight_sample_cardinality(
        &positions,
        &velocities,
        &times,
        frame_basis.as_ref(),
        body_center_ecl.as_ref(),
        budget,
    )?;
    let sample_count = shape.sample_count();
    let footprint_stride = optional_batch_usize(dict, "footprint_stride", 10)?;
    let n_boundary = optional_batch_usize(dict, "n_boundary", 32)?;
    let footprint_config = footprint_config(n_boundary)?;
    let footprint_vertices = footprint_config
        .checked_series_vertices_with_budget(sample_count, footprint_stride, budget)
        .map_err(to_py_err)?;
    preflight_sample_shape(
        &positions,
        &velocities,
        &times,
        frame_basis.as_ref(),
        body_center_ecl.as_ref(),
        budget,
    )?;
    Ok((sample_count, footprint_vertices, footprint_vertices))
}

#[pyfunction]
#[pyo3(signature = (items, max_threads = None, *, budget=None))]
/// Compute raw footprint series in a bounded parallel batch.
///
/// A non-null `grid` field is rejected because coverage grids require a
/// context-bearing canonical coverage entrypoint.
fn compute_sensor_coverage_batch<'py>(
    py: Python<'py>,
    items: &Bound<'py, PyList>,
    max_threads: Option<usize>,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<CoverageBatchResult> {
    let max_threads = ParallelismLimit::new(max_threads)
        .map_err(to_py_err)?
        .effective_for_work_items(items.len());
    if items.len() > MAX_BATCH_COVERAGE_SIZE {
        return Err(PyValueError::new_err(format!(
            "batch coverage size {} exceeds the supported limit of {MAX_BATCH_COVERAGE_SIZE}",
            items.len()
        )));
    }
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let mut total_samples = 0usize;
    let mut total_work = 0usize;
    let mut total_footprint_vertices = 0usize;
    for item in items.iter() {
        let dict = item.cast::<PyDict>()?;
        let (sample_count, work, footprint_vertices) = preflight_batch_item(dict, budget)?;
        total_samples = total_samples.checked_add(sample_count).ok_or_else(|| {
            PyValueError::new_err("batch coverage sample-count arithmetic overflow")
        })?;
        total_work = total_work.checked_add(work).ok_or_else(|| {
            PyValueError::new_err("batch coverage total-work arithmetic overflow")
        })?;
        total_footprint_vertices = total_footprint_vertices
            .checked_add(footprint_vertices)
            .ok_or_else(|| {
                PyValueError::new_err("batch footprint vertex-count arithmetic overflow")
            })?;
    }
    if !items.is_empty() {
        budget
            .validate_sample_count(total_samples)
            .map_err(to_py_err)?;
        budget
            .checked_total_work(&[("batch work", total_work)])
            .map_err(to_py_err)?;
        budget
            .validate_footprint_vertices(total_footprint_vertices)
            .map_err(to_py_err)?;
    }

    let mut batch_items: Vec<CoverageBatchItem> = Vec::with_capacity(items.len());
    for item in items.iter() {
        let dict = item.cast::<PyDict>()?;
        batch_items.push(parse_batch_item(py, dict, budget)?);
    }
    let response = py
        .detach(move || {
            CoverageBatchService::run_with_parallelism_and_budget(batch_items, max_threads, budget)
        })
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    CoverageBatchResult::from_batch(&response.results, response.wall_time_ms as f64)
        .map_err(to_py_err)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_ANALYSIS_SAMPLES", MAX_ANALYSIS_SAMPLES)?;
    m.add("MAX_COVERAGE_CELLS", MAX_COVERAGE_CELLS)?;
    m.add("MAX_ANALYSIS_WORK", MAX_ANALYSIS_WORK)?;
    m.add(
        "MAX_ACCESS_REFINEMENT_ITERATIONS",
        MAX_ACCESS_REFINEMENT_ITERATIONS,
    )?;
    m.add(
        "MAX_FOOTPRINT_BOUNDARY_POINTS",
        MAX_FOOTPRINT_BOUNDARY_POINTS,
    )?;
    m.add("MAX_FOOTPRINT_VERTICES", MAX_FOOTPRINT_VERTICES)?;
    m.add_function(wrap_pyfunction!(compute_elevation_series, m)?)?;
    m.add_function(wrap_pyfunction!(compute_footprint, m)?)?;
    m.add_function(wrap_pyfunction!(compute_footprint_series, m)?)?;
    m.add_function(wrap_pyfunction!(compute_swath, m)?)?;
    m.add_function(wrap_pyfunction!(compute_scenario_coverage_grid, m)?)?;
    m.add_function(wrap_pyfunction!(compute_sensor_coverage_batch, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::{analysis::coverage::sensor::SensorSpec, runtime::validation::Validatable};
    use numpy::{IntoPyArray, PyArray2, ndarray::Array2};

    use super::*;

    #[test]
    fn scenario_coverage_binding_forwards_the_explicit_budget() {
        let source = include_str!("coverage.rs");
        let start = source
            .find("fn compute_scenario_coverage_grid(")
            .expect("scenario coverage function must exist");
        let end = source[start..]
            .find("fn optional_batch_usize(")
            .map(|offset| start + offset)
            .expect("scenario coverage function delimiter must exist");
        let body = &source[start..end];
        assert!(body.contains("budget: Option<PyAnalysisBudget>"));
        assert!(body.contains("CoverageService::coverage_grid_with_budget("));
    }

    #[test]
    fn raw_series_bindings_forward_the_explicit_budget_to_core_validation() {
        let source = include_str!("coverage.rs");
        for required in [
            "station::compute_elevation_series_with_budget(&spec, &pos, budget)",
            "CoverageSampleSeries::new_with_budget(",
            "FootprintSeriesRequest::new_with_budget(",
            "CoverageSampleSeries::without_projection_with_budget(pos, vel, t, budget)",
            "core_footprint::compute_swath_with_budget(&spec, &samples, body_radius_km, budget)",
        ] {
            assert!(
                source.contains(required),
                "raw coverage binding must contain `{required}`"
            );
        }
    }

    #[test]
    fn batch_binding_rejects_legacy_grid_before_numpy_payload_copy() {
        Python::initialize();
        Python::attach(|py| {
            let radius = 6_378.137 + 500.0;
            let mut positions = Vec::new();
            let mut velocities = Vec::new();
            let mut times = Vec::new();
            for index in 0..60 {
                let angle = index as f64 * 0.2;
                let (sin_angle, cos_angle) = angle.sin_cos();
                positions.push(vec![radius * cos_angle, radius * sin_angle, 0.0]);
                velocities.push(vec![-sin_angle, cos_angle, 0.0]);
                times.push(index as f64);
            }

            let item = PyDict::new(py);
            item.set_item(
                "positions",
                PyArray2::from_vec2(py, &positions).expect("positions should build"),
            )
            .unwrap();
            item.set_item(
                "velocities",
                PyArray2::from_vec2(py, &velocities).expect("velocities should build"),
            )
            .unwrap();
            item.set_item("times", PyArray1::from_vec(py, times))
                .unwrap();
            item.set_item(
                "sensor",
                Py::new(
                    py,
                    Sensor {
                        spec: SensorSpec::circular("narrow", 0.01).validate().unwrap(),
                    },
                )
                .unwrap(),
            )
            .unwrap();
            item.set_item("body_radius_km", 6_378.137).unwrap();
            item.set_item("footprint_stride", 0).unwrap();
            item.set_item("grid", "legacy-grid-request").unwrap();
            let items = PyList::empty(py);
            items.append(item).unwrap();

            let error = compute_sensor_coverage_batch(py, &items, None, None)
                .expect_err("legacy batch grid must fail before parsing item payloads");
            let message = error.to_string();
            assert!(
                message.contains("canonical access-based kernel"),
                "unexpected error: {message}"
            );
            assert!(
                !message.contains("stride"),
                "item payload processing ran: {message}"
            );
        });
    }

    #[test]
    fn batch_binding_rejects_unbounded_boundary_before_numpy_payload_copy() {
        Python::initialize();
        Python::attach(|py| {
            // Two columns deliberately make the payload invalid if parsing
            // reaches the NumPy-copy path. Boundary preflight must win first.
            let rows = vec![vec![1.0, 2.0]];
            let item = PyDict::new(py);
            item.set_item(
                "positions",
                PyArray2::from_vec2(py, &rows).expect("positions should build"),
            )
            .unwrap();
            item.set_item(
                "velocities",
                PyArray2::from_vec2(py, &rows).expect("velocities should build"),
            )
            .unwrap();
            item.set_item("times", PyArray1::from_vec(py, vec![0.0]))
                .unwrap();
            item.set_item(
                "sensor",
                Py::new(
                    py,
                    Sensor {
                        spec: SensorSpec::circular("bounded", 0.1).validate().unwrap(),
                    },
                )
                .unwrap(),
            )
            .unwrap();
            item.set_item("body_radius_km", 6_378.137).unwrap();
            item.set_item("n_boundary", MAX_FOOTPRINT_BOUNDARY_POINTS + 1)
                .unwrap();
            let items = PyList::empty(py);
            items.append(item).unwrap();

            let error = compute_sensor_coverage_batch(py, &items, None, None)
                .expect_err("unbounded boundary must fail before parsing NumPy payloads");
            let message = error.to_string();
            assert!(message.contains("boundary"), "unexpected error: {message}");
            assert!(
                !message.contains("columns"),
                "NumPy payload parsing ran before boundary preflight: {message}"
            );
        });
    }

    #[test]
    fn batch_binding_rejects_exact_cardinality_exploit_before_numpy_payload_copy() {
        Python::initialize();
        Python::attach(|py| {
            let mut positions = Array2::zeros((MAX_ANALYSIS_SAMPLES, 3));
            positions[[0, 0]] = f64::NAN;
            let velocities = Array2::<f64>::zeros((MAX_ANALYSIS_SAMPLES, 3));
            let item = PyDict::new(py);
            item.set_item("positions", positions.into_pyarray(py))
                .unwrap();
            item.set_item("velocities", velocities.into_pyarray(py))
                .unwrap();
            item.set_item("times", PyArray1::from_vec(py, vec![0.0]))
                .unwrap();
            let items = PyList::empty(py);
            items.append(item).unwrap();

            let error = compute_sensor_coverage_batch(py, &items, None, None)
                .expect_err("parallel arrays with unequal cardinality must fail pre-copy");
            let message = error.to_string();
            assert!(message.contains("times"), "unexpected error: {message}");
            assert!(
                !message.contains("finite"),
                "payload values were scanned before cardinality: {message}"
            );
        });
    }

    #[test]
    fn batch_binding_rejects_aggregate_samples_before_payload_scan_or_copy() {
        Python::initialize();
        Python::attach(|py| {
            let per_item = MAX_ANALYSIS_SAMPLES / 2 + 1;
            let mut positions = Array2::zeros((per_item, 3));
            positions[[0, 0]] = f64::NAN;
            let positions = positions.into_pyarray(py);
            let velocities = Array2::<f64>::zeros((per_item, 3)).into_pyarray(py);
            let times = PyArray1::from_vec(py, (0..per_item).map(|index| index as f64).collect());
            let items = PyList::empty(py);
            for _ in 0..2 {
                let item = PyDict::new(py);
                item.set_item("positions", &positions).unwrap();
                item.set_item("velocities", &velocities).unwrap();
                item.set_item("times", &times).unwrap();
                // Keep derived footprint vertices below their independent
                // ceiling so this probe isolates aggregate sample accounting.
                item.set_item("footprint_stride", per_item).unwrap();
                items.append(item).unwrap();
            }

            let error = compute_sensor_coverage_batch(py, &items, None, None)
                .expect_err("aggregate sample limit must fail before payload scan or copy");
            let message = error.to_string();
            assert!(
                message.contains("sample count"),
                "unexpected error: {message}"
            );
            assert!(
                !message.contains("finite"),
                "payload values were scanned before aggregate accounting: {message}"
            );
        });
    }

    #[test]
    fn batch_binding_rejects_malformed_present_options_instead_of_defaulting() {
        Python::initialize();
        Python::attach(|py| {
            let rows = vec![vec![6_878.137, 0.0, 0.0]];
            let positions = PyArray2::from_vec2(py, &rows).expect("positions should build");
            let velocities =
                PyArray2::from_vec2(py, &vec![vec![0.0, 7.5, 0.0]]).expect("velocities");
            let times = PyArray1::from_vec(py, vec![0.0]);

            for (key, value) in [
                ("footprint_stride", "ten"),
                ("n_boundary", "thirty-two"),
                ("grid", "not-a-grid"),
            ] {
                let item = PyDict::new(py);
                item.set_item("positions", &positions).unwrap();
                item.set_item("velocities", &velocities).unwrap();
                item.set_item("times", &times).unwrap();
                item.set_item(key, value).unwrap();

                let error = preflight_batch_item(&item, AnalysisBudget::default())
                    .expect_err("a supplied malformed option must fail loudly");
                assert!(
                    error.to_string().contains(key),
                    "error must name {key}: {error}"
                );
            }

            for key in ["footprint_stride", "n_boundary"] {
                let item = PyDict::new(py);
                item.set_item("positions", &positions).unwrap();
                item.set_item("velocities", &velocities).unwrap();
                item.set_item("times", &times).unwrap();
                item.set_item(key, true).unwrap();

                let error = preflight_batch_item(&item, AnalysisBudget::default())
                    .expect_err("bool is not an integer policy value");
                assert!(error.to_string().contains("not bool"), "{error}");
            }
        });
    }
}
