use std::sync::Arc;

use native_core::{
    analysis::access::{
        self, AccessConstraint, AccessEndpointSpec, AccessService, ElevationConstraint,
        ScenarioAccessRequest, StateProvider,
    },
    mission::scenario::BodyId,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule};

use crate::types::{
    analysis::{
        access::{
            ArcConstraint, ArcProvider, PyAccessConfig, PyAccessConstraint, PyAccessWindow,
            PyStateProvider,
        },
        coverage::{CoverageGrid, GroundStation, Sensor},
        coverage_result::CoverageGridResult,
    },
    dynamics::trajectory::Trajectory as PyTrajectory,
    mission::scenario_spec::PyScenarioSpec,
    runtime::context::PyContext,
};

/// Compute access windows between an observer and a target.
#[pyfunction]
#[pyo3(signature = (observer, target, constraints, time_span, ctx, *, sample_step_s=30.0, config=None))]
fn compute_access_windows(
    py: Python<'_>,
    observer: &PyStateProvider,
    target: &PyStateProvider,
    constraints: Vec<PyRef<'_, PyAccessConstraint>>,
    time_span: (f64, f64),
    ctx: &PyContext,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<Vec<PyAccessWindow>> {
    if constraints.is_empty() {
        return Err(PyValueError::new_err("at least one constraint is required"));
    }

    let obs = Arc::clone(&observer.inner);
    let tgt = Arc::clone(&target.inner);
    let constraint_arcs: Vec<Arc<dyn AccessConstraint>> =
        constraints.iter().map(|c| Arc::clone(&c.inner)).collect();
    let cfg = config.map(|c| c.inner).unwrap_or_default();
    let ctx = ctx.inner;

    let windows = py
        .detach(move || {
            let constraint_refs: Vec<&dyn AccessConstraint> = constraint_arcs
                .iter()
                .map(|c| c.as_ref() as &dyn AccessConstraint)
                .collect();
            access::compute_access(
                obs.as_ref(),
                tgt.as_ref(),
                &constraint_refs,
                time_span,
                sample_step_s,
                &cfg,
                &ctx,
            )
        })
        .map_err(|e| PyValueError::new_err(e.to_string()))?;

    Ok(windows.into_iter().map(PyAccessWindow::from_core).collect())
}

fn absolute_time_span(trajectory: &native_core::dynamics::trajectory::Trajectory) -> (f64, f64) {
    let times = trajectory.times();
    match trajectory.metadata().epoch_et {
        Some(epoch_et) => (epoch_et + times[0], epoch_et + times[times.len() - 1]),
        None => (times[0], times[times.len() - 1]),
    }
}

/// Compute access windows between a trajectory and ground stations using the
/// canonical scenario-backed native service boundary.
#[pyfunction]
#[pyo3(signature = (scenario, trajectory, stations, ctx, *, reference_body=None, time_span=None, sample_step_s=30.0, config=None))]
#[expect(clippy::too_many_arguments)]
fn compute_scenario_access_windows(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory: &PyTrajectory,
    stations: Vec<GroundStation>,
    ctx: &PyContext,
    reference_body: Option<&str>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<Vec<Vec<PyAccessWindow>>> {
    let scenario = scenario.clone_ref().to_core_scenario()?;
    let trajectory = trajectory.inner.clone();
    let resolved_body = reference_body
        .map(BodyId::new)
        .transpose()
        .map_err(|err| PyValueError::new_err(err.to_string()))?;
    let request_time_span = time_span.unwrap_or_else(|| absolute_time_span(&trajectory));
    let config = config.map(|value| value.inner).unwrap_or_default();
    let ctx = ctx.inner;

    let window_sets = py
        .detach(move || {
            let body = resolved_body
                .or_else(|| scenario.central_body().cloned())
                .ok_or_else(|| {
                    native_core::runtime::errors::LeibnizError::validation(
                        "scenario-backed access requires reference_body or scenario central_body",
                    )
                })?;
            let mut results = Vec::with_capacity(stations.len());
            for station in stations {
                let request = ScenarioAccessRequest {
                    scenario: scenario.clone(),
                    observer: AccessEndpointSpec::Trajectory(trajectory.clone()),
                    target: AccessEndpointSpec::SurfacePoint {
                        body: body.clone(),
                        lat_deg: station.spec.lat_rad.to_degrees(),
                        lon_deg: station.spec.lon_rad.to_degrees(),
                        alt_km: station.spec.alt_km,
                    },
                    time_span: request_time_span,
                    sample_step_s,
                    config: config.clone(),
                };
                let elevation = ElevationConstraint::new(&station.spec);
                results.push(AccessService::compute(&request, &[&elevation], ctx)?);
            }
            Ok::<_, native_core::runtime::errors::LeibnizError>(results)
        })
        .map_err(|err| PyValueError::new_err(err.to_string()))?;

    Ok(window_sets
        .into_iter()
        .map(|windows| windows.into_iter().map(PyAccessWindow::from_core).collect())
        .collect())
}

/// Compute a coverage grid using access primitives.
///
/// Each asset is a (StateProvider, Sensor) pair. The sensor's FOV constraint
/// is applied automatically; pass additional constraints via ``constraints``.
#[pyfunction]
#[pyo3(signature = (providers, sensors, body_name, body_radius_km, time_span, ctx, *, grid=None, constraints=None, sample_step_s=30.0))]
#[expect(clippy::too_many_arguments)]
fn compute_coverage_grid(
    py: Python<'_>,
    providers: Vec<PyRef<'_, PyStateProvider>>,
    sensors: Vec<Sensor>,
    body_name: &str,
    body_radius_km: f64,
    time_span: (f64, f64),
    ctx: &PyContext,
    grid: Option<CoverageGrid>,
    constraints: Option<Vec<PyRef<'_, PyAccessConstraint>>>,
    sample_step_s: f64,
) -> PyResult<CoverageGridResult> {
    if providers.len() != sensors.len() {
        return Err(PyValueError::new_err(format!(
            "providers ({}) and sensors ({}) must have the same length",
            providers.len(),
            sensors.len()
        )));
    }
    if providers.is_empty() {
        return Err(PyValueError::new_err("at least one asset is required"));
    }

    let assets: Vec<(Box<dyn StateProvider>, _)> = providers
        .iter()
        .zip(sensors.iter())
        .map(|(p, s)| {
            let boxed: Box<dyn StateProvider> = Box::new(ArcProvider(Arc::clone(&p.inner)));
            (boxed, s.spec.clone())
        })
        .collect();

    let constraint_boxes: Vec<Box<dyn AccessConstraint>> = constraints
        .unwrap_or_else(|| Vec::new())
        .iter()
        .map(|c| -> Box<dyn AccessConstraint> { Box::new(ArcConstraint(Arc::clone(&c.inner))) })
        .collect();

    let grid_spec = grid.map(|g| g.spec).unwrap_or_default();
    let body_name = body_name.to_owned();
    let ctx = ctx.inner;

    let result = py
        .detach(move || {
            access::compute_coverage_grid(
                &assets,
                &body_name,
                body_radius_km,
                &grid_spec,
                &constraint_boxes,
                time_span,
                sample_step_s,
                &ctx,
            )
        })
        .map_err(|e| PyValueError::new_err(e.to_string()))?;

    Ok(CoverageGridResult::from_core(&result))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_scenario_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_coverage_grid, m)?)?;
    Ok(())
}
