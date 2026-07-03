use std::sync::Arc;

use native_core::{
    analysis::access::{
        self, AccessConstraint, AccessEndpointSpec, AccessService, ElevationConstraint,
        OcclusionConstraint, ScenarioAccessRequest, StateProvider,
    },
    environment::frames::Frame,
    mission::scenario::BodyId,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule};

use crate::{
    support::py_errors::to_py_err,
    types::{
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
    },
};

/// Compute access windows between an observer and a target.
#[pyfunction]
#[pyo3(signature = (observer, target, constraints, time_span, ctx, *, sample_step_s=30.0, config=None))]
#[expect(clippy::too_many_arguments)]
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
        .map_err(to_py_err)?;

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
///
/// Each station carries its own parent body via `GroundStation.body_name`. All
/// stations in a single call must share the same body — otherwise this returns
/// a `ValueError`.
#[pyfunction]
#[pyo3(signature = (scenario, trajectory, stations, ctx, *, time_span=None, sample_step_s=30.0, config=None))]
#[expect(clippy::too_many_arguments)]
fn compute_scenario_access_windows(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory: &PyTrajectory,
    stations: Vec<GroundStation>,
    ctx: &PyContext,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<Vec<Vec<PyAccessWindow>>> {
    if stations.is_empty() {
        return Ok(Vec::new());
    }

    // All stations must reference the same parent body — there is no longer a
    // top-level `reference_body` override to paper over mismatches.
    let mut unique_bodies: Vec<String> = Vec::new();
    for station in &stations {
        let name = station.spec.body_name.clone();
        if !unique_bodies.iter().any(|existing| existing == &name) {
            unique_bodies.push(name);
        }
    }
    if unique_bodies.len() > 1 {
        return Err(PyValueError::new_err(format!(
            "access call requires all stations on the same body; got bodies: {:?}",
            unique_bodies
        )));
    }

    let scenario = scenario.clone_ref().to_core()?;
    let trajectory = trajectory.inner.clone();
    let request_time_span = time_span.unwrap_or_else(|| absolute_time_span(&trajectory));
    let config = config.map(|value| value.inner).unwrap_or_default();
    let ctx = ctx.inner;

    let window_sets = py
        .detach(move || {
            let mut results = Vec::with_capacity(stations.len());
            for station in stations {
                let body = BodyId::new(station.spec.body_name.clone())?;
                let request = ScenarioAccessRequest {
                    scenario: scenario.clone(),
                    observer: AccessEndpointSpec::Trajectory(trajectory.clone()),
                    target: AccessEndpointSpec::SurfacePoint {
                        body,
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
        .map_err(to_py_err)?;

    Ok(window_sets
        .into_iter()
        .map(|windows| windows.into_iter().map(PyAccessWindow::from_core).collect())
        .collect())
}

/// Compute inter-satellite access windows between two trajectories, with
/// optional occlusion by a list of scenario bodies.
///
/// - When ``occluder_bodies`` is ``None`` (default), every body in the scenario
///   is treated as a potential occluder.
/// - When ``occluder_bodies`` is an empty list, no occlusion constraint is
///   applied — the resulting windows cover the full trajectory span (pure
///   geometry, trajectory-vs-trajectory).
/// - Otherwise, an [`OcclusionConstraint`] is built from the provided bodies.
///
/// The observer is ``trajectory_a``; the target is ``trajectory_b``.
#[pyfunction]
#[pyo3(signature = (scenario, trajectory_a, trajectory_b, ctx, *, occluder_bodies=None, time_span=None, sample_step_s=30.0, config=None))]
#[expect(clippy::too_many_arguments)]
fn compute_inter_satellite_access(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory_a: &PyTrajectory,
    trajectory_b: &PyTrajectory,
    ctx: &PyContext,
    occluder_bodies: Option<Vec<String>>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<Vec<PyAccessWindow>> {
    let scenario = scenario.clone_ref().to_core()?;
    let trajectory_a_core = trajectory_a.inner.clone();
    let trajectory_b_core = trajectory_b.inner.clone();

    // Default occluders: every body in the scenario.
    let occluder_body_ids: Vec<BodyId> = match occluder_bodies {
        Some(names) => names
            .into_iter()
            .map(|name| BodyId::new(name).map_err(|err| PyValueError::new_err(err.to_string())))
            .collect::<PyResult<Vec<_>>>()?,
        None => scenario.body_ids().to_vec(),
    };

    // Time span: default to the observer trajectory's absolute time bounds.
    let request_time_span = time_span.unwrap_or_else(|| absolute_time_span(&trajectory_a_core));

    // Build OcclusionConstraint. An empty list yields a trivially-satisfied
    // constraint (g = -INFINITY) — this still satisfies the "at least one
    // constraint" requirement of compute_access while imposing no occlusion.
    // Source frame defaults to the scenario's central body in J2000 (the common
    // LEO/GEO convention where states are body-centered J2000). If there is no
    // central body, fall back to earth.
    let source_body = scenario
        .central_body()
        .map(|body| body.as_str().to_string())
        .unwrap_or_else(|| "earth".to_string());
    let occlusion_constraint = OcclusionConstraint::new(&occluder_body_ids)
        .map_err(|err| PyValueError::new_err(err.to_string()))?
        .with_source_frame(Frame::body_j2000(&source_body));

    let config = config.map(|value| value.inner).unwrap_or_default();
    let ctx = ctx.inner;

    let windows = py
        .detach(move || {
            let request = ScenarioAccessRequest {
                scenario: scenario.clone(),
                observer: AccessEndpointSpec::Trajectory(trajectory_a_core),
                target: AccessEndpointSpec::Trajectory(trajectory_b_core),
                time_span: request_time_span,
                sample_step_s,
                config,
            };
            let constraint_refs: Vec<&dyn AccessConstraint> =
                vec![&occlusion_constraint as &dyn AccessConstraint];
            AccessService::compute(&request, &constraint_refs, ctx)
        })
        .map_err(to_py_err)?;

    Ok(windows.into_iter().map(PyAccessWindow::from_core).collect())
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
        .unwrap_or_default()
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
        .map_err(to_py_err)?;

    Ok(CoverageGridResult::from_core(&result))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_scenario_access_windows, m)?)?;
    m.add_function(wrap_pyfunction!(compute_inter_satellite_access, m)?)?;
    m.add_function(wrap_pyfunction!(compute_coverage_grid, m)?)?;
    Ok(())
}
