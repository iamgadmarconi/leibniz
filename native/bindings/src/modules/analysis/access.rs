use std::sync::Arc;

use native_core::{
    analysis::{
        access::{
            self, AccessConstraint, AccessEndpointSpec, AccessService, ConstraintWork,
            ElevationConstraint, OcclusionConstraint, ScenarioAccessRequest, StateProvider,
        },
        budget::SampleGrid,
    },
    mission::scenario::BodyRegistryKey,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule};

use crate::{
    support::{py_errors::to_py_err, time_span::absolute_time_span},
    types::{
        analysis::{
            access::{
                ArcConstraint, ArcProvider, PyAccessConfig, PyAccessConstraint, PyAccessWindow,
                PyStateProvider,
            },
            budget::PyAnalysisBudget,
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
#[pyo3(signature = (observer, target, constraints, time_span, ctx, *, sample_step_s=30.0, config=None, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn compute_access_windows(
    py: Python<'_>,
    observer: &PyStateProvider,
    target: &PyStateProvider,
    constraints: Vec<PyRef<'_, PyAccessConstraint>>,
    time_span: (f64, f64),
    ctx: &PyContext,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<Vec<PyAccessWindow>> {
    if constraints.is_empty() {
        return Err(PyValueError::new_err("at least one constraint is required"));
    }
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let sample_grid =
        SampleGrid::with_budget(time_span, sample_step_s, budget).map_err(to_py_err)?;
    let constraint_work = ConstraintWork::sum(
        constraints
            .iter()
            .map(|constraint| constraint.inner.as_ref() as &dyn AccessConstraint),
    )
    .map_err(to_py_err)?;
    budget
        .checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            (
                "constraint leaf evaluations",
                constraint_work.leaf_evaluations(),
            ),
        ])
        .map_err(to_py_err)?;

    let obs = Arc::clone(&observer.inner);
    let tgt = Arc::clone(&target.inner);
    let constraint_arcs: Vec<Arc<dyn AccessConstraint>> =
        constraints.iter().map(|c| Arc::clone(&c.inner)).collect();
    let cfg = config
        .map(|c| c.inner.as_config().clone())
        .unwrap_or_default();
    let ctx = ctx.get();

    let windows = py
        .detach(move || {
            let constraint_refs: Vec<&dyn AccessConstraint> = constraint_arcs
                .iter()
                .map(|c| c.as_ref() as &dyn AccessConstraint)
                .collect();
            access::compute_access_with_budget(
                obs.as_ref(),
                tgt.as_ref(),
                &constraint_refs,
                time_span,
                sample_step_s,
                &cfg,
                budget,
                &ctx,
            )
        })
        .map_err(to_py_err)?;

    Ok(windows.into_iter().map(PyAccessWindow::from_core).collect())
}

/// Compute access windows between a trajectory and ground stations using the
/// canonical scenario-backed native service boundary.
///
/// Each station carries its own parent body via `GroundStation.body_name`. All
/// stations in a single call must share the same body — otherwise this returns
/// a `ValueError`.
#[pyfunction]
#[pyo3(signature = (scenario, trajectory, stations, ctx, *, time_span=None, sample_step_s=30.0, config=None, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn compute_scenario_access_windows(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory: &PyTrajectory,
    stations: Vec<GroundStation>,
    ctx: &PyContext,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
    budget: Option<PyAnalysisBudget>,
) -> PyResult<Vec<Vec<PyAccessWindow>>> {
    if stations.is_empty() {
        return Ok(Vec::new());
    }

    let request_time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory.inner)?,
    };
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let sample_grid =
        SampleGrid::with_budget(request_time_span, sample_step_s, budget).map_err(to_py_err)?;
    budget
        .checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            ("stations", stations.len()),
        ])
        .map_err(to_py_err)?;

    // All stations must reference the same parent body — there is no longer a
    // top-level `reference_body` override to paper over mismatches.
    let mut unique_bodies: Vec<BodyRegistryKey> = Vec::new();
    for station in &stations {
        let name = station.spec.body_name().clone();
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
    let config = config
        .map(|value| value.inner.as_config().clone())
        .unwrap_or_default();
    let ctx = ctx.get();

    let window_sets = py
        .detach(move || {
            let mut results = Vec::with_capacity(stations.len());
            for station in stations {
                let body = station.spec.body_name().clone();
                let request = ScenarioAccessRequest {
                    scenario: scenario.clone(),
                    observer: AccessEndpointSpec::Trajectory(trajectory.clone()),
                    target: AccessEndpointSpec::SurfacePoint {
                        body,
                        lat_deg: station.spec.lat_rad().to_degrees(),
                        lon_deg: station.spec.lon_rad().to_degrees(),
                        alt_km: station.spec.alt_km(),
                    },
                    time_span: request_time_span,
                    sample_step_s,
                    config: config.clone(),
                };
                let elevation =
                    ElevationConstraint::new(&station.spec, StateProvider::frame(&trajectory))?;
                results.push(AccessService::compute_with_budget(
                    &request,
                    &[&elevation],
                    budget,
                    ctx.clone(),
                )?);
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
#[pyo3(signature = (scenario, trajectory_a, trajectory_b, ctx, *, occluder_bodies=None, time_span=None, sample_step_s=30.0, config=None, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    budget: Option<PyAnalysisBudget>,
) -> PyResult<Vec<PyAccessWindow>> {
    let request_time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory_a.inner)?,
    };
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let sample_grid =
        SampleGrid::with_budget(request_time_span, sample_step_s, budget).map_err(to_py_err)?;
    let selected_occluder_count = occluder_bodies
        .as_ref()
        .map_or(scenario.body_names.len(), Vec::len);
    let constraint_work =
        ConstraintWork::for_selected_occluders(selected_occluder_count).map_err(to_py_err)?;
    budget
        .checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            (
                "selected occluder evaluations",
                constraint_work.leaf_evaluations(),
            ),
        ])
        .map_err(to_py_err)?;

    let scenario = scenario.clone_ref().to_core()?;
    let trajectory_a_core = trajectory_a.inner.clone();
    let trajectory_b_core = trajectory_b.inner.clone();

    // Default occluders: every body in the scenario.
    let occluder_body_ids: Vec<BodyRegistryKey> = match occluder_bodies {
        Some(names) => names
            .into_iter()
            .map(|name| {
                BodyRegistryKey::new(name).map_err(|err| PyValueError::new_err(err.to_string()))
            })
            .collect::<PyResult<Vec<_>>>()?,
        None => scenario.body_ids().to_vec(),
    };

    // Time span: default to the observer trajectory's absolute time bounds.
    // Build OcclusionConstraint. An empty list yields a trivially-satisfied
    // constraint (g = a finite always-satisfied sentinel) — this still satisfies the "at least one
    // constraint" requirement of compute_access while imposing no occlusion.
    // The observer provider is the canonical access coordinate system; derive
    // the occlusion source from that exact provider contract, never from a
    // guessed scenario body.
    let source_frame = StateProvider::frame(&trajectory_a_core);
    let config = config
        .map(|value| value.inner.as_config().clone())
        .unwrap_or_default();
    let ctx = ctx.get();
    let occlusion_constraint =
        OcclusionConstraint::new_in(&occluder_body_ids, source_frame, 0.0, &ctx)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;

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
            AccessService::compute_with_budget(&request, &constraint_refs, budget, ctx)
        })
        .map_err(to_py_err)?;

    Ok(windows.into_iter().map(PyAccessWindow::from_core).collect())
}

/// Compute a coverage grid using access primitives.
///
/// Each asset is a (StateProvider, Sensor) pair. The sensor's FOV constraint
/// is applied automatically; pass additional constraints via ``constraints``.
#[pyfunction]
#[pyo3(signature = (providers, sensors, body_name, body_radius_km, time_span, ctx, *, grid=None, constraints=None, sample_step_s=30.0, budget=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    budget: Option<PyAnalysisBudget>,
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
    let grid_spec = grid.map(|g| g.spec).unwrap_or_default();
    let budget = budget.map(|value| value.inner).unwrap_or_default();
    let dimensions = grid_spec
        .dimensions_with_budget(budget)
        .map_err(to_py_err)?;
    let sample_grid =
        SampleGrid::with_budget(time_span, sample_step_s, budget).map_err(to_py_err)?;
    let supplied_work = ConstraintWork::sum(
        constraints
            .as_deref()
            .unwrap_or_default()
            .iter()
            .map(|constraint| constraint.inner.as_ref() as &dyn AccessConstraint),
    )
    .map_err(to_py_err)?;
    let constraint_work =
        ConstraintWork::for_coverage(sensors.iter().map(|sensor| &sensor.spec), supplied_work)
            .map_err(to_py_err)?;
    budget
        .checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            ("cells", dimensions.n_cells()),
            (
                "constraint leaf evaluations per cell",
                constraint_work.leaf_evaluations(),
            ),
        ])
        .map_err(to_py_err)?;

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

    let body_name = BodyRegistryKey::new(body_name)
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
    let ctx = ctx.get();

    let result = py
        .detach(move || {
            access::compute_coverage_grid_with_budget(
                &assets,
                &body_name,
                body_radius_km,
                &grid_spec,
                &constraint_boxes,
                time_span,
                sample_step_s,
                budget,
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

#[cfg(test)]
mod tests {
    fn function_body<'a>(source: &'a str, start: &str, end: &str) -> &'a str {
        let start = source.find(start).expect("function start must exist");
        let end = source[start..]
            .find(end)
            .map(|offset| start + offset)
            .expect("function delimiter must exist");
        &source[start..end]
    }

    #[test]
    fn access_binding_budgets_recursive_constraint_work_before_arc_clones() {
        let source = include_str!("access.rs");
        let body = function_body(
            source,
            "fn compute_access_windows(",
            "fn compute_scenario_access_windows(",
        );
        let recursive_work = body
            .find("ConstraintWork::sum")
            .expect("access binding must inspect recursive constraint work");
        let budget = body
            .find(".checked_total_work")
            .expect("access binding must enforce aggregate work");
        let provider_clone = body
            .find("Arc::clone(&observer.inner)")
            .expect("observer provider clone must remain visible");
        let constraint_clone = body
            .find("Arc::clone(&c.inner)")
            .expect("constraint clone must remain visible");

        assert!(recursive_work < budget);
        assert!(budget < provider_clone && budget < constraint_clone);
    }

    #[test]
    fn inter_satellite_binding_budgets_every_occluder_before_transport_clones() {
        let source = include_str!("access.rs");
        let body = function_body(
            source,
            "fn compute_inter_satellite_access(",
            "fn compute_coverage_grid(",
        );
        let selected_work = body
            .find("ConstraintWork::for_selected_occluders")
            .expect("inter-satellite binding must count selected occluders");
        let budget = body
            .find(".checked_total_work")
            .expect("inter-satellite binding must enforce aggregate work");
        let scenario_clone = body
            .find("scenario.clone_ref().to_core()")
            .expect("scenario transport clone must remain visible");
        let trajectory_clone = body
            .find("trajectory_a.inner.clone()")
            .expect("trajectory clone must remain visible");

        assert!(selected_work < budget);
        assert!(budget < scenario_clone && budget < trajectory_clone);
    }

    #[test]
    fn coverage_binding_budgets_sensor_and_supplied_leaves_before_provider_work() {
        let source = include_str!("access.rs");
        let body = function_body(source, "fn compute_coverage_grid(", "pub fn register(");
        let supplied_work = body
            .find("ConstraintWork::sum")
            .expect("coverage binding must inspect supplied constraints recursively");
        let coverage_work = body
            .find("ConstraintWork::for_coverage")
            .expect("coverage binding must include validated sensor constraints");
        let budget = body
            .find(".checked_total_work")
            .expect("coverage binding must enforce aggregate work");
        let provider_work = body
            .find("let assets:")
            .expect("provider construction must remain visible");
        let constraint_clones = body
            .find("let constraint_boxes:")
            .expect("constraint cloning must remain visible");

        assert!(supplied_work < coverage_work && coverage_work < budget);
        assert!(budget < provider_work && budget < constraint_clones);
    }

    #[test]
    fn every_access_binding_forwards_the_explicit_budget() {
        let source = include_str!("access.rs");
        for (start, end, delegate) in [
            (
                "fn compute_access_windows(",
                "fn compute_scenario_access_windows(",
                "access::compute_access_with_budget(",
            ),
            (
                "fn compute_scenario_access_windows(",
                "fn compute_inter_satellite_access(",
                "AccessService::compute_with_budget(",
            ),
            (
                "fn compute_inter_satellite_access(",
                "fn compute_coverage_grid(",
                "AccessService::compute_with_budget(",
            ),
            (
                "fn compute_coverage_grid(",
                "pub fn register(",
                "access::compute_coverage_grid_with_budget(",
            ),
        ] {
            let body = function_body(source, start, end);
            assert!(
                body.contains("budget: Option<PyAnalysisBudget>"),
                "{start} must expose the typed optional budget"
            );
            assert!(
                body.contains(delegate),
                "{start} must pass the budget to {delegate}"
            );
        }
    }
}
