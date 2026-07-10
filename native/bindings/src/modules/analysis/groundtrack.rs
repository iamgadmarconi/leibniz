use native_core::analysis::{
    budget::AnalysisBudget,
    coverage::{
        CoverageService, GroundTrackRequest,
        terminator::{
            MAX_TERMINATOR_CURVE_POINTS, MAX_TERMINATOR_TIMES, TerminatorService,
            validate_curve_points,
        },
    },
};
use numpy::PyReadonlyArray1;
use pyo3::{prelude::*, types::PyModule};

use crate::{
    modules::environment::frame_output::{ground_track_to_result, terminator_to_result},
    support::py_errors::to_py_err,
    types::{
        dynamics::trajectory::Trajectory,
        environment::frame_result::{GroundTrackResult, TerminatorResult},
        mission::scenario_spec::PyScenarioSpec,
        runtime::context::PyContext,
    },
};

#[pyfunction]
#[pyo3(signature = (reference_body, sample_times, ctx, n_curve_points = 181))]
fn compute_terminator<'py>(
    py: Python<'py>,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    n_curve_points: usize,
) -> PyResult<Option<TerminatorResult>> {
    if !sample_times.as_array().is_empty() {
        AnalysisBudget::default()
            .validate_sample_count(sample_times.as_array().len())
            .map_err(to_py_err)?;
    }
    validate_curve_points(n_curve_points).map_err(to_py_err)?;
    let ctx = ctx.get();
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            TerminatorService::compute_from_context(&ctx, &reference_body, &times, n_curve_points)
        })
        .map_err(to_py_err)?;

    Ok(result.as_ref().map(terminator_to_result))
}

#[pyfunction]
#[pyo3(signature = (scenario, trajectory, ctx, *, reference_body=None))]
fn compute_scenario_ground_track(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    trajectory: &Trajectory,
    ctx: &PyContext,
    reference_body: Option<&str>,
) -> PyResult<GroundTrackResult> {
    AnalysisBudget::default()
        .validate_sample_count(trajectory.inner.n_points())
        .map_err(to_py_err)?;
    let scenario = scenario.clone_ref().to_core()?;
    let trajectory = trajectory.inner.clone();
    let reference_body = reference_body
        .map(native_core::mission::scenario::BodyRegistryKey::new)
        .transpose()
        .map_err(to_py_err)?;
    let ctx = ctx.get();

    let ground_track = py
        .detach(move || {
            let request = GroundTrackRequest {
                scenario,
                trajectory,
                reference_body,
            };
            CoverageService::ground_track(&request, ctx)
        })
        .map_err(to_py_err)?;

    Ok(ground_track_to_result(&ground_track))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_TERMINATOR_TIMES", MAX_TERMINATOR_TIMES)?;
    m.add("MAX_TERMINATOR_CURVE_POINTS", MAX_TERMINATOR_CURVE_POINTS)?;
    m.add_function(wrap_pyfunction!(compute_scenario_ground_track, m)?)?;
    m.add_function(wrap_pyfunction!(compute_terminator, m)?)?;
    Ok(())
}
