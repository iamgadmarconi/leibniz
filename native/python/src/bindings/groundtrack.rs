use native_core::{
    coverage::{groundtrack::GroundTrackService, terminator::TerminatorService},
    frames::MAX_FRAME_TRAJECTORY_STATES,
};
use numpy::PyReadonlyArray1;
use pyo3::{
    prelude::*,
    types::{PyList, PyModule},
};

use crate::{
    bindings::{
        frame_output::{ground_track_to_result, terminator_to_result},
        py_arrays::{read_opt_vec1_bounded, validate_finite_slice},
        py_errors::to_py_err,
    },
    types::{
        context::PyContext,
        frame_result::{GroundTracksResult, TerminatorResult},
    },
};

#[pyfunction]
#[pyo3(signature = (
    reference_body,
    trajectory_states_list,
    sample_times,
    trajectory_times_list,
    ctx,
))]
fn compute_ground_tracks<'py>(
    py: Python<'py>,
    reference_body: &str,
    trajectory_states_list: &Bound<'py, PyList>,
    sample_times: PyReadonlyArray1<'py, f64>,
    trajectory_times_list: &Bound<'py, PyList>,
    ctx: &PyContext,
) -> PyResult<GroundTracksResult> {
    let ctx = ctx.inner;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let reference_body = reference_body.to_owned();

    let n = trajectory_states_list.len();
    let mut all_states: Vec<Vec<Vec<f64>>> = Vec::with_capacity(n);
    let mut all_traj_times: Vec<Option<Vec<f64>>> = Vec::with_capacity(n);

    for i in 0..n {
        let states_obj = trajectory_states_list.get_item(i)?;
        let states_list: Bound<'_, PyList> = states_obj.extract()?;
        let states: Vec<Vec<f64>> = states_list.extract()?;
        for row in &states {
            validate_finite_slice("trajectory_states", row)?;
        }

        let times_obj = trajectory_times_list.get_item(i)?;
        let traj_times: Option<Vec<f64>> = if times_obj.is_none() {
            None
        } else {
            let arr: PyReadonlyArray1<'_, f64> = times_obj.extract()?;
            read_opt_vec1_bounded(
                &format!("trajectory_times_list[{i}]"),
                Some(arr),
                MAX_FRAME_TRAJECTORY_STATES,
            )?
        };

        all_states.push(states);
        all_traj_times.push(traj_times);
    }

    let ground_tracks = py
        .detach(move || {
            let items: Vec<(&[Vec<f64>], Option<&[f64]>)> = all_states
                .iter()
                .zip(all_traj_times.iter())
                .map(|(states, traj_times)| (states.as_slice(), traj_times.as_deref()))
                .collect();
            GroundTrackService::compute_batch_from_context(&ctx, &reference_body, &items, &times)
        })
        .map_err(to_py_err)?;

    Ok(GroundTracksResult {
        ground_tracks: ground_tracks
            .iter()
            .map(|track| track.as_ref().map(ground_track_to_result))
            .collect(),
    })
}

#[pyfunction]
#[pyo3(signature = (reference_body, sample_times, ctx, n_curve_points = 181))]
fn compute_terminator<'py>(
    py: Python<'py>,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    n_curve_points: usize,
) -> PyResult<Option<TerminatorResult>> {
    let ctx = ctx.inner;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            TerminatorService::compute_from_context(&ctx, &reference_body, &times, n_curve_points)
        })
        .map_err(to_py_err)?;

    Ok(result.as_ref().map(terminator_to_result))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_ground_tracks, m)?)?;
    m.add_function(wrap_pyfunction!(compute_terminator, m)?)?;
    Ok(())
}
