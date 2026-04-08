use native_core::{
    bodies::global_body_registry,
    coverage::{groundtrack::GroundTrackService, terminator::TerminatorService},
    frames::MAX_FRAME_TRAJECTORY_STATES,
    spice::global_native_spice,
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
    types::frame_result::{GroundTrackResult, GroundTracksResult, TerminatorResult},
};

#[pyfunction]
#[pyo3(signature = (
    reference_body,
    trajectory_states_list,
    sample_times,
    trajectory_times_list
))]
fn compute_ground_tracks<'py>(
    py: Python<'py>,
    reference_body: &str,
    trajectory_states_list: &Bound<'py, PyList>,
    sample_times: PyReadonlyArray1<'py, f64>,
    trajectory_times_list: &Bound<'py, PyList>,
) -> PyResult<GroundTracksResult> {
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let spice = global_native_spice().map_err(to_py_err)?;
    let registry = global_body_registry();
    let ephem = registry
        .build_frame_bundle(&[reference_body], &times, spice)
        .map_err(to_py_err)?;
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

    let ground_tracks = py.detach(move || {
        let mut results: Vec<Option<GroundTrackResult>> = Vec::with_capacity(n);
        for (states, traj_times) in all_states.iter().zip(all_traj_times.iter()) {
            let gt = GroundTrackService::compute(
                Some(spice),
                &reference_body,
                &ephem,
                Some(states),
                Some(&times),
                traj_times.as_deref(),
            );
            results.push(gt.as_ref().map(ground_track_to_result));
        }
        results
    });

    Ok(GroundTracksResult { ground_tracks })
}

#[pyfunction]
#[pyo3(signature = (reference_body, sample_times, n_curve_points = 181))]
fn compute_terminator<'py>(
    py: Python<'py>,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_curve_points: usize,
) -> PyResult<Option<TerminatorResult>> {
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let spice = global_native_spice().map_err(to_py_err)?;
    let registry = global_body_registry();
    let ephem = registry
        .build_frame_bundle(&[reference_body, "sun"], &times, spice)
        .map_err(to_py_err)?;
    let reference_body = reference_body.to_owned();

    let result = py.detach(move || {
        TerminatorService::compute(
            Some(spice),
            &reference_body,
            &ephem,
            Some(&times),
            n_curve_points,
        )
    });

    Ok(result.as_ref().map(terminator_to_result))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_ground_tracks, m)?)?;
    m.add_function(wrap_pyfunction!(compute_terminator, m)?)?;
    Ok(())
}
