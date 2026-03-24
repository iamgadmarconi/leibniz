use native_core::{
    frames::MAX_FRAME_TRAJECTORY_STATES, groundtrack::GroundTrackService,
    spice::global_native_spice, terminator::TerminatorService,
};
use numpy::PyReadonlyArray1;
use pyo3::{
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::bindings::{
    frame_input::py_ephemeris_to_bundle,
    frame_output::{ground_track_to_pydict_arrays, terminator_to_pydict_arrays},
    py_arrays::{read_opt_vec1_bounded, validate_finite_slice},
    py_errors::to_py_err,
};

#[pyfunction]
#[pyo3(signature = (
    body_ephemeris,
    reference_body,
    trajectory_states_list,
    sample_times,
    trajectory_times_list
))]
fn compute_ground_tracks<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    reference_body: &str,
    trajectory_states_list: &Bound<'py, PyList>,
    sample_times: PyReadonlyArray1<'py, f64>,
    trajectory_times_list: &Bound<'py, PyList>,
) -> PyResult<Bound<'py, PyDict>> {
    let ephem = py_ephemeris_to_bundle(body_ephemeris)?;
    let spice = global_native_spice().map_err(to_py_err)?;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();

    let n = trajectory_states_list.len();
    let gt_list = PyList::empty(py);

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

        let gt = GroundTrackService::compute(
            Some(spice),
            reference_body,
            &ephem,
            Some(&states),
            Some(&times),
            traj_times.as_deref(),
        );

        match gt {
            Some(g) => gt_list.append(ground_track_to_pydict_arrays(py, &g)?)?,
            None => gt_list.append(py.None())?,
        }
    }

    let out = PyDict::new(py);
    out.set_item("ground_tracks", gt_list)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (body_ephemeris, reference_body, sample_times, n_curve_points = 181))]
fn compute_terminator<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_curve_points: usize,
) -> PyResult<Option<Bound<'py, PyDict>>> {
    let ephem = py_ephemeris_to_bundle(body_ephemeris)?;
    let spice = global_native_spice().map_err(to_py_err)?;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();

    let result = TerminatorService::compute(
        Some(spice),
        reference_body,
        &ephem,
        Some(&times),
        n_curve_points,
    );

    match result {
        Some(term) => Ok(Some(terminator_to_pydict_arrays(py, &term)?)),
        None => Ok(None),
    }
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_ground_tracks, m)?)?;
    m.add_function(wrap_pyfunction!(compute_terminator, m)?)?;
    Ok(())
}
