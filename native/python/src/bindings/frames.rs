use native_core::{
    bodies::global_body_registry,
    frames::{BatchFrameRequest, BatchFrameService, FrameRequest, transform_positions_flat},
    spice::global_native_spice,
};
use numpy::{PyArray1, PyReadonlyArray1};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::{
    bindings::{
        frame_input::{parse_batch_frame_items, parse_frame, py_states_to_vec},
        frame_output::{pack_batch_frame_result, pack_frame_result},
        py_errors::to_py_err,
    },
    types::frame_result::{BatchFrameOutputResult, FrameOutputResult},
};

#[pyfunction]
#[pyo3(signature = (
    trajectory_states,
    frame_type,
    reference_body,
    sample_times,
    trajectory_times = None,
    frame_params = None,
    reference_states = None,
    reference_times = None
))]
fn transform_frame_bundle<'py>(
    _py: Python<'py>,
    trajectory_states: Option<&Bound<'py, PyList>>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
    reference_states: Option<&Bound<'py, PyList>>,
    reference_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<FrameOutputResult> {
    let frame = parse_frame(frame_type, reference_body, frame_params)?;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let states = py_states_to_vec(trajectory_states)?;
    let traj_times = trajectory_times.map(|a| a.as_slice().unwrap_or_default().to_vec());
    let ref_states = py_states_to_vec(reference_states)?;
    let ref_times = reference_times.map(|a| a.as_slice().unwrap_or_default().to_vec());

    let spice = global_native_spice().map_err(to_py_err)?;
    let request = FrameRequest::from_frame(
        &frame, &times, states, traj_times, ref_states, ref_times, spice,
    )
    .map_err(to_py_err)?;

    let result = request.execute(Some(spice), &frame).map_err(to_py_err)?;
    pack_frame_result(result)
}

#[pyfunction]
#[pyo3(signature = (positions_flat, ref_positions_flat, n_points, frame_type))]
fn transform_frame_positions_flat<'py>(
    py: Python<'py>,
    positions_flat: PyReadonlyArray1<'py, f64>,
    ref_positions_flat: PyReadonlyArray1<'py, f64>,
    n_points: usize,
    frame_type: &str,
) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let result = transform_positions_flat(
        frame_type,
        positions_flat.as_slice()?,
        ref_positions_flat.as_slice()?,
        n_points,
    )
    .map_err(to_py_err)?;
    Ok(PyArray1::from_vec(py, result))
}

#[pyfunction]
#[pyo3(signature = (
    trajectory_states_list,
    frame_type,
    reference_body,
    sample_times,
    trajectory_times_list,
    frame_params = None,
    reference_index = 0,
    max_threads = None
))]
fn batch_transform_frame_bundle<'py>(
    py: Python<'py>,
    trajectory_states_list: &Bound<'py, PyList>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    trajectory_times_list: &Bound<'py, PyList>,
    frame_params: Option<&Bound<'py, PyDict>>,
    reference_index: usize,
    max_threads: Option<usize>,
) -> PyResult<BatchFrameOutputResult> {
    let frame = parse_frame(frame_type, reference_body, frame_params)?;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let items = parse_batch_frame_items(trajectory_states_list, trajectory_times_list)?;

    let spice = global_native_spice().map_err(to_py_err)?;
    let registry = global_body_registry();
    let body_names = frame.required_body_names();
    let name_refs: Vec<&str> = body_names.iter().map(|s| s.as_str()).collect();
    let ephem = registry
        .build_frame_bundle(&name_refs, &times, spice)
        .map_err(to_py_err)?;

    let request = BatchFrameRequest {
        body_ephemeris: ephem,
        sample_times: times,
        frame,
        items,
        reference_index,
    };

    let response = py
        .detach(move || BatchFrameService::run(Some(spice), request, max_threads))
        .map_err(to_py_err)?;
    pack_batch_frame_result(response)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(transform_frame_positions_flat, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle, m)?)?;
    m.add_function(wrap_pyfunction!(batch_transform_frame_bundle, m)?)?;
    m.add(
        "transform_frame",
        m.getattr("transform_frame_positions_flat")?,
    )?;
    Ok(())
}
