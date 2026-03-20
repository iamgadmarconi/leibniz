use numpy::{PyArray1, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::frame_input::{
    parse_frame_bundle_from_arrays, parse_frame_bundle_from_dict, parse_frame_spec,
    parse_ground_track_request,
};
use crate::bindings::frame_output::{groundtrack_to_pydict, pack_frame_result_arrays};
use crate::bindings::py_errors::to_py_err;
use native_core::frames::{FrameRequest, transform_positions_flat};
use native_core::spice::global_native_spice;

#[pyclass]
pub(crate) struct NativeFrameBundle {
    input: FrameRequest,
}

impl NativeFrameBundle {
    fn from_arrays(
        body_names: Vec<String>,
        body_ephemeris: PyReadonlyArray3<'_, f64>,
        trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
        sample_times: Option<PyReadonlyArray1<'_, f64>>,
        trajectory_times: Option<PyReadonlyArray1<'_, f64>>,
    ) -> PyResult<Self> {
        Ok(Self {
            input: parse_frame_bundle_from_arrays(
                body_names,
                body_ephemeris,
                trajectory_states,
                sample_times,
                trajectory_times,
            )?,
        })
    }

    fn execute<'py>(
        &self,
        py: Python<'py>,
        frame_type: &str,
        reference_body: &str,
        frame_params: Option<&Bound<'py, PyDict>>,
        n_curve_points: usize,
    ) -> PyResult<Bound<'py, PyDict>> {
        let spec = parse_frame_spec(frame_type, reference_body, frame_params)?;
        let spice = global_native_spice().map_err(to_py_err)?;
        let result = self
            .input
            .execute(Some(spice), &spec, n_curve_points)
            .map_err(to_py_err)?;
        pack_frame_result_arrays(py, result)
    }
}

#[pymethods]
impl NativeFrameBundle {
    #[new]
    #[pyo3(signature = (
        body_names,
        body_ephemeris,
        trajectory_states = None,
        sample_times = None,
        trajectory_times = None
    ))]
    fn new(
        body_names: Vec<String>,
        body_ephemeris: PyReadonlyArray3<'_, f64>,
        trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
        sample_times: Option<PyReadonlyArray1<'_, f64>>,
        trajectory_times: Option<PyReadonlyArray1<'_, f64>>,
    ) -> PyResult<Self> {
        Self::from_arrays(
            body_names,
            body_ephemeris,
            trajectory_states,
            sample_times,
            trajectory_times,
        )
    }

    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.input.body_names()
    }

    #[pyo3(signature = (frame_type, reference_body, frame_params = None, n_curve_points = 181))]
    fn transform<'py>(
        &self,
        py: Python<'py>,
        frame_type: &str,
        reference_body: &str,
        frame_params: Option<&Bound<'py, PyDict>>,
        n_curve_points: usize,
    ) -> PyResult<Bound<'py, PyDict>> {
        self.execute(py, frame_type, reference_body, frame_params, n_curve_points)
    }
}

#[pyfunction]
#[pyo3(signature = (
    body_ephemeris,
    trajectory_states,
    frame_type,
    reference_body,
    sample_times = None,
    trajectory_times = None,
    frame_params = None,
    n_curve_points = 181,
    reference_states = None,
    reference_times = None
))]
fn transform_frame_bundle<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    trajectory_states: Option<&Bound<'py, PyList>>,
    frame_type: &str,
    reference_body: &str,
    sample_times: Option<PyReadonlyArray1<'py, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
    n_curve_points: usize,
    reference_states: Option<&Bound<'py, PyList>>,
    reference_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<Bound<'py, PyDict>> {
    let bundle = NativeFrameBundle {
        input: parse_frame_bundle_from_dict(
            body_ephemeris,
            trajectory_states,
            sample_times,
            trajectory_times,
            reference_states,
            reference_times,
        )?,
    };
    bundle.execute(py, frame_type, reference_body, frame_params, n_curve_points)
}

#[pyfunction]
#[pyo3(signature = (
    body_names,
    body_ephemeris,
    frame_type,
    reference_body,
    trajectory_states = None,
    sample_times = None,
    trajectory_times = None,
    frame_params = None,
    n_curve_points = 181
))]
fn transform_frame_bundle_arrays<'py>(
    py: Python<'py>,
    body_names: Vec<String>,
    body_ephemeris: PyReadonlyArray3<'py, f64>,
    frame_type: &str,
    reference_body: &str,
    trajectory_states: Option<PyReadonlyArray2<'py, f64>>,
    sample_times: Option<PyReadonlyArray1<'py, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
    n_curve_points: usize,
) -> PyResult<Bound<'py, PyDict>> {
    NativeFrameBundle::from_arrays(
        body_names,
        body_ephemeris,
        trajectory_states,
        sample_times,
        trajectory_times,
    )?
    .execute(py, frame_type, reference_body, frame_params, n_curve_points)
}

#[pyfunction]
#[pyo3(signature = (body_ephemeris, reference_body, frame_type, n_times, frame_params = None, n_curve_points = 181))]
fn compute_ground_track_terminator<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    reference_body: &str,
    frame_type: &str,
    n_times: usize,
    frame_params: Option<&Bound<'py, PyDict>>,
    n_curve_points: usize,
) -> PyResult<Option<Bound<'py, PyDict>>> {
    let command = parse_ground_track_request(
        body_ephemeris,
        reference_body,
        frame_type,
        frame_params,
        n_times,
        n_curve_points,
    )?;
    match command.execute().map_err(to_py_err)? {
        Some(v) => Ok(Some(groundtrack_to_pydict(py, &v)?)),
        None => Ok(None),
    }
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

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(transform_frame_positions_flat, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle_arrays, m)?)?;
    m.add_function(wrap_pyfunction!(compute_ground_track_terminator, m)?)?;
    m.add(
        "transform_frame",
        m.getattr("transform_frame_positions_flat")?,
    )?;
    m.add(
        "compute_ground_track_terminator_native",
        m.getattr("compute_ground_track_terminator")?,
    )?;
    m.add_class::<NativeFrameBundle>()?;
    Ok(())
}
