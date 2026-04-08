use native_core::frames::{
    self,
    vectors::{FrameVectorsRequest, frame_xyz_basis, lvlh_basis},
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{prelude::*, types::PyDict};

use crate::{
    bindings::{
        frame_input::{extract_frame_params, py_states_to_vec},
        py_errors::to_py_err,
    },
    types::{
        context::PyContext,
        frame_result::{FrameVectorsBundleResult, FrameXyzBasisResult, LvlhBasisResult},
    },
};

#[pyfunction]
#[pyo3(signature = (
    frame_type,
    reference_body,
    sample_times,
    ctx,
    frame_params = None,
))]
fn compute_frame_xyz_basis<'py>(
    py: Python<'py>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<FrameXyzBasisResult> {
    let ctx = ctx.inner;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let frame_params_map = extract_frame_params(frame_params)?;
    let frame_type = frame_type.to_owned();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            let frame = frames::Frame::parse(&frame_type, &reference_body, &frame_params_map)?;
            let body_names = frame.required_body_names();
            let name_refs: Vec<&str> = body_names.iter().map(|s| s.as_str()).collect();
            let bundle = ctx
                .bodies()
                .build_frame_bundle(&name_refs, &times, ctx.spice())?;

            let frame_ctx = frames::FrameContext {
                body_ephemeris: &bundle,
                trajectory_states: None,
                sample_times: Some(&times),
                trajectory_times: None,
                reference_states: None,
                reference_times: None,
            };

            frame_xyz_basis(
                Some(ctx.spice()),
                &frame_type,
                &reference_body,
                &frame_params_map,
                &frame_ctx,
            )
        })
        .map_err(to_py_err)?;

    Ok(FrameXyzBasisResult::from_basis(
        result.frame_type,
        &result.basis,
    ))
}

#[pyfunction]
#[pyo3(signature = (
    trajectory_states,
    trajectory_times = None,
    ref_positions = None,
    ref_velocities = None,
    sample_times = None
))]
fn compute_lvlh_basis<'py>(
    py: Python<'py>,
    trajectory_states: PyReadonlyArray2<'py, f64>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    ref_positions: Option<PyReadonlyArray2<'py, f64>>,
    ref_velocities: Option<PyReadonlyArray2<'py, f64>>,
    sample_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<LvlhBasisResult> {
    let arr = trajectory_states.as_array();
    let shape = arr.shape();
    let n_rows = shape[0];
    let n_cols = shape[1];
    let states_slice = trajectory_states.as_slice()?;
    let states: Vec<Vec<f64>> = (0..n_rows)
        .map(|i| (0..n_cols).map(|j| states_slice[i * n_cols + j]).collect())
        .collect();

    let traj_times = trajectory_times.map(|a| a.as_slice().unwrap_or_default().to_vec());

    let ref_pos: Option<Vec<[f64; 3]>> = ref_positions.and_then(|a| {
        let arr = a.as_array();
        let shape = arr.shape();
        let rows = shape[0];
        let cols = shape.get(1).copied().unwrap_or(0);
        if cols < 3 {
            return None;
        }
        let s = a.as_slice().ok()?;
        Some(
            (0..rows)
                .map(|i| [s[i * cols], s[i * cols + 1], s[i * cols + 2]])
                .collect(),
        )
    });

    let ref_vel: Option<Vec<[f64; 3]>> = ref_velocities.and_then(|a| {
        let arr = a.as_array();
        let shape = arr.shape();
        let rows = shape[0];
        let cols = shape.get(1).copied().unwrap_or(0);
        if cols < 3 {
            return None;
        }
        let s = a.as_slice().ok()?;
        Some(
            (0..rows)
                .map(|i| [s[i * cols], s[i * cols + 1], s[i * cols + 2]])
                .collect(),
        )
    });

    let sample_times = sample_times.map(|a| a.as_slice().unwrap_or_default().to_vec());

    let result = py
        .detach(move || {
            lvlh_basis(
                &states,
                traj_times.as_deref(),
                ref_pos.as_deref(),
                ref_vel.as_deref(),
                sample_times.as_deref(),
            )
        })
        .map_err(to_py_err)?;

    Ok(LvlhBasisResult::from_basis(&result.basis))
}

#[pyfunction]
#[pyo3(signature = (
    frame_type,
    reference_body,
    sample_times,
    ctx,
    trajectory_states = None,
    trajectory_times = None,
    frame_params = None,
))]
fn compute_frame_vectors<'py>(
    py: Python<'py>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    trajectory_states: Option<&Bound<'py, pyo3::types::PyList>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<FrameVectorsBundleResult> {
    let ctx = ctx.inner;
    let times: Vec<f64> = sample_times.as_slice()?.to_vec();
    let frame_params_map = extract_frame_params(frame_params)?;
    let states = py_states_to_vec(trajectory_states)?;
    let traj_times = trajectory_times.map(|a| a.as_slice().unwrap_or_default().to_vec());
    let frame_type = frame_type.to_owned();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            let frame = frames::Frame::parse(&frame_type, &reference_body, &frame_params_map)?;
            let body_names = frame.required_body_names();
            let name_refs: Vec<&str> = body_names.iter().map(|s| s.as_str()).collect();
            let bundle = ctx
                .bodies()
                .build_frame_bundle(&name_refs, &times, ctx.spice())?;

            let request = FrameVectorsRequest {
                body_ephemeris: bundle,
                trajectory_states: states,
                sample_times: Some(times),
                trajectory_times: traj_times,
            };

            request.compute(
                Some(ctx.spice()),
                &frame_type,
                &reference_body,
                &frame_params_map,
            )
        })
        .map_err(to_py_err)?;

    Ok(FrameVectorsBundleResult::from_bundle(&result))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_xyz_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_lvlh_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_vectors, m)?)?;
    Ok(())
}
