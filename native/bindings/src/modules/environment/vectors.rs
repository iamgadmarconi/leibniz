use native_core::environment::frames::vectors::{
    compute_frame_vectors_from_context, frame_xyz_basis_with_trajectory, lvlh_basis,
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{prelude::*, types::PyDict};

use crate::{
    modules::environment::frame_input::extract_frame_params,
    support::{
        py_arrays::{
            parse_matrix_rows_2d, parse_positions_2d, parse_state_row_list, validate_finite_array,
        },
        py_errors::to_py_err,
    },
    types::{
        environment::frame_result::{
            FrameVectorsBundleResult, FrameXyzBasisResult, LvlhBasisResult,
        },
        runtime::context::PyContext,
    },
};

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
#[expect(clippy::too_many_arguments)]
fn compute_frame_xyz_basis<'py>(
    py: Python<'py>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    trajectory_states: Option<&Bound<'py, pyo3::types::PyList>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<FrameXyzBasisResult> {
    let ctx = ctx.get();
    let times = validate_finite_array("sample_times", sample_times)?;
    let frame_params_map = extract_frame_params(frame_params)?;
    let states = parse_state_row_list(
        "trajectory_states",
        trajectory_states,
        native_core::environment::frames::MAX_FRAME_TRAJECTORY_STATES,
    )?;
    let traj_times = trajectory_times
        .map(|a| validate_finite_array("trajectory_times", a))
        .transpose()?;
    let frame_type = frame_type.to_owned();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            frame_xyz_basis_with_trajectory(
                &ctx,
                &frame_type,
                &reference_body,
                &frame_params_map,
                &times,
                states,
                traj_times,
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
    let states = parse_matrix_rows_2d("trajectory_states", &trajectory_states)?;
    let traj_times = trajectory_times
        .map(|a| validate_finite_array("trajectory_times", a))
        .transpose()?;

    let ref_pos: Option<Vec<[f64; 3]>> = ref_positions
        .map(|a| parse_positions_2d("ref_positions", &a))
        .transpose()?;

    let ref_vel: Option<Vec<[f64; 3]>> = ref_velocities
        .map(|a| parse_positions_2d("ref_velocities", &a))
        .transpose()?;

    let sample_times = sample_times
        .map(|a| validate_finite_array("sample_times", a))
        .transpose()?;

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
#[expect(clippy::too_many_arguments)]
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
    let ctx = ctx.get();
    let times = validate_finite_array("sample_times", sample_times)?;
    let frame_params_map = extract_frame_params(frame_params)?;
    let states = parse_state_row_list(
        "trajectory_states",
        trajectory_states,
        native_core::environment::frames::MAX_FRAME_TRAJECTORY_STATES,
    )?;
    let traj_times = trajectory_times
        .map(|a| validate_finite_array("trajectory_times", a))
        .transpose()?;
    let frame_type = frame_type.to_owned();
    let reference_body = reference_body.to_owned();

    let result = py
        .detach(move || {
            compute_frame_vectors_from_context(
                &ctx,
                &frame_type,
                &reference_body,
                &frame_params_map,
                &times,
                states,
                traj_times,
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
