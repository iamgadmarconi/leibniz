use native_core::environment::frames::vectors::{
    FrameVectorReferenceSeries, FrameVectorSampleShape, FrameVectorSamples,
    compute_frame_vectors_from_context, frame_xyz_basis_with_trajectory, lvlh_basis,
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    modules::environment::frame_input::extract_frame_params,
    support::{
        py_arrays::{parse_positions_2d, parse_state_samples_6, validate_finite_array},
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn compute_frame_xyz_basis<'py>(
    py: Python<'py>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    trajectory_states: Option<PyReadonlyArray2<'py, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<FrameXyzBasisResult> {
    preflight_frame_inputs(
        &sample_times,
        trajectory_states.as_ref(),
        trajectory_times.as_ref(),
    )?;
    let ctx = ctx.get();
    let times = validate_finite_array("sample_times", sample_times)?;
    let frame_params_map = extract_frame_params(frame_params)?;
    let states = trajectory_states
        .map(|values| parse_frame_state_rows(&values))
        .transpose()?;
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
    trajectory_times,
    ref_positions = None,
    ref_velocities = None,
    sample_times = None
))]
fn compute_lvlh_basis<'py>(
    py: Python<'py>,
    trajectory_states: PyReadonlyArray2<'py, f64>,
    trajectory_times: PyReadonlyArray1<'py, f64>,
    ref_positions: Option<PyReadonlyArray2<'py, f64>>,
    ref_velocities: Option<PyReadonlyArray2<'py, f64>>,
    sample_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<LvlhBasisResult> {
    preflight_lvlh_shape(
        &trajectory_states,
        Some(&trajectory_times),
        ref_positions.as_ref(),
        ref_velocities.as_ref(),
        sample_times.as_ref(),
    )?;
    preflight_lvlh_values(
        &trajectory_states,
        &trajectory_times,
        ref_positions.as_ref(),
        ref_velocities.as_ref(),
        sample_times.as_ref(),
    )?;

    let states = parse_state_samples_6("trajectory_states", &trajectory_states)?;
    let traj_times = validate_finite_array("trajectory_times", trajectory_times)?;

    let ref_pos: Option<Vec<[f64; 3]>> = ref_positions
        .map(|a| parse_positions_2d("ref_positions", &a))
        .transpose()?;

    let ref_vel: Option<Vec<[f64; 3]>> = ref_velocities
        .map(|a| parse_positions_2d("ref_velocities", &a))
        .transpose()?;

    let reference_times = sample_times
        .map(|a| validate_finite_array("sample_times", a))
        .transpose()?;

    let reference = match (reference_times, ref_pos, ref_vel) {
        (None, None, None) => None,
        (Some(times), Some(positions), Some(velocities)) => {
            Some(FrameVectorReferenceSeries::new(times, positions, velocities).map_err(to_py_err)?)
        }
        _ => {
            return Err(PyValueError::new_err(
                "ref_positions, ref_velocities, and sample_times must be supplied together",
            ));
        }
    };
    let samples = FrameVectorSamples::new(states, traj_times, reference).map_err(to_py_err)?;

    let result = py.detach(move || lvlh_basis(&samples)).map_err(to_py_err)?;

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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn compute_frame_vectors<'py>(
    py: Python<'py>,
    frame_type: &str,
    reference_body: &str,
    sample_times: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
    trajectory_states: Option<PyReadonlyArray2<'py, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
) -> PyResult<FrameVectorsBundleResult> {
    preflight_frame_inputs(
        &sample_times,
        trajectory_states.as_ref(),
        trajectory_times.as_ref(),
    )?;
    let ctx = ctx.get();
    let times = validate_finite_array("sample_times", sample_times)?;
    let frame_params_map = extract_frame_params(frame_params)?;
    let states = trajectory_states
        .map(|values| parse_frame_state_rows(&values))
        .transpose()?;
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

/// Validate option completeness and cardinality without copying any NumPy
/// payloads. Numeric validation and ownership conversion happen
/// only after this preflight succeeds.
fn preflight_frame_inputs(
    sample_times: &PyReadonlyArray1<'_, f64>,
    trajectory_states: Option<&PyReadonlyArray2<'_, f64>>,
    trajectory_times: Option<&PyReadonlyArray1<'_, f64>>,
) -> PyResult<()> {
    let sample_count = sample_times.as_array().len();
    if sample_count == 0 {
        return Err(PyValueError::new_err(
            "sample_times must contain at least one sample",
        ));
    }
    native_core::environment::frames::validate_len_limit(
        "sample_times",
        sample_count,
        native_core::environment::frames::MAX_FRAME_TIME_SAMPLES,
    )
    .map_err(to_py_err)?;
    validate_time_array_view("sample_times", sample_times)?;

    match (trajectory_states, trajectory_times) {
        (None, None) => Ok(()),
        (Some(states), Some(times)) => {
            let state_view = states.as_array();
            if state_view.ncols() != 6 {
                return Err(PyValueError::new_err(format!(
                    "trajectory_states must have shape (n, 6), got shape {:?}",
                    state_view.shape()
                )));
            }
            FrameVectorSampleShape::validate(
                state_view.nrows(),
                Some(times.as_array().len()),
                None,
                None,
                None,
            )
            .map_err(to_py_err)?;
            validate_time_array_view("trajectory_times", times)?;
            validate_matrix_finite("trajectory_states", states)?;
            Ok(())
        }
        (Some(_), None) => Err(PyValueError::new_err(
            "trajectory_times must be supplied with trajectory_states",
        )),
        (None, Some(_)) => Err(PyValueError::new_err(
            "trajectory_states must be supplied with trajectory_times",
        )),
    }
}

fn parse_frame_state_rows(
    trajectory_states: &PyReadonlyArray2<'_, f64>,
) -> PyResult<Vec<Vec<f64>>> {
    Ok(
        parse_state_samples_6("trajectory_states", trajectory_states)?
            .into_iter()
            .map(|state| state.to_vec())
            .collect(),
    )
}

fn preflight_lvlh_shape(
    trajectory_states: &PyReadonlyArray2<'_, f64>,
    trajectory_times: Option<&PyReadonlyArray1<'_, f64>>,
    ref_positions: Option<&PyReadonlyArray2<'_, f64>>,
    ref_velocities: Option<&PyReadonlyArray2<'_, f64>>,
    sample_times: Option<&PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameVectorSampleShape> {
    let trajectory_view = trajectory_states.as_array();
    if trajectory_view.ncols() != 6 {
        return Err(PyValueError::new_err(format!(
            "trajectory_states must have shape (n, 6), got shape {:?}",
            trajectory_view.shape()
        )));
    }
    if let Some(positions) = ref_positions {
        let view = positions.as_array();
        if view.ncols() != 3 {
            return Err(PyValueError::new_err(format!(
                "ref_positions must have shape (n, 3), got shape {:?}",
                view.shape()
            )));
        }
    }
    if let Some(velocities) = ref_velocities {
        let view = velocities.as_array();
        if view.ncols() != 3 {
            return Err(PyValueError::new_err(format!(
                "ref_velocities must have shape (n, 3), got shape {:?}",
                view.shape()
            )));
        }
    }

    FrameVectorSampleShape::validate(
        trajectory_view.nrows(),
        trajectory_times.map(|times| times.as_array().len()),
        ref_positions.map(|positions| positions.as_array().nrows()),
        ref_velocities.map(|velocities| velocities.as_array().nrows()),
        sample_times.map(|times| times.as_array().len()),
    )
    .map_err(to_py_err)
}

fn preflight_lvlh_values(
    trajectory_states: &PyReadonlyArray2<'_, f64>,
    trajectory_times: &PyReadonlyArray1<'_, f64>,
    ref_positions: Option<&PyReadonlyArray2<'_, f64>>,
    ref_velocities: Option<&PyReadonlyArray2<'_, f64>>,
    sample_times: Option<&PyReadonlyArray1<'_, f64>>,
) -> PyResult<()> {
    validate_matrix_finite("trajectory_states", trajectory_states)?;
    validate_time_array_view("trajectory_times", trajectory_times)?;
    if let Some(positions) = ref_positions {
        validate_matrix_finite("ref_positions", positions)?;
    }
    if let Some(velocities) = ref_velocities {
        validate_matrix_finite("ref_velocities", velocities)?;
    }
    if let Some(times) = sample_times {
        validate_time_array_view("sample_times", times)?;
    }
    Ok(())
}

fn validate_matrix_finite(label: &str, values: &PyReadonlyArray2<'_, f64>) -> PyResult<()> {
    if values.as_array().iter().any(|value| !value.is_finite()) {
        return Err(PyValueError::new_err(format!(
            "{label} must contain only finite values"
        )));
    }
    Ok(())
}

fn validate_time_array_view(label: &str, values: &PyReadonlyArray1<'_, f64>) -> PyResult<()> {
    let mut previous = None;
    for value in values.as_array().iter().copied() {
        if !value.is_finite() {
            return Err(PyValueError::new_err(format!(
                "{label} must contain only finite values"
            )));
        }
        if let Some(previous) = previous
            && value <= previous
        {
            return Err(PyValueError::new_err(format!(
                "{label} must be strictly increasing"
            )));
        }
        previous = Some(value);
    }
    Ok(())
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add(
        "MAX_FRAME_TIME_SAMPLES",
        native_core::environment::frames::MAX_FRAME_TIME_SAMPLES,
    )?;
    m.add(
        "MAX_FRAME_TRAJECTORY_STATES",
        native_core::environment::frames::MAX_FRAME_TRAJECTORY_STATES,
    )?;
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_xyz_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_lvlh_basis, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(compute_frame_vectors, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use numpy::{PyArray1, PyArray2, PyArrayMethods};

    use super::*;

    fn with_python(test: impl for<'py> FnOnce(Python<'py>)) {
        Python::initialize();
        Python::attach(test);
    }

    #[test]
    fn lvlh_binding_preflight_rejects_partial_reference_options() {
        with_python(|py| {
            let states =
                PyArray2::from_vec2(py, &[vec![7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]]).unwrap();
            let trajectory_times = PyArray1::from_vec(py, vec![0.0]);
            let positions = PyArray2::from_vec2(py, &[vec![0.0, 0.0, 0.0]]).unwrap();
            let sample_times = PyArray1::from_vec(py, vec![0.0]);
            let states = states.readonly();
            let trajectory_times = trajectory_times.readonly();
            let positions = positions.readonly();
            let sample_times = sample_times.readonly();

            let error = preflight_lvlh_shape(
                &states,
                Some(&trajectory_times),
                Some(&positions),
                None,
                Some(&sample_times),
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains("must be supplied together"), "{error}");
        });
    }

    #[test]
    fn lvlh_binding_preflight_rejects_cardinality_before_payload_copy() {
        with_python(|py| {
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
                    vec![7_001.0, 0.0, 0.0, 0.0, 7.5, 0.0],
                ],
            )
            .unwrap();
            let short_trajectory_times = PyArray1::from_vec(py, vec![0.0]);
            let states = states.readonly();
            let short_trajectory_times = short_trajectory_times.readonly();

            let error =
                preflight_lvlh_shape(&states, Some(&short_trajectory_times), None, None, None)
                    .unwrap_err()
                    .to_string();
            assert!(error.contains("trajectory_times"), "{error}");

            let single_state =
                PyArray2::from_vec2(py, &[vec![7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]]).unwrap();
            let trajectory_times = PyArray1::from_vec(py, vec![0.0]);
            let positions =
                PyArray2::from_vec2(py, &[vec![0.0, 0.0, 0.0], vec![1.0, 0.0, 0.0]]).unwrap();
            let velocities =
                PyArray2::from_vec2(py, &[vec![0.0, 0.0, 0.0], vec![1.0, 0.0, 0.0]]).unwrap();
            let longer_sample_times = PyArray1::from_vec(py, vec![0.0, 1.0, 2.0]);
            let single_state = single_state.readonly();
            let trajectory_times = trajectory_times.readonly();
            let positions = positions.readonly();
            let velocities = velocities.readonly();
            let longer_sample_times = longer_sample_times.readonly();

            let error = preflight_lvlh_shape(
                &single_state,
                Some(&trajectory_times),
                Some(&positions),
                Some(&velocities),
                Some(&longer_sample_times),
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains("sample_times"), "{error}");
        });
    }

    #[test]
    fn lvlh_binding_propagates_value_and_geometry_errors() {
        with_python(|py| {
            let nonfinite_states =
                PyArray2::from_vec2(py, &[vec![7_000.0, 0.0, 0.0, 0.0, f64::NAN, 0.0]]).unwrap();
            let times = PyArray1::from_vec(py, vec![0.0]);
            let error = compute_lvlh_basis(
                py,
                nonfinite_states.readonly(),
                times.readonly(),
                None,
                None,
                None,
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains("finite"), "{error}");

            let degenerate_states =
                PyArray2::from_vec2(py, &[vec![0.0, 0.0, 0.0, 0.0, 7.5, 0.0]]).unwrap();
            let times = PyArray1::from_vec(py, vec![0.0]);
            assert!(
                compute_lvlh_basis(
                    py,
                    degenerate_states.readonly(),
                    times.readonly(),
                    None,
                    None,
                    None,
                )
                .is_err()
            );
        });
    }

    #[test]
    fn frame_binding_preflight_rejects_missing_times_and_wrong_row_width() {
        with_python(|py| {
            let sample_times = PyArray1::from_vec(py, vec![0.0]);
            let rows = PyArray2::from_vec2(py, &[vec![7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]]).unwrap();
            let sample_times = sample_times.readonly();
            let rows = rows.readonly();

            let missing = preflight_frame_inputs(&sample_times, Some(&rows), None)
                .unwrap_err()
                .to_string();
            assert!(missing.contains("trajectory_times"), "{missing}");

            let short_rows = PyArray2::from_vec2(py, &[vec![0.0; 5]]).unwrap();
            let trajectory_times = PyArray1::from_vec(py, vec![0.0]);
            let short_rows = short_rows.readonly();
            let trajectory_times = trajectory_times.readonly();
            let width =
                preflight_frame_inputs(&sample_times, Some(&short_rows), Some(&trajectory_times))
                    .unwrap_err()
                    .to_string();
            assert!(width.contains("shape (n, 6)"), "{width}");
        });
    }
}
