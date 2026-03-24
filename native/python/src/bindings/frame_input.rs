use std::collections::HashMap;

use native_core::{
    frames,
    frames::{
        BatchFrameItem, FrameRequest, GroundTrackRequest, MAX_FRAME_TIME_SAMPLES,
        MAX_FRAME_TRAJECTORY_STATES, MAX_GROUND_TRACK_TIMES,
    },
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::bindings::{
    py_arrays::{read_opt_vec1_bounded, validate_finite_slice, validate_len_limit},
    py_errors::to_py_err,
};

pub(crate) fn extract_frame_params(
    dict: Option<&Bound<'_, PyDict>>,
) -> PyResult<HashMap<String, frames::FrameParamValue>> {
    let mut out = HashMap::new();
    let Some(d) = dict else {
        return Ok(out);
    };
    for (k, v) in d.iter() {
        let key: String = k.extract()?;
        let val = if let Ok(b) = v.extract::<bool>() {
            frames::FrameParamValue::Bool(b)
        } else if let Ok(i) = v.extract::<i64>() {
            frames::FrameParamValue::Int(i)
        } else if let Ok(f) = v.extract::<f64>() {
            frames::FrameParamValue::Float(f)
        } else if let Ok(s) = v.extract::<String>() {
            frames::FrameParamValue::String(s)
        } else {
            return Err(PyValueError::new_err(format!(
                "frame_params['{key}'] must be bool|int|float|string"
            )));
        };
        out.insert(key, val);
    }
    Ok(out)
}

pub(crate) fn parse_frame_spec(
    frame_type: &str,
    reference_body: &str,
    frame_params: Option<&Bound<'_, PyDict>>,
) -> PyResult<frames::FrameSpec> {
    let frame_params_map = extract_frame_params(frame_params)?;
    frames::FrameSpec::parse(frame_type, reference_body, &frame_params_map).map_err(to_py_err)
}

pub(crate) fn parse_frame_bundle_from_arrays(
    body_names: Vec<String>,
    body_ephemeris: PyReadonlyArray3<'_, f64>,
    trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
    sample_times: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameRequest> {
    build_frame_request(
        array_ephemeris_to_bundle(&body_names, body_ephemeris)?,
        array_states_to_vec(trajectory_states)?,
        sample_times,
        trajectory_times,
        None,
        None,
    )
}

pub(crate) fn parse_frame_bundle_from_dict(
    body_ephemeris: &Bound<'_, PyDict>,
    trajectory_states: Option<&Bound<'_, PyList>>,
    sample_times: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'_, f64>>,
    reference_states: Option<&Bound<'_, PyList>>,
    reference_times: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameRequest> {
    build_frame_request(
        py_ephemeris_to_bundle(body_ephemeris)?,
        py_states_to_vec(trajectory_states)?,
        sample_times,
        trajectory_times,
        py_states_to_vec(reference_states)?,
        read_opt_vec1_bounded(
            "reference_times",
            reference_times,
            MAX_FRAME_TRAJECTORY_STATES,
        )?,
    )
}

pub(crate) fn parse_ground_track_request(
    body_ephemeris: &Bound<'_, PyDict>,
    reference_body: &str,
    frame_type: &str,
    frame_params: Option<&Bound<'_, PyDict>>,
    n_times: usize,
    n_curve_points: usize,
) -> PyResult<GroundTrackRequest> {
    validate_len_limit("ground-track n_times", n_times, MAX_GROUND_TRACK_TIMES)?;
    Ok(GroundTrackRequest {
        body_ephemeris: py_ephemeris_to_bundle(body_ephemeris)?,
        spec: parse_frame_spec(frame_type, reference_body, frame_params)?,
        n_times,
        n_curve_points,
    })
}

fn array_ephemeris_to_bundle(
    body_names: &[String],
    body_ephemeris: PyReadonlyArray3<'_, f64>,
) -> PyResult<frames::FrameBundle> {
    let arr = body_ephemeris.as_array();
    let shape = arr.shape();
    if shape[0] != body_names.len() {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris first dimension {} does not match body_names length {}",
            shape[0],
            body_names.len()
        )));
    }
    let cols = shape[2];
    if cols != 3 && cols != 6 {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris last dimension must be 3 or 6, got {}",
            cols
        )));
    }
    let has_vel = cols == 6;

    let n_times = shape[1];
    validate_len_limit("body_ephemeris time axis", n_times, MAX_FRAME_TIME_SAMPLES)?;

    let mut out = Vec::with_capacity(body_names.len());
    for (body_idx, name) in body_names.iter().enumerate() {
        let mut positions = Vec::with_capacity(n_times);
        let mut velocities = if has_vel {
            Some(Vec::with_capacity(n_times))
        } else {
            None
        };
        for time_idx in 0..n_times {
            let x = arr[[body_idx, time_idx, 0]];
            let y = arr[[body_idx, time_idx, 1]];
            let z = arr[[body_idx, time_idx, 2]];
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris[{body_idx}, {time_idx}, :] contains non-finite values"
                )));
            }
            positions.push([x, y, z]);
            if has_vel {
                let vx = arr[[body_idx, time_idx, 3]];
                let vy = arr[[body_idx, time_idx, 4]];
                let vz = arr[[body_idx, time_idx, 5]];
                if !(vx.is_finite() && vy.is_finite() && vz.is_finite()) {
                    return Err(PyValueError::new_err(format!(
                        "body_ephemeris[{body_idx}, {time_idx}, 3:6] contains non-finite values"
                    )));
                }
                if let Some(ref mut v) = velocities {
                    v.push([vx, vy, vz]);
                }
            }
        }
        out.push(frames::FrameBody {
            name: name.clone(),
            positions,
            velocities,
        });
    }
    frames::FrameBundle::new(out).map_err(to_py_err)
}

fn array_states_to_vec(
    states: Option<PyReadonlyArray2<'_, f64>>,
) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(states) = states else {
        return Ok(None);
    };
    let arr = states.as_array();
    let shape = arr.shape();
    validate_len_limit(
        "trajectory_states rows",
        shape[0],
        MAX_FRAME_TRAJECTORY_STATES,
    )?;
    let mut rows = Vec::with_capacity(shape[0]);
    for row_idx in 0..shape[0] {
        let mut row = Vec::with_capacity(shape[1]);
        for col_idx in 0..shape[1] {
            let value = arr[[row_idx, col_idx]];
            if !value.is_finite() {
                return Err(PyValueError::new_err(format!(
                    "trajectory_states[{row_idx}, {col_idx}] must be finite"
                )));
            }
            row.push(value);
        }
        rows.push(row);
    }
    Ok(Some(rows))
}

pub(crate) fn py_ephemeris_to_bundle(dict: &Bound<'_, PyDict>) -> PyResult<frames::FrameBundle> {
    let mut out = Vec::with_capacity(dict.len());
    for (k, v) in dict.iter() {
        let key: String = k.extract()?;
        let positions: Vec<Vec<f64>> = v.extract()?;
        validate_len_limit(
            "body_ephemeris time axis",
            positions.len(),
            MAX_FRAME_TIME_SAMPLES,
        )?;
        let has_vel = positions.first().map_or(false, |p| p.len() >= 6);
        let mut body_positions = Vec::with_capacity(positions.len());
        let mut body_velocities: Option<Vec<[f64; 3]>> = if has_vel {
            Some(Vec::with_capacity(positions.len()))
        } else {
            None
        };
        for (i, p) in positions.iter().enumerate() {
            if p.len() < 3 {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris['{key}'][{i}] must have at least 3 elements"
                )));
            }
            let x = p[0];
            let y = p[1];
            let z = p[2];
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris['{key}'][{i}] contains non-finite values"
                )));
            }
            body_positions.push([x, y, z]);
            if has_vel {
                if p.len() < 6 {
                    return Err(PyValueError::new_err(format!(
                        "body_ephemeris['{key}'][{i}] must have 6 elements when velocities are provided"
                    )));
                }
                let vx = p[3];
                let vy = p[4];
                let vz = p[5];
                if !(vx.is_finite() && vy.is_finite() && vz.is_finite()) {
                    return Err(PyValueError::new_err(format!(
                        "body_ephemeris['{key}'][{i}] velocity contains non-finite values"
                    )));
                }
                if let Some(ref mut v) = body_velocities {
                    v.push([vx, vy, vz]);
                }
            }
        }
        out.push(frames::FrameBody {
            name: key,
            positions: body_positions,
            velocities: body_velocities,
        });
    }
    frames::FrameBundle::new(out).map_err(to_py_err)
}

pub(crate) fn py_states_to_vec(
    states: Option<&Bound<'_, PyList>>,
) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(list) = states else {
        return Ok(None);
    };
    let rows: Vec<Vec<f64>> = list.extract()?;
    validate_len_limit(
        "trajectory_states rows",
        rows.len(),
        MAX_FRAME_TRAJECTORY_STATES,
    )?;
    for row in &rows {
        validate_finite_slice("trajectory_states", row)?;
    }
    Ok(Some(rows))
}

pub(crate) fn parse_batch_frame_items(
    trajectory_states_list: &Bound<'_, PyList>,
    trajectory_times_list: &Bound<'_, PyList>,
) -> PyResult<Vec<BatchFrameItem>> {
    let n = trajectory_states_list.len();
    let n_times = trajectory_times_list.len();
    if n_times != n {
        return Err(PyValueError::new_err(format!(
            "trajectory_states_list length ({n}) does not match trajectory_times_list length ({n_times})"
        )));
    }

    let mut items = Vec::with_capacity(n);
    for i in 0..n {
        let states_obj = trajectory_states_list.get_item(i)?;
        let states_list: Bound<'_, PyList> = states_obj.extract()?;
        let states = py_states_to_vec(Some(&states_list))?.ok_or_else(|| {
            PyValueError::new_err(format!("trajectory_states_list[{i}] is empty"))
        })?;

        let times_obj = trajectory_times_list.get_item(i)?;
        let trajectory_times = if times_obj.is_none() {
            None
        } else {
            let arr: PyReadonlyArray1<'_, f64> = times_obj.extract()?;
            read_opt_vec1_bounded(
                &format!("trajectory_times_list[{i}]"),
                Some(arr),
                MAX_FRAME_TRAJECTORY_STATES,
            )?
        };

        items.push(BatchFrameItem {
            trajectory_states: states,
            trajectory_times,
        });
    }
    Ok(items)
}

fn build_frame_request(
    body_ephemeris: frames::FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times: Option<PyReadonlyArray1<'_, f64>>,
    reference_states: Option<Vec<Vec<f64>>>,
    reference_times: Option<Vec<f64>>,
) -> PyResult<FrameRequest> {
    let req = FrameRequest::new(
        body_ephemeris,
        trajectory_states,
        read_opt_vec1_bounded("sample_times", sample_times, MAX_FRAME_TIME_SAMPLES)?,
        read_opt_vec1_bounded(
            "trajectory_times",
            trajectory_times,
            MAX_FRAME_TRAJECTORY_STATES,
        )?,
    )
    .map_err(to_py_err)?;
    Ok(req.with_reference(reference_states, reference_times))
}
