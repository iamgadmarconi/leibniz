use std::collections::HashMap;

use numpy::{PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::bindings::py_arrays::read_opt_vec1_bounded;
use crate::frames;
use crate::frames::application::{
    FrameRequest, GroundTrackRequest, MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES,
    MAX_GROUND_TRACK_TIMES,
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
    frames::FrameSpec::parse(frame_type, reference_body, frame_params_map).map_err(PyErr::from)
}

pub(crate) fn parse_frame_bundle_from_arrays(
    body_names: Vec<String>,
    body_ephemeris: PyReadonlyArray3<'_, f64>,
    trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
    sample_times_et: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameRequest> {
    build_frame_request(
        array_ephemeris_to_bundle(&body_names, body_ephemeris)?,
        array_states_to_vec(trajectory_states)?,
        sample_times_et,
        trajectory_times_et,
    )
}

pub(crate) fn parse_frame_bundle_from_dict(
    body_ephemeris: &Bound<'_, PyDict>,
    trajectory_states: Option<&Bound<'_, PyList>>,
    sample_times_et: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameRequest> {
    build_frame_request(
        py_ephemeris_to_bundle(body_ephemeris)?,
        py_states_to_vec(trajectory_states)?,
        sample_times_et,
        trajectory_times_et,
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
    if n_times > MAX_GROUND_TRACK_TIMES {
        return Err(PyValueError::new_err(format!(
            "ground-track n_times length {} exceeds the supported limit of {}",
            n_times, MAX_GROUND_TRACK_TIMES
        )));
    }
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
    if shape[2] != 3 {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris last dimension must be 3, got {}",
            shape[2]
        )));
    }

    let n_times = shape[1];
    if n_times > MAX_FRAME_TIME_SAMPLES {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris time axis length {} exceeds the supported limit of {}",
            n_times, MAX_FRAME_TIME_SAMPLES
        )));
    }

    let mut out = Vec::with_capacity(body_names.len());
    for (body_idx, name) in body_names.iter().enumerate() {
        let mut positions = Vec::with_capacity(n_times);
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
        }
        out.push(frames::FrameBody {
            name: name.clone(),
            positions,
        });
    }
    frames::FrameBundle::new(out).map_err(PyErr::from)
}

fn array_states_to_vec(
    states: Option<PyReadonlyArray2<'_, f64>>,
) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(states) = states else {
        return Ok(None);
    };
    let arr = states.as_array();
    let shape = arr.shape();
    if shape[0] > MAX_FRAME_TRAJECTORY_STATES {
        return Err(PyValueError::new_err(format!(
            "trajectory_states rows length {} exceeds the supported limit of {}",
            shape[0], MAX_FRAME_TRAJECTORY_STATES
        )));
    }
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

fn py_ephemeris_to_bundle(dict: &Bound<'_, PyDict>) -> PyResult<frames::FrameBundle> {
    let mut out = Vec::with_capacity(dict.len());
    for (k, v) in dict.iter() {
        let key: String = k.extract()?;
        let positions: Vec<Vec<f64>> = v.extract()?;
        if positions.len() > MAX_FRAME_TIME_SAMPLES {
            return Err(PyValueError::new_err(format!(
                "body_ephemeris time axis length {} exceeds the supported limit of {}",
                positions.len(),
                MAX_FRAME_TIME_SAMPLES
            )));
        }
        let mut body = Vec::with_capacity(positions.len());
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
            body.push([x, y, z]);
        }
        out.push(frames::FrameBody {
            name: key,
            positions: body,
        });
    }
    frames::FrameBundle::new(out).map_err(PyErr::from)
}

fn py_states_to_vec(states: Option<&Bound<'_, PyList>>) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(list) = states else {
        return Ok(None);
    };
    let rows: Vec<Vec<f64>> = list.extract()?;
    if rows.len() > MAX_FRAME_TRAJECTORY_STATES {
        return Err(PyValueError::new_err(format!(
            "trajectory_states rows length {} exceeds the supported limit of {}",
            rows.len(),
            MAX_FRAME_TRAJECTORY_STATES
        )));
    }
    if rows.iter().flatten().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(
            "trajectory_states must contain only finite values",
        ));
    }
    Ok(Some(rows))
}

fn build_frame_request(
    body_ephemeris: frames::FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times_et: Option<PyReadonlyArray1<'_, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<FrameRequest> {
    FrameRequest::new(
        body_ephemeris,
        trajectory_states,
        read_opt_vec1_bounded("sample_times_et", sample_times_et, MAX_FRAME_TIME_SAMPLES)?,
        read_opt_vec1_bounded(
            "trajectory_times_et",
            trajectory_times_et,
            MAX_FRAME_TRAJECTORY_STATES,
        )?,
    )
    .map_err(PyErr::from)
}
