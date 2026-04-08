use std::collections::HashMap;

use native_core::frames::{self, BatchFrameItem, MAX_FRAME_TRAJECTORY_STATES};
use numpy::PyReadonlyArray1;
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

pub(crate) fn parse_frame(
    frame_type: &str,
    reference_body: &str,
    frame_params: Option<&Bound<'_, PyDict>>,
) -> PyResult<frames::Frame> {
    let frame_params_map = extract_frame_params(frame_params)?;
    frames::Frame::parse(frame_type, reference_body, &frame_params_map).map_err(to_py_err)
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
