use std::collections::HashMap;

use native_core::environment::frames::{self, MAX_FRAME_TRAJECTORY_STATES};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::support::py_arrays::{validate_finite_slice, validate_len_limit};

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
