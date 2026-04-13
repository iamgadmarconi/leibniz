use std::collections::HashMap;

use native_core::environment::frames;
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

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
