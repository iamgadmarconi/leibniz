use std::collections::HashMap;

use pyo3::prelude::*;
use pyo3::types::PyDict;

pub(crate) fn extract_params(dict: &Bound<'_, PyDict>) -> PyResult<HashMap<String, f64>> {
    let mut map = HashMap::new();
    for (key, value) in dict.iter() {
        let k: String = key.extract()?;
        let v: f64 = value.extract()?;
        map.insert(k, v);
    }
    Ok(map)
}
