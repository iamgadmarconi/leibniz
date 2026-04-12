use numpy::PyArray2;
use pyo3::{exceptions::PyKeyError, prelude::*, types::PyDict};

// ---------------------------------------------------------------------------
// SpiceBodyStates
// ---------------------------------------------------------------------------

/// Dict-like container mapping body names to (n_times, 6) state arrays.
///
/// Supports `result[name]`, `name in result`, `len(result)`, `result.keys()`,
/// and `dict(result)` (Python's dict constructor uses `keys()` + `__getitem__`).
#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct SpiceBodyStates {
    pub(crate) names: Vec<String>,
    /// Parallel to `names`: each entry is the rows for that body (n_times x 6).
    pub(crate) rows: Vec<Vec<Vec<f64>>>,
}

#[pymethods]
impl SpiceBodyStates {
    fn __getitem__<'py>(&self, py: Python<'py>, key: &str) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let idx = self
            .names
            .iter()
            .position(|n| n == key)
            .ok_or_else(|| PyKeyError::new_err(key.to_owned()))?;
        PyArray2::from_vec2(py, &self.rows[idx])
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    fn __len__(&self) -> usize {
        self.names.len()
    }

    fn __contains__(&self, key: &str) -> bool {
        self.names.iter().any(|n| n == key)
    }

    fn keys(&self) -> Vec<String> {
        self.names.clone()
    }

    fn __repr__(&self) -> String {
        format!("SpiceBodyStates(bodies=[{}])", self.names.join(", "))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        for (name, body_rows) in self.names.iter().zip(self.rows.iter()) {
            let arr = PyArray2::from_vec2(py, body_rows)
                .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
            dict.set_item(name, arr)?;
        }
        Ok(dict)
    }
}

// ---------------------------------------------------------------------------
// SpiceSpinAngles
// ---------------------------------------------------------------------------

/// Dict-like container mapping body names to spin angle values (radians).
///
/// Supports `result[name]`, `name in result`, `len(result)`, `result.keys()`,
/// and `dict(result)`.
#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct SpiceSpinAngles {
    pub(crate) names: Vec<String>,
    /// Parallel to `names`: spin angle in radians for each body.
    pub(crate) angles: Vec<f64>,
}

#[pymethods]
impl SpiceSpinAngles {
    fn __getitem__(&self, key: &str) -> PyResult<f64> {
        let idx = self
            .names
            .iter()
            .position(|n| n == key)
            .ok_or_else(|| PyKeyError::new_err(key.to_owned()))?;
        Ok(self.angles[idx])
    }

    fn __len__(&self) -> usize {
        self.names.len()
    }

    fn __contains__(&self, key: &str) -> bool {
        self.names.iter().any(|n| n == key)
    }

    fn keys(&self) -> Vec<String> {
        self.names.clone()
    }

    fn __repr__(&self) -> String {
        let entries: Vec<String> = self
            .names
            .iter()
            .zip(self.angles.iter())
            .map(|(n, a)| format!("{n}: {a:.6}"))
            .collect();
        format!("SpiceSpinAngles({{{}}})", entries.join(", "))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        for (name, angle) in self.names.iter().zip(self.angles.iter()) {
            dict.set_item(name, angle)?;
        }
        Ok(dict)
    }
}
