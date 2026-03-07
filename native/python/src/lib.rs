mod bindings;

use pyo3::prelude::*;
use pyo3::types::PyModule;

#[pymodule]
fn _native(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    bindings::integrators::register(m)?;
    bindings::propagation::register(m)?;
    bindings::frames::register(m)?;
    Ok(())
}
