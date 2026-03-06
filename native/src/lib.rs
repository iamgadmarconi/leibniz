mod atmosphere;
mod bindings;
mod dynamics;
pub mod errors;
pub mod events;
mod frames;
mod integrators;
mod jit;
pub mod linalg;
mod polynomial;

use pyo3::prelude::*;
use pyo3::types::PyModule;

#[pymodule]
fn _native_integrators(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    bindings::integrators::register(m)?;
    bindings::models::register(m)?;
    bindings::frames::register(m)?;
    Ok(())
}
