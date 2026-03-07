mod atmosphere;
mod bindings;
pub mod coordinates;
mod dynamics;
pub mod errors;
pub mod events;
mod frames;
pub mod hamiltonian;
mod integrators;
mod jit;
pub mod linalg;
mod observability;
mod polynomial;
mod propagation;
pub mod rootfinding;
mod spice;

use pyo3::prelude::*;
use pyo3::types::PyModule;

#[pymodule]
fn _native(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    bindings::integrators::register(m)?;
    bindings::propagation::register(m)?;
    bindings::frames::register(m)?;
    Ok(())
}
