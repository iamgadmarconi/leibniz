mod bindings;
pub(crate) mod types;

use native_core::observability::{ObservabilityRuntimeOptions, init_runtime};
use pyo3::{prelude::*, types::PyModule};

#[pymodule]
fn _native(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    let _ = init_runtime(ObservabilityRuntimeOptions::default());
    types::register(m)?;
    bindings::constellation::register(m)?;
    bindings::integrators::register(m)?;
    bindings::propagation::register(m)?;
    bindings::frames::register(m)?;
    bindings::groundtrack::register(m)?;
    bindings::coverage::register(m)?;
    bindings::cr3bp::register(m)?;
    bindings::transfers::register(m)?;
    bindings::vectors::register(m)?;
    bindings::spice::register(m)?;
    bindings::bodies::register(m)?;
    bindings::objectives::register(m)?;
    bindings::accel_reframe::register(m)?;
    bindings::access::register(m)?;
    Ok(())
}
