mod modules;
pub(crate) mod support;
pub(crate) mod types;

use native_core::analysis::observability::{ObservabilityRuntimeOptions, init_runtime};
use pyo3::{prelude::*, types::PyModule};

#[pymodule]
fn _native(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    let _ = init_runtime(ObservabilityRuntimeOptions::default());
    types::register(m)?;
    modules::mission::constellation::register(m)?;
    modules::dynamics::integrators::register(m)?;
    modules::dynamics::propagation::register(m)?;
    modules::environment::frames::register(m)?;
    modules::analysis::groundtrack::register(m)?;
    modules::analysis::coverage::register(m)?;
    modules::dynamics::cr3bp::register(m)?;
    modules::dynamics::transfers::register(m)?;
    modules::environment::vectors::register(m)?;
    modules::environment::spice::register(m)?;
    modules::environment::bodies::register(m)?;
    modules::mission::objectives::register(m)?;
    modules::environment::accel_reframe::register(m)?;
    modules::analysis::access::register(m)?;
    modules::adcs::register(m)?;
    modules::comms::compute::register(m)?;
    modules::power::compute::register(m)?;
    modules::rpo::register(m)?;
    modules::simulation::register(m)?;
    Ok(())
}
