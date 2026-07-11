mod modules;
pub(crate) mod support;
pub(crate) mod types;

use native_core::runtime::observability::{ObservabilityRuntimeOptions, init_runtime};
use pyo3::{
    prelude::*,
    types::{PyModule, PyTuple},
};

/// Versioned contract between the Python facade and this native extension.
///
/// This is intentionally independent from the package version: it changes
/// only when a Python/native transport contract changes incompatibly.
const LEIBNIZ_NATIVE_ABI_VERSION: u32 = 2;
const LEIBNIZ_NATIVE_CAPABILITIES: &[&str] = &[
    "simulation_run_v3",
    "spacecraft_transport_v1",
    "rigid_body_torque_diagnostics_v1",
    "simulation_budget_v1",
];

#[pymodule]
fn _native(py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    let _ = init_runtime(ObservabilityRuntimeOptions::default());
    m.add("LEIBNIZ_NATIVE_ABI_VERSION", LEIBNIZ_NATIVE_ABI_VERSION)?;
    m.add(
        "LEIBNIZ_NATIVE_CAPABILITIES",
        PyTuple::new(py, LEIBNIZ_NATIVE_CAPABILITIES.iter().copied())?,
    )?;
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
