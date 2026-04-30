use std::path::Path;

use pyo3::prelude::*;

use crate::support::py_errors::to_py_err;

#[pyfunction]
fn init_spice_backend(dll_path: &str) -> PyResult<()> {
    let path = Path::new(dll_path);
    native_core::environment::spice::init_native_spice(path).map_err(to_py_err)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(pyo3::wrap_pyfunction!(init_spice_backend, m)?)?;
    Ok(())
}
