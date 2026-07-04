//! Python-native surface for the closed-loop RPO simulation (M9, owned by
//! the rpo-python-facade package; shapes frozen by the M9 scaffold).
//! Requests are marshaled as JSON strings through the single frozen
//! transport schema (`leibniz_config::dto::rpo`), never a parallel
//! typed-wrapper tree; results are typed pyclasses (`crate::types::rpo`).

mod simulate;

use pyo3::{prelude::*, types::PyModule};

use crate::types::rpo::result::PyRpoResult;

/// Register the RPO compute entry points and result DTOs on the extension
/// module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(simulate::simulate_rpo, m)?)?;
    m.add_class::<PyRpoResult>()?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &["simulate_rpo", "PyRpoResult"];

#[cfg(test)]
mod tests {
    use pyo3::{prelude::*, types::PyModule};

    use super::{EXPECTED_EXPORTS, register};

    #[test]
    fn register_exports_expected_surface() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_rpo").unwrap();
            register(&m).unwrap();
            for &name in EXPECTED_EXPORTS {
                assert!(
                    m.getattr(name).is_ok(),
                    "register() did not export expected symbol '{name}'"
                );
            }
        });
    }

    #[test]
    fn register_does_not_export_unexpected_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_rpo_neg").unwrap();
            register(&m).unwrap();
            assert!(
                m.getattr("nonexistent_function_xyz").is_err(),
                "module should not have random attribute"
            );
        });
    }
}
