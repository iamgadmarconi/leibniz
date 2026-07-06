//! Python-native surface for RPO result DTOs.
//! Requests are marshaled as JSON strings through the single frozen
//! transport schema (`leibniz_config::dto::rpo`), never a parallel
//! typed-wrapper tree; unified simulation owns RPO execution.

use pyo3::{prelude::*, types::PyModule};

use crate::types::rpo::result::PyRpoResult;

/// Register the RPO result DTOs on the extension module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyRpoResult>()?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &["PyRpoResult"];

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
            assert!(
                m.getattr("simulate_rpo").is_err(),
                "direct RPO runner export must stay retired"
            );
        });
    }
}
