//! Python-native surface for ADCS result DTOs and payload assessment.
//! Requests are marshaled as JSON strings through the single frozen
//! transport schema (`leibniz_config::dto::adcs`), never a parallel
//! typed-wrapper tree; unified simulation owns ADCS execution.

mod assess;

use pyo3::{prelude::*, types::PyModule};

use crate::types::adcs::result::PyAdcsResult;

/// Register the ADCS payload assessment entry point and result DTOs on the
/// extension module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(assess::assess_payload, m)?)?;
    m.add_class::<PyAdcsResult>()?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &["PyAdcsResult", "assess_payload"];

#[cfg(test)]
mod tests {
    use pyo3::{prelude::*, types::PyModule};

    use super::{EXPECTED_EXPORTS, register};

    #[test]
    fn register_exports_expected_surface() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_adcs").unwrap();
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
            let m = PyModule::new(py, "_test_adcs_neg").unwrap();
            register(&m).unwrap();
            assert!(
                m.getattr("nonexistent_function_xyz").is_err(),
                "module should not have random attribute"
            );
            assert!(
                m.getattr("simulate_adcs").is_err(),
                "direct ADCS runner export must stay retired"
            );
            assert!(
                m.getattr("simulate_adcs_batch").is_err(),
                "direct ADCS batch runner export must stay retired"
            );
            assert!(
                m.getattr("PyControlInputs").is_err(),
                "Python callback controller DTO must stay retired"
            );
        });
    }

    #[test]
    fn exported_functions_are_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_adcs_callable").unwrap();
            register(&m).unwrap();
            let func = m.getattr("assess_payload").unwrap();
            assert!(func.is_callable(), "assess_payload should be callable");
        });
    }
}
