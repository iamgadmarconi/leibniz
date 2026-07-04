//! Python-native surface for the closed-loop AOCS simulation (M7).
//! Requests are marshaled as JSON strings through the single frozen
//! transport schema (`leibniz_config::dto::adcs`), never a parallel
//! typed-wrapper tree; results and the controller-callback inputs are
//! typed pyclasses (`crate::types::adcs`).

mod assess;
mod simulate;

use pyo3::{prelude::*, types::PyModule};

use crate::types::adcs::{
    controller::PyControlInputs,
    result::{PyAdcsBatchItem, PyAdcsResult},
};

/// Register the ADCS compute entry points and result/callback DTOs on the
/// extension module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(simulate::simulate_adcs, m)?)?;
    m.add_function(wrap_pyfunction!(simulate::simulate_adcs_batch, m)?)?;
    m.add_function(wrap_pyfunction!(assess::assess_payload, m)?)?;
    m.add_class::<PyAdcsResult>()?;
    m.add_class::<PyAdcsBatchItem>()?;
    m.add_class::<PyControlInputs>()?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &[
    "simulate_adcs",
    "simulate_adcs_batch",
    "PyAdcsResult",
    "PyAdcsBatchItem",
    "PyControlInputs",
    "assess_payload",
];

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
        });
    }

    #[test]
    fn exported_functions_are_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_adcs_callable").unwrap();
            register(&m).unwrap();
            for name in ["simulate_adcs", "simulate_adcs_batch"] {
                let func = m.getattr(name).unwrap();
                assert!(func.is_callable(), "{name} should be callable");
            }
        });
    }

    /// Source-scan guard for the frozen GIL invariant: the controller-free
    /// simulate path and the batch path run inside `py.detach` (GIL
    /// released), while the Python-controller path must NOT detach — the
    /// callback re-enters Python every control tick.
    #[test]
    fn source_detaches_pure_rust_paths_and_holds_gil_for_callbacks() {
        let source = include_str!("simulate.rs");
        assert!(
            source.contains("detach(move || AocsSimulationService::simulate(request)"),
            "controller-free simulate_adcs must release the GIL via py.detach",
        );
        assert!(
            source.contains("detach(move || BatchAocsSimulationService::run_with_parallelism"),
            "simulate_adcs_batch must release the GIL via py.detach",
        );
        assert!(
            source.contains("AocsSimulationService::simulate_with_controller(request, adapter)"),
            "the Python-controller path must go through the observed core \
             seam simulate_with_controller (the adcs.simulate span must \
             cover callback-driven runs too)",
        );
        assert!(
            !source.contains("detach(move || AocsSimulationService::simulate_with_controller")
                && !source.contains("detach(move || AocsSimulationService::run"),
            "the Python-controller path must NOT detach: the callback \
             re-enters Python every control tick and needs the GIL held",
        );
    }
}
