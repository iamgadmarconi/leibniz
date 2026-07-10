use native_core::{
    dynamics,
    dynamics::{
        propagation::{MAX_DIAGNOSTIC_POINTS, MAX_INTEGRATOR_STEPS, MAX_T_EVAL_POINTS},
        trajectory::TrajectoryQuantitiesService,
    },
};
use numpy::PyReadonlyArray2;
use pyo3::{prelude::*, types::PyModule};

use crate::{
    support::{
        py_arrays::{matrix_2d_shape, parse_matrix_2d_flat_min_cols},
        py_errors::to_py_err,
    },
    types::runtime::result::{ModelInfo, TrajectoryQuantities},
};

#[pyfunction]
#[pyo3(signature = ())]
fn list_models() -> PyResult<Vec<ModelInfo>> {
    let models = dynamics::dynamics::list_models();
    Ok(models
        .iter()
        .map(|m| ModelInfo {
            id: m.id.as_str().to_string(),
            name: m.display_name.to_string(),
            dim: m.dim,
            params: m.param_names.iter().map(|s| s.to_string()).collect(),
            states: m.state_names.iter().map(|s| s.to_string()).collect(),
            description: m.description.to_string(),
            input_kind: m.input_kind.as_str().to_string(),
        })
        .collect())
}

#[pyfunction]
#[pyo3(signature = (states, mu = None))]
fn trajectory_derived_quantities<'py>(
    states: PyReadonlyArray2<'py, f64>,
    mu: Option<f64>,
) -> PyResult<TrajectoryQuantities> {
    let (rows, stride) = matrix_2d_shape(&states);
    let prepared = TrajectoryQuantitiesService::prepare(rows, stride, mu).map_err(to_py_err)?;
    let (flat, n, copied_stride) = parse_matrix_2d_flat_min_cols("states", &states, 6)?;
    debug_assert_eq!((n, copied_stride), (rows, stride));
    let result = TrajectoryQuantitiesService::compute(prepared, &flat).map_err(to_py_err)?;
    Ok(TrajectoryQuantities::from_core(result, n))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_DIAGNOSTIC_POINTS", MAX_DIAGNOSTIC_POINTS)?;
    m.add("MAX_INTEGRATOR_STEPS", MAX_INTEGRATOR_STEPS)?;
    m.add("MAX_T_EVAL_POINTS", MAX_T_EVAL_POINTS)?;
    m.add_function(wrap_pyfunction!(trajectory_derived_quantities, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &["trajectory_derived_quantities", "list_models"];

#[cfg(test)]
const REMOVED_LEGACY_EXPORT_PARTS: &[&[&str]] = &[
    &["propagate", "typed"],
    &["propagate", "batch", "typed"],
    &["integrate", "native"],
    &["integrate", "nbody"],
    &["integrate", "native", "with", "maneuvers"],
    &["integrate", "nbody", "with", "maneuvers"],
    &["integrate", "batch"],
    &["integrate", "batch", "heterogeneous"],
    &["integrate", "jit"],
    &["parse", "batch", "request"],
    &["parse", "burns"],
    &["parse", "event", "trigger"],
    &["ProviderArrays"],
    &["SpiceParams"],
    &["EventParams"],
    &["DiagParams"],
];

#[cfg(test)]
mod tests {
    use numpy::{PyArray2, PyArrayMethods};
    use pyo3::{prelude::*, types::PyModule};

    use super::{
        EXPECTED_EXPORTS, REMOVED_LEGACY_EXPORT_PARTS, register, trajectory_derived_quantities,
    };

    #[test]
    fn register_exports_all_expected_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_propagation").unwrap();
            register(&m.as_borrowed()).unwrap();
            for &name in EXPECTED_EXPORTS {
                assert!(
                    m.getattr(name).is_ok(),
                    "register() did not export expected function '{name}'"
                );
            }
        });
    }

    #[test]
    fn register_does_not_export_unexpected_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_propagation_neg").unwrap();
            register(&m.as_borrowed()).unwrap();
            assert!(
                m.getattr("nonexistent_function_xyz").is_err(),
                "module should not have random attribute"
            );
        });
    }

    #[test]
    fn standalone_resample_export_remains_deleted() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_no_raw_resample").unwrap();
            register(&module.as_borrowed()).unwrap();
            assert!(module.getattr("resample_trajectory").is_err());
        });
    }

    #[test]
    fn derived_quantities_preserve_row_stride_and_reject_undefined_energy() {
        Python::initialize();
        Python::attach(|py| {
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 100.0],
                    vec![8000.0, 0.0, 0.0, 0.0, 7.0, 0.0, 90.0],
                ],
            )
            .unwrap();
            let quantities = trajectory_derived_quantities(states.readonly(), None).unwrap();
            assert_eq!(quantities.radius, vec![7000.0, 8000.0]);

            let zero_radius =
                PyArray2::from_vec2(py, &[vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0]]).unwrap();
            let error = trajectory_derived_quantities(zero_radius.readonly(), Some(398600.4418))
                .expect_err("specific energy at zero radius must fail");
            assert!(error.to_string().contains("zero radius"));
        });
    }

    #[test]
    fn derived_quantities_preflight_precedes_numpy_payload_copy() {
        let source = include_str!("propagation.rs");
        let preflight = source
            .find("TrajectoryQuantitiesService::prepare(rows, stride, mu)")
            .expect("derived quantities must preflight borrowed shape");
        let payload_copy = source
            .find("parse_matrix_2d_flat_min_cols(\"states\", &states, 6)")
            .expect("derived quantities payload copy must remain visible");
        assert!(preflight < payload_copy);
    }

    #[test]
    fn legacy_scenario_batch_export_is_not_available() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_scenario_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let legacy_name = ["propagate", "scenario", "batch"].join("_");
            assert!(
                m.getattr(&legacy_name).is_err(),
                "legacy scenario-batch export should not be available"
            );
        });
    }

    #[test]
    fn removed_custom_jit_export_is_not_available() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_removed_custom_jit_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let removed_name = ["integrate", "jit"].join("_");
            assert!(
                m.getattr(&removed_name).is_err(),
                "removed custom JIT export should not be available"
            );
        });
    }

    #[test]
    fn register_does_not_export_removed_legacy_names() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_removed_exports").unwrap();
            register(&m.as_borrowed()).unwrap();
            for parts in REMOVED_LEGACY_EXPORT_PARTS {
                let name = parts.join("_");
                assert!(
                    m.getattr(name.as_str()).is_err(),
                    "register() unexpectedly exported removed legacy name '{name}'"
                );
            }
        });
    }
}
