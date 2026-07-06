use native_core::{
    dynamics,
    dynamics::propagation::{MAX_ACCEL_DIAGNOSTIC_POINTS, MAX_INTEGRATOR_STEPS},
    math::numerics::interpolation::resample_matrix,
};
use numpy::{PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{prelude::*, types::PyModule};

use crate::{
    support::py_arrays::{
        flat_to_pyarray2, parse_matrix_2d_flat, parse_matrix_2d_flat_min_cols,
        validate_finite_array,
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
fn resample_trajectory<'py>(
    py: Python<'py>,
    source_times: PyReadonlyArray1<'py, f64>,
    source_states: PyReadonlyArray2<'py, f64>,
    target_times: PyReadonlyArray1<'py, f64>,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    use pyo3::exceptions::PyValueError;

    let src_t = validate_finite_array("source_times", source_times)?;
    let tgt_t = validate_finite_array("target_times", target_times)?;
    let (src_flat, n_src, dim) = parse_matrix_2d_flat("source_states", &source_states)?;
    if src_t.len() != n_src {
        return Err(PyValueError::new_err(
            "source_times length must match source_states rows",
        ));
    }
    let flat = resample_matrix(&src_t, &src_flat, dim, &tgt_t);
    flat_to_pyarray2(py, flat, tgt_t.len(), dim)
}

#[pyfunction]
#[pyo3(signature = (states, mu = None))]
fn trajectory_derived_quantities<'py>(
    states: PyReadonlyArray2<'py, f64>,
    mu: Option<f64>,
) -> PyResult<TrajectoryQuantities> {
    let (flat, n, _) = parse_matrix_2d_flat_min_cols("states", &states, 6)?;

    let result = native_core::dynamics::trajectory::compute_trajectory_quantities(&flat, n, mu);
    Ok(TrajectoryQuantities::from_core(result, n))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_ACCEL_DIAGNOSTIC_POINTS", MAX_ACCEL_DIAGNOSTIC_POINTS)?;
    m.add("MAX_INTEGRATOR_STEPS", MAX_INTEGRATOR_STEPS)?;
    m.add_function(wrap_pyfunction!(resample_trajectory, m)?)?;
    m.add_function(wrap_pyfunction!(trajectory_derived_quantities, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &[
    "resample_trajectory",
    "trajectory_derived_quantities",
    "list_models",
];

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
    use native_core::mission::spacecraft::{
        FrameSpec as CoreFrameSpec, SpacecraftState as CoreSpacecraftState, TimeTag,
    };
    use numpy::{PyArray1, PyArray2, PyArrayMethods};
    use pyo3::{prelude::*, types::PyModule};

    use super::{EXPECTED_EXPORTS, REMOVED_LEGACY_EXPORT_PARTS, register, resample_trajectory};
    use crate::types::{
        dynamics::{
            propagation_options::PyPropagationOptions, propagation_request::PyPropagationRequest,
        },
        mission::{
            scenario_spec::{PyDynamicsSpec, PyScenarioSpec},
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
    };

    fn test_spacecraft(name: &str) -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts(name.into(), 500.0, 10.0, 2.2, 1.2, None, None, None)
            .expect("spacecraft should build")
    }

    fn test_options(t_eval: Vec<f64>) -> PyPropagationOptions {
        PyPropagationOptions::new(t_eval, None, None, None, 0, 0.0, 0, true, 1.0e-12, 1.0e-12)
            .expect("options should build")
    }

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
    fn resample_trajectory_rejects_non_finite_source_state_matrices() {
        Python::initialize();
        Python::attach(|py| {
            let source_times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let source_states = PyArray2::from_vec2(py, &[vec![1.0, 2.0], vec![3.0, f64::NAN]])
                .expect("source states should allocate");
            let target_times = PyArray1::from_vec(py, vec![0.5]);

            let err = resample_trajectory(
                py,
                source_times.readonly(),
                source_states.readonly(),
                target_times.readonly(),
            )
            .expect_err("resample_trajectory should reject non-finite source states");

            assert!(err.to_string().contains("finite"));
        });
    }

    #[test]
    fn propagation_request_rejects_relative_seconds_when_scenario_epoch_is_present() {
        Python::initialize();
        Python::attach(|_| {
            let request = PyPropagationRequest::new(
                PyScenarioSpec::from_parts(
                    PyDynamicsSpec::two_body(),
                    Some(vec!["earth".into()]),
                    Some(123.0),
                    Some("earth".into()),
                    "J2000".into(),
                    None,
                )
                .expect("scenario should build"),
                test_spacecraft("two-body-relative-seconds"),
                PySpacecraftState::from_core(
                    CoreSpacecraftState::translational(
                        TimeTag::RelativeSeconds(123.0),
                        CoreFrameSpec::physical("J2000"),
                        [6678.0, 0.0, 0.0],
                        [0.0, 7.72585, 0.0],
                    )
                    .expect("state should build"),
                ),
                test_options(vec![0.0, 120.0, 240.0]),
                None,
            )
            .expect("request should build");

            let err = match request.to_core() {
                Ok(_) => panic!(
                    "relative-seconds request state should not compare directly to scenario epoch_et"
                ),
                Err(err) => err,
            };

            assert!(
                err.to_string().contains("RelativeSeconds"),
                "unexpected error: {err}"
            );
        });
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
