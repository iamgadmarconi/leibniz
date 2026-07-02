use native_core::{
    dynamics,
    dynamics::propagation::{
        BatchItemResult as CoreBatchItemResult, BatchPropagationService,
        MAX_ACCEL_DIAGNOSTIC_POINTS, MAX_INTEGRATOR_STEPS, PropagationService,
    },
    math::numerics::interpolation::resample_matrix,
};
use numpy::{PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    prelude::*,
    types::{PyList, PyModule},
};

use crate::{
    support::{
        py_arrays::{
            flat_to_pyarray2, parse_matrix_2d_flat, parse_matrix_2d_flat_min_cols,
            validate_finite_array,
        },
        py_errors::to_py_err,
    },
    types::{
        dynamics::propagation_request::PyPropagationRequest,
        runtime::{
            context::PyContext,
            result::{
                BatchItemResult, BatchPropagationResponse, LeibnizErrorInfo, ModelInfo,
                PropagationResponse, TrajectoryQuantities,
            },
        },
    },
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

#[pyfunction]
#[pyo3(signature = (request, ctx))]
fn propagate_typed<'py>(
    py: Python<'py>,
    request: PyPropagationRequest,
    ctx: &PyContext,
) -> PyResult<PropagationResponse> {
    let rust_request = request.to_core()?;
    let response = py
        .detach(move || PropagationService::propagate(rust_request, ctx.inner))
        .map_err(to_py_err)?;
    PropagationResponse::from_response(response)
}

#[pyfunction]
#[pyo3(signature = (requests, ctx, max_threads = None))]
fn propagate_batch_typed<'py>(
    py: Python<'py>,
    requests: &Bound<'py, PyList>,
    ctx: &PyContext,
    max_threads: Option<usize>,
) -> PyResult<BatchPropagationResponse> {
    let mut rust_requests = Vec::with_capacity(requests.len());

    for item in requests.iter() {
        let request = item.extract::<PyRef<'_, PyPropagationRequest>>()?;
        rust_requests.push(request.to_core()?);
    }

    let batch_response = py
        .detach(move || {
            BatchPropagationService::run_with_parallelism(rust_requests, ctx.inner, max_threads)
        })
        .map_err(to_py_err)?;

    let wall_time_ms = batch_response.wall_time_ms;
    let success_count = batch_response.success_count();
    let failure_count = batch_response.failure_count();

    let mut results = Vec::with_capacity(batch_response.results.len());
    for item in batch_response.results {
        match item {
            CoreBatchItemResult::Ok(resp) => {
                results.push(BatchItemResult {
                    response: Some(PropagationResponse::from_response(resp)?),
                    error: None,
                });
            }
            CoreBatchItemResult::Err(e) => {
                results.push(BatchItemResult {
                    response: None,
                    error: Some(LeibnizErrorInfo::from_core(e)),
                });
            }
        }
    }

    Ok(BatchPropagationResponse {
        results,
        wall_time_ms: wall_time_ms as f64,
        success_count,
        failure_count,
    })
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_ACCEL_DIAGNOSTIC_POINTS", MAX_ACCEL_DIAGNOSTIC_POINTS)?;
    m.add("MAX_INTEGRATOR_STEPS", MAX_INTEGRATOR_STEPS)?;
    m.add_function(wrap_pyfunction!(resample_trajectory, m)?)?;
    m.add_function(wrap_pyfunction!(trajectory_derived_quantities, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_typed, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_batch_typed, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    Ok(())
}

#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &[
    "resample_trajectory",
    "trajectory_derived_quantities",
    "propagate_typed",
    "propagate_batch_typed",
    "list_models",
];

#[cfg(test)]
const REMOVED_LEGACY_EXPORT_PARTS: &[&[&str]] = &[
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
    use native_core::{
        dynamics::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::spacecraft::{
            FrameSpec as CoreFrameSpec, SpacecraftState as CoreSpacecraftState, TimeTag,
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
        },
    };
    use numpy::{PyArray1, PyArray2, PyArrayMethods};
    use pyo3::{
        prelude::*,
        types::{PyList, PyModule},
    };

    use super::{
        EXPECTED_EXPORTS, REMOVED_LEGACY_EXPORT_PARTS, propagate_batch_typed, register,
        resample_trajectory,
    };
    use crate::types::{
        dynamics::{
            propagation_options::PyPropagationOptions, propagation_request::PyPropagationRequest,
        },
        mission::{
            maneuver_plan::PyManeuverPlan,
            scenario_spec::{PyDynamicsSpec, PyScenarioSpec},
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        runtime::context::PyContext,
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn test_context() -> PyContext {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        PyContext {
            inner: Context::new(spice, bodies),
        }
    }

    fn test_spacecraft(name: &str) -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts(name.into(), 500.0, 10.0, 2.2, 1.2, None, None)
            .expect("spacecraft should build")
    }

    fn test_options(t_eval: Vec<f64>) -> PyPropagationOptions {
        PyPropagationOptions::new(t_eval, None, None, None, 0, 0.0, 0, true, 1.0e-12, 1.0e-12)
            .expect("options should build")
    }

    fn two_body_request() -> PyPropagationRequest {
        PyPropagationRequest::new(
            PyScenarioSpec::from_parts(
                PyDynamicsSpec::two_body(),
                Some(vec!["earth".into()]),
                Some(0.0),
                Some("earth".into()),
                "J2000".into(),
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("two-body"),
            PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
                "translational6",
                "physical_cartesian",
                "ephemeris_time",
            )
            .expect("state should build"),
            test_options(vec![0.0, 120.0, 240.0]),
            None,
        )
        .expect("request should build")
    }

    fn cr3bp_request() -> PyPropagationRequest {
        PyPropagationRequest::new(
            PyScenarioSpec::from_parts(
                PyDynamicsSpec::cr3bp(crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named(
                    "earth_moon".into(),
                ))
                .expect("earth_moon should resolve"),
                Some(vec!["earth".into(), "moon".into()]),
                None,
                None,
                "EM_ROT".into(),
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("cr3bp"),
            PySpacecraftState::from_core(
                CoreSpacecraftState::translational(
                    TimeTag::Nondimensional(0.0),
                    CoreFrameSpec::rotating_nondimensional("EM_ROT"),
                    [0.8, 0.0, 0.05],
                    [0.0, 0.2, 0.0],
                )
                .expect("core CR3BP state should build"),
            ),
            test_options(vec![0.0, 0.25, 0.5]),
            None,
        )
        .expect("request should build")
    }

    fn nbody_request(body_names: Vec<String>, central_body: &str) -> PyPropagationRequest {
        PyPropagationRequest::new(
            PyScenarioSpec::from_parts(
                PyDynamicsSpec::n_body(),
                Some(body_names),
                Some(0.0),
                Some(central_body.into()),
                "J2000".into(),
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("nbody"),
            PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
                "translational6",
                "physical_cartesian",
                "ephemeris_time",
            )
            .expect("state should build"),
            test_options(vec![0.0, 60.0, 120.0]),
            None,
        )
        .expect("request should build")
    }

    fn maneuver_request() -> PyPropagationRequest {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            180.0,
            [0.0, 0.05, 0.0],
        ))])
        .expect("plan should build")
        .into_inner();

        PyPropagationRequest::new(
            PyScenarioSpec::from_parts(
                PyDynamicsSpec::two_body(),
                Some(vec!["earth".into()]),
                Some(0.0),
                Some("earth".into()),
                "J2000".into(),
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("maneuver"),
            PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
                "translational6",
                "physical_cartesian",
                "ephemeris_time",
            )
            .expect("state should build"),
            test_options(vec![0.0, 120.0, 240.0, 360.0]),
            Some(PyManeuverPlan::from_core(&plan)),
        )
        .expect("request should build")
    }

    fn hamiltonian_request() -> PyPropagationRequest {
        let jac_h = vec![
            vec![vec![0.0], vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            vec![vec![0.0], vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            vec![vec![0.0], vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            vec![vec![0.0], vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0]],
            vec![vec![0.0], vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            vec![vec![0.0], vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
        ];
        let clmo = vec![vec![0], vec![0, 1, 64, 4096, 262144, 16777216]];

        PyPropagationRequest::new(
            PyScenarioSpec::from_parts(
                PyDynamicsSpec::hamiltonian(jac_h, clmo),
                None,
                None,
                None,
                "CANONICAL".into(),
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("hamiltonian"),
            PySpacecraftState::from_parts(
                vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "CANONICAL".into(),
                Some(0.0),
                "hamiltonian6",
                "hamiltonian_canonical",
                "relative_seconds",
            )
            .expect("state should build"),
            test_options(vec![0.0, 0.05, 0.1]),
            None,
        )
        .expect("request should build")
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
    fn propagate_batch_typed_export_is_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_batch_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let func = m.getattr("propagate_batch_typed").unwrap();
            assert!(
                func.is_callable(),
                "propagate_batch_typed should be callable"
            );
        });
    }

    #[test]
    fn propagate_typed_export_is_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_single_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let func = m.getattr("propagate_typed").unwrap();
            assert!(func.is_callable(), "propagate_typed should be callable");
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

    #[test]
    fn propagate_batch_typed_runs_two_body_cr3bp_and_nbody_requests() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![
                two_body_request(),
                cr3bp_request(),
                nbody_request(vec!["earth".into(), "moon".into(), "sun".into()], "earth"),
            ];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            assert_eq!(result.success_count, 3);
            assert_eq!(result.failure_count, 0);
            assert!(result.results.iter().all(|item| item.response.is_some()));
            assert!(result.results.iter().all(|item| item.error.is_none()));
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_trajectory_state_layout_getter() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![two_body_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            let trajectory = result.results[0]
                .response
                .as_ref()
                .expect("propagation should succeed")
                .trajectory
                .clone();

            let trajectory =
                Py::new(py, trajectory).expect("trajectory should allocate as a Python object");
            let state_layout: String = trajectory
                .bind(py)
                .getattr("state_layout")
                .expect("propagated trajectory should expose state_layout getter")
                .extract()
                .expect("state_layout should be a string");

            assert_eq!(state_layout, "translational6");
        });
    }

    #[test]
    fn propagate_batch_typed_exposes_typed_trajectory_state_at() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![two_body_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            let trajectory = result.results[0]
                .response
                .as_ref()
                .expect("propagation should succeed")
                .trajectory
                .clone();
            let expected = trajectory
                .inner
                .state_at(120.0)
                .expect("core typed state should materialize");
            let trajectory =
                Py::new(py, trajectory).expect("trajectory should allocate as a Python object");
            let state = trajectory
                .bind(py)
                .call_method1("state_at", (120.0,))
                .expect("trajectory should expose typed state_at");

            let position: Vec<f64> = state
                .getattr("position")
                .expect("typed state should expose position")
                .extract()
                .expect("position should extract");
            let velocity: Vec<f64> = state
                .getattr("velocity")
                .expect("typed state should expose velocity")
                .extract()
                .expect("velocity should extract");
            let mass_kg: Option<f64> = state
                .getattr("mass_kg")
                .expect("typed state should expose mass_kg")
                .extract()
                .expect("mass_kg should extract");
            let frame: String = state
                .getattr("frame")
                .expect("typed state should expose frame")
                .extract()
                .expect("frame should extract");
            let epoch: Option<f64> = state
                .getattr("epoch")
                .expect("typed state should expose epoch")
                .extract()
                .expect("epoch should extract");
            let additional_state: Vec<f64> = state
                .getattr("additional_state")
                .expect("typed state should expose additional_state")
                .extract()
                .expect("additional_state should extract");
            let state_layout: String = state
                .getattr("state_layout")
                .expect("typed state should expose state_layout")
                .extract()
                .expect("state_layout should extract");

            let (expected_position, expected_velocity) = expected
                .translational_components()
                .expect("expected state should be translational");
            assert_eq!(position, expected_position);
            assert_eq!(velocity, expected_velocity);
            assert_eq!(mass_kg, expected.mass_kg());
            assert_eq!(frame, expected.frame().name());
            assert_eq!(epoch, Some(120.0));
            assert!(additional_state.is_empty());
            assert_eq!(state_layout, "translational6");
        });
    }

    #[test]
    fn propagate_batch_typed_exposes_typed_trajectory_boundary_queries() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![two_body_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            let trajectory = result.results[0]
                .response
                .as_ref()
                .expect("propagation should succeed")
                .trajectory
                .clone();
            let expected_initial = trajectory
                .inner
                .initial_state()
                .expect("core initial state should materialize");
            let expected_final = trajectory
                .inner
                .final_state()
                .expect("core final state should materialize");
            let trajectory =
                Py::new(py, trajectory).expect("trajectory should allocate as a Python object");

            let initial_state = trajectory
                .bind(py)
                .call_method0("initial_state")
                .expect("trajectory should expose typed initial_state");
            let final_state = trajectory
                .bind(py)
                .call_method0("final_state")
                .expect("trajectory should expose typed final_state");

            let initial_position: Vec<f64> = initial_state
                .getattr("position")
                .expect("initial state should expose position")
                .extract()
                .expect("initial position should extract");
            let initial_velocity: Vec<f64> = initial_state
                .getattr("velocity")
                .expect("initial state should expose velocity")
                .extract()
                .expect("initial velocity should extract");
            let final_position: Vec<f64> = final_state
                .getattr("position")
                .expect("final state should expose position")
                .extract()
                .expect("final position should extract");
            let final_velocity: Vec<f64> = final_state
                .getattr("velocity")
                .expect("final state should expose velocity")
                .extract()
                .expect("final velocity should extract");

            let (expected_initial_position, expected_initial_velocity) = expected_initial
                .translational_components()
                .expect("expected initial state should be translational");
            let (expected_final_position, expected_final_velocity) = expected_final
                .translational_components()
                .expect("expected final state should be translational");
            assert_eq!(initial_position, expected_initial_position);
            assert_eq!(initial_velocity, expected_initial_velocity);
            assert_eq!(final_position, expected_final_position);
            assert_eq!(final_velocity, expected_final_velocity);
        });
    }

    #[test]
    fn propagate_batch_typed_exposes_typed_trajectory_knot_queries() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![two_body_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            let trajectory = result.results[0]
                .response
                .as_ref()
                .expect("propagation should succeed")
                .trajectory
                .clone();
            let expected = trajectory
                .inner
                .typed_state_at_index(1)
                .expect("core typed state should materialize");
            let trajectory =
                Py::new(py, trajectory).expect("trajectory should allocate as a Python object");

            let state = trajectory
                .bind(py)
                .call_method1("typed_state_at_index", (1usize,))
                .expect("trajectory should expose typed_state_at_index");

            let position: Vec<f64> = state
                .getattr("position")
                .expect("typed state should expose position")
                .extract()
                .expect("position should extract");
            let velocity: Vec<f64> = state
                .getattr("velocity")
                .expect("typed state should expose velocity")
                .extract()
                .expect("velocity should extract");

            let (expected_position, expected_velocity) = expected
                .translational_components()
                .expect("expected knot state should be translational");
            assert_eq!(position, expected_position);
            assert_eq!(velocity, expected_velocity);
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_hamiltonian_canonical_metadata_and_state_queries() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![hamiltonian_request(), hamiltonian_request()];
            let list = PyList::new(py, requests).unwrap();

            let result = propagate_batch_typed(py, &list, &ctx, Some(1))
                .expect("typed Hamiltonian batch should run");

            assert_eq!(result.success_count, 2);
            assert_eq!(result.failure_count, 0);

            let trajectory = result.results[0]
                .response
                .as_ref()
                .expect("Hamiltonian batch item should succeed")
                .trajectory
                .clone();
            let trajectory =
                Py::new(py, trajectory).expect("trajectory should allocate as a Python object");
            let state_layout: String = trajectory
                .bind(py)
                .getattr("state_layout")
                .expect("trajectory should expose state_layout getter")
                .extract()
                .expect("state_layout should extract");
            let units: String = trajectory
                .bind(py)
                .getattr("units")
                .expect("trajectory should expose units getter")
                .extract()
                .expect("units should extract");
            let frame_info = trajectory
                .bind(py)
                .getattr("frame_info")
                .expect("trajectory should expose frame_info getter");
            let origin: String = frame_info
                .getattr("origin")
                .expect("frame_info should expose origin getter")
                .extract()
                .expect("origin should extract");
            let axes: String = frame_info
                .getattr("axes")
                .expect("frame_info should expose axes getter")
                .extract()
                .expect("axes should extract");
            let state = trajectory
                .bind(py)
                .call_method1("state_at", (0.05f64,))
                .expect("trajectory should expose typed Hamiltonian state_at");
            let q: Vec<f64> = state
                .getattr("q")
                .expect("state should expose q coordinates")
                .extract()
                .expect("q should extract");
            let p: Vec<f64> = state
                .getattr("p")
                .expect("state should expose p coordinates")
                .extract()
                .expect("p should extract");

            assert_eq!(state_layout, "hamiltonian6");
            assert_eq!(units, "unknown");
            assert_eq!(origin, "CANONICAL");
            assert_eq!(axes, "unknown");
            assert_eq!(q.len(), 3);
            assert_eq!(p.len(), 3);
        });
    }

    #[test]
    fn propagate_batch_typed_result_to_dict_includes_canonical_trajectory_payload() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![two_body_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            let response = result.results[0]
                .response
                .as_ref()
                .expect("propagation should succeed")
                .clone();
            let response = Py::new(py, response)
                .expect("propagation result should allocate as a Python object");
            let payload = response
                .bind(py)
                .call_method0("to_dict")
                .expect("propagation result should serialize");

            let trajectory = payload
                .get_item("trajectory")
                .expect("trajectory key lookup should succeed");
            let has_times = payload
                .contains("times")
                .expect("dict membership should succeed");
            let has_accepted_steps = payload
                .contains("accepted_steps")
                .expect("dict membership should succeed");
            let has_rejected_steps = payload
                .contains("rejected_steps")
                .expect("dict membership should succeed");
            let has_resolved_maneuver_epochs = payload
                .contains("resolved_maneuver_epochs")
                .expect("dict membership should succeed");

            assert!(
                trajectory.get_item("times").is_ok(),
                "trajectory payload should expose times"
            );
            assert!(
                !has_times,
                "top-level flattened times should not be primary"
            );
            assert!(
                !has_accepted_steps,
                "top-level accepted_steps should move under trajectory metadata"
            );
            assert!(
                !has_rejected_steps,
                "top-level rejected_steps should move under trajectory metadata"
            );
            assert!(
                !has_resolved_maneuver_epochs,
                "compatibility-era resolved_maneuver_epochs should not survive the canonical envelope"
            );
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_core_cr3bp_origin_names() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![cr3bp_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");
            let trajectory = &result.results[0]
                .response
                .as_ref()
                .expect("cr3bp propagation should succeed")
                .trajectory
                .inner;

            assert_eq!(
                trajectory.frame().origin,
                native_core::environment::frames::FrameOrigin::SystemBarycenter {
                    primary: "earth".into(),
                    secondary: "moon".into(),
                }
            );
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_core_maneuver_output_grid() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![maneuver_request()];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");
            let response = result.results[0]
                .response
                .as_ref()
                .expect("maneuver propagation should succeed");
            let trajectory = &response.trajectory.inner;

            assert_eq!(trajectory.n_points(), 4);
            assert_eq!(trajectory.times(), [0.0, 120.0, 240.0, 360.0]);
            let report = response
                .maneuver_report
                .as_ref()
                .expect("maneuver propagation should expose the canonical maneuver report");
            assert_eq!(report.outcomes.len(), 1);
            assert_eq!(report.unresolved_command_count, 0);
            assert_eq!(report.outcomes[0].executed_epoch_et, Some(180.0));
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_per_item_failures() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![
                two_body_request(),
                nbody_request(
                    vec![
                        "earth".into(),
                        "moon".into(),
                        "definitely_not_a_body".into(),
                    ],
                    "earth",
                ),
            ];
            let list = PyList::new(py, requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("batch call should succeed");

            assert_eq!(result.success_count, 1);
            assert_eq!(result.failure_count, 1);
            assert!(result.results[0].response.is_some());
            assert!(result.results[1].response.is_none());
            let error = result.results[1]
                .error
                .as_ref()
                .expect("failed batch item should expose a structured error");
            assert_eq!(error.kind, "validation");
            assert!(
                error.message.contains("definitely_not_a_body"),
                "unexpected error payload: {}",
                error.message
            );
        });
    }
}
