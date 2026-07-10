//! Unified simulation pyfunction backed by `native_core::simulation`.

use native_core::{
    dynamics::propagation::OutputSampling,
    runtime::parallelism::ParallelismLimit,
    simulation::{
        MAX_SIMULATION_ALLOCATION_UNITS, MAX_SIMULATION_COMPONENTS, MAX_SIMULATION_LANES,
        MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS, MAX_SIMULATION_TRANSPORT_COPY_BYTES,
        MAX_SIMULATION_WORK, Simulation, SimulationSpec, SimulationWorkBudget,
    },
};
use pyo3::{prelude::*, types::PyModule, wrap_pyfunction};

use crate::{
    support::py_errors::to_py_err,
    types::{
        dynamics::propagation_options::PyPropagationOptions,
        mission::scenario_spec::PyScenarioSpec,
        runtime::context::PyContext,
        simulation::{SimulationRun, SimulationSpacecraft},
    },
};

/// Validate a simulation's multiplicative work shape without constructing any
/// native spacecraft, component, clock, or output buffer.
#[pyfunction]
pub(crate) fn validate_simulation_work(
    lane_count: usize,
    component_count: usize,
    execution_tick_count: usize,
    output_sample_count: usize,
    state_scalars_per_sample: usize,
) -> PyResult<()> {
    SimulationWorkBudget
        .validate(
            lane_count,
            component_count,
            execution_tick_count,
            output_sample_count,
            state_scalars_per_sample,
            0,
            0,
        )
        .map_err(to_py_err)
}

#[pyfunction]
#[pyo3(signature = (scenario, spacecraft, options, ctx, max_threads = None))]
pub(crate) fn run_simulation(
    py: Python<'_>,
    scenario: PyScenarioSpec,
    spacecraft: Vec<SimulationSpacecraft>,
    options: PyPropagationOptions,
    ctx: &PyContext,
    max_threads: Option<usize>,
) -> PyResult<SimulationRun> {
    let lane_count = spacecraft.len();
    let max_threads = ParallelismLimit::new(max_threads)
        .map_err(to_py_err)?
        .effective_for_work_items(lane_count);

    let scenario = scenario.to_core()?;
    let spacecraft = spacecraft
        .into_iter()
        .map(SimulationSpacecraft::into_core)
        .collect::<PyResult<Vec<_>>>()?;
    let options = options.to_core()?;
    if options.output_sampling != OutputSampling::RequestedGrid {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "unified simulation supports only requested_grid output sampling",
        ));
    }
    let spec = SimulationSpec::new(scenario, spacecraft, options).map_err(to_py_err)?;
    let ctx = ctx.get();

    let run = py
        .detach(move || Simulation::run(spec, ctx, max_threads))
        .map_err(to_py_err)?;
    SimulationRun::from_core(run)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("MAX_SIMULATION_LANES", MAX_SIMULATION_LANES)?;
    m.add("MAX_SIMULATION_COMPONENTS", MAX_SIMULATION_COMPONENTS)?;
    m.add("MAX_SIMULATION_WORK", MAX_SIMULATION_WORK)?;
    m.add(
        "MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS",
        MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS,
    )?;
    m.add(
        "MAX_SIMULATION_ALLOCATION_UNITS",
        MAX_SIMULATION_ALLOCATION_UNITS,
    )?;
    m.add(
        "MAX_SIMULATION_TRANSPORT_COPY_BYTES",
        MAX_SIMULATION_TRANSPORT_COPY_BYTES,
    )?;
    m.add_function(wrap_pyfunction!(validate_simulation_work, m)?)?;
    m.add_function(wrap_pyfunction!(run_simulation, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::integrators::{IntegratorConfig, IntegratorMethod},
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
        },
    };
    use pyo3::{prelude::*, types::PyModule};

    use super::{register, run_simulation};
    use crate::types::{
        dynamics::{integrator::Integrator, propagation_options::PyPropagationOptions},
        mission::{
            scenario_spec::{PyDynamicsSpec, PyScenarioSpec},
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        runtime::context::PyContext,
        simulation::SimulationSpacecraft,
    };

    #[derive(Clone, Copy)]
    struct NoOpSpice;

    impl SpiceBackend for NoOpSpice {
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime(
                "NoOpSpice does not provide ephemeris states",
            ))
        }
    }

    fn test_context() -> PyContext {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(NoOpSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        PyContext::from_context(Context::new(spice, bodies))
    }

    fn earth_two_body_scenario() -> PyScenarioSpec {
        PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["earth".into()]),
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("scenario should build")
    }

    fn spacecraft(id: &str) -> SimulationSpacecraft {
        SimulationSpacecraft {
            id: id.to_string(),
            spacecraft: PySpacecraftSpec::from_parts(
                id.to_string(),
                500.0,
                10.0,
                2.2,
                1.2,
                None,
                None,
                None,
            )
            .expect("spacecraft should build"),
            state: PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
                "translational6",
                "physical_cartesian",
                "ephemeris_time",
            )
            .expect("state should build"),
            components: Vec::new(),
            dynamics: r#"{"model":{"type":"scenario"}}"#.to_string(),
            dynamics_maneuver_plan: None,
        }
    }

    /// A spacecraft carrying a lane-dynamics JSON block instead of an explicit
    /// trajectory component; the kernel synthesizes the single dynamics
    /// component from the block.
    fn spacecraft_with_dynamics(id: &str, dynamics_json: &str) -> SimulationSpacecraft {
        SimulationSpacecraft {
            id: id.to_string(),
            spacecraft: PySpacecraftSpec::from_parts(
                id.to_string(),
                500.0,
                10.0,
                2.2,
                1.2,
                None,
                None,
                None,
            )
            .expect("spacecraft should build"),
            state: PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
                "translational6",
                "physical_cartesian",
                "ephemeris_time",
            )
            .expect("state should build"),
            components: vec![],
            dynamics: dynamics_json.to_string(),
            dynamics_maneuver_plan: None,
        }
    }

    fn options() -> PyPropagationOptions {
        PyPropagationOptions::new(
            vec![0.0, 60.0],
            Some(Integrator {
                config: IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 8,
                    rtol: 1.0e-9,
                    atol: 1.0e-9,
                    max_step: 60.0,
                    min_step: 1.0e-6,
                    max_steps: 100_000,
                },
            }),
            None,
            None,
            0,
            0.0,
            0,
            true,
            1.0e-12,
            1.0e-12,
            "requested_grid",
        )
        .expect("options should build")
    }

    #[test]
    fn register_exports_unified_simulation_function() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_simulation_module").expect("module should build");
            register(&module).expect("simulation module should register");

            assert!(module.getattr("run_simulation").is_ok());
            assert!(module.getattr("validate_simulation_lane_outputs").is_err());
        });
    }

    #[test]
    fn run_simulation_returns_mixed_spacecraft_result_shape() {
        Python::initialize();
        Python::attach(|py| {
            let run = run_simulation(
                py,
                earth_two_body_scenario(),
                vec![spacecraft("sat-1")],
                options(),
                &test_context(),
                None,
            )
            .expect("unified orbit-only simulation should run");

            let spacecraft = run.spacecraft();
            assert_eq!(spacecraft.len(), 1);
            assert!(spacecraft[0].shares_run_storage(&run));
            assert_eq!(run.time_grid_s(), vec![0.0, 60.0]);
            let sat = &spacecraft[0];
            assert_eq!(sat.id(), "sat-1");
            assert_eq!(sat.trajectory_point_count(), Some(2),);
            let first_json = run
                .materialize_canonical_json()
                .expect("canonical JSON should materialize on demand");
            assert_eq!(
                first_json,
                run.materialize_canonical_json()
                    .expect("canonical JSON rendering should be deterministic"),
            );
        });
    }

    #[test]
    fn source_routes_parallelism_cap_to_core_service() {
        let source = include_str!("simulation.rs");

        assert!(
            source.contains(
                "#[pyo3(signature = (scenario, spacecraft, options, ctx, max_threads = None))]"
            ),
            "run_simulation must expose max_threads as an optional Python argument",
        );
        assert!(
            source.contains("max_threads: Option<usize>"),
            "run_simulation must accept max_threads as an Option<usize>",
        );
        assert!(
            source.contains("Simulation::run(spec, ctx, max_threads)"),
            "run_simulation must forward max_threads to the core simulation service",
        );
    }

    #[test]
    fn spacecraft_with_two_body_dynamics_json_lowers_successfully() {
        Python::initialize();
        Python::attach(|_py| {
            let dynamics_json = r#"{"model": {"type": "two_body", "mu_km3_s2": 398600.4418}}"#;
            let object = spacecraft_with_dynamics("dyn-sat", dynamics_json)
                .into_core()
                .expect("two-body lane dynamics JSON should lower into a core spacecraft");
            assert!(
                matches!(
                    object.dynamics().model,
                    native_core::simulation::LaneDynamicsModel::TwoBody { .. }
                ),
                "lowered spacecraft should carry the attached lane dynamics spec",
            );
        });
    }

    #[test]
    fn spacecraft_with_bad_dynamics_json_surfaces_value_error() {
        Python::initialize();
        Python::attach(|py| {
            let err = spacecraft_with_dynamics("dyn-sat", "{not valid json")
                .into_core()
                .expect_err("malformed lane dynamics JSON must be rejected");
            assert!(
                err.is_instance_of::<pyo3::exceptions::PyValueError>(py),
                "malformed lane dynamics JSON must surface a Python ValueError",
            );
        });
    }
}
