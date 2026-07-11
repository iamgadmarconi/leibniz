//! The unified `simulate` operation.
//!
//! This is the spacecraft-centric config surface over
//! [`native_core::simulation`]: deserialize one scenario plus a list of named
//! spacecraft, lower through [`native_core::simulation::SimulationSpec`], run
//! [`native_core::simulation::Simulation`], and shape per-spacecraft
//! telemetry for JSON/NDJSON output.

use native_core::{runtime::context::Context, simulation::Simulation};
use serde_json::{Value, json};

use crate::{
    dto::SimulationDto,
    error::{CliError, deserialize_spec},
    output::build_simulation_output,
    registry::{Backend, OperationOutput, OutputProjection},
    translate::{scenario_analytic_backend_gap, simulation_spec_from_dto},
};

fn spec_from_value(
    spec: Value,
    backend: Backend,
) -> Result<
    native_core::runtime::validation::Validated<native_core::simulation::SimulationSpec>,
    CliError,
> {
    let dto: SimulationDto = deserialize_spec(spec)?;
    if !backend.is_full()
        && let Some(reason) = scenario_analytic_backend_gap(&dto.scenario)
    {
        return Err(CliError::config(format!(
            "{reason}; the analytic backend cannot supply this. \
             Pass --cspice <cspice-dll> together with --kernels-dir (or set LEIBNIZ_KERNELS / \
             LEIBNIZ_DATA) to run with the real SPICE backend"
        ))
        .at("/spec/scenario"));
    }
    simulation_spec_from_dto(dto)
}

/// Run a unified spacecraft-centric simulation.
pub fn run(spec: Value, ctx: Context<'_>, backend: Backend) -> Result<OperationOutput, CliError> {
    run_with_projection(spec, ctx, backend, OutputProjection::CanonicalJson)
}

/// Run a unified simulation and construct only the selected transport
/// projection.
pub(crate) fn run_with_projection(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let run = run_core(spec, ctx, backend)?;
    build_simulation_output(run, projection)
}

/// Run the transport-neutral core simulation. Output adapters use this seam
/// when an explicitly selected schema version is required.
pub fn run_core(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<native_core::simulation::SimulationRun, CliError> {
    let spec = spec_from_value(spec, backend)?;
    Simulation::run(spec, ctx, None).map_err(|error| CliError::from(error).at("/spec"))
}

/// Validate only the serialized and domain structure of a unified simulation.
///
/// This level deliberately does not claim that kernel compilation succeeds.
pub fn validate_structural(spec: Value) -> Result<(), CliError> {
    spec_from_value(spec, Backend::Full).map(|_| ())
}

/// Validate a unified simulation through the same executable preparation gates
/// and runtime capabilities as [`run`], without advancing simulation time.
pub fn validate(spec: Value, ctx: Context<'_>, backend: Backend) -> Result<(), CliError> {
    let spec = spec_from_value(spec, backend)?;
    Simulation::validate(spec, ctx).map_err(|error| CliError::from(error).at("/spec"))
}

/// Canonical example envelope for the unified `simulate` operation.
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "simulate",
        "spec": {
            "scenario": {
                "dynamics": { "type": "two_body" },
                "frame": "J2000",
                "epoch_et_s": 0.0,
                "central_body": "earth",
                "body_ids": ["earth"],
                "perturbations": []
            },
            "spacecraft": [
                {
                    "id": "observer",
                    "spacecraft": {
                        "mass_kg": 500.0,
                        "area_m2": 10.0,
                        "cd": 2.2,
                        "cr": 1.2
                    },
                    "initial_state": {
                        "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
                        "frame": { "name": "J2000", "semantics": "physical_cartesian" },
                        "layout": {
                            "type": "translational",
                            "position_km": [6678.0, 0.0, 0.0],
                            "velocity_kms": [0.0, 7.72585, 0.0]
                        }
                    },
                    "components": [],
                    "dynamics": { "model": { "type": "scenario" } }
                },
                {
                    "id": "target",
                    "spacecraft": {
                        "mass_kg": 300.0,
                        "area_m2": 6.0,
                        "cd": 2.1,
                        "cr": 1.15
                    },
                    "initial_state": {
                        "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
                        "frame": { "name": "J2000", "semantics": "physical_cartesian" },
                        "layout": {
                            "type": "translational",
                            "position_km": [6878.0, 0.0, 0.0],
                            "velocity_kms": [0.0, 7.61268, 0.0]
                        }
                    },
                    "components": [],
                    "dynamics": { "model": { "type": "scenario" } }
                }
            ],
            "options": {
                "t_eval_s": { "start": 0.0, "stop": 600.0, "num": 4 },
                "integrator": {
                    "method": "dop853",
                    "order": 8,
                    "rtol": 1e-9,
                    "atol": 1e-9,
                    "max_step": 60.0,
                    "min_step": 1e-6,
                    "max_steps": 100000
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::errors::LeibnizResult,
    };

    use super::*;
    use crate::output::SimulationRowIter;

    fn simulation_rows(output: &OperationOutput) -> Vec<Value> {
        assert!(output.rows.is_none(), "simulation rows must stay lazy");
        let run = output
            .simulation_row_source()
            .expect("NDJSON simulation output retains its typed run");
        SimulationRowIter::new(run)
            .expect("row source should validate")
            .collect::<Result<Vec<_>, _>>()
            .expect("rows should materialize one at a time")
    }

    struct NullSpice;

    impl SpiceBackend for NullSpice {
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
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn example_spec() -> Value {
        example()["spec"].clone()
    }

    fn validate_spec(spec: Value) -> Result<(), CliError> {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        crate::registry::validate(
            "simulate",
            spec,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &crate::OutputOptions::default(),
        )
    }

    fn mixed_component_spec() -> Value {
        let mut spec = example_spec();
        let translational_initial_state = spec["spacecraft"][0]["initial_state"].clone();
        let rigid_body_initial_state =
            |position_km: [f64; 3], velocity_kms: [f64; 3], angular_rate_rad_s: [f64; 3]| {
                json!({
                    "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
                    "frame": { "name": "J2000", "semantics": "physical_cartesian" },
                    "layout": {
                        "type": "rigid_body",
                        "coupled": true,
                        "has_mass": false,
                        "wheel_count": 3,
                        "gimbal_count": 0,
                        "translational_km": {
                            "position_km": position_km,
                            "velocity_kms": velocity_kms
                        },
                        "attitude_q_bi": [1.0, 0.0, 0.0, 0.0],
                        "angular_rate_rad_s": angular_rate_rad_s,
                        "wheel_momenta_nms": [0.0, 0.0, 0.0],
                        "gimbal_angles_rad": []
                    }
                })
            };

        // The embedded ADCS component is FSW-only ({environment, fsw, run});
        // truth is a LANE property carried on the spacecraft `dynamics` block.
        let mut adcs = crate::operations::adcs::example();
        adcs["fsw"]["control_dt_s"] = json!(2.0);
        adcs["run"]["tick_count"] = json!(3);
        let adcs_spacecraft = crate::operations::adcs::example_spacecraft();

        // The embedded RPO component is FSW/guidance/safety-only; the chaser
        // object carries hardware + coupled rigid-body initial state directly
        // (the translational block realizes the example's 0.5 km v-bar LVLH
        // offset from the `rpo-target` orbit in inertial axes) and its truth
        // (two-body base + torques) rides on the lane `dynamics` block.
        let mut rpo = crate::operations::rpo::example();
        rpo["run"]["tick_count"] = json!(3);

        spec["spacecraft"] = json!([
            {
                "id": "adcs-sat",
                "spacecraft": adcs_spacecraft,
                "initial_state": rigid_body_initial_state(
                    [7000.0, 0.0, 0.0],
                    [0.0, 7.546053, 0.0],
                    [0.01, -0.005, 0.02]
                ),
                "components": [
                    { "type": "adcs", "spec": adcs }
                ],
                "dynamics": {
                    "model": { "type": "two_body", "mu_km3_s2": 398600.4418 },
                    "torques": [ { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 } ]
                }
            },
            {
                "id": "rpo-chaser",
                "spacecraft": adcs_spacecraft,
                "initial_state": rigid_body_initial_state(
                    [7000.0, -0.5, 0.0],
                    [0.0, 7.546053, 0.0],
                    [0.0, 0.0, 0.0]
                ),
                "components": [
                    { "type": "rpo", "spec": rpo }
                ],
                "dynamics": {
                    "model": { "type": "two_body", "mu_km3_s2": 398600.4418 },
                    "torques": [ { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 } ]
                }
            },
            {
                "id": "rpo-target",
                "spacecraft": adcs_spacecraft,
                "initial_state": translational_initial_state,
                "components": [],
                "dynamics": { "model": { "type": "scenario" } }
            }
        ]);
        spec["options"]["t_eval_s"] = json!([0.0, 6.0]);
        spec
    }

    #[test]
    fn validate_accepts_unified_example_spec() {
        validate_spec(example_spec()).expect("unified example spec should validate");
    }

    #[test]
    fn matching_adcs_and_rpo_clock_inputs_are_accepted() {
        validate_spec(mixed_component_spec())
            .expect("both FSW components match the six-second simulation span");
    }

    #[test]
    fn simulation_schema_rejects_noncanonical_output_sampling_field_identically() {
        let mut spec = mixed_component_spec();
        spec["options"]["output_sampling"] = json!("runtime_accepted_steps");
        let validate_error =
            validate_spec(spec.clone()).expect_err("simulation schema has one sampling contract");

        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run_error = run(spec, Context::new(&spice, &bodies), Backend::AnalyticOnly)
            .expect_err("simulation execution uses the same closed schema");

        assert_eq!(run_error.kind, validate_error.kind);
        assert_eq!(run_error.kind, crate::error::ErrorKind::Parse);
        assert_eq!(run_error.path, validate_error.path);
        assert_eq!(run_error.message, validate_error.message);
        assert!(
            run_error.message.contains("output_sampling"),
            "unexpected canonical rejection: {run_error}"
        );
    }

    #[test]
    fn adcs_and_rpo_clock_conflicts_use_the_same_rule() {
        let mut adcs_conflict = mixed_component_spec();
        adcs_conflict["spacecraft"][0]["components"][0]["spec"]["run"]["tick_count"] = json!(4);
        let adcs_error =
            validate_spec(adcs_conflict).expect_err("four ADCS ticks must conflict with the span");

        let mut rpo_conflict = mixed_component_spec();
        rpo_conflict["spacecraft"][1]["components"][0]["spec"]["run"]["tick_count"] = json!(4);
        let rpo_error =
            validate_spec(rpo_conflict).expect_err("four RPO ticks must conflict with the span");

        assert_eq!(adcs_error.kind, crate::error::ErrorKind::Validation);
        assert_eq!(rpo_error.kind, adcs_error.kind);
        assert_eq!(
            adcs_error.path.as_deref(),
            Some("/spec/spacecraft/0/components/0/spec/run/tick_count"),
        );
        assert_eq!(
            rpo_error.path.as_deref(),
            Some("/spec/spacecraft/1/components/0/spec/run/tick_count"),
        );
        assert_eq!(rpo_error.message, adcs_error.message);
        assert!(adcs_error.message.contains("expected 3"));
    }

    #[test]
    fn executable_validate_and_run_reject_missing_rpo_target_identically() {
        let mut spec = mixed_component_spec();
        spec["spacecraft"][1]["components"][0]["spec"]["target"]["object_id"] =
            json!("missing-target");

        let validate_error = validate_spec(spec.clone())
            .expect_err("kernel preparation must reject the missing target");

        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run_error = run(spec, Context::new(&spice, &bodies), Backend::AnalyticOnly)
            .expect_err("run must reject the same missing target during preparation");

        assert_eq!(validate_error.kind, run_error.kind);
        assert_eq!(validate_error.path, run_error.path);
        assert_eq!(validate_error.message, run_error.message);
        assert_eq!(validate_error.path.as_deref(), Some("/spec"));
        assert!(validate_error.message.contains("missing-target"));
        assert!(validate_error.message.contains("was not found"));
    }

    #[test]
    fn canonical_projection_emits_per_spacecraft_results_without_rows() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let output =
            run(example_spec(), ctx, Backend::AnalyticOnly).expect("example run should succeed");

        assert_eq!(output.json["ok"], true);
        assert_eq!(output.json["operation"], "simulate");
        assert_eq!(output.json["spacecraft_count"], 2);
        assert_eq!(
            output.json["time_grid_s"],
            json!([0.0, 200.0, 400.0, 600.0])
        );
        for spacecraft in output.json["spacecraft"]
            .as_array()
            .expect("simulate spacecraft output should be an array")
        {
            assert_eq!(spacecraft["valid_until_s"], json!(600.0));
        }
        assert!(output.rows.is_none());
    }

    #[test]
    fn ndjson_projection_retains_typed_run_and_iterates_rows_lazily() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let output = run_with_projection(
            example_spec(),
            ctx,
            Backend::AnalyticOnly,
            OutputProjection::NdjsonRows,
        )
        .expect("example row projection should succeed");

        assert_eq!(output.json, json!({ "ok": true }));
        let rows = simulation_rows(&output);
        assert_eq!(rows.len(), 8);
        assert_eq!(rows[0]["spacecraft_id"], "observer");
        assert_eq!(rows[4]["spacecraft_id"], "target");
    }

    #[test]
    fn duplicate_spacecraft_ids_are_rejected_loudly() {
        let mut spec = example_spec();
        spec["spacecraft"][1]["id"] = json!("observer");
        let err = validate_spec(spec).expect_err("duplicate ids must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(err.message.contains("duplicate 'observer'"));
    }

    #[test]
    fn validate_accepts_per_spacecraft_maneuver_plan() {
        let mut spec = example_spec();
        spec["spacecraft"][0]["dynamics"]["maneuvers"] = json!({
            "commands": [
                {
                    "type": "impulsive",
                    "trigger": { "type": "epoch", "epoch_s": 100.0 },
                    "delta_v_kms": [0.0, 0.01, 0.0],
                    "frame": {
                        "basis": "inertial",
                        "origin": { "type": "integration_origin" }
                    }
                }
            ]
        });

        validate_spec(spec).expect("per-spacecraft maneuver plan should validate");
    }

    #[test]
    fn validate_accepts_finite_maneuver_with_declared_propulsion() {
        let mut spec = example_spec();
        spec["spacecraft"][0]["spacecraft"]["propulsion"] = json!({
            "thrusters": [{
                "name": "main",
                "position_b": [0.0, 0.0, 0.0],
                "direction_b": [1.0, 0.0, 0.0],
                "max_thrust_n": 5.0,
                "isp_s": 300.0
            }],
            "tanks": [{ "name": "primary", "fuel_mass_kg": 20.0 }],
            "thruster_tank_map": [0]
        });
        spec["spacecraft"][0]["dynamics"]["maneuvers"] = json!({
            "commands": [{
                "type": "finite",
                "thruster_throttles": [{ "name": "main", "throttle": 0.75 }],
                "trigger": { "type": "epoch", "epoch_s": 100.0 },
                "duration": { "type": "fixed_seconds", "seconds": 20.0 },
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                },
                "guidance": {
                    "type": "fixed",
                    "direction": [1.0, 0.0, 0.0],
                    "throttle": 0.5
                }
            }]
        });

        validate_spec(spec).expect("finite maneuver should pass executable validation");
    }

    #[test]
    fn legacy_embedded_adcs_truth_key_is_rejected_as_unknown_field() {
        let mut spec = mixed_component_spec();
        // A legacy `truth` block on the embedded ADCS spec (truth is now a lane
        // property) must be rejected loudly by deny_unknown_fields.
        spec["spacecraft"][0]["components"][0]["spec"]["truth"] =
            json!({ "type": "coupled", "mu_km3_s2": 398600.4418 });

        let err =
            validate_spec(spec).expect_err("a legacy embedded ADCS truth key must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);
        assert!(
            err.message.contains("truth") || err.message.contains("unknown field"),
            "the unknown-field rejection must name the offending key: {}",
            err.message
        );
    }

    #[test]
    fn embedded_adcs_spacecraft_errors_point_at_parent_spacecraft() {
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["spacecraft"]
            .as_object_mut()
            .expect("spacecraft is object")
            .remove("attitude");

        let err = validate_spec(spec).expect_err("embedded ADCS needs parent attitude hardware");
        assert_eq!(
            err.path.as_deref(),
            Some("/spec/spacecraft/0/spacecraft"),
            "inherited hardware path should point at the parent spacecraft: {err}"
        );
    }

    #[test]
    fn canonical_projection_emits_adcs_and_rpo_component_outputs() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let output = run(mixed_component_spec(), ctx, Backend::AnalyticOnly)
            .expect("mixed component simulate run should succeed");

        assert_eq!(output.json["ok"], true);
        assert_eq!(output.json["operation"], "simulate");
        assert_eq!(output.json["spacecraft_count"], 3);
        assert_eq!(output.json["time_grid_s"], json!([0.0, 6.0]));
        for object in output.json["spacecraft"].as_array().unwrap() {
            let object = object.as_object().unwrap();
            assert!(
                !object.contains_key("adcs") && !object.contains_key("rpo"),
                "component-specific projections must not be emitted at spacecraft result scope"
            );
        }
        let adcs_component = &output.json["spacecraft"][0]["components"]["adcs"];
        let rpo_component = &output.json["spacecraft"][1]["components"]["rpo"];
        assert_eq!(adcs_component["id"], json!("adcs"));
        assert_eq!(adcs_component["kind"], json!("adcs"));
        assert_eq!(adcs_component["channel"], json!("attitude"));
        assert_eq!(adcs_component["payload_type"], json!("adcs_component_run"));
        assert_eq!(
            adcs_component["payload"]["nav"]["times_s"]
                .as_array()
                .map(Vec::len),
            Some(3)
        );
        assert_eq!(
            adcs_component["payload"]["telemetry"]["wheel_count"],
            json!(3)
        );
        assert_eq!(rpo_component["id"], json!("rpo"));
        assert_eq!(rpo_component["kind"], json!("rpo"));
        assert_eq!(rpo_component["channel"], json!("relative_motion"));
        assert_eq!(rpo_component["payload"]["outcome"], json!("span_complete"));

        assert!(output.rows.is_none());
    }

    #[test]
    fn ndjson_projection_emits_component_rows_without_canonical_components() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let output = run_with_projection(
            mixed_component_spec(),
            ctx,
            Backend::AnalyticOnly,
            OutputProjection::NdjsonRows,
        )
        .expect("mixed component row projection should succeed");

        assert_eq!(output.json, json!({ "ok": true }));
        let rows = simulation_rows(&output);
        assert!(
            rows.iter()
                .any(|row| { row["spacecraft_id"] == "adcs-sat" && row["component"] == "adcs" }),
            "ADCS component rows should be labeled by spacecraft"
        );
        assert!(
            rows.iter()
                .any(|row| { row["spacecraft_id"] == "rpo-chaser" && row["component"] == "rpo" }),
            "RPO component rows should be labeled by spacecraft"
        );
    }

    #[test]
    fn dynamics_bearing_spacecraft_lowers_with_dynamics_attached() {
        use crate::{dto::SimulationDto, translate::simulation_spec_from_dto};

        // The ADCS lane's truth comes from its lane dynamics block (the ADCS
        // component is the FSW strategy; the dynamics block owns truth).
        let spec = mixed_component_spec();
        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let validated =
            simulation_spec_from_dto(dto).expect("dynamics-bearing spec should lower and validate");

        let sat = &validated.spacecraft()[0];
        assert_eq!(sat.id().as_str(), "adcs-sat");
        let dynamics = sat.dynamics();
        assert!(matches!(
            dynamics.model,
            native_core::simulation::LaneDynamicsModel::TwoBody { .. }
        ));
        assert_eq!(dynamics.torques.len(), 1);
        // Sibling lanes also carry an explicit required dynamics spec.
        assert!(matches!(
            validated.spacecraft()[2].dynamics().model,
            native_core::simulation::LaneDynamicsModel::Scenario
        ));
    }

    #[test]
    fn omitted_simulation_integrator_uses_strict_public_defaults() {
        use crate::{dto::SimulationDto, translate::simulation_spec_from_dto};

        let mut spec = example()["spec"].clone();
        spec["options"]
            .as_object_mut()
            .expect("options should be an object")
            .remove("integrator");
        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let validated = simulation_spec_from_dto(dto).expect("defaulted spec should validate");
        let integrator = validated.options().integrator;

        assert_eq!(integrator.rtol, 1.0e-12);
        assert_eq!(integrator.atol, 1.0e-12);
        assert_eq!(integrator.min_step, 1.0e-15);
        assert_eq!(integrator.max_steps, 10_000_000);
    }

    #[test]
    fn explicit_low_simulation_budget_rejects_during_config_preflight() {
        use crate::{dto::SimulationDto, translate::simulation_spec_from_dto};

        let mut spec = example()["spec"].clone();
        spec["options"]["budget"] = json!({ "max_aggregate_work": 1 });
        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let error = simulation_spec_from_dto(dto)
            .expect_err("work above an explicit low config cap must reject");

        assert!(error.to_string().contains("aggregate work"));
    }

    #[test]
    fn canonical_projection_preserves_component_identity_as_generic_output_key() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["components"][0]["id"] = json!("body-loop");

        let output = run(spec, ctx, Backend::AnalyticOnly)
            .expect("custom-id ADCS component simulate run should succeed");

        assert!(
            !output.json["spacecraft"][0]
                .as_object()
                .unwrap()
                .contains_key("adcs")
        );
        let component = &output.json["spacecraft"][0]["components"]["body-loop"];
        assert_eq!(component["id"], json!("body-loop"));
        assert_eq!(component["kind"], json!("adcs"));
        assert_eq!(component["payload_type"], json!("adcs_component_run"));
        assert_eq!(
            component["payload"]["nav"]["times_s"]
                .as_array()
                .map(Vec::len),
            Some(3)
        );
        assert!(output.json["spacecraft"][0]["components"]["adcs"].is_null());

        assert!(output.rows.is_none());
    }

    #[test]
    fn ndjson_projection_preserves_component_identity_in_rows() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["components"][0]["id"] = json!("body-loop");
        let output = run_with_projection(
            spec,
            ctx,
            Backend::AnalyticOnly,
            OutputProjection::NdjsonRows,
        )
        .expect("custom-id ADCS row projection should succeed");

        assert_eq!(output.json, json!({ "ok": true }));
        let rows = simulation_rows(&output);
        assert!(
            rows.iter().any(|row| {
                row["spacecraft_id"] == "adcs-sat" && row["component"] == "body-loop"
            }),
            "ADCS component rows should preserve the caller-provided component id"
        );
    }
}
