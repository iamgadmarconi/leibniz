//! The unified `simulate` operation.
//!
//! This is the spacecraft-centric config surface over
//! [`native_core::simulation`]: deserialize one scenario plus a list of named
//! spacecraft, lower through [`native_core::simulation::SimulationSpec`], run
//! [`native_core::simulation::SimulationKernel`], and shape per-spacecraft
//! telemetry for JSON/NDJSON output.

use native_core::{runtime::context::Context, simulation::SimulationKernel};
use serde_json::{Value, json};

use crate::{
    dto::SimulationDto,
    error::CliError,
    output::build_simulation_output,
    registry::{Backend, OperationOutput},
    translate::{scenario_analytic_backend_gap, simulation_spec_from_dto},
};

fn spec_from_value(
    spec: Value,
    backend: Backend,
) -> Result<
    native_core::runtime::validation::Validated<native_core::simulation::SimulationSpec>,
    CliError,
> {
    let dto: SimulationDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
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
    let spec = spec_from_value(spec, backend)?;
    let run = SimulationKernel::run(spec, ctx, None).map_err(CliError::from)?;
    build_simulation_output(run)
}

/// Validate a unified simulation spec without invoking the service.
pub fn validate(spec: Value) -> Result<(), CliError> {
    spec_from_value(spec, Backend::Full).map(|_| ())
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
                    "components": [
                        { "type": "trajectory" }
                    ]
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
                    "components": [
                        { "type": "trajectory" }
                    ]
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

        let mut adcs = crate::operations::adcs::example();
        {
            let adcs_object = adcs.as_object_mut().expect("adcs spec is object");
            adcs_object
                .remove("initial_state")
                .expect("adcs example has initial_state");
            adcs_object
                .get_mut("run")
                .and_then(Value::as_object_mut)
                .expect("adcs run is object")
                .remove("t_start_s");
        }
        let adcs_spacecraft = adcs
            .as_object_mut()
            .expect("adcs spec is object")
            .remove("spacecraft")
            .expect("adcs example has spacecraft");
        adcs["truth"] = json!({ "type": "coupled", "mu_km3_s2": 398600.4418 });
        adcs["fsw"]["control_dt_s"] = json!(2.0);
        adcs["run"]["tick_count"] = json!(3);

        let mut rpo = crate::operations::rpo::example();
        rpo["target"] = json!({
            "object_id": "rpo-target",
            "mu_km3_s2": 398600.4418,
            "attitude": { "type": "lvlh_hold" }
        });
        let rpo_spacecraft = rpo["chaser"]
            .as_object_mut()
            .expect("rpo chaser is object")
            .remove("spacecraft")
            .expect("rpo example chaser has spacecraft");
        rpo["chaser"]
            .as_object_mut()
            .expect("rpo chaser is object")
            .remove("initial_state")
            .expect("rpo example chaser has initial_state");
        rpo["run"]
            .as_object_mut()
            .expect("rpo run is object")
            .remove("t_start_s");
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
                    { "type": "trajectory" },
                    { "type": "adcs", "spec": adcs }
                ]
            },
            {
                "id": "rpo-chaser",
                "spacecraft": rpo_spacecraft,
                "initial_state": rigid_body_initial_state(
                    [7000.0, -0.5, 0.0],
                    [0.0, 7.546053, 0.0],
                    [0.0, 0.0, 0.0]
                ),
                "components": [
                    { "type": "trajectory" },
                    { "type": "rpo", "spec": rpo }
                ]
            },
            {
                "id": "rpo-target",
                "spacecraft": adcs_spacecraft.clone(),
                "initial_state": translational_initial_state,
                "components": [
                    { "type": "trajectory" }
                ]
            }
        ]);
        spec["options"]["t_eval_s"] = json!([0.0, 6.0]);
        spec
    }

    #[test]
    fn validate_accepts_unified_example_spec() {
        validate(example_spec()).expect("unified example spec should validate");
    }

    #[test]
    fn run_emits_per_spacecraft_results_and_rows() {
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
        let rows = output.rows.expect("simulate emits ndjson rows");
        assert_eq!(rows.len(), 8);
        assert_eq!(rows[0]["spacecraft_id"], "observer");
        assert_eq!(rows[4]["spacecraft_id"], "target");
    }

    #[test]
    fn duplicate_spacecraft_ids_are_rejected_loudly() {
        let mut spec = example_spec();
        spec["spacecraft"][1]["id"] = json!("observer");
        let err = validate(spec).expect_err("duplicate ids must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(err.message.contains("duplicate 'observer'"));
    }

    #[test]
    fn validate_accepts_per_spacecraft_maneuver_plan() {
        let mut spec = example_spec();
        spec["spacecraft"][0]["components"][0] = json!({
            "type": "trajectory",
            "maneuvers": {
                "commands": [
                    { "type": "impulsive", "epoch_s": 100.0, "delta_v_kms": [0.0, 0.01, 0.0] }
                ]
            }
        });

        validate(spec).expect("per-spacecraft maneuver plan should validate");
    }

    #[test]
    fn embedded_adcs_component_errors_keep_component_paths() {
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["components"][1]["spec"]["truth"]["mu_km3_s2"] = json!(0.0);

        let err = validate(spec).expect_err("bad embedded ADCS truth should fail");
        assert_eq!(
            err.path.as_deref(),
            Some("/spec/spacecraft/0/components/1/spec/truth"),
            "embedded component path should be rebased: {err}"
        );
    }

    #[test]
    fn embedded_adcs_spacecraft_errors_point_at_parent_spacecraft() {
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["spacecraft"]
            .as_object_mut()
            .expect("spacecraft is object")
            .remove("attitude");

        let err = validate(spec).expect_err("embedded ADCS needs parent attitude hardware");
        assert_eq!(
            err.path.as_deref(),
            Some("/spec/spacecraft/0/spacecraft"),
            "inherited hardware path should point at the parent spacecraft: {err}"
        );
    }

    #[test]
    fn run_emits_adcs_and_rpo_component_outputs_on_unified_spacecraft_results() {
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
        assert!(
            adcs_component["payload_type"]
                .as_str()
                .unwrap()
                .contains("AocsComponentRunResponse")
        );
        assert_eq!(adcs_component["payload"]["tick_count"], json!(3));
        assert_eq!(rpo_component["id"], json!("rpo"));
        assert_eq!(rpo_component["kind"], json!("rpo"));
        assert_eq!(rpo_component["channel"], json!("relative_motion"));
        assert_eq!(rpo_component["payload"]["outcome"], json!("span_complete"));

        let rows = output.rows.expect("simulate emits mixed rows");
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

        // Rebuild the ADCS lane so its truth comes from a lane dynamics block
        // instead of an explicit trajectory component: the ADCS component is the
        // FSW strategy, the dynamics block owns truth.
        let mut spec = mixed_component_spec();
        let adcs_spec = spec["spacecraft"][0]["components"][1]["spec"].clone();
        spec["spacecraft"][0]["components"] = json!([{ "type": "adcs", "spec": adcs_spec }]);
        spec["spacecraft"][0]["dynamics"] = json!({
            "model": { "type": "two_body", "mu_km3_s2": 398600.4418 },
            "torques": [ { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 } ]
        });

        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let validated =
            simulation_spec_from_dto(dto).expect("dynamics-bearing spec should lower and validate");

        let sat = &validated.spacecraft()[0];
        assert_eq!(sat.id().as_str(), "adcs-sat");
        let dynamics = sat.dynamics().expect("lane dynamics should be attached");
        assert!(matches!(
            dynamics.model,
            native_core::simulation::LaneDynamicsModel::TwoBody { .. }
        ));
        assert_eq!(dynamics.torques.len(), 1);
        // Sibling lanes without a dynamics block keep None.
        assert!(validated.spacecraft()[2].dynamics().is_none());
    }

    #[test]
    fn run_preserves_component_identity_as_generic_output_key() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let mut spec = mixed_component_spec();
        spec["spacecraft"][0]["components"][1]["id"] = json!("body-loop");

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
        assert_eq!(component["payload"]["tick_count"], json!(3));
        assert!(output.json["spacecraft"][0]["components"]["adcs"].is_null());

        let rows = output.rows.expect("simulate emits mixed rows");
        assert!(
            rows.iter().any(|row| {
                row["spacecraft_id"] == "adcs-sat" && row["component"] == "body-loop"
            }),
            "ADCS component rows should preserve the caller-provided component id"
        );
    }
}
