//! The `propagate` operation: run a real propagation from a JSON config.

use native_core::dynamics::propagation::PropagationService;
use native_core::runtime::context::Context;
use serde_json::{Value, json};

use crate::dto::PropagationDto;
use crate::dto::scenario::{DynamicsSpecDto, PerturbationSpecDto, ScenarioSpecDto};
use crate::error::CliError;
use crate::output::build_propagation_output;
use crate::registry::{Backend, OperationOutput};
use crate::translate::propagation_request_from_dto;

/// Deserialize, lower, run, and shape a `propagate` operation.
pub fn run(spec: Value, ctx: Context<'_>, backend: Backend) -> Result<OperationOutput, CliError> {
    let dto: PropagationDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    // Backend-compatibility guard: reject scenarios that need real ephemeris /
    // frames / spherical-harmonics gravity / NRLMSIS when only the analytic
    // NullSpice backend is active, so we never silently integrate against a
    // zero-ephemeris environment and return wrong results.
    if !backend.is_full()
        && let Some(reason) = analytic_backend_gap(&dto.scenario)
    {
        return Err(CliError::config(format!(
            "{reason}; the analytic backend cannot supply this. \
             Pass --cspice <cspice-dll> together with --kernels-dir (or set LEIBNIZ_KERNELS / \
             LEIBNIZ_DATA) to run with the real SPICE backend"
        ))
        .at("/spec/scenario"));
    }
    let request = propagation_request_from_dto(dto)?;
    let response = PropagationService::propagate(request, ctx).map_err(CliError::from)?;
    build_propagation_output(response)
}

/// Inspect a scenario for capabilities the analytic [`Backend::AnalyticOnly`]
/// backend cannot provide. Returns `Some(reason)` describing the first gap
/// found, or `None` if the scenario is safe to run analytically.
///
/// Two-body, CR3BP, and Hamiltonian dynamics integrate purely from the scenario
/// data (mu / system constants from the body registry), so they are always
/// allowed. N-body needs cross-body ephemeris; and any perturbation that reads
/// real frames, spherical-harmonics gravity coefficients, or an atmosphere model
/// needs the full environment.
fn analytic_backend_gap(scenario: &ScenarioSpecDto) -> Option<String> {
    if matches!(scenario.dynamics, DynamicsSpecDto::NBody) {
        return Some(
            "n-body dynamics require cross-body ephemerides from a real SPICE backend".to_string(),
        );
    }
    for pert in &scenario.perturbations {
        let reason = match pert {
            PerturbationSpecDto::SphericalHarmonics { body, .. } => Some(format!(
                "spherical-harmonics gravity for '{body}' requires gravity coefficients and a real SPICE backend"
            )),
            PerturbationSpecDto::Drag { body, .. } => Some(format!(
                "atmospheric drag for '{body}' requires an atmosphere model and a real SPICE backend"
            )),
            PerturbationSpecDto::Srp { body, .. } => Some(format!(
                "solar-radiation-pressure for '{body}' requires Sun ephemeris and a real SPICE backend"
            )),
            // Zonal gravity is a closed-form expansion about the central body and
            // needs no ephemeris, so it is allowed analytically.
            PerturbationSpecDto::ZonalGravity { .. } => None,
        };
        if reason.is_some() {
            return reason;
        }
    }
    None
}

/// Deserialize and lower a `propagate` spec into a validated core request,
/// running the full `into_core` constructor chain *without* invoking the
/// (expensive) propagation service.
///
/// Shared by [`run`] and [`validate`] so validation exercises exactly the same
/// path the run would take.
fn build_request(
    spec: Value,
) -> Result<native_core::dynamics::propagation::PropagationRequest, CliError> {
    let dto: PropagationDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    propagation_request_from_dto(dto)
}

/// Validate a `propagate` spec: run the full lowering chain and discard the
/// built request. Returns `Ok(())` iff every core constructor accepts the input.
pub fn validate(spec: Value) -> Result<(), CliError> {
    build_request(spec).map(|_| ())
}

/// The canonical two-body example config for `propagate`.
///
/// A 500 kg spacecraft in a circular LEO about Earth, propagated for one hour
/// on a 13-point grid with a DOP853 integrator.
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "propagate",
        "spec": {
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
            "scenario": {
                "dynamics": { "type": "two_body" },
                "frame": "J2000",
                "epoch_et_s": 0.0,
                "central_body": "earth",
                "body_ids": ["earth"],
                "perturbations": []
            },
            "options": {
                "t_eval_s": { "start": 0.0, "stop": 3600.0, "num": 13 },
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
    use super::*;
    use crate::dto::PropagationDto;
    use crate::translate::propagation_request_from_dto;

    fn example_spec() -> Value {
        // The example envelope's `spec` object.
        example()["spec"].clone()
    }

    #[test]
    fn builds_propagation_request_from_sample_dto() {
        let dto: PropagationDto =
            serde_json::from_value(example_spec()).expect("example spec should deserialize");
        let request =
            propagation_request_from_dto(dto).expect("example DTO should lower to a core request");

        // The composed request mirrors the example inputs.
        assert_eq!(request.spacecraft().physical().mass_kg(), 500.0);
        assert_eq!(request.options().t_eval.len(), 13);
        assert_eq!(request.options().t_eval[0], 0.0);
        assert_eq!(request.options().t_eval[12], 3600.0);
        assert_eq!(
            request.initial_state().to_state_vector(),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
        );
        assert_eq!(request.scenario_spec().epoch_et(), Some(0.0));
    }

    #[test]
    fn linspace_t_eval_is_strictly_increasing_and_pinned() {
        let dto: PropagationDto =
            serde_json::from_value(example_spec()).expect("example spec should deserialize");
        let request = propagation_request_from_dto(dto).expect("request should build");
        let t_eval = &request.options().t_eval;
        for w in t_eval.windows(2) {
            assert!(w[1] > w[0], "t_eval must be strictly increasing");
        }
    }

    #[test]
    fn rejects_finite_burns_as_unsupported() {
        let mut spec = example_spec();
        spec["maneuvers"] = json!({
            "commands": [ { "type": "finite", "epoch_s": 10.0 } ]
        });
        let dto: PropagationDto =
            serde_json::from_value(spec).expect("spec with finite burn should deserialize");
        let err = match propagation_request_from_dto(dto) {
            Ok(_) => panic!("finite burns should be rejected as unsupported"),
            Err(err) => err,
        };
        assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
    }

    #[test]
    fn validate_accepts_example_spec() {
        // The validate path runs the full into_core chain without the service.
        validate(example_spec()).expect("example spec should validate");
    }

    #[test]
    fn unknown_integrator_method_is_validation_error() {
        let mut spec = example_spec();
        spec["options"]["integrator"]["method"] = json!("not-a-real-method");
        let err = validate(spec).expect_err("unknown method must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/options/integrator"));
    }

    #[test]
    fn central_body_not_in_body_ids_is_validation_error() {
        let mut spec = example_spec();
        // Central body 'earth' but body_ids lists only 'moon'.
        spec["scenario"]["central_body"] = json!("earth");
        spec["scenario"]["body_ids"] = json!(["moon"]);
        let err = validate(spec).expect_err("central_body absent from body_ids must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/scenario"));
    }

    #[test]
    fn state_vector_length_5_against_translational6_is_validation_error() {
        let mut spec = example_spec();
        spec["initial_state"]["layout"] = json!({
            "type": "state_vector",
            "layout": "translational6",
            "state_vector": [1.0, 2.0, 3.0, 4.0, 5.0]
        });
        let err = validate(spec).expect_err("length-5 vector vs translational6 must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/initial_state"));
    }

    fn scenario_of(spec: &Value) -> ScenarioSpecDto {
        serde_json::from_value(spec["scenario"].clone()).expect("scenario should deserialize")
    }

    #[test]
    fn two_body_scenario_is_allowed_analytically() {
        let scenario = scenario_of(&example_spec());
        assert!(
            analytic_backend_gap(&scenario).is_none(),
            "two-body must run under the analytic backend"
        );
    }

    #[test]
    fn zonal_gravity_is_allowed_analytically() {
        let mut spec = example_spec();
        spec["scenario"]["perturbations"] =
            json!([{ "type": "zonal_gravity", "body": "earth", "degree": 4 }]);
        let scenario = scenario_of(&spec);
        assert!(
            analytic_backend_gap(&scenario).is_none(),
            "zonal gravity needs no ephemeris and must be allowed analytically"
        );
    }

    #[test]
    fn nbody_needs_full_backend() {
        let mut spec = example_spec();
        spec["scenario"]["dynamics"] = json!({ "type": "n_body" });
        let scenario = scenario_of(&spec);
        let reason = analytic_backend_gap(&scenario).expect("n-body must require full backend");
        assert!(reason.contains("n-body"), "reason was: {reason}");
    }

    #[test]
    fn spherical_harmonics_and_drag_and_srp_need_full_backend() {
        for pert in [
            json!({ "type": "spherical_harmonics", "body": "earth", "degree": 8, "order": 8 }),
            json!({ "type": "drag", "body": "earth", "atmosphere_model": "nrlmsis21" }),
            json!({ "type": "srp", "body": "sun", "eclipse_model": "conical" }),
        ] {
            let mut spec = example_spec();
            spec["scenario"]["perturbations"] = json!([pert]);
            let scenario = scenario_of(&spec);
            assert!(
                analytic_backend_gap(&scenario).is_some(),
                "perturbation requiring real environment must be rejected analytically"
            );
        }
    }

    #[test]
    fn accepts_impulsive_maneuver_plan() {
        let mut spec = example_spec();
        spec["maneuvers"] = json!({
            "commands": [
                { "type": "impulsive", "epoch_s": 100.0, "delta_v_kms": [0.0, 0.01, 0.0] }
            ]
        });
        let dto: PropagationDto =
            serde_json::from_value(spec).expect("spec with impulsive burn should deserialize");
        let request =
            propagation_request_from_dto(dto).expect("impulsive plan should lower cleanly");
        assert!(!request.maneuver_plan().is_empty());
    }
}
