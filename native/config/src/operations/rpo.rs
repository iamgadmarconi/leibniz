//! The `simulate-rpo` operation (owned by the rpo-config-transport
//! package): deserialize the envelope `spec` through the single frozen
//! schema in `dto/rpo.rs`, run the core closed-loop RPO simulation
//! service, and shape the response via `output/rpo.rs`.
//!
//! M10 extends the spec with OPTIONAL `safety` (keep-out zones, approach
//! corridors, closing-rate envelopes, range crossings, passive-abort
//! screening), `docking` (chaser port plus capture criteria), and
//! `burn_model` (`impulsive` / `rcs_finite`) blocks, plus the
//! `noisy_range_bearing` navigation variant; every M9 spec still lowers
//! identically (empty safety, no docking, impulsive burns, truth nav).
//!
//! NO backend-capability gap check is needed: `simulate-rpo` uses no
//! SPICE and no ephemeris — the target orbit is analytic Kepler, chaser
//! truth is the coupled two-body 6DOF base, and the sun/magnetic-field
//! models are analytic. The registry entry accordingly declares
//! `needs_spice: false` and the [`Context`] is unused.

use native_core::{
    dynamics::rpo::RpoSimulationService,
    runtime::{context::Context, validation::Validatable},
};
use serde_json::{Value, json};

use crate::{
    dto::rpo::rpo_request_from_value,
    error::CliError,
    output::rpo::build_rpo_output,
    registry::{Backend, OperationOutput},
};

/// Run a `simulate-rpo` operation: lower the spec through the frozen
/// schema and execute the closed-loop RPO simulation service (the request
/// re-validates inside `simulate`).
pub fn run(spec: Value, _ctx: Context<'_>, _backend: Backend) -> Result<OperationOutput, CliError> {
    let request = rpo_request_from_value(spec)?;
    let response =
        RpoSimulationService::simulate(request).map_err(|e| CliError::from(e).at("/spec"))?;
    build_rpo_output(response)
}

/// Validate a `simulate-rpo` spec without running the service: the
/// identical deserialize+lower chain, plus the core request validation
/// gate (`Validatable::validate`), result discarded.
pub fn validate(spec: Value) -> Result<(), CliError> {
    let request = rpo_request_from_value(spec)?;
    request
        .validate()
        .map(|_| ())
        .map_err(|e| CliError::from(e).at("/spec"))
}

/// Canonical example envelope for `simulate-rpo`: a SMALL deterministic
/// hold-point case — a three-wheel chaser station-keeps 0.5 km behind the
/// target on the v-bar under LVLH-hold attitude with perfect navigation
/// and a PD loop (30 ticks at 2 s; runs well under a second). The M10
/// safety block declares one log-only 0.2 km spherical keep-out zone
/// (never violated from the 0.5 km hold point, so the run stays fully
/// analytic and the outcome is unchanged from M9).
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "simulate-rpo",
        "spec": {
            "target": {
                "mu_km3_s2": 398600.4418,
                "r0_km": [7000.0, 0.0, 0.0],
                "v0_km_s": [0.0, 7.546053, 0.0],
                "attitude": { "type": "lvlh_hold" }
            },
            "chaser": {
                "spacecraft": {
                    "mass_kg": 500.0,
                    "area_m2": 10.0,
                    "cd": 2.2,
                    "cr": 1.2,
                    "attitude": {
                        "mass_properties": {
                            "inertia_b_kg_m2": [
                                [10.0, 0.0, 0.0],
                                [0.0, 10.0, 0.0],
                                [0.0, 0.0, 8.0]
                            ],
                            "com_offset_b_m": [0.0, 0.0, 0.0]
                        },
                        "reaction_wheels": [
                            {
                                "name": "rw-x",
                                "spin_axis_b": [1.0, 0.0, 0.0],
                                "max_torque_nm": 0.2,
                                "max_momentum_nms": 50.0,
                                "rotor_inertia_kg_m2": 0.05
                            },
                            {
                                "name": "rw-y",
                                "spin_axis_b": [0.0, 1.0, 0.0],
                                "max_torque_nm": 0.2,
                                "max_momentum_nms": 50.0,
                                "rotor_inertia_kg_m2": 0.05
                            },
                            {
                                "name": "rw-z",
                                "spin_axis_b": [0.0, 0.0, 1.0],
                                "max_torque_nm": 0.2,
                                "max_momentum_nms": 50.0,
                                "rotor_inertia_kg_m2": 0.05
                            }
                        ]
                    }
                },
                "initial_state": {
                    "r0_lvlh_km": [0.0, -0.5, 0.0],
                    "v0_lvlh_km_s": [0.0, 0.0, 0.0],
                    "q0_bi": [1.0, 0.0, 0.0, 0.0],
                    "omega0_b_rad_s": [0.0, 0.0, 0.0]
                },
                "torques": [
                    { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 }
                ],
                "environment": {},
                "fsw": {
                    "control_dt_s": 2.0,
                    "estimator": { "type": "perfect_nav" },
                    "controller": {
                        "type": "pd",
                        "kp_nm_per_rad": [0.02, 0.02, 0.016],
                        "kd_nms_per_rad": [0.4, 0.4, 0.32]
                    }
                }
            },
            "phases": [
                {
                    "name": "vbar-hold",
                    "translational": {
                        "type": "hold_point",
                        "position_lvlh_km": [0.0, -0.5, 0.0],
                        "correction_period_s": 600.0
                    },
                    "attitude": { "type": "lvlh_hold" },
                    "exit": [
                        { "type": "elapsed_in_phase", "duration_s": 60.0 }
                    ]
                }
            ],
            "navigation": { "type": "truth" },
            "safety": {
                "conditions": [
                    {
                        "type": "keep_out_zone",
                        "shape": { "type": "sphere", "radius_km": 0.2 },
                        "policy": "log"
                    }
                ]
            },
            "run": {
                "t_start_s": 0.0,
                "tick_count": 30,
                "seed": 7
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::environment::bodies::BodyRegistry;
    use serde_json::json;

    use super::*;

    /// Analytic backend stand-in: identity frames, zero ephemeris (the
    /// operation consults neither).
    struct NullSpice;

    impl native_core::environment::spice::SpiceBackend for NullSpice {
        fn load_kernels(&self) -> native_core::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> native_core::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> native_core::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn example_spec() -> Value {
        example()["spec"].clone()
    }

    #[test]
    fn validate_accepts_the_example_spec() {
        validate(example_spec()).expect("the canonical example spec validates");
    }

    #[test]
    fn run_produces_rows_and_ok_json_deterministically() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();

        let run_once = || {
            let ctx = native_core::runtime::context::Context::new(&spice, &bodies);
            run(example_spec(), ctx, Backend::AnalyticOnly).expect("example run succeeds")
        };

        let first = run_once();
        assert_eq!(first.json["ok"], true);
        assert_eq!(first.json["operation"], "simulate-rpo");
        assert_eq!(first.json["seed"], 7);

        // Outcome present, total delta-v finite and non-negative.
        let outcome = first.json["outcome"]
            .as_str()
            .expect("outcome is a snake_case string");
        assert!(
            ["sequence_complete", "span_complete", "aborted"].contains(&outcome),
            "unexpected outcome '{outcome}'",
        );
        let total_dv = first.json["total_dv_km_s"]
            .as_f64()
            .expect("total_dv_km_s is a number");
        assert!(
            total_dv.is_finite() && total_dv >= 0.0,
            "total_dv_km_s must be finite non-negative, got {total_dv}",
        );

        // Burn ledger self-consistency: each dv_mag equals the norm of the
        // inertial delta-v within 1e-12.
        let burns = first.json["burns"].as_array().expect("burns array");
        for (index, burn) in burns.iter().enumerate() {
            let dv_i: Vec<f64> = burn["dv_inertial_km_s"]
                .as_array()
                .expect("dv_inertial_km_s array")
                .iter()
                .map(|v| v.as_f64().expect("component"))
                .collect();
            let mag = burn["dv_mag_km_s"].as_f64().expect("dv_mag_km_s");
            let norm = (dv_i[0] * dv_i[0] + dv_i[1] * dv_i[1] + dv_i[2] * dv_i[2]).sqrt();
            assert!(
                (mag - norm).abs() <= 1e-12,
                "burn {index}: dv_mag {mag} != |dv_inertial| {norm}",
            );
        }

        // Rows: tick_count + 1 samples with the frozen keys; row 0 anchors
        // the grid at t_start.
        let rows = first.rows.as_ref().expect("run emits ndjson rows");
        assert_eq!(
            rows.len(),
            31,
            "tick_count + terminal row telemetry samples"
        );
        assert_eq!(rows[0]["i"], 0);
        assert_eq!(rows[0]["t_s"], 0.0);
        for (index, row) in rows.iter().enumerate() {
            for key in [
                "i",
                "t_s",
                "position_lvlh_km",
                "velocity_lvlh_km_s",
                "range_km",
                "range_rate_km_s",
                "phase_index",
            ] {
                assert!(
                    row.get(key).is_some(),
                    "row {index} is missing the frozen key '{key}'",
                );
            }
        }

        // Determinism: a second in-process run serializes byte-identically
        // (bit-exact determinism through the transport surface).
        let second = run_once();
        assert_eq!(
            serde_json::to_string(&first.json).expect("serialize first"),
            serde_json::to_string(&second.json).expect("serialize second"),
            "repeated runs must produce byte-identical JSON bodies",
        );
        assert_eq!(
            serde_json::to_string(&first.rows).expect("serialize first rows"),
            serde_json::to_string(&second.rows).expect("serialize second rows"),
            "repeated runs must produce byte-identical rows",
        );
    }

    #[test]
    fn validate_rejects_unknown_and_malformed() {
        // Unknown top-level key (deny_unknown_fields).
        let mut spec = example_spec();
        spec["unexpected_key"] = json!(1.0);
        let err = validate(spec).expect_err("unknown top-level key must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);

        // Missing chaser.spacecraft.attitude: rejected with a JSON pointer
        // rooted at /spec.
        let mut spec = example_spec();
        spec["chaser"]["spacecraft"]
            .as_object_mut()
            .expect("spacecraft object")
            .remove("attitude");
        let err = validate(spec).expect_err("missing chaser attitude must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        let path = err.path.as_deref().expect("error carries a path");
        assert!(
            path.starts_with("/spec"),
            "path must be rooted at /spec, got {path}",
        );

        // A phase with an EMPTY exit list is accepted by the core sequencer
        // (the phase then never exits on its own; timeout/abort ends the
        // run) — the transport mirrors that rule.
        let mut spec = example_spec();
        spec["phases"][0]["exit"] = json!([]);
        validate(spec).expect("a phase with no exit rules validates");
    }
}
