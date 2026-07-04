//! The `simulate-adcs` operation (owned by the adcs-config-transport
//! package): deserialize the envelope `spec` through the single frozen
//! schema in `dto/adcs.rs`, run the core closed-loop AOCS simulation
//! service, and shape the response via `output/adcs.rs`.
//!
//! NO backend-capability gap check is needed: `simulate-adcs` uses no
//! SPICE and no ephemeris — the truth orbit is analytic (Kepler or a
//! two-body base), and the sun/magnetic-field models are the analytic
//! fixed-sun and dipole models. The registry entry accordingly declares
//! `needs_spice: false` and the [`Context`] is unused.

use native_core::{
    adcs::AocsSimulationService,
    runtime::{context::Context, validation::Validatable},
};
use serde_json::{Value, json};

use crate::{
    dto::adcs::adcs_request_from_value,
    error::CliError,
    output::adcs::build_adcs_output,
    registry::{Backend, OperationOutput},
};

/// Run a `simulate-adcs` operation: lower the spec through the frozen
/// schema and execute the closed-loop AOCS simulation service (the request
/// re-validates inside `simulate`).
pub fn run(spec: Value, _ctx: Context<'_>, _backend: Backend) -> Result<OperationOutput, CliError> {
    let request = adcs_request_from_value(spec)?;
    let response =
        AocsSimulationService::simulate(request).map_err(|e| CliError::from(e).at("/spec"))?;
    build_adcs_output(response)
}

/// Validate a `simulate-adcs` spec without running the service: the
/// identical deserialize+lower chain, plus the core request validation
/// gate (`Validatable::validate`), result discarded.
pub fn validate(spec: Value) -> Result<(), CliError> {
    let request = adcs_request_from_value(spec)?;
    request
        .validate()
        .map(|_| ())
        .map_err(|e| CliError::from(e).at("/spec"))
}

/// Canonical example envelope for `simulate-adcs`: an attitude-only
/// three-wheel pointing case under gravity-gradient torque with perfect
/// navigation and an inertial-hold PD loop.
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "simulate-adcs",
        "spec": {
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
                "q0_bi": [1.0, 0.0, 0.0, 0.0],
                "omega0_b_rad_s": [0.01, -0.005, 0.02]
            },
            "truth": {
                "type": "attitude_only",
                "reference_orbit": {
                    "type": "kepler",
                    "mu_km3_s2": 398600.4418,
                    "r0_km": [7000.0, 0.0, 0.0],
                    "v0_km_s": [0.0, 7.546053, 0.0]
                }
            },
            "torques": [
                { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 }
            ],
            "environment": {},
            "fsw": {
                "control_dt_s": 1.0,
                "estimator": { "type": "perfect_nav" },
                "guidance": [
                    {
                        "start_s": 0.0,
                        "mode": { "type": "inertial_hold", "q_ri": [1.0, 0.0, 0.0, 0.0] }
                    }
                ],
                "controller": {
                    "type": "pd",
                    "kp_nm_per_rad": [0.02, 0.02, 0.016],
                    "kd_nms_per_rad": [0.4, 0.4, 0.32]
                }
            },
            "run": {
                "t_start_s": 0.0,
                "tick_count": 60,
                "seed": 42
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::environment::bodies::BodyRegistry;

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
        assert_eq!(first.json["operation"], "simulate-adcs");
        assert_eq!(first.json["seed"], 42);
        assert_eq!(first.json["tick_count"], 60);
        let rows = first.rows.as_ref().expect("run emits ndjson rows");
        assert_eq!(
            rows.len(),
            61,
            "tick_count + terminal row telemetry samples"
        );

        // Determinism: a second in-process run serializes byte-identically.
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

    /// NDJSON row contract: every optional telemetry channel that is
    /// PRESENT in the response (frozen empty-equals-absent convention)
    /// appears on each row — including per-wheel torque, which every
    /// wheel-bearing run records alongside per-wheel momentum.
    #[test]
    fn rows_carry_every_present_optional_channel_including_wheel_torque() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = native_core::runtime::context::Context::new(&spice, &bodies);
        let output = run(example_spec(), ctx, Backend::AnalyticOnly).expect("example run succeeds");

        // The JSON body carries a populated wheel_torque_nm channel...
        let wheel_count = output.json["telemetry"]["wheel_count"]
            .as_u64()
            .expect("wheel_count") as usize;
        assert_eq!(wheel_count, 3, "the example declares 3 wheels");
        assert!(
            !output.json["telemetry"]["wheel_torque_nm"]
                .as_array()
                .expect("wheel_torque_nm array")
                .is_empty(),
            "the example run records per-wheel torque",
        );

        // ...so every ndjson row must carry the channel too.
        let rows = output.rows.as_ref().expect("run emits ndjson rows");
        for (index, row) in rows.iter().enumerate() {
            for channel in [
                "torque_cmd",
                "torque_achieved",
                "wheel_momentum",
                "wheel_torque",
            ] {
                assert!(
                    row.get(channel).is_some(),
                    "row {index} is missing the present channel '{channel}'",
                );
            }
            assert_eq!(
                row["wheel_momentum"].as_array().expect("array").len(),
                wheel_count,
                "row {index}: wheel_momentum carries wheel_count values",
            );
            assert_eq!(
                row["wheel_torque"].as_array().expect("array").len(),
                wheel_count,
                "row {index}: wheel_torque carries wheel_count values",
            );
        }
    }

    /// Scripted-PD parity smoke: a scripted controller reproducing the
    /// native PD law (same gains, expressions over the frozen input
    /// vector) yields a bit-identical q_true channel.
    #[test]
    fn scripted_pd_controller_matches_native_pd_bit_for_bit() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();

        let pd_output = {
            let ctx = native_core::runtime::context::Context::new(&spice, &bodies);
            run(example_spec(), ctx, Backend::AnalyticOnly).expect("pd run succeeds")
        };

        let mut scripted_spec = example_spec();
        scripted_spec["fsw"]["controller"] = json!({
            "type": "scripted",
            "tau_x": "-(kp_x * y[4]) - kd_x * y[7]",
            "tau_y": "-(kp_y * y[5]) - kd_y * y[8]",
            "tau_z": "-(kp_z * y[6]) - kd_z * y[9]",
            "params": {
                "kp_x": 0.02, "kp_y": 0.02, "kp_z": 0.016,
                "kd_x": 0.4, "kd_y": 0.4, "kd_z": 0.32
            },
            "output": "body_torque"
        });
        let scripted_output = {
            let ctx = native_core::runtime::context::Context::new(&spice, &bodies);
            run(scripted_spec, ctx, Backend::AnalyticOnly).expect("scripted run succeeds")
        };

        assert_eq!(
            pd_output.json["telemetry"]["q_true_bi"],
            scripted_output.json["telemetry"]["q_true_bi"],
            "scripted PD must reproduce the native PD q_true channel bit-for-bit",
        );
        assert_eq!(
            pd_output.json["telemetry"]["omega_true_b_rad_s"],
            scripted_output.json["telemetry"]["omega_true_b_rad_s"],
            "scripted PD must reproduce the native PD omega_true channel bit-for-bit",
        );
    }
}
