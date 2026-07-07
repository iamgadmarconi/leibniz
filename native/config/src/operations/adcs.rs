//! Crate-internal ADCS config fixture.
//!
//! ADCS execution is embedded in the unified `simulate` operation. This module
//! keeps only the canonical embedded ADCS component spec fixture used by DTO and
//! unified-simulation tests.
//!
//! The embedded ADCS component spec is FSW-only: `{environment, fsw, run}`.
//! Truth models (reference orbit / coupled two-body base, torques, truth-side
//! magnetic field) are LANE properties and travel on the parent spacecraft's
//! `dynamics` block, not on the component spec.

use serde_json::{Value, json};

/// Canonical embedded ADCS component spec: a three-wheel pointing case with
/// perfect navigation and an inertial-hold PD loop. The parent lane supplies
/// truth (an attitude-only reference orbit with gravity-gradient torque) via its
/// `dynamics` block; the parent object supplies the attitude hardware.
pub fn example() -> Value {
    json!({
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
            "tick_count": 60,
            "seed": 42
        }
    })
}

/// Canonical attitude hardware block for the embedded ADCS example: three
/// reaction wheels on the body axes. Used by the assess-payload envelope (which
/// composes the sibling spacecraft/initial_state/dynamics blocks) and by
/// unified-simulation fixtures.
pub fn example_spacecraft() -> Value {
    json!({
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
    })
}

/// Canonical attitude-only initial state for the embedded ADCS example:
/// identity attitude with a small body rate, no translational state (the
/// reference-orbit lane dynamics supply the translational context).
pub fn example_initial_state() -> Value {
    json!({
        "q0_bi": [1.0, 0.0, 0.0, 0.0],
        "omega0_b_rad_s": [0.01, -0.005, 0.02]
    })
}

/// Canonical attitude-only lane dynamics for the embedded ADCS example: an
/// analytic Kepler reference orbit plus a gravity-gradient torque source.
pub fn example_dynamics() -> Value {
    json!({
        "model": {
            "type": "reference_orbit",
            "orbit": {
                "type": "kepler",
                "mu_km3_s2": 398600.4418,
                "r0_km": [7000.0, 0.0, 0.0],
                "v0_km_s": [0.0, 7.546053, 0.0]
            }
        },
        "torques": [
            { "type": "gravity_gradient", "mu_km3_s2": 398600.4418 }
        ]
    })
}
