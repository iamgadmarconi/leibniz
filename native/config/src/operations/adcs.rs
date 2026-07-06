//! Crate-internal ADCS config fixture.
//!
//! ADCS execution is embedded in the unified `simulate` operation. This module
//! keeps only the canonical ADCS component spec fixture used by DTO and
//! unified-simulation tests.

use serde_json::{Value, json};

/// Canonical ADCS component spec: an attitude-only three-wheel pointing case
/// under gravity-gradient torque with perfect navigation and an inertial-hold
/// PD loop.
pub fn example() -> Value {
    json!({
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
    })
}
