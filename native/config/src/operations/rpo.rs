//! Crate-internal RPO config fixture.
//!
//! RPO execution is embedded in the unified `simulate` operation. This module
//! keeps only the canonical RPO component spec fixture used by DTO and
//! unified-simulation tests.

use serde_json::{Value, json};

/// Canonical RPO component spec: a SMALL deterministic
/// hold-point case — a three-wheel chaser station-keeps 0.5 km behind the
/// target on the v-bar under LVLH-hold attitude with perfect navigation
/// and a PD loop (30 ticks at 2 s; runs well under a second). The M10
/// safety block declares one log-only 0.2 km spherical keep-out zone
/// (never violated from the 0.5 km hold point, so the run stays fully
/// analytic and the outcome is unchanged from M9).
pub fn example() -> Value {
    json!({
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
    })
}
