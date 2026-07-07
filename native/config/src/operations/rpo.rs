//! Crate-internal RPO config fixture.
//!
//! RPO execution is embedded in the unified `simulate` operation. This module
//! keeps only the canonical embedded RPO component spec fixture used by DTO
//! and unified-simulation tests.
//!
//! The embedded RPO component spec is FSW, guidance, and safety ONLY:
//! `{target, chaser: {environment, fsw}, phases, ...M10 blocks..., run}`. The
//! chaser spacecraft hardware and its absolute coupled rigid-body initial
//! state live on the parent `simulate.spacecraft[]` object, and the chaser
//! truth models (coupled two-body base, disturbance torques, truth-side
//! magnetic field, mass carriage) are LANE properties on the parent object's
//! `dynamics` block.

#[cfg(test)]
use serde_json::{Value, json};

/// Canonical embedded RPO component spec: a SMALL deterministic hold-point
/// case — a three-wheel chaser station-keeps 0.5 km behind the target on the
/// v-bar under LVLH-hold attitude with perfect navigation and a PD loop
/// (30 ticks at 2 s; runs well under a second). The M10 safety block
/// declares one log-only 0.2 km spherical keep-out zone (never violated
/// from the 0.5 km hold point, so the run stays fully analytic and the
/// outcome is unchanged from M9).
///
/// The target is the `rpo-target` object in the parent unified simulation
/// spec; the parent chaser object supplies hardware, initial state, and lane
/// dynamics (see `operations::simulate` fixtures).
#[cfg(test)]
pub fn example() -> Value {
    json!({
        "target": {
            "object_id": "rpo-target",
            "mu_km3_s2": 398600.4418,
            "attitude": { "type": "lvlh_hold" }
        },
        "chaser": {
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
            "tick_count": 30,
            "seed": 7
        }
    })
}
