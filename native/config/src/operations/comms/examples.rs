//! Canonical comms operation examples.

use super::*;

pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "comms-link-budget" => Some(comms_link_budget_example()),
        "comms-contacts" => Some(comms_contacts_example()),
        "comms-schedule" => Some(comms_schedule_example()),
        _ => None,
    }
}

/// Canonical `comms-contacts` example: the C1 X-band LEO downlink searched
/// for RF-feasible contact windows over one DSS-14-like terminal. The 3 dB
/// closure threshold illustrates scheduling conservatism (contacts count
/// only where the margin clears 3 dB), and the explicit Earth-occlusion
/// extra constraint exercises the C2 constraint-DTO gap closure
/// end-to-end. The explicit `free_space_only` RF propagation block (C3)
/// spells out the default zero-atmosphere chain, and the C4
/// `tracking_limits` block gates each terminal's contact search on a
/// 250 kHz receiver Doppler tracking bound. The C9 `attitude` block is a
/// minimal two-sample inline telemetry channel (identity attitude,
/// `epoch_et_s` 0.0) exercising the attitude-driven pointing path
/// through the validate chain (and the `roundtrip_examples` auto-test).
/// Its `times_s` MUST cover the full propagation `t_eval_s` span
/// (0..5400 s): with no explicit `time_span_et_s` the run defaults the
/// link span to the trajectory span, and `ContactRequest::validate`
/// rejects any span not contained in the attitude time bounds (a test
/// pins this containment so the shipped example never fails at run
/// time).
pub(super) fn comms_contacts_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "comms-contacts",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            }],
            "spacecraft_comms": {
                "antennas": [{
                    "name": "hga",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "gaussian",
                        "peak_gain_dbi": 27.0,
                        "half_power_beamwidth_deg": 4.0
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "hga"
                }]
            },
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "rf_propagation": { "type": "free_space_only" },
            "tracking_limits": { "max_abs_doppler_hz": 250000.0 },
            "closure_threshold_db": 3.0,
            "extra_constraints": [{ "type": "occlusion", "bodies": ["earth"] }],
            "attitude": {
                "times_s": [0.0, 5400.0],
                "q_true_bi": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
                "epoch_et_s": 0.0
            },
            "sample_step_s": 60.0
        }
    })
}

/// Canonical `comms-link-budget` example: an X-band LEO downlink to a
/// DSS-14-like 34 m ground terminal, with the C3 `itu_analytic`
/// atmospheric RF propagation model (ITU reference water vapor plus a
/// light 5 mm/h rain) in the chain, and the C4 modem block — a 2 Msym/s
/// channel over the 4-rung DVB-S2 ladder (most-robust first) under
/// threshold-hysteresis ACM (up 3.0 dB, down 1.0 dB).
pub(super) fn comms_link_budget_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "comms-link-budget",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminal": {
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            },
            "spacecraft_comms": {
                "antennas": [{
                    "name": "hga",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "gaussian",
                        "peak_gain_dbi": 27.0,
                        "half_power_beamwidth_deg": 4.0
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "hga"
                }]
            },
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "rf_propagation": {
                "type": "itu_analytic",
                "water_vapor_density_g_m3": 7.5,
                "rain_rate_mm_h": 5.0,
                "rain_exceedance_percent": 0.01,
                "rain_height_km": 4.0,
                "rain_polarization": "circular"
            },
            "modem": {
                "symbol_rate_hz": 2.0e6,
                "modcods": [
                    "dvbs2-qpsk-1/2",
                    "dvbs2-qpsk-3/4",
                    "dvbs2-8psk-3/4",
                    "dvbs2-16apsk-3/4"
                ],
                "acm": {
                    "type": "threshold_hysteresis",
                    "up_threshold_db": 3.0,
                    "down_threshold_db": -1.0
                }
            },
            "sample_step_s": 60.0
        }
    })
}

/// Canonical `comms-schedule` example (C8):/// Canonical `comms-schedule` example (C8): a two-spacecraft
/// constellation contending for one DSS-14-like terminal with a single
/// antenna, 120 s / 60 s setup/teardown gaps, and a 120 s trimming
/// floor; sat-a (priority 2.0) wins contested opportunities over sat-b
/// (priority 1.0) under the deterministic greedy priority scheduler.
/// The two spacecraft share the scenario content (the required shared
/// central body) and differ only in initial state — sat-b flies the
/// same circular LEO a quarter orbit ahead.
pub(super) fn comms_schedule_example() -> Value {
    let spacecraft_comms = json!({
        "antennas": [{
            "name": "hga",
            "boresight_b": [0.0, 0.0, 1.0],
            "reference_b": [1.0, 0.0, 0.0],
            "pattern": {
                "type": "gaussian",
                "peak_gain_dbi": 27.0,
                "half_power_beamwidth_deg": 4.0
            },
            "polarization": "rhcp"
        }],
        "transmitters": [{
            "name": "x-tx",
            "frequency_hz": 8.425e9,
            "rf_power_w": 20.0,
            "line_loss_db": 1.5,
            "antenna": "hga"
        }]
    });
    // sat-b: identical scenario/options blocks, phase-shifted initial
    // state (same circular orbit, a quarter orbit ahead).
    let mut propagation_b = crate::operations::analysis::leo_propagation_block();
    propagation_b["initial_state"]["layout"]["position_km"] = json!([0.0, 6678.0, 0.0]);
    propagation_b["initial_state"]["layout"]["velocity_kms"] = json!([-7.72585, 0.0, 0.0]);
    json!({
        "schema_version": "1",
        "operation": "comms-schedule",
        "spec": {
            "spacecraft": [
                {
                    "id": "sat-a",
                    "priority": 2.0,
                    "propagation": crate::operations::analysis::leo_propagation_block(),
                    "comms": spacecraft_comms
                },
                {
                    "id": "sat-b",
                    "priority": 1.0,
                    "propagation": propagation_b,
                    "comms": spacecraft_comms
                }
            ],
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }],
                "antenna_count": 1,
                "setup_s": 120.0,
                "teardown_s": 60.0
            }],
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "closure_threshold_db": 3.0,
            "sample_step_s": 60.0,
            "trim_min_contact_s": 120.0
        }
    })
}
