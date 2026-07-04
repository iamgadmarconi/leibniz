//! C10 golden end-to-end tests over the transport surface (config ops).
//!
//! OWNER: c10-rust-examples-golden. This file compiles as a separate
//! crate: only `pub` items of leibniz-config and native-core are
//! reachable. serde_json is allowed here (serde lives in native/config
//! by the frozen layering rule).
//!
//! The same physical case as the core golden file
//! (native/core/tests/comms_golden_c10.rs) — a circular equatorial LEO
//! over an equatorial X-band terminal with the DVB-S2 modem ladder,
//! threshold-hysteresis ACM, and the itu_analytic atmosphere — defined
//! as op envelopes for `comms-contacts`, `simulate-comms`, and
//! `comms-schedule` with a two-body `AnalysisPropagationDto`
//! propagation, dispatched through the pub run entry points
//! (`run_comms_contacts`, `run_simulate_comms`, and the `run`
//! dispatcher for `comms-schedule`).
//!
//! GOLDEN BASELINE: `validation/baselines/comms_c10_golden.json`
//! (committed artifact). Every produced `OperationOutput` top-level
//! json, row count, and pinned row must match the stored values within
//! the documented tolerances (each encoded in `tolerance_for_key`):
//! window/contact epochs abs 1e-6 s, dB columns abs 1e-9, bits abs
//! 1e-6, rates/utilizations abs 1e-9, counts and ids exact.
//!
//! DETERMINISTIC REPLAY: each op is dispatched twice in-process and the
//! serialized (canonical `serde_json::to_string`) rows and summary must
//! be IDENTICAL strings — the frozen bit-identical replay invariant
//! (the pipeline is deterministic by construction; no RNG is used).
//!
//! REGENERATION: run with `LEIBNIZ_REGEN_GOLDEN=1` to rewrite the JSON
//! baseline from the current run, e.g.
//!   LEIBNIZ_REGEN_GOLDEN=1 cargo test -p leibniz-config \
//!     --test comms_golden_c10
//! then inspect the diff and commit. The regen path uses std::env::var
//! plus std::fs::write and still exercises the full dispatch chain.
//!
//! SPICE mock: the in-crate cfg(test) idiom of
//! native/config/src/operations/comms.rs (identity frames) extended
//! with the comms_power_c7.rs sun arm — `spkezr` answers the sun query
//! (target NAIF "10", observer earth "399") with a fabricated fixed
//! state and every other translation with zeros (earth-to-earth hops).

use leibniz_config::{Backend, OperationOutput, operations::comms};
use native_core::{
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    runtime::{context::Context, errors::LeibnizResult},
};
use serde_json::{Value, json};

// ---------------------------------------------------------------------------
// SPICE mock (config cfg(test) idiom + the C7 sun arm)
// ---------------------------------------------------------------------------

/// Fabricated sun placement, km: order 1 au on the +x axis, so the
/// far (-x) arc of the equatorial orbit is eclipsed (cylindrical
/// shadow) — the simulate-comms power block sees real battery dynamics.
const SUN_POS_KM: [f64; 3] = [1.496e8, 0.0, 0.0];

/// Identity frames plus the fabricated sun ephemeris: ECEF equals J2000
/// (the station sits at its geodetic point on J2000 axes) and the sun
/// query returns a fixed state; every other spkezr query is an
/// earth-to-earth hop answered with zeros.
struct GoldenSpice;

impl SpiceBackend for GoldenSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
    }

    fn spkezr(
        &self,
        target: &str,
        _et: f64,
        frame: &str,
        _abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        if target == "10" && observer == "399" && frame == "J2000" {
            Ok([SUN_POS_KM[0], SUN_POS_KM[1], SUN_POS_KM[2], 0.0, 0.0, 0.0])
        } else {
            Ok([0.0; 6])
        }
    }
}

// ---------------------------------------------------------------------------
// Op envelopes (the physical case of the core golden file, as JSON)
// ---------------------------------------------------------------------------

/// Circular-orbit radius (km) and speed (km/s) of the two-body LEO used
/// by every envelope (the leo_propagation_block orbit, phase-shifted).
const ORBIT_R_KM: f64 = 6678.0;
const ORBIT_V_KM_S: f64 = 7.72585;

/// Earth mu, km^3/s^2 (explicit in the envelopes: the FROZEN C4
/// central-mu precedence — an explicit value wins).
const MU_KM3_S2: f64 = 398_600.441_8;

/// Orbit phases at t = 0, rad: sat-a crosses the station zenith at
/// about 302 s; sat-b trails by 0.12 rad (~104 s) so the two
/// 10-degree-mask passes over the single terminal overlap.
const SAT_A_THETA0_RAD: f64 = -0.35;
const SAT_B_THETA0_RAD: f64 = -0.47;

/// Two-body propagation block: the phase-shifted circular equatorial
/// LEO on a 60 s output grid over [0, 5400] s.
fn propagation_block(theta0_rad: f64) -> Value {
    let position_km = [
        ORBIT_R_KM * theta0_rad.cos(),
        ORBIT_R_KM * theta0_rad.sin(),
        0.0,
    ];
    let velocity_kms = [
        -ORBIT_V_KM_S * theta0_rad.sin(),
        ORBIT_V_KM_S * theta0_rad.cos(),
        0.0,
    ];
    json!({
        "spacecraft": { "mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2 },
        "initial_state": {
            "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
            "frame": { "name": "J2000", "semantics": "physical_cartesian" },
            "layout": {
                "type": "translational",
                "position_km": position_km,
                "velocity_kms": velocity_kms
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
            "t_eval_s": { "start": 0.0, "stop": 5400.0, "num": 91 },
            "integrator": {
                "method": "dop853", "order": 8, "rtol": 1e-9, "atol": 1e-9,
                "max_step": 60.0, "min_step": 1e-6, "max_steps": 100000
            }
        }
    })
}

/// The equatorial X-band terminal (10-degree mask, full RF chain, C8
/// capacity: 1 antenna, 60 s setup, 60 s teardown). Gaussian beamwidths
/// are the core fixture's 0.01 / 0.02 rad expressed in degrees (the DTO
/// boundary takes degrees).
fn ground_terminal_block() -> Value {
    json!({
        "station": {
            "id": "gs",
            "lat_deg": 0.0,
            "lon_deg": 0.0,
            "alt_km": 0.0,
            "min_elevation_deg": 10.0
        },
        "antennas": [{
            "name": "dish",
            "boresight_b": [0.0, 0.0, 1.0],
            "reference_b": [1.0, 0.0, 0.0],
            "pattern": {
                "type": "gaussian",
                "peak_gain_dbi": 60.0,
                "half_power_beamwidth_deg": 0.572_957_795_130_823_2
            },
            "polarization": "rhcp"
        }],
        "transmitters": [{
            "name": "gs-tx",
            "frequency_hz": 7.15e9,
            "rf_power_w": 100.0,
            "line_loss_db": 0.0,
            "antenna": "dish"
        }],
        "receivers": [{
            "name": "gs-rx",
            "antenna": "dish",
            "noise": { "type": "system_noise_temperature", "temp_k": 100.0 },
            "line_loss_db": 0.0
        }],
        "antenna_count": 1,
        "setup_s": 60.0,
        "teardown_s": 60.0
    })
}

/// The spacecraft X-band transmit chain (0.02 rad HPBW in degrees).
fn spacecraft_comms_block() -> Value {
    json!({
        "antennas": [{
            "name": "hga",
            "position_b": [0.0, 0.0, 1.0],
            "boresight_b": [0.0, 0.0, 1.0],
            "reference_b": [1.0, 0.0, 0.0],
            "pattern": {
                "type": "gaussian",
                "peak_gain_dbi": 40.0,
                "half_power_beamwidth_deg": 1.145_915_590_261_646_4
            },
            "polarization": "rhcp"
        }],
        "transmitters": [{
            "name": "sc-tx",
            "frequency_hz": 8.425e9,
            "rf_power_w": 20.0,
            "line_loss_db": 1.5,
            "antenna": "hga"
        }]
    })
}

fn link_block() -> Value {
    json!({
        "direction": "downlink",
        "transmitter": "sc-tx",
        "receiver": "gs-rx",
        "bit_rate_bps": 2.0e6,
        "required_ebn0_db": 4.4
    })
}

fn rf_propagation_block() -> Value {
    json!({
        "type": "itu_analytic",
        "water_vapor_density_g_m3": 7.5,
        "rain_rate_mm_h": 5.0,
        "rain_exceedance_percent": 0.01,
        "rain_height_km": 4.0,
        "rain_polarization": "circular"
    })
}

fn modem_block() -> Value {
    json!({
        "symbol_rate_hz": 5.0e6,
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
    })
}

/// `comms-contacts` spec: one pass of sat-a over the terminal.
fn comms_contacts_spec() -> Value {
    json!({
        "propagation": propagation_block(SAT_A_THETA0_RAD),
        "ground_terminals": [ground_terminal_block()],
        "spacecraft_comms": spacecraft_comms_block(),
        "link": link_block(),
        "rf_propagation": rf_propagation_block(),
        "modem": modem_block(),
        "central_mu_km3_s2": MU_KM3_S2,
        "closure_threshold_db": 0.0,
        "time_span_et_s": [0.0, 5400.0],
        "sample_step_s": 60.0
    })
}

/// `simulate-comms` spec: the same pass draining a 6e8 bit recorder
/// (half full) under explicit schedule intervals, a 0.96 overhead
/// efficiency, and the C7 power block.
fn simulate_comms_spec() -> Value {
    json!({
        "propagation": propagation_block(SAT_A_THETA0_RAD),
        "ground_terminal": ground_terminal_block(),
        "spacecraft_comms": spacecraft_comms_block(),
        "link": link_block(),
        "rf_propagation": rf_propagation_block(),
        "modem": modem_block(),
        "central_mu_km3_s2": MU_KM3_S2,
        "closure_threshold_db": 0.0,
        "generation": { "type": "constant_rate", "rate_bps": 5.0e5 },
        "recorder": { "capacity_bits": 6.0e8, "initial_fill_bits": 3.0e8 },
        "power": {
            "solar_array": {
                "area_m2": 2.0,
                "cell_efficiency": 0.25,
                "pointing": { "type": "sun_tracking" }
            },
            "battery": {
                "capacity_wh": 200.0,
                "depth_of_discharge_limit": 0.6,
                "charge_efficiency": 1.0,
                "discharge_efficiency": 1.0
            },
            "loads": {
                "base_load_w": 300.0,
                "transmit_loads": [
                    { "transmitter": "sc-tx", "transmit_load_w": 500.0 }
                ]
            }
        },
        "time_span_et_s": [0.0, 5400.0],
        "sample_step_s": 60.0,
        "overhead_efficiency": 0.96,
        "schedule": [[120.0, 300.0], [420.0, 5400.0]]
    })
}

/// `comms-schedule` spec: sat-a (priority 2.0) and the staggered sat-b
/// (priority 1.0) contending for the single-antenna terminal.
fn comms_schedule_spec() -> Value {
    json!({
        "spacecraft": [
            {
                "id": "sat-a",
                "priority": 2.0,
                "propagation": propagation_block(SAT_A_THETA0_RAD),
                "comms": spacecraft_comms_block()
            },
            {
                "id": "sat-b",
                "priority": 1.0,
                "propagation": propagation_block(SAT_B_THETA0_RAD),
                "comms": spacecraft_comms_block()
            }
        ],
        "ground_terminals": [ground_terminal_block()],
        "link": link_block(),
        "rf_propagation": rf_propagation_block(),
        "modem": modem_block(),
        "central_mu_km3_s2": MU_KM3_S2,
        "closure_threshold_db": 0.0,
        "time_span_et_s": [0.0, 5400.0],
        "sample_step_s": 60.0
    })
}

// ---------------------------------------------------------------------------
// Dispatch + canonical serialization
// ---------------------------------------------------------------------------

/// Dispatch one op through the pub run entry points against the golden
/// mock backend and the default solar-system registry (earth and sun
/// present for the power precompute).
fn dispatch(operation: &str, spec: Value) -> OperationOutput {
    let spice = GoldenSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    match operation {
        "comms-contacts" => comms::run_comms_contacts(spec, ctx, Backend::Full),
        "simulate-comms" => comms::run_simulate_comms(spec, ctx, Backend::Full),
        // comms-schedule routes through the pub dispatcher.
        other => comms::run(other, spec, ctx, Backend::Full),
    }
    .unwrap_or_else(|e| panic!("{operation} should run: {} at {:?}", e.message, e.path))
}

/// Canonical string form of an output: the compact top-level json plus
/// every row, one per line (serde_json's deterministic key order).
fn canonical_string(out: &OperationOutput) -> String {
    let mut s = serde_json::to_string(&out.json).expect("json should serialize");
    for row in out.rows.as_deref().unwrap_or(&[]) {
        s.push('\n');
        s.push_str(&serde_json::to_string(row).expect("row should serialize"));
    }
    s
}

// ---------------------------------------------------------------------------
// Tolerance-aware JSON comparison
// ---------------------------------------------------------------------------

/// Absolute tolerance for a numeric leaf, keyed by its JSON key name
/// (the documented tolerance table): epochs/durations 1e-6 s, dB and Hz
/// columns 1e-9, bit volumes 1e-6, everything else (rates, fractions,
/// utilizations, watts, radians) 1e-9.
///
/// RATE columns also end in `_s` (`range_rate_km_s`, `doppler_rate_hz_s`
/// carry a PER-SECOND denominator, not an epoch), so they are exempted
/// from the epoch/duration branch FIRST — otherwise the documented 1e-9
/// regression lock on the two Doppler-critical columns would silently
/// weaken to 1e-6.
fn tolerance_for_key(key: &str) -> f64 {
    let is_bits = key.contains("bits");
    let is_rate = key.ends_with("_km_s") || key.ends_with("_hz_s");
    let is_epoch_or_duration = !is_rate
        && (key.ends_with("_et_s") || key.ends_with("_epoch_et") || key.ends_with("_s"));
    if is_bits || is_epoch_or_duration {
        1e-6
    } else {
        // dB / Hz / rate columns and every other float leaf.
        1e-9
    }
}

/// The documented tolerance table maps keys correctly: rate columns
/// (per-second denominators) hold the tight 1e-9 lock even though their
/// names end in `_s`; epochs/durations get 1e-6 s; bit volumes 1e-6; dB
/// columns 1e-9. Guards the strength of the golden regression lock
/// itself (the file-header and VALIDATION_MATRIX C10 row both state
/// rates are locked at 1e-9).
#[test]
fn tolerance_table_keeps_rate_columns_at_the_tight_lock() {
    // Rate columns present in the pinned baseline rows.
    assert_eq!(tolerance_for_key("range_rate_km_s"), 1e-9);
    assert_eq!(tolerance_for_key("doppler_rate_hz_s"), 1e-9);
    // Epoch and duration columns present in the baseline.
    assert_eq!(tolerance_for_key("t_et_s"), 1e-6);
    assert_eq!(tolerance_for_key("start_epoch_et_s"), 1e-6);
    assert_eq!(tolerance_for_key("duration_s"), 1e-6);
    assert_eq!(tolerance_for_key("busy_s"), 1e-6);
    // Bit volumes and dB/Hz columns.
    assert_eq!(tolerance_for_key("scheduled_volume_bits"), 1e-6);
    assert_eq!(tolerance_for_key("margin_db"), 1e-9);
    assert_eq!(tolerance_for_key("doppler_hz"), 1e-9);
    assert_eq!(tolerance_for_key("utilization"), 1e-9);
}

/// Recursively assert `got` matches `expected`: objects/arrays by
/// shape, strings/bools/integers exactly, floats within the documented
/// per-key absolute tolerance (`key` names the nearest enclosing object
/// key; `path` carries the full location for the failure message).
fn assert_json_close(got: &Value, expected: &Value, key: &str, path: &str) {
    match (got, expected) {
        (Value::Object(g), Value::Object(e)) => {
            let g_keys: Vec<&String> = g.keys().collect();
            let e_keys: Vec<&String> = e.keys().collect();
            assert_eq!(g_keys, e_keys, "object keys at {path}");
            for (k, ev) in e {
                assert_json_close(&g[k], ev, k, &format!("{path}/{k}"));
            }
        }
        (Value::Array(g), Value::Array(e)) => {
            assert_eq!(g.len(), e.len(), "array length at {path}");
            for (i, (gv, ev)) in g.iter().zip(e).enumerate() {
                assert_json_close(gv, ev, key, &format!("{path}/{i}"));
            }
        }
        (Value::Number(g), Value::Number(e)) => {
            // Integers (counts, indices) compare exactly.
            if let (Some(gi), Some(ei)) = (g.as_i64(), e.as_i64()) {
                assert_eq!(gi, ei, "integer at {path}");
                return;
            }
            let gf = g.as_f64().expect("number should be f64");
            let ef = e.as_f64().expect("number should be f64");
            let tol = tolerance_for_key(key);
            assert!(
                (gf - ef).abs() <= tol,
                "float at {path} (key '{key}'): got {gf}, golden {ef}, \
                 |diff| {} above tolerance {tol}",
                (gf - ef).abs()
            );
        }
        _ => assert_eq!(got, expected, "value at {path}"),
    }
}

// ---------------------------------------------------------------------------
// Baseline artifact I/O
// ---------------------------------------------------------------------------

fn baseline_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../validation/baselines/comms_c10_golden.json")
}

/// Pinned row indices for one op: first, second, quarter, half, last —
/// stored WITH the rows so the checker replays the exact positions.
fn pinned_indices(row_count: usize) -> Vec<usize> {
    let mut indices = vec![0, 1, row_count / 4, row_count / 2, row_count - 1];
    indices.sort_unstable();
    indices.dedup();
    indices
}

/// The golden block recorded for one op: top-level json, row count, and
/// the pinned rows (index + full row).
fn op_block(out: &OperationOutput) -> Value {
    let rows = out.rows.as_deref().unwrap_or(&[]);
    let pinned: Vec<Value> = pinned_indices(rows.len())
        .into_iter()
        .map(|i| json!({ "index": i, "row": rows[i] }))
        .collect();
    json!({
        "summary": out.json,
        "row_count": rows.len(),
        "pinned_rows": pinned
    })
}

/// Assert one op output against its stored golden block.
fn assert_op_matches(out: &OperationOutput, stored: &Value, op: &str) {
    let rows = out.rows.as_deref().unwrap_or(&[]);
    assert_json_close(
        &out.json,
        &stored["summary"],
        "summary",
        &format!("{op}/summary"),
    );
    let stored_count = stored["row_count"].as_u64().expect("row_count") as usize;
    assert_eq!(rows.len(), stored_count, "{op} row count");
    for pinned in stored["pinned_rows"].as_array().expect("pinned_rows") {
        let index = pinned["index"].as_u64().expect("pinned index") as usize;
        assert_json_close(
            &rows[index],
            &pinned["row"],
            "row",
            &format!("{op}/rows/{index}"),
        );
    }
}

// ---------------------------------------------------------------------------
// MILESTONE KEY TEST
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: the three comms op envelopes dispatch through
/// the pub run entry points and (i) replay canonical-string identically
/// across two dispatches (deterministic by construction — no RNG), and
/// (ii) match the committed golden baseline
/// `validation/baselines/comms_c10_golden.json` within the documented
/// tolerances (epochs 1e-6 s, dB 1e-9, bits 1e-6, counts/ids exact).
/// `LEIBNIZ_REGEN_GOLDEN=1` rewrites the baseline from the current run.
#[test]
fn config_ops_golden_matches_committed_baseline() {
    type SpecFn = fn() -> Value;
    let ops: [(&str, SpecFn); 3] = [
        ("comms-contacts", comms_contacts_spec),
        ("simulate-comms", simulate_comms_spec),
        ("comms-schedule", comms_schedule_spec),
    ];

    // Dispatch every op twice: the replay invariant first.
    let mut outputs: Vec<(&str, OperationOutput)> = Vec::new();
    for (op, spec_fn) in ops {
        let first = dispatch(op, spec_fn());
        let second = dispatch(op, spec_fn());
        assert_eq!(
            canonical_string(&first),
            canonical_string(&second),
            "{op}: two dispatches must replay canonical-string identically"
        );
        outputs.push((op, first));
    }

    // Regeneration path: rewrite the committed baseline from this run.
    if std::env::var("LEIBNIZ_REGEN_GOLDEN").as_deref() == Ok("1") {
        let config_ops: serde_json::Map<String, Value> = outputs
            .iter()
            .map(|(op, out)| (op.replace('-', "_"), op_block(out)))
            .collect();
        let artifact = json!({
            "meta": {
                "description": "C10 golden baseline for the comms transport surface: \
                    a circular equatorial LEO (r 6678 km, phase -0.35 rad; the \
                    comms-schedule case adds a second spacecraft at phase -0.47 rad) \
                    over an equatorial X-band terminal (10 deg mask, 60 dBi ground / \
                    40 dBi spacecraft Gaussian chains), DVB-S2 4-rung modem ladder \
                    under threshold-hysteresis ACM, itu_analytic atmosphere, and — \
                    for simulate-comms — a 6e8 bit recorder, constant 5e5 bit/s \
                    generation, explicit schedule intervals, 0.96 overhead \
                    efficiency, and a sun-tracking power subsystem under a \
                    fabricated fixed sun at [1.496e8, 0, 0] km (identity Earth \
                    rotation; ECEF equals J2000).",
                "generated": "2026-07-03",
                "generator": "native/config/tests/comms_golden_c10.rs \
                    (LEIBNIZ_REGEN_GOLDEN=1)",
                "status": "pending-external-comparison",
                "external_comparison_note": "STK/GMAT cross-checks could not run in \
                    this environment; these Leibniz-side numbers are stored for \
                    later external comparison (the ADCS M12 policy analog). The \
                    values ARE regression-locked: any drift beyond the tolerances \
                    is a defect until an intended physics change regenerates them.",
                "tolerances": {
                    "epoch_abs_s": 1e-6,
                    "db_abs": 1e-9,
                    "bits_abs": 1e-6,
                    "other_float_abs": 1e-9,
                    "counts_and_ids": "exact"
                },
                "reproduction": {
                    "backend": "identity-rotation SPICE mock with a fabricated sun \
                        state (see the test file header); BodyRegistry::default_solar_system",
                    "envelopes": {
                        "comms-contacts": { "schema_version": "1", "operation": "comms-contacts", "spec": comms_contacts_spec() },
                        "simulate-comms": { "schema_version": "1", "operation": "simulate-comms", "spec": simulate_comms_spec() },
                        "comms-schedule": { "schema_version": "1", "operation": "comms-schedule", "spec": comms_schedule_spec() }
                    }
                }
            },
            "config_ops": config_ops
        });
        let pretty = serde_json::to_string_pretty(&artifact).expect("artifact should serialize");
        std::fs::write(baseline_path(), pretty + "\n").expect("baseline should write");
        println!(
            "regenerated golden baseline at {}",
            baseline_path().display()
        );
        // Fall through: the fresh baseline must round-trip against the
        // very outputs that produced it.
    }

    // Golden comparison against the committed baseline.
    let raw = std::fs::read_to_string(baseline_path()).unwrap_or_else(|e| {
        panic!(
            "golden baseline {} should exist (regenerate with LEIBNIZ_REGEN_GOLDEN=1): {e}",
            baseline_path().display()
        )
    });
    let baseline: Value = serde_json::from_str(&raw).expect("baseline should parse");
    assert_eq!(
        baseline["meta"]["status"], "pending-external-comparison",
        "the baseline meta must record the external-comparison deferral"
    );
    for (op, out) in &outputs {
        let stored = &baseline["config_ops"][op.replace('-', "_")];
        assert!(
            stored.is_object(),
            "baseline must carry a config_ops block for {op}"
        );
        assert_op_matches(out, stored, op);
    }

    // Cross-surface sanity: the three ops agree on the case geometry —
    // one RF-feasible pass for sat-a, a scheduled sat-a contact, and a
    // rejected sat-b opportunity (ids exact).
    let contacts = &outputs[0].1;
    assert_eq!(contacts.json["operation"], json!("comms-contacts"));
    let simulate = &outputs[1].1;
    assert_eq!(simulate.json["pass_count"], json!(1));
    let schedule = &outputs[2].1;
    assert_eq!(schedule.json["scheduled_count"], json!(1));
    assert_eq!(schedule.json["rejected_count"], json!(1));
    let schedule_rows = schedule.rows.as_deref().expect("schedule rows");
    assert_eq!(schedule_rows[0]["kind"], json!("scheduled_contact"));
    assert_eq!(schedule_rows[0]["spacecraft_id"], json!("sat-a"));
    assert_eq!(schedule_rows[1]["kind"], json!("rejected_opportunity"));
    assert_eq!(schedule_rows[1]["spacecraft_id"], json!("sat-b"));
    assert_eq!(schedule_rows[1]["reason"], json!("no_free_antenna"));
}
