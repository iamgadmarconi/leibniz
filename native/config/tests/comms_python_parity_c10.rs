//! C10 cross-surface parity: the CONFIG-OP transport lowering
//! (`run_comms_link_budget`) reproduces the COMMITTED python-surface
//! golden baseline on the SAME fixture.
//!
//! WHY THIS TEST EXISTS: the plan C10 oracle "parity python vs CLI"
//! (`python/tests/api/comms/test_golden.py::test_parity_python_vs_cli`)
//! needs a built `leibniz` binary plus a libcspice path via env vars
//! and is otherwise skipped. Without a fallback, the two transport
//! lowerings — python bindings (`modules/comms/compute.rs`) and config
//! ops (`operations/comms.rs`) — would each only ever be checked
//! against their own regenerated baselines on DIFFERENT fixtures, so a
//! systematic lowering divergence (rf_propagation defaults, epoch_et
//! time-span anchoring, the central-mu Doppler-rate term, ...) could
//! pass every committed test. This test closes that gap in-process: it
//! rebuilds the `comms-link-budget` envelope from the `case` block that
//! `validation/baselines/comms_c10_python_golden.json` echoes (the
//! exact example-13 configuration), runs it through the pub config-op
//! entry point against the REAL native SPICE backend with the SAME
//! kernel set the python conftest loads, and asserts the stored
//! bindings-path numbers within the artifact's own tolerances.
//!
//! TOOLING FALLBACK, NOT TOOLING DEPENDENT: the libcspice shared
//! library is auto-discovered from the repo `.venv` (the same library
//! the python test suite already requires) or `LEIBNIZ_CSPICE`; the
//! kernels come from `data/kernels`. When either is missing the test
//! prints a skip note and returns (the documented tooling-policy
//! deferral) — wherever the python suite can run, this parity check
//! runs too.
//!
//! FROZEN conventions under test: absolute TDB `et` seconds
//! everywhere; `margin_db = achieved - required`; Doppler
//! `f_rx = f_tx * (1 - range_rate/c)` with positive range rate =
//! opening; the pipeline is fully deterministic (no RNG).

use std::path::{Path, PathBuf};

use leibniz_config::{
    Backend, OutputOptions, OutputProjection, dispatch, dispatch_with_projection,
};
use native_core::{
    environment::{bodies::BodyRegistry, spice::NativeSpiceBackend},
    runtime::context::Context,
};
use serde_json::{Value, json};

/// Tolerances of the committed python golden artifact (its `tolerances`
/// block): the parity comparison may not be looser than the baseline's
/// own replay bounds.
const TIMES_ABS_S: f64 = 1e-9;
const MARGIN_ABS_DB: f64 = 1e-6;
const DOPPLER_ABS_HZ: f64 = 1e-6;
const ELEVATION_ABS_RAD: f64 = 1e-9;
const MARGIN_SUMMARY_ABS_DB: f64 = 1e-6;

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The libcspice shared library: `LEIBNIZ_CSPICE` wins; otherwise the
/// spiceypy-vendored library inside the repo `.venv` (the same one the
/// python conftest discovers).
fn find_cspice() -> Option<PathBuf> {
    if let Ok(path) = std::env::var("LEIBNIZ_CSPICE") {
        let path = PathBuf::from(path);
        if path.is_file() {
            return Some(path);
        }
    }
    let lib_dir = repo_root().join(".venv/lib");
    for python_dir in std::fs::read_dir(&lib_dir).ok()?.flatten() {
        let utils = python_dir.path().join("site-packages/spiceypy/utils");
        let Ok(entries) = std::fs::read_dir(&utils) else {
            continue;
        };
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().to_string();
            if name.starts_with("libcspice.") || name == "cspice.dll" {
                return Some(entry.path());
            }
        }
    }
    None
}

/// The exact kernel set the python conftest loads (basename patterns
/// `*.tls`, `*.tpc`, `de440s.bsp`, `*.bpc`, sorted per pattern) — the
/// python golden was generated under this set, so parity must replay
/// it, not the CLI's full standard manifest.
fn conftest_kernel_paths(kernel_dir: &Path) -> Vec<PathBuf> {
    let mut paths = Vec::new();
    for matcher in [
        (|name: &str| name.ends_with(".tls")) as fn(&str) -> bool,
        |name| name.ends_with(".tpc"),
        |name| name == "de440s.bsp",
        |name| name.ends_with(".bpc"),
    ] {
        let mut matched: Vec<PathBuf> = std::fs::read_dir(kernel_dir)
            .map(|entries| {
                entries
                    .flatten()
                    .map(|e| e.path())
                    .filter(|p| p.file_name().is_some_and(|n| matcher(&n.to_string_lossy())))
                    .collect()
            })
            .unwrap_or_default();
        matched.sort();
        paths.extend(matched);
    }
    paths
}

/// Rebuild the `comms-link-budget` spec from the `case` block echoed in
/// the committed python golden artifact — the rust twin of
/// `_parity_envelope` in `python/tests/api/comms/test_golden.py`.
fn spec_from_case(case: &Value) -> Value {
    let orbit = &case["orbit"];
    let r = orbit["orbit_radius_km"].as_f64().expect("orbit radius");
    let v = orbit["circular_speed_km_s"].as_f64().expect("orbit speed");
    let inc = orbit["inclination_deg"]
        .as_f64()
        .expect("inclination")
        .to_radians();
    let terminal = &case["ground_terminal"];
    let sc = &case["spacecraft_comms"];
    let rf = &case["rf_propagation"];
    let modem = &case["modem"];
    json!({
        "propagation": {
            "spacecraft": { "mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2 },
            "initial_state": {
                "time": { "type": "ephemeris_time", "epoch_et_s": case["epoch_et_s"] },
                "frame": { "name": "J2000", "semantics": "physical_cartesian" },
                "layout": {
                    "type": "translational",
                    "position_km": [r, 0.0, 0.0],
                    "velocity_kms": [0.0, v * inc.cos(), v * inc.sin()]
                }
            },
            "scenario": {
                "dynamics": { "type": "two_body" },
                "frame": "J2000",
                "epoch_et_s": case["epoch_et_s"],
                "central_body": "earth",
                "body_ids": ["earth"],
                "perturbations": []
            },
            "options": {
                "t_eval_s": {
                    "start": case["propagation"]["time_span_et_s"][0],
                    "stop": case["propagation"]["time_span_et_s"][1],
                    "num": case["propagation"]["num_points"]
                },
                "integrator": case["propagation"]["integrator"]
            }
        },
        "ground_terminal": {
            "station": {
                "id": terminal["station_id"],
                "lat_deg": terminal["lat_deg"],
                "lon_deg": terminal["lon_deg"],
                "alt_km": terminal["alt_km"],
                "min_elevation_deg": terminal["min_elevation_deg"],
                "body": terminal["body_name"],
                "body_radius_km": terminal["body_radius_km"]
            },
            "antennas": [{
                "name": terminal["antenna_name"],
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "parabolic",
                    "diameter_m": terminal["antenna_diameter_m"],
                    "aperture_efficiency": terminal["aperture_efficiency"]
                },
                "polarization": terminal["polarization"]
            }],
            "receivers": [{
                "name": terminal["receiver_name"],
                "antenna": terminal["antenna_name"],
                "noise": {
                    "type": "g_over_t",
                    "g_over_t_db_k": terminal["g_over_t_db_k"]
                },
                "line_loss_db": 0.0
            }]
        },
        "spacecraft_comms": {
            "antennas": [{
                "name": sc["antenna_name"],
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "parabolic",
                    "diameter_m": sc["dish_diameter_m"],
                    "aperture_efficiency": sc["aperture_efficiency"]
                },
                "polarization": sc["polarization"]
            }],
            "transmitters": [{
                "name": sc["transmitter_name"],
                "frequency_hz": sc["frequency_hz"],
                "rf_power_w": sc["rf_power_w"],
                "line_loss_db": sc["tx_line_loss_db"],
                "antenna": sc["antenna_name"]
            }]
        },
        "link": case["link"],
        "rf_propagation": {
            "type": "itu_analytic",
            "water_vapor_density_g_m3": rf["water_vapor_density_g_m3"],
            "rain_rate_mm_h": rf["rain_rate_mm_h"],
            "rain_exceedance_percent": rf["rain_exceedance_percent"],
            "rain_height_km": rf["rain_height_km"],
            "rain_polarization": rf["rain_polarization"]
        },
        "modem": {
            "symbol_rate_hz": modem["symbol_rate_hz"],
            "modcods": modem["modcods"],
            "acm": {
                "type": "threshold_hysteresis",
                "up_threshold_db": modem["acm"]["up_threshold_db"],
                "down_threshold_db": modem["acm"]["down_threshold_db"]
            }
        },
        "central_mu_km3_s2": case["central_mu_km3_s2"],
        "time_span_et_s": case["evaluation"]["time_span_et_s"],
        "sample_step_s": case["evaluation"]["sample_step_s"]
    })
}

/// Pull one f64 column out of the op rows.
fn column(rows: &[Value], key: &str) -> Vec<f64> {
    rows.iter()
        .map(|row| {
            row[key]
                .as_f64()
                .unwrap_or_else(|| panic!("row column '{key}' should be f64: {row}"))
        })
        .collect()
}

/// Assert a fresh column matches a stored baseline channel at the
/// stored stride, within an absolute tolerance.
fn assert_channel_close(fresh: &[f64], stored: &Value, stride: usize, tol: f64, channel: &str) {
    let stored: Vec<f64> = stored
        .as_array()
        .unwrap_or_else(|| panic!("stored channel '{channel}' should be an array"))
        .iter()
        .map(|v| v.as_f64().expect("stored value should be f64"))
        .collect();
    let subsampled: Vec<f64> = fresh.iter().step_by(stride).copied().collect();
    assert_eq!(
        subsampled.len(),
        stored.len(),
        "{channel}: subsample length mismatch (config-op {} vs python golden {})",
        subsampled.len(),
        stored.len()
    );
    for (i, (got, want)) in subsampled.iter().zip(&stored).enumerate() {
        let abs = (got - want).abs();
        assert!(
            abs <= tol,
            "{channel}[{i}]: config-op {got} vs python golden {want}, abs err {abs} above {tol} \
             — the two transport lowerings diverge on the shared fixture"
        );
    }
}

/// MILESTONE KEY TEST (cross-surface parity fallback): the config-op
/// transport (`run_comms_link_budget`) reproduces the COMMITTED
/// python-surface golden baseline (`comms_c10_python_golden.json`, the
/// exact example-13 fixture) on the same kernel set — series channels
/// at the stored stride within the artifact's own tolerances (times
/// 1e-9 s, margin 1e-6 dB, Doppler 1e-6 Hz, elevation 1e-9 rad),
/// summary counts EXACT, margin extrema within 1e-6 dB. Skips (with a
/// printed note) only when libcspice or the repo kernels are absent —
/// the same precondition as the python suite itself.
#[test]
fn config_op_reproduces_python_golden_on_shared_fixture() {
    let baseline_path = repo_root().join("validation/baselines/comms_c10_python_golden.json");
    let raw = std::fs::read_to_string(&baseline_path).unwrap_or_else(|e| {
        panic!(
            "committed python golden {} must exist: {e}",
            baseline_path.display()
        )
    });
    let baseline: Value = serde_json::from_str(&raw).expect("python golden should parse");

    // Tooling discovery (fallback semantics: skip loudly when absent).
    let Some(cspice) = find_cspice() else {
        println!(
            "SKIP: no libcspice found (.venv spiceypy or LEIBNIZ_CSPICE) — \
             python-vs-config-op parity deferred"
        );
        return;
    };
    let kernel_dir = repo_root().join("data/kernels");
    let kernels = conftest_kernel_paths(&kernel_dir);
    if kernels.is_empty() {
        println!(
            "SKIP: no kernels under {} — python-vs-config-op parity deferred",
            kernel_dir.display()
        );
        return;
    }
    let spice = match NativeSpiceBackend::new(&cspice) {
        Ok(backend) => backend,
        Err(e) => {
            println!(
                "SKIP: libcspice {} failed to load ({e}) — parity deferred",
                cspice.display()
            );
            return;
        }
    };
    for kernel in &kernels {
        spice
            .furnsh(&kernel.to_string_lossy())
            .unwrap_or_else(|e| panic!("kernel {} should load: {e}", kernel.display()));
    }

    // Dispatch the rebuilt envelope through the pub config-op entry
    // point (the same core services the bindings path calls, reached
    // through the OTHER transport lowering).
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let spec = spec_from_case(&baseline["case"]);
    let out = dispatch(
        "comms-link-budget",
        spec.clone(),
        ctx.clone(),
        Backend::Full,
        &OutputOptions::default(),
    )
    .unwrap_or_else(|e| {
        panic!(
            "comms-link-budget should run: {} at {:?}",
            e.message, e.path
        )
    });
    let row_output = dispatch_with_projection(
        "comms-link-budget",
        spec,
        ctx,
        Backend::Full,
        &OutputOptions::default(),
        OutputProjection::NdjsonRows,
    )
    .expect("link-budget row projection should run");
    let rows = row_output.rows.as_deref().expect("link budget rows");

    // Summary counts EXACT against the python golden summary.
    let stored_summary = &baseline["summary"];
    assert_eq!(
        out.json["sample_count"], stored_summary["sample_count"],
        "sample_count diverges across surfaces"
    );
    assert_eq!(
        out.json["visible_sample_count"], stored_summary["visible_sample_count"],
        "visible_sample_count diverges across surfaces"
    );
    assert_eq!(
        out.json["closed_sample_count"], stored_summary["closed_sample_count"],
        "closed_sample_count diverges across surfaces"
    );
    for key in ["min_margin_db", "max_margin_db"] {
        let got = out.json[key].as_f64().expect("margin summary");
        let want = stored_summary[key].as_f64().expect("stored margin summary");
        let abs = (got - want).abs();
        assert!(
            abs <= MARGIN_SUMMARY_ABS_DB,
            "{key}: config-op {got} vs python golden {want}, abs err {abs}"
        );
    }

    // Series channels at the stored stride, within the artifact's own
    // replay tolerances.
    let series = &baseline["series_subsample"];
    let stride = series["stride"].as_u64().expect("stride") as usize;
    assert_channel_close(
        &column(rows, "t_et_s"),
        &series["times_et_s"],
        stride,
        TIMES_ABS_S,
        "times_et_s",
    );
    assert_channel_close(
        &column(rows, "margin_db"),
        &series["margin_db"],
        stride,
        MARGIN_ABS_DB,
        "margin_db",
    );
    assert_channel_close(
        &column(rows, "doppler_hz"),
        &series["doppler_hz"],
        stride,
        DOPPLER_ABS_HZ,
        "doppler_hz",
    );
    assert_channel_close(
        &column(rows, "elevation_rad"),
        &series["elevation_rad"],
        stride,
        ELEVATION_ABS_RAD,
        "elevation_rad",
    );
}
