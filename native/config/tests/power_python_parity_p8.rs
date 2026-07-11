//! P8 cross-surface parity: the CONFIG-OP transport lowering
//! (`run_simulate_power` via `operations::power::run`) reproduces the
//! COMMITTED python-surface golden baseline on the SAME fixture.
//!
//! WHY THIS TEST EXISTS (the `comms_python_parity_c10.rs` mirror): the
//! plan P8 oracle "parity python vs CLI"
//! (`python/tests/api/power/test_golden.py::test_parity_python_vs_cli`)
//! needs a built `leibniz` binary plus a libcspice path via env vars
//! and is otherwise skipped. Without a fallback, the two transport
//! lowerings — python bindings (`modules/power/compute.rs`) and config
//! ops (`operations/power.rs`) — would each only ever be checked
//! against their own regenerated baselines on DIFFERENT fixtures, so a
//! systematic lowering divergence (pointing/fidelity defaults, the
//! default-time-span anchoring, the load-source lowering order, ...)
//! could pass every committed test. This test closes that gap
//! in-process: it rebuilds the `simulate-power` envelope from the
//! `case` block that `validation/baselines/power_p8_python_golden.json`
//! echoes (the exact example-20 configuration — the case block carries
//! the config-op spec blocks verbatim, including the exact f64
//! initial-state components the python fixture computed), runs it
//! through the pub config-op entry point against the REAL native SPICE
//! backend with the SAME kernel set the python conftest loads, and
//! asserts the stored bindings-path numbers within the artifact's own
//! tolerances.
//!
//! TOOLING FALLBACK, NOT TOOLING DEPENDENT: the libcspice shared
//! library is auto-discovered from the repo `.venv` (the same library
//! the python test suite already requires) or `LEIBNIZ_CSPICE`; the
//! kernels come from `data/kernels`. When either is missing the test
//! prints a skip note and returns (the documented tooling-policy
//! deferral) — wherever the python suite can run, this parity check
//! runs too.
//!
//! DOCUMENTED CROSS-SURFACE RESIDUE (soc family ONLY): the python
//! surface propagates through the unified `SimulationKernel`
//! (`run_simulation` — an INCREMENTAL trajectory lane advancing
//! node-to-node, `simulation/trajectory.rs`), while the config
//! analysis ops propagate through `PropagationService::propagate`
//! (one continuous adaptive dop853 pass). The two step sequences
//! differ at integrator roundoff: on this fixture the node states
//! diverge by at most ~1.2e-8 km (measured; the first differing node
//! is node 1 at ~1.9e-12 km). That 12 um residue is amplified ONLY
//! through the conical-penumbra flux samples (a single boundary
//! sample's shadow_fraction moves ~8e-10, feeding ~1.2e-7 W of array
//! power for one 30 s step, about 2.3e-12 of SoC), so the SoC-derived
//! numbers land ~2.2e-12 apart across surfaces — above the artifact's
//! 1e-12 SAME-SURFACE replay bound, far below every lowering-bug
//! scale. The SoC-derived comparisons (pinned `soc`, `min_soc`,
//! `dod_margin`, `battery_throughput_fec`) therefore use the
//! documented CROSS-SURFACE bound `CROSS_SURFACE_SOC_ABS = 1e-11`
//! (the measured residue x ~5; any real lowering divergence — a wrong
//! default, a unit slip, a mis-anchored span — sits ORDERS above it);
//! every other channel/metric holds the artifact tolerances verbatim.
//! The residue is a core dual-path artifact predating P8 (the C10
//! comms parity absorbs the same residue inside its 1e-6 dB / 1e-6 Hz
//! bounds); erasing it requires making the two propagation paths
//! bit-identical in core, out of P8 scope.
//!
//! FROZEN conventions under test: units power W / battery energy Wh /
//! voltage V / current A; SoC in [0,1] over FULL capacity; battery
//! current positive = CHARGING; absolute TDB `et` seconds everywhere;
//! the march is fully deterministic (no RNG).

use std::path::{Path, PathBuf};

use leibniz_config::{Backend, OutputOptions, OutputProjection, operations::power, registry};
use native_core::{
    environment::{bodies::BodyRegistry, spice::NativeSpiceBackend},
    runtime::context::Context,
};
use serde_json::{Value, json};

/// Tolerances of the committed python golden artifact (its `tolerances`
/// block — the FROZEN plan table).
const TIMES_ABS_S: f64 = 1e-9;
const POWER_ABS_W: f64 = 1e-9;
const VOLT_ABS_V: f64 = 1e-9;
const AMP_ABS_A: f64 = 1e-9;
const FRACTION_ABS: f64 = 1e-12;

/// Documented CROSS-SURFACE bound for the SoC-derived comparisons only
/// (see the module docs): the `SimulationKernel`-vs-`PropagationService`
/// integrator-roundoff residue reaches ~2.2e-12 of SoC through the
/// conical-penumbra flux samples on this fixture; 1e-11 bounds it with
/// ~5x headroom while staying orders below any real lowering
/// divergence. Every non-SoC comparison holds the artifact tolerances
/// verbatim.
const CROSS_SURFACE_SOC_ABS: f64 = 1e-11;

/// The pinned row columns and their per-channel absolute tolerances
/// (the artifact's `tolerances` mapping, except the documented
/// cross-surface soc bound; `shed` compares exact).
const CHANNEL_TOLERANCES: [(&str, f64); 9] = [
    ("t_et_s", TIMES_ABS_S),
    ("soc", CROSS_SURFACE_SOC_ABS),
    ("battery_v", VOLT_ABS_V),
    ("bus_v", VOLT_ABS_V),
    ("battery_i_a", AMP_ABS_A),
    ("array_p_w", POWER_ABS_W),
    ("load_p_w", POWER_ABS_W),
    ("shadow_fraction", FRACTION_ABS),
    ("incidence", FRACTION_ABS),
];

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

/// Rebuild the `simulate-power` spec from the `case` block echoed in
/// the committed python golden artifact — the rust twin of
/// `_parity_envelope` in `python/tests/api/power/test_golden.py`. The
/// case block carries the config-op spec blocks verbatim (the python
/// fixture echoes its exact f64 inputs; JSON round-trips shortest-repr
/// floats exactly), so the assembly is verbatim; `time_span_et_s` is
/// deliberately OMITTED on both surfaces (each defaults to the
/// propagated trajectory's absolute span).
fn spec_from_case(case: &Value) -> Value {
    for key in [
        "propagation",
        "power",
        "eclipse_model",
        "loads",
        "sample_step_s",
    ] {
        assert!(
            !case[key].is_null(),
            "the golden case block must carry '{key}'"
        );
    }
    json!({
        "propagation": case["propagation"],
        "power": case["power"],
        "eclipse_model": case["eclipse_model"],
        "loads": case["loads"],
        "sample_step_s": case["sample_step_s"]
    })
}

fn as_f64(value: &Value, what: &str) -> f64 {
    value
        .as_f64()
        .unwrap_or_else(|| panic!("'{what}' should be f64, got {value:?}"))
}

/// Assert a fresh value matches the stored python-surface number
/// within an absolute tolerance.
fn assert_close(got: f64, want: f64, tol: f64, what: &str) {
    let abs = (got - want).abs();
    assert!(
        abs <= tol,
        "{what}: config-op {got} vs python golden {want}, abs err {abs} above {tol} \
         — the two transport lowerings diverge on the shared fixture"
    );
}

/// MILESTONE KEY TEST (cross-surface parity fallback): the config-op
/// transport (`operations::power::run`, operation `simulate-power`)
/// reproduces the COMMITTED python-surface golden baseline
/// (`power_p8_python_golden.json`, the exact example-20 fixture) on
/// the same kernel set — pinned channel samples within the artifact's
/// tolerances (times 1e-9 s, powers 1e-9 W, volts 1e-9 V, amps
/// 1e-9 A, fractions 1e-12; the SoC family at the DOCUMENTED
/// cross-surface bound 1e-11 — see the module docs), shed flags /
/// counts / indices EXACT, and the P6 summary metrics within the same
/// bounds. Skips (with a printed note) only when libcspice or the
/// repo kernels are absent — the same precondition as the python
/// suite itself.
#[test]
fn config_op_matches_committed_python_baseline() {
    let baseline_path = repo_root().join("validation/baselines/power_p8_python_golden.json");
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
    let out = power::run("simulate-power", spec.clone(), ctx.clone(), Backend::Full)
        .unwrap_or_else(|e| panic!("simulate-power should run: {} at {:?}", e.message, e.path));
    let row_out = registry::dispatch_with_projection(
        "simulate-power",
        spec,
        ctx,
        Backend::Full,
        &OutputOptions::default(),
        OutputProjection::NdjsonRows,
    )
    .unwrap_or_else(|e| panic!("simulate-power rows should run: {} at {:?}", e.message, e.path));
    let rows = row_out.rows.as_deref().expect("simulate-power rows");

    // The fixture is electrical-tier; the sample grid is EXACT.
    assert_eq!(
        out.json["fidelity"],
        json!("electrical"),
        "fidelity diverges across surfaces"
    );
    let stored_count = baseline["sample_count"]
        .as_u64()
        .expect("stored sample_count") as usize;
    assert_eq!(
        rows.len(),
        stored_count,
        "sample count diverges across surfaces"
    );

    // Pinned channel samples; shed flags exact.
    let pinned = &baseline["pinned_samples"];
    let indices: Vec<usize> = pinned["indices"]
        .as_array()
        .expect("pinned indices")
        .iter()
        .map(|i| i.as_u64().expect("pinned index") as usize)
        .collect();
    let channels = &pinned["channels"];
    for (channel, tol) in CHANNEL_TOLERANCES {
        let stored = channels[channel]
            .as_array()
            .unwrap_or_else(|| panic!("stored pinned channel '{channel}' should be an array"));
        assert_eq!(stored.len(), indices.len(), "{channel} pin count");
        for (k, (&row_index, want)) in indices.iter().zip(stored).enumerate() {
            let got = as_f64(&rows[row_index][channel], channel);
            assert_close(
                got,
                as_f64(want, channel),
                tol,
                &format!("{channel}[pin {k}, row {row_index}]"),
            );
        }
    }
    let stored_shed = channels["shed"].as_array().expect("stored shed pins");
    for (k, (&row_index, want)) in indices.iter().zip(stored_shed).enumerate() {
        assert_eq!(
            &rows[row_index]["shed"], want,
            "shed[pin {k}, row {row_index}] diverges across surfaces"
        );
    }

    // Summary: the P6 metrics — counts/indices exact, floats within
    // their bounds.
    let summary = &out.json["summary"];
    let stored_summary = &baseline["summary"];
    assert_close(
        as_f64(&summary["min_soc"]["soc"], "min_soc.soc"),
        as_f64(&stored_summary["min_soc"], "stored min_soc"),
        CROSS_SURFACE_SOC_ABS,
        "min_soc",
    );
    assert_close(
        as_f64(&summary["min_soc"]["epoch_et_s"], "min_soc.epoch_et_s"),
        as_f64(&stored_summary["min_soc_epoch_et_s"], "stored min_soc epoch"),
        TIMES_ABS_S,
        "min_soc_epoch_et_s",
    );
    assert_eq!(
        summary["min_soc"]["sample_index"], stored_summary["min_soc_sample_index"],
        "min_soc sample index diverges across surfaces"
    );
    assert_close(
        as_f64(&summary["dod_margin"], "dod_margin"),
        as_f64(&stored_summary["dod_margin"], "stored dod_margin"),
        CROSS_SURFACE_SOC_ABS,
        "dod_margin",
    );
    assert_close(
        as_f64(&summary["battery_throughput_fec"], "fec"),
        as_f64(&stored_summary["battery_throughput_fec"], "stored fec"),
        CROSS_SURFACE_SOC_ABS,
        "battery_throughput_fec",
    );

    // Worst eclipse: the python surface flattens the op's nested block.
    let worst = &summary["worst_eclipse"];
    if stored_summary["worst_eclipse_duration_s"].is_null() {
        assert!(
            worst.is_null(),
            "python golden has no eclipse but the config op reports one"
        );
        assert_eq!(stored_summary["eclipse_count"], json!(0));
    } else {
        assert_eq!(
            worst["count"], stored_summary["eclipse_count"],
            "eclipse count diverges across surfaces"
        );
        for (op_key, stored_key, tol) in [
            ("worst_duration_s", "worst_eclipse_duration_s", TIMES_ABS_S),
            ("worst_depth", "worst_eclipse_depth", FRACTION_ABS),
            ("worst_start_et_s", "worst_eclipse_start_et_s", TIMES_ABS_S),
            ("worst_end_et_s", "worst_eclipse_end_et_s", TIMES_ABS_S),
        ] {
            assert_close(
                as_f64(&worst[op_key], op_key),
                as_f64(&stored_summary[stored_key], stored_key),
                tol,
                stored_key,
            );
        }
    }

    // Energy shares: FROZEN channel names in declaration order.
    let shares = summary["energy_shares"]
        .as_array()
        .expect("energy_shares array");
    let stored_shares = stored_summary["energy_shares"]
        .as_array()
        .expect("stored energy_shares array");
    assert_eq!(
        shares.len(),
        stored_shares.len(),
        "energy share count diverges across surfaces"
    );
    for (got, want) in shares.iter().zip(stored_shares) {
        assert_eq!(got["name"], want["name"], "energy share channel name");
        let name = want["name"].as_str().expect("share name");
        assert_close(
            as_f64(&got["energy_wh"], "energy_wh"),
            as_f64(&want["energy_wh"], "stored energy_wh"),
            POWER_ABS_W,
            &format!("energy_shares[{name}].energy_wh"),
        );
        assert_close(
            as_f64(&got["fraction"], "fraction"),
            as_f64(&want["fraction"], "stored fraction"),
            FRACTION_ABS,
            &format!("energy_shares[{name}].fraction"),
        );
    }

    // Shed events: grid-quantized epochs within the time tolerance.
    let events = summary["shed_events"].as_array().expect("shed_events");
    let stored_events = stored_summary["shed_events"]
        .as_array()
        .expect("stored shed_events");
    assert_eq!(
        events.len(),
        stored_events.len(),
        "shed event count diverges across surfaces"
    );
    for (k, (got, want)) in events.iter().zip(stored_events).enumerate() {
        assert_close(
            as_f64(&got["start_et_s"], "shed start"),
            as_f64(&want["start_et_s"], "stored shed start"),
            TIMES_ABS_S,
            &format!("shed_events[{k}].start_et_s"),
        );
        assert_close(
            as_f64(&got["end_et_s"], "shed end"),
            as_f64(&want["end_et_s"], "stored shed end"),
            TIMES_ABS_S,
            &format!("shed_events[{k}].end_et_s"),
        );
    }
}
