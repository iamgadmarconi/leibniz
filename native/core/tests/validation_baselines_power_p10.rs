//! P10 power baseline regression guards (OWNER: p10-external-baselines).
//!
//! External comparison tools (STK Solar Panel / Power analysis, GMAT or
//! Basilisk-class power models) cannot run in this environment, so this
//! file computes and FREEZES Leibniz-side power baselines for the two
//! documented LEO eclipse scenarios and guards them with native
//! regression tests against the CSV artifacts in
//! `validation/baselines/leibniz_power/`:
//!
//! - `leo_eclipse_energy_soc.csv` — the EnergyBalance tier (the exact
//!   bit-frozen C7 Wh math) over a two-orbit circular equatorial LEO
//!   with a fixed sun and cylindrical eclipse;
//! - `leo_eclipse_electrical.csv` — the Electrical tier (IV-curve
//!   array, equivalent-circuit battery, DirectEnergyTransfer EPS bus)
//!   over the same orbit/sun/span/step.
//!
//! Both scenarios march through the PUBLIC `PowerSimulationService`
//! (`power/simulation/service.rs`) with the fabricated-fixed-sun SPICE
//! stub and a closed-form circular-orbit `StateProvider` fixture (the
//! per-file idioms of `native/core/tests/power_simulation_service_p6.rs`),
//! so every input is trivially reproducible in an STK/GMAT-class tool:
//! the sun is FIXED at `[1.495978707e8, 0, 0]` km from Earth in J2000
//! (1 au on +x) and the orbit is exactly circular with the textbook
//! `mu = 398600.4418 km^3/s^2` — deliberately NOT the body-catalog
//! value, so external tools can reproduce it exactly. Only the eclipse
//! geometry consumes the Leibniz registry Earth radius (6378.137 km,
//! echoed in the README).
//!
//! REGENERATION MODE: `LEIBNIZ_WRITE_BASELINES=1 cargo test -p
//! native-core --test validation_baselines_power_p10` rewrites the CSVs
//! (creating the directory) and passes. The `generated:` header stamp
//! defaults to the frozen FIRST-generation date (byte-identical
//! artifact when physics is unchanged); when regenerating after an
//! INTENDED behavior change, additionally set
//! `LEIBNIZ_BASELINE_GENERATED_DATE=YYYY-MM-DD` so the artifact carries
//! its true generation date. Otherwise the stored CSVs are
//! parsed and compared against a fresh run within 1e-9 absolute per
//! column. The power march is fully deterministic (no RNG anywhere), so
//! same-environment reruns are bit-identical and any tolerance failure
//! signals a real behavior change; cross-platform, the tolerance
//! absorbs libm ulp differences.
//!
//! FROZEN conventions: power W, battery energy Wh, capacity Ah, voltage
//! V, current A, temperature K; SoC in [0, 1] over FULL capacity with
//! usable floor `1 - depth_of_discharge_limit`; battery current
//! positive = CHARGING; time is TDB seconds past J2000 (et); ZOH march
//! with decisions at step START; cylindrical shadow; ideal sun-tracking
//! incidence exactly 1.
//!
//! This file compiles as a separate crate: only `pub` items of
//! native-core are reachable.

use std::{fs, path::PathBuf, sync::Arc};

use native_core::{
    analysis::{access::StateProvider, power::PowerTelemetry},
    environment::{
        bodies::BodyRegistry, eclipse::EclipseModel, frames::Frame, spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::power::{
        ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing,
        SolarArraySpec,
    },
    power::{PowerSimulationRequest, PowerSimulationService},
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Frozen shared constants
// ---------------------------------------------------------------------------

/// Nominal Earth gravitational parameter, km^3/s^2 (frozen; deliberately
/// the plan's textbook value, NOT the body-catalog value, so external
/// tools can reproduce the orbit exactly).
const MU_KM3_S2: f64 = 398600.4418;
/// Circular equatorial orbit radius, km.
const R_ORBIT_KM: f64 = 7000.0;
/// Fabricated FIXED sun position relative to Earth, J2000 km (1 au on
/// the +x axis) — the trivially reproducible external-comparison sun.
const SUN_POS_KM: [f64; 3] = [1.495978707e8, 0.0, 0.0];
/// March span, absolute TDB et seconds past J2000: two orbits
/// (period about 5828.5 s) plus margin.
const START_ET_S: f64 = 0.0;
const END_ET_S: f64 = 11_700.0;
/// March step, seconds.
const STEP_S: f64 = 30.0;
/// Grid sample count: floor((end - start) / step) + 1 = 391.
const SAMPLE_COUNT: usize = 391;
/// FIRST-generation stamp: the default `generated:` date written into
/// the CSV headers, fixed so regeneration of UNCHANGED physics produces
/// a byte-identical artifact. Regenerating after an INTENDED behavior
/// change must set [`GENERATED_STAMP_ENV`] to the actual regeneration
/// date so the artifact never carries false provenance (the README
/// instructs external reproducers to trust the header metadata).
const FIRST_GENERATED: &str = "2026-07-11";
/// Env override for the header generation stamp (used together with
/// `LEIBNIZ_WRITE_BASELINES=1` when regenerating after an intended
/// physics change).
const GENERATED_STAMP_ENV: &str = "LEIBNIZ_BASELINE_GENERATED_DATE";

/// The `generated:` header stamp: the [`GENERATED_STAMP_ENV`] override
/// when set, else the frozen [`FIRST_GENERATED`] first-generation date.
fn generated_stamp() -> String {
    stamp_or_first_generation(std::env::var(GENERATED_STAMP_ENV).ok())
}

/// Pure core of [`generated_stamp`] (env read separated so the
/// override/default policy is directly unit-testable without touching
/// process environment, which is unsafe to mutate under the parallel
/// test harness).
fn stamp_or_first_generation(override_value: Option<String>) -> String {
    override_value.unwrap_or_else(|| FIRST_GENERATED.to_string())
}

/// Frozen legacy subsystem scalars shared by both scenarios.
const ARRAY_AREA_M2: f64 = 4.0;
const CELL_EFFICIENCY: f64 = 0.3;
const BATTERY_CAPACITY_WH: f64 = 420.0;
const DOD_LIMIT: f64 = 0.8;
const CHARGE_EFFICIENCY: f64 = 0.95;
const DISCHARGE_EFFICIENCY: f64 = 0.92;
const BASE_LOAD_W: f64 = 150.0;
/// Frozen P-B electrical parameters (echoed in the README table).
const HARNESS_EFFICIENCY: f64 = 0.96;
const INITIAL_SOC_ELECTRICAL: f64 = 0.65;
/// Pack ohmic resistance, ohm: `r_cell * series / parallel`
/// = 0.05 * 8 / 4 (the P1 `BatteryPackModel::r_int_ohm` single home,
/// restated here for the stored-artifact voc reconstruction gate).
const R_PACK_OHM: f64 = 0.05 * 8.0 / 4.0;
/// Pack open-circuit-voltage span, V: the frozen voc(soc) table
/// endpoints times the series count (3.0 * 8 .. 4.1 * 8).
const PACK_VOC_MIN_V: f64 = 24.0;
const PACK_VOC_MAX_V: f64 = 32.8;

/// Orbit rate `W = sqrt(mu / R^3)`, rad/s (~1.0780e-3; period ~5828.5 s).
fn orbit_rate_rad_s() -> f64 {
    (MU_KM3_S2 / R_ORBIT_KM.powi(3)).sqrt()
}

/// Registry Earth radius, km (the value the eclipse geometry consumes;
/// echoed into the README for external reproducers).
fn earth_radius_km() -> f64 {
    BodyRegistry::default_solar_system()
        .get("earth")
        .expect("earth exists in the default catalog")
        .radius_km
}

// ---------------------------------------------------------------------------
// Artifact plumbing (the M12 helper idioms, verbatim)
// ---------------------------------------------------------------------------

fn baseline_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../validation/baselines/leibniz_power")
}

/// Regeneration mode: `LEIBNIZ_WRITE_BASELINES=1` rewrites the artifacts.
fn write_mode() -> bool {
    std::env::var("LEIBNIZ_WRITE_BASELINES").is_ok_and(|value| value == "1")
}

/// Render `# `-prefixed header comment lines plus `{:.17e}`-formatted,
/// comma-separated data rows (exact f64 round-trip).
fn render_csv(header_lines: &[String], rows: &[Vec<f64>]) -> String {
    let mut out = String::new();
    for line in header_lines {
        out.push_str("# ");
        out.push_str(line);
        out.push('\n');
    }
    for row in rows {
        let rendered: Vec<String> = row.iter().map(|value| format!("{value:.17e}")).collect();
        out.push_str(&rendered.join(","));
        out.push('\n');
    }
    out
}

fn write_baseline(file_name: &str, header_lines: &[String], rows: &[Vec<f64>]) {
    let dir = baseline_dir();
    fs::create_dir_all(&dir).expect("baseline directory should be creatable");
    let path = dir.join(file_name);
    fs::write(&path, render_csv(header_lines, rows))
        .unwrap_or_else(|error| panic!("writing {} should succeed: {error}", path.display()));
}

/// Parse a stored baseline CSV: skip `#` comment lines, split on commas,
/// parse every field as f64.
fn read_baseline(file_name: &str) -> Vec<Vec<f64>> {
    let path = baseline_dir().join(file_name);
    let text = fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "stored baseline {} must exist and be readable (regenerate with \
             LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test \
             validation_baselines_power_p10): {error}",
            path.display(),
        )
    });
    text.lines()
        .filter(|line| !line.trim().is_empty() && !line.trim_start().starts_with('#'))
        .enumerate()
        .map(|(index, line)| {
            line.split(',')
                .map(|field| {
                    field.trim().parse::<f64>().unwrap_or_else(|error| {
                        panic!(
                            "{file_name} data row {index}: field {field:?} must \
                             parse as f64: {error}",
                        )
                    })
                })
                .collect()
        })
        .collect()
}

/// Row-by-row regression comparison: exact row alignment by sample index,
/// every column within `tol` absolute.
fn assert_rows_match(file_name: &str, stored: &[Vec<f64>], fresh: &[Vec<f64>], tol: f64) {
    assert_eq!(
        stored.len(),
        fresh.len(),
        "{file_name}: stored row count must equal the fresh run's row count",
    );
    for (index, (stored_row, fresh_row)) in stored.iter().zip(fresh).enumerate() {
        assert_eq!(
            stored_row.len(),
            fresh_row.len(),
            "{file_name} row {index}: column count",
        );
        for (column, (stored_value, fresh_value)) in stored_row.iter().zip(fresh_row).enumerate() {
            assert!(
                (stored_value - fresh_value).abs() <= tol,
                "{file_name} row {index} column {column}: stored {stored_value} \
                 vs fresh {fresh_value} exceeds the frozen {tol:e} regression \
                 gate (same-environment reruns are bit-identical, so this is a \
                 real behavior change)",
            );
        }
    }
}

// ---------------------------------------------------------------------------
// SpiceBackend stub (the P6 idiom: fabricated fixed sun state)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose `spkezr` answers ONLY the sun query (target NAIF
/// `"10"`, observer earth `"399"`, frame `"J2000"`) with the fabricated
/// fixed [`SUN_POS_KM`] and zero velocity.
struct SunSpice;

impl SpiceBackend for SunSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
            .with(SpiceCapability::EphemerisStates)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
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
            unimplemented!("unexpected spkezr query: target {target} observer {observer}")
        }
    }
}

// ---------------------------------------------------------------------------
// StateProvider fixture (coded against the trait, the P6 idiom)
// ---------------------------------------------------------------------------

/// Closed-form circular equatorial LEO: at epoch `t` the craft sits at
/// orbit angle `theta = W t` from +x (the sun line), so it starts fully
/// sunlit and sweeps through the cylindrical Earth shadow once per
/// orbit.
struct CircularLeoProvider;

impl StateProvider for CircularLeoProvider {
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let w = orbit_rate_rad_s();
        let (sin_theta, cos_theta) = (w * epoch_et).sin_cos();
        let v = R_ORBIT_KM * w;
        Ok([
            R_ORBIT_KM * cos_theta,
            R_ORBIT_KM * sin_theta,
            0.0,
            -v * sin_theta,
            v * cos_theta,
            0.0,
        ])
    }
    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 1.0e6)
    }
}

// ---------------------------------------------------------------------------
// Subsystem fixtures (every number frozen, echoed in the README)
// ---------------------------------------------------------------------------

/// Scenario P-A subsystem: the EnergyBalance tier (default fidelity,
/// default `initial_soc = 1.0`).
fn energy_subsystem() -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(
            ARRAY_AREA_M2,
            CELL_EFFICIENCY,
            SolarArrayPointing::SunTracking,
        )
        .expect("solar array spec"),
        BatterySpec::new(
            BATTERY_CAPACITY_WH,
            DOD_LIMIT,
            CHARGE_EFFICIENCY,
            DISCHARGE_EFFICIENCY,
        )
        .expect("battery spec"),
        LoadSpec::new(BASE_LOAD_W, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
}

/// Scenario P-B electrical block (frozen datasheet numbers).
fn electrical_spec() -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        SolarCellSpecFixture::build(),
        ArrayCircuitSpec::new(20, 30).expect("array circuit spec"),
        Some(ArrayThermalSpec::new(0.90, 1.62, 210.0, 9000.0).expect("array thermal spec")),
        BatteryCellSpec::new(
            vec![(0.0, 3.0), (0.5, 3.6), (1.0, 4.1)],
            0.05,
            3.0,
            Some(0.99),
        )
        .expect("battery cell spec"),
        BatteryPackSpec::new(8, 4).expect("battery pack spec"),
        EpsSpec::new(EpsTopology::DirectEnergyTransfer, HARNESS_EFFICIENCY, 0.90)
            .expect("eps spec"),
    )
    .expect("electrical spec")
}

/// Tiny namespace for the frozen P-B solar-cell datasheet so the eight
/// positional literals sit in one labeled place.
struct SolarCellSpecFixture;

impl SolarCellSpecFixture {
    /// `voc 2.70 V, isc 0.52 A, vmp 2.41 V, imp 0.50 A, g_ref 1361
    /// W/m^2, t_ref 301.15 K, alpha_isc 0.0004 A/K, beta_voc -0.0062
    /// V/K` (triple-junction-class cell, README table).
    fn build() -> native_core::mission::power::SolarCellSpec {
        native_core::mission::power::SolarCellSpec::new(
            2.70, 0.52, 2.41, 0.50, 1361.0, 301.15, 0.0004, -0.0062,
        )
        .expect("solar cell spec")
    }
}

/// Scenario P-B subsystem: the Electrical tier (DET topology) over the
/// same legacy scalars, `initial_soc = 0.65`.
fn electrical_subsystem() -> PowerSubsystem {
    energy_subsystem()
        .with_electrical(electrical_spec())
        .expect("with_electrical")
        .with_initial_soc(INITIAL_SOC_ELECTRICAL)
        .expect("with_initial_soc")
}

/// The shared request over the frozen orbit/sun/span/step; base load
/// only (`loads: None` — the service defaults to a single Base channel
/// at the subsystem base load).
fn baseline_request(power: PowerSubsystem) -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(CircularLeoProvider),
        central_body: "earth".to_string(),
        time_span: (START_ET_S, END_ET_S),
        step_s: STEP_S,
        power: Some(power),
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: None,
    }
}

/// Run the public service against the default registry + sun stub.
fn simulate(request: PowerSimulationRequest) -> PowerTelemetry {
    let spice = SunSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    PowerSimulationService::simulate(request, ctx)
        .expect("baseline power simulation succeeds")
        .telemetry
}

// ---------------------------------------------------------------------------
// SCENARIO P-A — leo_eclipse_energy_soc (EnergyBalance tier)
// ---------------------------------------------------------------------------

const ENERGY_FILE: &str = "leo_eclipse_energy_soc.csv";
const ENERGY_COLUMNS: usize = 5;

/// One fresh P-A run: rows `t_s, soc, array_p_w, load_p_w,
/// shadow_fraction` at every sample.
fn energy_rows() -> Vec<Vec<f64>> {
    let telemetry = simulate(baseline_request(energy_subsystem()));
    assert_eq!(telemetry.times_s.len(), SAMPLE_COUNT, "grid sample count");
    (0..SAMPLE_COUNT)
        .map(|i| {
            vec![
                telemetry.times_s[i],
                telemetry.soc[i],
                telemetry.array_p_w[i],
                telemetry.load_p_w[i],
                telemetry.shadow_fraction[i],
            ]
        })
        .collect()
}

fn energy_header(stamp: &str) -> Vec<String> {
    vec![
        "scenario: leo_eclipse_energy_soc (Leibniz power baseline, P10; EnergyBalance tier)".to_string(),
        format!("generated: {stamp} (LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_power_p10)"),
        "columns: t_s,soc,array_p_w,load_p_w,shadow_fraction (t TDB et seconds past J2000; soc in [0,1] over FULL capacity; powers W)".to_string(),
        "sampling: every sample, t = 0, 30, ..., 11700 s (391 points, ~2 orbits)".to_string(),
        "sun: FIXED at [1.495978707e8, 0, 0] km from Earth in J2000 (1 au on +x); cylindrical eclipse; Earth radius 6378.137 km (registry)".to_string(),
        "reproduction: see validation/baselines/leibniz_power/README.md".to_string(),
    ]
}

#[test]
fn leo_eclipse_energy_soc_baseline_matches_stored_artifact() {
    let fresh = energy_rows();
    if write_mode() {
        write_baseline(ENERGY_FILE, &energy_header(&generated_stamp()), &fresh);
        return;
    }
    let stored = read_baseline(ENERGY_FILE);
    assert_rows_match(ENERGY_FILE, &stored, &fresh, 1.0e-9);
}

// ---------------------------------------------------------------------------
// SCENARIO P-B — leo_eclipse_electrical (Electrical tier, DET topology)
// ---------------------------------------------------------------------------

const ELECTRICAL_FILE: &str = "leo_eclipse_electrical.csv";
const ELECTRICAL_COLUMNS: usize = 9;

/// One fresh P-B run: rows `t_s, soc, battery_v, battery_i_a, bus_v,
/// array_p_w, load_p_w, shunt_p_w, shadow_fraction` at every sample.
fn electrical_rows() -> Vec<Vec<f64>> {
    let telemetry = simulate(baseline_request(electrical_subsystem()));
    assert_eq!(telemetry.times_s.len(), SAMPLE_COUNT, "grid sample count");
    (0..SAMPLE_COUNT)
        .map(|i| {
            vec![
                telemetry.times_s[i],
                telemetry.soc[i],
                telemetry.battery_v[i],
                telemetry.battery_i_a[i],
                telemetry.bus_v[i],
                telemetry.array_p_w[i],
                telemetry.load_p_w[i],
                telemetry.shunt_p_w[i],
                telemetry.shadow_fraction[i],
            ]
        })
        .collect()
}

fn electrical_header(stamp: &str) -> Vec<String> {
    vec![
        "scenario: leo_eclipse_electrical (Leibniz power baseline, P10; Electrical tier, DirectEnergyTransfer)".to_string(),
        format!("generated: {stamp} (LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_power_p10)"),
        "columns: t_s,soc,battery_v,battery_i_a,bus_v,array_p_w,load_p_w,shunt_p_w,shadow_fraction (battery current positive = CHARGING; voltages V, powers W)".to_string(),
        "sampling: every sample, t = 0, 30, ..., 11700 s (391 points, ~2 orbits)".to_string(),
        "sun: FIXED at [1.495978707e8, 0, 0] km from Earth in J2000 (1 au on +x); cylindrical eclipse; Earth radius 6378.137 km (registry)".to_string(),
        "reproduction: see validation/baselines/leibniz_power/README.md".to_string(),
    ]
}

#[test]
fn leo_eclipse_electrical_baseline_matches_stored_artifact() {
    let fresh = electrical_rows();
    if write_mode() {
        write_baseline(ELECTRICAL_FILE, &electrical_header(&generated_stamp()), &fresh);
        return;
    }
    let stored = read_baseline(ELECTRICAL_FILE);
    assert_rows_match(ELECTRICAL_FILE, &stored, &fresh, 1.0e-9);
}

// ---------------------------------------------------------------------------
// Artifact well-formedness
// ---------------------------------------------------------------------------

#[test]
fn baseline_artifacts_are_well_formed() {
    if write_mode() {
        // Regeneration mode: the scenario tests may be rewriting the
        // CSVs concurrently in this same test binary; skip the
        // read-side checks.
        return;
    }
    for (file_name, expected_columns) in [
        (ENERGY_FILE, ENERGY_COLUMNS),
        (ELECTRICAL_FILE, ELECTRICAL_COLUMNS),
    ] {
        let rows = read_baseline(file_name);
        // One row per grid sample: the single-home grid-snap count over
        // the frozen span/step (floor(11700 / 30) + 1 = 391).
        assert_eq!(
            rows.len(),
            SAMPLE_COUNT,
            "{file_name}: exactly one data row per march grid sample",
        );
        for (index, row) in rows.iter().enumerate() {
            assert_eq!(
                row.len(),
                expected_columns,
                "{file_name} row {index}: documented column count",
            );
            assert!(
                row.iter().all(|value| value.is_finite()),
                "{file_name} row {index}: all fields must be finite",
            );
        }
        for (index, pair) in rows.windows(2).enumerate() {
            assert!(
                pair[1][0] > pair[0][0],
                "{file_name}: times must be strictly increasing (rows {index} \
                 and {})",
                index + 1,
            );
        }
        // Grid endpoints: the frozen product-rule grid starts at 0 and
        // ends at exactly 11700 s.
        assert_eq!(rows[0][0], START_ET_S, "{file_name}: first grid time");
        assert_eq!(
            rows[SAMPLE_COUNT - 1][0],
            END_ET_S,
            "{file_name}: last grid time",
        );
    }
}

// ---------------------------------------------------------------------------
// GENERATION-STAMP PROVENANCE GATES
// ---------------------------------------------------------------------------

/// The stamp policy itself: the env override (when present) wins so a
/// post-physics-change regeneration carries its true date; absent the
/// override, the frozen first-generation date keeps unchanged-physics
/// regeneration byte-identical.
#[test]
fn generation_stamp_prefers_override_and_defaults_to_first_generation() {
    assert_eq!(
        stamp_or_first_generation(Some("2031-02-03".to_string())),
        "2031-02-03",
        "an explicit {GENERATED_STAMP_ENV} override must be written verbatim",
    );
    assert_eq!(
        stamp_or_first_generation(None),
        FIRST_GENERATED,
        "without the override, the frozen first-generation date is the stamp",
    );
}

/// Both header builders must embed the CALLER-provided stamp — not a
/// hardcoded date — in their `generated:` line, so the env override
/// actually reaches the written artifact.
#[test]
fn headers_embed_the_provided_generation_stamp() {
    let sentinel = "2099-12-31";
    for (name, header) in [
        ("energy", energy_header(sentinel)),
        ("electrical", electrical_header(sentinel)),
    ] {
        let generated_lines: Vec<&String> = header
            .iter()
            .filter(|line| line.starts_with("generated: "))
            .collect();
        assert_eq!(
            generated_lines.len(),
            1,
            "{name} header: exactly one generated: line",
        );
        assert!(
            generated_lines[0].starts_with(&format!("generated: {sentinel} ")),
            "{name} header must stamp the provided generation date, got \
             {:?}",
            generated_lines[0],
        );
    }
}

// ---------------------------------------------------------------------------
// STORED-ARTIFACT PHYSICS GATES — energy tier (scenario P-A)
// ---------------------------------------------------------------------------

/// Contiguous runs of fully dark samples (`shadow_fraction == 0.0`) as
/// `(first_dark_t_s, last_dark_t_s)` pairs; `shadow_column` indexes the
/// scenario's shadow-fraction column.
fn dark_runs(rows: &[Vec<f64>], shadow_column: usize) -> Vec<(f64, f64)> {
    let mut runs = Vec::new();
    let mut current: Option<(f64, f64)> = None;
    for row in rows {
        if row[shadow_column] == 0.0 {
            current = match current {
                None => Some((row[0], row[0])),
                Some((first, _)) => Some((first, row[0])),
            };
        } else if let Some(run) = current.take() {
            runs.push(run);
        }
    }
    if let Some(run) = current {
        runs.push(run);
    }
    runs
}

/// Closed-form cylindrical-eclipse epochs for the frozen geometry: with
/// the craft at orbit angle `theta = W t` from the sun line (+x), the
/// shadow half-angle is `alpha = asin(R_earth / R_orbit)` and orbit-one
/// entry/exit are `t_in = (pi - alpha) / W`, `t_out = (pi + alpha) / W`
/// (orbit two adds one period `2 pi / W`).
fn closed_form_eclipse_epochs() -> Vec<(f64, f64)> {
    let w = orbit_rate_rad_s();
    let alpha = (earth_radius_km() / R_ORBIT_KM).asin();
    let period = 2.0 * std::f64::consts::PI / w;
    let t_in = (std::f64::consts::PI - alpha) / w;
    let t_out = (std::f64::consts::PI + alpha) / w;
    vec![(t_in, t_out), (t_in + period, t_out + period)]
}

/// Physics gates on the STORED P-A artifact itself (write mode gates
/// the freshly computed rows instead of racing the concurrent rewrite):
/// eclipse boundaries against the closed form, the SoC window, and the
/// frozen C7 piecewise-linear SoC slopes — so the frozen CSV is not
/// purely self-referential even before the external comparison runs.
#[test]
fn energy_baseline_satisfies_closed_form_eclipse_physics() {
    let rows = if write_mode() {
        energy_rows()
    } else {
        read_baseline(ENERGY_FILE)
    };
    assert_eq!(rows.len(), SAMPLE_COUNT, "one row per frozen sample");

    // (a) Dark-sample run boundaries land within ONE 30 s grid step of
    // the closed-form entry/exit epochs, for both orbits.
    let runs = dark_runs(&rows, 4);
    let expected = closed_form_eclipse_epochs();
    assert_eq!(
        runs.len(),
        expected.len(),
        "exactly two eclipse passes over the two-orbit span, got {runs:?}",
    );
    for (index, ((first_dark, last_dark), (t_in, t_out))) in runs.iter().zip(&expected).enumerate()
    {
        assert!(
            (first_dark - t_in).abs() <= STEP_S,
            "eclipse {index}: first dark sample {first_dark} s must land within \
             one {STEP_S} s step of the closed-form entry {t_in} s",
        );
        assert!(
            (last_dark - t_out).abs() <= STEP_S,
            "eclipse {index}: last dark sample {last_dark} s must land within \
             one {STEP_S} s step of the closed-form exit {t_out} s",
        );
    }

    // (b) SoC window: within [soc_floor, 1.0] at every sample (exact by
    // clamp construction; the floor `1 - 0.8` is one f64 rounding below
    // the decimal 0.2).
    let soc_floor = 1.0 - DOD_LIMIT;
    for (index, row) in rows.iter().enumerate() {
        assert!(
            row[1] >= soc_floor && row[1] <= 1.0,
            "row {index}: soc {} must stay within [{soc_floor}, 1.0]",
            row[1],
        );
    }

    // (c) Frozen C7 piecewise-linear closed form, away from clamp
    // onsets. Lit and charging (both step endpoints strictly below the
    // 1.0 clamp): d(soc)/dt = (array - load) * charge_eff / 3600 /
    // capacity. Dark (both endpoints strictly above the floor clamp):
    // d(soc)/dt = -load / discharge_eff / 3600 / capacity. Each within
    // 1e-6 relative.
    let mut lit_charging_steps = 0usize;
    let mut dark_steps = 0usize;
    for pair in rows.windows(2) {
        let (t0, soc0, array_w, load_w, shadow) =
            (pair[0][0], pair[0][1], pair[0][2], pair[0][3], pair[0][4]);
        let (t1, soc1) = (pair[1][0], pair[1][1]);
        let measured_per_s = (soc1 - soc0) / (t1 - t0);
        if shadow == 1.0 && array_w > load_w && soc0 < 1.0 && soc1 < 1.0 {
            let expected_per_s =
                (array_w - load_w) * CHARGE_EFFICIENCY / 3600.0 / BATTERY_CAPACITY_WH;
            assert!(
                ((measured_per_s - expected_per_s) / expected_per_s).abs() <= 1.0e-6,
                "lit-and-charging step at t = {t0} s: soc slope {measured_per_s} \
                 /s must match the frozen C7 closed form {expected_per_s} /s \
                 within 1e-6 relative",
            );
            lit_charging_steps += 1;
        } else if shadow == 0.0 && soc0 > soc_floor && soc1 > soc_floor {
            let expected_per_s = -load_w / DISCHARGE_EFFICIENCY / 3600.0 / BATTERY_CAPACITY_WH;
            assert!(
                ((measured_per_s - expected_per_s) / expected_per_s).abs() <= 1.0e-6,
                "dark step at t = {t0} s: soc slope {measured_per_s} /s must \
                 match the frozen C7 closed form {expected_per_s} /s within \
                 1e-6 relative",
            );
            dark_steps += 1;
        }
    }
    assert!(
        lit_charging_steps >= 5,
        "at least 5 unclamped lit-and-charging steps expected (post-eclipse \
         recharge), got {lit_charging_steps}",
    );
    assert!(
        dark_steps >= 20,
        "at least 20 unclamped dark steps expected (two ~2100 s eclipses at \
         30 s), got {dark_steps}",
    );
}

// ---------------------------------------------------------------------------
// STORED-ARTIFACT PHYSICS GATES — electrical tier (scenario P-B)
// ---------------------------------------------------------------------------

/// Physics gates on the STORED P-B artifact itself (write mode gates
/// the freshly computed rows): the SoC window, the pack open-circuit
/// voltage window reconstructed from the ohmic law, the per-sample bus
/// power balance, and the frozen charge/discharge current signs.
///
/// BALANCE GATE derivation (verified against the frozen 10-step order
/// of `power/eps/solve.rs`): step 4 books `loss_p_w = load_p_w /
/// harness_efficiency - load_p_w` and step 10 asserts `array_p_w =
/// load_p_w + battery_p_w + shunt_p_w + loss_p_w`, so `array_p_w =
/// load_p_w / harness_efficiency + battery_p_w + shunt_p_w`. The
/// recorded `battery_v` is the exact pack terminal voltage at the
/// booked current (`terminal_voltage_v(soc, battery_i_a)`, march step
/// 3) and step 8's `battery_i_a = current_for_terminal_power_a(soc,
/// battery_p_w)` is the exact inverse of `p = i * (voc + r i) = i *
/// battery_v` (the step-6b brownout guard keeps every booked discharge
/// feasible, so the quadratic never saturates), so `battery_v *
/// battery_i_a` reconstructs the booked `battery_p_w` to rounding —
/// DET's one-iteration `bus_v` does NOT satisfy this (it is the step-5
/// seed operating point), which is why the gate uses `battery_v`.
#[test]
fn electrical_baseline_satisfies_soc_bounds_and_balance_gates() {
    let rows = if write_mode() {
        electrical_rows()
    } else {
        read_baseline(ELECTRICAL_FILE)
    };
    assert_eq!(rows.len(), SAMPLE_COUNT, "one row per frozen sample");

    let soc_floor = 1.0 - DOD_LIMIT;
    for (index, row) in rows.iter().enumerate() {
        let (soc, battery_v, battery_i_a, array_p_w, load_p_w, shunt_p_w, shadow) =
            (row[1], row[2], row[3], row[5], row[6], row[7], row[8]);

        // SoC window: [soc_floor, 1.0] exact by the EPS assignment
        // clamp (`1 - 0.8` is one f64 rounding below the decimal 0.2).
        assert!(
            soc >= soc_floor && soc <= 1.0,
            "row {index}: soc {soc} must stay within [{soc_floor}, 1.0]",
        );

        // Pack voc window: the OPEN-CIRCUIT voltage reconstructed from
        // the exact ohmic terminal law `battery_v = voc(soc) + r_pack *
        // battery_i_a` must lie inside the frozen voc(soc) table span
        // [24.0, 32.8] V. The raw terminal voltage itself legitimately
        // exceeds the voc span by the ohmic term during bulk charging
        // (documented in the README), so the gate targets the
        // reconstruction, which is soc-table-bounded by construction.
        let voc_v = battery_v - R_PACK_OHM * battery_i_a;
        assert!(
            (PACK_VOC_MIN_V - 1.0e-9..=PACK_VOC_MAX_V + 1.0e-9).contains(&voc_v),
            "row {index}: reconstructed pack voc {voc_v} V (battery_v \
             {battery_v} - r_pack {R_PACK_OHM} * i {battery_i_a}) must lie \
             within the frozen voc table span [{PACK_VOC_MIN_V}, \
             {PACK_VOC_MAX_V}] V",
        );

        // Per-sample bus power balance (frozen convention 3 recomposed
        // through the harness gross-up; see the fn doc for the
        // step-4/8/10 derivation).
        let balance = (array_p_w
            - (load_p_w / HARNESS_EFFICIENCY + battery_v * battery_i_a + shunt_p_w))
            .abs();
        assert!(
            balance <= 1.0e-6 * array_p_w.max(1.0),
            "row {index}: |array {array_p_w} - (load {load_p_w}/{HARNESS_EFFICIENCY} \
             + battery_v*i {} + shunt {shunt_p_w})| = {balance} W exceeds the \
             1e-6 relative balance gate",
            battery_v * battery_i_a,
        );

        // Frozen sign convention (positive = CHARGING): discharging in
        // full shadow, non-negative current whenever the array covers
        // the grossed-up load.
        if shadow == 0.0 {
            assert!(
                battery_i_a < 0.0,
                "row {index}: battery current {battery_i_a} A must be negative \
                 (discharging) in full shadow",
            );
        }
        if array_p_w > load_p_w / HARNESS_EFFICIENCY {
            assert!(
                battery_i_a >= 0.0,
                "row {index}: battery current {battery_i_a} A must be \
                 non-negative once the array covers the grossed-up load \
                 ({array_p_w} W vs {} W)",
                load_p_w / HARNESS_EFFICIENCY,
            );
        }
    }
}
