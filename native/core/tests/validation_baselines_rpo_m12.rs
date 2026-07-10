//! RPO LVLH relative-state baseline regression guard (M12).
//!
//! OWNER: m12-rpo-lvlh-baseline. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable.
//!
//! FROZEN SCENARIO (documented in `validation/baselines/leibniz_rpo/README.md`
//! for a future Orekit cross-check):
//!
//! - Earth two-body, `mu = 398600.4418 km^3/s^2`, J2000, no perturbations.
//! - Target: `r0 = [7000, 0, 0] km`, `v0 = [0, vc, 0] km/s` with
//!   `vc = sqrt(mu / 7000)` computed in-test (never hardcoded as a decimal).
//! - Chaser: `r0 = [7000.1, -0.5, 0.02] km`,
//!   `v0 = [0.0002, vc, 0.00005] km/s` (LVLH offsets at t0: radial +0.1 km,
//!   along-track -0.5 km, cross-track +0.02 km, plus small velocity offsets).
//! - Both spacecraft simulated independently through the public
//!   `Simulation::run` boundary on the shared grid `t = 0, 60, ..., 11640 s`
//!   (195 points, just under two orbital periods), DOP853 rtol 1e-12
//!   atol 1e-14.
//! - At every grid time the relative state is
//!   `RelativeState::compute_translational` (frozen RSW/LVLH convention:
//!   rows of `C_LI` are R radial, S along-track, W cross-track; the LVLH
//!   velocity uses the exact transport rate `h / r^2`).
//!
//! Units: translational km, km/s; times are ET seconds relative to the
//! scenario epoch. Regeneration:
//! `LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_rpo_m12`

use std::path::PathBuf;

use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{CwModel, RelativeMotionModel, RelativeState},
    },
    environment::{
        bodies::{BodyPhysicalData, BodyRegistry, CelestialBody, EphemerisSource},
        spice::SpiceBackend,
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validated},
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationSpec,
    },
};

// ---------------------------------------------------------------------------
// Frozen scenario constants
// ---------------------------------------------------------------------------

/// Frozen scenario identifier written into the artifact header.
const SCENARIO_ID: &str = "rpo_lvlh_relative_state_m12";
/// Frozen generation stamp written into the CSV header (fixed — matching the
/// sibling ADCS suite — so regeneration of unchanged physics produces a
/// byte-identical artifact regardless of the system date).
const GENERATED: &str = "2026-07-03";
/// Two-body gravitational parameter (km^3/s^2), frozen for the baseline.
const MU_KM3_S2: f64 = 398600.4418;
/// Target circular orbit radius (km).
const TARGET_RADIUS_KM: f64 = 7000.0;
/// Chaser initial position (km): radial +0.1, along-track -0.5,
/// cross-track +0.02 relative to the target at t0.
const CHASER_R0_KM: [f64; 3] = [7000.1, -0.5, 0.02];
/// Chaser velocity offsets (km/s) added to `[0, vc, 0]`.
const CHASER_DVX_KM_S: f64 = 0.0002;
const CHASER_DVZ_KM_S: f64 = 0.00005;
/// Shared output grid: 0, 60, ..., 11640 s (195 points, just under two
/// orbital periods; T = 2 pi sqrt(7000^3 / mu) ~ 5828.5 s).
const GRID_STEP_S: f64 = 60.0;
const GRID_POINTS: usize = 195;
/// CSV columns per data row.
const CSV_COLUMNS: usize = 9;

/// Circular orbital speed (km/s) at the target radius, computed from the
/// frozen mu (never hardcoded as a decimal).
fn circular_speed_km_s() -> f64 {
    (MU_KM3_S2 / TARGET_RADIUS_KM).sqrt()
}

fn target_initial_state() -> ([f64; 3], [f64; 3]) {
    (
        [TARGET_RADIUS_KM, 0.0, 0.0],
        [0.0, circular_speed_km_s(), 0.0],
    )
}

fn chaser_initial_state() -> ([f64; 3], [f64; 3]) {
    (
        CHASER_R0_KM,
        [CHASER_DVX_KM_S, circular_speed_km_s(), CHASER_DVZ_KM_S],
    )
}

fn grid_times() -> Vec<f64> {
    (0..GRID_POINTS).map(|i| i as f64 * GRID_STEP_S).collect()
}

// ---------------------------------------------------------------------------
// Fixtures (public API only; mock-SPICE pattern copied from
// native/core/tests/attitude_actuators_m3.rs)
// ---------------------------------------------------------------------------

struct AuditSpice;

impl SpiceBackend for AuditSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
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
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

/// Registry whose "earth" carries the frozen baseline mu = 398600.4418
/// km^3/s^2 exactly (the default catalog value differs), so the two-body
/// base built from the scenario matches the documented Orekit reproduction
/// config bit-for-bit.
fn baseline_registry() -> BodyRegistry {
    let mut registry = BodyRegistry::new();
    registry
        .register(
            CelestialBody {
                key: BodyRegistryKey::from_static("earth"),
                name: "Earth".to_string(),
                naif_id: 399,
                mu_km3_s2: MU_KM3_S2,
                radius_km: 6378.1366,
                physical: BodyPhysicalData::default(),
                ephemeris: EphemerisSource::Spice,
            },
            native_core::environment::bodies::RegistrationPolicy::RejectExisting,
        )
        .expect("baseline Earth should register");
    registry
}

fn spacecraft() -> Spacecraft {
    Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("spacecraft physical properties should build"),
    )
    .expect("spacecraft should build")
}

/// Two-body Earth scenario anchored at ephemeris epoch 0 s.
fn earth_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth").expect("earth body id should build")),
        vec![BodyRegistryKey::new("earth").expect("earth body id should build")],
        Vec::new(),
    )
    .expect("two-body earth scenario should build")
}

/// Frozen baseline integrator: DOP853 rtol 1e-12 atol 1e-14.
fn dop853() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 4,
        rtol: 1.0e-12,
        atol: 1.0e-14,
        max_step: 1.0e6,
        min_step: 1.0e-12,
        max_steps: 1_000_000,
    }
}

fn options(t_eval: Vec<f64>) -> PropagationOptions {
    PropagationOptions::new(
        t_eval,
        dop853(),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("propagation options should build")
}

fn translational_spec(r0_km: [f64; 3], v0_km_s: [f64; 3]) -> Validated<SimulationSpec> {
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("baseline-spacecraft").expect("object id should build"),
        spacecraft(),
        SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            r0_km,
            v0_km_s,
        )
        .expect("translational initial state should build"),
        LaneDynamicsSpec::scenario(),
    )
    .expect("translational simulation lane should build");
    SimulationSpec::new(earth_scenario(), vec![object], options(grid_times()))
        .expect("translational simulation spec should build")
}

/// Simulate one spacecraft through the public `Simulation::run` boundary and
/// return `(r_km, v_km_s)` at every grid time.
fn propagate_on_grid(
    ctx: Context<'_>,
    r0_km: [f64; 3],
    v0_km_s: [f64; 3],
) -> Vec<([f64; 3], [f64; 3])> {
    let run = Simulation::run(translational_spec(r0_km, v0_km_s), ctx, None)
        .expect("two-body baseline simulation should succeed");
    let trajectory = run
        .trajectory_analysis()
        .trajectory("baseline-spacecraft")
        .expect("baseline trajectory should exist");
    let dim = trajectory.dim();
    assert!(dim >= 6, "trajectory dim {dim} must carry [r, v]");
    let times = trajectory.times();
    let grid = grid_times();
    assert_eq!(
        times.len(),
        grid.len(),
        "trajectory must land exactly on the requested grid"
    );
    for (returned, requested) in times.iter().zip(&grid) {
        assert!(
            (returned - requested).abs() < 1e-9,
            "grid time mismatch: {returned} vs {requested}"
        );
    }
    let flat = trajectory.states_flat();
    times
        .iter()
        .enumerate()
        .map(|(i, _)| {
            let row = &flat[i * dim..(i + 1) * dim];
            ([row[0], row[1], row[2]], [row[3], row[4], row[5]])
        })
        .collect()
}

/// One baseline sample: grid time plus the target-centered LVLH relative
/// state (the CSV row content).
#[derive(Debug, Clone, Copy)]
struct BaselineRow {
    t_s: f64,
    position_lvlh_km: [f64; 3],
    velocity_lvlh_km_s: [f64; 3],
    range_km: f64,
    range_rate_km_s: f64,
}

/// Full baseline run: propagate target and chaser independently through the
/// public service, then compute the LVLH relative state at every grid time.
fn compute_baseline_rows(ctx: Context<'_>) -> Vec<BaselineRow> {
    let (target_r0, target_v0) = target_initial_state();
    let (chaser_r0, chaser_v0) = chaser_initial_state();
    let target = propagate_on_grid(ctx.clone(), target_r0, target_v0);
    let chaser = propagate_on_grid(ctx, chaser_r0, chaser_v0);
    let times = grid_times();
    times
        .iter()
        .zip(target.iter().zip(&chaser))
        .map(|(&t_s, (&(t_r, t_v), &(c_r, c_v)))| {
            let relative = RelativeState::compute_translational(t_r, t_v, c_r, c_v)
                .expect("relative state should compute on a healthy target orbit");
            BaselineRow {
                t_s,
                position_lvlh_km: relative.position_lvlh_km,
                velocity_lvlh_km_s: relative.velocity_lvlh_km_s,
                range_km: relative.range_km,
                range_rate_km_s: relative.range_rate_km_s,
            }
        })
        .collect()
}

/// Fresh baseline run against a locally built fixture context.
fn run_baseline() -> Vec<BaselineRow> {
    let spice = AuditSpice;
    let bodies = baseline_registry();
    let ctx = Context::new(&spice, &bodies);
    compute_baseline_rows(ctx)
}

// ---------------------------------------------------------------------------
// Artifact I/O
// ---------------------------------------------------------------------------

fn artifact_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../validation/baselines/leibniz_rpo")
}

fn artifact_path() -> PathBuf {
    artifact_dir().join("lvlh_relative_state.csv")
}

fn regeneration_requested() -> bool {
    std::env::var("LEIBNIZ_WRITE_BASELINES").is_ok_and(|value| value == "1")
}

fn format_artifact(rows: &[BaselineRow]) -> String {
    let mut out = String::new();
    out.push_str(&format!("# scenario: {SCENARIO_ID}\n"));
    out.push_str(&format!("# generated: {GENERATED}\n"));
    out.push_str(
        "# columns: t_s,x_km,y_km,z_km,vx_km_s,vy_km_s,vz_km_s,range_km,range_rate_km_s\n",
    );
    out.push_str(
        "# frame: target-centered RSW/LVLH (rows of C_LI: R radial, S along-track, \
         W cross-track); velocity uses the exact transport rate h/r^2; units km, km/s; \
         t is ET seconds relative to the scenario epoch\n",
    );
    for row in rows {
        out.push_str(&format!(
            "{:.17e},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e}\n",
            row.t_s,
            row.position_lvlh_km[0],
            row.position_lvlh_km[1],
            row.position_lvlh_km[2],
            row.velocity_lvlh_km_s[0],
            row.velocity_lvlh_km_s[1],
            row.velocity_lvlh_km_s[2],
            row.range_km,
            row.range_rate_km_s,
        ));
    }
    out
}

fn write_artifact(rows: &[BaselineRow]) {
    std::fs::create_dir_all(artifact_dir()).expect("baseline directory should be creatable");
    std::fs::write(artifact_path(), format_artifact(rows))
        .expect("baseline artifact should be writable");
}

fn read_artifact() -> Vec<BaselineRow> {
    let path = artifact_path();
    let content = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "baseline artifact {} is missing or unreadable ({error}); regenerate with \
             LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_rpo_m12",
            path.display()
        )
    });
    parse_artifact(&content)
}

fn parse_artifact(content: &str) -> Vec<BaselineRow> {
    let mut rows = Vec::new();
    for (line_index, line) in content.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let fields: Vec<f64> = trimmed
            .split(',')
            .map(|field| {
                field.trim().parse::<f64>().unwrap_or_else(|error| {
                    panic!(
                        "line {}: field {field:?} is not a float ({error})",
                        line_index + 1
                    )
                })
            })
            .collect();
        assert_eq!(
            fields.len(),
            CSV_COLUMNS,
            "line {}: expected {CSV_COLUMNS} columns, got {}",
            line_index + 1,
            fields.len()
        );
        rows.push(BaselineRow {
            t_s: fields[0],
            position_lvlh_km: [fields[1], fields[2], fields[3]],
            velocity_lvlh_km_s: [fields[4], fields[5], fields[6]],
            range_km: fields[7],
            range_rate_km_s: fields[8],
        });
    }
    rows
}

// ---------------------------------------------------------------------------
// Test 1: fresh run vs stored artifact (regeneration mode rewrites it)
// ---------------------------------------------------------------------------

#[test]
fn lvlh_relative_state_baseline_matches_stored_artifact() {
    let fresh = run_baseline();
    assert_eq!(fresh.len(), GRID_POINTS);

    if regeneration_requested() {
        write_artifact(&fresh);
        return;
    }

    let stored = read_artifact();
    assert_eq!(
        stored.len(),
        fresh.len(),
        "stored artifact row count must match the frozen grid"
    );
    for (index, (fresh_row, stored_row)) in fresh.iter().zip(&stored).enumerate() {
        assert!(
            (fresh_row.t_s - stored_row.t_s).abs() < 1e-9,
            "row {index}: time {} vs stored {}",
            fresh_row.t_s,
            stored_row.t_s
        );
        for axis in 0..3 {
            assert!(
                (fresh_row.position_lvlh_km[axis] - stored_row.position_lvlh_km[axis]).abs() < 1e-9,
                "row {index}: LVLH position component {axis} {} vs stored {}",
                fresh_row.position_lvlh_km[axis],
                stored_row.position_lvlh_km[axis]
            );
            assert!(
                (fresh_row.velocity_lvlh_km_s[axis] - stored_row.velocity_lvlh_km_s[axis]).abs()
                    < 1e-12,
                "row {index}: LVLH velocity component {axis} {} vs stored {}",
                fresh_row.velocity_lvlh_km_s[axis],
                stored_row.velocity_lvlh_km_s[axis]
            );
        }
        assert!(
            (fresh_row.range_km - stored_row.range_km).abs() < 1e-9,
            "row {index}: range {} vs stored {}",
            fresh_row.range_km,
            stored_row.range_km
        );
        assert!(
            (fresh_row.range_rate_km_s - stored_row.range_rate_km_s).abs() < 1e-12,
            "row {index}: range rate {} vs stored {}",
            fresh_row.range_rate_km_s,
            stored_row.range_rate_km_s
        );
    }
}

// ---------------------------------------------------------------------------
// Test 2: CW/HCW cross-model sanity + t0 exactness
// ---------------------------------------------------------------------------

#[test]
fn lvlh_baseline_is_consistent_with_cw_model() {
    let rows = run_baseline();

    // t0 exactness: the RSW basis at t0 is axis-aligned by construction
    // (target at [R, 0, 0] moving along +y), so the LVLH position offsets
    // equal the frozen Cartesian offsets exactly.
    let first = &rows[0];
    let expected_offsets_km = [0.1, -0.5, 0.02];
    for (axis, expected_km) in expected_offsets_km.iter().enumerate() {
        assert!(
            (first.position_lvlh_km[axis] - expected_km).abs() < 1e-12,
            "t0 LVLH position component {axis}: {} vs frozen offset {expected_km}",
            first.position_lvlh_km[axis],
        );
    }

    // Cross-model sanity: propagate the t0 relative state 600 s with the
    // CW/HCW model (n = sqrt(mu / 7000^3)) and compare the predicted LVLH
    // position against the nonlinear relative state at the 600 s grid point.
    // At 0.51 km separation over 600 s the CW truncation error is
    // millimeters, so 0.005 km per component is a conventions/frame-ordering
    // check, not a precision check.
    let cw = CwModel::from_mu_and_radius(MU_KM3_S2, TARGET_RADIUS_KM)
        .expect("CW model should build from the frozen mu and radius");
    let state0 = [
        first.position_lvlh_km[0],
        first.position_lvlh_km[1],
        first.position_lvlh_km[2],
        first.velocity_lvlh_km_s[0],
        first.velocity_lvlh_km_s[1],
        first.velocity_lvlh_km_s[2],
    ];
    let dt_s = 600.0;
    let predicted = cw
        .propagate(&state0, dt_s)
        .expect("CW propagation should succeed");

    let grid_index = (dt_s / GRID_STEP_S) as usize;
    let nonlinear = &rows[grid_index];
    assert!(
        (nonlinear.t_s - dt_s).abs() < 1e-9,
        "600 s grid point should exist at index {grid_index}"
    );
    for (axis, predicted_km) in predicted.iter().enumerate().take(3) {
        assert!(
            (predicted_km - nonlinear.position_lvlh_km[axis]).abs() < 0.005,
            "CW-predicted LVLH position component {axis} {predicted_km} vs nonlinear {} (delta {})",
            nonlinear.position_lvlh_km[axis],
            (predicted_km - nonlinear.position_lvlh_km[axis]).abs()
        );
    }
}

// ---------------------------------------------------------------------------
// Test 3: artifact well-formedness
// ---------------------------------------------------------------------------

#[test]
fn lvlh_baseline_artifact_is_well_formed() {
    // In regeneration mode the sibling test rewrites the CSV concurrently;
    // validate the freshly formatted artifact content instead of racing the
    // file. Both paths exercise the same format + parse code.
    let rows = if regeneration_requested() {
        parse_artifact(&format_artifact(&run_baseline()))
    } else {
        read_artifact()
    };
    assert_eq!(
        rows.len(),
        GRID_POINTS,
        "artifact must carry exactly {GRID_POINTS} data rows"
    );
    for (index, row) in rows.iter().enumerate() {
        let values = [
            row.t_s,
            row.position_lvlh_km[0],
            row.position_lvlh_km[1],
            row.position_lvlh_km[2],
            row.velocity_lvlh_km_s[0],
            row.velocity_lvlh_km_s[1],
            row.velocity_lvlh_km_s[2],
            row.range_km,
            row.range_rate_km_s,
        ];
        assert!(
            values.iter().all(|value| value.is_finite()),
            "row {index}: all values must be finite, got {values:?}"
        );
        if index > 0 {
            assert!(
                row.t_s > rows[index - 1].t_s,
                "row {index}: times must be strictly increasing ({} after {})",
                row.t_s,
                rows[index - 1].t_s
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Test: frozen header — regeneration is byte-stable
// ---------------------------------------------------------------------------

/// The artifact header must be a pure function of the frozen scenario
/// constants (never the system clock), so a no-op regeneration
/// (`LEIBNIZ_WRITE_BASELINES=1` on unchanged physics) rewrites the CSV
/// byte-identically and a dirty artifact in review always means a real
/// behavior change. Mirrors the sibling ADCS suite's frozen `GENERATED`
/// stamp.
#[test]
fn artifact_header_is_frozen_and_byte_stable() {
    // Header block emitted by the formatter (data rows are irrelevant here).
    let formatted = format_artifact(&[]);
    let fresh_header: Vec<&str> = formatted
        .lines()
        .filter(|line| line.starts_with('#'))
        .collect();
    let stamp = format!("# generated: {GENERATED}");
    assert!(
        fresh_header.iter().any(|line| *line == stamp),
        "the generated stamp must be the frozen constant {GENERATED}, not the system date",
    );

    if regeneration_requested() {
        return;
    }

    // Byte-stability against the stored artifact: the stored header block
    // equals the freshly formatted header block exactly.
    let stored = std::fs::read_to_string(artifact_path())
        .expect("stored baseline artifact must be readable");
    let stored_header: Vec<&str> = stored
        .lines()
        .filter(|line| line.starts_with('#'))
        .collect();
    assert_eq!(
        stored_header, fresh_header,
        "stored artifact header must be byte-identical to a fresh regeneration's header",
    );
}

// ---------------------------------------------------------------------------
// Test: independent analytic oracle — Kepler f-and-g two-body solution
// ---------------------------------------------------------------------------

/// Stumpff functions C(psi), S(psi) (series near zero, closed forms away
/// from it) for the universal-variable Kepler solver.
fn stumpff(psi: f64) -> (f64, f64) {
    if psi > 1.0e-6 {
        let sq = psi.sqrt();
        ((1.0 - sq.cos()) / psi, (sq - sq.sin()) / (psi * sq))
    } else if psi < -1.0e-6 {
        let sq = (-psi).sqrt();
        ((1.0 - sq.cosh()) / psi, (sq.sinh() - sq) / (-psi * sq))
    } else {
        // Series: C = 1/2 - psi/24 + psi^2/720, S = 1/6 - psi/120 + psi^2/5040.
        (
            0.5 - psi / 24.0 + psi * psi / 720.0,
            1.0 / 6.0 - psi / 120.0 + psi * psi / 5040.0,
        )
    }
}

/// Independent two-body propagation via the universal-variable Kepler
/// solution and Lagrange f-and-g coefficients (Vallado, Algorithm 8) —
/// deliberately NOT the production `Simulation::run` path, so the stored
/// artifact is validated against closed-form two-body physics instead of the
/// implementation's own numerics.
fn kepler_fg_propagate(
    r0_km: [f64; 3],
    v0_km_s: [f64; 3],
    dt_s: f64,
    mu: f64,
) -> ([f64; 3], [f64; 3]) {
    let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let r0n = dot3(r0_km, r0_km).sqrt();
    let v0n2 = dot3(v0_km_s, v0_km_s);
    let rdotv = dot3(r0_km, v0_km_s);
    let sqrt_mu = mu.sqrt();
    // Reciprocal semi-major axis (elliptic here).
    let alpha = 2.0 / r0n - v0n2 / mu;
    assert!(alpha > 0.0, "baseline orbits are elliptic");
    let mut chi = sqrt_mu * dt_s * alpha;
    let mut converged = false;
    for _ in 0..100 {
        let psi = chi * chi * alpha;
        let (c2, c3) = stumpff(psi);
        let r = chi * chi * c2 + rdotv / sqrt_mu * chi * (1.0 - psi * c3) + r0n * (1.0 - psi * c2);
        let f_val = sqrt_mu * dt_s
            - chi * chi * chi * c3
            - rdotv / sqrt_mu * chi * chi * c2
            - r0n * chi * (1.0 - psi * c3);
        let delta = f_val / r;
        chi += delta;
        // Newton converges quadratically; stop once the update is at the
        // representable ulp scale of chi (an absolute threshold is
        // unreachable for chi of order 1e3).
        if delta.abs() <= 8.0 * f64::EPSILON * chi.abs().max(1.0) {
            converged = true;
            break;
        }
    }
    assert!(converged, "universal Kepler iteration must converge");
    let psi = chi * chi * alpha;
    let (c2, c3) = stumpff(psi);
    let f = 1.0 - chi * chi * c2 / r0n;
    let g = dt_s - chi * chi * chi * c3 / sqrt_mu;
    let r_vec = [
        f * r0_km[0] + g * v0_km_s[0],
        f * r0_km[1] + g * v0_km_s[1],
        f * r0_km[2] + g * v0_km_s[2],
    ];
    let rn = dot3(r_vec, r_vec).sqrt();
    let gdot = 1.0 - chi * chi * c2 / rn;
    let fdot = sqrt_mu / (rn * r0n) * chi * (psi * c3 - 1.0);
    let v_vec = [
        fdot * r0_km[0] + gdot * v0_km_s[0],
        fdot * r0_km[1] + gdot * v0_km_s[1],
        fdot * r0_km[2] + gdot * v0_km_s[2],
    ];
    // f gdot - fdot g = 1 identity as a solver self-check.
    assert!(
        (f * gdot - fdot * g - 1.0).abs() < 1.0e-12,
        "Lagrange coefficient identity violated",
    );
    (r_vec, v_vec)
}

/// Independent RSW/LVLH relative state (own basis construction and exact
/// transport rate h/r^2 — not `RelativeState::compute_translational`).
fn oracle_relative_state(
    t_r: [f64; 3],
    t_v: [f64; 3],
    c_r: [f64; 3],
    c_v: [f64; 3],
) -> BaselineRow {
    let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cross3 = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let rn = dot3(t_r, t_r).sqrt();
    let h_vec = cross3(t_r, t_v);
    let hn = dot3(h_vec, h_vec).sqrt();
    let r_hat = [t_r[0] / rn, t_r[1] / rn, t_r[2] / rn];
    let w_hat = [h_vec[0] / hn, h_vec[1] / hn, h_vec[2] / hn];
    let s_hat = cross3(w_hat, r_hat);
    let dr = [c_r[0] - t_r[0], c_r[1] - t_r[1], c_r[2] - t_r[2]];
    let dv = [c_v[0] - t_v[0], c_v[1] - t_v[1], c_v[2] - t_v[2]];
    let pos = [dot3(dr, r_hat), dot3(dr, s_hat), dot3(dr, w_hat)];
    let dv_lvlh = [dot3(dv, r_hat), dot3(dv, s_hat), dot3(dv, w_hat)];
    // Transport theorem: omega_LI = (h / r^2) w_hat, expressed in LVLH as
    // [0, 0, h/r^2].
    let rate = hn / (rn * rn);
    let vel = [
        dv_lvlh[0] - (-rate * pos[1]),
        dv_lvlh[1] - (rate * pos[0]),
        dv_lvlh[2],
    ];
    let range = dot3(dr, dr).sqrt();
    BaselineRow {
        t_s: 0.0,
        position_lvlh_km: pos,
        velocity_lvlh_km_s: vel,
        range_km: range,
        range_rate_km_s: dot3(dr, dv) / range,
    }
}

/// INDEPENDENT ORACLE: the stored artifact must agree with an analytic
/// Kepler f-and-g reconstruction of the entire scenario (both spacecraft
/// propagated in closed form, relative state built with an independent RSW
/// basis and transport rate). A systematic error in the production
/// propagation, frame chain, or RSW/LVLH convention frozen into the CSV
/// fails here even though the self-regression gate cannot see it.
#[test]
fn lvlh_baseline_matches_independent_kepler_fg_oracle() {
    let rows = if regeneration_requested() {
        // In regeneration mode gate the freshly computed rows (the stored
        // file is being rewritten concurrently by the sibling test).
        run_baseline()
    } else {
        read_artifact()
    };
    assert_eq!(rows.len(), GRID_POINTS);
    let (target_r0, target_v0) = target_initial_state();
    let (chaser_r0, chaser_v0) = chaser_initial_state();
    for (index, stored_row) in rows.iter().enumerate() {
        let t = index as f64 * GRID_STEP_S;
        let (t_r, t_v) = kepler_fg_propagate(target_r0, target_v0, t, MU_KM3_S2);
        let (c_r, c_v) = kepler_fg_propagate(chaser_r0, chaser_v0, t, MU_KM3_S2);
        let oracle = oracle_relative_state(t_r, t_v, c_r, c_v);
        for axis in 0..3 {
            assert!(
                (oracle.position_lvlh_km[axis] - stored_row.position_lvlh_km[axis]).abs() < 1.0e-7,
                "row {index} (t = {t} s): LVLH position component {axis} oracle {} vs \
                 artifact {}",
                oracle.position_lvlh_km[axis],
                stored_row.position_lvlh_km[axis],
            );
            assert!(
                (oracle.velocity_lvlh_km_s[axis] - stored_row.velocity_lvlh_km_s[axis]).abs()
                    < 1.0e-10,
                "row {index} (t = {t} s): LVLH velocity component {axis} oracle {} vs \
                 artifact {}",
                oracle.velocity_lvlh_km_s[axis],
                stored_row.velocity_lvlh_km_s[axis],
            );
        }
        assert!(
            (oracle.range_km - stored_row.range_km).abs() < 1.0e-7,
            "row {index} (t = {t} s): range oracle {} vs artifact {}",
            oracle.range_km,
            stored_row.range_km,
        );
        assert!(
            (oracle.range_rate_km_s - stored_row.range_rate_km_s).abs() < 1.0e-10,
            "row {index} (t = {t} s): range rate oracle {} vs artifact {}",
            oracle.range_rate_km_s,
            stored_row.range_rate_km_s,
        );
    }
}

// ---------------------------------------------------------------------------
// Test 4: bit-identical determinism
// ---------------------------------------------------------------------------

#[test]
fn lvlh_baseline_run_is_deterministic() {
    // Two fully independent fixture builds (separate mock backend, registry,
    // context, and request pairs); no RNG anywhere in the path, so the
    // full relative-state series must be f64::to_bits-identical.
    let first = run_baseline();
    let second = run_baseline();
    assert_eq!(first.len(), second.len());
    for (index, (a, b)) in first.iter().zip(&second).enumerate() {
        assert_eq!(
            a.t_s.to_bits(),
            b.t_s.to_bits(),
            "row {index}: time must be bit-identical"
        );
        for axis in 0..3 {
            assert_eq!(
                a.position_lvlh_km[axis].to_bits(),
                b.position_lvlh_km[axis].to_bits(),
                "row {index}: LVLH position component {axis} must be bit-identical"
            );
            assert_eq!(
                a.velocity_lvlh_km_s[axis].to_bits(),
                b.velocity_lvlh_km_s[axis].to_bits(),
                "row {index}: LVLH velocity component {axis} must be bit-identical"
            );
        }
        assert_eq!(
            a.range_km.to_bits(),
            b.range_km.to_bits(),
            "row {index}: range must be bit-identical"
        );
        assert_eq!(
            a.range_rate_km_s.to_bits(),
            b.range_rate_km_s.to_bits(),
            "row {index}: range rate must be bit-identical"
        );
    }
}
