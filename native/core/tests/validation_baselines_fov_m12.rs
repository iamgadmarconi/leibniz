//! Payload field-of-view access-window baseline regression guard (M12).
//!
//! OWNER: m12-fov-baseline. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! FROZEN SCENARIO (documented in `validation/baselines/leibniz_fov/README.md`
//! for a future Orekit `FieldOfViewDetector` cross-check — the master-plan
//! M12 deliverable "Orekit two-spacecraft LVLH + FieldOfViewDetector
//! baselines" splits into the LVLH artifact under `leibniz_rpo/` and this
//! FOV artifact):
//!
//! - Circular equatorial two-body orbit, `mu = 398600.4418 km^3/s^2`,
//!   `R = 7000 km`, phase `phi0 = -pi/2` (`r(t) = R [cos(n t + phi0),
//!   sin(n t + phi0), 0]`), scenario epoch ET 0.
//! - Fixed inertial target `P = [6378, 0, 0] km` (non-rotating Earth surface
//!   point).
//! - Payload: body-x boresight, circular FOV half-angle `gamma = 0.35 rad`.
//! - Commanded attitude channel: exact nadir (boresight = -r_hat).
//! - True attitude channel: nadir composed with a constant 5 deg
//!   out-of-plane tilt about body z, so the achieved tier is a strict,
//!   closed-form-predictable subset of the geometric tier.
//! - Assessment span `(0, 2T)`: per tier this yields FOUR windows — two
//!   overhead passes (t ~ T/4 and t ~ 5T/4) and two antipodal cone
//!   crossings (t ~ 3T/4 and t ~ 7T/4, where the nadir boresight points
//!   through the Earth at the target; the constraint is PURE cone geometry
//!   with NO Earth-occultation modeling, deliberately, so the external
//!   Orekit `FieldOfViewDetector` reproduction needs no occultation setup
//!   either). `compute_achieved_access` with 30 s coarse sampling and Brent
//!   tolerance 1e-6 s.
//!
//! Units: km, km/s, rad, seconds (ET relative to the scenario epoch).
//! Regeneration:
//! `LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_fov_m12`

use std::path::PathBuf;

use native_core::{
    analysis::{
        access::AccessConfig,
        adcs::{
            AdcsTelemetryView, FixedTargetProvider, ReferenceOrbitProvider, compute_achieved_access,
        },
    },
    dynamics::attitude::ReferenceOrbit,
    environment::{bodies::BodyRegistry, frames::Frame, spice::SpiceBackend},
    math::numerics::quaternion::{Quat, quat_from_axis_angle, quat_from_dcm, quat_mul},
    mission::{fov::FovGeometry, spacecraft::PayloadSpec},
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Frozen scenario constants
// ---------------------------------------------------------------------------

/// Frozen scenario identifier written into the artifact header.
const SCENARIO_ID: &str = "fov_access_windows_m12";
/// Frozen generation stamp written into the CSV header (fixed so
/// regeneration of unchanged physics produces a byte-identical artifact).
/// Bumped 2026-07-03 -> 2026-07-08 at K8 (kernel unification): the window
/// artifact was re-frozen with a ULP-level oracle-verified delta (max
/// 1.9e-12 s per window edge). ATTRIBUTION: this delta is same-source
/// environmental drift, NOT a kernel-unification effect — this scenario's
/// entire computation chain (analytic in-test telemetry, closed-form Kepler
/// `ReferenceOrbitProvider` observer, `analysis::access` Brent refinement)
/// executes no simulation-kernel or lane-dynamics code and is byte-identical
/// to the pre-K0 merge base; the plausible mechanism is a floating-`nightly`
/// rustc codegen change between the 2026-07-03 and 2026-07-08 generation
/// environments (edges are Brent roots resolved to 1e-6 s, so 1e-12-level
/// sensitivity to codegen is expected). Same-environment reruns remain
/// bit-identical; acceptance was via the independent closed-form
/// cone-crossing oracle, never by comparison against the previous CSV.
const GENERATED: &str = "2026-07-08";
/// Two-body gravitational parameter, km^3/s^2 (frozen; the plan's textbook
/// value so external tools can reproduce it exactly).
const MU_KM3_S2: f64 = 398600.4418;
/// Circular orbit radius, km.
const R_KM: f64 = 7000.0;
/// Fixed inertial target x coordinate, km.
const P_KM: f64 = 6378.0;
/// Orbit phase at t = 0 (overhead pass at t = T/4).
const PHI0_RAD: f64 = -std::f64::consts::FRAC_PI_2;
/// Circular FOV half-angle, rad.
const GAMMA_RAD: f64 = 0.35;
/// Constant out-of-plane boresight tilt of the TRUE attitude channel, rad
/// (exactly 5 deg; the literal is the frozen reproduction value).
#[expect(
    clippy::excessive_precision,
    reason = "frozen literal, documented verbatim in the baseline README"
)]
const BETA_RAD: f64 = 0.087266462599716474;
/// Coarse access sampling step, s.
const SAMPLE_STEP_S: f64 = 30.0;
/// Windows per tier over the two-period span: two overhead passes plus two
/// antipodal (through-Earth, no-occultation) cone crossings.
const WINDOWS_PER_TIER: usize = 4;
/// CSV columns per data row: tier, window_index, start_s, end_s, duration_s.
const CSV_COLUMNS: usize = 5;

fn mean_motion_rad_s() -> f64 {
    (MU_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt()
}

fn orbital_period_s() -> f64 {
    2.0 * std::f64::consts::PI / mean_motion_rad_s()
}

// ---------------------------------------------------------------------------
// Fixtures (public API only; mirrors native/core/tests/payload_achieved_access_m11.rs)
// ---------------------------------------------------------------------------

struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
        unimplemented!("the body-frame FOV constraint never consults SPICE")
    }
    fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unimplemented!("the body-frame FOV constraint never consults SPICE")
    }
    fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unimplemented!("the body-frame FOV constraint never consults SPICE")
    }
    fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
        unimplemented!("the body-frame FOV constraint never consults SPICE")
    }
}

/// Exact nadir body-to-inertial attitude at time `t`: DCM `C_BI` columns are
/// `b1 = -r_hat(t)` (the boresight image), `b2 = [0, 0, 1]` (orbit normal),
/// `b3 = b1 x b2`.
fn q_nadir(t: f64) -> Quat {
    let a = mean_motion_rad_s() * t + PHI0_RAD;
    let (sin_a, cos_a) = a.sin_cos();
    let b1 = [-cos_a, -sin_a, 0.0];
    let b2 = [0.0, 0.0, 1.0];
    let b3 = [b1[1], -b1[0], 0.0];
    let c_bi = [
        [b1[0], b2[0], b3[0]],
        [b1[1], b2[1], b3[1]],
        [b1[2], b2[2], b3[2]],
    ];
    quat_from_dcm(c_bi).expect("nadir DCM must be orthonormal and proper")
}

/// TRUE attitude channel: nadir composed with the constant out-of-plane
/// tilt (body axis 3 maps to the in-plane transverse direction, so the
/// boresight image becomes `cos(beta) * (-r_hat) + sin(beta) * z_hat`).
fn q_true(t: f64) -> Quat {
    let q_tilt = quat_from_axis_angle([0.0, 0.0, 1.0], BETA_RAD).expect("tilt quaternion builds");
    quat_mul(q_nadir(t), q_tilt)
}

/// Synthetic telemetry on a uniform 1 s grid covering TWO orbital periods:
/// true channel tilted, commanded channel exact nadir. The recorded body
/// rate matches the nadir law kinematically (`omega_b = [0, n, 0]`; the
/// constant body-fixed tilt does not change the body rate).
fn telemetry() -> AdcsTelemetryView {
    let n = mean_motion_rad_s();
    let n_samples = (2.0 * orbital_period_s()).ceil() as usize + 1;
    let times_s: Vec<f64> = (0..n_samples).map(|i| i as f64).collect();
    AdcsTelemetryView {
        q_true_bi: times_s.iter().map(|&t| q_true(t)).collect(),
        q_ref_bi: times_s.iter().map(|&t| q_nadir(t)).collect(),
        omega_true_b_rad_s: vec![[0.0, n, 0.0]; n_samples],
        times_s,
        ..Default::default()
    }
}

fn payload() -> PayloadSpec {
    PayloadSpec::new("fov-baseline-camera")
        .expect("payload builds")
        .with_boresight([1.0, 0.0, 0.0])
        .expect("boresight is unit")
        .with_fov(FovGeometry::Circular {
            half_angle_rad: GAMMA_RAD,
        })
        .expect("fov is valid")
}

fn observer() -> ReferenceOrbitProvider {
    let n = mean_motion_rad_s();
    let (sin_phi0, cos_phi0) = PHI0_RAD.sin_cos();
    let r0 = [R_KM * cos_phi0, R_KM * sin_phi0, 0.0];
    let v0 = [-R_KM * n * sin_phi0, R_KM * n * cos_phi0, 0.0];
    ReferenceOrbitProvider::new(
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_KM3_S2,
            r0_km: r0,
            v0_km_s: v0,
        },
        0.0,
        Frame::body_j2000("earth"),
    )
    .expect("reference orbit provider builds")
}

fn target() -> FixedTargetProvider {
    FixedTargetProvider::new([P_KM, 0.0, 0.0, 0.0, 0.0, 0.0], Frame::body_j2000("earth"))
        .expect("target provider builds")
}

fn access_config() -> AccessConfig {
    AccessConfig {
        brent_tol_s: 1e-6,
        ..Default::default()
    }
}

/// One baseline sample: a tier tag (0 = geometric, 1 = achieved), the
/// window index within the tier, and the window edges/duration in seconds.
#[derive(Debug, Clone, Copy)]
struct BaselineRow {
    tier: f64,
    window_index: f64,
    start_s: f64,
    end_s: f64,
    duration_s: f64,
}

/// Full baseline run through the public `compute_achieved_access` surface.
fn run_baseline() -> Vec<BaselineRow> {
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let view = telemetry();
    let time_span = (0.0, 2.0 * orbital_period_s());
    let report = compute_achieved_access(
        &observer(),
        &target(),
        &payload(),
        &view,
        0.0,
        time_span,
        SAMPLE_STEP_S,
        &[],
        &access_config(),
        &ctx,
    )
    .expect("achieved-access assessment must run");

    let mut rows = Vec::new();
    for (tier, windows) in [(0.0, &report.geometric), (1.0, &report.achieved)] {
        assert_eq!(
            windows.len(),
            WINDOWS_PER_TIER,
            "tier {tier}: exactly {WINDOWS_PER_TIER} windows over two periods",
        );
        for (index, window) in windows.iter().enumerate() {
            rows.push(BaselineRow {
                tier,
                window_index: index as f64,
                start_s: window.start_epoch_et(),
                end_s: window.end_epoch_et(),
                duration_s: window.end_epoch_et() - window.start_epoch_et(),
            });
        }
    }
    rows
}

// ---------------------------------------------------------------------------
// Closed-form oracle (identical formulation to the M11 key tests)
// ---------------------------------------------------------------------------

/// Both roots `(c_overhead, c_antipodal)` of the cone-crossing quadratic
/// `p^2 c^2 - 2 R p (1 - K) c + R^2 (1 - K) - K p^2 = 0`, `K = cos^2 gamma`,
/// where `c = cos(n t + phi0)`. The in-plane nadir-to-target angle satisfies
/// `cos theta = (R - p c) / sqrt(R^2 + p^2 - 2 R p c)` over the WHOLE orbit,
/// so the root near +1 bounds the overhead window and the root near -1
/// bounds the antipodal (through-Earth) window.
fn oracle_roots(gamma_eff_rad: f64) -> (f64, f64) {
    let k = gamma_eff_rad.cos().powi(2);
    let a2 = P_KM * P_KM;
    let a1 = -2.0 * R_KM * P_KM * (1.0 - k);
    let a0 = R_KM * R_KM * (1.0 - k) - k * P_KM * P_KM;
    let disc = a1 * a1 - 4.0 * a2 * a0;
    assert!(disc > 0.0, "oracle quadratic must have real roots");
    let sqrt_disc = disc.sqrt();
    let c_hi = (-a1 + sqrt_disc) / (2.0 * a2);
    let c_lo = (-a1 - sqrt_disc) / (2.0 * a2);
    assert!(
        (-1.0..=1.0).contains(&c_hi) && (-1.0..=1.0).contains(&c_lo),
        "both oracle roots must lie in [-1, 1] (got {c_hi}, {c_lo})"
    );
    (c_hi, c_lo)
}

/// Oracle edges `(start_s, end_s)` of window `window_index` within a tier.
/// Windows are ordered in time: even indices are overhead passes (centered
/// at `t = (pi/2 + 2 pi k) / n`, half-width `acos(c_overhead) / n`), odd
/// indices are antipodal crossings (centered at `t = (3 pi/2 + 2 pi k) / n`,
/// half-width `(pi - acos(c_antipodal)) / n`), with `k = window_index / 2`.
fn oracle_edges_s(gamma_eff_rad: f64, window_index: usize) -> (f64, f64) {
    let n = mean_motion_rad_s();
    let orbit = (window_index / 2) as f64;
    let (c_overhead, c_antipodal) = oracle_roots(gamma_eff_rad);
    if window_index.is_multiple_of(2) {
        let center = (-PHI0_RAD + 2.0 * std::f64::consts::PI * orbit) / n;
        let half = c_overhead.acos() / n;
        (center - half, center + half)
    } else {
        let center = (-PHI0_RAD + std::f64::consts::PI + 2.0 * std::f64::consts::PI * orbit) / n;
        let half = (std::f64::consts::PI - c_antipodal.acos()) / n;
        (center - half, center + half)
    }
}

// ---------------------------------------------------------------------------
// Artifact I/O
// ---------------------------------------------------------------------------

fn artifact_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../validation/baselines/leibniz_fov")
}

fn artifact_path() -> PathBuf {
    artifact_dir().join("fov_access_windows.csv")
}

fn regeneration_requested() -> bool {
    std::env::var("LEIBNIZ_WRITE_BASELINES").is_ok_and(|value| value == "1")
}

fn format_artifact(rows: &[BaselineRow]) -> String {
    let mut out = String::new();
    out.push_str(&format!("# scenario: {SCENARIO_ID}\n"));
    out.push_str(&format!("# generated: {GENERATED}\n"));
    out.push_str("# columns: tier,window_index,start_s,end_s,duration_s\n");
    out.push_str(
        "# tiers: 0 = geometric (commanded exact-nadir attitude, declared FOV), \
         1 = achieved (true attitude = nadir + 5 deg out-of-plane tilt, declared FOV); \
         windows per tier: even indices overhead passes, odd indices antipodal \
         through-Earth cone crossings (pure cone geometry, NO Earth occultation); \
         times are ET seconds relative to the scenario epoch\n",
    );
    for row in rows {
        out.push_str(&format!(
            "{:.17e},{:.17e},{:.17e},{:.17e},{:.17e}\n",
            row.tier, row.window_index, row.start_s, row.end_s, row.duration_s,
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
             LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_fov_m12",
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
            tier: fields[0],
            window_index: fields[1],
            start_s: fields[2],
            end_s: fields[3],
            duration_s: fields[4],
        });
    }
    rows
}

// ---------------------------------------------------------------------------
// Test 1: fresh run vs stored artifact (regeneration mode rewrites it)
// ---------------------------------------------------------------------------

#[test]
fn fov_access_baseline_matches_stored_artifact() {
    let fresh = run_baseline();
    assert_eq!(fresh.len(), 2 * WINDOWS_PER_TIER);

    if regeneration_requested() {
        write_artifact(&fresh);
        return;
    }

    let stored = read_artifact();
    assert_eq!(
        stored.len(),
        fresh.len(),
        "stored artifact row count must match the frozen tier/window layout"
    );
    // Window edges are Brent roots at tolerance 1e-6 s; the regression gate
    // matches that tolerance (same-environment reruns are bit-identical, so
    // any excess is a real behavior change).
    for (index, (fresh_row, stored_row)) in fresh.iter().zip(&stored).enumerate() {
        assert_eq!(
            fresh_row.tier, stored_row.tier,
            "row {index}: tier tag must match"
        );
        assert_eq!(
            fresh_row.window_index, stored_row.window_index,
            "row {index}: window index must match"
        );
        assert!(
            (fresh_row.start_s - stored_row.start_s).abs() < 1e-6,
            "row {index}: start {} vs stored {}",
            fresh_row.start_s,
            stored_row.start_s
        );
        assert!(
            (fresh_row.end_s - stored_row.end_s).abs() < 1e-6,
            "row {index}: end {} vs stored {}",
            fresh_row.end_s,
            stored_row.end_s
        );
        assert!(
            (fresh_row.duration_s - stored_row.duration_s).abs() < 2e-6,
            "row {index}: duration {} vs stored {}",
            fresh_row.duration_s,
            stored_row.duration_s
        );
    }
}

// ---------------------------------------------------------------------------
// Test 2: independent closed-form oracle on the STORED artifact
// ---------------------------------------------------------------------------

/// INDEPENDENT ORACLE: every stored window edge must match the closed-form
/// quadratic cone-crossing solution — geometric edges on the declared
/// half-angle `gamma`, achieved edges on the tilt-shrunk half-angle
/// `delta = acos(cos gamma / cos beta)`. A systematic error in the FOV
/// switching function, the attitude interpolation, or the frame chain
/// frozen into the CSV fails here even though the self-regression gate
/// cannot see it.
#[test]
fn fov_baseline_edges_match_closed_form_oracle() {
    let rows = if regeneration_requested() {
        // Regeneration mode: the sibling test rewrites the CSV concurrently;
        // gate the freshly computed rows instead of racing the file.
        run_baseline()
    } else {
        read_artifact()
    };
    assert_eq!(rows.len(), 2 * WINDOWS_PER_TIER);
    let delta = (GAMMA_RAD.cos() / BETA_RAD.cos()).acos();
    assert!(delta < GAMMA_RAD, "the tilt must shrink the half-angle");
    for row in &rows {
        let gamma_eff = if row.tier == 0.0 { GAMMA_RAD } else { delta };
        let pass = row.window_index as usize;
        let (start_oracle, end_oracle) = oracle_edges_s(gamma_eff, pass);
        assert!(
            (row.start_s - start_oracle).abs() <= 1e-3,
            "tier {} window {pass}: start {} vs closed-form oracle {start_oracle}",
            row.tier,
            row.start_s,
        );
        assert!(
            (row.end_s - end_oracle).abs() <= 1e-3,
            "tier {} window {pass}: end {} vs closed-form oracle {end_oracle}",
            row.tier,
            row.end_s,
        );
    }
}

// ---------------------------------------------------------------------------
// Test 3: artifact well-formedness
// ---------------------------------------------------------------------------

#[test]
fn fov_baseline_artifact_is_well_formed() {
    let rows = if regeneration_requested() {
        parse_artifact(&format_artifact(&run_baseline()))
    } else {
        read_artifact()
    };
    assert_eq!(
        rows.len(),
        2 * WINDOWS_PER_TIER,
        "artifact must carry exactly {} data rows",
        2 * WINDOWS_PER_TIER
    );
    for (index, row) in rows.iter().enumerate() {
        assert!(
            row.tier == 0.0 || row.tier == 1.0,
            "row {index}: tier must be 0 or 1, got {}",
            row.tier
        );
        for value in [row.window_index, row.start_s, row.end_s, row.duration_s] {
            assert!(value.is_finite(), "row {index}: all values must be finite");
        }
        assert!(
            row.end_s > row.start_s,
            "row {index}: window must have positive length"
        );
        assert!(
            (row.duration_s - (row.end_s - row.start_s)).abs() < 1e-9,
            "row {index}: duration column must equal end - start"
        );
    }
    // Within each tier, windows are ordered and disjoint; the achieved tier
    // is strictly contained in the geometric tier window-by-window.
    for tier in [0.0, 1.0] {
        let tier_rows: Vec<&BaselineRow> = rows.iter().filter(|r| r.tier == tier).collect();
        assert_eq!(tier_rows.len(), WINDOWS_PER_TIER);
        for pair in tier_rows.windows(2) {
            assert!(
                pair[1].start_s > pair[0].end_s,
                "tier {tier}: windows must be ordered and disjoint"
            );
        }
    }
    for pass in 0..WINDOWS_PER_TIER {
        let geometric = rows
            .iter()
            .find(|r| r.tier == 0.0 && r.window_index == pass as f64)
            .expect("geometric window exists");
        let achieved = rows
            .iter()
            .find(|r| r.tier == 1.0 && r.window_index == pass as f64)
            .expect("achieved window exists");
        assert!(
            achieved.start_s > geometric.start_s && achieved.end_s < geometric.end_s,
            "pass {pass}: the achieved window must be strictly inside the geometric window"
        );
    }
}

// ---------------------------------------------------------------------------
// Test 4: bit-identical determinism
// ---------------------------------------------------------------------------

#[test]
fn fov_baseline_run_is_deterministic() {
    // Two fully independent fixture builds; no RNG anywhere in the path, so
    // the edges must be f64::to_bits-identical.
    let first = run_baseline();
    let second = run_baseline();
    assert_eq!(first.len(), second.len());
    for (index, (a, b)) in first.iter().zip(&second).enumerate() {
        assert_eq!(
            a.start_s.to_bits(),
            b.start_s.to_bits(),
            "row {index}: start must be bit-identical"
        );
        assert_eq!(
            a.end_s.to_bits(),
            b.end_s.to_bits(),
            "row {index}: end must be bit-identical"
        );
    }
}
