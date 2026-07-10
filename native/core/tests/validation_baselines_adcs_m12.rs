//! ADCS baseline regression guards (M12, OWNER: m12-adcs-baselines).
//!
//! External comparison tools (Basilisk, NASA-42) cannot run in this
//! environment, so this file computes and FREEZES Leibniz-side baseline
//! trajectories for the two documented attitude scenarios and guards them
//! with native regression tests against the CSV artifacts in
//! `validation/baselines/leibniz_adcs/`:
//!
//! - `detumble_bdot.csv` — closed-loop B-dot magnetic detumble (the M6
//!   milestone scenario plus a gravity-gradient truth torque), driven
//!   through the unified ADCS component harness, no `Context` needed;
//! - `gg_capture_libration.csv` — open-loop gravity-gradient capture /
//!   libration of a GG-stable spacecraft, driven through the
//!   the unified `Simulation::run` public API (mock-SPICE fixture pattern from
//!   `native/core/tests/attitude_actuators_m3.rs`).
//!
//! The magnetic scenario deliberately uses the DIPOLE field (3 published
//! IGRF-14 degree-1 coefficients), NOT full IGRF, so it is trivially
//! reproducible in Basilisk/NASA-42 and carries no dependency on the IGRF
//! work; scenario B uses no magnetic field at all.
//!
//! REGENERATION MODE: `LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core
//! --test validation_baselines_adcs_m12` rewrites the CSVs (creating the
//! directory) and passes; otherwise the stored CSVs are parsed and compared
//! against a fresh run within 1e-9 per component. Same-environment reruns
//! are bit-identical (the M4/M6 determinism invariant), so any tolerance
//! failure signals a real behavior change — the frozen 1e-9 gates are the
//! point of the baseline. Cross-platform, the tolerances absorb libm
//! sin/cos differences.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (v_I = C_BI(q) v_B); translational km, km/s; rotational
//! SI (rad, rad/s, N*m, kg*m^2); seeded RNG substreams from `math/rng.rs`
//! only.
//!
//! This file compiles as a separate crate: only `pub` items of native-core
//! are reachable.
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number, the frozen GENERATED
//! stamps, and the committed CSV baselines are byte-for-byte unchanged (the
//! guards pass without `LEIBNIZ_WRITE_BASELINES`).

use std::{fs, path::PathBuf};

use native_core::{
    adcs::{
        AocsEnvironmentSpec, BdotConfig, ControllerConfig, EstimatorConfig, GuidanceModeConfig,
        ModeTimeline, ModeTimelineEntry, SensorSuiteSpec, WheelAllocatorConfig,
    },
    analysis::adcs::AdcsTelemetryView,
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig},
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::{bodies::BodyRegistry, magnetics::MagneticFieldConfig, spice::SpiceBackend},
    math::numerics::{
        math::norm3,
        quaternion::{
            QUAT_IDENTITY, Quat, quat_error, quat_from_axis_angle, quat_from_dcm, quat_mul,
            quat_rotation_vector,
        },
    },
    mission::{
        attitude::{AttitudeSubsystem, MagnetorquerSpec, MassProperties, ReactionWheelSpec},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context, errors::LeibnizResult, rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationSpec,
    },
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, AocsComponentRunRequest, default_truth_integrator,
    run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Frozen shared constants
// ---------------------------------------------------------------------------

/// Nominal Earth gravitational parameter, km^3/s^2 (frozen; deliberately the
/// plan's textbook value, NOT the body-catalog value, so external tools can
/// reproduce it exactly).
const MU_KM3_S2: f64 = 398600.4418;
/// Circular reference orbit radius, km.
const ORBIT_RADIUS_KM: f64 = 7000.0;
/// Frozen generation stamp written into the CSV headers (fixed so
/// regeneration of unchanged physics produces a byte-identical artifact).
/// Bumped 2026-07-03 -> 2026-07-08 at K8 (kernel unification): the detumble
/// artifact was re-frozen through the unified lane dynamics writer with a
/// ULP-level oracle-verified delta (max 3.0e-12 per quaternion column,
/// 2.9e-14 rad/s per omega column); gg_capture data rows are unchanged.
const GENERATED: &str = "2026-07-08";
/// Body wheel/MTQ axes: x, y, z.
const TRIAD_AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Circular speed at the reference radius, km/s.
fn circular_speed_km_s() -> f64 {
    (MU_KM3_S2 / ORBIT_RADIUS_KM).sqrt()
}

/// Mean motion of the 7000 km circular reference orbit, rad/s
/// (~1.0780e-3; period ~5828.5 s).
fn mean_motion_rad_s() -> f64 {
    (MU_KM3_S2 / ORBIT_RADIUS_KM.powi(3)).sqrt()
}

// ---------------------------------------------------------------------------
// Artifact plumbing
// ---------------------------------------------------------------------------

fn baseline_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../validation/baselines/leibniz_adcs")
}

/// Regeneration mode: `LEIBNIZ_WRITE_BASELINES=1` rewrites the artifacts.
fn write_mode() -> bool {
    std::env::var("LEIBNIZ_WRITE_BASELINES").is_ok_and(|value| value == "1")
}

/// Render `# `-prefixed header comment lines plus `{:.17e}`-formatted,
/// comma-separated data rows.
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
             validation_baselines_adcs_m12): {error}",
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
// SCENARIO A — detumble_bdot (closed loop)
//
// Exactly the M6 milestone detumble fixture
// (native/core/tests/adcs_closed_loop_m6.rs, fn detumble_request) PLUS one
// delta: a GravityGradient truth torque so the environment is physically
// complete for external comparison. The fixture values below are copies —
// the M6 file stays untouched.
// ---------------------------------------------------------------------------

const DETUMBLE_FILE: &str = "detumble_bdot.csv";
/// Inertia diagonal of the plan-frozen detumble spacecraft, kg*m^2.
const DETUMBLE_INERTIA_DIAG: [f64; 3] = [10.0, 10.0, 8.0];
/// Control tick, s, and tick count: 3300 x 5 s = 16500 s.
const DETUMBLE_DT_S: f64 = 5.0;
const DETUMBLE_TICKS: usize = 3300;
/// B-dot gain, A*m^2*s/T (the M6 tuned value).
const DETUMBLE_GAIN: f64 = 8.0e6;
/// B-dot derivative low-pass filter time constant, s.
const DETUMBLE_FILTER_TAU_S: f64 = 20.0;
/// Per-magnetorquer dipole limit, A*m^2.
const DETUMBLE_MTQ_MAX_DIPOLE_A_M2: f64 = 30.0;
/// Initial tumble magnitude, rad/s (5 deg/s about unit([1, 1, 1])).
const DETUMBLE_OMEGA0_RAD_S: f64 = 0.087266;
/// Orbit inclination, deg.
const DETUMBLE_INCLINATION_DEG: f64 = 55.0;
/// Determinism seed.
const DETUMBLE_SEED: u64 = 42;
/// Baseline decimation: every 10th telemetry sample plus the final sample.
const DETUMBLE_DECIMATION: usize = 10;

fn detumble_mass_properties() -> MassProperties {
    MassProperties::new(
        [
            [DETUMBLE_INERTIA_DIAG[0], 0.0, 0.0],
            [0.0, DETUMBLE_INERTIA_DIAG[1], 0.0],
            [0.0, 0.0, DETUMBLE_INERTIA_DIAG[2]],
        ],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

fn dipole_field() -> MagneticFieldConfig {
    MagneticFieldConfig::Dipole {
        epoch_decimal_year: 2025.0,
        gmst0_rad: 0.0,
    }
}

/// 3 orthogonal idle wheels (rw-i: max torque 0.2 N*m, max momentum
/// 50 N*m*s, rotor inertia 0.05 kg*m^2) plus 3 orthogonal magnetorquers
/// (mtq-i: max dipole 30 A*m^2) and the truth-side dipole field.
fn detumble_suite() -> ActuatorSuiteSpec {
    ActuatorSuiteSpec {
        reaction_wheels: TRIAD_AXES
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect(),
        magnetorquers: TRIAD_AXES
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                MagnetorquerSpec::new(format!("mtq-{i}"), axis, DETUMBLE_MTQ_MAX_DIPOLE_A_M2)
                    .expect("mtq spec builds")
            })
            .collect(),
        magnetic_field: Some(dipole_field()),
        rcs: None,
        cmgs: Vec::new(),
    }
}

/// Kepler reference orbit: 7000 km circular at 55 deg inclination.
fn inclined_kepler() -> ReferenceOrbit {
    let v = circular_speed_km_s();
    let (sin_i, cos_i) = DETUMBLE_INCLINATION_DEG.to_radians().sin_cos();
    ReferenceOrbit::Kepler {
        mu_km3_s2: MU_KM3_S2,
        r0_km: [ORBIT_RADIUS_KM, 0.0, 0.0],
        v0_km_s: [0.0, v * cos_i, v * sin_i],
    }
}

/// The frozen scenario-A request: the M6 detumble fixture plus the
/// gravity-gradient truth torque.
fn detumble_request() -> AocsComponentRunRequest {
    AocsComponentRunRequest {
        rigid_body: RigidBodySpec {
            mass_properties: detumble_mass_properties(),
            layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
            torques: vec![TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_KM3_S2,
            }],
            reference_orbit: Some(inclined_kepler()),
            actuators: Some(detumble_suite()),
        },
        t_start_s: 0.0,
        control_dt_s: DETUMBLE_DT_S,
        tick_count: DETUMBLE_TICKS,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec {
            magnetic_field: Some(dipole_field()),
            ..AocsEnvironmentSpec::default()
        },
        guidance: ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::Detumble,
        }])
        .expect("timeline builds"),
        controller: ControllerConfig::Bdot {
            config: BdotConfig {
                gain_a_m2_s_per_t: DETUMBLE_GAIN,
                filter_time_constant_s: DETUMBLE_FILTER_TAU_S,
            },
        },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: DETUMBLE_SEED,
    }
}

/// The frozen scenario-A lane truth: the K5-relocated initial-state seeds
/// and truth-segment integrator (values moved verbatim from the request).
fn detumble_truth() -> AdcsHarnessTruth {
    let axis = 1.0 / 3.0_f64.sqrt();
    AdcsHarnessTruth {
        q0_bi: QUAT_IDENTITY,
        omega0_b_rad_s: [DETUMBLE_OMEGA0_RAD_S * axis; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    }
}

/// Decimated baseline rows: `t_s, qw, qx, qy, qz, wx, wy, wz` for every
/// 10th telemetry sample plus the final sample.
fn detumble_rows(view: &AdcsTelemetryView) -> Vec<Vec<f64>> {
    let last = view.len() - 1;
    let mut indices: Vec<usize> = (0..view.len()).step_by(DETUMBLE_DECIMATION).collect();
    if *indices.last().expect("samples exist") != last {
        indices.push(last);
    }
    indices
        .into_iter()
        .map(|sample| {
            let q = view.q_true_bi[sample];
            let w = view.omega_true_b_rad_s[sample];
            vec![
                view.times_s[sample],
                q[0],
                q[1],
                q[2],
                q[3],
                w[0],
                w[1],
                w[2],
            ]
        })
        .collect()
}

fn detumble_header() -> Vec<String> {
    vec![
        "scenario: detumble_bdot (Leibniz ADCS baseline, M12)".to_string(),
        format!("generated: {GENERATED} (LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_adcs_m12)"),
        "columns: t_s,qw,qx,qy,qz,wx_rad_s,wy_rad_s,wz_rad_s (q_true_bi scalar-first Hamilton body-to-inertial; omega_true_b)".to_string(),
        "sampling: every 10th telemetry sample (control_dt 5 s) plus the final sample".to_string(),
        "reproduction: see validation/baselines/leibniz_adcs/README.md".to_string(),
    ]
}

#[test]
fn detumble_bdot_baseline_matches_stored_artifact() {
    let response = run_adcs_component_attitude_only(detumble_request(), detumble_truth())
        .expect("closed-loop run succeeds");
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    assert_eq!(view.len(), DETUMBLE_TICKS + 1, "tick_count + 1 samples");

    // (a) Sanity: the detumble reaches the bound. The M6 milestone bound
    // (1.7453e-3 rad/s, 0.1 deg/s) is relaxed to 2.0e-3 for the added
    // gravity-gradient truth torque.
    let window_ticks = 400;
    let window = &view.omega_true_b_rad_s[view.omega_true_b_rad_s.len() - window_ticks..];
    let window_min_omega = window
        .iter()
        .map(|&omega| norm3(omega))
        .fold(f64::INFINITY, f64::min);
    assert!(
        window_min_omega <= 2.0e-3,
        "min |omega| = {window_min_omega} rad/s over the final {window_ticks} \
         ticks must be at most 2.0e-3 (the M6 0.1 deg/s bound relaxed for the \
         added gravity-gradient torque)",
    );

    // Non-divergence: successive 200-tick window maxima of |omega| never
    // exceed 1.05x the previous window's max.
    let window_maxima: Vec<f64> = view
        .omega_true_b_rad_s
        .chunks(200)
        .map(|chunk| {
            chunk
                .iter()
                .map(|&omega| norm3(omega))
                .fold(0.0_f64, f64::max)
        })
        .collect();
    for (index, pair) in window_maxima.windows(2).enumerate() {
        assert!(
            pair[1] <= 1.05 * pair[0],
            "window {} max |omega| = {} must be at most 1.05x the previous \
             window's max {} (monotone-ish detumble, no divergence)",
            index + 1,
            pair[1],
            pair[0],
        );
    }

    // (b) Regeneration / regression against the frozen artifact.
    let fresh = detumble_rows(view);
    if write_mode() {
        write_baseline(DETUMBLE_FILE, &detumble_header(), &fresh);
        return;
    }
    let stored = read_baseline(DETUMBLE_FILE);
    assert_rows_match(DETUMBLE_FILE, &stored, &fresh, 1.0e-9);
}

// ---------------------------------------------------------------------------
// SCENARIO B — gg_capture_libration (open loop, Simulation::run)
//
// Gravity-gradient capture / libration of a GG-stable spacecraft on an
// attitude-only layout (public-API fixture pattern of
// native/core/tests/attitude_actuators_m3.rs).
// ---------------------------------------------------------------------------

const GG_FILE: &str = "gg_capture_libration.csv";
/// Inertia diagonal, kg*m^2: body x along-track, body y negative orbit
/// normal, body z nadir — the GG-stable arrangement (Iz < Iy < Ix is not
/// required; stability needs I_pitch between the others per the standard
/// GG condition, satisfied here).
const GG_INERTIA_DIAG: [f64; 3] = [120.0, 100.0, 80.0];
/// LAYOUT NOTE (documented deviation from the original attitude-only plan):
/// Unified lane composition rejects attitude-only layouts
/// ("propagate them at the dynamics layer", request.rs), and the dynamics
/// layer is pub(crate) — unreachable from an integration test. Scenario B
/// therefore uses the COUPLED actuator-free layout `(true, false, 0, 0)`
/// exactly like the M3 fixture this test mirrors: the two-body base
/// propagates the frozen circular orbit and the gravity-gradient torque
/// samples the LIVE propagated position (physically equivalent to the
/// reference-orbit formulation for this exactly circular orbit).
///
/// The coupled two-body base resolves mu from the body catalog
/// (398600.435507 km^3/s^2, fetched bit-for-bit below), so the initial
/// circular velocity and the LVLH reference rate use the catalog value,
/// while the gravity-gradient torque coefficient stays at the frozen
/// nominal 398600.4418. The 1.6e-8 relative difference is orders of
/// magnitude below every tolerance in this file and is documented in the
/// baseline README for external reproduction.
/// Initial pitch offset about body y, rad (exactly 2 deg; the literal is
/// the plan-frozen reproduction value, kept verbatim for external tools).
#[expect(
    clippy::excessive_precision,
    reason = "plan-frozen literal, documented verbatim in the baseline README"
)]
const GG_PITCH_OFFSET_RAD: f64 = 0.034906585039886591;
/// Sample grid: t = 0, 30, ..., 17490 s (584 points, about 3 orbits).
const GG_SAMPLE_DT_S: f64 = 30.0;
const GG_SAMPLE_COUNT: usize = 584;

struct BaselineSpice;

impl SpiceBackend for BaselineSpice {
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

fn earth_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth").expect("earth body id builds")),
        vec![BodyRegistryKey::new("earth").expect("earth body id builds")],
        Vec::new(),
    )
    .expect("two-body earth scenario builds")
}

/// Body-catalog gravitational parameter for Earth (km^3/s^2). The coupled
/// two-body base resolves mu from this catalog, so the circular velocity
/// and the LVLH reference rate must use the same value bit-for-bit (M3
/// fixture convention).
fn orbit_mu_km3_s2() -> f64 {
    BodyRegistry::default_solar_system()
        .get("earth")
        .expect("earth exists in the default catalog")
        .mu_km3_s2
}

/// LVLH reference rate = the coupled orbit's mean motion, rad/s.
fn gg_orbit_rate_rad_s() -> f64 {
    (orbit_mu_km3_s2() / ORBIT_RADIUS_KM.powi(3)).sqrt()
}

/// Coupled actuator-free layout: [r(3), v(3), q(4), omega(3)], dim 13
/// (see the LAYOUT NOTE above).
fn gg_layout() -> RigidBodyLayout {
    RigidBodyLayout::new(true, false, 0, 0).expect("coupled rigid-body layout builds")
}

/// Analytic LVLH reference DCM at orbit angle `ph` = n*t. Columns (images of
/// the body axes in inertial): x_b = (-sin ph, cos ph, 0) along-track,
/// y_b = (0, 0, -1) negative orbit normal, z_b = (-cos ph, -sin ph, 0) nadir.
fn lvlh_dcm_at(ph: f64) -> [[f64; 3]; 3] {
    let (sin_ph, cos_ph) = ph.sin_cos();
    [
        [-sin_ph, 0.0, -cos_ph],
        [cos_ph, 0.0, -sin_ph],
        [0.0, -1.0, 0.0],
    ]
}

/// Initial attitude: LVLH-aligned at ph = 0, composed with a 2 deg pitch
/// offset about body y.
fn gg_initial_quat() -> Quat {
    let q_lvlh = quat_from_dcm(lvlh_dcm_at(0.0)).expect("LVLH DCM is a proper rotation");
    let q_offset = quat_from_axis_angle([0.0, 1.0, 0.0], GG_PITCH_OFFSET_RAD)
        .expect("pitch-offset quat builds");
    quat_mul(q_lvlh, q_offset)
}

/// Plan-frozen integrator: DOP853 rtol 1e-10 atol 1e-12.
fn dop853() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 4,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: 1.0e6,
        min_step: 1.0e-12,
        max_steps: 1_000_000,
    }
}

fn gg_spec() -> Validated<SimulationSpec> {
    let layout = gg_layout();
    let n = gg_orbit_rate_rad_s();
    // Exactly circular initial state under the coupled two-body base
    // (catalog mu, bit-for-bit).
    let v0_km_s = (orbit_mu_km3_s2() / ORBIT_RADIUS_KM).sqrt();
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        layout,
        Some(([ORBIT_RADIUS_KM, 0.0, 0.0], [0.0, v0_km_s, 0.0])),
        None,
        gg_initial_quat(),
        [0.0, -n, 0.0],
        Vec::new(),
        Vec::new(),
    )
    .expect("coupled rigid-body state builds");
    let mass_properties = MassProperties::new(
        [
            [GG_INERTIA_DIAG[0], 0.0, 0.0],
            [0.0, GG_INERTIA_DIAG[1], 0.0],
            [0.0, 0.0, GG_INERTIA_DIAG[2]],
        ],
        [0.0; 3],
    )
    .expect("SPD inertia builds");
    let t_eval: Vec<f64> = (0..GG_SAMPLE_COUNT)
        .map(|index| index as f64 * GG_SAMPLE_DT_S)
        .collect();
    let options = PropagationOptions::new(
        t_eval,
        dop853(),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("propagation options build");
    // Spacecraft physical properties are inert placeholders here: the
    // attitude-only rigid-body propagation never consults them (no drag,
    // no SRP, no mass state).
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build"),
    )
    .expect("spacecraft builds")
    .with_attitude(AttitudeSubsystem::new(mass_properties))
    .expect("attitude subsystem attaches");
    let dynamics =
        LaneDynamicsSpec::scenario().with_torques(vec![TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_KM3_S2,
        }]);
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("gg-capture").expect("object id builds"),
        spacecraft,
        state,
        dynamics,
    )
    .expect("gravity-gradient lane builds");
    SimulationSpec::new(earth_scenario(), vec![object], options)
        .expect("gravity-gradient simulation spec builds")
}

/// One fresh scenario-B run: rows `t_s, qw, qx, qy, qz, wx, wy, wz,
/// pitch_rad` at every sample. The pitch libration angle is the body-y
/// component of the rotation vector of dq = quat_error(q_ref, q_sample)
/// against the analytic LVLH reference; roll/yaw are components 0 and 2.
fn gg_rows() -> Vec<Vec<f64>> {
    let spice = BaselineSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = Simulation::run(gg_spec(), ctx, None)
        .expect("coupled gravity-gradient simulation succeeds");
    let trajectory = run
        .trajectory_analysis()
        .trajectory("gg-capture")
        .expect("gravity-gradient trajectory exists");
    let layout = gg_layout();
    let dim = layout.dim();
    assert_eq!(dim, 13, "coupled actuator-free layout dim");
    let quat_offset = layout.quat_offset();
    let omega_offset = layout.omega_offset();
    let times = trajectory.times();
    assert_eq!(times.len(), GG_SAMPLE_COUNT, "one row per requested sample");
    for (index, &t) in times.iter().enumerate() {
        let expected = index as f64 * GG_SAMPLE_DT_S;
        assert!(
            (t - expected).abs() <= 1.0e-9,
            "sample {index}: trajectory time {t} must land on the requested \
             grid point {expected}",
        );
    }
    let states = trajectory.states_flat();
    let n = gg_orbit_rate_rad_s();
    times
        .iter()
        .enumerate()
        .map(|(index, &t)| {
            let row = &states[index * dim..(index + 1) * dim];
            let q: Quat = [
                row[quat_offset],
                row[quat_offset + 1],
                row[quat_offset + 2],
                row[quat_offset + 3],
            ];
            let w = [
                row[omega_offset],
                row[omega_offset + 1],
                row[omega_offset + 2],
            ];
            let q_ref = quat_from_dcm(lvlh_dcm_at(n * t))
                .expect("analytic LVLH reference DCM is a proper rotation");
            let rotation = quat_rotation_vector(quat_error(q_ref, q));
            // Pitch decoupling: planar libration about a principal axis is
            // an exact invariant subspace, so roll/yaw stay at integration
            // noise. Asserted here (per-sample) rather than on stored rows.
            assert!(
                rotation[0].abs() < 1.0e-3 && rotation[2].abs() < 1.0e-3,
                "sample {index} (t = {t} s): roll {} / yaw {} rad must stay \
                 below 1e-3 (pitch-decoupled planar libration)",
                rotation[0],
                rotation[2],
            );
            vec![t, q[0], q[1], q[2], q[3], w[0], w[1], w[2], rotation[1]]
        })
        .collect()
}

fn gg_header() -> Vec<String> {
    vec![
        "scenario: gg_capture_libration (Leibniz ADCS baseline, M12)".to_string(),
        format!("generated: {GENERATED} (LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_adcs_m12)"),
        "columns: t_s,qw,qx,qy,qz,wx_rad_s,wy_rad_s,wz_rad_s,pitch_rad (q scalar-first Hamilton body-to-inertial; omega body rad/s; pitch = LVLH-relative rotation-vector y component)".to_string(),
        "sampling: every sample, t = 0, 30, ..., 17490 s (584 points)".to_string(),
        "reproduction: see validation/baselines/leibniz_adcs/README.md".to_string(),
    ]
}

/// Linearly interpolated zero crossings of pitch(t).
fn pitch_zero_crossings(rows: &[Vec<f64>]) -> Vec<f64> {
    let mut crossings = Vec::new();
    for pair in rows.windows(2) {
        let (t0, p0) = (pair[0][0], pair[0][8]);
        let (t1, p1) = (pair[1][0], pair[1][8]);
        if p0 == 0.0 {
            crossings.push(t0);
        } else if p0 * p1 < 0.0 {
            crossings.push(t0 + (t1 - t0) * p0 / (p0 - p1));
        }
    }
    crossings
}

#[test]
fn gg_capture_libration_baseline_matches_stored_artifact() {
    let fresh = gg_rows();
    let n = mean_motion_rad_s();
    // Linearized pitch-libration frequency of the GG-stable spacecraft:
    // omega_lib = n * sqrt(3 (Ix - Iz) / Iy) = n * sqrt(1.2).
    let omega_analytic =
        n * (3.0 * (GG_INERTIA_DIAG[0] - GG_INERTIA_DIAG[2]) / GG_INERTIA_DIAG[1]).sqrt();

    // (a) MILESTONE-GRADE physics oracle: measured libration angular
    // frequency from averaged zero-crossing half-periods, relative 1e-3.
    let crossings = pitch_zero_crossings(&fresh);
    assert!(
        crossings.len() >= 4,
        "at least 4 pitch zero crossings expected over ~3.3 libration \
         periods, got {}",
        crossings.len(),
    );
    let half_periods: Vec<f64> = crossings.windows(2).map(|pair| pair[1] - pair[0]).collect();
    let mean_half_period = half_periods.iter().sum::<f64>() / half_periods.len() as f64;
    let omega_measured = std::f64::consts::PI / mean_half_period;
    let relative_error = (omega_measured - omega_analytic).abs() / omega_analytic;
    assert!(
        relative_error <= 1.0e-3,
        "measured libration frequency {omega_measured} rad/s must match the \
         analytic n*sqrt(1.2) = {omega_analytic} rad/s within relative 1e-3 \
         (got {relative_error:.3e})",
    );

    // (b) Undamped capture libration: max |pitch| at most 0.040 rad over
    // the run, and at least 0.030 rad inside every complete
    // libration-period-length window (no decay, no divergence).
    let max_pitch = fresh.iter().map(|row| row[8].abs()).fold(0.0_f64, f64::max);
    assert!(
        max_pitch <= 0.040,
        "max |pitch| = {max_pitch} rad must stay at most 0.040 (2 deg \
         initial offset, energy-bounded libration)",
    );
    let libration_period_s = 2.0 * std::f64::consts::PI / omega_analytic;
    let t_end = fresh.last().expect("rows exist")[0];
    let mut window_index = 0;
    while (window_index + 1) as f64 * libration_period_s <= t_end {
        let (start, end) = (
            window_index as f64 * libration_period_s,
            (window_index + 1) as f64 * libration_period_s,
        );
        let window_max = fresh
            .iter()
            .filter(|row| row[0] >= start && row[0] < end)
            .map(|row| row[8].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            window_max >= 0.030,
            "libration window {window_index} ([{start}, {end}) s): max \
             |pitch| = {window_max} rad must be at least 0.030 (undamped \
             libration, no decay)",
        );
        window_index += 1;
    }
    assert!(window_index >= 3, "at least 3 complete libration windows");

    // (c) Pitch decoupling (roll/yaw below 1e-3 rad at every sample) is
    // asserted per-sample inside gg_rows().

    // (d) Regeneration / regression against the frozen artifact.
    if write_mode() {
        write_baseline(GG_FILE, &gg_header(), &fresh);
        return;
    }
    let stored = read_baseline(GG_FILE);
    assert_rows_match(GG_FILE, &stored, &fresh, 1.0e-9);
}

// ---------------------------------------------------------------------------
// INDEPENDENT ORACLE — nonlinear gravity-gradient pendulum (scenario B)
// ---------------------------------------------------------------------------

/// For the exactly circular orbit of scenario B the planar pitch libration
/// obeys the closed pendulum equation
///
/// `theta'' = -3 (mu_t / R^3) ((Ix - Iz) / Iy) sin(theta) cos(theta)`
///
/// with `mu_t` the FROZEN gravity-gradient torque mu (398600.4418; the
/// catalog orbit mu never enters: the LVLH reference rotates uniformly, so
/// `theta'' = alpha''` and the initial relative rate is exactly zero because
/// `omega0 = [0, -n, 0]` matches the LVLH rate). Fixed-step RK4 on this
/// scalar ODE — sharing NO code with the production attitude dynamics.
fn pendulum_pitch_reference() -> Vec<f64> {
    let k = 3.0
        * (MU_KM3_S2 / ORBIT_RADIUS_KM.powi(3))
        * ((GG_INERTIA_DIAG[0] - GG_INERTIA_DIAG[2]) / GG_INERTIA_DIAG[1]);
    let accel = |theta: f64| -k * theta.sin() * theta.cos();
    // 256 RK4 substeps per 30 s sample: local truncation error is orders of
    // magnitude below the comparison gate.
    let substeps = 256;
    let h = GG_SAMPLE_DT_S / substeps as f64;
    let mut theta = GG_PITCH_OFFSET_RAD;
    let mut theta_dot = 0.0_f64;
    let mut samples = Vec::with_capacity(GG_SAMPLE_COUNT);
    samples.push(theta);
    for _ in 1..GG_SAMPLE_COUNT {
        for _ in 0..substeps {
            let k1_t = theta_dot;
            let k1_w = accel(theta);
            let k2_t = theta_dot + 0.5 * h * k1_w;
            let k2_w = accel(theta + 0.5 * h * k1_t);
            let k3_t = theta_dot + 0.5 * h * k2_w;
            let k3_w = accel(theta + 0.5 * h * k2_t);
            let k4_t = theta_dot + h * k3_w;
            let k4_w = accel(theta + h * k3_t);
            theta += h / 6.0 * (k1_t + 2.0 * k2_t + 2.0 * k3_t + k4_t);
            theta_dot += h / 6.0 * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w);
        }
        samples.push(theta);
    }
    samples
}

/// INDEPENDENT ORACLE: the stored gg_capture_libration pitch column must
/// match a from-scratch integration of the nonlinear gravity-gradient
/// pendulum equation. A systematic error in the attitude EOM, the
/// gravity-gradient torque, or the LVLH frame chain frozen into the CSV
/// fails here even though the self-regression gate cannot see it.
#[test]
fn gg_baseline_pitch_matches_independent_pendulum_oracle() {
    let rows = if write_mode() {
        // Regeneration mode: the sibling test rewrites the CSV concurrently;
        // gate the freshly computed rows instead of racing the file.
        gg_rows()
    } else {
        read_baseline(GG_FILE)
    };
    assert_eq!(rows.len(), GG_SAMPLE_COUNT, "one row per frozen sample");
    let reference = pendulum_pitch_reference();
    for (index, (row, &theta_ref)) in rows.iter().zip(&reference).enumerate() {
        let pitch = row[8];
        assert!(
            (pitch - theta_ref).abs() <= 1.0e-9,
            "sample {index} (t = {} s): artifact pitch {pitch} rad vs \
             independent pendulum oracle {theta_ref} rad (|err| = {:.3e} > 1e-9)",
            row[0],
            (pitch - theta_ref).abs(),
        );
    }
}

// ---------------------------------------------------------------------------
// STORED-ARTIFACT PHYSICS GATES — detumble energy decay (scenario A)
// ---------------------------------------------------------------------------

/// Physics invariants asserted on the STORED detumble artifact itself (the
/// fresh-run sanity gates live in the scenario test): B-dot detumbling must
/// dissipate rotational kinetic energy, the quaternion column must stay
/// unit-norm, and the run must end below the detumble bound. A corrupted or
/// physically wrong frozen CSV fails here independently of the regression
/// comparison.
#[test]
fn detumble_baseline_artifact_satisfies_energy_decay_physics() {
    if write_mode() {
        // Regeneration mode: the scenario test may be rewriting the CSV
        // concurrently in this same binary; skip the read-side checks.
        return;
    }
    let rows = read_baseline(DETUMBLE_FILE);
    let energy = |row: &Vec<f64>| {
        0.5 * (DETUMBLE_INERTIA_DIAG[0] * row[5] * row[5]
            + DETUMBLE_INERTIA_DIAG[1] * row[6] * row[6]
            + DETUMBLE_INERTIA_DIAG[2] * row[7] * row[7])
    };

    // Unit quaternion per row (renormalized truth state, 1e-9 gate).
    for (index, row) in rows.iter().enumerate() {
        let norm = (row[1] * row[1] + row[2] * row[2] + row[3] * row[3] + row[4] * row[4]).sqrt();
        assert!(
            (norm - 1.0).abs() <= 1.0e-9,
            "row {index}: |q| = {norm} must be 1 within 1e-9",
        );
    }

    // Overall decay: the final row's kinetic energy is far below the initial
    // tumble energy (>= 99.9 percent dissipated).
    let e0 = energy(&rows[0]);
    let e_final = energy(rows.last().expect("rows exist"));
    assert!(
        e0 > 0.0,
        "initial tumble energy must be positive (got {e0})",
    );
    assert!(
        e_final <= 1.0e-3 * e0,
        "final kinetic energy {e_final} J must be at most 0.1 percent of the \
         initial {e0} J (B-dot dissipation)",
    );

    // Window-wise non-divergence on the artifact rows (20-row windows over
    // the decimated series, same 1.05 growth bound as the fresh-run gate).
    let window_maxima: Vec<f64> = rows
        .chunks(20)
        .map(|chunk| chunk.iter().map(energy).fold(0.0_f64, f64::max))
        .collect();
    for (index, pair) in window_maxima.windows(2).enumerate() {
        assert!(
            pair[1] <= 1.05 * pair[0],
            "window {}: max energy {} must be at most 1.05x the previous \
             window's max {} (monotone-ish decay, no divergence)",
            index + 1,
            pair[1],
            pair[0],
        );
    }

    // End state below the detumble bound (matches the fresh-run gate).
    let last = rows.last().expect("rows exist");
    let omega_final = (last[5] * last[5] + last[6] * last[6] + last[7] * last[7]).sqrt();
    assert!(
        omega_final <= 2.0e-3,
        "final |omega| = {omega_final} rad/s must be at most 2.0e-3",
    );
}

// ---------------------------------------------------------------------------
// Artifact well-formedness
// ---------------------------------------------------------------------------

#[test]
fn baseline_artifacts_are_well_formed() {
    if write_mode() {
        // Regeneration mode: the scenario tests may be rewriting the CSVs
        // concurrently in this same test binary; skip the read-side checks.
        return;
    }
    for (file_name, expected_columns) in [(DETUMBLE_FILE, 8), (GG_FILE, 9)] {
        let rows = read_baseline(file_name);
        assert!(
            rows.len() >= 300,
            "{file_name}: at least 300 data rows expected, got {}",
            rows.len(),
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
    }
}
