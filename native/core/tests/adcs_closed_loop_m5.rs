//! M5 closed-loop (sensors + MEKF) integration tests: cadence, dropout
//! logging, navigation telemetry, determinism, and the segment-overhead
//! perf guard.
//!
//! OWNER: m5-closed-loop. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial; SI rotational units; frozen FSW
//! tick order sense -> estimate -> guide -> control -> allocate with the
//! M5 interior gyro sub-sample cadence; determinism (identical requests
//! give bit-identical telemetry AND navigation telemetry, now with live
//! RNG draws).
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number and the M5
//! pointing/estimation tolerances are byte-for-byte unchanged.

use std::time::{Duration, Instant};

use native_core::{
    adcs::{
        AocsComponentRunResponse, AocsEnvironmentSpec, ControllerConfig, EstimatorConfig,
        GuidanceModeConfig, InitialAttitude, MekfConfig, ModeTimeline, ModeTimelineEntry, PdGains,
        SensorSuiteSpec, SunModelSpec, WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    math::numerics::{
        math::norm3,
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
    },
    mission::attitude::{GyroSpec, MassProperties, ReactionWheelSpec, StarTrackerSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, AocsComponentRunRequest, default_truth_integrator,
    run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Shared fixture (plan-frozen M5 closed-loop scenario)
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;
const CONTROL_DT_S: f64 = 0.1;

fn mass_properties() -> MassProperties {
    MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

/// Three wheels on the body axes x, y, z: 0.2 N*m, 50 N*m*s, 0.05 kg*m^2.
fn wheel_suite() -> ActuatorSuiteSpec {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    ActuatorSuiteSpec {
        reaction_wheels: axes
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect(),
        magnetorquers: Vec::new(),
        magnetic_field: None,
        rcs: None,
        cmgs: Vec::new(),
    }
}

fn rigid_body() -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit: Some(ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [ORBIT_RADIUS_KM, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
        }),
        actuators: Some(wheel_suite()),
    }
}

/// 50 Hz gyro (m = 5 at 10 Hz ticks): ARW 1e-4, RRW 1e-6, initial bias
/// sigma 1e-4, no misalignment.
fn gyro_spec() -> GyroSpec {
    GyroSpec::new("gyro", 50.0, 1.0e-4, 1.0e-6, 1.0e-4, None).expect("gyro spec builds")
}

/// Star tracker: sigma_cross 1e-4, sigma_roll 3e-4, identity mounting
/// (boresight = body +z), earth exclusion 0, max rate 10 rad/s.
fn star_tracker_spec(rate_hz: f64, sun_exclusion_rad: f64) -> StarTrackerSpec {
    StarTrackerSpec::new(
        "star_tracker",
        rate_hz,
        QUAT_IDENTITY,
        1.0e-4,
        3.0e-4,
        sun_exclusion_rad,
        0.0,
        10.0,
    )
    .expect("star tracker spec builds")
}

fn mekf_config() -> MekfConfig {
    MekfConfig {
        sigma_v_rad_per_sqrt_s: 1.0e-4,
        sigma_u_rad_per_s_per_sqrt_s: 1.0e-6,
        initial_attitude: InitialAttitude::Quaternion(QUAT_IDENTITY),
        sigma_att0_rad: 0.01,
        sigma_bias0_rad_s: 1.0e-4,
        gate_chi2: Some(16.266),
    }
}

/// Truth initial attitude: the rotation vector [0.005, -0.007, 0.003].
fn q0_bi() -> Quat {
    let rotation_vector = [0.005, -0.007, 0.003];
    quat_from_axis_angle(rotation_vector, norm3(rotation_vector)).expect("q0 builds")
}

fn inertial_hold_timeline() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::InertialHold {
            q_ri: QUAT_IDENTITY,
        },
    }])
    .expect("timeline builds")
}

fn pd_gains() -> PdGains {
    PdGains {
        kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
        kd_nms_per_rad: [1.99, 1.99, 1.59],
    }
}

/// The shared M5 fixture: 50 Hz gyro + star tracker + MEKF, inertial hold
/// at identity, 10 Hz control.
fn m5_request(
    seed: u64,
    tick_count: usize,
    sun_exclusion_rad: f64,
    environment: AocsEnvironmentSpec,
) -> AocsComponentRunRequest {
    AocsComponentRunRequest {
        rigid_body: rigid_body(),
        t_start_s: 0.0,
        control_dt_s: CONTROL_DT_S,
        tick_count,
        estimator: EstimatorConfig::Mekf(mekf_config()),
        sensors: SensorSuiteSpec {
            gyros: vec![gyro_spec()],
            star_trackers: vec![star_tracker_spec(10.0, sun_exclusion_rad)],
            ..SensorSuiteSpec::default()
        },
        environment,
        guidance: inertial_hold_timeline(),
        controller: ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed,
    }
}

/// The shared M5 lane truth: the K5-relocated initial-state seeds and
/// truth-segment integrator (identical for every M5 request variant).
fn m5_truth() -> AdcsHarnessTruth {
    AdcsHarnessTruth {
        q0_bi: q0_bi(),
        omega0_b_rad_s: [0.0; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    }
}

/// PerfectNav variant: empty sensor suite, null environment.
fn perfect_nav_request(seed: u64, tick_count: usize) -> AocsComponentRunRequest {
    AocsComponentRunRequest {
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        seed,
        ..m5_request(seed, tick_count, 0.0, AocsEnvironmentSpec::default())
    }
}

fn simulate(request: AocsComponentRunRequest) -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(request, m5_truth()).expect("closed-loop simulation succeeds")
}

// ---------------------------------------------------------------------------
// Bitwise comparison helpers
// ---------------------------------------------------------------------------

fn assert_bits_eq_scalar(name: &str, a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len(), "{name}: length mismatch");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "{name}[{i}]: {x} vs {y} not bit-identical",
        );
    }
}

fn assert_bits_eq_arrays<const N: usize>(name: &str, a: &[[f64; N]], b: &[[f64; N]]) {
    assert_eq!(a.len(), b.len(), "{name}: length mismatch");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        for k in 0..N {
            assert_eq!(
                x[k].to_bits(),
                y[k].to_bits(),
                "{name}[{i}][{k}]: {} vs {} not bit-identical",
                x[k],
                y[k],
            );
        }
    }
}

/// Assert every main telemetry channel of two responses is bit-identical.
fn assert_telemetry_bit_identical(a: &AocsComponentRunResponse, b: &AocsComponentRunResponse) {
    let (ta, tb) = (&a.telemetry, &b.telemetry);
    assert_bits_eq_scalar("times_s", &ta.times_s, &tb.times_s);
    assert_bits_eq_arrays("q_true_bi", &ta.q_true_bi, &tb.q_true_bi);
    assert_bits_eq_arrays("q_ref_bi", &ta.q_ref_bi, &tb.q_ref_bi);
    assert_bits_eq_arrays(
        "omega_true_b_rad_s",
        &ta.omega_true_b_rad_s,
        &tb.omega_true_b_rad_s,
    );
    assert_bits_eq_arrays(
        "omega_ref_b_rad_s",
        &ta.omega_ref_b_rad_s,
        &tb.omega_ref_b_rad_s,
    );
    assert_bits_eq_arrays("torque_cmd_b_nm", &ta.torque_cmd_b_nm, &tb.torque_cmd_b_nm);
    assert_bits_eq_arrays(
        "torque_achieved_b_nm",
        &ta.torque_achieved_b_nm,
        &tb.torque_achieved_b_nm,
    );
    assert_bits_eq_scalar(
        "wheel_momentum_nms",
        &ta.wheel_momentum_nms,
        &tb.wheel_momentum_nms,
    );
    assert_bits_eq_scalar("wheel_torque_nm", &ta.wheel_torque_nm, &tb.wheel_torque_nm);
    // K6: the attitude-only terminal block `[q, omega, h_wheels,
    // delta_gimbals]` (bit-identical, tolerance 0).
    assert_bits_eq_scalar(
        "final_attitude_flat",
        &a.final_attitude_flat,
        &b.final_attitude_flat,
    );
}

/// Assert every navigation telemetry channel of two responses is
/// bit-identical, including update records and dropouts field-by-field.
fn assert_nav_bit_identical(a: &AocsComponentRunResponse, b: &AocsComponentRunResponse) {
    let (na, nb) = (&a.nav, &b.nav);
    assert_bits_eq_scalar("nav.times_s", &na.times_s, &nb.times_s);
    assert_bits_eq_arrays("nav.q_est_bi", &na.q_est_bi, &nb.q_est_bi);
    assert_bits_eq_arrays(
        "nav.omega_est_b_rad_s",
        &na.omega_est_b_rad_s,
        &nb.omega_est_b_rad_s,
    );
    assert_bits_eq_arrays("nav.bias_est_rad_s", &na.bias_est_rad_s, &nb.bias_est_rad_s);
    assert_bits_eq_arrays("nav.cov_diag", &na.cov_diag, &nb.cov_diag);
    assert_bits_eq_arrays(
        "nav.attitude_err_rad",
        &na.attitude_err_rad,
        &nb.attitude_err_rad,
    );
    assert_bits_eq_scalar("nav.nees", &na.nees, &nb.nees);

    assert_eq!(
        na.update_records.len(),
        nb.update_records.len(),
        "update_records length mismatch",
    );
    for (i, (x, y)) in na.update_records.iter().zip(&nb.update_records).enumerate() {
        assert_eq!(x.t_s.to_bits(), y.t_s.to_bits(), "update_records[{i}].t_s");
        assert_eq!(x.sensor, y.sensor, "update_records[{i}].sensor");
        assert_bits_eq_scalar("update_records innovation", &x.innovation, &y.innovation);
        assert_bits_eq_scalar("update_records s_diag", &x.s_diag, &y.s_diag);
        assert_eq!(x.nis.to_bits(), y.nis.to_bits(), "update_records[{i}].nis");
        assert_eq!(x.accepted, y.accepted, "update_records[{i}].accepted");
    }

    assert_eq!(
        na.dropouts.len(),
        nb.dropouts.len(),
        "dropouts length mismatch"
    );
    for (i, (x, y)) in na.dropouts.iter().zip(&nb.dropouts).enumerate() {
        assert_eq!(x.t_s.to_bits(), y.t_s.to_bits(), "dropouts[{i}].t_s");
        assert_eq!(x.sensor, y.sensor, "dropouts[{i}].sensor");
    }
}

// ---------------------------------------------------------------------------
// 1. Determinism with live RNG draws
// ---------------------------------------------------------------------------

#[test]
fn two_identical_m5_runs_are_bit_identical() {
    let tick_count = 100;
    let first = simulate(m5_request(
        42,
        tick_count,
        0.0,
        AocsEnvironmentSpec::default(),
    ));
    let second = simulate(m5_request(
        42,
        tick_count,
        0.0,
        AocsEnvironmentSpec::default(),
    ));

    // The run actually exercised the M5 machinery: covariance-family
    // channels are full and star-tracker updates were fused.
    assert_eq!(first.nav.times_s.len(), tick_count);
    assert_eq!(first.nav.nees.len(), tick_count);
    assert!(
        !first.nav.update_records.is_empty(),
        "star-tracker updates must produce innovation records",
    );

    assert_telemetry_bit_identical(&first, &second);
    assert_nav_bit_identical(&first, &second);
}

// ---------------------------------------------------------------------------
// 2. KEY TEST: sun-exclusion dropout degrades the covariance
// ---------------------------------------------------------------------------

#[test]
fn closed_loop_dropout_degrades_covariance() {
    let tick_count = 200;
    let sun_environment = |direction_i: [f64; 3]| AocsEnvironmentSpec {
        sun: Some(SunModelSpec {
            direction_i,
            distance_km: 1.5e8,
        }),
        ..AocsEnvironmentSpec::default()
    };

    // Boresight (+z, identity mounting, inertial hold at identity) stares
    // at the sun: every due star-tracker sample violates the 0.3 rad sun
    // exclusion and drops out.
    let excluded = simulate(m5_request(
        42,
        tick_count,
        0.3,
        sun_environment([0.0, 0.0, 1.0]),
    ));
    // Identical run with the sun behind (-z): no exclusion, ST updates run.
    let visible = simulate(m5_request(
        42,
        tick_count,
        0.3,
        sun_environment([0.0, 0.0, -1.0]),
    ));

    // Every due ST sample dropped out: one per control tick.
    assert_eq!(
        excluded.nav.dropouts.len(),
        tick_count,
        "one star-tracker dropout per control tick",
    );
    assert!(
        excluded
            .nav
            .dropouts
            .iter()
            .all(|dropout| dropout.sensor == "star_tracker"),
        "every dropout names the star tracker",
    );
    assert!(
        visible.nav.dropouts.is_empty(),
        "the sun-behind run must not drop any sample",
    );
    assert!(
        !visible.nav.update_records.is_empty(),
        "the sun-behind run fuses star-tracker updates",
    );

    // Final attitude covariance: the dropout run must carry at least 5x
    // the converged covariance on every attitude axis.
    let last = tick_count - 1;
    for axis in 0..3 {
        let starved = excluded.nav.cov_diag[last][axis];
        let converged = visible.nav.cov_diag[last][axis];
        assert!(
            starved >= 5.0 * converged,
            "axis {axis}: dropout-run attitude covariance {starved:e} must be \
             at least 5x the update-run covariance {converged:e}",
        );
    }

    // Without updates the attitude covariance grows monotonically over
    // the last 50 ticks (pure propagation adds process noise every step).
    for tick in (tick_count - 50)..tick_count {
        for axis in 0..3 {
            assert!(
                excluded.nav.cov_diag[tick][axis] > excluded.nav.cov_diag[tick - 1][axis],
                "tick {tick} axis {axis}: dropout-run attitude covariance must \
                 grow monotonically ({:e} after {:e})",
                excluded.nav.cov_diag[tick][axis],
                excluded.nav.cov_diag[tick - 1][axis],
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 3. PerfectNav + empty suite still draws nothing
// ---------------------------------------------------------------------------

#[test]
fn perfect_nav_still_draws_nothing() {
    let tick_count = 50;
    // DIFFERENT master seeds: with an empty suite there are no substreams
    // and no draws, so the responses must be bit-identical anyway.
    let first = simulate(perfect_nav_request(42, tick_count));
    let second = simulate(perfect_nav_request(43, tick_count));

    // Covariance-family nav channels stay EMPTY (empty-equals-absent).
    assert_eq!(first.nav.times_s.len(), tick_count);
    assert!(first.nav.bias_est_rad_s.is_empty());
    assert!(first.nav.cov_diag.is_empty());
    assert!(first.nav.attitude_err_rad.is_empty());
    assert!(first.nav.nees.is_empty());
    assert!(first.nav.update_records.is_empty());
    assert!(first.nav.dropouts.is_empty());

    assert_telemetry_bit_identical(&first, &second);
    assert_nav_bit_identical(&first, &second);
}

// ---------------------------------------------------------------------------
// 4. KEY TEST (plan risk item): segment overhead perf smoke
// ---------------------------------------------------------------------------

#[test]
fn perf_smoke_segment_overhead() {
    // 600 ticks at 10 Hz (60 s) with the 50 Hz gyro (3000 interior
    // samples) and a 1 Hz star tracker (divisor 10), MEKF. The 30 s bound
    // is a generous CI guard against O(n^2) segment-overhead blowup, not
    // a micro-benchmark (typical wall time is well under 5 s).
    let tick_count = 600;
    let mut request = m5_request(42, tick_count, 0.0, AocsEnvironmentSpec::default());
    request.sensors.star_trackers = vec![star_tracker_spec(1.0, 0.0)];

    let start = Instant::now();
    let response =
        run_adcs_component_attitude_only(request, m5_truth()).expect("perf smoke run succeeds");
    let elapsed = start.elapsed();

    assert_eq!(response.nav.times_s.len(), tick_count);
    assert_eq!(response.telemetry.len(), tick_count + 1);
    assert!(
        elapsed < Duration::from_secs(30),
        "600-tick M5 run took {elapsed:?}, at or above the 30 s \
         segment-overhead guard",
    );
}
