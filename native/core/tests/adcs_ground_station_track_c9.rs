//! C9 ground-station tracking closed-loop public-API integration test: the
//! milestone key oracle "closed-loop pass tracks the station within
//! controller settle bounds".
//!
//! OWNER: c9-guidance-track. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable, so it guards the closed-loop
//! wiring of the folded ground-tracking coupling. The C9 comms milestone
//! originally shipped a dedicated `GroundStationTrack` mode resolving the
//! station through a `GuidanceTargetQuery` env facet; that mode was folded
//! into the M6 [`GroundTargetTrack`] pointing mode (self-contained rotating
//! spherical-body station model), so this test now drives `GroundTargetTrack`
//! through the full FSW pipeline — the only closed-loop integration coverage
//! of a ground-tracking pointing mode (the unit tests live in
//! `adcs::guidance::pointing`).
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`; SI rotational units; frozen FSW tick
//! order sense -> estimate -> guide -> control -> allocate; ZOH actuation;
//! determinism (identical requests give bit-identical responses; this
//! scenario draws nothing from the seeded sensor substream).
//!
//! Geometry (all closed-form): equatorial circular MEO orbit at
//! r0 = 26560 km (mean motion n ~ 1.4586e-4 rad/s) over an equatorial
//! ground station at Re = 6378.137 km rotating with the Earth
//! (we = 7.2921159e-5 rad/s), both starting on the +x axis at t = 0. The
//! `GroundTargetTrack` analytic station model (lat 0, lon 0, gmst0 0) is
//! exactly this closed form, so the in-test oracle and the mode agree. The
//! spacecraft-to-station line of sight rotates by ~5.8 degrees over the
//! 600 s pass — a frozen-direction regression (an `AntennaAlign`-style mode
//! latching the t = 0 direction) accumulates that full error and fails the
//! settle bound by more than an order of magnitude.
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number is byte-for-byte
//! unchanged.

use native_core::{
    adcs::{
        AocsComponentRunRequest, AocsComponentRunResponse, AocsEnvironmentSpec, AttitudeGuidance,
        ControllerConfig, EstimatorConfig, GroundTargetTrack, GuidanceContext, GuidanceModeConfig,
        ModeTimeline, ModeTimelineEntry, NavigationState, PdGains, SensorSuiteSpec,
        WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    math::numerics::{
        math::{cross3, dot3, norm3, normalize3, sub3},
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_mul, quat_rotate},
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, default_truth_integrator, run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Shared fixture (the plan-frozen M4 spacecraft, MEO tracking geometry)
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;
/// Equatorial circular MEO radius, km.
const ORBIT_RADIUS_KM: f64 = 26560.0;
/// Station body-fixed radius (spherical Earth), km.
const STATION_RADIUS_KM: f64 = 6378.137;
/// Earth rotation rate, rad/s.
const EARTH_OMEGA_RAD_S: f64 = 7.2921159e-5;

/// TOTAL spacecraft inertia diagonal (kg*m^2), wheel rotors included.
const J_TOTAL_DIAG: [f64; 3] = [10.0, 10.0, 8.0];
/// Effective platform inertia (three 0.05 kg*m^2 rotors on body axes).
const J_EFF_DIAG: [f64; 3] = [9.95, 9.95, 7.95];
const WHEEL_AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const WHEEL_MAX_TORQUE_NM: f64 = 0.2;

/// Initial off-point: 10 degrees, in radians — the M4 rest-to-rest
/// envelope whose analytic settle boundary is 120 s.
const THETA0_RAD: f64 = 0.17453292519943295;
/// Pointing bound 0.01 degrees, in radians (the M4 analytic PD settle
/// bound; the quasi-steady tracking lag of this geometry is orders below
/// it even with the finite-difference reference rate).
const ERR_BOUND_RAD: f64 = 1.7453292519943295e-4;

/// Antenna boresight in the body frame.
const BORESIGHT_B: [f64; 3] = [0.0, 0.0, 1.0];
/// Roll-resolving secondary body axis (orthogonal to the boresight): the
/// `GroundTargetTrack` TRIAD maps it toward the velocity direction. The
/// boresight-error oracles below are roll-independent, so any valid
/// secondary works.
const SECONDARY_B: [f64; 3] = [1.0, 0.0, 0.0];

/// Closed-form station inertial position at `t_s`: the equatorial station
/// on a rotating spherical Earth. This is exactly `GroundTargetTrack`'s
/// analytic model for lat 0, lon 0, gmst0 0 — one formula, no drift
/// between the in-test oracle and the mode under test.
fn station_position_i(t_s: f64) -> [f64; 3] {
    let (s, c) = (EARTH_OMEGA_RAD_S * t_s).sin_cos();
    [STATION_RADIUS_KM * c, STATION_RADIUS_KM * s, 0.0]
}

/// Closed-form spacecraft inertial position at `t_s` (equatorial circular
/// orbit starting on +x).
fn spacecraft_position_i(t_s: f64) -> [f64; 3] {
    let n_rad_s = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM.powi(3)).sqrt();
    let (s, c) = (n_rad_s * t_s).sin_cos();
    [ORBIT_RADIUS_KM * c, ORBIT_RADIUS_KM * s, 0.0]
}

/// Closed-form unit line of sight spacecraft -> station at `t_s`.
fn los_direction_i(t_s: f64) -> [f64; 3] {
    normalize3(sub3(station_position_i(t_s), spacecraft_position_i(t_s)))
        .expect("non-degenerate los")
}

fn mass_properties() -> MassProperties {
    MassProperties::new(
        [
            [J_TOTAL_DIAG[0], 0.0, 0.0],
            [0.0, J_TOTAL_DIAG[1], 0.0],
            [0.0, 0.0, J_TOTAL_DIAG[2]],
        ],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

fn wheel_suite() -> ActuatorSuiteSpec {
    ActuatorSuiteSpec {
        reaction_wheels: WHEEL_AXES
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                ReactionWheelSpec::new(format!("rw-{i}"), axis, WHEEL_MAX_TORQUE_NM, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect(),
        magnetorquers: Vec::new(),
        magnetic_field: None,
        cmgs: Vec::new(),
        rcs: None,
    }
}

fn reference_orbit() -> ReferenceOrbit {
    ReferenceOrbit::Kepler {
        mu_km3_s2: MU_EARTH_KM3_S2,
        r0_km: [ORBIT_RADIUS_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
    }
}

fn rigid_body() -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit: Some(reference_orbit()),
        actuators: Some(wheel_suite()),
    }
}

/// Plan-frozen PD gains: omega_n = 0.1 rad/s, critically damped, per-axis
/// on the effective inertia.
fn pd_gains() -> PdGains {
    PdGains {
        kp_nm_per_rad: [
            J_EFF_DIAG[0] * 0.01,
            J_EFF_DIAG[1] * 0.01,
            J_EFF_DIAG[2] * 0.01,
        ],
        kd_nms_per_rad: [
            2.0 * J_EFF_DIAG[0] * 0.1,
            2.0 * J_EFF_DIAG[1] * 0.1,
            2.0 * J_EFF_DIAG[2] * 0.1,
        ],
    }
}

/// `GroundTargetTrack` at the fixture geometry: equatorial station (lat 0,
/// lon 0) on the rotating spherical Earth, matching the closed-form oracle.
fn ground_target_mode() -> GuidanceModeConfig {
    GuidanceModeConfig::GroundTargetTrack {
        boresight_b: BORESIGHT_B,
        secondary_b: SECONDARY_B,
        target_lat_rad: 0.0,
        target_lon_rad: 0.0,
        body_radius_km: STATION_RADIUS_KM,
        rotation_rate_rad_s: EARTH_OMEGA_RAD_S,
        gmst0_rad: 0.0,
    }
}

fn ground_target_timeline() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: ground_target_mode(),
    }])
    .expect("timeline builds")
}

/// The exact tracking reference quaternion at t = 0, computed through the
/// PUBLIC mode itself (same frozen construction the closed loop runs).
fn reference_q_at_t0() -> Quat {
    let nav = NavigationState {
        t_s: 0.0,
        q_bi: QUAT_IDENTITY,
        omega_b_rad_s: [0.0; 3],
        gyro_bias_rad_s: None,
        covariance: None,
    };
    let ctx = GuidanceContext {
        t_s: 0.0,
        nav: &nav,
        orbit_r_i_km: spacecraft_position_i(0.0),
        orbit_v_i_km_s: [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
        sun_direction_i: None,
        target: None,
    };
    GroundTargetTrack::new(
        BORESIGHT_B,
        SECONDARY_B,
        0.0,
        0.0,
        STATION_RADIUS_KM,
        EARTH_OMEGA_RAD_S,
        0.0,
    )
    .expect("mode builds")
    .reference(&ctx)
    .expect("t = 0 reference")
    .q_ri
}

/// Key-test request: perfectly pointed reference at t = 0 composed with a
/// 10-degree body-frame offset (the M4 envelope), at rest, dt 1 s,
/// 600 ticks, seed 42, single GroundTargetTrack mode from t = 0.
fn ground_target_request() -> (AocsComponentRunRequest, AdcsHarnessTruth) {
    // 10-degree offset about body x (perpendicular to the +z boresight,
    // so the initial boresight error is exactly 10 degrees regardless of
    // the reference roll).
    let q_offset = quat_from_axis_angle([1.0, 0.0, 0.0], THETA0_RAD).expect("offset quat");
    let q0_bi = quat_mul(reference_q_at_t0(), q_offset);
    let request = AocsComponentRunRequest {
        rigid_body: rigid_body(),
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 600,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance: ground_target_timeline(),
        controller: ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    };
    // K5: the lane-truth initial-state seeds and truth-segment integrator
    // moved from the FSW request onto the harness truth.
    let truth = AdcsHarnessTruth {
        q0_bi,
        omega0_b_rad_s: [0.0; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    };
    (request, truth)
}

fn simulate(
    (request, truth): (AocsComponentRunRequest, AdcsHarnessTruth),
) -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(request, truth).expect("closed-loop simulation succeeds")
}

/// Angle (rad) between the truth-attitude boresight direction in inertial
/// axes and a target direction, via atan2 of cross/dot.
fn boresight_error_rad(q_true_bi: Quat, target_dir_i: [f64; 3]) -> f64 {
    let pointed_i = quat_rotate(q_true_bi, BORESIGHT_B);
    norm3(cross3(pointed_i, target_dir_i)).atan2(dot3(pointed_i, target_dir_i))
}

// ---------------------------------------------------------------------------
// 1. MILESTONE KEY TEST: closed-loop pass tracks the MOVING station
// ---------------------------------------------------------------------------

#[test]
fn ground_target_track_closed_loop_tracks_station_within_settle_bounds() {
    let response = simulate(ground_target_request());
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    assert_eq!(view.len(), 601, "600 ticks plus the terminal sample");

    // Sample 0 is the initial condition: exactly 10 degrees off the t = 0
    // station line of sight.
    let initial_error = boresight_error_rad(view.q_true_bi[0], los_direction_i(0.0));
    assert!(
        (initial_error - THETA0_RAD).abs() <= 1e-9,
        "initial boresight error {initial_error} must equal {THETA0_RAD} within 1e-9",
    );

    // NON-VACUITY of the moving-target oracle: the closed-form line of
    // sight itself rotates by far more than the settle bound over the
    // pass, so a mode latching the t = 0 direction (the AntennaAlign
    // behavior) CANNOT satisfy the per-sample bound below.
    let los_rotation_rad = norm3(cross3(los_direction_i(0.0), los_direction_i(600.0)))
        .atan2(dot3(los_direction_i(0.0), los_direction_i(600.0)));
    assert!(
        los_rotation_rad > 0.03,
        "the fixture's line of sight must sweep more than 0.03 rad over the pass \
         (got {los_rotation_rad} rad) — otherwise the tracking oracle is vacuous",
    );

    // MILESTONE KEY ORACLE: after the analytic 120 s settle boundary the
    // boresight tracks the MOVING station (closed-form direction at every
    // sample time) within the 0.01-degree controller settle bound, held
    // through the end of the pass.
    let mut checked_samples = 0usize;
    for (sample, &t) in view.times_s.iter().enumerate() {
        if t >= 120.0 {
            let error = boresight_error_rad(view.q_true_bi[sample], los_direction_i(t));
            assert!(
                error < ERR_BOUND_RAD,
                "sample {sample} at t = {t} s: boresight error {error} rad must be \
                 below {ERR_BOUND_RAD} rad (0.01 deg) against the MOVING station",
            );
            checked_samples += 1;
        }
    }
    assert!(
        checked_samples > 400,
        "the settle window must cover most of the pass, got {checked_samples} samples",
    );

    // The recorded REFERENCE channel points the boresight at the station
    // exactly (guidance-through-pipeline wiring: the mode is resolved per
    // tick at the tick time with the tick truth position).
    for (sample, &t) in view.times_s.iter().enumerate() {
        let reference_error = boresight_error_rad(view.q_ref_bi[sample], los_direction_i(t));
        assert!(
            reference_error <= 1e-6,
            "sample {sample} at t = {t} s: the reference boresight is {reference_error} rad \
             off the closed-form station direction",
        );
    }

    // No wheel command may exceed the 0.2 N*m limit.
    for sample in 0..view.len() {
        for wheel in 0..3 {
            let torque = view.wheel_torque_at(sample, wheel);
            assert!(
                torque.abs() <= WHEEL_MAX_TORQUE_NM,
                "sample {sample} wheel {wheel}: |{torque}| exceeds the \
                 {WHEEL_MAX_TORQUE_NM} N*m limit",
            );
        }
    }

    // FROZEN M4 mode-manager semantics: a single-entry timeline records no
    // transition (first activation is not a transition).
    assert!(
        view.mode_transitions.is_empty(),
        "single-mode timeline must record no transitions",
    );
}

// ---------------------------------------------------------------------------
// 2. Bit-identical determinism (the M4 replay invariant)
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

#[test]
fn ground_target_track_closed_loop_replay_bit_identical() {
    // Two requests built independently: the analytic station model is a
    // pure function of t, so replay stays bit-identical.
    let first = simulate(ground_target_request());
    let second = simulate(ground_target_request());

    let a = &first.telemetry;
    let b = &second.telemetry;
    assert_bits_eq_scalar("times_s", &a.times_s, &b.times_s);
    assert_bits_eq_arrays("q_true_bi", &a.q_true_bi, &b.q_true_bi);
    assert_bits_eq_arrays("q_ref_bi", &a.q_ref_bi, &b.q_ref_bi);
    assert_bits_eq_scalar(
        "wheel_momentum_nms",
        &a.wheel_momentum_nms,
        &b.wheel_momentum_nms,
    );
    assert_bits_eq_scalar("wheel_torque_nm", &a.wheel_torque_nm, &b.wheel_torque_nm);
}
