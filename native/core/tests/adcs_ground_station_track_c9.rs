//! C9 GroundStationTrack closed-loop public-API integration tests: the
//! milestone key oracle "closed-loop pass tracks station within controller
//! settle bounds".
//!
//! OWNER: c9-guidance-track. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable, so it guards the re-export
//! wiring of the C9 closed-loop coupling (`GroundStationTrack` /
//! `TargetTrack` registry arms, the `GuidanceTargetQuery` env extension of
//! `GuidanceContext`, and the `AocsSimulationRequest.guidance_targets`
//! seam).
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
//! spacecraft-to-station line of sight therefore rotates by ~5.8 degrees
//! over the 600 s pass — a frozen-direction regression (an AntennaAlign-
//! style mode that latches the t = 0 direction) accumulates that full
//! error and fails the settle bound by more than an order of magnitude.

use std::sync::Arc;

use native_core::{
    adcs::{
        AocsSimulationRequest, AocsSimulationResponse, AocsSimulationService, AttitudeGuidance,
        ControllerConfig, EstimatorConfig, GroundStationTrack, GuidanceContext,
        GuidanceModeConfig, GuidanceTargetQuery, ModeTimeline, ModeTimelineEntry, NavigationState,
        PdGains, WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    math::numerics::{
        math::{cross3, dot3, norm3, normalize3, sub3},
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_mul, quat_rotate},
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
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
/// Tracked station id resolved through the guidance target facet.
const STATION_ID: &str = "dss-sim";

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
/// bound; the quasi-steady tracking lag |alpha_los| / omega_n^2 of this
/// geometry is ~2.5e-6 rad, two orders below it).
const ERR_BOUND_RAD: f64 = 1.7453292519943295e-4;

/// Antenna boresight in the body frame.
const BORESIGHT_B: [f64; 3] = [0.0, 0.0, 1.0];

/// Rotating-Earth equatorial station facet: the C9 `GuidanceTargetQuery`
/// env extension. Inertial state has the closed form
/// `r = Re [cos(we t), sin(we t), 0]`, `v = Re we [-sin, cos, 0]`.
#[derive(Debug)]
struct RotatingEarthStation;

impl GuidanceTargetQuery for RotatingEarthStation {
    fn target_state_i(&self, target_id: &str, t_s: f64) -> LeibnizResult<([f64; 3], [f64; 3])> {
        if target_id != STATION_ID {
            return Err(LeibnizError::validation(format!(
                "rotating earth station facet: unknown target '{target_id}'"
            )));
        }
        Ok(station_state_i(t_s))
    }
}

/// Closed-form station inertial state at `t_s` (the in-test oracle AND
/// the facet implementation — one formula, no drift between them).
fn station_state_i(t_s: f64) -> ([f64; 3], [f64; 3]) {
    let (s, c) = (EARTH_OMEGA_RAD_S * t_s).sin_cos();
    (
        [STATION_RADIUS_KM * c, STATION_RADIUS_KM * s, 0.0],
        [
            -STATION_RADIUS_KM * EARTH_OMEGA_RAD_S * s,
            STATION_RADIUS_KM * EARTH_OMEGA_RAD_S * c,
            0.0,
        ],
    )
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
    let (station_r, _) = station_state_i(t_s);
    normalize3(sub3(station_r, spacecraft_position_i(t_s))).expect("non-degenerate los")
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

fn station_track_timeline() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::GroundStationTrack {
            station_id: STATION_ID.to_string(),
            boresight_b: BORESIGHT_B,
        },
    }])
    .expect("timeline builds")
}

/// The exact tracking reference quaternion at t = 0, computed through the
/// PUBLIC mode itself (same frozen construction the closed loop runs).
fn reference_q_at_t0(facet: &dyn GuidanceTargetQuery) -> Quat {
    let nav = NavigationState {
        t_s: 0.0,
        q_bi: QUAT_IDENTITY,
        omega_b_rad_s: [0.0; 3],
    };
    let ctx = GuidanceContext {
        t_s: 0.0,
        nav: &nav,
        orbit_r_i_km: spacecraft_position_i(0.0),
        orbit_v_i_km_s: [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
        targets: Some(facet),
    };
    GroundStationTrack::new(STATION_ID, BORESIGHT_B)
        .expect("mode builds")
        .reference(&ctx)
        .expect("t = 0 reference")
        .q_ri
}

/// Key-test request: perfectly pointed reference at t = 0 composed with a
/// 10-degree body-frame offset (the M4 envelope), at rest, dt 1 s,
/// 600 ticks, seed 42, single GroundStationTrack mode from t = 0.
fn station_track_request() -> AocsSimulationRequest {
    let facet = RotatingEarthStation;
    // 10-degree offset about body x (perpendicular to the +z boresight,
    // so the initial boresight error is exactly 10 degrees).
    let q_offset = quat_from_axis_angle([1.0, 0.0, 0.0], THETA0_RAD).expect("offset quat");
    let q0_bi = quat_mul(reference_q_at_t0(&facet), q_offset);
    AocsSimulationRequest {
        rigid_body: rigid_body(),
        q0_bi,
        omega0_b_rad_s: [0.0; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 600,
        estimator: EstimatorConfig::PerfectNav,
        guidance: station_track_timeline(),
        guidance_targets: Some(Arc::new(RotatingEarthStation)),
        controller: ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        integrator: AocsSimulationRequest::default_integrator(),
        seed: 42,
    }
}

fn simulate(request: AocsSimulationRequest) -> AocsSimulationResponse {
    AocsSimulationService::simulate(request).expect("closed-loop simulation succeeds")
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
fn ground_station_track_closed_loop_tracks_station_within_settle_bounds() {
    let response = simulate(station_track_request());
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
    // exactly (guidance-through-pipeline wiring: the facet is consulted
    // per tick at the tick time with the tick truth position).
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
fn ground_station_track_closed_loop_replay_bit_identical() {
    // Two requests built independently (two facet Arcs): the tracking
    // facet is a pure function of (id, t), so replay stays bit-identical.
    let first = simulate(station_track_request());
    let second = simulate(station_track_request());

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

// ---------------------------------------------------------------------------
// 3. Request-boundary guard: a tracking timeline requires the facet
// ---------------------------------------------------------------------------

#[test]
fn ground_station_track_without_facet_rejected_at_request_boundary() {
    let mut request = station_track_request();
    request.guidance_targets = None;
    let err = AocsSimulationService::simulate(request)
        .expect_err("a tracking timeline without guidance_targets must be rejected");
    assert!(matches!(err, LeibnizError::Validation(_)));
    let msg = err.to_string();
    for needle in ["guidance_targets", "target-tracking"] {
        assert!(
            msg.contains(needle),
            "message '{msg}' should contain '{needle}'",
        );
    }
}
