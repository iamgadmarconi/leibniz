//! C9 AntennaAlign closed-loop public-API integration tests.
//!
//! OWNER: c9-antenna-align. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`; SI rotational units (N*m, N*m*s, rad,
//! rad/s); frozen FSW tick order sense -> estimate -> guide -> control ->
//! allocate; right-continuous ZOH actuation held constant over each truth
//! segment; determinism (identical requests give bit-identical responses;
//! this scenario draws nothing from the seeded sensor substream); the
//! AntennaAlign reference is the deterministic shortest rotation taking
//! `boresight_b` onto `target_dir_i` (roll about the boresight pinned by
//! that choice), constant across ticks.
//!
//! AntennaAlign is the fixed-inertial-direction sibling of the folded
//! ground-tracking coupling; the moving-station oracle lives in
//! `adcs_ground_station_track_c9.rs`, which drives the M6
//! `GroundTargetTrack` mode (the C9 `GroundStationTrack` was folded into
//! it) through the same closed loop.
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number is byte-for-byte
//! unchanged.

use native_core::{
    adcs::{
        AocsComponentRunResponse, AocsEnvironmentSpec, ControllerConfig, EstimatorConfig,
        GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains, SensorSuiteSpec,
        WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    math::numerics::{
        math::{cross3, dot3, norm3},
        quaternion::{QUAT_IDENTITY, Quat, quat_rotate},
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, AocsComponentRunRequest, default_truth_integrator,
    run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Shared fixture (plan-frozen M4 closed-loop scenario, reused verbatim)
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;

/// TOTAL spacecraft inertia diagonal (kg*m^2), wheel rotors included.
const J_TOTAL_DIAG: [f64; 3] = [10.0, 10.0, 8.0];
/// Effective platform inertia: J_eff = J_total - sum_i I_ws,i s_i s_i^T
/// with three 0.05 kg*m^2 rotors on the body axes.
const J_EFF_DIAG: [f64; 3] = [9.95, 9.95, 7.95];
/// Body-axis wheel spin axes (columns of the allocation matrix A).
const WHEEL_AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const WHEEL_MAX_TORQUE_NM: f64 = 0.2;

/// Commanded off-point: 10 degrees, in radians — exactly the M4
/// rest-to-rest envelope whose analytic settle boundary is 120 s.
const THETA0_RAD: f64 = 0.17453292519943295;
/// Pointing bound 0.01 degrees, in radians (the M4 analytic PD settle
/// bound).
const ERR_BOUND_RAD: f64 = 1.7453292519943295e-4;

/// Antenna boresight in the body frame.
const BORESIGHT_B: [f64; 3] = [0.0, 0.0, 1.0];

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

/// Three wheels on the body axes x, y, z: rotor inertia 0.05 kg*m^2, max
/// torque 0.2 N*m, max momentum 50 N*m*s.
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

/// Attitude-only rigid body: NO environmental torques (torque list empty).
fn rigid_body() -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit: Some(reference_orbit()),
        actuators: Some(wheel_suite()),
    }
}

/// Plan-frozen PD gains from the per-axis linearization
/// `J_eff_ii * theta_ddot = -kp_i * theta - kd_i * theta_dot` with
/// omega_n = 0.1 rad/s and critical damping:
/// kp_i = J_eff_ii * omega_n^2, kd_i = 2 * J_eff_ii * omega_n.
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

fn request(
    guidance: ModeTimeline,
    q0_bi: Quat,
    omega0_b_rad_s: [f64; 3],
    control_dt_s: f64,
    tick_count: usize,
) -> (AocsComponentRunRequest, AdcsHarnessTruth) {
    let request = AocsComponentRunRequest {
        rigid_body: rigid_body(),
        t_start_s: 0.0,
        control_dt_s,
        tick_count,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance,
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
        omega0_b_rad_s,
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    };
    (request, truth)
}

// ---------------------------------------------------------------------------
// AntennaAlign fixture: boresight +z, target 10 degrees off in the x-z
// plane, so the commanded rotation from the identity initial attitude is
// exactly the M4 10-degree rest-to-rest envelope (analytic settle
// boundary 120 s).
// ---------------------------------------------------------------------------

fn antenna_target_dir_i() -> [f64; 3] {
    [THETA0_RAD.sin(), 0.0, THETA0_RAD.cos()]
}

fn antenna_align_mode() -> GuidanceModeConfig {
    GuidanceModeConfig::AntennaAlign {
        boresight_b: BORESIGHT_B,
        target_dir_i: antenna_target_dir_i(),
    }
}

fn antenna_align_timeline() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: antenna_align_mode(),
    }])
    .expect("timeline builds")
}

/// Key-test request: identity initial attitude, at rest, zero wheel
/// momenta, dt 1 s, 300 ticks, seed 42, single AntennaAlign mode from
/// t = 0.
fn antenna_align_request() -> (AocsComponentRunRequest, AdcsHarnessTruth) {
    request(antenna_align_timeline(), QUAT_IDENTITY, [0.0; 3], 1.0, 300)
}

fn simulate(
    (request, truth): (AocsComponentRunRequest, AdcsHarnessTruth),
) -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(request, truth).expect("closed-loop simulation succeeds")
}

/// Angle (rad) between the truth-attitude boresight direction in inertial
/// axes and the target direction, via atan2 of cross/dot.
fn boresight_error_rad(q_true_bi: Quat, target_dir_i: [f64; 3]) -> f64 {
    let pointed_i = quat_rotate(q_true_bi, BORESIGHT_B);
    norm3(cross3(pointed_i, target_dir_i)).atan2(dot3(pointed_i, target_dir_i))
}

// ---------------------------------------------------------------------------
// 1. MILESTONE KEY TEST: closed-loop settle onto the antenna target
// ---------------------------------------------------------------------------

#[test]
fn antenna_align_closed_loop_settles_on_target() {
    let target_dir_i = antenna_target_dir_i();
    let response = simulate(antenna_align_request());
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    assert_eq!(view.len(), 301, "300 ticks plus the terminal sample");

    // Sample 0 is the initial condition: the identity attitude points the
    // +z boresight exactly 10 degrees off the target.
    let initial_error = boresight_error_rad(view.q_true_bi[0], target_dir_i);
    assert!(
        (initial_error - THETA0_RAD).abs() <= 1e-9,
        "initial boresight error {initial_error} must equal {THETA0_RAD} within 1e-9",
    );

    // The commanded rotation is the M4 10-degree rest-to-rest envelope
    // (critically damped, omega_n = 0.1 rad/s): analytic settle to the
    // 1e-3 error ratio at ~92.3 s, asserted boundary 120 s with the M4
    // discretization margin.
    for (sample, &t) in view.times_s.iter().enumerate() {
        if t >= 120.0 {
            let error = boresight_error_rad(view.q_true_bi[sample], target_dir_i);
            assert!(
                error < ERR_BOUND_RAD,
                "sample {sample} at t = {t} s: boresight error {error} rad must \
                 be below {ERR_BOUND_RAD} rad (0.01 deg)",
            );
        }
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

    // FROZEN M4 mode-manager semantics: the first activation of a
    // single-entry timeline emits NO transition record, so the run above
    // must record none...
    assert!(
        view.mode_transitions.is_empty(),
        "single-mode timeline must record no transitions (first activation \
         is not a transition)",
    );

    // ...and the transition INTO antenna_align is proved on an
    // InertialHold -> AntennaAlign switch: the spacecraft holds identity
    // (already converged, zero torque) until the switch at t = 150 s,
    // then flies the same 10-degree envelope and settles 120 s later.
    let switching_timeline = ModeTimeline::new(vec![
        ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        },
        ModeTimelineEntry {
            start_s: 150.0,
            mode: antenna_align_mode(),
        },
    ])
    .expect("switching timeline builds");
    let response = simulate(request(
        switching_timeline,
        QUAT_IDENTITY,
        [0.0; 3],
        1.0,
        300,
    ));
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");

    assert_eq!(
        view.mode_transitions.len(),
        1,
        "exactly one transition into antenna_align must be recorded",
    );
    let record = &view.mode_transitions[0];
    assert_eq!(
        record.to_mode, "antenna_align",
        "the first mode transition record must name antenna_align as to_mode",
    );
    assert_eq!(record.from_mode, "inertial_hold");
    assert_eq!(record.time_s, 150.0);

    // Same settle bound, shifted by the 150 s switch time.
    for (sample, &t) in view.times_s.iter().enumerate() {
        if t >= 270.0 {
            let error = boresight_error_rad(view.q_true_bi[sample], target_dir_i);
            assert!(
                error < ERR_BOUND_RAD,
                "sample {sample} at t = {t} s: post-switch boresight error \
                 {error} rad must be below {ERR_BOUND_RAD} rad (0.01 deg)",
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Bit-identical determinism (the M4 replay invariant)
// ---------------------------------------------------------------------------

/// Assert two scalar channels are bit-identical (tolerance 0).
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

/// Assert two fixed-width vector channels are bit-identical (tolerance 0).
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
fn antenna_align_closed_loop_replay_bit_identical() {
    // Two requests built independently from the same fixture fn: this
    // scenario draws nothing from the seeded sensor substream, and the
    // seed plumbing must not perturb anything either.
    let first = simulate(antenna_align_request());
    let second = simulate(antenna_align_request());

    let a = &first.telemetry;
    let b = &second.telemetry;
    assert_bits_eq_scalar("times_s", &a.times_s, &b.times_s);
    assert_bits_eq_arrays("q_true_bi", &a.q_true_bi, &b.q_true_bi);
    assert_bits_eq_scalar(
        "wheel_momentum_nms",
        &a.wheel_momentum_nms,
        &b.wheel_momentum_nms,
    );
    assert_bits_eq_scalar("wheel_torque_nm", &a.wheel_torque_nm, &b.wheel_torque_nm);
}
