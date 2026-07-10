//! M4 closed-loop AOCS public-API integration tests.
//!
//! OWNER: adcs-simulation. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`; SI rotational units (N*m, N*m*s, rad,
//! rad/s); frozen FSW tick order sense -> estimate -> guide -> control ->
//! allocate; right-continuous ZOH actuation held constant over each truth
//! segment; determinism (identical requests give bit-identical responses;
//! M4 draws nothing from the seeded sensor substream).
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
    math::numerics::quaternion::{
        QUAT_IDENTITY, Quat, quat_angle, quat_error, quat_from_axis_angle, quat_rotate,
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
// Shared fixture (plan-frozen M4 closed-loop scenario)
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

/// Initial rest-to-rest offset: 10 degrees about +z, in radians.
const THETA0_RAD: f64 = 0.17453292519943295;
/// Pointing bound 0.01 degrees, in radians.
const ERR_BOUND_RAD: f64 = 1.7453292519943295e-4;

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
        rcs: None,
        cmgs: Vec::new(),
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

fn inertial_hold_timeline() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::InertialHold {
            q_ri: QUAT_IDENTITY,
        },
    }])
    .expect("timeline builds")
}

/// Rest-to-rest key-test request: 10 degrees about +z, at rest, dt 1 s,
/// 300 ticks.
fn rest_to_rest_request() -> (AocsComponentRunRequest, AdcsHarnessTruth) {
    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], THETA0_RAD).expect("q0 builds");
    request(inertial_hold_timeline(), q0, [0.0; 3], 1.0, 300)
}

fn simulate(
    (request, truth): (AocsComponentRunRequest, AdcsHarnessTruth),
) -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(request, truth).expect("closed-loop simulation succeeds")
}

/// Pointing error angle (rad) of `q` relative to `q_ref`.
fn pointing_error_rad(q_ref: Quat, q: Quat) -> f64 {
    quat_angle(quat_error(q_ref, q))
}

// ---------------------------------------------------------------------------
// 1. MILESTONE KEY TEST: analytic PD settle time
// ---------------------------------------------------------------------------

#[test]
fn rest_to_rest_settles_within_analytic_pd_settle_time() {
    let response = simulate(rest_to_rest_request());
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    assert_eq!(view.len(), 301, "300 ticks plus the terminal sample");

    // Sample 0 is the initial condition: exactly the 10-degree offset.
    let initial_error = pointing_error_rad(QUAT_IDENTITY, view.q_true_bi[0]);
    assert!(
        (initial_error - THETA0_RAD).abs() <= 1e-9,
        "initial pointing error {initial_error} must equal {THETA0_RAD} within 1e-9",
    );

    // Analytic settle-time derivation (critically damped linearization,
    // documented on the PD controller): the error envelope is
    //   theta(t) = theta_0 * (1 + omega_n t) * exp(-omega_n t),
    // which reaches the ratio 1e-3 (0.01 deg over 10 deg) at
    // omega_n t ~ 9.2334, i.e. t ~ 92.3 s for omega_n = 0.1 rad/s. A 1.3x
    // discretization margin puts the asserted settle boundary at 120 s.
    for (sample, &t) in view.times_s.iter().enumerate() {
        if t >= 120.0 {
            let error = pointing_error_rad(QUAT_IDENTITY, view.q_true_bi[sample]);
            assert!(
                error < ERR_BOUND_RAD,
                "sample {sample} at t = {t} s: pointing error {error} rad must \
                 be below {ERR_BOUND_RAD} rad (0.01 deg)",
            );
        }
    }

    // No wheel command may exceed the 0.2 N*m limit; this scenario never
    // clamps (peak command is about 0.017 N*m).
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
}

// ---------------------------------------------------------------------------
// 2. MILESTONE KEY TEST: momentum bookkeeping (same run as test 1)
// ---------------------------------------------------------------------------

#[test]
fn closed_loop_momentum_bookkeeping_is_consistent() {
    let dt_s = 1.0;
    let response = simulate(rest_to_rest_request());
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    let samples = view.len();

    // (a) Exact ZOH bookkeeping — the M3 invariant carried into the closed
    // loop: per wheel, the momentum change over the run equals the sum of
    // the ZOH-held wheel torque commands times dt. The terminal sample
    // repeats the last command channel and is excluded from the sum (it
    // labels the still-active hold, not an extra applied tick).
    for wheel in 0..3 {
        let mut commanded_impulse_nms = 0.0;
        for tick in 0..samples - 1 {
            commanded_impulse_nms += view.wheel_torque_at(tick, wheel) * dt_s;
        }
        let delta_momentum_nms =
            view.wheel_momentum_at(samples - 1, wheel) - view.wheel_momentum_at(0, wheel);
        assert!(
            (delta_momentum_nms - commanded_impulse_nms).abs() <= 1e-9,
            "wheel {wheel}: delta momentum {delta_momentum_nms} N*m*s must \
             equal the commanded impulse {commanded_impulse_nms} N*m*s within \
             1e-9 (exact ZOH bookkeeping)",
        );
    }

    // (b) With zero environmental torque the total inertial angular
    // momentum H_I = C_BI(q) * (J_eff omega + sum_i s_i h_i) is conserved:
    // wheel reaction and platform torque cancel internally. It starts at
    // exactly zero (rest, zero wheel momenta), so |H_I| stays at most
    // 1e-9 N*m*s at EVERY sample.
    for sample in 0..samples {
        let omega = view.omega_true_b_rad_s[sample];
        let mut h_b_nms = [
            J_EFF_DIAG[0] * omega[0],
            J_EFF_DIAG[1] * omega[1],
            J_EFF_DIAG[2] * omega[2],
        ];
        for (wheel, spin_axis) in WHEEL_AXES.iter().enumerate() {
            let h_wheel = view.wheel_momentum_at(sample, wheel);
            for (h_component, &axis_component) in h_b_nms.iter_mut().zip(spin_axis) {
                *h_component += axis_component * h_wheel;
            }
        }
        let h_i_nms = quat_rotate(view.q_true_bi[sample], h_b_nms);
        let magnitude =
            (h_i_nms[0] * h_i_nms[0] + h_i_nms[1] * h_i_nms[1] + h_i_nms[2] * h_i_nms[2]).sqrt();
        assert!(
            magnitude <= 1e-9,
            "sample {sample}: |H_I| = {magnitude} N*m*s must stay at most \
             1e-9 (internal wheel torques conserve total angular momentum)",
        );
    }
}

// ---------------------------------------------------------------------------
// 3. LVLH hold tracks the rotating reference
// ---------------------------------------------------------------------------

#[test]
fn lvlh_hold_tracks_rotating_reference() {
    // Mean motion of the circular 7000 km orbit; the LVLH frame rotates at
    // exactly n about the orbit normal (+z for this geometry).
    let n_rad_s = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM.powi(3)).sqrt();
    let dt_s = 5.0;
    // 1170 ticks x 5 s = 5850 s, just over one orbit period (5828.5 s).
    let tick_count = 1170;

    let timeline = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::LvlhHold,
    }])
    .expect("timeline builds");
    // q0 is the LVLH reference quaternion at t = 0 — identity for this
    // geometry (R_hat = +x, S_hat = +y, W_hat = +z) — with the matching
    // LVLH rate, so the loop starts exactly on the rotating reference.
    let response = simulate(request(
        timeline,
        QUAT_IDENTITY,
        [0.0, 0.0, n_rad_s],
        dt_s,
        tick_count,
    ));
    let view = &response.telemetry;
    view.validate().expect("telemetry validates");
    assert_eq!(view.len(), tick_count + 1);

    // Every live tick sample: pointing error versus the telemetry q_ref
    // below 0.01 degrees.
    for sample in 0..view.len() - 1 {
        let error = pointing_error_rad(view.q_ref_bi[sample], view.q_true_bi[sample]);
        assert!(
            error < ERR_BOUND_RAD,
            "sample {sample} at t = {} s: LVLH tracking error {error} rad \
             must be below {ERR_BOUND_RAD} rad (0.01 deg)",
            view.times_s[sample],
        );
    }

    // Terminal sample: the recorder's FROZEN semantics pair the truth at
    // t_final with the active mode's reference RE-EVALUATED at t_final
    // (fresh reference, ZOH-repeated command channels), so the terminal
    // pointing error obeys the same bound as every live tick — no stale
    // n*dt reference lag may appear in the pointing-error channel.
    let terminal = view.len() - 1;
    let terminal_error = pointing_error_rad(view.q_ref_bi[terminal], view.q_true_bi[terminal]);
    assert!(
        terminal_error < ERR_BOUND_RAD,
        "terminal sample: pointing error {terminal_error} rad against the \
         t_final reference must be below {ERR_BOUND_RAD} rad (0.01 deg)",
    );
    // And the rotating LVLH reference must actually have advanced by n*dt
    // over the final tick — a repeated (stale) reference would not move.
    let reference_advance_rad =
        pointing_error_rad(view.q_ref_bi[terminal - 1], view.q_ref_bi[terminal]);
    let expected_advance_rad = n_rad_s * dt_s;
    assert!(
        (reference_advance_rad - expected_advance_rad).abs() < ERR_BOUND_RAD,
        "terminal reference must advance by n*dt = {expected_advance_rad} rad \
         over the final tick, got {reference_advance_rad} rad",
    );
}

// ---------------------------------------------------------------------------
// 4. MILESTONE KEY TEST: bit-identical determinism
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
fn two_identical_runs_are_bit_identical() {
    // Two requests built independently from the same fixture fn: M4 draws
    // nothing from the seeded substream, but the seed plumbing must not
    // perturb anything either.
    let first = simulate(rest_to_rest_request());
    let second = simulate(rest_to_rest_request());

    let a = &first.telemetry;
    let b = &second.telemetry;
    assert_bits_eq_scalar("times_s", &a.times_s, &b.times_s);
    assert_bits_eq_arrays("q_true_bi", &a.q_true_bi, &b.q_true_bi);
    assert_bits_eq_arrays("q_ref_bi", &a.q_ref_bi, &b.q_ref_bi);
    assert_bits_eq_arrays(
        "omega_true_b_rad_s",
        &a.omega_true_b_rad_s,
        &b.omega_true_b_rad_s,
    );
    assert_bits_eq_arrays(
        "omega_ref_b_rad_s",
        &a.omega_ref_b_rad_s,
        &b.omega_ref_b_rad_s,
    );
    assert_bits_eq_arrays("torque_cmd_b_nm", &a.torque_cmd_b_nm, &b.torque_cmd_b_nm);
    assert_bits_eq_arrays(
        "torque_achieved_b_nm",
        &a.torque_achieved_b_nm,
        &b.torque_achieved_b_nm,
    );
    assert_bits_eq_scalar(
        "wheel_momentum_nms",
        &a.wheel_momentum_nms,
        &b.wheel_momentum_nms,
    );
    assert_bits_eq_scalar("wheel_torque_nm", &a.wheel_torque_nm, &b.wheel_torque_nm);
    // K6: the attitude-only terminal block `[q, omega, h_wheels,
    // delta_gimbals]` (bit-identical, tolerance 0).
    assert_bits_eq_scalar(
        "final_attitude_flat",
        &first.final_attitude_flat,
        &second.final_attitude_flat,
    );
}

// ---------------------------------------------------------------------------
// 5. Mode timeline switch emits exactly one transition
// ---------------------------------------------------------------------------

#[test]
fn mode_timeline_switch_emits_one_transition() {
    let timeline = ModeTimeline::new(vec![
        ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        },
        ModeTimelineEntry {
            start_s: 150.0,
            mode: GuidanceModeConfig::LvlhHold,
        },
    ])
    .expect("timeline builds");
    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], THETA0_RAD).expect("q0 builds");
    let response = simulate(request(timeline, q0, [0.0; 3], 1.0, 300));
    let view = &response.telemetry;
    view.validate()
        .expect("view with a mode transition still validates");

    assert_eq!(
        view.mode_transitions.len(),
        1,
        "exactly one mode transition must be recorded",
    );
    let record = &view.mode_transitions[0];
    assert_eq!(record.time_s, 150.0);
    assert_eq!(record.from_mode, "inertial_hold");
    assert_eq!(record.to_mode, "lvlh_hold");
}
