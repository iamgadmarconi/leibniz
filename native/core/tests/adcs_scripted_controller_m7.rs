//! M7 expression-scripted controller integration tests (owner:
//! adcs-scripted-controller). This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! `[qw, qx, qy, qz]`, body-to-inertial, single home
//! `math/numerics/quaternion.rs`; SI rotational units (rad, rad/s, N*m,
//! N*m*s, A*m^2, tesla); the frozen 22-slot scripted input vector
//! (`adcs/control/scripted.rs` module table); determinism (no RNG in the
//! scripted controller, bit-identical replay).
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number is byte-for-byte
//! unchanged.

use native_core::{
    adcs::{
        AocsComponentRunRequest, AocsComponentRunResponse, AocsEnvironmentSpec, AttitudeController,
        AttitudeReference, ControlInputs, ControllerConfig, ControllerOutput, ControllerRegistry,
        EstimatorConfig, GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, NavigationState,
        PdGains, SCRIPTED_INPUT_DIM, ScriptedController, ScriptedControllerConfig,
        ScriptedOutputKind, SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    environment::magnetics::MagneticFieldConfig,
    math::numerics::{
        math::sub3,
        quaternion::{QUAT_IDENTITY, Quat, quat_error, quat_from_axis_angle, quat_rotation_vector},
    },
    mission::attitude::{MagnetorquerSpec, MassProperties, ReactionWheelSpec},
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout, validation::Validatable},
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, default_truth_integrator, run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Shared fixtures
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;

/// Plan-frozen PD gains for the parity key test.
const KP: [f64; 3] = [0.02, 0.02, 0.016];
const KD: [f64; 3] = [0.4, 0.4, 0.32];

fn mass_properties() -> MassProperties {
    MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

/// Three wheels on the body axes x, y, z: max torque 0.2 N*m, max momentum
/// 50 N*m*s, rotor inertia 0.05 kg*m^2.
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

/// Wheel suite plus a 3-MTQ triad and its mandatory truth-side field.
fn wheel_suite_with_mtqs() -> ActuatorSuiteSpec {
    let mut suite = wheel_suite();
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    suite.magnetorquers = axes
        .iter()
        .enumerate()
        .map(|(i, &axis)| {
            MagnetorquerSpec::new(format!("mtq-{i}"), axis, 20.0).expect("mtq spec builds")
        })
        .collect();
    suite.magnetic_field = Some(MagneticFieldConfig::Dipole {
        epoch_decimal_year: 2025.0,
        gmst0_rad: 0.0,
    });
    suite
}

fn rigid_body() -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit: Some(ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, 7.546053, 0.0],
        }),
        actuators: Some(wheel_suite()),
    }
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

/// Attitude-only closed-loop fixture: identical for the PD and the
/// scripted runs except the controller configuration.
fn closed_loop_request(controller: ControllerConfig) -> AocsComponentRunRequest {
    AocsComponentRunRequest {
        rigid_body: rigid_body(),
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 50,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance: inertial_hold_timeline(),
        controller,
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    }
}

/// The shared M7 lane truth: the K5-relocated initial-state seeds and
/// truth-segment integrator (identical for the PD and scripted runs).
fn m7_truth() -> AdcsHarnessTruth {
    AdcsHarnessTruth {
        q0_bi: QUAT_IDENTITY,
        omega0_b_rad_s: [0.01, -0.005, 0.02],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    }
}

/// Scripted config replicating the PD law over the frozen input vector.
fn scripted_pd_config() -> ScriptedControllerConfig {
    ScriptedControllerConfig {
        tau_x: "-(kp_x * y[4]) - kd_x * y[7]".to_string(),
        tau_y: "-(kp_y * y[5]) - kd_y * y[8]".to_string(),
        tau_z: "-(kp_z * y[6]) - kd_z * y[9]".to_string(),
        params: vec![
            ("kp_x".to_string(), KP[0]),
            ("kp_y".to_string(), KP[1]),
            ("kp_z".to_string(), KP[2]),
            ("kd_x".to_string(), KD[0]),
            ("kd_y".to_string(), KD[1]),
            ("kd_z".to_string(), KD[2]),
        ],
        output: ScriptedOutputKind::BodyTorque,
        integral_leak_per_s: 0.0,
        integral_limit_rad_s: 1.0,
        output_limit: [1.0e3; 3],
    }
}

/// Minimal scripted config: `tau_x` as given, y/z zero, huge output limit.
fn probe_config(tau_x: &str) -> ScriptedControllerConfig {
    ScriptedControllerConfig {
        tau_x: tau_x.to_string(),
        tau_y: "0".to_string(),
        tau_z: "0".to_string(),
        params: Vec::new(),
        output: ScriptedOutputKind::BodyTorque,
        integral_leak_per_s: 0.0,
        integral_limit_rad_s: 1.0e6,
        output_limit: [1.0e300; 3],
    }
}

fn nav(q_bi: Quat, omega_b_rad_s: [f64; 3]) -> NavigationState {
    NavigationState {
        t_s: 0.0,
        q_bi,
        omega_b_rad_s,
        gyro_bias_rad_s: None,
        covariance: None,
    }
}

fn reference(q_ri: Quat, omega_ref_b_rad_s: [f64; 3]) -> AttitudeReference {
    AttitudeReference {
        q_ri,
        omega_ref_b_rad_s,
        alpha_ref_b_rad_s2: [0.0; 3],
    }
}

/// Extract the body torque; exhaustive match (no wildcard arm) per the
/// scaffold-frozen `ControllerOutput` contract.
fn body_torque(output: &ControllerOutput) -> [f64; 3] {
    match output {
        ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
        ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
            panic!("BodyTorque config must emit BodyTorque, got {output:?}")
        }
    }
}

fn simulate(request: AocsComponentRunRequest) -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(request, m7_truth()).expect("closed-loop simulation succeeds")
}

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

// ---------------------------------------------------------------------------
// 1. MILESTONE KEY TEST: scripted-PD parity, tolerance 0
// ---------------------------------------------------------------------------

/// The scripted expressions `-(kp * e) - kd * omega_err` replicate the
/// native PD law bit for bit through the full closed loop: negation and
/// multiplication commute exactly in IEEE 754, so `(-(a*b))` equals
/// `((-a)*b)` bitwise and every telemetry channel must match with
/// tolerance 0.
#[test]
fn scripted_pd_parity_every_channel_bit_identical() {
    let pd = simulate(closed_loop_request(
        ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: KP,
                kd_nms_per_rad: KD,
            },
        },
    ));
    let scripted = simulate(closed_loop_request(ControllerConfig::Scripted {
        config: scripted_pd_config(),
    }));

    let a = &pd.telemetry;
    let b = &scripted.telemetry;
    a.validate().expect("PD telemetry validates");
    b.validate().expect("scripted telemetry validates");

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
        &pd.final_attitude_flat,
        &scripted.final_attitude_flat,
    );
}

// ---------------------------------------------------------------------------
// 2. Input-vector regression: every slot reads the documented value
// ---------------------------------------------------------------------------

#[test]
fn input_vector_slots_match_the_frozen_table_bit_exactly() {
    // Hand-picked finite inputs exercising every slot.
    let q_bi = quat_from_axis_angle([0.2, -0.4, 0.6], 0.3).expect("q_bi builds");
    let q_ri = quat_from_axis_angle([1.0, 0.5, -0.25], 0.15).expect("q_ri builds");
    let omega = [0.011, -0.007, 0.003];
    let omega_ref = [0.001, 0.002, -0.004];
    let b_field = [1.0e-5, -2.0e-5, 3.0e-5];
    // Two wheel momenta [3, 4]: RSS exactly 5.
    let wheel_momenta = [3.0, 4.0];
    let t_s = 12.5;
    let dt_s = 0.25;

    let nav_state = nav(q_bi, omega);
    let attitude_reference = reference(q_ri, omega_ref);
    let inputs = ControlInputs {
        t_s,
        dt_s,
        nav: &nav_state,
        reference: &attitude_reference,
        wheel_momenta_nms: &wheel_momenta,
        b_field_b_t: Some(b_field),
    };

    // Expected slot values recomputed with the same public quaternion
    // helpers (frozen input-vector table, scripted.rs module header).
    let dq = quat_error(q_ri, q_bi);
    let e_rad = quat_rotation_vector(dq);
    let omega_err = sub3(omega, omega_ref);
    let expected: [f64; SCRIPTED_INPUT_DIM] = [
        dq[0],
        dq[1],
        dq[2],
        dq[3],
        e_rad[0],
        e_rad[1],
        e_rad[2],
        omega_err[0],
        omega_err[1],
        omega_err[2],
        omega[0],
        omega[1],
        omega[2],
        // Integral slots on the first call: (1 - leak*dt)*0 + e_k*dt.
        e_rad[0] * dt_s,
        e_rad[1] * dt_s,
        e_rad[2] * dt_s,
        b_field[0],
        b_field[1],
        b_field[2],
        5.0, // wheel momentum RSS of [3, 4], exactly
        0.0, // t_in_mode on the first call after construction
        dt_s,
    ];

    for (slot, &value) in expected.iter().enumerate() {
        let mut controller = ScriptedController::new(probe_config(&format!("y[{slot}]")))
            .expect("probe controller builds");
        let output = controller.control(&inputs).expect("control succeeds");
        let torque_x = body_torque(&output)[0];
        assert_eq!(
            torque_x.to_bits(),
            value.to_bits(),
            "slot y[{slot}]: read {torque_x} vs documented {value}",
        );
    }

    // `t` is the absolute tick time inputs.t_s.
    let mut time_probe =
        ScriptedController::new(probe_config("t")).expect("time probe controller builds");
    let output = time_probe.control(&inputs).expect("control succeeds");
    assert_eq!(body_torque(&output)[0].to_bits(), t_s.to_bits());
}

// ---------------------------------------------------------------------------
// 3. Integral slots: leaky update, clamp, reset
// ---------------------------------------------------------------------------

#[test]
fn integral_slot_leaks_clamps_and_resets() {
    let dt_s = 0.5;
    let leak = 0.2;
    // Constant attitude error about +x with zero rates.
    let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.1).expect("q builds");
    let nav_state = nav(q, [0.0; 3]);
    let attitude_reference = reference(QUAT_IDENTITY, [0.0; 3]);
    let e_x = quat_rotation_vector(quat_error(QUAT_IDENTITY, q))[0];
    let inputs = ControlInputs {
        t_s: 0.0,
        dt_s,
        nav: &nav_state,
        reference: &attitude_reference,
        wheel_momenta_nms: &[],
        b_field_b_t: None,
    };

    let mut config = probe_config("y[13]");
    config.integral_leak_per_s = leak;
    let mut controller = ScriptedController::new(config).expect("controller builds");

    // First call: e_x * dt (the current tick's error is included).
    let first = body_torque(&controller.control(&inputs).expect("first call"))[0];
    assert_eq!(first.to_bits(), (e_x * dt_s).to_bits());

    // Second call: (1 - leak*dt) * (e_x*dt) + e_x*dt = 0.9*first + first,
    // within 1e-15.
    let second = body_torque(&controller.control(&inputs).expect("second call"))[0];
    let expected = (1.0 - leak * dt_s) * (e_x * dt_s) + e_x * dt_s;
    assert!(
        (second - expected).abs() <= 1.0e-15,
        "second integral read {second} vs expected {expected}",
    );

    // After reset() the first-call value repeats exactly.
    controller.reset();
    let after_reset = body_torque(&controller.control(&inputs).expect("post-reset call"))[0];
    assert_eq!(after_reset.to_bits(), (e_x * dt_s).to_bits());

    // With a tight integral limit and a large error the slot reads exactly
    // the limit: angle 1 rad gives e_x*dt = 0.5, clamped to 0.1.
    let q_large = quat_from_axis_angle([1.0, 0.0, 0.0], 1.0).expect("q builds");
    let nav_large = nav(q_large, [0.0; 3]);
    let saturating_inputs = ControlInputs {
        t_s: 0.0,
        dt_s,
        nav: &nav_large,
        reference: &attitude_reference,
        wheel_momenta_nms: &[],
        b_field_b_t: None,
    };
    let mut tight = probe_config("y[13]");
    tight.integral_limit_rad_s = 0.1;
    let mut saturated = ScriptedController::new(tight).expect("controller builds");
    let clamped = body_torque(&saturated.control(&saturating_inputs).expect("call"))[0];
    assert_eq!(clamped, 0.1, "integral slot must read exactly the limit");
}

// ---------------------------------------------------------------------------
// 4. t_in_mode accumulates per call and resets
// ---------------------------------------------------------------------------

#[test]
fn t_in_mode_starts_at_zero_accumulates_and_resets() {
    let dt_s = 0.25;
    let nav_state = nav(QUAT_IDENTITY, [0.0; 3]);
    let attitude_reference = reference(QUAT_IDENTITY, [0.0; 3]);
    let inputs = ControlInputs {
        t_s: 5.0,
        dt_s,
        nav: &nav_state,
        reference: &attitude_reference,
        wheel_momenta_nms: &[],
        b_field_b_t: None,
    };
    let mut controller = ScriptedController::new(probe_config("y[20]")).expect("controller builds");

    // First call sees exactly 0 (accumulation happens at the END of the
    // call).
    let first = body_torque(&controller.control(&inputs).expect("first call"))[0];
    assert_eq!(first, 0.0);
    assert_eq!(first.to_bits(), 0.0_f64.to_bits(), "positive zero");

    // Second call sees dt.
    let second = body_torque(&controller.control(&inputs).expect("second call"))[0];
    assert_eq!(second.to_bits(), dt_s.to_bits());

    // reset() zeroes the mode clock.
    controller.reset();
    let after_reset = body_torque(&controller.control(&inputs).expect("post-reset call"))[0];
    assert_eq!(after_reset, 0.0);
}

// ---------------------------------------------------------------------------
// 5. Output clamping and the Dipole output kind
// ---------------------------------------------------------------------------

#[test]
fn outputs_clamp_to_the_per_axis_limit_for_both_output_kinds() {
    let nav_state = nav(QUAT_IDENTITY, [0.0; 3]);
    let attitude_reference = reference(QUAT_IDENTITY, [0.0; 3]);
    let inputs = ControlInputs {
        t_s: 0.0,
        dt_s: 0.1,
        nav: &nav_state,
        reference: &attitude_reference,
        wheel_momenta_nms: &[],
        b_field_b_t: None,
    };

    let clamped_config = |expr: &str, output: ScriptedOutputKind| ScriptedControllerConfig {
        tau_x: expr.to_string(),
        tau_y: expr.to_string(),
        tau_z: expr.to_string(),
        params: Vec::new(),
        output,
        integral_leak_per_s: 0.0,
        integral_limit_rad_s: 1.0,
        output_limit: [0.5; 3],
    };

    // +1000 clamps to exactly +0.5 on every axis.
    let mut positive =
        ScriptedController::new(clamped_config("1000", ScriptedOutputKind::BodyTorque))
            .expect("controller builds");
    let torque = body_torque(&positive.control(&inputs).expect("control succeeds"));
    assert_eq!(torque, [0.5, 0.5, 0.5]);

    // -1000 clamps to exactly -0.5.
    let mut negative =
        ScriptedController::new(clamped_config("-1000", ScriptedOutputKind::BodyTorque))
            .expect("controller builds");
    let torque = body_torque(&negative.control(&inputs).expect("control succeeds"));
    assert_eq!(torque, [-0.5, -0.5, -0.5]);

    // The Dipole output kind emits ControllerOutput::Dipole with the same
    // clamping (units A*m^2).
    let mut dipole = ScriptedController::new(clamped_config("1000", ScriptedOutputKind::Dipole))
        .expect("controller builds");
    match dipole.control(&inputs).expect("control succeeds") {
        ControllerOutput::Dipole { dipole_a_m2 } => {
            assert_eq!(dipole_a_m2, [0.5, 0.5, 0.5]);
        }
        other @ (ControllerOutput::BodyTorque { .. } | ControllerOutput::Both { .. }) => {
            panic!("Dipole config must emit Dipole, got {other:?}")
        }
    }
}

// ---------------------------------------------------------------------------
// 6. Validation rejections name the failing axis/field
// ---------------------------------------------------------------------------

/// Assert the config is rejected with a validation error whose message
/// contains every needle, through BOTH validate() and new().
fn expect_config_rejected(config: ScriptedControllerConfig, needles: &[&str]) {
    let err = config.validate().expect_err("config must be rejected");
    assert!(
        matches!(err, LeibnizError::Validation(_)),
        "expected LeibnizError::Validation, got {err:?}",
    );
    let message = err.to_string();
    for needle in needles {
        assert!(
            message.contains(needle),
            "error message {message:?} does not contain {needle:?}",
        );
    }
    assert!(matches!(
        ScriptedController::new(config),
        Err(LeibnizError::Validation(_)),
    ));
}

#[test]
fn validation_rejections_name_the_axis_or_field() {
    // Unparsable expression.
    expect_config_rejected(probe_config("1 +"), &["tau_x", "parse"]);

    // Unknown identifier (compile error) names the axis.
    let mut unknown = probe_config("0");
    unknown.tau_y = "kp * y[4]".to_string();
    expect_config_rejected(unknown, &["tau_y", "kp"]);

    // y index 22 (== SCRIPTED_INPUT_DIM) rejected naming index and limit.
    expect_config_rejected(probe_config("y[22]"), &["tau_x", "y[22]", "22 slots"]);

    // Non-finite param value.
    let mut nan_param = probe_config("0");
    nan_param.params = vec![("gain".to_string(), f64::INFINITY)];
    expect_config_rejected(nan_param, &["gain", "finite"]);

    // Duplicate param name after trim.
    let mut duplicate = probe_config("0");
    duplicate.params = vec![("gain".to_string(), 1.0), ("gain ".to_string(), 2.0)];
    expect_config_rejected(duplicate, &["duplicate", "gain"]);

    // Negative leak.
    let mut negative_leak = probe_config("0");
    negative_leak.integral_leak_per_s = -1.0e-3;
    expect_config_rejected(negative_leak, &["integral_leak_per_s"]);

    // Zero integral limit.
    let mut zero_integral_limit = probe_config("0");
    zero_integral_limit.integral_limit_rad_s = 0.0;
    expect_config_rejected(zero_integral_limit, &["integral_limit_rad_s"]);

    // Zero and negative output-limit components name the index.
    let mut zero_output_limit = probe_config("0");
    zero_output_limit.output_limit = [1.0, 1.0, 0.0];
    expect_config_rejected(zero_output_limit, &["output_limit[2]"]);
    let mut negative_output_limit = probe_config("0");
    negative_output_limit.output_limit = [-1.0, 1.0, 1.0];
    expect_config_rejected(negative_output_limit, &["output_limit[0]"]);
}

#[test]
fn runtime_infinity_rejected_at_control_not_passed_through() {
    // "1/0" parses and compiles (y-independent division) but evaluates to
    // +inf: control() must fail fast with a validation error naming the
    // axis, never emit a non-finite command.
    let mut controller =
        ScriptedController::new(probe_config("1/0")).expect("1/0 compiles (runtime failure)");
    let nav_state = nav(QUAT_IDENTITY, [0.0; 3]);
    let attitude_reference = reference(QUAT_IDENTITY, [0.0; 3]);
    let inputs = ControlInputs {
        t_s: 0.0,
        dt_s: 0.1,
        nav: &nav_state,
        reference: &attitude_reference,
        wheel_momenta_nms: &[],
        b_field_b_t: None,
    };
    let err = controller
        .control(&inputs)
        .expect_err("inf must be rejected");
    assert!(
        matches!(err, LeibnizError::Validation(_)),
        "expected LeibnizError::Validation, got {err:?}",
    );
    assert!(err.to_string().contains("tau_x"), "{err}");
}

// ---------------------------------------------------------------------------
// 7. Registry closed set
// ---------------------------------------------------------------------------

#[test]
fn registry_builds_scripted_and_propagates_invalid_configs() {
    let valid = ControllerConfig::Scripted {
        config: scripted_pd_config(),
    };
    valid.validate().expect("valid scripted config validates");
    let controller = ControllerRegistry::build(&valid).expect("registry builds scripted");
    assert_eq!(controller.controller_id(), "scripted");

    // An invalid config propagates Err through BOTH validate and build.
    let mut bad_config = scripted_pd_config();
    bad_config.tau_z = "y[999]".to_string();
    let invalid = ControllerConfig::Scripted { config: bad_config };
    assert!(matches!(
        invalid.validate(),
        Err(LeibnizError::Validation(_)),
    ));
    assert!(matches!(
        ControllerRegistry::build(&invalid),
        Err(LeibnizError::Validation(_)),
    ));
}

// ---------------------------------------------------------------------------
// 8. Request pairing: Scripted-Dipole needs magnetorquers
// ---------------------------------------------------------------------------

#[test]
fn scripted_dipole_request_requires_magnetorquers() {
    let dipole_config = || ControllerConfig::Scripted {
        config: ScriptedControllerConfig {
            output: ScriptedOutputKind::Dipole,
            output_limit: [20.0; 3],
            ..scripted_pd_config()
        },
    };

    // No magnetorquers: rejected naming the magnetorquer requirement.
    let no_mtqs = closed_loop_request(dipole_config());
    let err = no_mtqs.validate().expect_err("request must be rejected");
    assert!(
        matches!(err, LeibnizError::Validation(_)),
        "expected LeibnizError::Validation, got {err:?}",
    );
    let message = err.to_string();
    assert!(message.contains("magnetorquer"), "{message}");
    assert!(message.contains("Dipole"), "{message}");

    // A 3-MTQ suite (with its mandatory truth-side field) validates, even
    // with environment.magnetic_field None: the scripted controller reads
    // its field slots as zeros, which is legal (unlike B-dot).
    let mut wired = closed_loop_request(dipole_config());
    wired.rigid_body.actuators = Some(wheel_suite_with_mtqs());
    assert!(wired.environment.magnetic_field.is_none());
    wired
        .validate()
        .expect("a Scripted-Dipole request with a 3-MTQ suite validates");
}
