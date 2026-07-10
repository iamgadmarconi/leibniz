//! M9 closed-loop RPO component-run tests (owned by the
//! rpo-simulation-service package): end-to-end v-bar approach into the
//! hold box, bit-identical deterministic replay, truth-vs-CW nonlinearity
//! bound over the first glideslope leg, delta-v budget abort, request
//! validation gates, and the RPO guidance-target slot reaching the
//! attitude guidance layer.

use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, PdGains,
        SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig},
        rpo::{
            GlideslopeImpulseCount, RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig,
            RpoChaserConfig, RpoComponentRunResponse, RpoExitRule, RpoPhaseSpec, RpoRunOutcome,
            RpoTargetAttitudeConfig, RpoTargetConfig, SafetyConfig, ScriptedAttitudeMode,
            TranslationalGuidanceConfig, glideslope_duration, glideslope_range_at,
        },
    },
    math::numerics::quaternion::{QUAT_IDENTITY, quat_rotate},
    mission::{
        attitude::{GyroSpec, MassProperties, ReactionWheelSpec},
        spacecraft::DockingPort,
    },
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
};

mod simulation_component_harness;
use simulation_component_harness::{
    RpoComponentRunRequest, RpoHarnessTruth, default_truth_integrator, run_rpo_component,
};

const MU_KM3_S2: f64 = 398600.4418;
const R_TARGET_KM: f64 = 7000.0;
const CONTROL_DT_S: f64 = 2.0;
const SEED: u64 = 7;

/// Chaser start offset in target LVLH, km (2 km behind on the v-bar).
const START_LVLH_KM: [f64; 3] = [0.0, -2.0, 0.0];
/// Glideslope arrival / hold point in target LVLH, km.
const HOLD_POINT_LVLH_KM: [f64; 3] = [0.0, -0.25, 0.0];
/// Hablani glideslope rates, km/s (negative closes, frozen convention).
const RHO_DOT_0_KM_S: f64 = -2.0e-3;
const RHO_DOT_T_KM_S: f64 = -1.0e-4;
/// Hold-box arrival criterion.
const HOLD_HALF_EXTENTS_KM: [f64; 3] = [0.03, 0.03, 0.03];
const HOLD_MAX_SPEED_KM_S: f64 = 5.0e-5;
const HOLD_DWELL_S: f64 = 60.0;

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn circular_target() -> RpoTargetConfig {
    RpoTargetConfig {
        object_id: "target".to_string(),
        mu_km3_s2: MU_KM3_S2,
        r0_km: [R_TARGET_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_KM3_S2 / R_TARGET_KM).sqrt(), 0.0],
        attitude_override: Some(RpoTargetAttitudeConfig::Scripted(
            ScriptedAttitudeMode::LvlhHold,
        )),
        port: None,
    }
}

/// Coupled chaser: 3 orthogonal wheels, gravity-gradient torque only,
/// PerfectNav, quaternion-feedback PD, identity initial attitude.
fn chaser() -> RpoChaserConfig {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds");
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let actuators = ActuatorSuiteSpec {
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
    };
    RpoChaserConfig {
        rigid_body: RigidBodySpec {
            mass_properties,
            layout: RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
            torques: vec![TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_KM3_S2,
            }],
            reference_orbit: None,
            actuators: Some(actuators),
        },
        r0_lvlh_km: START_LVLH_KM,
        v0_lvlh_km_s: [0.0; 3],
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        controller: ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.02, 0.02, 0.016],
                kd_nms_per_rad: [0.4, 0.4, 0.32],
            },
        },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
    }
}

fn approach_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: HOLD_POINT_LVLH_KM,
            rho_dot_0_km_s: RHO_DOT_0_KM_S,
            rho_dot_t_km_s: RHO_DOT_T_KM_S,
            impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        },
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.3 }],
        max_duration_s: None,
    }
}

fn hold_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "hold".to_string(),
        // 400 s keeps n*tof = 0.43 rad clear of the CW two-impulse
        // short-TOF singularity guard (det(n*N) ~ (n*t)^3 must exceed
        // 5e-2; 300 s would be rejected at guidance construction).
        translational: TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: HOLD_POINT_LVLH_KM,
            correction_period_s: 400.0,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::HoldBox {
            center_lvlh_km: HOLD_POINT_LVLH_KM,
            half_extents_km: HOLD_HALF_EXTENTS_KM,
            max_speed_km_s: HOLD_MAX_SPEED_KM_S,
            hold_s: HOLD_DWELL_S,
        }],
        max_duration_s: None,
    }
}

/// Initial glideslope distance-to-go, km.
fn rho0_km() -> f64 {
    norm3(sub3(START_LVLH_KM, HOLD_POINT_LVLH_KM))
}

/// Tick count covering the full glideslope duration plus `margin_s`.
fn ticks_for(margin_s: f64) -> usize {
    let duration_s = glideslope_duration(rho0_km(), RHO_DOT_0_KM_S, RHO_DOT_T_KM_S)
        .expect("glideslope duration is well-defined");
    ((duration_s + margin_s) / CONTROL_DT_S).ceil() as usize
}

fn request(phases: Vec<RpoPhaseSpec>, tick_count: usize) -> RpoComponentRunRequest {
    RpoComponentRunRequest {
        target: circular_target(),
        chaser: chaser(),
        phases,
        abort: RpoAbortPolicy::default(),
        navigation: RelativeNavConfig::Truth,
        // M10 defaults: behavior identical to M9 (the only permitted
        // M9-test edit — default-field addition from the M10 scaffold).
        safety: SafetyConfig::default(),
        docking: None,
        burn_model: RpoBurnModelConfig::Impulsive,
        t_start_s: 0.0,
        control_dt_s: CONTROL_DT_S,
        tick_count,
        seed: SEED,
    }
}

/// The shared M9 chaser lane truth: the K5-relocated initial-state seeds
/// and truth-segment integrator (values moved verbatim from the chaser
/// config / request).
fn rpo_truth() -> RpoHarnessTruth {
    RpoHarnessTruth {
        q0_bi: QUAT_IDENTITY,
        omega0_b_rad_s: [0.0; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        mass0_kg: None,
        integrator: default_truth_integrator(),
    }
}

fn vbar_request(tick_count: usize) -> RpoComponentRunRequest {
    request(vec![approach_phase(), hold_phase()], tick_count)
}

fn validate_response(response: &RpoComponentRunResponse) {
    response
        .telemetry
        .validate()
        .expect("rpo telemetry validates");
    response.adcs.validate().expect("adcs telemetry validates");
    response.nav.validate().expect("nav telemetry validates");
}

// ---------------------------------------------------------------------
// KEY TEST: end-to-end v-bar approach reaches the hold box.
// ---------------------------------------------------------------------

#[test]
fn vbar_approach_reaches_hold_box() {
    let tick_count = ticks_for(600.0);
    let span_end_s = tick_count as f64 * CONTROL_DT_S;
    let response =
        run_rpo_component(vbar_request(tick_count), rpo_truth()).expect("v-bar run succeeds");
    validate_response(&response);

    // The sequence completes BEFORE the span end.
    assert_eq!(
        response.outcome,
        RpoRunOutcome::SequenceComplete,
        "the hold-box dwell must complete the sequence (t_final {} s of {span_end_s} s)",
        response.t_final_s,
    );
    assert!(
        response.t_final_s < span_end_s,
        "completion must occur before the span end ({} s >= {span_end_s} s)",
        response.t_final_s,
    );

    // At the completion sample the chaser sits inside the hold box, slower
    // than the box speed ceiling.
    let last = response.telemetry.len() - 1;
    let position = response.telemetry.rel_position_lvlh_km[last];
    let velocity = response.telemetry.rel_velocity_lvlh_km_s[last];
    for axis in 0..3 {
        let offset = (position[axis] - HOLD_POINT_LVLH_KM[axis]).abs();
        assert!(
            offset <= HOLD_HALF_EXTENTS_KM[axis],
            "axis {axis} offset {offset} km exceeds the hold-box half extent \
             {} km (position {position:?})",
            HOLD_HALF_EXTENTS_KM[axis],
        );
    }
    let speed = norm3(velocity);
    assert!(
        speed <= HOLD_MAX_SPEED_KM_S,
        "completion-sample relative speed {speed} km/s exceeds {HOLD_MAX_SPEED_KM_S} km/s",
    );

    // Delta-v accounting: finite, positive, well under 10 m/s; every burn's
    // magnitude equals its inertial delta-v norm; the total equals the
    // ledger sum.
    assert!(
        response.total_dv_km_s.is_finite() && response.total_dv_km_s > 0.0,
        "total delta-v must be positive finite, got {}",
        response.total_dv_km_s,
    );
    assert!(
        response.total_dv_km_s < 0.01,
        "total delta-v {} km/s must stay below 0.01 km/s",
        response.total_dv_km_s,
    );
    assert!(!response.burns.is_empty(), "the run must execute burns");
    let mut ledger_sum = 0.0;
    for (index, burn) in response.burns.iter().enumerate() {
        let inertial_mag = norm3(burn.dv_inertial_km_s);
        assert!(
            (burn.dv_mag_km_s - inertial_mag).abs() <= 1e-12,
            "burn {index}: dv_mag {} differs from |dv_inertial| {inertial_mag}",
            burn.dv_mag_km_s,
        );
        ledger_sum += burn.dv_mag_km_s;
    }
    assert!(
        (response.total_dv_km_s - ledger_sum).abs() <= 1e-12,
        "total {} differs from the ledger sum {ledger_sum}",
        response.total_dv_km_s,
    );

    // Phase transitions: exactly the approach-to-hold transition plus the
    // terminal completion record (to_phase equals from_phase, frozen).
    assert_eq!(
        response.transitions.len(),
        2,
        "expected approach->hold plus the terminal record, got {:?}",
        response.transitions,
    );
    assert_eq!(response.transitions[0].from_phase, "approach");
    assert_eq!(response.transitions[0].to_phase, "hold");
    assert_eq!(response.transitions[1].from_phase, "hold");
    assert_eq!(response.transitions[1].to_phase, "hold");
    assert!(
        response.transitions[0].t_s < response.transitions[1].t_s,
        "transitions must be chronological",
    );
}

// ---------------------------------------------------------------------
// KEY TEST: deterministic replay is bit-identical.
// ---------------------------------------------------------------------

fn assert_bits_eq(a: f64, b: f64, label: &str) {
    assert_eq!(a.to_bits(), b.to_bits(), "{label}: {a} vs {b}");
}

fn assert_scalar_channel_bits(a: &[f64], b: &[f64], label: &str) {
    assert_eq!(a.len(), b.len(), "{label} length");
    for (index, (x, y)) in a.iter().zip(b).enumerate() {
        assert_bits_eq(*x, *y, &format!("{label}[{index}]"));
    }
}

fn assert_vec3_channel_bits(a: &[[f64; 3]], b: &[[f64; 3]], label: &str) {
    assert_eq!(a.len(), b.len(), "{label} length");
    for (index, (x, y)) in a.iter().zip(b).enumerate() {
        for axis in 0..3 {
            assert_bits_eq(x[axis], y[axis], &format!("{label}[{index}][{axis}]"));
        }
    }
}

fn assert_quat_channel_bits(a: &[[f64; 4]], b: &[[f64; 4]], label: &str) {
    assert_eq!(a.len(), b.len(), "{label} length");
    for (index, (x, y)) in a.iter().zip(b).enumerate() {
        for component in 0..4 {
            assert_bits_eq(
                x[component],
                y[component],
                &format!("{label}[{index}][{component}]"),
            );
        }
    }
}

/// K6: the authoritative terminal state (`final_chaser_state_flat`) was
/// removed from the component payload (frozen convention 7 — no component
/// payload carries authoritative absolute state). Determinism of the
/// terminal truth is pinned here via the derived nav telemetry terminal
/// row (bit-identical, `f64::to_bits`, tolerance 0) plus `t_final_s`; the
/// authoritative terminal state itself is pinned at the kernel-trace level
/// by `unified_engine_refactor.rs` (owned by another package).
fn assert_terminal_derived_telemetry_bits(
    first: &RpoComponentRunResponse,
    second: &RpoComponentRunResponse,
) {
    let (a, b) = (&first.telemetry, &second.telemetry);
    assert_eq!(
        a.times_s.len(),
        b.times_s.len(),
        "terminal-row times_s length"
    );
    assert!(!a.times_s.is_empty(), "telemetry must carry a terminal row");
    let last = a.times_s.len() - 1;
    assert_bits_eq(a.times_s[last], b.times_s[last], "terminal times_s row");
    for axis in 0..3 {
        assert_bits_eq(
            a.chaser_r_i_km[last][axis],
            b.chaser_r_i_km[last][axis],
            &format!("terminal chaser_r_i_km[{axis}]"),
        );
        assert_bits_eq(
            a.chaser_v_i_km_s[last][axis],
            b.chaser_v_i_km_s[last][axis],
            &format!("terminal chaser_v_i_km_s[{axis}]"),
        );
        assert_bits_eq(
            a.rel_position_lvlh_km[last][axis],
            b.rel_position_lvlh_km[last][axis],
            &format!("terminal rel_position_lvlh_km[{axis}]"),
        );
        assert_bits_eq(
            a.rel_velocity_lvlh_km_s[last][axis],
            b.rel_velocity_lvlh_km_s[last][axis],
            &format!("terminal rel_velocity_lvlh_km_s[{axis}]"),
        );
    }
    assert_bits_eq(first.t_final_s, second.t_final_s, "terminal t_final_s");
}

#[test]
fn replay_is_bit_identical() {
    // A shortened v-bar span (several glideslope burns, nav rows, and the
    // full telemetry surface) run twice from the identical request.
    let tick_count = 250;
    let first =
        run_rpo_component(vbar_request(tick_count), rpo_truth()).expect("first run succeeds");
    let second =
        run_rpo_component(vbar_request(tick_count), rpo_truth()).expect("second run succeeds");
    validate_response(&first);

    // RPO telemetry, every f64 channel bit-for-bit.
    let (a, b) = (&first.telemetry, &second.telemetry);
    assert_scalar_channel_bits(&a.times_s, &b.times_s, "rpo.times_s");
    assert_vec3_channel_bits(
        &a.rel_position_lvlh_km,
        &b.rel_position_lvlh_km,
        "rpo.rel_position_lvlh_km",
    );
    assert_vec3_channel_bits(
        &a.rel_velocity_lvlh_km_s,
        &b.rel_velocity_lvlh_km_s,
        "rpo.rel_velocity_lvlh_km_s",
    );
    assert_scalar_channel_bits(&a.range_km, &b.range_km, "rpo.range_km");
    assert_scalar_channel_bits(
        &a.range_rate_km_s,
        &b.range_rate_km_s,
        "rpo.range_rate_km_s",
    );
    assert_eq!(a.active_phase, b.active_phase, "rpo.active_phase");
    assert_vec3_channel_bits(&a.target_r_i_km, &b.target_r_i_km, "rpo.target_r_i_km");
    assert_vec3_channel_bits(
        &a.target_v_i_km_s,
        &b.target_v_i_km_s,
        "rpo.target_v_i_km_s",
    );
    assert_vec3_channel_bits(&a.chaser_r_i_km, &b.chaser_r_i_km, "rpo.chaser_r_i_km");
    assert_vec3_channel_bits(
        &a.chaser_v_i_km_s,
        &b.chaser_v_i_km_s,
        "rpo.chaser_v_i_km_s",
    );

    // ADCS telemetry view.
    let (a, b) = (&first.adcs, &second.adcs);
    assert_scalar_channel_bits(&a.times_s, &b.times_s, "adcs.times_s");
    assert_quat_channel_bits(&a.q_true_bi, &b.q_true_bi, "adcs.q_true_bi");
    assert_quat_channel_bits(&a.q_ref_bi, &b.q_ref_bi, "adcs.q_ref_bi");
    assert_vec3_channel_bits(
        &a.omega_true_b_rad_s,
        &b.omega_true_b_rad_s,
        "adcs.omega_true_b_rad_s",
    );
    assert_vec3_channel_bits(
        &a.omega_ref_b_rad_s,
        &b.omega_ref_b_rad_s,
        "adcs.omega_ref_b_rad_s",
    );
    assert_vec3_channel_bits(
        &a.torque_cmd_b_nm,
        &b.torque_cmd_b_nm,
        "adcs.torque_cmd_b_nm",
    );
    assert_vec3_channel_bits(
        &a.torque_achieved_b_nm,
        &b.torque_achieved_b_nm,
        "adcs.torque_achieved_b_nm",
    );
    assert_scalar_channel_bits(
        &a.wheel_momentum_nms,
        &b.wheel_momentum_nms,
        "adcs.wheel_momentum_nms",
    );
    assert_scalar_channel_bits(
        &a.wheel_torque_nm,
        &b.wheel_torque_nm,
        "adcs.wheel_torque_nm",
    );

    // Navigation telemetry.
    let (a, b) = (&first.nav, &second.nav);
    assert_scalar_channel_bits(&a.times_s, &b.times_s, "nav.times_s");
    assert_quat_channel_bits(&a.q_est_bi, &b.q_est_bi, "nav.q_est_bi");
    assert_vec3_channel_bits(
        &a.omega_est_b_rad_s,
        &b.omega_est_b_rad_s,
        "nav.omega_est_b_rad_s",
    );
    assert_scalar_channel_bits(&a.nees, &b.nees, "nav.nees");

    // Terminal state, total delta-v, outcome, transitions, burns. K6
    // removed the authoritative terminal state from the payload; the
    // terminal truth determinism pin lives on the derived nav telemetry
    // terminal row (see `assert_terminal_derived_telemetry_bits`).
    assert_terminal_derived_telemetry_bits(&first, &second);
    assert_bits_eq(first.total_dv_km_s, second.total_dv_km_s, "total_dv_km_s");
    assert_bits_eq(first.t_final_s, second.t_final_s, "t_final_s");
    assert_eq!(first.outcome, second.outcome, "outcome");
    assert_eq!(first.transitions, second.transitions, "transitions");
    assert_eq!(first.burns.len(), second.burns.len(), "burn count");
    for (index, (x, y)) in first.burns.iter().zip(&second.burns).enumerate() {
        assert_eq!(x, y, "burn {index}");
        assert_bits_eq(
            x.dv_mag_km_s,
            y.dv_mag_km_s,
            &format!("burn {index} dv_mag"),
        );
        for axis in 0..3 {
            assert_bits_eq(
                x.dv_inertial_km_s[axis],
                y.dv_inertial_km_s[axis],
                &format!("burn {index} dv_inertial[{axis}]"),
            );
        }
    }
}

#[test]
fn unified_component_replay_matches_bitwise() {
    let tick_count = 250;
    let first =
        run_rpo_component(vbar_request(tick_count), rpo_truth()).expect("first simulate succeeds");
    let second =
        run_rpo_component(vbar_request(tick_count), rpo_truth()).expect("second simulate succeeds");
    validate_response(&first);
    validate_response(&second);

    assert_eq!(second.outcome, first.outcome);
    assert_bits_eq(second.t_final_s, first.t_final_s, "component.t_final_s");
    assert_bits_eq(
        second.total_dv_km_s,
        first.total_dv_km_s,
        "component.total_dv_km_s",
    );
    // K6 removed the authoritative terminal state from the payload; the
    // terminal truth determinism pin lives on the derived nav telemetry
    // terminal row (see `assert_terminal_derived_telemetry_bits`).
    assert_terminal_derived_telemetry_bits(&second, &first);
    assert_scalar_channel_bits(
        &second.telemetry.times_s,
        &first.telemetry.times_s,
        "component.rpo.times_s",
    );
    assert_scalar_channel_bits(
        &second.telemetry.range_km,
        &first.telemetry.range_km,
        "component.rpo.range_km",
    );
    assert_scalar_channel_bits(
        &second.adcs.times_s,
        &first.adcs.times_s,
        "component.adcs.times_s",
    );
    assert_scalar_channel_bits(
        &second.nav.times_s,
        &first.nav.times_s,
        "component.nav.times_s",
    );
}

// ---------------------------------------------------------------------
// Truth nonlinearity over the first glideslope leg stays bounded.
// ---------------------------------------------------------------------

#[test]
fn truth_nonlinearity_is_bounded() {
    // Single approach phase; run just past the first glideslope leg. The
    // first burn (tick 0) plans a CW transfer to the first closed-form
    // waypoint arriving at the first control tick at or after T / N; the
    // truth coasts there in full nonlinear two-body dynamics, so the
    // pre-burn relative position at the arrival tick measures the CW
    // model error over one leg (the M8 CW-vs-truth tolerance class).
    let rho0 = rho0_km();
    let duration_s = glideslope_duration(rho0, RHO_DOT_0_KM_S, RHO_DOT_T_KM_S)
        .expect("glideslope duration is well-defined");
    let leg_s = duration_s / 8.0;
    let arrival_s = (leg_s / CONTROL_DT_S).ceil() * CONTROL_DT_S;
    let tick_count = (arrival_s / CONTROL_DT_S) as usize + 10;

    let response = run_rpo_component(request(vec![approach_phase()], tick_count), rpo_truth())
        .expect("approach-only run succeeds");
    validate_response(&response);
    assert_eq!(response.outcome, RpoRunOutcome::SpanComplete);

    // CW-planned first waypoint: arrival point plus rho(T/N) back along the
    // glideslope line (the unit vector from the arrival point toward the
    // start).
    let rho_next = glideslope_range_at(rho0, RHO_DOT_0_KM_S, RHO_DOT_T_KM_S, leg_s).max(0.0);
    let line_unit = {
        let offset = sub3(START_LVLH_KM, HOLD_POINT_LVLH_KM);
        let norm = norm3(offset);
        [offset[0] / norm, offset[1] / norm, offset[2] / norm]
    };
    let waypoint = [
        HOLD_POINT_LVLH_KM[0] + rho_next * line_unit[0],
        HOLD_POINT_LVLH_KM[1] + rho_next * line_unit[1],
        HOLD_POINT_LVLH_KM[2] + rho_next * line_unit[2],
    ];

    let sample = response
        .telemetry
        .times_s
        .iter()
        .position(|&t| (t - arrival_s).abs() < 1e-9)
        .expect("waypoint-epoch sample exists");
    let miss_km = norm3(sub3(
        response.telemetry.rel_position_lvlh_km[sample],
        waypoint,
    ));
    assert!(
        miss_km < 5e-3,
        "first-leg nonlinear-truth miss {miss_km} km vs the CW waypoint \
         {waypoint:?} exceeds 5e-3 km at the 2 km scale",
    );
}

// ---------------------------------------------------------------------
// Abort on the delta-v budget.
// ---------------------------------------------------------------------

#[test]
fn abort_on_budget() {
    // The first glideslope departure burn alone (~2e-3 km/s) breaches a
    // 1e-4 km/s budget; with no abort phase declared the run terminates
    // with the Aborted outcome at the next sequencer poll.
    let tick_count = 50;
    let mut aborted_request = vbar_request(tick_count);
    aborted_request.abort = RpoAbortPolicy {
        dv_budget_km_s: Some(1e-4),
        abort_phase_index: None,
    };
    let response = run_rpo_component(aborted_request, rpo_truth()).expect("aborted run succeeds");
    validate_response(&response);

    match &response.outcome {
        RpoRunOutcome::Aborted { reason } => {
            assert!(
                reason.contains("budget"),
                "abort reason must name the breached budget, got {reason:?}",
            );
        }
        other => panic!("expected an Aborted outcome, got {other:?}"),
    }
    // The run stopped early, and the (validated) telemetry times are
    // strictly increasing with the terminal sample at t_final.
    let span_end_s = tick_count as f64 * CONTROL_DT_S;
    assert!(
        response.t_final_s < span_end_s,
        "abort must stop the run early ({} s of {span_end_s} s)",
        response.t_final_s,
    );
    assert_eq!(
        response.telemetry.times_s.last().copied(),
        Some(response.t_final_s),
    );
    assert!(response.total_dv_km_s > 1e-4, "the budget was breached");
}

// ---------------------------------------------------------------------
// Request validation gates.
// ---------------------------------------------------------------------

#[test]
fn validation_gates() {
    // Attitude-only chaser layout rejected (impulsive burns need the
    // translational block).
    let mut attitude_only = vbar_request(10);
    attitude_only.chaser.rigid_body.layout =
        RigidBodyLayout::new(false, false, 3, 0).expect("attitude-only layout builds");
    attitude_only.chaser.rigid_body.reference_orbit = Some(ReferenceOrbit::Kepler {
        mu_km3_s2: MU_KM3_S2,
        r0_km: [R_TARGET_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_KM3_S2 / R_TARGET_KM).sqrt(), 0.0],
    });
    assert!(matches!(
        attitude_only.validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Empty phase list rejected.
    let empty_phases = request(Vec::new(), 10);
    assert!(matches!(
        empty_phases.validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Spin target attitude with a non-unit spin axis rejected.
    let mut bad_spin = vbar_request(10);
    bad_spin.target.attitude_override = Some(RpoTargetAttitudeConfig::Scripted(
        ScriptedAttitudeMode::Spin {
            q0_bi: QUAT_IDENTITY,
            axis_b: [0.0, 0.0, 2.0],
            rate_rad_s: 0.01,
            t0_s: 0.0,
        },
    ));
    assert!(matches!(
        bad_spin.validate(),
        Err(LeibnizError::Validation(_))
    ));
}

#[test]
fn port_alignment_phase_requires_target_port() {
    // A PortAlignment phase with no target docking port must fail at the
    // request boundary (PortAlignment::reference would otherwise error at
    // the phase's FIRST mid-run tick — potentially hours into a long run
    // the validate path had reported as valid).
    let port_phase = RpoPhaseSpec {
        name: "final-align".to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: [1.0, 0.0, 0.0],
            chaser_reference_b: [0.0, 1.0, 0.0],
        },
        exit: Vec::new(),
        max_duration_s: None,
    };
    let portless = request(vec![approach_phase(), port_phase.clone()], 10);
    let Err(error) = portless.validate() else {
        panic!("PortAlignment without target.port must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("target.port"),
        "rejection must name the missing target port: {error}"
    );

    // The same request WITH a docking port validates.
    let mut with_port = request(vec![approach_phase(), port_phase], 10);
    with_port.target.port = Some(
        DockingPort::new("port-a", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("docking port builds"),
    );
    with_port
        .validate()
        .expect("PortAlignment with target.port validates");
}

#[test]
fn fsw_cadence_rules_apply_to_the_rpo_request() {
    // The FROZEN M5 cadence rules (shared single home with the ADCS request)
    // must gate the RPO component request too: a gyro whose sample rate is not
    // an integer multiple of the control rate would pass validate and then
    // ALWAYS fail inside prepare (FswPipeline::new classify_cadence), breaking
    // validate/run parity.
    let mut bad_gyro = vbar_request(10);
    bad_gyro.chaser.sensors.gyros = vec![
        // 0.3 Hz * 2.0 s = 0.6: not an integer multiple of the control rate.
        GyroSpec::new("gyro", 0.3, 1.0e-4, 1.0e-6, 1.0e-4, None).expect("gyro spec builds"),
    ];
    let Err(error) = bad_gyro.validate() else {
        panic!("a non-integer gyro cadence must be rejected at validate");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("integer multiple"),
        "rejection must name the cadence rule: {error}"
    );

    // An integer-multiple gyro rate passes the same gate.
    let mut good_gyro = vbar_request(10);
    good_gyro.chaser.sensors.gyros =
        vec![GyroSpec::new("gyro", 10.0, 1.0e-4, 1.0e-6, 1.0e-4, None).expect("gyro spec builds")];
    good_gyro
        .validate()
        .expect("an integer gyro cadence validates");
}

#[test]
fn midcourse_transfer_without_remaining_tof_is_rejected_at_validate() {
    // transfer_time_s at or below the quantized mid-course firing tick
    // always errors mid-run; the request boundary must reject it (the CLI
    // validate path and the run path must agree).
    let transfer_phase = RpoPhaseSpec {
        name: "hop".to_string(),
        translational: TranslationalGuidanceConfig::TransferToHold {
            target_lvlh_km: HOLD_POINT_LVLH_KM,
            transfer_time_s: 1.0,
            midcourse_correction: true,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: Vec::new(),
        max_duration_s: None,
    };
    let degenerate = request(vec![transfer_phase], 10);
    let Err(error) = degenerate.validate() else {
        panic!("a mid-course transfer with no remaining TOF must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("mid-course"),
        "rejection must name the mid-course timing: {error}"
    );
}

#[test]
fn zero_delta_v_transfer_coasts_instead_of_erroring() {
    // A TransferToHold phase activated exactly on its destination at rest
    // (a v-bar CW equilibrium) plans an exactly-zero departure impulse.
    // The service must SKIP the null burn and coast — not propagate the
    // burn executor's null-burn rejection and destroy the whole run.
    let null_transfer = RpoPhaseSpec {
        name: "null-transfer".to_string(),
        translational: TranslationalGuidanceConfig::TransferToHold {
            // Destination == the chaser's initial relative state (START at
            // rest on the v-bar).
            target_lvlh_km: START_LVLH_KM,
            transfer_time_s: 1450.0,
            midcourse_correction: false,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: Vec::new(),
        max_duration_s: None,
    };
    let response = run_rpo_component(request(vec![null_transfer], 10), rpo_truth())
        .expect("a zero-delta-v transfer must coast, not error");
    validate_response(&response);
    assert_eq!(response.outcome, RpoRunOutcome::SpanComplete);
    // The departure tick executed no burn (the null impulse was skipped).
    assert!(
        response.burns.is_empty(),
        "no burn may be recorded for a skipped null impulse, got {:?}",
        response.burns,
    );
    assert_eq!(response.total_dv_km_s, 0.0);
}

// ---------------------------------------------------------------------
// The RPO guidance-target slot reaches the attitude guidance layer.
// ---------------------------------------------------------------------

#[test]
fn target_slot_reaches_guidance() {
    // Coast translationally with TargetPointing attitude: the recorded
    // attitude reference must map the body boresight onto the
    // chaser-to-target line of sight computed from the recorded truth
    // geometry at the same tick (loose 1e-6 rad: reference vs truth
    // geometry at tick boundaries; with PerfectNav the construction is
    // exact to rounding).
    let phase = RpoPhaseSpec {
        name: "point".to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        },
        exit: Vec::new(),
        max_duration_s: None,
    };
    let response = run_rpo_component(request(vec![phase], 5), rpo_truth())
        .expect("target-pointing run succeeds");
    validate_response(&response);
    assert_eq!(response.outcome, RpoRunOutcome::SpanComplete);

    // Early tick: sample 0 (the t_start boundary truth drives both the
    // reference and the recorded geometry).
    let sample = 0;
    let q_ref = response.adcs.q_ref_bi[sample];
    let los = sub3(
        response.telemetry.target_r_i_km[sample],
        response.telemetry.chaser_r_i_km[sample],
    );
    let los_unit = {
        let norm = norm3(los);
        [los[0] / norm, los[1] / norm, los[2] / norm]
    };
    let boresight_i = quat_rotate(q_ref, [1.0, 0.0, 0.0]);
    let cos = dot3(boresight_i, los_unit).clamp(-1.0, 1.0);
    let angle_rad = cos.acos();
    assert!(
        angle_rad < 1e-6,
        "the reference attitude must map the boresight onto the line of \
         sight (angle {angle_rad} rad)",
    );
}
