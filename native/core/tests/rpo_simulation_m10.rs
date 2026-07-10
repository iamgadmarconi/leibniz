//! M10 closed-loop RPO component-run integration tests (owned by the
//! rpo-m10-service-integration package): safety arming (terminate epoch
//! refinement, abort routing that exits the keep-out zone, passive-abort
//! screening), port-to-port capture (end-to-end and the hold-time
//! negative), RCS finite-burn trajectory dispersion under attitude error,
//! budget accounting with finite burns, the noisy-nav closed loop, the
//! M9 default-compatibility guard, and the M10 request validation gates.
//!
//! K4 CUTOVER DELTA RECORD (vs pre-K4 baseline f1b7b3d3): after moving the
//! RPO chaser truth onto the lane dynamics runtime and re-arming safety
//! events on the propagation EventDispatcher, this file was left
//! byte-untouched and every pin passed unchanged — i.e. |Δt_violation_s| = 0
//! and |Δtotal_dv| = 0 at pin resolution for the KOZ-terminate,
//! rate-envelope, passive-screen, Impulsive, and RcsFinite cases. The
//! envelope/screen exit epochs are bit-pinned to the CONTROL_DT_S tick grid
//! (tick-boundary policy dispatch is grid-exact by construction); the
//! KOZ-terminate case pins the refined epoch via the 1e-5 km sphere-range
//! invariant (|range - KOZ_RADIUS_KM| < 1e-5 km at t_violation_s), not an
//! absolute epoch, and the armed-event refinement under the frozen
//! SAFETY_EVENT_XTOL_S/GTOL options satisfies it identically.
//!
//! K5 NOTE: the fixture moved the chaser truth seeds (initial quaternion,
//! body rate, wheel momenta, mass) and the truth-segment integrator verbatim
//! from the deleted FSW-request fields onto the harness `RpoHarnessTruth`
//! struct with zero numeric change; every K4 pin above holds unchanged.

use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, PdGains,
        SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec, torques::TorqueModelConfig},
        rpo::{
            CaptureCriteria, ExitReason, GlideslopeImpulseCount, KeepOutZoneShape,
            NoisyRangeBearingConfig, PassiveAbortConfig, RelativeNavConfig, RpoAbortPolicy,
            RpoBurnModelConfig, RpoChaserConfig, RpoComponentRunResponse, RpoDockingConfig,
            RpoExitRule, RpoPhaseSpec, RpoRunOutcome, RpoTargetAttitudeConfig, RpoTargetConfig,
            SafetyConditionSpec, SafetyConfig, SafetyEventKind, ScriptedAttitudeMode,
            TranslationalGuidanceConfig, ViolationPolicy, glideslope_duration,
        },
    },
    math::numerics::quaternion::QUAT_IDENTITY,
    mission::{
        attitude::{MassProperties, ReactionWheelSpec},
        spacecraft::{DockingPort, FuelTank, PropulsionSystem, ThrusterSpec},
    },
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
};

mod simulation_component_harness;
use simulation_component_harness::{
    RpoComponentRunRequest, RpoHarnessTruth, default_truth_integrator, run_rpo_component,
};

const MU_KM3_S2: f64 = 398600.4418;
const R_TARGET_KM: f64 = 6778.0;
const CONTROL_DT_S: f64 = 2.0;
const SEED: u64 = 11;

/// Chaser start offset in target LVLH, km (2 km behind on the v-bar).
const START_LVLH_KM: [f64; 3] = [0.0, -2.0, 0.0];
/// Approach destination driving THROUGH the 0.5 km keep-out sphere.
const APPROACH_POINT_LVLH_KM: [f64; 3] = [0.0, -0.1, 0.0];
/// Keep-out sphere radius, km.
const KOZ_RADIUS_KM: f64 = 0.5;
/// Hablani glideslope rates, km/s (negative closes, frozen convention).
const RHO_DOT_0_KM_S: f64 = -2.0e-3;
const RHO_DOT_T_KM_S: f64 = -1.0e-4;

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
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

/// Coupled chaser (the M9 vbar builder): 3 orthogonal wheels,
/// gravity-gradient torque only, PerfectNav, quaternion-feedback PD,
/// identity initial attitude, no mass state, no RCS.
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

/// Six 10 N unidirectional thrusters with orthogonal +/- axis force
/// directions mounted OFF-COM (parasitic torque on every burn).
fn rcs_six_off_com() -> PropulsionSystem {
    let specs: [(&str, [f64; 3], [f64; 3]); 6] = [
        ("t+x", [0.0, 0.9, 0.2], [1.0, 0.0, 0.0]),
        ("t-x", [0.0, -0.9, 0.2], [-1.0, 0.0, 0.0]),
        ("t+y", [0.2, 0.0, 0.9], [0.0, 1.0, 0.0]),
        ("t-y", [0.2, 0.0, -0.9], [0.0, -1.0, 0.0]),
        ("t+z", [0.9, 0.2, 0.0], [0.0, 0.0, 1.0]),
        ("t-z", [-0.9, 0.2, 0.0], [0.0, 0.0, -1.0]),
    ];
    let thrusters: Vec<ThrusterSpec> = specs
        .iter()
        .map(|(name, position_b_m, direction_b)| {
            ThrusterSpec::new(*name, *position_b_m, *direction_b, 10.0, 220.0)
                .expect("thruster spec builds")
        })
        .collect();
    PropulsionSystem::new(
        vec![FuelTank::new("tank", 20.0).expect("tank builds")],
        thrusters,
        vec![0; 6],
    )
    .expect("propulsion builds")
}

/// Chaser variant carrying a live mass state and the off-COM RCS suite
/// (the RcsFinite burn realization surface).
fn chaser_with_rcs() -> RpoChaserConfig {
    let mut config = chaser();
    config.rigid_body.layout =
        RigidBodyLayout::new(true, true, 3, 0).expect("mass-extended layout builds");
    // K5: the 100 kg initial-mass truth seed moved onto the harness truth
    // (see `rcs_truth`).
    config
        .rigid_body
        .actuators
        .as_mut()
        .expect("chaser declares actuators")
        .rcs = Some(rcs_six_off_com());
    config
}

/// Six 10 N unidirectional thrusters with orthogonal +/- axis force
/// directions mounted AT the COM (no parasitic torque): the burn
/// direction stays controlled over LONG finite burns, which the
/// deferral / cancellation tests below need (an off-COM suite's ~9 N*m
/// parasitic torque overwhelms the 0.2 N*m wheels and tumbles the
/// thrust direction).
fn rcs_six_at_com() -> PropulsionSystem {
    let specs: [(&str, [f64; 3]); 6] = [
        ("t+x", [1.0, 0.0, 0.0]),
        ("t-x", [-1.0, 0.0, 0.0]),
        ("t+y", [0.0, 1.0, 0.0]),
        ("t-y", [0.0, -1.0, 0.0]),
        ("t+z", [0.0, 0.0, 1.0]),
        ("t-z", [0.0, 0.0, -1.0]),
    ];
    let thrusters: Vec<ThrusterSpec> = specs
        .iter()
        .map(|(name, direction_b)| {
            ThrusterSpec::new(*name, [0.0; 3], *direction_b, 10.0, 220.0)
                .expect("thruster spec builds")
        })
        .collect();
    PropulsionSystem::new(
        vec![FuelTank::new("tank", 20.0).expect("tank builds")],
        thrusters,
        vec![0; 6],
    )
    .expect("propulsion builds")
}

/// Chaser variant with the COM-mounted RCS suite (controlled long burns).
fn chaser_with_com_rcs() -> RpoChaserConfig {
    let mut config = chaser_with_rcs();
    config
        .rigid_body
        .actuators
        .as_mut()
        .expect("chaser declares actuators")
        .rcs = Some(rcs_six_at_com());
    config
}

fn approach_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: APPROACH_POINT_LVLH_KM,
            rho_dot_0_km_s: RHO_DOT_0_KM_S,
            rho_dot_t_km_s: RHO_DOT_T_KM_S,
            impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        },
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.05 }],
        max_duration_s: None,
    }
}

/// Open-loop retreat away from the target along the v-bar (the chaser
/// approaches from negative y, so away is the -y direction), exiting the
/// sequence above 2.5 km.
fn retreat_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "retreat".to_string(),
        translational: TranslationalGuidanceConfig::Retreat {
            direction_lvlh: [0.0, -1.0, 0.0],
            rate_km_s: 2.0e-3,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::RangeAbove { range_km: 2.5 }],
        max_duration_s: None,
    }
}

fn koz_sphere(policy: ViolationPolicy) -> SafetyConditionSpec {
    SafetyConditionSpec::KeepOutZone {
        shape: KeepOutZoneShape::Sphere {
            radius_km: KOZ_RADIUS_KM,
        },
        policy,
    }
}

fn request(phases: Vec<RpoPhaseSpec>, tick_count: usize) -> RpoComponentRunRequest {
    RpoComponentRunRequest {
        target: circular_target(),
        chaser: chaser(),
        phases,
        abort: RpoAbortPolicy::default(),
        navigation: RelativeNavConfig::Truth,
        safety: SafetyConfig::default(),
        docking: None,
        burn_model: RpoBurnModelConfig::Impulsive,
        t_start_s: 0.0,
        control_dt_s: CONTROL_DT_S,
        tick_count,
        seed: SEED,
    }
}

/// The shared M10 chaser lane truth: the K5-relocated initial-state seeds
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

/// Truth for the RCS-carrying chaser variants (`chaser_with_rcs` /
/// `chaser_with_com_rcs`): live 100 kg mass state (K5: moved verbatim from
/// the deleted chaser initial-mass seed).
fn rcs_truth() -> RpoHarnessTruth {
    RpoHarnessTruth {
        mass0_kg: Some(100.0),
        ..rpo_truth()
    }
}

/// Tick count covering the full glideslope duration plus `margin_s`.
fn approach_ticks(margin_s: f64) -> usize {
    let rho0 = norm3(sub3(START_LVLH_KM, APPROACH_POINT_LVLH_KM));
    let duration_s = glideslope_duration(rho0, RHO_DOT_0_KM_S, RHO_DOT_T_KM_S)
        .expect("glideslope duration is well-defined");
    ((duration_s + margin_s) / CONTROL_DT_S).ceil() as usize
}

fn validate_response(response: &RpoComponentRunResponse) {
    response
        .telemetry
        .validate()
        .expect("rpo telemetry validates");
    response.adcs.validate().expect("adcs telemetry validates");
    response.nav.validate().expect("nav telemetry validates");
}

fn assert_bits_eq(a: f64, b: f64, label: &str) {
    assert_eq!(a.to_bits(), b.to_bits(), "{label}: {a} vs {b}");
}

fn assert_scalar_series_bits(a: &[f64], b: &[f64], label: &str) {
    assert_eq!(a.len(), b.len(), "{label} length");
    for (index, (x, y)) in a.iter().zip(b).enumerate() {
        assert_bits_eq(*x, *y, &format!("{label}[{index}]"));
    }
}

fn assert_vec3_series_bits(a: &[[f64; 3]], b: &[[f64; 3]], label: &str) {
    assert_eq!(a.len(), b.len(), "{label} length");
    for (index, (x, y)) in a.iter().zip(b).enumerate() {
        for axis in 0..3 {
            assert_bits_eq(x[axis], y[axis], &format!("{label}[{index}][{axis}]"));
        }
    }
}

/// K6: the authoritative terminal state (`final_chaser_state_flat`) was
/// removed from the component payload (frozen convention 7 — no component
/// payload carries authoritative absolute state). Replay determinism is
/// pinned bit-identically (`f64::to_bits`, tolerance 0) on the full derived
/// LVLH + inertial nav telemetry series instead; the authoritative terminal
/// state itself is pinned at the kernel-trace level by
/// `unified_engine_refactor.rs` (owned by another package).
fn assert_derived_telemetry_series_bits(
    first: &RpoComponentRunResponse,
    second: &RpoComponentRunResponse,
    label: &str,
) {
    let (a, b) = (&first.telemetry, &second.telemetry);
    assert_scalar_series_bits(&a.times_s, &b.times_s, &format!("{label} times_s"));
    assert_vec3_series_bits(
        &a.rel_position_lvlh_km,
        &b.rel_position_lvlh_km,
        &format!("{label} rel_position_lvlh_km"),
    );
    assert_vec3_series_bits(
        &a.rel_velocity_lvlh_km_s,
        &b.rel_velocity_lvlh_km_s,
        &format!("{label} rel_velocity_lvlh_km_s"),
    );
    assert_vec3_series_bits(
        &a.chaser_r_i_km,
        &b.chaser_r_i_km,
        &format!("{label} chaser_r_i_km"),
    );
    assert_vec3_series_bits(
        &a.chaser_v_i_km_s,
        &b.chaser_v_i_km_s,
        &format!("{label} chaser_v_i_km_s"),
    );
    assert_vec3_series_bits(
        &a.target_r_i_km,
        &b.target_r_i_km,
        &format!("{label} target_r_i_km"),
    );
    assert_vec3_series_bits(
        &a.target_v_i_km_s,
        &b.target_v_i_km_s,
        &format!("{label} target_v_i_km_s"),
    );
    assert_bits_eq(
        first.t_final_s,
        second.t_final_s,
        &format!("{label} t_final_s"),
    );
}

/// Truth relative LVLH position from the recorded inertial channels
/// (rows of the RSW basis: R radial, S along-track, W cross-track).
fn truth_rel_lvlh(target_r: [f64; 3], target_v: [f64; 3], chaser_r: [f64; 3]) -> [f64; 3] {
    let r_hat = {
        let n = norm3(target_r);
        [target_r[0] / n, target_r[1] / n, target_r[2] / n]
    };
    let h = cross3(target_r, target_v);
    let w_hat = {
        let n = norm3(h);
        [h[0] / n, h[1] / n, h[2] / n]
    };
    let s_hat = cross3(w_hat, r_hat);
    let dr = sub3(chaser_r, target_r);
    [dot3(dr, r_hat), dot3(dr, s_hat), dot3(dr, w_hat)]
}

// ---------------------------------------------------------------------
// (1) KOZ terminate epoch: the armed in-segment event refines the
// violation time onto the keep-out sphere.
// ---------------------------------------------------------------------

#[test]
fn koz_terminate_refines_the_violation_epoch() {
    let tick_count = approach_ticks(600.0);
    let span_end_s = tick_count as f64 * CONTROL_DT_S;
    let mut terminate_request = request(vec![approach_phase()], tick_count);
    terminate_request.safety.conditions = vec![koz_sphere(ViolationPolicy::Terminate)];
    let response =
        run_rpo_component(terminate_request, rpo_truth()).expect("terminate run succeeds");
    validate_response(&response);

    match &response.outcome {
        RpoRunOutcome::KozViolation {
            condition_id,
            t_violation_s,
        } => {
            assert_eq!(condition_id, "koz[0]");
            assert_bits_eq(*t_violation_s, response.t_final_s, "violation epoch");
        }
        other => panic!("expected KozViolation, got {other:?}"),
    }

    // Refined epoch: the truth range at t_final sits ON the sphere.
    let last = response.telemetry.len() - 1;
    let range = response.telemetry.range_km[last];
    assert!(
        (range - KOZ_RADIUS_KM).abs() < 1e-5,
        "terminal truth range {range} km must sit on the {KOZ_RADIUS_KM} km \
         keep-out sphere within 1e-5 km (armed-event refinement)",
    );
    // Strictly inside the run span, with an early-terminated sample count.
    assert!(
        response.t_final_s > 0.0 && response.t_final_s < span_end_s,
        "t_final {} must lie strictly inside (0, {span_end_s})",
        response.t_final_s,
    );
    assert!(
        response.telemetry.len() < tick_count + 1,
        "an early termination must record fewer samples than the full span",
    );
    // The armed-event record names the condition and carries the refined
    // in-segment kind (the boundary check alone would stop up to a full
    // tick of closing deep — the 1e-5 km epoch tolerance above needs the
    // event refinement).
    assert!(
        response
            .safety_events
            .iter()
            .any(|event| event.condition_id == "koz[0]"
                && event.kind == SafetyEventKind::ArmedEventHit),
        "safety events must hold an ArmedEventHit for koz[0], got {:?}",
        response.safety_events,
    );
    // The safety margin channel is present and sample-major with 1 column.
    assert_eq!(response.telemetry.safety_condition_ids, vec!["koz[0]"]);
    assert_eq!(
        response.telemetry.safety_margins_flat.len(),
        response.telemetry.len(),
    );
}

// ---------------------------------------------------------------------
// (2) KEY TEST: an Abort-policy KOZ violation routes into the retreat
// phase and exits the zone.
// ---------------------------------------------------------------------

#[test]
fn abort_policy_koz_violation_retreats_and_exits_the_zone() {
    // Approach-to-KOZ time plus the 2 km retreat at 2e-3 km/s plus margin.
    let tick_count = approach_ticks(1600.0);
    let mut abort_request = request(vec![approach_phase(), retreat_phase()], tick_count);
    abort_request.abort = RpoAbortPolicy {
        dv_budget_km_s: None,
        abort_phase_index: Some(1),
    };
    abort_request.safety.conditions = vec![koz_sphere(ViolationPolicy::Abort)];
    let response = run_rpo_component(abort_request, rpo_truth()).expect("abort run succeeds");
    validate_response(&response);

    // The abort transition names the safety condition.
    let abort_transition = response
        .transitions
        .iter()
        .find(|record| {
            matches!(
                &record.reason,
                ExitReason::SafetyViolation { condition_id } if condition_id == "koz[0]"
            )
        })
        .unwrap_or_else(|| {
            panic!(
                "expected a SafetyViolation transition into the retreat phase, \
                 got {:?}",
                response.transitions,
            )
        });
    assert_eq!(abort_transition.to_phase, "retreat");

    // No KozViolation outcome: the retreat completed the sequence (or the
    // span ended while retreating).
    assert!(
        matches!(
            response.outcome,
            RpoRunOutcome::SequenceComplete | RpoRunOutcome::SpanComplete
        ),
        "the abort routing must not terminate the run, got {:?}",
        response.outcome,
    );

    // After the abort tick the range series eventually strictly increases.
    let abort_index = response
        .telemetry
        .times_s
        .iter()
        .position(|&t| t >= abort_transition.t_s)
        .expect("abort epoch inside the telemetry span");
    let ranges = &response.telemetry.range_km;
    let tail = ranges.len().saturating_sub(20);
    assert!(tail > abort_index, "the run must continue past the abort");
    for index in tail..ranges.len() - 1 {
        assert!(
            ranges[index + 1] > ranges[index],
            "the retreat range series must be strictly increasing at its \
             tail (sample {index}: {} then {})",
            ranges[index],
            ranges[index + 1],
        );
    }
    assert!(
        ranges[ranges.len() - 1] > ranges[abort_index],
        "the retreat must open the range",
    );

    // The chaser EXITED the zone: final truth margin positive; and the
    // penetration stayed shallow (bounded by one tick of closing).
    let margins = &response.telemetry.safety_margins_flat;
    assert_eq!(margins.len(), response.telemetry.len());
    assert!(
        *margins.last().expect("nonempty margins") > 0.0,
        "final truth KOZ margin must be positive, got {:?}",
        margins.last(),
    );
    let min_margin = margins.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        min_margin > -0.05,
        "the KOZ penetration must stay shallow (min margin {min_margin} km)",
    );
}

// ---------------------------------------------------------------------
// (3) Passive-abort screening fires BEFORE the truth violation and the
// retreat keeps the truth margin positive throughout.
// ---------------------------------------------------------------------

#[test]
fn passive_abort_screen_prevents_the_koz_entry() {
    // Hot approach: 8e-3 km/s initial closing, far above the nominal
    // profile; the CW screen predicts the keep-out entry well before it.
    let hot_approach = RpoPhaseSpec {
        name: "hot-approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: APPROACH_POINT_LVLH_KM,
            rho_dot_0_km_s: -8.0e-3,
            rho_dot_t_km_s: -1.0e-4,
            // Two legs keep n * tof clear of the CW short-TOF singularity
            // guard at this hot closing rate.
            impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.05 }],
        max_duration_s: None,
    };
    let mut screen_request = request(vec![hot_approach, retreat_phase()], 400);
    screen_request.abort = RpoAbortPolicy {
        dv_budget_km_s: None,
        abort_phase_index: Some(1),
    };
    screen_request.safety = SafetyConfig {
        conditions: vec![koz_sphere(ViolationPolicy::Terminate)],
        passive_abort: Some(PassiveAbortConfig {
            horizon_s: 300.0,
            sample_count: 50,
            policy: ViolationPolicy::Abort,
        }),
    };
    let response = run_rpo_component(screen_request, rpo_truth()).expect("screen run succeeds");
    validate_response(&response);

    // The screen margin channel is present and goes nonpositive.
    let passive = &response.telemetry.passive_abort_margin;
    assert_eq!(passive.len(), response.telemetry.len());
    let first_predicted = passive
        .iter()
        .position(|margin| margin.is_some_and(|value| value <= 0.0))
        .expect("the CW screen must predict the keep-out entry");

    // EVERY per-sample truth KOZ margin stays positive: the screening
    // prevented the entry, so the truth violation index is 'never' — at
    // least 2 ticks after the screen prediction.
    let margins = &response.telemetry.safety_margins_flat;
    assert_eq!(margins.len(), response.telemetry.len());
    let first_truth_violation = margins
        .iter()
        .position(|&margin| margin <= 0.0)
        .unwrap_or(usize::MAX);
    assert!(
        first_predicted + 2 <= first_truth_violation,
        "the screen (sample {first_predicted}) must fire at least 2 ticks \
         before the truth margin would go nonpositive \
         ({first_truth_violation})",
    );
    assert!(
        margins.iter().all(|&margin| margin > 0.0),
        "screening must keep every truth KOZ margin positive (min {})",
        margins.iter().copied().fold(f64::INFINITY, f64::min),
    );

    // The run retreated via the passive-abort forced routing and was never
    // terminated by the KOZ.
    assert!(
        response.transitions.iter().any(|record| matches!(
            &record.reason,
            ExitReason::SafetyViolation { condition_id } if condition_id == "passive_abort"
        )),
        "expected a passive_abort SafetyViolation transition, got {:?}",
        response.transitions,
    );
    assert!(
        matches!(
            response.outcome,
            RpoRunOutcome::SequenceComplete | RpoRunOutcome::SpanComplete
        ),
        "screening must prevent the terminate outcome, got {:?}",
        response.outcome,
    );
    // The prediction event is recorded.
    assert!(
        response
            .safety_events
            .iter()
            .any(|event| event.condition_id == "passive_abort"),
        "expected a PassiveAbortPredicted event, got {:?}",
        response.safety_events,
    );
}

// ---------------------------------------------------------------------
// (4) Capture end-to-end: the hold time completes and the run ends
// Captured.
// ---------------------------------------------------------------------

/// Docking geometry: target port boresight toward the chaser (-y in the
/// target LVLH-held body), chaser port boresight toward the target (+y),
/// both roll references on +z. At the epoch the LVLH frame coincides with
/// inertial axes, so the identity chaser attitude is port-aligned.
fn docking_request(tick_count: usize, criteria: CaptureCriteria) -> RpoComponentRunRequest {
    let mut docking_request = request(
        vec![RpoPhaseSpec {
            name: "final-hold".to_string(),
            translational: TranslationalGuidanceConfig::Coast,
            attitude: GuidanceModeConfig::PortAlignment {
                chaser_boresight_b: [0.0, 1.0, 0.0],
                chaser_reference_b: [0.0, 0.0, 1.0],
            },
            exit: Vec::new(),
            max_duration_s: None,
        }],
        tick_count,
    );
    docking_request.target.port = Some(
        DockingPort::new("tgt-port", [0.0; 3], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0])
            .expect("target port builds"),
    );
    docking_request.chaser.r0_lvlh_km = [0.0, -0.02, 0.0];
    docking_request.docking = Some(RpoDockingConfig {
        chaser_port: DockingPort::new("chsr-port", [0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
            .expect("chaser port builds"),
        criteria,
    });
    docking_request
}

fn generous_criteria() -> CaptureCriteria {
    CaptureCriteria {
        max_axial_offset_m: 50.0,
        max_lateral_offset_m: 20.0,
        min_closing_rate_m_s: -1.0,
        max_closing_rate_m_s: 1.0,
        max_misalignment_rad: 0.5,
        max_roll_error_rad: 0.5,
        max_relative_rate_rad_s: 0.1,
        hold_time_s: 5.0 * CONTROL_DT_S,
    }
}

#[test]
fn capture_completes_after_the_hold_time() {
    let tick_count = 20;
    let response = run_rpo_component(
        docking_request(tick_count, generous_criteria()),
        rpo_truth(),
    )
    .expect("capture run succeeds");
    validate_response(&response);

    let t_capture_s = match &response.outcome {
        RpoRunOutcome::Captured { t_capture_s } => *t_capture_s,
        other => panic!("expected Captured, got {other:?}"),
    };
    let capture = response.capture.as_ref().expect("capture summary present");
    assert!(capture.captured, "the summary must latch the capture");
    assert_bits_eq(
        capture.t_capture_s.expect("capture time recorded"),
        t_capture_s,
        "capture time",
    );

    // Hold-time accounting: the capture fires at least hold_time_s minus
    // one tick after the FIRST sample whose recorded port channels satisfy
    // the criteria.
    let telemetry = &response.telemetry;
    let criteria = generous_criteria();
    let first_satisfied = (0..telemetry.len())
        .find(|&index| {
            let axial = telemetry.port_axial_offset_m[index];
            let lateral = telemetry.port_lateral_offset_m[index];
            let closing = telemetry.port_closing_rate_m_s[index];
            let misalignment = telemetry.port_misalignment_rad[index];
            let roll = telemetry.port_roll_error_rad[index];
            axial >= 0.0
                && axial <= criteria.max_axial_offset_m
                && lateral <= criteria.max_lateral_offset_m
                && closing >= criteria.min_closing_rate_m_s
                && closing <= criteria.max_closing_rate_m_s
                && misalignment <= criteria.max_misalignment_rad
                && roll.abs() <= criteria.max_roll_error_rad
        })
        .expect("some sample satisfies the capture box");
    let t_first_satisfied = telemetry.times_s[first_satisfied];
    assert!(
        t_capture_s - t_first_satisfied >= criteria.hold_time_s - CONTROL_DT_S,
        "capture at {t_capture_s} s must trail the first satisfied sample \
         ({t_first_satisfied} s) by at least hold_time_s - dt",
    );

    // The five port channels have full (times_s) length.
    let samples = telemetry.len();
    assert_eq!(telemetry.port_axial_offset_m.len(), samples);
    assert_eq!(telemetry.port_lateral_offset_m.len(), samples);
    assert_eq!(telemetry.port_closing_rate_m_s.len(), samples);
    assert_eq!(telemetry.port_misalignment_rad.len(), samples);
    assert_eq!(telemetry.port_roll_error_rad.len(), samples);
}

// ---------------------------------------------------------------------
// (5) KEY TEST (system level): an unachievable relative-rate criterion
// prevents the capture and names itself.
// ---------------------------------------------------------------------

#[test]
fn unachievable_relative_rate_prevents_capture() {
    let tick_count = 20;
    let mut criteria = generous_criteria();
    criteria.max_relative_rate_rad_s = 1e-12;
    let response = run_rpo_component(docking_request(tick_count, criteria), rpo_truth())
        .expect("no-capture run succeeds");
    validate_response(&response);

    assert!(
        matches!(
            response.outcome,
            RpoRunOutcome::SpanComplete | RpoRunOutcome::SequenceComplete
        ),
        "the run must NOT capture, got {:?}",
        response.outcome,
    );
    let capture = response.capture.as_ref().expect("capture summary present");
    assert!(!capture.captured, "capture must not latch");
    assert_eq!(
        capture.last_violated.as_deref(),
        Some("relative_rate"),
        "the relative-rate criterion must be the blocker",
    );
}

// ---------------------------------------------------------------------
// (6) KEY TEST: attitude error corrupts RcsFinite burns (trajectory
// dispersion), while each run replays bit-identically; the Impulsive
// model shows a strictly smaller dispersion (the corruption is
// burn-realization physics).
// ---------------------------------------------------------------------

fn dispersion_request(
    omega0_b_rad_s: [f64; 3],
    burn_model: RpoBurnModelConfig,
) -> (RpoComponentRunRequest, RpoHarnessTruth) {
    let mut dispersion_request = request(
        vec![RpoPhaseSpec {
            name: "hop".to_string(),
            translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
                target_lvlh_km: [0.0, -0.1, 0.0],
                // Slow rates keep the two CW legs clear of the short-TOF
                // singularity guard over the 0.4 km slope.
                rho_dot_0_km_s: -1.0e-3,
                rho_dot_t_km_s: -2.0e-4,
                impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
            },
            attitude: GuidanceModeConfig::LvlhHold,
            exit: Vec::new(),
            max_duration_s: None,
        }],
        60,
    );
    dispersion_request.chaser = chaser_with_rcs();
    dispersion_request.chaser.r0_lvlh_km = [0.0, -0.5, 0.0];
    dispersion_request.burn_model = burn_model;
    let truth = RpoHarnessTruth {
        omega0_b_rad_s,
        ..rcs_truth()
    };
    (dispersion_request, truth)
}

#[test]
fn attitude_error_corrupts_rcs_finite_burns() {
    let rcs_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 10_000,
        direction_tolerance_rad: 0.5,
    };
    let run = |omega0: [f64; 3], model: RpoBurnModelConfig| -> RpoComponentRunResponse {
        let (dispersion_request, truth) = dispersion_request(omega0, model);
        let response =
            run_rpo_component(dispersion_request, truth).expect("dispersion run succeeds");
        validate_response(&response);
        response
    };

    let tumble = [0.0, 0.0, 0.02];
    let base_rcs = run([0.0; 3], rcs_model.clone());
    let tumble_rcs = run(tumble, rcs_model.clone());

    // Bit-identical replay of each RcsFinite run individually. K6 removed
    // the authoritative terminal state from the payload; the replay pin
    // moved onto the full derived LVLH + inertial telemetry series (see
    // `assert_derived_telemetry_series_bits`).
    for (omega0, reference) in [([0.0; 3], &base_rcs), (tumble, &tumble_rcs)] {
        let replay = run(omega0, rcs_model.clone());
        assert_derived_telemetry_series_bits(&replay, reference, "replay");
    }

    // The RcsFinite ledger holds finite-kind entries with positive
    // durations.
    assert!(
        !base_rcs.burns.is_empty(),
        "the RcsFinite run must command burns",
    );
    assert!(
        base_rcs.burns.iter().all(|burn| burn.duration_s > 0.0),
        "finite burns must carry positive durations, got {:?}",
        base_rcs.burns,
    );

    // Trajectory dispersion: the tumble corrupts the realized burns.
    let last = base_rcs.telemetry.len() - 1;
    let last_tumble = tumble_rcs.telemetry.len() - 1;
    let rcs_diff = norm3(sub3(
        base_rcs.telemetry.rel_position_lvlh_km[last],
        tumble_rcs.telemetry.rel_position_lvlh_km[last_tumble],
    ));
    assert!(
        rcs_diff > 5e-5,
        "the tumble must disperse the RcsFinite trajectory by more than \
         5e-5 km, got {rcs_diff} km",
    );

    // Impulsive control pair: the SAME omega0 difference produces a
    // strictly smaller dispersion (the corruption is burn-realization
    // physics, not initial-state divergence).
    let base_impulsive = run([0.0; 3], RpoBurnModelConfig::Impulsive);
    let tumble_impulsive = run(tumble, RpoBurnModelConfig::Impulsive);
    let impulsive_diff = norm3(sub3(
        base_impulsive.telemetry.rel_position_lvlh_km[base_impulsive.telemetry.len() - 1],
        tumble_impulsive.telemetry.rel_position_lvlh_km[tumble_impulsive.telemetry.len() - 1],
    ));
    assert!(
        impulsive_diff < rcs_diff,
        "the Impulsive dispersion ({impulsive_diff} km) must be strictly \
         smaller than the RcsFinite dispersion ({rcs_diff} km)",
    );
}

// ---------------------------------------------------------------------
// (7) Budget with finite burns: commanded delta-v accumulates and a
// tight budget yields the M9-frozen Aborted outcome.
// ---------------------------------------------------------------------

#[test]
fn finite_burn_budget_aborts_with_the_m9_outcome() {
    let mut budget_request = request(vec![approach_phase()], 30);
    budget_request.chaser = chaser_with_rcs();
    budget_request.burn_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 10_000,
        direction_tolerance_rad: 0.5,
    };
    budget_request.abort = RpoAbortPolicy {
        dv_budget_km_s: Some(1e-4),
        abort_phase_index: None,
    };
    let response = run_rpo_component(budget_request, rcs_truth()).expect("budget run succeeds");
    validate_response(&response);

    match &response.outcome {
        RpoRunOutcome::Aborted { reason } => {
            assert!(
                reason.contains("budget"),
                "the abort reason must name the budget, got {reason:?}",
            );
        }
        other => panic!("expected the M9-frozen Aborted outcome, got {other:?}"),
    }
    assert!(
        response.total_dv_km_s > 1e-4,
        "the commanded finite-burn delta-v must accumulate past the budget \
         (got {} km/s)",
        response.total_dv_km_s,
    );
    assert!(!response.burns.is_empty(), "the ledger holds the burn");
}

// ---------------------------------------------------------------------
// (7b) RcsFinite + VelocitySetpoint: the per-tick setpoint correction
// DEFERS to the active finite burn — the commanded-delta-v ledger counts
// the physical maneuver once, so a budget sized for the maneuver does
// not spuriously abort.
// ---------------------------------------------------------------------

#[test]
fn rcs_finite_velocity_setpoint_defers_to_the_active_burn() {
    // Retreat (a VelocitySetpoint every tick) under the RcsFinite model:
    // the 2e-3 km/s setpoint on the 100 kg chaser with 10 N thrusters
    // takes 20 s (10 ticks) to realize. Re-planning the (still-large)
    // residual every tick would ledger the one physical maneuver ~5.5x
    // over and trip the budget below.
    let mut setpoint_request = request(vec![retreat_phase()], 250);
    setpoint_request.chaser = chaser_with_com_rcs();
    setpoint_request.burn_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 10_000,
        direction_tolerance_rad: 0.5,
    };
    // Budget sized ~3x the physical 2e-3 km/s maneuver.
    setpoint_request.abort = RpoAbortPolicy {
        dv_budget_km_s: Some(6.0e-3),
        abort_phase_index: None,
    };
    let response = run_rpo_component(setpoint_request, rcs_truth()).expect("setpoint run succeeds");
    validate_response(&response);

    // No spurious budget abort: the retreat exits its range rule.
    assert_eq!(
        response.outcome,
        RpoRunOutcome::SequenceComplete,
        "a budget sized for the physical maneuver must not abort the retreat",
    );

    // Ledger physicality: one ~2e-3 km/s initial burn plus small
    // post-burn residual corrections — NOT a per-tick re-count of the
    // same residual.
    let first = response.burns.first().expect("the retreat commands a burn");
    assert!(
        first.dv_mag_km_s > 1.5e-3 && first.dv_mag_km_s < 2.5e-3,
        "the first burn must command the full setpoint correction, got {} km/s",
        first.dv_mag_km_s,
    );
    assert!(
        response.total_dv_km_s < 4.5e-3,
        "the commanded ledger must stay near the physical maneuver plus the
         open-loop drift corrections (got {} km/s for a 2e-3 km/s retreat)",
        response.total_dv_km_s,
    );

    // Deferral: no new ledger entry while the first burn is realizing.
    if response.burns.len() > 1 {
        assert!(
            response.burns[1].t_s >= first.t_s + first.duration_s - 1e-6,
            "a setpoint correction must defer to the active burn: burn 1 at \
             {} s inside the first burn's [{}, {}] s window",
            response.burns[1].t_s,
            first.t_s,
            first.t_s + first.duration_s,
        );
    }
}

// ---------------------------------------------------------------------
// (7c) A safety abort CANCELS the active finite burn: the outgoing
// phase's plan must not keep thrusting toward the target through a
// Coast abort posture.
// ---------------------------------------------------------------------

#[test]
fn safety_abort_cancels_the_active_finite_burn() {
    // Heavy chaser + hot approach: the tick-0 glideslope burn (8e-3 km/s
    // on 500 kg at 10 N) takes ~400 s (200 ticks) to realize; the KOZ
    // Abort fires ~45 s in, while the burn is still thrusting toward the
    // target, and routes into a Coast abort phase that never commands
    // translational actuation.
    let hot_approach = RpoPhaseSpec {
        name: "hot-approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: APPROACH_POINT_LVLH_KM,
            rho_dot_0_km_s: -8.0e-3,
            rho_dot_t_km_s: -1.0e-4,
            impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.05 }],
        max_duration_s: None,
    };
    let coast_abort = RpoPhaseSpec {
        name: "coast-abort".to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::LvlhHold,
        exit: Vec::new(),
        max_duration_s: None,
    };
    let mut abort_request = request(vec![hot_approach, coast_abort], 120);
    abort_request.chaser = chaser_with_com_rcs();
    abort_request.burn_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 10_000,
        direction_tolerance_rad: 0.5,
    };
    abort_request.abort = RpoAbortPolicy {
        dv_budget_km_s: None,
        abort_phase_index: Some(1),
    };
    abort_request.safety.conditions = vec![SafetyConditionSpec::KeepOutZone {
        shape: KeepOutZoneShape::Sphere { radius_km: 1.98 },
        policy: ViolationPolicy::Abort,
    }];
    // K5: the 500 kg initial-mass truth seed moved onto the harness truth.
    let truth = RpoHarnessTruth {
        mass0_kg: Some(500.0),
        ..rpo_truth()
    };
    let response = run_rpo_component(abort_request, truth).expect("abort run succeeds");
    validate_response(&response);

    // The abort routed into the Coast abort phase WHILE the first finite
    // burn was still realizing.
    let abort_transition = response
        .transitions
        .iter()
        .find(|record| {
            matches!(
                &record.reason,
                ExitReason::SafetyViolation { condition_id } if condition_id == "koz[0]"
            )
        })
        .unwrap_or_else(|| {
            panic!(
                "expected a koz[0] SafetyViolation transition, got {:?}",
                response.transitions,
            )
        });
    assert_eq!(abort_transition.to_phase, "coast-abort");
    let first_burn = response
        .burns
        .first()
        .expect("the approach commands a burn");
    assert!(
        abort_transition.t_s < first_burn.t_s + first_burn.duration_s,
        "the abort at {} s must land inside the first burn's [{}, {}] s window \
         (otherwise this test does not exercise the cancellation)",
        abort_transition.t_s,
        first_burn.t_s,
        first_burn.t_s + first_burn.duration_s,
    );

    // The cancellation: after the abort the chaser COASTS — the final
    // relative speed stays at the partially realized closing rate
    // (~9e-4 km/s). A stale plan surviving the abort would keep
    // accelerating toward the target for the rest of the run
    // (~5e-3 km/s by the final sample).
    let last = response.telemetry.len() - 1;
    let final_speed = norm3(response.telemetry.rel_velocity_lvlh_km_s[last]);
    assert!(
        final_speed < 2.0e-3,
        "the canceled burn must leave the chaser coasting (final relative \
         speed {final_speed} km/s)",
    );
}

// ---------------------------------------------------------------------
// (7d) A tick-boundary burn that instantaneously violates an armed
// closing-rate envelope starts the armed segment ALREADY violated: no
// in-segment crossing exists to refine, and the violation is detected
// as a BoundaryCrossing at the next tick boundary (never a degenerate
// bisection onto an invalid bracket).
// ---------------------------------------------------------------------

#[test]
fn burn_induced_envelope_violation_detects_at_the_next_boundary() {
    // The tick-0 glideslope impulse sets an 8e-3 km/s closing rate, past
    // the 2e-3 km/s envelope, in a single tick-boundary jump: the armed
    // margin is positive at the (pre-burn) boundary evaluation and
    // nonpositive on the post-burn state the segment integrates.
    let hot_approach = RpoPhaseSpec {
        name: "hot-approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: APPROACH_POINT_LVLH_KM,
            rho_dot_0_km_s: -8.0e-3,
            rho_dot_t_km_s: -1.0e-4,
            impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.05 }],
        max_duration_s: None,
    };
    let mut envelope_request = request(vec![hot_approach], 10);
    envelope_request.safety.conditions = vec![SafetyConditionSpec::ClosingRateEnvelope {
        knots: vec![(0.01, 2.0e-3), (10.0, 2.0e-3)],
        policy: ViolationPolicy::Terminate,
    }];
    let response = run_rpo_component(envelope_request, rpo_truth()).expect("envelope run succeeds");
    validate_response(&response);

    match &response.outcome {
        RpoRunOutcome::KozViolation {
            condition_id,
            t_violation_s,
        } => {
            assert_eq!(condition_id, "closing_rate[0]");
            // The next tick boundary — NOT a degenerate t_0 + xtol epoch
            // bisected out of a bracket whose lower endpoint was already
            // violated.
            assert_bits_eq(
                *t_violation_s,
                CONTROL_DT_S,
                "burn-induced envelope violation epoch",
            );
        }
        other => panic!("expected the envelope KozViolation, got {other:?}"),
    }
    let event = response
        .safety_events
        .iter()
        .find(|event| event.condition_id == "closing_rate[0]")
        .expect("the envelope violation must be recorded");
    assert_eq!(
        event.kind,
        SafetyEventKind::BoundaryCrossing,
        "an instantaneous burn-induced violation has no in-segment crossing \
         to refine",
    );
    assert!(
        response
            .safety_events
            .iter()
            .all(|event| event.kind != SafetyEventKind::ArmedEventHit),
        "no ArmedEventHit may be fabricated from an invalid bracket, got {:?}",
        response.safety_events,
    );
}

// ---------------------------------------------------------------------
// (7e) A Terminate-policy passive-screen crossing coinciding with a
// same-tick boundary abort still fires: the event is recorded and the
// run terminates (the pending forced abort must not consume it).
// ---------------------------------------------------------------------

#[test]
fn terminate_screen_crossing_fires_despite_a_same_tick_boundary_abort() {
    // The tick-0 velocity-setpoint burn sets an 8e-3 km/s closing rate
    // right-continuously; tick 1 then raises BOTH a boundary Abort (the
    // closing-rate envelope is violated) and a Terminate passive-screen
    // crossing (the CW coast prediction from the hot closing state enters
    // the 1 km KOZ inside the 300 s horizon) at the SAME boundary. (Tick
    // 0 itself is clean: the chaser starts at rest, an along-track offset
    // at rest is a CW coast equilibrium.)
    let drift_in = RpoPhaseSpec {
        name: "drift-in".to_string(),
        translational: TranslationalGuidanceConfig::Retreat {
            // 'Retreat' is an open-loop velocity setpoint: aim it AT the
            // target to build the hot closing rate in one impulse.
            direction_lvlh: [0.0, 1.0, 0.0],
            rate_km_s: 8.0e-3,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: Vec::new(),
        max_duration_s: None,
    };
    let mut screen_request = request(vec![drift_in, retreat_phase()], 50);
    screen_request.abort = RpoAbortPolicy {
        dv_budget_km_s: None,
        abort_phase_index: Some(1),
    };
    screen_request.safety = SafetyConfig {
        conditions: vec![
            SafetyConditionSpec::KeepOutZone {
                shape: KeepOutZoneShape::Sphere { radius_km: 1.0 },
                policy: ViolationPolicy::Log,
            },
            SafetyConditionSpec::ClosingRateEnvelope {
                knots: vec![(0.01, 4.0e-3), (10.0, 4.0e-3)],
                policy: ViolationPolicy::Abort,
            },
        ],
        passive_abort: Some(PassiveAbortConfig {
            horizon_s: 300.0,
            sample_count: 50,
            policy: ViolationPolicy::Terminate,
        }),
    };
    let response = run_rpo_component(screen_request, rpo_truth()).expect("screen run succeeds");
    validate_response(&response);

    // The Terminate screen wins the tick: the run stops at the tick-1
    // boundary with the frozen passive_abort id (the same-tick pending
    // closing-rate abort must not consume the crossing and leave the
    // screen latched out).
    match &response.outcome {
        RpoRunOutcome::KozViolation {
            condition_id,
            t_violation_s,
        } => {
            assert_eq!(condition_id, "passive_abort");
            assert_bits_eq(*t_violation_s, CONTROL_DT_S, "screen crossing epoch");
        }
        other => panic!("expected the Terminate screen to stop the run, got {other:?}"),
    }
    // The prediction event is recorded even though a forced abort was
    // pending on the same tick.
    assert!(
        response.safety_events.iter().any(|event| {
            event.condition_id == "passive_abort"
                && event.kind == SafetyEventKind::PassiveAbortPredicted
        }),
        "the PassiveAbortPredicted event must be recorded, got {:?}",
        response.safety_events,
    );
}

// ---------------------------------------------------------------------
// (8) Noisy-nav closed loop: the M9 v-bar approach still completes, the
// nav estimate visibly differs from truth, and the replay is
// bit-identical.
// ---------------------------------------------------------------------

#[test]
fn noisy_nav_closed_loop_reaches_the_hold_box() {
    // The M9 vbar phases: approach into a hold box (the M9 tolerances).
    let hold_point = [0.0, -0.25, 0.0];
    let approach = RpoPhaseSpec {
        name: "approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: hold_point,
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
    };
    let hold = RpoPhaseSpec {
        name: "hold".to_string(),
        translational: TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: hold_point,
            correction_period_s: 400.0,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::HoldBox {
            center_lvlh_km: hold_point,
            half_extents_km: [0.03, 0.03, 0.03],
            max_speed_km_s: 5.0e-5,
            hold_s: 60.0,
        }],
        max_duration_s: None,
    };
    let rho0 = norm3(sub3(START_LVLH_KM, hold_point));
    let duration_s = glideslope_duration(rho0, RHO_DOT_0_KM_S, RHO_DOT_T_KM_S)
        .expect("glideslope duration is well-defined");
    let tick_count = ((duration_s + 600.0) / CONTROL_DT_S).ceil() as usize;

    let noisy_request = || {
        let mut noisy_request = request(vec![approach.clone(), hold.clone()], tick_count);
        noisy_request.navigation = RelativeNavConfig::NoisyRangeBearing(NoisyRangeBearingConfig {
            sigma_range_km: 2e-3,
            sigma_range_rate_km_s: 1e-6,
            sigma_bearing_rad: 1e-3,
            bias_range_km: 0.0,
            bias_range_rate_km_s: 0.0,
            max_range_km: 100.0,
        });
        noisy_request
    };

    let first = run_rpo_component(noisy_request(), rpo_truth()).expect("noisy run succeeds");
    validate_response(&first);
    assert_eq!(
        first.outcome,
        RpoRunOutcome::SequenceComplete,
        "the noisy-nav approach must still reach the hold box",
    );

    // The recorded rel-position channel is the NAV ESTIMATE: at least one
    // sample differs from the truth-derived relative position by more
    // than 1e-4 km.
    let telemetry = &first.telemetry;
    let max_nav_error = (0..telemetry.len())
        .map(|index| {
            let truth = truth_rel_lvlh(
                telemetry.target_r_i_km[index],
                telemetry.target_v_i_km_s[index],
                telemetry.chaser_r_i_km[index],
            );
            norm3(sub3(telemetry.rel_position_lvlh_km[index], truth))
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_nav_error > 1e-4,
        "the noisy estimate must visibly differ from truth (max error \
         {max_nav_error} km)",
    );

    // Bit-identical replay.
    let second = run_rpo_component(noisy_request(), rpo_truth()).expect("replay succeeds");
    assert_eq!(first.outcome, second.outcome, "replayed outcome");
    assert_bits_eq(first.t_final_s, second.t_final_s, "replayed t_final");
    // K6 removed the authoritative terminal state from the payload; the
    // replay pin moved onto the full derived LVLH + inertial telemetry
    // series (see `assert_derived_telemetry_series_bits`).
    assert_derived_telemetry_series_bits(&first, &second, "replayed");
    for (index, (a, b)) in first
        .telemetry
        .rel_position_lvlh_km
        .iter()
        .zip(&second.telemetry.rel_position_lvlh_km)
        .enumerate()
    {
        for axis in 0..3 {
            assert_bits_eq(
                a[axis],
                b[axis],
                &format!("replayed rel_position[{index}][{axis}]"),
            );
        }
    }
}

// ---------------------------------------------------------------------
// (9) M9 default-compatibility guard: defaulted M10 fields leave every
// new surface empty.
// ---------------------------------------------------------------------

#[test]
fn m9_defaults_leave_every_m10_surface_empty() {
    let response = run_rpo_component(request(vec![approach_phase()], 25), rpo_truth())
        .expect("default run succeeds");
    validate_response(&response);

    assert_eq!(response.outcome, RpoRunOutcome::SpanComplete);
    let telemetry = &response.telemetry;
    assert!(telemetry.port_axial_offset_m.is_empty());
    assert!(telemetry.port_lateral_offset_m.is_empty());
    assert!(telemetry.port_closing_rate_m_s.is_empty());
    assert!(telemetry.port_misalignment_rad.is_empty());
    assert!(telemetry.port_roll_error_rad.is_empty());
    assert!(telemetry.passive_abort_margin.is_empty());
    assert!(telemetry.safety_condition_ids.is_empty());
    assert!(telemetry.safety_margins_flat.is_empty());
    assert!(response.safety_events.is_empty());
    assert!(response.capture.is_none());
}

// ---------------------------------------------------------------------
// (10) M10 request validation gates.
// ---------------------------------------------------------------------

#[test]
fn m10_validation_gates() {
    // Abort-policy safety condition without an abort phase, named by id.
    let mut abort_without_phase = request(vec![approach_phase()], 10);
    abort_without_phase.safety.conditions = vec![koz_sphere(ViolationPolicy::Abort)];
    let Err(error) = abort_without_phase.validate() else {
        panic!("an Abort-policy condition without abort_phase_index must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("koz[0]"),
        "the rejection must name the condition id: {error}",
    );

    // Docking without the target port.
    let mut portless_docking = request(vec![approach_phase()], 10);
    portless_docking.docking = Some(RpoDockingConfig {
        chaser_port: DockingPort::new("chsr-port", [0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
            .expect("chaser port builds"),
        criteria: generous_criteria(),
    });
    let Err(error) = portless_docking.validate() else {
        panic!("docking without target.port must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("target.port"),
        "the rejection must name the missing target port: {error}",
    );

    // RcsFinite without an RCS suite.
    let mut rcs_less = request(vec![approach_phase()], 10);
    rcs_less.burn_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 100,
        direction_tolerance_rad: 0.5,
    };
    let Err(error) = rcs_less.validate() else {
        panic!("RcsFinite without an RCS suite must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().to_lowercase().contains("rcs"),
        "the rejection must name the missing RCS suite: {error}",
    );
}
