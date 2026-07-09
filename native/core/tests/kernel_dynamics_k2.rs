//! K2 gate reproductions: dynamics-only ADCS/RPO physics on the unified
//! kernel.
//!
//! These tests exercise the K2 milestone contract (see
//! `.agents/architecture/kernel-unification.md` and the plan K2 section): a
//! single universal dynamics ("trajectory") component per lane owns truth, the
//! `Integrate` phase is the last executable phase, ADCS/RPO components attached
//! to a dynamics-bearing lane run OBJECT-STATE-DRIVEN (truth from the kernel),
//! the truth magnetic field lives on the lane dynamics spec so magnetorquer
//! torque realization works in the trajectory runtime, and dense trajectory
//! intervals honor the declared sub-cadence grid.
//!
//! Per the FROZEN re-baselining policy, the gate criterion is PHYSICAL
//! correctness, not bit-parity with legacy outputs: assertions compare against
//! analytic/physics references and, where useful, against the classic fallback
//! wiring within documented loose tolerances. Every tolerance below carries a
//! one-line physical justification.
//!
//! This file compiles as its own crate: only `pub` items of native-core are
//! reachable, so `StateKey::object_state()` / `trajectory_interval()`
//! (crate-private) are reached indirectly through the public
//! `record_index()` / `trajectory_intervals()` surfaces.
//!
//! K5 fixture change only: `AdcsSpacecraftConfig`/`RpoSpacecraftConfig` lost
//! their `integrator` field (truth integration is a lane property carried by
//! the run's `PropagationOptions`), so the fixture literals simply dropped
//! it. Every pinned number is byte-for-byte unchanged.

use native_core::{
    adcs::{
        AocsComponentRunResponse, AocsEnvironmentSpec, BdotConfig, ControllerConfig,
        EstimatorConfig, GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains,
        WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ReferenceOrbit, torques::TorqueModelConfig},
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{
            RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig, RpoComponentRunResponse,
            RpoExitRule, RpoPhaseSpec, RpoTargetAttitudeConfig, SafetyConfig, ScriptedAttitudeMode,
            TranslationalGuidanceConfig, glideslope_duration,
        },
    },
    environment::{bodies::BodyRegistry, magnetics::MagneticFieldConfig, spice::SpiceBackend},
    math::numerics::{
        math::{add3, cross3, norm3, normalize3, scale3, transpose_mul_mat3_vec3},
        quaternion::{QUAT_IDENTITY, quat_angle, quat_error, quat_from_axis_angle},
    },
    mission::{
        attitude::{
            AttitudeSubsystem, GyroSpec, MagnetorquerSpec, MassProperties, ReactionWheelSpec,
        },
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        AdcsSpacecraftConfig, LaneDynamicsSpec, RpoSpacecraftConfig, RpoTargetSource,
        SimulatedObjectId, SimulatedSpacecraft, SimulationKernel, SimulationPhase, SimulationRun,
        SimulationSpec, SpacecraftComponentSpec, SpacecraftRun, StateChannel, StateProvenance,
    },
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;

// ---------------------------------------------------------------------------
// Shared infrastructure
// ---------------------------------------------------------------------------

/// No-op SPICE backend: the K2 dynamics run against a two-body Earth scenario
/// and never resolve ephemeris states.
#[derive(Clone, Copy)]
struct NoOpSpice;

impl SpiceBackend for NoOpSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime(
            "NoOpSpice does not provide ephemeris states",
        ))
    }
}

fn earth_two_body_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth").expect("earth id is valid")),
        vec![BodyId::new("earth").expect("earth id is valid")],
        Vec::new(),
    )
    .expect("scenario validates")
}

fn options(t_end_s: f64) -> PropagationOptions {
    PropagationOptions::new(
        vec![0.0, t_end_s],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-9,
            atol: 1.0e-9,
            max_step: 60.0,
            min_step: 1.0e-6,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("options validate")
}

fn run_sim(objects: Vec<SimulatedSpacecraft>, t_end_s: f64) -> LeibnizResult<SimulationRun> {
    run_sim_in(earth_two_body_scenario(), objects, t_end_s)
}

fn run_sim_in(
    scenario: Validated<ScenarioSpec>,
    objects: Vec<SimulatedSpacecraft>,
    t_end_s: f64,
) -> LeibnizResult<SimulationRun> {
    let spec = SimulationSpec::new(scenario, objects, options(t_end_s))?;
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    // Deterministic single-lane scheduler (fixed seeds throughout).
    SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
}

/// Latest (highest-history-index) provenance on the object-state channel,
/// reached through the public metadata index (the `StateKey` constructors are
/// crate-private).
fn latest_object_state_provenance(sat: &SpacecraftRun) -> StateProvenance {
    sat.state_record_index()
        .into_iter()
        .filter(|meta| meta.channel() == StateChannel::ObjectState)
        .max_by_key(|meta| meta.history_index())
        .map(|meta| meta.provenance().clone())
        .expect("a dynamics-bearing lane must publish object-state records")
}

// ---------------------------------------------------------------------------
// ADCS fixtures (shared by tests 1, 3, 5)
// ---------------------------------------------------------------------------

fn adcs_mass_properties() -> MassProperties {
    MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

/// Three orthogonal body-axis wheels: 0.2 N*m, 50 N*m*s, 0.05 kg*m^2 (the M5
/// wheel suite).
fn adcs_wheels() -> Vec<ReactionWheelSpec> {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .iter()
        .enumerate()
        .map(|(index, &axis)| {
            ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                .expect("wheel spec builds")
        })
        .collect()
}

/// M5 quaternion-feedback PD gains (omega_n ~ 0.1 rad/s, zeta ~ 1).
fn pd_gains() -> PdGains {
    PdGains {
        kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
        kd_nms_per_rad: [1.99, 1.99, 1.59],
    }
}

fn inertial_hold_identity() -> ModeTimeline {
    ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::InertialHold {
            q_ri: QUAT_IDENTITY,
        },
    }])
    .expect("timeline builds")
}

/// Circular-orbit inertial velocity for the shared 7000 km reference radius.
fn circular_v0() -> [f64; 3] {
    [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0]
}

fn circular_kepler() -> ReferenceOrbit {
    ReferenceOrbit::Kepler {
        mu_km3_s2: MU_EARTH_KM3_S2,
        r0_km: [ORBIT_RADIUS_KM, 0.0, 0.0],
        v0_km_s: circular_v0(),
    }
}

/// Build one closed-loop ADCS component config (PerfectNav, PD, inertial hold).
///
/// K3: truth (coupled/attitude-only), truth torques, and the truth magnetic
/// field moved off the ADCS component config onto the lane dynamics spec, so
/// this now carries FSW only. Each caller attaches the matching
/// [`LaneDynamicsSpec`] to the lane.
fn adcs_config(
    control_dt_s: f64,
    tick_count: usize,
    guidance: ModeTimeline,
    controller: ControllerConfig,
    environment: AocsEnvironmentSpec,
) -> AdcsSpacecraftConfig {
    AdcsSpacecraftConfig {
        control_dt_s,
        tick_count,
        estimator: EstimatorConfig::PerfectNav,
        environment,
        guidance,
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

// ===========================================================================
// TEST 1: closed-loop coupled ADCS on lane dynamics (two-body + GG torque)
// ===========================================================================

#[test]
fn m5_closed_loop_adcs_on_lane_dynamics() {
    let control_dt_s = 1.0;
    let tick_count = 200; // ~5 settling times (tau ~ 40 s) for the M5 PD loop.
    let t_end_s = tick_count as f64 * control_dt_s;

    // Coupled rigid body: attitude stack + 3 wheels, on a 7000 km circular
    // orbit; initial 0.05 rad pointing offset about +z to be driven out.
    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds");
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build"),
    )
    .expect("spacecraft builds")
    .with_attitude(attitude)
    .expect("attitude attaches");

    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).expect("q0 builds");
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some(([ORBIT_RADIUS_KM, 0.0, 0.0], circular_v0())),
        None,
        q0,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("coupled rigid-body state builds");

    // Lane dynamics owns truth: two-body base + gravity-gradient torque on the
    // rigid-body decorator. The ADCS component runs object-state-driven.
    let config = adcs_config(
        control_dt_s,
        tick_count,
        inertial_hold_identity(),
        ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        AocsEnvironmentSpec::default(),
    );
    let object = SimulatedSpacecraft::new(
        SimulatedObjectId::new("adcs").expect("id valid"),
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
    )
    .expect("base spacecraft validates")
    .with_dynamics(
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2).with_torques(vec![
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            },
        ]),
    )
    .expect("two-body + GG lane dynamics attaches");

    let run = run_sim(vec![object], t_end_s).expect("closed-loop ADCS on lane dynamics runs");
    let sat = run.spacecraft_by_id("adcs").expect("adcs result present");

    // Truth now steps through the propagation runtime; the ADCS payload is
    // still emitted with object-state-driven truth reflected in its telemetry.
    let response = sat
        .component_payload::<AocsComponentRunResponse>("adcs")
        .expect("adcs telemetry payload present");
    let view = &response.telemetry;
    let last = view.len() - 1;

    // (a) Pointing error converges. Threshold 1e-3 rad: the M5 PD loop drives a
    // 0.05 rad offset to a steady state set by the GG disturbance floor
    // (~3 n^2 dI / kp ~ 7e-5 rad at this orbit/inertia), an order of magnitude
    // under 1e-3 rad.
    let pointing_err_rad = quat_angle(quat_error(view.q_ref_bi[last], view.q_true_bi[last]));
    assert!(
        pointing_err_rad < 1.0e-3,
        "final pointing error {pointing_err_rad} rad must converge below 1e-3 rad",
    );

    // (b) Wheel momenta stay finite and well inside the 50 N*m*s wheel capacity
    // (a 0.05 rad reorientation of a ~10 kg*m^2 body needs << 1 N*m*s).
    for wheel in 0..view.wheel_count {
        let h = view.wheel_momentum_at(last, wheel);
        assert!(
            h.is_finite() && h.abs() < 50.0,
            "wheel {wheel} momentum {h} N*m*s must be finite and below capacity",
        );
    }

    // (c) Orbit radius is a two-body invariant on an exactly-circular orbit;
    // conserved to 1e-5 relative (Dop853 rtol/atol 1e-9, dense-output sampling)
    // across the run.
    let samples = sat.object_state_samples();
    assert!(
        !samples.is_empty(),
        "object-state history must be populated"
    );
    for sample in &samples {
        let (r, _v) = sample
            .state
            .translational_components()
            .expect("coupled state exposes translational components");
        let radius = norm3(r);
        let rel = (radius - ORBIT_RADIUS_KM).abs() / ORBIT_RADIUS_KM;
        assert!(
            rel < 1.0e-5,
            "orbit radius {radius} km drifted {rel} (rel) from {ORBIT_RADIUS_KM} km",
        );
    }

    // (d) The latest object-state write is provenanced to the synthesized
    // dynamics component "trajectory" in the Integrate phase (NOT "adcs").
    let provenance = latest_object_state_provenance(sat);
    assert_eq!(
        provenance.component_id, "trajectory",
        "object-state truth must come from the synthesized dynamics component",
    );
    assert_eq!(
        provenance.phase,
        SimulationPhase::Integrate,
        "object-state truth must be published in the Integrate phase",
    );

    // (e) The dynamics lane published a trajectory.
    assert!(
        sat.trajectory().is_some(),
        "dynamics lane must publish a trajectory"
    );
}

// ===========================================================================
// TEST 2: closed-loop RPO on lane dynamics vs classic fallback delta-v parity
// ===========================================================================

const RPO_MU: f64 = MU_EARTH_KM3_S2;
const RPO_R_TARGET_KM: f64 = 7000.0;
const RPO_CONTROL_DT_S: f64 = 2.0;
const RPO_SEED: u64 = 7;
const RPO_START_LVLH_KM: [f64; 3] = [0.0, -2.0, 0.0];
const RPO_HOLD_POINT_LVLH_KM: [f64; 3] = [0.0, -0.25, 0.0];
const RPO_RHO_DOT_0_KM_S: f64 = -2.0e-3;
const RPO_RHO_DOT_T_KM_S: f64 = -1.0e-4;
const RPO_HOLD_HALF_EXTENTS_KM: [f64; 3] = [0.03, 0.03, 0.03];

fn rpo_target_v0() -> [f64; 3] {
    [0.0, (RPO_MU / RPO_R_TARGET_KM).sqrt(), 0.0]
}

/// RSW (LVLH) basis columns [r_hat, s_hat, w_hat] from the target r/v.
fn rsw_basis(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let r_hat = normalize3(r).expect("target position is non-zero");
    let w_hat = normalize3(cross3(r, v)).expect("r and v are not parallel");
    let s_hat = cross3(w_hat, r_hat);
    [r_hat, s_hat, w_hat]
}

/// Chaser inertial r/v from a target-relative LVLH offset (mirrors the harness
/// geometry so the classic fallback and the lane-dynamics run start identically).
fn chaser_inertial_state(
    target_r: [f64; 3],
    target_v: [f64; 3],
    r_lvlh: [f64; 3],
    v_lvlh: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let c_li = rsw_basis(target_r, target_v);
    let dr_i = transpose_mul_mat3_vec3(&c_li, r_lvlh);
    let radius = norm3(target_r);
    let omega_i = scale3(cross3(target_r, target_v), 1.0 / (radius * radius));
    let dv_i = add3(
        transpose_mul_mat3_vec3(&c_li, v_lvlh),
        cross3(omega_i, dr_i),
    );
    (add3(target_r, dr_i), add3(target_v, dv_i))
}

fn rpo_approach_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "approach".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: RPO_HOLD_POINT_LVLH_KM,
            rho_dot_0_km_s: RPO_RHO_DOT_0_KM_S,
            rho_dot_t_km_s: RPO_RHO_DOT_T_KM_S,
            impulse_count: 8,
        },
        attitude: GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        },
        exit: vec![RpoExitRule::RangeBelow { range_km: 0.3 }],
        max_duration_s: None,
    }
}

fn rpo_hold_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "hold".to_string(),
        translational: TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: RPO_HOLD_POINT_LVLH_KM,
            correction_period_s: 400.0,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        // No exit rule: the terminal phase station-keeps at the hold point for
        // the full span (SpanComplete). This keeps the RPO emitting a fresh
        // translational command every tick, so the always-running lane dynamics
        // never reads a stale command — the object-state-driven analogue of the
        // fallback path stopping itself at sequence completion.
        exit: Vec::new(),
        max_duration_s: None,
    }
}

fn rpo_ticks(margin_s: f64) -> usize {
    let rho0 = norm3([
        RPO_START_LVLH_KM[0] - RPO_HOLD_POINT_LVLH_KM[0],
        RPO_START_LVLH_KM[1] - RPO_HOLD_POINT_LVLH_KM[1],
        RPO_START_LVLH_KM[2] - RPO_HOLD_POINT_LVLH_KM[2],
    ]);
    let duration_s = glideslope_duration(rho0, RPO_RHO_DOT_0_KM_S, RPO_RHO_DOT_T_KM_S)
        .expect("glideslope duration is well-defined");
    ((duration_s + margin_s) / RPO_CONTROL_DT_S).ceil() as usize
}

fn rpo_chaser_spacecraft() -> Spacecraft {
    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds");
    Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical props build"))
        .expect("spacecraft builds")
        .with_attitude(attitude)
        .expect("attitude attaches")
}

fn rpo_chaser_config(tick_count: usize) -> RpoSpacecraftConfig {
    // K4: chaser truth torques and the truth magnetic field moved off the RPO
    // component config onto the chaser's lane dynamics spec (see
    // `rpo_objects`); the config carries FSW, guidance, and safety only.
    RpoSpacecraftConfig {
        target: RpoTargetSource::Object {
            object_id: SimulatedObjectId::new("rpo-target").expect("id valid"),
            mu_km3_s2: RPO_MU,
            attitude: Some(RpoTargetAttitudeConfig::Scripted(
                ScriptedAttitudeMode::LvlhHold,
            )),
            docking_port_name: None,
        },
        phases: vec![rpo_approach_phase(), rpo_hold_phase()],
        abort: RpoAbortPolicy::default(),
        navigation: RelativeNavConfig::Truth,
        safety: SafetyConfig::default(),
        docking: None,
        burn_model: RpoBurnModelConfig::Impulsive,
        control_dt_s: RPO_CONTROL_DT_S,
        tick_count,
        estimator: EstimatorConfig::PerfectNav,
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
        seed: RPO_SEED,
    }
}

fn rpo_chaser_state() -> SpacecraftState {
    let (r, v) = chaser_inertial_state(
        [RPO_R_TARGET_KM, 0.0, 0.0],
        rpo_target_v0(),
        RPO_START_LVLH_KM,
        [0.0; 3],
    );
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some((r, v)),
        None,
        QUAT_IDENTITY,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("chaser coupled state builds")
}

fn rpo_target_state() -> SpacecraftState {
    SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [RPO_R_TARGET_KM, 0.0, 0.0],
        rpo_target_v0(),
    )
    .expect("target translational state builds")
}

/// Build the two RPO lanes on the K2 lane-dynamics wiring: target + chaser
/// both carry `two_body` dynamics; the chaser dynamics also owns the
/// gravity-gradient truth torque that used to live on the RPO component
/// config (K4 — the classic fallback arm, where the chaser owned truth
/// internally, no longer exists).
fn rpo_objects(tick_count: usize) -> Vec<SimulatedSpacecraft> {
    let target_spacecraft =
        Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0).expect("props build"))
            .expect("target spacecraft builds");
    let target = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("rpo-target").expect("id valid"),
        target_spacecraft,
        rpo_target_state(),
        LaneDynamicsSpec::two_body(RPO_MU),
    )
    .expect("target dynamics lane validates");

    let chaser = SimulatedSpacecraft::new(
        SimulatedObjectId::new("rpo-chaser").expect("id valid"),
        rpo_chaser_spacecraft(),
        rpo_chaser_state(),
        vec![
            SpacecraftComponentSpec::rpo("rpo", rpo_chaser_config(tick_count).into())
                .expect("rpo component builds"),
        ],
    )
    .expect("chaser base lane validates")
    .with_dynamics(LaneDynamicsSpec::two_body(RPO_MU).with_torques(vec![
        TorqueModelConfig::GravityGradient { mu_km3_s2: RPO_MU },
    ]))
    .expect("chaser two-body + GG dynamics attaches");

    vec![target, chaser]
}

#[test]
fn m9_rpo_on_lane_dynamics() {
    let tick_count = rpo_ticks(300.0);
    let t_end_s = tick_count as f64 * RPO_CONTROL_DT_S;

    // Lane-dynamics wiring only (K4: the classic fallback arm, previously the
    // in-file delta-v reference, is deleted — an RPO chaser without lane
    // dynamics or a trajectory component is now a compile error, covered by
    // unified_engine_refactor). Delta-v is therefore checked against the
    // physical M9 budget band instead of a fallback run.
    let lane = run_sim(rpo_objects(tick_count), t_end_s).expect("lane-dynamics RPO runs");
    let sat = lane.spacecraft_by_id("rpo-chaser").expect("chaser present");
    let response = sat
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("lane-dynamics RPO payload present");

    // (a) Terminal LVLH separation reaches the hold point. The v-bar approach
    // arrives inside the M9 hold box; allow 2x the 0.03 km half-extent
    // (0.06 km) to absorb integrator-stepping differences in the propagation
    // runtime (frozen re-baselining).
    let last = response.telemetry.len() - 1;
    let terminal = response.telemetry.rel_position_lvlh_km[last];
    for axis in 0..3 {
        let offset = (terminal[axis] - RPO_HOLD_POINT_LVLH_KM[axis]).abs();
        assert!(
            offset <= 2.0 * RPO_HOLD_HALF_EXTENTS_KM[axis],
            "axis {axis} terminal LVLH offset {offset} km exceeds the loosened \
             hold tolerance (position {terminal:?})",
        );
    }

    // (b) Total executed delta-v sits in the physical M9 band: positive (the
    // glideslope must burn) and below 0.01 km/s — the M9 budget ceiling for
    // the 2 km v-bar approach plus station-keeping corrections (the departure
    // impulse alone is ~2e-3 km/s; 0.01 km/s is ~3x the full nominal profile).
    assert!(
        response.total_dv_km_s.is_finite() && response.total_dv_km_s > 0.0,
        "lane-dynamics total delta-v must be positive finite, got {}",
        response.total_dv_km_s,
    );
    assert!(
        response.total_dv_km_s < 0.01,
        "lane-dynamics total delta-v {} km/s must stay below the 0.01 km/s M9 \
         budget band",
        response.total_dv_km_s,
    );

    // (c) Chaser truth is provenanced to the synthesized dynamics component.
    let provenance = latest_object_state_provenance(sat);
    assert_eq!(
        provenance.component_id, "trajectory",
        "chaser object-state truth must come from the dynamics component",
    );
    assert_eq!(provenance.phase, SimulationPhase::Integrate);
}

// ===========================================================================
// TEST 3: attitude-only reference-orbit inertial-hold convergence
// ===========================================================================

/// Build one attitude-only ADCS lane whose truth is the analytic reference
/// orbit on the lane dynamics spec (K3: the ADCS lane always owns its truth
/// through lane dynamics; the fallback ADCS-owns-truth arm no longer exists).
fn attitude_only_object(control_dt_s: f64, tick_count: usize) -> SimulatedSpacecraft {
    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds");
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical props build"),
    )
    .expect("spacecraft builds")
    .with_attitude(attitude)
    .expect("attitude attaches");

    // Attitude-only rigid body, 0.03 rad initial offset about +z to be driven
    // out by the inertial-hold PD loop.
    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.03).expect("q0 builds");
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(false, false, 3, 0).expect("attitude-only layout builds"),
        None,
        None,
        q0,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("attitude-only state builds");

    let config = adcs_config(
        control_dt_s,
        tick_count,
        inertial_hold_identity(),
        ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        AocsEnvironmentSpec::default(),
    );
    SimulatedSpacecraft::new(
        SimulatedObjectId::new("adcs").expect("id valid"),
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
    )
    .expect("attitude-only base lane validates")
    .with_dynamics(LaneDynamicsSpec::reference_orbit(circular_kepler()))
    .expect("reference-orbit lane dynamics attaches")
}

fn attitude_only_response() -> AocsComponentRunResponse {
    let control_dt_s = 1.0;
    let tick_count = 120; // > 2 min, several settling times for the M5 PD loop.
    let run = run_sim(
        vec![attitude_only_object(control_dt_s, tick_count)],
        tick_count as f64 * control_dt_s,
    )
    .expect("attitude-only ADCS run succeeds");
    run.spacecraft_by_id("adcs")
        .and_then(|sat| sat.component_payload::<AocsComponentRunResponse>("adcs"))
        .cloned()
        .expect("attitude-only ADCS payload present")
}

#[test]
fn attitude_only_reference_orbit_converges_to_inertial_hold() {
    // Lane-dynamics-only (the fallback ADCS-owns-truth arm is gone in K3): the
    // physics reference is the analytic inertial-hold target, not a prior run.
    let response = attitude_only_response();
    let last = response.telemetry.len() - 1;

    // (a) Guidance drives to the inertial-hold identity reference (analytic
    // target; 1e-9 rad = numerical identity).
    let ref_err = quat_angle(quat_error(response.telemetry.q_ref_bi[last], QUAT_IDENTITY));
    assert!(
        ref_err < 1.0e-9,
        "guidance reference must be the inertial-hold identity, off by {ref_err} rad",
    );

    // (b) Pointing error converges. The M5 PD loop (tau ~ 10 s) runs for 120 s
    // (~12 settling times); a torque-free attitude-only hold has no disturbance
    // floor, so the 0.03 rad initial offset decays far below 1e-3 rad.
    let pointing_err = quat_angle(quat_error(
        response.telemetry.q_ref_bi[last],
        response.telemetry.q_true_bi[last],
    ));
    assert!(
        pointing_err < 1.0e-3,
        "final pointing error {pointing_err} rad must converge below 1e-3 rad",
    );

    // (c) Wheel momenta stay finite and within the 50 N*m*s wheel capacity: a
    // 0.03 rad reorientation of a ~10 kg*m^2 body needs << 1 N*m*s, and the
    // torque-free steady state relaxes back toward zero stored momentum.
    for wheel in 0..response.telemetry.wheel_count {
        let h = response.telemetry.wheel_momentum_at(last, wheel);
        assert!(
            h.is_finite() && h.abs() < 50.0,
            "wheel {wheel} momentum {h} N*m*s must be finite and below capacity",
        );
    }
}

// ===========================================================================
// TEST 4: magnetorquer detumble with truth field in the trajectory runtime
// ===========================================================================

fn dipole_field() -> MagneticFieldConfig {
    MagneticFieldConfig::Dipole {
        epoch_decimal_year: 2025.0,
        gmst0_rad: 0.0,
    }
}

/// Three orthogonal magnetorquers (30 A*m^2) added to the wheel suite.
fn detumble_attitude() -> AttitudeSubsystem {
    AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds")
        .with_magnetorquers(
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
                .iter()
                .enumerate()
                .map(|(index, &axis)| {
                    MagnetorquerSpec::new(format!("mtq-{index}"), axis, 30.0)
                        .expect("mtq spec builds")
                })
                .collect(),
        )
        .expect("magnetorquer suite builds")
}

/// Build the detumble lane. `truth_field` selects whether the lane dynamics
/// carries a truth magnetic field (the K2 requirement for MTQ torque
/// realization in the trajectory runtime).
fn detumble_object(truth_field: bool, control_dt_s: f64, tick_count: usize) -> SimulatedSpacecraft {
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical props build"),
    )
    .expect("spacecraft builds")
    .with_attitude(detumble_attitude())
    .expect("attitude attaches");

    // Coupled rigid body tumbling at 5 deg/s about unit([1,1,1]) on a 55 deg
    // inclined circular orbit (the m6 detumble geometry: an inclined orbit
    // rotates the dipole field enough for B-dot to bite).
    let omega0 = 0.087266 / 3.0_f64.sqrt();
    let v = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt();
    let (sin_i, cos_i) = 55.0_f64.to_radians().sin_cos();
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some(([ORBIT_RADIUS_KM, 0.0, 0.0], [0.0, v * cos_i, v * sin_i])),
        None,
        QUAT_IDENTITY,
        [omega0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("tumbling coupled state builds");

    // FSW senses the field through its environment model; B-dot detumble
    // controller commands dipoles.
    let config = adcs_config(
        control_dt_s,
        tick_count,
        ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::Detumble,
        }])
        .expect("detumble timeline builds"),
        ControllerConfig::Bdot {
            config: BdotConfig {
                gain_a_m2_s_per_t: 8.0e6,
                filter_time_constant_s: 20.0,
            },
        },
        // FSW senses the field through its environment model; the truth field
        // for MTQ torque realization lives on the lane dynamics spec below.
        AocsEnvironmentSpec {
            magnetic_field: Some(dipole_field()),
            ..AocsEnvironmentSpec::default()
        },
    );

    let base = SimulatedSpacecraft::new(
        SimulatedObjectId::new("mtq").expect("id valid"),
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
    )
    .expect("detumble base lane validates");

    let dynamics = LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2);
    let dynamics = if truth_field {
        dynamics.with_truth_magnetic_field(dipole_field())
    } else {
        dynamics
    };
    base.with_dynamics(dynamics)
        .expect("two-body lane dynamics attaches")
}

#[test]
fn mtq_truth_field_in_trajectory_runtime() {
    let control_dt_s = 5.0; // m6-validated B-dot control cadence.
    let tick_count = 2000; // 10000 s: enough for a clear detumble.
    let t_end_s = tick_count as f64 * control_dt_s;

    // Positive: with a truth magnetic field on the lane, compilation and run
    // SUCCEED (this configuration hard-errored before K2), and the commanded
    // dipoles remove body-rate energy — the initial tumble decays.
    let run = run_sim(
        vec![detumble_object(true, control_dt_s, tick_count)],
        t_end_s,
    )
    .expect("magnetorquer detumble with a truth field runs");
    let sat = run.spacecraft_by_id("mtq").expect("mtq result present");
    let response = sat
        .component_payload::<AocsComponentRunResponse>("adcs")
        .expect("detumble telemetry present");
    let omega = &response.telemetry.omega_true_b_rad_s;
    let initial = norm3(omega[0]);
    let last = omega.len() - 1;
    let terminal = norm3(omega[last]);
    // B-dot dissipates rotational energy: the terminal rate must drop to at
    // most half the initial 5 deg/s tumble. (The asymptote is the ~2n
    // field-following floor, far below this bound.)
    assert!(
        terminal < 0.5 * initial,
        "B-dot detumble must reduce the body rate: initial {initial} rad/s, \
         terminal {terminal} rad/s",
    );
    assert!(
        sat.trajectory().is_some(),
        "magnetorquer lane must publish a trajectory"
    );

    // Negative: the SAME lane WITHOUT a truth magnetic field fails validation
    // with a message naming the magnetic field (the pre-K2 engine.rs:453 hard
    // error, now surfaced through the trajectory runtime).
    let err = run_sim(
        vec![detumble_object(false, control_dt_s, 10)],
        10.0 * control_dt_s,
    )
    .expect_err("magnetorquers without a truth field must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("magnetic"),
        "rejection must name the missing magnetic field: {msg}",
    );
}

// ===========================================================================
// TEST 5: sub-cadence interior interval grid
// ===========================================================================

#[test]
fn sub_cadence_interior_interval_grid() {
    let control_dt_s = 1.0;
    let tick_count = 30;
    let multiplicity = 4_usize; // gyro at 4 Hz on a 1 Hz control grid => m = 4.

    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds")
        .with_gyros(vec![
            GyroSpec::new(
                "gyro",
                multiplicity as f64 / control_dt_s,
                0.0,
                0.0,
                0.0,
                None,
            )
            .expect("gyro spec builds"),
        ])
        .expect("gyro suite builds");
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical props build"),
    )
    .expect("spacecraft builds")
    .with_attitude(attitude)
    .expect("attitude attaches");

    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some(([ORBIT_RADIUS_KM, 0.0, 0.0], circular_v0())),
        None,
        QUAT_IDENTITY,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("coupled state builds");

    let config = adcs_config(
        control_dt_s,
        tick_count,
        inertial_hold_identity(),
        ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        AocsEnvironmentSpec::default(),
    );
    let object = SimulatedSpacecraft::new(
        SimulatedObjectId::new("gyro").expect("id valid"),
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
    )
    .expect("base lane validates")
    .with_dynamics(LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2))
    .expect("two-body dynamics attaches");

    let run =
        run_sim(vec![object], tick_count as f64 * control_dt_s).expect("sub-cadence lane runs");
    let sat = run.spacecraft_by_id("gyro").expect("gyro result present");
    let intervals = sat.state().trajectory_intervals();
    assert!(
        !intervals.is_empty(),
        "lane must publish trajectory intervals"
    );

    // Every [t_k, t_k+dt] interval must contain the interior sub-cadence times
    // t_k + j*dt/m (j = 1..m-1) as exact sample points, within the ClockPlan
    // endpoint tolerance (1e-9 s).
    const CLOCK_TOL_S: f64 = 1.0e-9;
    for interval in &intervals {
        let dt = interval.end_time_s - interval.start_time_s;
        let times = interval.trajectory.times();
        for j in 1..multiplicity {
            let target = interval.start_time_s + j as f64 * dt / multiplicity as f64;
            assert!(
                times.iter().any(|&t| (t - target).abs() <= CLOCK_TOL_S),
                "interval [{}, {}] times {times:?} must contain interior grid point {target}",
                interval.start_time_s,
                interval.end_time_s,
            );
        }
    }
}

// ===========================================================================
// TEST 6: Integrate is the last executable phase and old phases are gone
// ===========================================================================

#[test]
fn integrate_phase_is_last_and_old_phases_gone() {
    // Phase ordering (derived Ord = scheduler order): Integrate runs after the
    // comms-terminal phase and strictly before the trace capture phase.
    assert!(
        SimulationPhase::Integrate > SimulationPhase::CommsTerminal,
        "Integrate must be ordered after CommsTerminal",
    );
    assert!(
        SimulationPhase::Integrate < SimulationPhase::Trace,
        "Integrate must be ordered before Trace",
    );

    // A small two-lane dynamics-only run.
    let lane = |id: &str, radius_km: f64| {
        let spacecraft =
            Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0).expect("props build"))
                .expect("spacecraft builds");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [radius_km, 0.0, 0.0],
            [0.0, (MU_EARTH_KM3_S2 / radius_km).sqrt(), 0.0],
        )
        .expect("translational state builds");
        SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new(id).expect("id valid"),
            spacecraft,
            state,
            LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
        )
        .expect("dynamics lane validates")
    };

    let run =
        run_sim(vec![lane("a", 7000.0), lane("b", 7200.0)], 120.0).expect("two-lane run succeeds");

    // Every truth-channel record (ObjectState + Trajectory) is provenanced to
    // the Integrate phase, or to the Environment kernel seed written at compile.
    for id in ["a", "b"] {
        let sat = run.spacecraft_by_id(id).expect("lane result present");
        let mut saw_integrate = false;
        for meta in sat.state_record_index() {
            if matches!(
                meta.channel(),
                StateChannel::ObjectState | StateChannel::Trajectory
            ) {
                let phase = meta.provenance().phase;
                assert!(
                    matches!(
                        phase,
                        SimulationPhase::Integrate | SimulationPhase::Environment
                    ),
                    "lane {id}: truth-channel record in phase {phase:?} (only Integrate or the \
                     Environment seed are allowed)",
                );
                if phase == SimulationPhase::Integrate {
                    saw_integrate = true;
                }
            }
        }
        assert!(
            saw_integrate,
            "lane {id}: at least one truth-channel record must be written in the Integrate phase",
        );
    }
}

// ===========================================================================
// TEST 7: two-body lane dynamics is a PURE base — scenario perturbations are
// NOT layered on the two-body override (review Finding 1 regression)
// ===========================================================================

/// An Earth two-body scenario that additionally declares a J2 zonal-gravity
/// perturbation on Earth. A `LaneDynamicsModel::Scenario` lane MUST apply this
/// J2; a `LaneDynamicsModel::TwoBody` lane MUST NOT — the two-body override is a
/// pure two-body base, matching the coupled ADCS/RPO fallback truth it replaces
/// (built with `environment = None`, so no orbital perturbations reach the base).
fn earth_j2_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth").expect("earth id is valid")),
        vec![BodyId::new("earth").expect("earth id is valid")],
        vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: BodyId::new("earth").expect("earth id is valid"),
            degree: 2,
        })],
    )
    .expect("J2 scenario validates")
}

/// A single translational lane on an inclined circular orbit (55 deg, so J2 has
/// a clear out-of-plane / precession signature), driven by the given lane
/// dynamics. Returns the terminal inertial position.
fn perturbation_probe_terminal_r(
    scenario: Validated<ScenarioSpec>,
    dynamics: LaneDynamicsSpec,
    t_end_s: f64,
) -> [f64; 3] {
    let spacecraft =
        Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("props build"))
            .expect("spacecraft builds");
    let v = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt();
    let (sin_i, cos_i) = 55.0_f64.to_radians().sin_cos();
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [ORBIT_RADIUS_KM, 0.0, 0.0],
        [0.0, v * cos_i, v * sin_i],
    )
    .expect("translational state builds");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("probe").expect("id valid"),
        spacecraft,
        state,
        dynamics,
    )
    .expect("probe dynamics lane validates");

    let run = run_sim_in(scenario, vec![object], t_end_s).expect("perturbation probe runs");
    let sat = run.spacecraft_by_id("probe").expect("probe result present");
    let samples = sat.object_state_samples();
    let terminal = samples.last().expect("object-state history is populated");
    let (r, _v) = terminal
        .state
        .translational_components()
        .expect("translational state exposes components");
    r
}

// ===========================================================================
// TEST: inexact control dt (0.1 s) at a large absolute-time anchor
// ===========================================================================

/// Propagation options over an arbitrary [t_start, t_end] span.
fn options_spanning(t_start_s: f64, t_end_s: f64) -> PropagationOptions {
    PropagationOptions::new(
        vec![t_start_s, t_end_s],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-9,
            atol: 1.0e-9,
            max_step: 60.0,
            min_step: 1.0e-6,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("options validate")
}

/// dt = 0.1 s is inexact in binary: the accumulated expression
/// `fl(fl(t_start + k*dt) + dt)` drifts 1-2 ULP from the anchored grid
/// `fl(t_start + (k+1)*dt)` — ~1.5e-11 s at t = 1e5 s, far beyond an absolute
/// 1e-12 match. A 10 Hz lane therefore died mid-run once absolute time grew
/// past ~1.5 h (the command-free pending-sample handshake and the live-input
/// tick handoff both hard-errored). The 1e5 s anchor reproduces that input
/// form cheaply: pre-fix this run fails on the FIRST pending emission.
///
/// FROZEN time-axis note (`dynamics/propagation/time_axis.rs`): the kernel
/// clock is epoch-RELATIVE, and an absolute span starting at a non-zero
/// epoch is rebased to `[0, span]` at the input boundary. The rebase is now
/// the primary defense against the ULP drift (anchored runs never
/// accumulate `dt` at large clock magnitudes); this test guards the
/// boundary behavior — the run must survive and land exactly on the rebased
/// grid, with absolute et recovered as `epoch + time`.
#[test]
fn dt_0_1_lanes_survive_large_absolute_time_anchor() {
    let t_start_s = 100_000.0;
    let control_dt_s = 0.1;
    let tick_count = 120_usize;
    let t_end_s = 100_012.0; // t_start + 120 * 0.1, exactly representable
    // Epoch-relative clock span after the input-boundary rebase.
    let rebased_t_end_s = t_end_s - t_start_s;

    // Live-input lane: closed-loop ADCS at 10 Hz.
    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds");
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build"),
    )
    .expect("spacecraft builds")
    .with_attitude(attitude)
    .expect("attitude attaches");
    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).expect("q0 builds");
    let adcs_state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(t_start_s),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some(([ORBIT_RADIUS_KM, 0.0, 0.0], circular_v0())),
        None,
        q0,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("coupled rigid-body state builds");
    let config = adcs_config(
        control_dt_s,
        tick_count,
        inertial_hold_identity(),
        ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        AocsEnvironmentSpec::default(),
    );
    let adcs_lane = SimulatedSpacecraft::new(
        SimulatedObjectId::new("adcs").expect("id valid"),
        spacecraft,
        adcs_state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
    )
    .expect("base spacecraft validates")
    .with_dynamics(LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2))
    .expect("two-body lane dynamics attaches");

    // Command-free lane: dynamics only, driven on the same 10 Hz control grid
    // (one-interval lookahead + buffered pending sample per tick).
    let free_flyer = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("free").expect("id valid"),
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build"),
        )
        .expect("spacecraft builds"),
        SpacecraftState::translational(
            TimeTag::EphemerisTime(t_start_s),
            FrameSpec::physical("J2000"),
            [ORBIT_RADIUS_KM, 0.0, 0.0],
            circular_v0(),
        )
        .expect("translational state builds"),
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
    )
    .expect("free-flyer dynamics lane validates");

    let anchored_scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(t_start_s),
        Some(BodyId::new("earth").expect("earth id is valid")),
        vec![BodyId::new("earth").expect("earth id is valid")],
        Vec::new(),
    )
    .expect("anchored scenario validates");
    let spec = SimulationSpec::new(
        anchored_scenario,
        vec![adcs_lane, free_flyer],
        options_spanning(t_start_s, t_end_s),
    )
    .expect("simulation spec validates");
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
        .expect("10 Hz lanes at a large time anchor must run to completion");

    for lane_id in ["adcs", "free"] {
        let sat = run.spacecraft_by_id(lane_id).expect("lane result present");
        let samples = sat.object_state_samples();
        assert!(
            samples.len() >= tick_count,
            "{lane_id}: expected at least {tick_count} object-state samples, got {}",
            samples.len()
        );
        for window in samples.windows(2) {
            assert!(
                window[1].time_s > window[0].time_s + 0.5 * control_dt_s,
                "{lane_id}: object-state times must advance by ~dt per tick (no ULP \
                 duplicates): {} s then {} s",
                window[0].time_s,
                window[1].time_s
            );
        }
        let terminal = samples.last().expect("samples non-empty");
        // FROZEN convention: object-state times ride the epoch-relative
        // clock; absolute et is `epoch + time` (here 1e5 + 12 = 100012 s).
        assert!(
            (terminal.time_s - rebased_t_end_s).abs() <= 1.0e-6,
            "{lane_id}: terminal object-state time {} s must land on the rebased t_end \
             {rebased_t_end_s} s (absolute et {t_end_s} s)",
            terminal.time_s
        );
    }
}

#[test]
fn two_body_lane_ignores_scenario_perturbations() {
    // Roughly half an orbit (period ~5800 s): long enough that a live J2 term
    // (~1e-5 km/s^2 at 7000 km) displaces the trajectory by tens of km.
    let t_end_s = 3000.0;

    // (a) The two-body lane MUST integrate the SAME pure two-body base whether or
    // not the scenario declares J2: the override replaces the force model
    // wholesale and suppresses scenario-derived perturbations. Both runs use the
    // identical override mu, so the terminals must agree to integrator noise.
    let two_body_plain = perturbation_probe_terminal_r(
        earth_two_body_scenario(),
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
        t_end_s,
    );
    let two_body_j2 = perturbation_probe_terminal_r(
        earth_j2_scenario(),
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
        t_end_s,
    );
    let two_body_drift = norm3([
        two_body_j2[0] - two_body_plain[0],
        two_body_j2[1] - two_body_plain[1],
        two_body_j2[2] - two_body_plain[2],
    ]);
    assert!(
        two_body_drift < 1.0e-6,
        "two-body lane must ignore the scenario J2 perturbation: terminal positions \
         differ by {two_body_drift} km (pure two-body base, expected < 1e-6 km)",
    );

    // (b) Teeth: a SCENARIO lane in the same J2 scenario DOES apply J2, so its
    // terminal differs from the perturbation-free scenario run by a physically
    // large margin. This proves J2 actually resolves and integrates in this test
    // harness — without it, assertion (a) would be vacuous.
    let scenario_plain = perturbation_probe_terminal_r(
        earth_two_body_scenario(),
        LaneDynamicsSpec::scenario(),
        t_end_s,
    );
    let scenario_j2 =
        perturbation_probe_terminal_r(earth_j2_scenario(), LaneDynamicsSpec::scenario(), t_end_s);
    let scenario_drift = norm3([
        scenario_j2[0] - scenario_plain[0],
        scenario_j2[1] - scenario_plain[1],
        scenario_j2[2] - scenario_plain[2],
    ]);
    assert!(
        scenario_drift > 1.0,
        "scenario lane must apply the J2 perturbation: terminal positions differ by \
         only {scenario_drift} km (expected > 1 km, proving J2 resolves)",
    );
}

// ===========================================================================
// TEST: surface trajectories keep derivative columns through the kernel
// ===========================================================================

/// K8 regression (comms-golden root cause): the run-surface `Trajectory`
/// published on a translational lane MUST carry derivative columns, so
/// downstream consumers that re-sample it (the comms link-budget evaluation,
/// coverage/access analyses) interpolate with cubic Hermite accuracy instead
/// of silently degrading to linear (a ~0.7 km position error at a 28 s output
/// grid on a LEO orbit — the exact drift that invalidated the committed C10
/// comms golden). The unified lane runtime resamples its stitched dense
/// response onto the requested output grid; that resample must preserve the
/// interpolant's derivatives, matching the pre-unification batch behavior.
#[test]
fn surface_trajectory_carries_derivatives_on_requested_grid() {
    let spacecraft =
        Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 0.0, 0.0).expect("props build"))
            .expect("spacecraft builds");
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [ORBIT_RADIUS_KM, 0.0, 0.0],
        [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
    )
    .expect("translational state builds");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("deriv-probe").expect("id valid"),
        spacecraft,
        state,
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
    )
    .expect("dynamics lane validates");

    // Multi-point requested output grid (the golden-case shape: many samples,
    // so the lane's stitched dense rows differ from the requested grid and the
    // finalization resample actually runs).
    let n_points = 41usize;
    let t_end_s = 1200.0;
    let t_eval: Vec<f64> = (0..n_points)
        .map(|i| t_end_s * (i as f64) / ((n_points - 1) as f64))
        .collect();
    let options = PropagationOptions::new(
        t_eval.clone(),
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: 60.0,
            min_step: 1.0e-6,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("options validate");
    let spec =
        SimulationSpec::new(earth_two_body_scenario(), vec![object], options).expect("spec builds");
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
        .expect("trajectory run succeeds");

    let sat = run
        .spacecraft_by_id("deriv-probe")
        .expect("lane result present");
    let trajectory = sat.trajectory().expect("trajectory channel published");
    assert_eq!(
        trajectory.times().len(),
        n_points,
        "surface trajectory must land on the requested output grid",
    );
    assert!(
        trajectory.has_derivatives(),
        "surface trajectory lost its derivative columns: downstream re-sampling \
         degrades from cubic Hermite to linear interpolation",
    );

    // Teeth beyond the flag: the carried derivatives must be PHYSICAL — on a
    // circular two-body orbit the derivative rows are (v, a) with
    // a = -mu r / |r|^3. Check every grid row against the dynamics identity.
    let derivs = trajectory
        .derivatives_flat()
        .expect("derivative rows present");
    let states = trajectory.states_flat();
    let dim = trajectory.dim();
    assert_eq!(dim, 6, "translational lane state layout");
    for (row, _t) in trajectory.times().iter().enumerate() {
        let y = &states[row * dim..(row + 1) * dim];
        let dy = &derivs[row * dim..(row + 1) * dim];
        let r = norm3([y[0], y[1], y[2]]);
        // dr/dt = v: exact column copy.
        for j in 0..3 {
            assert!(
                (dy[j] - y[3 + j]).abs() <= 1.0e-9,
                "row {row}: derivative position column {j} must equal velocity \
                 ({} vs {})",
                dy[j],
                y[3 + j],
            );
        }
        // dv/dt = -mu r / |r|^3: two-body acceleration to interpolant accuracy
        // (cubic Hermite derivative error at a 30 s grid is far below 1e-9).
        let scale = -MU_EARTH_KM3_S2 / (r * r * r);
        for j in 0..3 {
            assert!(
                (dy[3 + j] - scale * y[j]).abs() <= 1.0e-9,
                "row {row}: derivative velocity column {j} must equal two-body \
                 acceleration ({} vs {})",
                dy[3 + j],
                scale * y[j],
            );
        }
    }
}
