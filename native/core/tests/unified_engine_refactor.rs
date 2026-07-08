use std::collections::BTreeSet;

use native_core::{
    adcs::{
        AocsComponentRunRequest, AocsComponentRunResponse, AocsEnvironmentSpec, ControllerConfig,
        EstimatorConfig, GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains,
        SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig},
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{
            KeepOutZoneShape, RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig,
            RpoChaserConfig, RpoComponentRunRequest, RpoComponentRunResponse, RpoExitRule,
            RpoPhaseSpec, RpoRunOutcome, RpoTargetAttitudeConfig, RpoTargetConfig,
            SafetyConditionSpec, SafetyConfig, ScriptedAttitudeMode, TranslationalCommand,
            TranslationalGuidanceConfig, ViolationPolicy,
        },
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::quaternion::QUAT_IDENTITY,
    mission::{
        attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        AdcsSpacecraftConfig, ComponentKind, LaneDynamicsSpec, RpoSpacecraftConfig,
        RpoTargetSource, SimulatedObjectId, SimulatedSpacecraft, SimulationKernel, SimulationRun,
        SimulationSpec, SpacecraftComponentSpec, SpacecraftRun, StateChannel,
    },
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const RPO_TARGET_RADIUS_KM: f64 = 7000.0;
const RPO_CONTROL_DT_S: f64 = 2.0;
const RPO_SEED: u64 = 7;

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn velocity_from_state(state: &SpacecraftState) -> [f64; 3] {
    let vector = state.to_state_vector();
    [vector[3], vector[4], vector[5]]
}

#[derive(Clone, Copy)]
struct NoOpSpice;

impl SpiceBackend for NoOpSpice {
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

fn context<'a>(spice: &'a NoOpSpice, bodies: &'a BodyRegistry) -> Context<'a> {
    Context::new(spice, bodies)
}

fn earth_two_body_scenario() -> LeibnizResult<Validated<ScenarioSpec>> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth")?),
        vec![BodyId::new("earth")?],
        Vec::new(),
    )
}

fn propagation_options() -> LeibnizResult<PropagationOptions> {
    PropagationOptions::new(
        vec![0.0, 60.0],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-9,
            atol: 1.0e-9,
            max_step: 60.0,
            min_step: 1.0e-6,
            max_steps: 100_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
}

fn simulated_spacecraft(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
) -> LeibnizResult<SimulatedSpacecraft> {
    simulated_spacecraft_with_components(id, radius_km, speed_km_s, vec![trajectory_component()?])
}

fn simulated_spacecraft_with_components(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    components: Vec<SpacecraftComponentSpec>,
) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?;
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [radius_km, 0.0, 0.0],
        [0.0, speed_km_s, 0.0],
    )?;

    SimulatedSpacecraft::new(SimulatedObjectId::new(id)?, spacecraft, state, components)
}

fn trajectory_component() -> LeibnizResult<SpacecraftComponentSpec> {
    SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
}

fn trajectory_component_with_plan(
    maneuver_plan: ManeuverPlan,
) -> LeibnizResult<SpacecraftComponentSpec> {
    SpacecraftComponentSpec::trajectory("trajectory", maneuver_plan)
}

fn target_impulse_plan() -> ManeuverPlan {
    ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
        1.0,
        [0.0, 0.01, 0.0],
    ))])
    .expect("target impulse maneuver should validate")
    .into_inner()
}

fn adcs_spacecraft(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    tick_count: usize,
) -> LeibnizResult<SimulatedSpacecraft> {
    adcs_spacecraft_with_omega(id, radius_km, speed_km_s, tick_count, [0.0; 3])
}

fn adcs_spacecraft_with_omega(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    tick_count: usize,
    omega0_b_rad_s: [f64; 3],
) -> LeibnizResult<SimulatedSpacecraft> {
    adcs_spacecraft_on_grid(id, radius_km, speed_km_s, tick_count, 1.0, omega0_b_rad_s)
}

fn adcs_spacecraft_on_grid(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    tick_count: usize,
    control_dt_s: f64,
    omega0_b_rad_s: [f64; 3],
) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?.with_attitude(rpo_attitude_subsystem()?)?;
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0)?,
        Some(([radius_km, 0.0, 0.0], [0.0, speed_km_s, 0.0])),
        None,
        QUAT_IDENTITY,
        omega0_b_rad_s,
        vec![0.0; 3],
        Vec::new(),
    )?;

    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        state,
        vec![
            trajectory_component()?,
            SpacecraftComponentSpec::adcs(
                "adcs",
                adcs_spacecraft_config(tick_count, control_dt_s)?.into(),
            )?,
        ],
    )
}

fn commanded_adcs_trajectory_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![adcs_spacecraft_with_omega(
            "sat-adcs",
            6878.0,
            7.61263,
            60,
            [0.01, -0.02, 0.03],
        )?],
        propagation_options()?,
    )
}

fn rpo_spacecraft(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    tick_count: usize,
) -> LeibnizResult<SimulatedSpacecraft> {
    let _ = (radius_km, speed_km_s);
    spacecraft_sourced_rpo_chaser(id, "target", tick_count)
}

fn independent_spacecraft_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("sat-a", 6678.0, 7.72585)?,
            simulated_spacecraft("sat-b", 6878.0, 7.61263)?,
            simulated_spacecraft("sat-c", 7078.0, 7.50421)?,
        ],
        propagation_options()?,
    )
}

fn adcs_request(tick_count: usize) -> LeibnizResult<AocsComponentRunRequest> {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];

    Ok(AocsComponentRunRequest {
        rigid_body: RigidBodySpec {
            mass_properties,
            layout: RigidBodyLayout::new(false, false, 3, 0)?,
            torques: Vec::new(),
            reference_orbit: Some(ReferenceOrbit::Kepler {
                mu_km3_s2: MU_EARTH_KM3_S2,
                r0_km: [7000.0, 0.0, 0.0],
                v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
            }),
            actuators: Some(ActuatorSuiteSpec {
                reaction_wheels,
                magnetorquers: Vec::new(),
                magnetic_field: None,
                rcs: None,
                cmgs: Vec::new(),
            }),
        },
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance: ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])?,
        controller: ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                kd_nms_per_rad: [1.99, 1.99, 1.59],
            },
        },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    })
}

fn mixed_orbit_adcs_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("sat-orbit", 6678.0, 7.72585)?,
            adcs_spacecraft("sat-adcs", 6878.0, 7.61263, 60)?,
        ],
        propagation_options()?,
    )
}

fn rpo_target() -> RpoTargetConfig {
    RpoTargetConfig {
        mu_km3_s2: MU_EARTH_KM3_S2,
        r0_km: [RPO_TARGET_RADIUS_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(), 0.0],
        attitude: RpoTargetAttitudeConfig::Scripted(ScriptedAttitudeMode::LvlhHold),
        port: None,
    }
}

fn rpo_chaser() -> LeibnizResult<RpoChaserConfig> {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];

    Ok(RpoChaserConfig {
        rigid_body: RigidBodySpec {
            mass_properties,
            layout: RigidBodyLayout::new(true, false, 3, 0)?,
            torques: vec![TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            }],
            reference_orbit: None,
            actuators: Some(ActuatorSuiteSpec {
                reaction_wheels,
                magnetorquers: Vec::new(),
                magnetic_field: None,
                rcs: None,
                cmgs: Vec::new(),
            }),
        },
        r0_lvlh_km: [0.0, -0.5, 0.0],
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
    })
}

fn rpo_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "hold".to_string(),
        translational: TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: [0.0, -0.5, 0.0],
            correction_period_s: 400.0,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::ElapsedInPhase { duration_s: 60.0 }],
        max_duration_s: None,
    }
}

fn rpo_offset_hold_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "offset-hold".to_string(),
        translational: TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: [0.0, -0.25, 0.0],
            correction_period_s: 400.0,
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::ElapsedInPhase { duration_s: 60.0 }],
        max_duration_s: None,
    }
}

fn rpo_coast_phase() -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: "coast".to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::LvlhHold,
        exit: vec![RpoExitRule::ElapsedInPhase { duration_s: 60.0 }],
        max_duration_s: None,
    }
}

fn rpo_request(tick_count: usize) -> LeibnizResult<RpoComponentRunRequest> {
    Ok(RpoComponentRunRequest {
        target: rpo_target(),
        chaser: rpo_chaser()?,
        phases: vec![rpo_phase()],
        abort: RpoAbortPolicy::default(),
        navigation: RelativeNavConfig::Truth,
        safety: SafetyConfig::default(),
        docking: None,
        burn_model: RpoBurnModelConfig::Impulsive,
        t_start_s: 0.0,
        control_dt_s: RPO_CONTROL_DT_S,
        tick_count,
        seed: RPO_SEED,
    })
}

fn rpo_attitude_subsystem() -> LeibnizResult<AttitudeSubsystem> {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];

    AttitudeSubsystem::new(mass_properties).with_reaction_wheels(reaction_wheels)
}

fn adcs_spacecraft_config(
    tick_count: usize,
    control_dt_s: f64,
) -> LeibnizResult<AdcsSpacecraftConfig> {
    // K3: the ADCS lane truth (coupled two-body base + rigid-body decorator)
    // comes from the lane's explicit `trajectory` dynamics component, so the
    // ADCS component config carries FSW only (no truth/torques/truth field).
    Ok(AdcsSpacecraftConfig {
        control_dt_s,
        tick_count,
        estimator: EstimatorConfig::PerfectNav,
        environment: AocsEnvironmentSpec::default(),
        guidance: ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])?,
        controller: ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                kd_nms_per_rad: [1.99, 1.99, 1.59],
            },
        },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    })
}

/// Chaser lane dynamics for the RPO fixtures (K4): the coupled two-body base
/// plus the gravity-gradient truth torque that used to live on the (now
/// deleted) `RpoSpacecraftConfig.torques` field.
fn rpo_chaser_dynamics() -> LaneDynamicsSpec {
    LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2).with_torques(vec![
        TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        },
    ])
}

fn spacecraft_sourced_rpo_config(
    target_id: &str,
    tick_count: usize,
) -> LeibnizResult<RpoSpacecraftConfig> {
    // K4: chaser truth torques and the truth magnetic field moved off the RPO
    // component config onto the lane dynamics spec (`rpo_chaser_dynamics`).
    Ok(RpoSpacecraftConfig {
        target: RpoTargetSource::Object {
            object_id: SimulatedObjectId::new(target_id)?,
            mu_km3_s2: MU_EARTH_KM3_S2,
            attitude: Some(RpoTargetAttitudeConfig::Scripted(
                ScriptedAttitudeMode::LvlhHold,
            )),
            docking_port_name: None,
        },
        phases: vec![rpo_phase()],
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
    })
}

fn spacecraft_sourced_rpo_chaser(
    id: &str,
    target_id: &str,
    tick_count: usize,
) -> LeibnizResult<SimulatedSpacecraft> {
    spacecraft_sourced_rpo_chaser_with_config(
        id,
        spacecraft_sourced_rpo_config(target_id, tick_count)?,
        false,
    )
}

fn spacecraft_sourced_rpo_chaser_with_config(
    id: &str,
    config: RpoSpacecraftConfig,
    include_trajectory: bool,
) -> LeibnizResult<SimulatedSpacecraft> {
    let mut components = Vec::new();
    if include_trajectory {
        components.push(trajectory_component()?);
    }
    components.push(SpacecraftComponentSpec::rpo("rpo", config.into())?);
    let chaser = rpo_chaser_lane(id, components)?;
    if include_trajectory {
        // The explicit trajectory component owns the lane truth.
        Ok(chaser)
    } else {
        // K4: the RPO component owns no object-state authority, so a chaser
        // lane without a trajectory component REQUIRES explicit lane dynamics.
        chaser.with_dynamics(rpo_chaser_dynamics())
    }
}

/// Bare chaser lane builder (no dynamics attached): shared by the standard
/// fixtures above and the K4 no-truth-writer rejection test.
fn rpo_chaser_lane(
    id: &str,
    components: Vec<SpacecraftComponentSpec>,
) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?.with_attitude(rpo_attitude_subsystem()?)?;
    let target_speed_km_s = (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt();
    let mean_motion_rad_s = target_speed_km_s / RPO_TARGET_RADIUS_KM;
    let chaser_position_km = [RPO_TARGET_RADIUS_KM, -0.5, 0.0];
    let chaser_velocity_km_s = [0.5 * mean_motion_rad_s, target_speed_km_s, 0.0];
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0)?,
        Some((chaser_position_km, chaser_velocity_km_s)),
        None,
        QUAT_IDENTITY,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )?;

    SimulatedSpacecraft::new(SimulatedObjectId::new(id)?, spacecraft, state, components)
}

/// Mixed orbit + ADCS + RPO spec on ONE shared control grid (dt = 2 s,
/// 30 ticks over the 60 s span): a command-free orbit lane, a live-input
/// ADCS lane, a command-free target lane, and a live-input RPO chaser lane —
/// the K6 trace-only contract fixture covering every lane mode at once.
fn mixed_orbit_adcs_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("sat-orbit", 6678.0, 7.72585)?,
            adcs_spacecraft_on_grid(
                "sat-adcs",
                6878.0,
                7.61263,
                30,
                RPO_CONTROL_DT_S,
                [0.01, -0.02, 0.03],
            )?,
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            rpo_spacecraft("sat-rpo", 6878.0, 7.61263, 30)?,
        ],
        propagation_options()?,
    )
}

fn mixed_orbit_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("sat-orbit", 6678.0, 7.72585)?,
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            rpo_spacecraft("sat-rpo", 6878.0, 7.61263, 30)?,
        ],
        propagation_options()?,
    )
}

fn spacecraft_sourced_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    spacecraft_sourced_rpo_spec_with_target_plan(ManeuverPlan::default())
}

fn mixed_chaser_trajectory_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    let mut rpo_config = spacecraft_sourced_rpo_config("target", 30)?;
    rpo_config.phases = vec![rpo_coast_phase()];
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            spacecraft_sourced_rpo_chaser_with_config("sat-rpo", rpo_config, true)?,
        ],
        propagation_options()?,
    )
}

fn mixed_chaser_trajectory_rpo_impulsive_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    let mut rpo_config = spacecraft_sourced_rpo_config("target", 30)?;
    rpo_config.phases = vec![rpo_offset_hold_phase()];
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            spacecraft_sourced_rpo_chaser_with_config("sat-rpo", rpo_config, true)?,
        ],
        propagation_options()?,
    )
}

fn mixed_chaser_trajectory_two_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            rpo_chaser_lane(
                "sat-rpo",
                vec![
                    trajectory_component()?,
                    SpacecraftComponentSpec::rpo(
                        "rpo-a",
                        spacecraft_sourced_rpo_config("target", 30)?.into(),
                    )?,
                    SpacecraftComponentSpec::rpo(
                        "rpo-b",
                        spacecraft_sourced_rpo_config("target", 30)?.into(),
                    )?,
                ],
            )?,
        ],
        propagation_options()?,
    )
}

fn rpo_chaser_without_any_truth_writer_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    // K4: an RPO chaser lane with NEITHER lane dynamics NOR a trajectory
    // component has no object-state authority (the deleted pre-K4 fallback
    // authority, where the RPO component privately integrated the chaser,
    // no longer exists).
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            rpo_chaser_lane(
                "sat-rpo",
                vec![SpacecraftComponentSpec::rpo(
                    "rpo",
                    spacecraft_sourced_rpo_config("target", 30)?.into(),
                )?],
            )?,
        ],
        propagation_options()?,
    )
}

fn spacecraft_sourced_rpo_spec_with_target_plan(
    target_plan: ManeuverPlan,
) -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component_with_plan(target_plan)?],
            )?,
            spacecraft_sourced_rpo_chaser("sat-rpo", "target", 30)?,
        ],
        propagation_options()?,
    )
}

fn spacecraft_sourced_rpo_spec_without_target_trajectory_writer()
-> LeibnizResult<Validated<SimulationSpec>> {
    let target_spacecraft = Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?)?
        .with_attitude(rpo_attitude_subsystem()?)?;
    let target_state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0)?,
        Some((
            [RPO_TARGET_RADIUS_KM, 0.0, 0.0],
            [0.0, (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(), 0.0],
        )),
        None,
        QUAT_IDENTITY,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )?;
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            SimulatedSpacecraft::new(
                SimulatedObjectId::new("target")?,
                target_spacecraft,
                target_state,
                vec![SpacecraftComponentSpec::adcs(
                    "target-adcs",
                    adcs_spacecraft_config(30, RPO_CONTROL_DT_S)?.into(),
                )?],
            )?,
            spacecraft_sourced_rpo_chaser("sat-rpo", "target", 30)?,
        ],
        propagation_options()?,
    )
}

fn mismatched_adcs_span_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![adcs_spacecraft("sat-adcs", 6878.0, 7.61263, 2)?],
        propagation_options()?,
    )
}

fn mismatched_component_control_grid_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            adcs_spacecraft("sat-adcs", 6878.0, 7.61263, 60)?,
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            rpo_spacecraft("sat-rpo", 7078.0, 7.50421, 30)?,
        ],
        propagation_options()?,
    )
}

fn assert_ordered_ids_and_trajectories_match(left: &SimulationRun, right: &SimulationRun) {
    let left_runs = left.spacecraft();
    let right_runs = right.spacecraft();
    assert_eq!(left_runs.len(), right_runs.len());

    for (left_run, right_run) in left_runs.iter().zip(right_runs) {
        assert_eq!(left_run.id().as_str(), right_run.id().as_str());
        let left_trajectory = left_run
            .trajectory()
            .expect("left run should include trajectory output");
        let right_trajectory = right_run
            .trajectory()
            .expect("right run should include trajectory output");
        assert_eq!(left_trajectory.times(), right_trajectory.times());
        assert_eq!(
            left_trajectory.states_flat(),
            right_trajectory.states_flat()
        );
        assert_eq!(left_trajectory.dim(), right_trajectory.dim());
    }
}

/// K6 kernel-trace terminal pins (frozen convention 7), shared by the mixed
/// chaser-trajectory RPO tests: the RPO payload can no longer carry chaser
/// truth (the `final_chaser_state_flat` field is deleted — compile-enforced),
/// so the terminal truth is pinned on the kernel object-state trace instead,
/// and the response's DERIVED nav telemetry terminal row is checked against
/// that authoritative terminal state.
fn assert_rpo_terminal_truth_on_kernel_trace(rpo_run: &SpacecraftRun, tick_count: usize) {
    let object_state_samples = rpo_run.object_state_samples();
    let terminal_sample = object_state_samples
        .last()
        .expect("RPO chaser lane must publish object-state samples");
    // The terminal sample sits EXACTLY at the anchored grid expression
    // t_final = t_start + tick_count * dt (t_start = 0 here; f64 to_bits,
    // tolerance 0) — grid times are never accumulated.
    let t_final_s = 0.0 + tick_count as f64 * RPO_CONTROL_DT_S;
    assert_eq!(
        terminal_sample.time_s.to_bits(),
        t_final_s.to_bits(),
        "terminal object-state sample must sit exactly at the anchored t_final"
    );

    // The latest object-state record is provenanced to the lane dynamics
    // component "trajectory" (exact string equality) — the single writer of
    // truth on every lane.
    let latest_object_state_meta = rpo_run
        .state_record_index()
        .into_iter()
        .filter(|meta| {
            meta.channel() == StateChannel::ObjectState && meta.quantity() == "object_state"
        })
        .max_by_key(|meta| meta.history_index())
        .expect("object-state records must exist on the chaser lane");
    assert_eq!(
        latest_object_state_meta.provenance().component_id.as_str(),
        "trajectory",
        "the latest object-state record must come from the lane dynamics component"
    );

    // DERIVED nav telemetry terminal row (DECIDED: the LVLH/inertial series
    // are KEPT as derived nav telemetry) against the authoritative terminal
    // object state. The plan tolerance is 1e-9 km / 1e-12 km/s; the terminal
    // row is reconstructed from the SAME terminal truth sample the kernel
    // trace carries (a verbatim copy of the translational block), so the pin
    // is tightened to bit-identity (f64 to_bits, tolerance 0), which holds
    // empirically and is strictly within the documented bound.
    let rpo = rpo_run
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("chaser lane should include RPO output");
    let terminal_vector = terminal_sample.state.to_state_vector();
    let terminal_r = rpo
        .telemetry
        .chaser_r_i_km
        .last()
        .expect("RPO telemetry must carry a terminal chaser position row");
    let terminal_v = rpo
        .telemetry
        .chaser_v_i_km_s
        .last()
        .expect("RPO telemetry must carry a terminal chaser velocity row");
    for axis in 0..3 {
        assert_eq!(
            terminal_r[axis].to_bits(),
            terminal_vector[axis].to_bits(),
            "derived terminal chaser position axis {axis} must match the \
             authoritative terminal object state"
        );
        assert_eq!(
            terminal_v[axis].to_bits(),
            terminal_vector[3 + axis].to_bits(),
            "derived terminal chaser velocity axis {axis} must match the \
             authoritative terminal object state"
        );
    }
}

#[test]
fn component_specs_expose_generic_authority_and_command_capabilities() -> LeibnizResult<()> {
    let trajectory = SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())?;
    let adcs = SpacecraftComponentSpec::adcs("adcs", adcs_spacecraft_config(2, 1.0)?.into())?;
    let rpo =
        SpacecraftComponentSpec::rpo("rpo", spacecraft_sourced_rpo_config("target", 2)?.into())?;

    assert_eq!(trajectory.kind(), ComponentKind::Trajectory);
    // K5: kind Trajectory is the only truth-writer marker; ADCS and RPO are
    // pure FSW strategies that never write ObjectState. The role enum and the
    // fallback authority machinery no longer exist (deleted by K3-K5).
    assert_eq!(adcs.kind(), ComponentKind::Adcs);
    assert_eq!(rpo.kind(), ComponentKind::Rpo);
    assert!(!trajectory.command_outputs().publishes_actuator());
    assert!(adcs.command_outputs().publishes_actuator());
    assert!(!adcs.command_outputs().publishes_translational());
    assert!(rpo.command_outputs().publishes_actuator());
    assert!(rpo.command_outputs().publishes_translational());
    Ok(())
}

#[test]
fn run_with_parallelism_keeps_ordered_ids_and_trajectories_for_independent_spacecraft()
-> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let sequential = SimulationKernel::run(independent_spacecraft_spec()?, ctx, Some(1))?;
    let default_parallel = SimulationKernel::run(independent_spacecraft_spec()?, ctx, None)?;

    assert_ordered_ids_and_trajectories_match(&sequential, &default_parallel);
    Ok(())
}

#[test]
fn run_with_parallelism_rejects_zero_max_threads() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = SimulationKernel::run(independent_spacecraft_spec()?, ctx, Some(0));
    let Err(err) = result else {
        panic!("Some(0) max_threads should be rejected");
    };

    assert!(
        err.to_string().contains("max_threads"),
        "error should mention max_threads: {err}"
    );
    Ok(())
}

#[test]
fn run_with_parallelism_rejects_component_span_that_does_not_match_clock() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = SimulationKernel::run(mismatched_adcs_span_spec()?, ctx, Some(1));
    let Err(err) = result else {
        panic!("mismatched ADCS span should be rejected");
    };

    assert!(
        err.to_string().contains("must match simulation clock span"),
        "error should name the clock-span mismatch: {err}"
    );
    Ok(())
}

#[test]
fn run_with_parallelism_rejects_components_that_do_not_share_one_control_grid() -> LeibnizResult<()>
{
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = SimulationKernel::run(mismatched_component_control_grid_spec()?, ctx, Some(1));
    let Err(err) = result else {
        panic!("mixed ADCS/RPO component cadences should be rejected");
    };

    assert!(
        err.to_string()
            .contains("must match simulation control grid"),
        "error should name the control-grid mismatch: {err}"
    );
    Ok(())
}

#[test]
fn run_rejects_adcs_only_target_lane_without_dynamics() -> LeibnizResult<()> {
    // K3 flip: the target lane in this spec carries ONLY an ADCS component and
    // no dynamics. Pre-K3 the ADCS fallback owned the target's truth (and the
    // run was rejected only because that fallback did not publish the dense
    // `trajectory` channel the object-sourced RPO chaser reads). Post-K3 the
    // ADCS component owns no object-state authority, so the target lane itself
    // is rejected at compile: an ADCS lane now REQUIRES lane dynamics (or an
    // explicit trajectory component) to own its truth.
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = SimulationKernel::run(
        spacecraft_sourced_rpo_spec_without_target_trajectory_writer()?,
        ctx,
        Some(1),
    );
    let Err(err) = result else {
        panic!("an ADCS-only target lane without dynamics must be rejected");
    };

    let message = err.to_string();
    assert!(
        message.contains("spacecraft 'target' has no object-state authority"),
        "error should attribute the missing object-state authority to the \
         truth-less target lane: {err}"
    );
    assert!(
        message.contains(
            "attach lane dynamics (SimulatedSpacecraft::with_dynamics) or a trajectory component"
        ),
        "error should guide the user to attach lane dynamics or a trajectory \
         component: {err}"
    );
    Ok(())
}

#[test]
fn run_with_parallelism_returns_one_unified_result_for_mixed_orbit_and_adcs() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(mixed_orbit_adcs_spec()?, ctx, Some(1))?;

    assert_eq!(
        run.spacecraft()
            .iter()
            .map(|spacecraft| spacecraft.id().as_str())
            .collect::<Vec<_>>(),
        vec!["sat-orbit", "sat-adcs"]
    );
    assert!(run.spacecraft_by_id("sat-orbit").is_some());

    let adcs_run = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    assert_eq!(
        adcs_run
            .trajectory()
            .expect("sat-adcs should include trajectory output")
            .n_points(),
        2
    );
    assert_eq!(adcs_run.object_state_samples().len(), 61);
    assert_eq!(adcs_run.object_state_samples()[0].time_s, 0.0);
    assert_eq!(
        adcs_run
            .latest_object_state()
            .expect("sat-adcs latest object state should be present")
            .time(),
        adcs_run.object_state_samples()[60].state.time()
    );
    let adcs = adcs_run
        .component_payload::<AocsComponentRunResponse>("adcs")
        .expect("mixed orbit+ADCS spacecraft should carry ADCS output");
    assert_eq!(adcs.telemetry.len(), 61);
    assert_eq!(adcs.nav.times_s.len(), 60);
    let adcs_commands = adcs_run.actuator_command_samples("adcs");
    assert_eq!(adcs_commands.len(), 60);
    assert_eq!(adcs_commands[0].component_id.as_str(), "adcs");
    assert_eq!(adcs_commands[0].sample_index, 0);
    assert_eq!(adcs_commands[0].time_s, 0.0);
    assert_eq!(adcs_commands[0].commands.wheel_torques_nm.len(), 3);
    assert_eq!(
        adcs_run
            .latest_actuator_command_sample("adcs")
            .expect("latest ADCS actuator command should be present")
            .time_s,
        59.0
    );
    let adcs_command_records = adcs_run
        .state()
        .history(&native_core::simulation::StateKey::for_component(
            StateChannel::Actuation,
            "adcs",
            "actuator_command",
        ))
        .expect("ADCS actuator commands should be in the generic state store");
    assert_eq!(adcs_command_records.len(), 60);
    assert_eq!(
        adcs_command_records[0].provenance().component_id.as_str(),
        "adcs"
    );
    assert_eq!(
        adcs_command_records[0].provenance().phase,
        native_core::simulation::SimulationPhase::Control
    );
    assert_eq!(adcs_command_records[0].provenance().tick_index, Some(0));
    Ok(())
}

#[test]
fn trajectory_consumes_adcs_actuator_commands_on_the_shared_tick_path() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
    let sat = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    let commands = sat.actuator_command_samples("adcs");
    assert_eq!(commands.len(), 60);
    let first_command = &commands[0];
    assert_eq!(first_command.sample_index, 0);
    assert_eq!(first_command.time_s, 0.0);
    assert!(
        first_command
            .commands
            .wheel_torques_nm
            .iter()
            .any(|torque| torque.abs() > 1.0e-12),
        "fixture must produce a nonzero first-tick actuator command"
    );

    let object_state_samples = sat.object_state_samples();
    assert_eq!(object_state_samples[1].time_s, 1.0);
    let wheel_momenta = object_state_samples[1].state.additional_state();
    assert_eq!(wheel_momenta.len(), 3);
    for (axis, (&momentum, &torque)) in wheel_momenta
        .iter()
        .zip(&first_command.commands.wheel_torques_nm)
        .enumerate()
    {
        assert!(
            (momentum - torque).abs() <= 1.0e-8,
            "axis {axis} wheel momentum after the first 1 s interval should equal \
             the held ADCS command integrated by trajectory dynamics: got {momentum}, command {torque}"
        );
    }

    Ok(())
}

#[test]
fn mixed_adcs_uses_authoritative_object_state_without_private_truth_propagation()
-> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
    let sat = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    let object_state_samples = sat.object_state_samples();
    assert_eq!(object_state_samples.len(), 61);
    // Anchored-grid pins: EVERY sample n sits exactly at the FROZEN grid
    // expression t_start + n * dt (dt = 1 s, t_start = 0), never an
    // accumulated time — checked for all n, not spot-checked.
    for (sample_index, sample) in object_state_samples.iter().enumerate() {
        assert_eq!(
            sample.time_s, sample_index as f64,
            "sample {sample_index} must sit exactly on the anchored grid"
        );
    }

    // K6 (frozen convention 7 — the trace is the only consumer surface): the
    // per-tick authoritative-truth echo the ADCS component used to stage on
    // `StateChannel::Attitude` is DELETED. The per-tick equality loop that
    // compared that echo against the object-state trace is gone with it; the
    // channel now carries FSW-derived telemetry only and the ADCS component
    // stages no component-state samples at all.
    assert!(
        sat.state()
            .component_state_samples(StateChannel::Attitude, "adcs")
            .is_empty(),
        "K6: the ADCS per-tick truth echo on StateChannel::Attitude must be deleted"
    );

    let final_object_state = object_state_samples[60].state.to_state_vector();
    let adcs = sat
        .component_payload::<AocsComponentRunResponse>("adcs")
        .expect("sat-adcs should include ADCS output");
    // K6 (DECIDED): `final_attitude_flat` is the attitude-only terminal
    // convenience block — the TRAILING `[q(4), omega(3), h_wheels(3)]` slice
    // of the terminal authoritative object state, bit-identical entry for
    // entry (f64 to_bits, tolerance 0). Length pins 7 + wheel_count(3) +
    // gimbal_count(0) = 10 for this fixture; the translational r/v (and mass)
    // prefix is deleted from the payload.
    // The `+ 0` term keeps the wheel/gimbal fixture breakdown explicit.
    #[allow(clippy::identity_op)]
    {
        assert_eq!(adcs.final_attitude_flat.len(), 7 + 3 + 0);
    }
    let attitude_suffix =
        &final_object_state[final_object_state.len() - adcs.final_attitude_flat.len()..];
    for (index, (payload, truth)) in adcs
        .final_attitude_flat
        .iter()
        .zip(attitude_suffix)
        .enumerate()
    {
        assert_eq!(
            payload.to_bits(),
            truth.to_bits(),
            "final_attitude_flat[{index}] must be bit-identical to the terminal \
             object-state attitude suffix"
        );
    }

    Ok(())
}

#[test]
fn mixed_adcs_interior_tick_truth_telemetry_matches_object_state_trace() -> LeibnizResult<()> {
    // Interior-tick FSW-vs-truth cross-check (restores the coverage the K6
    // echo removal deleted, expressed against the surviving surfaces): the
    // ADCS telemetry's true-attitude channels (`q_true_bi` /
    // `omega_true_b_rad_s` — genuine kernel truth telemetry, NOT an FSW
    // estimate) must agree with the authoritative object-state trace at the
    // SAME interior tick times, not just at the terminal row.
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
    let sat = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    let object_state_samples = sat.object_state_samples();
    let adcs = sat
        .component_payload::<AocsComponentRunResponse>("adcs")
        .expect("sat-adcs should include ADCS output");

    // Both surfaces sample the same anchored 1 s grid: one telemetry row per
    // control tick plus the terminal row, one trace sample per tick boundary.
    assert_eq!(object_state_samples.len(), 61);
    assert_eq!(adcs.telemetry.times_s.len(), 61);

    // The rigid-body layout here is coupled with 3 wheels:
    // [r(3), v(3), q(4), omega(3), h_wheels(3)] — quaternion at 6, omega at 10.
    let quat_offset = 6;
    let omega_offset = 10;
    for &tick in &[1_usize, 7, 15, 30, 42, 53, 59] {
        let sample = &object_state_samples[tick];
        assert_eq!(
            adcs.telemetry.times_s[tick].to_bits(),
            sample.time_s.to_bits(),
            "tick {tick}: telemetry time must sit exactly on the trace grid"
        );
        let truth = sample.state.to_state_vector();
        for axis in 0..4 {
            assert_eq!(
                adcs.telemetry.q_true_bi[tick][axis].to_bits(),
                truth[quat_offset + axis].to_bits(),
                "tick {tick}: telemetry q_true_bi[{axis}] must be bit-identical \
                 to the object-state trace quaternion"
            );
        }
        for axis in 0..3 {
            assert_eq!(
                adcs.telemetry.omega_true_b_rad_s[tick][axis].to_bits(),
                truth[omega_offset + axis].to_bits(),
                "tick {tick}: telemetry omega_true[{axis}] must be bit-identical \
                 to the object-state trace body rate"
            );
        }
    }
    Ok(())
}

#[test]
fn run_with_parallelism_returns_one_unified_result_for_mixed_orbit_and_rpo() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let sequential = SimulationKernel::run(mixed_orbit_rpo_spec()?, ctx, Some(1))?;
    let default_parallel = SimulationKernel::run(mixed_orbit_rpo_spec()?, ctx, None)?;

    assert_eq!(
        sequential
            .spacecraft()
            .iter()
            .map(|spacecraft| spacecraft.id().as_str())
            .collect::<Vec<_>>(),
        vec!["sat-orbit", "target", "sat-rpo"]
    );

    let rpo_run = sequential
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");
    // K4: the chaser lane carries explicit two-body lane dynamics — the single
    // truth writer — so the lane publishes a trajectory like any dynamics lane
    // (pre-K4 the RPO component privately owned chaser truth and no lane
    // trajectory existed).
    assert!(
        rpo_run.trajectory().is_some(),
        "the chaser lane dynamics must publish the lane trajectory"
    );
    assert_eq!(rpo_run.object_state_samples().len(), 31);
    assert_eq!(rpo_run.object_state_samples()[0].time_s, 0.0);
    // Every tick-produced object-state record is provenanced to the
    // synthesized dynamics component; the RPO component never writes
    // ObjectState (K4 single-truth). The t0 record is the compile-time
    // kernel seed (provenance "kernel", no tick index) on every lane.
    for meta in rpo_run
        .state_record_index()
        .into_iter()
        .filter(|meta| meta.channel() == StateChannel::ObjectState)
    {
        let expected = if meta.provenance().tick_index.is_some() {
            "trajectory"
        } else {
            "kernel"
        };
        assert_eq!(
            meta.provenance().component_id.as_str(),
            expected,
            "chaser object-state truth must come from the dynamics component"
        );
    }
    assert_eq!(
        rpo_run
            .latest_object_state()
            .expect("sat-rpo latest object state should be present")
            .time(),
        rpo_run.object_state_samples()[30].state.time()
    );
    let rpo = rpo_run
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("mixed orbit+RPO spacecraft should carry RPO output");
    assert_eq!(rpo.seed, RPO_SEED);
    assert_eq!(rpo.outcome, RpoRunOutcome::SpanComplete);
    assert_eq!(rpo.telemetry.len(), 31);
    assert_eq!(rpo.telemetry.times_s.first().copied(), Some(0.0));
    assert_eq!(rpo.telemetry.times_s.last().copied(), Some(60.0));
    // K6 (frozen convention 7): the per-tick truth echo the RPO component
    // used to stage on `StateChannel::RelativeMotion` is DELETED — the channel
    // carries FSW-derived relative-nav telemetry only, and the RPO component
    // stages no component-state samples at all.
    assert!(
        rpo_run
            .state()
            .component_state_samples(StateChannel::RelativeMotion, "rpo")
            .is_empty(),
        "K6: the RPO per-tick truth echo on StateChannel::RelativeMotion must be deleted"
    );
    let rpo_translational_commands = rpo_run.translational_command_samples("rpo");
    assert_eq!(rpo_translational_commands.len(), 30);
    assert_eq!(rpo_translational_commands[0].component_id.as_str(), "rpo");
    assert_eq!(rpo_translational_commands[0].sample_index, 0);
    assert_eq!(rpo_translational_commands[0].time_s, 0.0);
    assert!(matches!(
        rpo_translational_commands[0].command,
        TranslationalCommand::Coast
            | TranslationalCommand::Impulse { .. }
            | TranslationalCommand::VelocitySetpoint { .. }
    ));
    let rpo_actuator_commands = rpo_run.actuator_command_samples("rpo");
    assert_eq!(rpo_actuator_commands.len(), 30);
    assert_eq!(rpo_actuator_commands[0].component_id.as_str(), "rpo");
    assert_eq!(rpo_actuator_commands[0].sample_index, 0);
    assert_eq!(rpo_actuator_commands[0].time_s, 0.0);
    assert_eq!(rpo_actuator_commands[0].commands.wheel_torques_nm.len(), 3);
    assert_eq!(
        rpo_run
            .latest_translational_command_sample("rpo")
            .expect("latest RPO translational command should be present")
            .time_s,
        58.0
    );
    let rpo_actuator_records = rpo_run
        .state()
        .history(&native_core::simulation::StateKey::for_component(
            StateChannel::Actuation,
            "rpo",
            "actuator_command",
        ))
        .expect("RPO actuator commands should be in the generic state store");
    assert_eq!(rpo_actuator_records.len(), 30);
    assert_eq!(
        rpo_actuator_records[0].provenance().component_id.as_str(),
        "rpo"
    );
    assert_eq!(
        rpo_actuator_records[0].provenance().phase,
        native_core::simulation::SimulationPhase::Guidance
    );
    assert_eq!(rpo_actuator_records[0].provenance().tick_index, Some(0));

    let parallel_rpo = default_parallel
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.component_payload::<RpoComponentRunResponse>("rpo"))
        .expect("parallel lane result should carry RPO output");
    assert_eq!(parallel_rpo.telemetry.times_s, rpo.telemetry.times_s);
    assert_eq!(parallel_rpo.outcome, rpo.outcome);
    Ok(())
}

#[test]
fn run_with_parallelism_compiles_rpo_from_simulation_object_state() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(spacecraft_sourced_rpo_spec()?, ctx, Some(1))?;

    assert_eq!(
        run.spacecraft()
            .iter()
            .map(|spacecraft| spacecraft.id().as_str())
            .collect::<Vec<_>>(),
        vec!["target", "sat-rpo"]
    );
    assert!(
        run.spacecraft_by_id("target")
            .and_then(|spacecraft| spacecraft.trajectory())
            .is_some(),
        "target should still publish its trajectory from the same simulation spec"
    );
    assert_eq!(
        run.spacecraft_by_id("target")
            .expect("target result should be present")
            .object_state_samples()
            .len(),
        31
    );

    let rpo_run = run
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");
    // K4: the canonical chaser lane owns truth through explicit lane dynamics
    // and therefore publishes a trajectory (no separate trajectory COMPONENT).
    assert!(
        rpo_run.trajectory().is_some(),
        "the chaser lane dynamics must publish the lane trajectory"
    );
    assert_eq!(rpo_run.object_state_samples().len(), 31);
    let rpo = rpo_run
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("object-sourced RPO spacecraft should carry RPO output");
    assert_eq!(rpo.seed, RPO_SEED);
    assert_eq!(rpo.outcome, RpoRunOutcome::SpanComplete);
    assert_eq!(rpo.telemetry.len(), 31);
    assert_eq!(rpo.telemetry.times_s.first().copied(), Some(0.0));
    assert_eq!(rpo.telemetry.times_s.last().copied(), Some(60.0));
    assert_eq!(rpo.telemetry.rel_position_lvlh_km[0], [0.0, -0.5, 0.0]);
    for component in rpo.telemetry.rel_velocity_lvlh_km_s[0] {
        assert!(
            component.abs() < 1.0e-12,
            "initial compiled relative velocity should be near zero, got {component}"
        );
    }

    // K6 (frozen convention 7): the per-tick RelativeMotion truth echo is
    // deleted (see the mixed-orbit test above) — emptiness is the pin.
    assert!(
        rpo_run
            .state()
            .component_state_samples(StateChannel::RelativeMotion, "rpo")
            .is_empty(),
        "K6: the RPO per-tick truth echo on StateChannel::RelativeMotion must be deleted"
    );
    Ok(())
}

#[test]
fn run_rejects_rpo_chaser_lane_without_dynamics_or_trajectory() -> LeibnizResult<()> {
    // K4 flip: pre-K4 an RPO chaser without a trajectory component fell back
    // to the deleted pre-K4 fallback authority, where the RPO component
    // privately integrated the chaser.
    // Post-K4 the RPO component owns no object-state authority, so a chaser
    // lane with neither lane dynamics nor a trajectory component is rejected
    // at compile.
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = SimulationKernel::run(rpo_chaser_without_any_truth_writer_spec()?, ctx, Some(1));
    let Err(err) = result else {
        panic!("an RPO chaser lane without any truth writer must be rejected");
    };

    let message = err.to_string();
    assert!(
        message.contains("no object-state authority"),
        "error should name the missing object-state authority: {err}"
    );
    assert!(
        message.contains("sat-rpo"),
        "error should name the truth-less chaser lane: {err}"
    );
    assert!(
        message.contains("dynamics"),
        "error should guide the user to attach lane dynamics: {err}"
    );
    Ok(())
}

#[test]
fn mixed_rpo_uses_authoritative_object_state_without_private_truth_propagation() -> LeibnizResult<()>
{
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(mixed_chaser_trajectory_rpo_spec()?, ctx, Some(1))?;
    let rpo_run = run
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");
    assert!(
        rpo_run.trajectory().is_some(),
        "mixed RPO chaser should carry the trajectory that owns truth propagation"
    );
    let object_state_samples = rpo_run.object_state_samples();
    assert_eq!(object_state_samples.len(), 31);
    // Anchored-grid pins: EVERY sample n sits exactly at the FROZEN grid
    // expression t_start + n * dt, never an accumulated time — checked for
    // all n, not spot-checked.
    for (sample_index, sample) in object_state_samples.iter().enumerate() {
        assert_eq!(
            sample.time_s,
            sample_index as f64 * RPO_CONTROL_DT_S,
            "sample {sample_index} must sit exactly on the anchored grid"
        );
    }

    // K6 (frozen convention 7 — the trace is the only consumer surface): the
    // per-tick authoritative-truth echo the RPO component used to stage on
    // `StateChannel::RelativeMotion` is DELETED. The per-tick equality loop
    // that compared that echo against the object-state trace is gone with it.
    assert!(
        rpo_run
            .state()
            .component_state_samples(StateChannel::RelativeMotion, "rpo")
            .is_empty(),
        "K6: the RPO per-tick truth echo on StateChannel::RelativeMotion must be deleted"
    );

    // K6: the final chaser truth-state payload field was deleted; the
    // terminal truth is pinned on the kernel object-state trace instead.
    assert_rpo_terminal_truth_on_kernel_trace(rpo_run, 30);

    Ok(())
}

#[test]
fn mixed_rpo_impulsive_commands_are_realized_by_trajectory_lane() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let impulsive = SimulationKernel::run(
        mixed_chaser_trajectory_rpo_impulsive_spec()?,
        context(&spice, &bodies),
        Some(1),
    )?;
    let coast = SimulationKernel::run(
        mixed_chaser_trajectory_rpo_spec()?,
        context(&spice, &bodies),
        Some(1),
    )?;

    let impulsive_run = impulsive
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");
    let commands = impulsive_run.translational_command_samples("rpo");
    let resolved_delta_v = commands
        .iter()
        .find_map(|sample| sample.resolved_delta_v_inertial_km_s)
        .expect("impulsive RPO should publish at least one resolved inertial delta-v");
    assert!(
        norm3(resolved_delta_v) > 1.0e-12,
        "resolved impulse should be non-zero, got {resolved_delta_v:?}"
    );

    let rpo = impulsive_run
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("sat-rpo should include RPO output");
    assert!(
        rpo.burns
            .iter()
            .any(|burn| burn.dv_inertial_km_s == resolved_delta_v),
        "RPO burn ledger should match the resolved trajectory command"
    );
    // K6: the final chaser truth-state payload field was deleted
    // (compile-enforced); the terminal truth — including the realized live
    // impulse — is pinned on the kernel object-state trace instead, and the
    // derived terminal telemetry row must match it.
    assert_rpo_terminal_truth_on_kernel_trace(impulsive_run, 30);

    let coast_run = coast
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo coast result should be addressable by id");
    let impulsive_v1 = velocity_from_state(&impulsive_run.object_state_samples()[1].state);
    let coast_v1 = velocity_from_state(&coast_run.object_state_samples()[1].state);
    let delta_v1 = norm3(sub3(impulsive_v1, coast_v1));
    assert!(
        delta_v1 > 1.0e-8,
        "trajectory velocity should diverge from coast after live impulse, got {delta_v1}"
    );
    Ok(())
}

#[test]
fn trajectory_requires_explicit_translational_command_arbitration() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let err = match SimulationKernel::run(
        mixed_chaser_trajectory_two_rpo_spec()?,
        context(&spice, &bodies),
        Some(1),
    ) {
        Ok(_) => panic!("two RPO command producers should require explicit arbitration"),
        Err(err) => err,
    };
    let msg = err.to_string();
    assert!(
        msg.contains("multiple translational command sources"),
        "unexpected error: {msg}"
    );
    assert!(
        msg.contains("rpo-a") && msg.contains("rpo-b"),
        "error should name both translational command producers: {msg}"
    );
    Ok(())
}

#[test]
fn spacecraft_sourced_rpo_consumes_target_trajectory_intervals_at_runtime() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let nominal = SimulationKernel::run(spacecraft_sourced_rpo_spec()?, ctx, Some(1))?;
    let maneuvered = SimulationKernel::run(
        spacecraft_sourced_rpo_spec_with_target_plan(target_impulse_plan())?,
        ctx,
        Some(1),
    )?;

    let target = maneuvered
        .spacecraft_by_id("target")
        .expect("target result should be present");
    let target_intervals = target.state().trajectory_intervals();
    assert_eq!(target_intervals.len(), 30);
    assert_eq!(target_intervals[0].start_time_s, 0.0);
    assert_eq!(target_intervals[0].end_time_s, RPO_CONTROL_DT_S);

    let nominal_rpo = nominal
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.component_payload::<RpoComponentRunResponse>("rpo"))
        .expect("nominal RPO output should be present");
    let maneuvered_rpo = maneuvered
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.component_payload::<RpoComponentRunResponse>("rpo"))
        .expect("maneuvered RPO output should be present");
    assert_eq!(
        maneuvered_rpo.telemetry.times_s,
        nominal_rpo.telemetry.times_s
    );

    let position_delta = maneuvered_rpo.telemetry.rel_position_lvlh_km[1]
        .iter()
        .zip(nominal_rpo.telemetry.rel_position_lvlh_km[1].iter())
        .map(|(left, right)| {
            let delta = *left - *right;
            delta * delta
        })
        .sum::<f64>()
        .sqrt();
    let velocity_delta = maneuvered_rpo.telemetry.rel_velocity_lvlh_km_s[1]
        .iter()
        .zip(nominal_rpo.telemetry.rel_velocity_lvlh_km_s[1].iter())
        .map(|(left, right)| {
            let delta = *left - *right;
            delta * delta
        })
        .sum::<f64>()
        .sqrt();

    assert!(
        position_delta > 1.0e-4 || velocity_delta > 1.0e-4,
        "RPO telemetry must reflect the maneuvered target lane; position_delta={position_delta}, velocity_delta={velocity_delta}",
    );
    Ok(())
}

/// A Terminate-policy keep-out zone LARGER than the chaser's start range
/// (0.5 km): the safety boundary step at `t_0` already violates, so the RPO
/// FSW latches its terminal outcome AT tick 0 and never publishes a command
/// sample.
fn tick_zero_terminate_rpo_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    let mut rpo_config = spacecraft_sourced_rpo_config("target", 30)?;
    rpo_config.safety = SafetyConfig {
        conditions: vec![SafetyConditionSpec::KeepOutZone {
            shape: KeepOutZoneShape::Sphere { radius_km: 1.0 },
            policy: ViolationPolicy::Terminate,
        }],
        passive_abort: None,
    };
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_components(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                vec![trajectory_component()?],
            )?,
            spacecraft_sourced_rpo_chaser_with_config("sat-rpo", rpo_config, false)?,
        ],
        propagation_options()?,
    )
}

#[test]
fn terminal_outcome_latched_at_tick_zero_completes_with_a_command_free_coast() -> LeibnizResult<()>
{
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    // K4 review finding 1: a MISSING command sample on a lane whose source
    // may stop is a legitimate "FSW stopped at the start epoch", not a
    // wiring bug — the run must complete instead of hard-erroring from the
    // dynamics lane.
    let run = SimulationKernel::run(tick_zero_terminate_rpo_spec()?, ctx, Some(1))?;
    let rpo_run = run
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");

    // The FSW never staged a command; the lane dynamics coasted the whole
    // span command-free and still published full-span truth.
    assert!(rpo_run.actuator_command_samples("rpo").is_empty());
    assert!(rpo_run.translational_command_samples("rpo").is_empty());
    assert_eq!(rpo_run.object_state_samples().len(), 31);

    let rpo = rpo_run
        .component_payload::<RpoComponentRunResponse>("rpo")
        .expect("sat-rpo should carry RPO output");
    assert_eq!(
        rpo.outcome,
        RpoRunOutcome::KozViolation {
            condition_id: "koz[0]".to_string(),
            t_violation_s: 0.0,
        }
    );
    assert_eq!(rpo.t_final_s, 0.0);
    assert_eq!(rpo.total_dv_km_s, 0.0);
    assert!(rpo.burns.is_empty());
    // Exactly one telemetry row: the terminal sample at the start epoch,
    // with zero command channels (the FSW never commanded).
    assert_eq!(rpo.telemetry.times_s, vec![0.0]);
    assert_eq!(rpo.adcs.times_s, vec![0.0]);
    assert_eq!(rpo.adcs.torque_cmd_b_nm[0], [0.0; 3]);
    // The boundary crossing at t_0 is on the safety-event record.
    assert!(
        rpo.safety_events
            .iter()
            .any(|event| event.condition_id == "koz[0]" && event.t_s == 0.0),
        "expected a koz[0] safety event at t=0, got {:?}",
        rpo.safety_events
    );
    Ok(())
}

/// K6 MILESTONE KEY TEST (frozen convention 7 — the trace is the ONLY
/// consumer surface): across a mixed orbit + ADCS + RPO run, NO component on
/// ANY lane echoes authoritative absolute state onto the
/// `Attitude`/`RelativeMotion` component-state channels, and every
/// authoritative object-state record is produced by the kernel seed
/// (`"kernel"`, the compile-time t0 commit) or the lane dynamics component
/// (`"trajectory"`) — exact string equality.
#[test]
fn trace_only_consumer_surface_carries_no_component_truth_echoes() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = SimulationKernel::run(mixed_orbit_adcs_rpo_spec()?, ctx, Some(1))?;
    assert_eq!(
        run.spacecraft()
            .iter()
            .map(|spacecraft| spacecraft.id().as_str())
            .collect::<Vec<_>>(),
        vec!["sat-orbit", "sat-adcs", "target", "sat-rpo"]
    );
    // Sanity: the FSW lanes really ran to completion — the emptiness pins
    // below must not pass vacuously on lanes whose components never ticked.
    assert!(
        run.spacecraft_by_id("sat-adcs")
            .and_then(|sat| sat.component_payload::<AocsComponentRunResponse>("adcs"))
            .is_some(),
        "the mixed fixture must produce ADCS output"
    );
    assert!(
        run.spacecraft_by_id("sat-rpo")
            .and_then(|sat| sat.component_payload::<RpoComponentRunResponse>("rpo"))
            .is_some(),
        "the mixed fixture must produce RPO output"
    );

    for lane in run.spacecraft() {
        // Every component id observable on the lane: finalize outputs, plus
        // every state-record key owner and every write provenance.
        let mut component_ids: BTreeSet<String> =
            lane.state().components().keys().cloned().collect();
        for meta in lane.state_record_index() {
            if let Some(component_id) = meta.component_id() {
                component_ids.insert(component_id.to_string());
            }
            component_ids.insert(meta.provenance().component_id.clone());
        }
        assert!(
            !component_ids.is_empty(),
            "lane {} should expose at least one component id",
            lane.id().as_str()
        );
        for component_id in &component_ids {
            for channel in [StateChannel::Attitude, StateChannel::RelativeMotion] {
                assert!(
                    lane.state()
                        .component_state_samples(channel, component_id)
                        .is_empty(),
                    "K6: lane {} component {component_id} must not echo authoritative \
                     truth as component state on {channel:?}",
                    lane.id().as_str()
                );
            }
        }
        // Single writer of truth on the trace: every object-state record's
        // producer is the kernel seed or the lane dynamics component.
        for meta in lane.state_record_index() {
            if meta.channel() == StateChannel::ObjectState && meta.quantity() == "object_state" {
                let producer = meta.provenance().component_id.as_str();
                assert!(
                    producer == "kernel" || producer == "trajectory",
                    "lane {} object-state record produced by {producer:?}; only the \
                     kernel seed or the lane dynamics component may write truth",
                    lane.id().as_str()
                );
            }
        }
    }
    Ok(())
}
