use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, ModeTimeline,
        ModeTimelineEntry, PdGains, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::torques::TorqueModelConfig,
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{
            CaptureCriteria, GlideslopeImpulseCount, KeepOutZoneShape, PortRelativeState,
            RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig, RpoDockingConfig, RpoExitRule,
            RpoPhaseSpec, RpoRunOutcome, RpoTargetAttitudeConfig, RpoTargetAttitudeProvenance,
            SafetyConditionSpec, SafetyConfig, ScriptedAttitudeMode, TranslationalCommand,
            TranslationalGuidanceConfig, ViolationPolicy,
        },
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::quaternion::QUAT_IDENTITY,
    mission::{
        attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{
            DockingPort, FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft,
            SpacecraftState, ThrusterSpec, TimeTag,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        AdcsSpacecraftConfig, ComponentKind, LaneDynamicsSpec, RpoSpacecraftConfig,
        RpoTargetSource, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationRun,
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
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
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

fn terminal_event_propagation_options() -> LeibnizResult<PropagationOptions> {
    PropagationOptions::new(
        (0..=6).map(|index| index as f64 * 10.0).collect(),
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-11,
            atol: 1.0e-12,
            max_step: 10.0,
            min_step: 1.0e-9,
            max_steps: 100_000,
        },
        NativeEventConfig::from_parts(
            Some("plane_crossing"),
            0,
            6_995.0,
            EventOptions {
                direction: -1,
                terminal: true,
                xtol: 1.0e-10,
                gtol: 1.0e-12,
            },
        ),
        DiagnosticsOptions::default(),
    )
}

fn simulated_spacecraft(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
) -> LeibnizResult<SimulatedSpacecraft> {
    simulated_spacecraft_with_components(id, radius_km, speed_km_s, Vec::new())
}

fn simulated_spacecraft_with_components(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    components: Vec<SpacecraftComponentSpec>,
) -> LeibnizResult<SimulatedSpacecraft> {
    simulated_spacecraft_with_dynamics(
        id,
        radius_km,
        speed_km_s,
        components,
        LaneDynamicsSpec::scenario(),
    )
}

fn simulated_spacecraft_with_dynamics(
    id: &str,
    radius_km: f64,
    speed_km_s: f64,
    components: Vec<SpacecraftComponentSpec>,
    dynamics: LaneDynamicsSpec,
) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?;
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [radius_km, 0.0, 0.0],
        [0.0, speed_km_s, 0.0],
    )?;

    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        state,
        components,
        dynamics,
    )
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
        vec![SpacecraftComponentSpec::adcs(
            "adcs",
            adcs_spacecraft_config(tick_count, control_dt_s)?.into(),
        )?],
        LaneDynamicsSpec::scenario(),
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

fn terminal_and_continuing_lane_spec() -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("terminal", 7_000.0, (MU_EARTH_KM3_S2 / 7_000.0).sqrt())?,
            simulated_spacecraft("continuing", 8_000.0, (MU_EARTH_KM3_S2 / 8_000.0).sqrt())?,
        ],
        terminal_event_propagation_options()?,
    )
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

fn rpo_attitude_subsystem() -> LeibnizResult<AttitudeSubsystem> {
    attitude_subsystem_with_principal_inertia([10.0, 10.0, 8.0])
}

fn attitude_subsystem_with_principal_inertia(
    principal_inertia_kg_m2: [f64; 3],
) -> LeibnizResult<AttitudeSubsystem> {
    let mass_properties = MassProperties::new(
        [
            [principal_inertia_kg_m2[0], 0.0, 0.0],
            [0.0, principal_inertia_kg_m2[1], 0.0],
            [0.0, 0.0, principal_inertia_kg_m2[2]],
        ],
        [0.0; 3],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];

    AttitudeSubsystem::new(mass_properties).with_reaction_wheels(reaction_wheels)
}

fn target_docking_port() -> LeibnizResult<DockingPort> {
    DockingPort::new("target-port", [0.0; 3], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0])
}

fn chaser_docking_port() -> LeibnizResult<DockingPort> {
    DockingPort::new("chaser-port", [0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
}

fn rotating_rpo_target(omega_z_rad_s: f64) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )?;
    let spacecraft = Spacecraft::new(physical)?
        .with_attitude(AttitudeSubsystem::new(mass_properties))?
        .with_docking_ports(vec![target_docking_port()?])?;
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 0, 0)?,
        Some((
            [RPO_TARGET_RADIUS_KM, 0.0, 0.0],
            [0.0, (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(), 0.0],
        )),
        None,
        QUAT_IDENTITY,
        [0.0, 0.0, omega_z_rad_s],
        Vec::new(),
        Vec::new(),
    )?;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new("target")?,
        spacecraft,
        state,
        Vec::new(),
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
    )
}

fn target_attitude_capture_spec(
    scripted_override: bool,
) -> LeibnizResult<Validated<SimulationSpec>> {
    let mut config = spacecraft_sourced_rpo_config("target", 30)?;
    let RpoTargetSource::Object {
        attitude,
        docking_port_name,
        ..
    } = &mut config.target;
    *attitude = scripted_override
        .then(|| RpoTargetAttitudeConfig::Scripted(ScriptedAttitudeMode::LvlhHold));
    *docking_port_name = Some("target-port".to_string());
    config.phases = vec![RpoPhaseSpec {
        name: "port-hold".to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: [0.0, 1.0, 0.0],
            chaser_reference_b: [0.0, 0.0, 1.0],
        },
        exit: vec![RpoExitRule::ElapsedInPhase { duration_s: 60.0 }],
        max_duration_s: None,
    }];
    config.docking = Some(RpoDockingConfig {
        chaser_port: chaser_docking_port()?,
        criteria: CaptureCriteria {
            max_axial_offset_m: 1_000.0,
            max_lateral_offset_m: 1_000.0,
            min_closing_rate_m_s: -10.0,
            max_closing_rate_m_s: 10.0,
            max_misalignment_rad: 0.05,
            max_roll_error_rad: 0.5,
            max_relative_rate_rad_s: 0.05,
            hold_time_s: RPO_CONTROL_DT_S,
        },
    });
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            rotating_rpo_target(0.2)?,
            spacecraft_sourced_rpo_chaser_with_config("sat-rpo", config, false)?,
        ],
        propagation_options()?,
    )
}

/// Six orthogonal RCS thrusters mounted away from the center of mass. A live
/// command therefore carries force, torque, and mass flow, which makes the
/// terminal-command regression cover all three physical effects.
fn terminal_regression_rcs() -> LeibnizResult<PropulsionSystem> {
    let specs: [(&str, [f64; 3], [f64; 3]); 6] = [
        ("t+x", [0.0, 0.9, 0.2], [1.0, 0.0, 0.0]),
        ("t-x", [0.0, -0.9, 0.2], [-1.0, 0.0, 0.0]),
        ("t+y", [0.2, 0.0, 0.9], [0.0, 1.0, 0.0]),
        ("t-y", [0.2, 0.0, -0.9], [0.0, -1.0, 0.0]),
        ("t+z", [0.9, 0.2, 0.0], [0.0, 0.0, 1.0]),
        ("t-z", [-0.9, 0.2, 0.0], [0.0, 0.0, -1.0]),
    ];
    let thrusters = specs
        .into_iter()
        .map(|(name, position_b_m, direction_b)| {
            ThrusterSpec::new(name, position_b_m, direction_b, 10.0, 220.0)
        })
        .collect::<LeibnizResult<Vec<_>>>()?;
    PropulsionSystem::new(vec![FuelTank::new("tank", 20.0)?], thrusters, vec![0; 6])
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
    _include_trajectory: bool,
) -> LeibnizResult<SimulatedSpacecraft> {
    rpo_chaser_lane(
        id,
        vec![SpacecraftComponentSpec::rpo("rpo", config.into())?],
    )
}

/// Chaser lane builder with its required two-body dynamics.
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

    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        state,
        components,
        rpo_chaser_dynamics(),
    )
}

/// RPO chaser lane carrying live propellant mass and an off-COM RCS suite.
fn finite_burn_terminal_chaser(
    id: &str,
    config: RpoSpacecraftConfig,
) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?
        .with_attitude(attitude_subsystem_with_principal_inertia([
            1_000.0, 1_000.0, 800.0,
        ])?)?
        .with_propulsion(terminal_regression_rcs()?)?;
    let target_speed_km_s = (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt();
    let mean_motion_rad_s = target_speed_km_s / RPO_TARGET_RADIUS_KM;
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, true, 3, 0)?,
        Some((
            [RPO_TARGET_RADIUS_KM, -0.5, 0.0],
            [0.5 * mean_motion_rad_s, target_speed_km_s, 0.0],
        )),
        Some(500.0),
        QUAT_IDENTITY,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )?;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::rpo("rpo", config.into())?],
        // No environmental torque: any active torque in this fixture comes
        // from the deliberately off-COM RCS suite.
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
    )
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
                Vec::new(),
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
                Vec::new(),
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
                Vec::new(),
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
                Vec::new(),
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
                Vec::new(),
            )?,
            rpo_chaser_lane(
                "sat-rpo",
                vec![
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

fn spacecraft_sourced_rpo_spec_with_target_plan(
    target_plan: ManeuverPlan,
) -> LeibnizResult<Validated<SimulationSpec>> {
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft_with_dynamics(
                "target",
                RPO_TARGET_RADIUS_KM,
                (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(),
                Vec::new(),
                LaneDynamicsSpec::scenario().with_maneuver_plan(target_plan),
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
                Vec::new(),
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
        latest_object_state_meta.provenance().component_id.as_ref(),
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
        .rpo_component("rpo")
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
fn component_specs_expose_closed_command_capabilities() -> LeibnizResult<()> {
    let adcs = SpacecraftComponentSpec::adcs("adcs", adcs_spacecraft_config(2, 1.0)?.into())?;
    let rpo =
        SpacecraftComponentSpec::rpo("rpo", spacecraft_sourced_rpo_config("target", 2)?.into())?;

    // ADCS and RPO are the exhaustive public FSW component strategies; lane
    // truth is authored only through the required dynamics spec.
    assert_eq!(adcs.kind(), ComponentKind::Adcs);
    assert_eq!(rpo.kind(), ComponentKind::Rpo);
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

    let sequential = Simulation::run(independent_spacecraft_spec()?, ctx.clone(), Some(1))?;
    let default_parallel = Simulation::run(independent_spacecraft_spec()?, ctx, None)?;

    assert_ordered_ids_and_trajectories_match(&sequential, &default_parallel);
    Ok(())
}

#[test]
fn terminal_lane_ends_at_exact_event_without_post_event_samples() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = Simulation::run(
        terminal_and_continuing_lane_spec()?,
        context(&spice, &bodies),
        Some(2),
    )?;

    let terminal = run
        .spacecraft_by_id("terminal")
        .expect("terminal lane should be present");
    let event = terminal
        .event()
        .expect("terminal lane should locate its configured event");
    let event_time_s = event.time;
    let valid_until_s = terminal
        .valid_until_s()
        .expect("terminal lane should expose its validity boundary");
    assert_eq!(
        valid_until_s.to_bits(),
        event_time_s.to_bits(),
        "lane validity must use the exact refined event epoch"
    );
    assert!(
        (30.0..40.0).contains(&event_time_s),
        "fixture event should occur inside a shared-grid interval, got {event_time_s} s"
    );

    let samples = terminal.object_state_samples();
    let final_sample = samples
        .last()
        .expect("terminal lane should retain its exact event sample");
    assert_eq!(
        final_sample.time_s.to_bits(),
        event_time_s.to_bits(),
        "the final authoritative sample must sit exactly at the event epoch"
    );
    assert_eq!(
        final_sample.state.to_state_vector(),
        event.state,
        "the final authoritative state must be the unmodified refined event state"
    );
    assert!(
        samples.iter().all(|sample| sample.time_s <= event_time_s),
        "a terminal lane must not materialize frozen samples after its event"
    );
    let trajectory = terminal
        .trajectory()
        .expect("terminal lane should publish a trajectory");
    let trajectory_end_s = trajectory
        .times()
        .last()
        .copied()
        .expect("terminal trajectory should contain the event sample");
    assert_eq!(
        trajectory_end_s.to_bits(),
        event_time_s.to_bits(),
        "the dense trajectory must end at the same exact event epoch"
    );
    assert_eq!(
        trajectory.state_at_index(trajectory.n_points() - 1)?,
        event.state,
        "the dense trajectory endpoint must preserve the refined event state"
    );
    Ok(())
}

#[test]
fn continuing_lane_retains_full_run_grid_when_peer_terminates() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = Simulation::run(
        terminal_and_continuing_lane_spec()?,
        context(&spice, &bodies),
        Some(2),
    )?;
    let expected_grid = [0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
    assert_eq!(run.time_grid_s(), expected_grid);

    let continuing = run
        .spacecraft_by_id("continuing")
        .expect("continuing lane should be present");
    assert!(
        continuing.event().is_none(),
        "the peer fixture must not cross the terminal event surface"
    );
    assert_eq!(continuing.valid_until_s(), Some(60.0));
    assert_eq!(
        continuing
            .object_state_samples()
            .iter()
            .map(|sample| sample.time_s)
            .collect::<Vec<_>>(),
        expected_grid,
        "one lane's terminal event must not truncate a peer's shared schedule"
    );
    assert_eq!(
        continuing
            .trajectory()
            .and_then(|trajectory| trajectory.times().last().copied()),
        Some(60.0),
        "the continuing peer's dense trajectory must reach the run boundary"
    );
    Ok(())
}

#[test]
fn run_with_parallelism_rejects_zero_max_threads() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let result = Simulation::run(independent_spacecraft_spec()?, ctx, Some(0));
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

    let result = Simulation::run(mismatched_adcs_span_spec()?, ctx, Some(1));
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

    let result = Simulation::run(mismatched_component_control_grid_spec()?, ctx, Some(1));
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
fn run_with_parallelism_returns_one_unified_result_for_mixed_orbit_and_adcs() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = Simulation::run(mixed_orbit_adcs_spec()?, ctx, Some(1))?;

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
        .adcs_component("adcs")
        .expect("mixed orbit+ADCS spacecraft should carry ADCS output");
    assert_eq!(adcs.telemetry.len(), 61);
    assert_eq!(adcs.nav.times_s.len(), 60);
    let adcs_commands = adcs_run.actuator_command_samples("adcs");
    assert_eq!(adcs_commands.len(), 61);
    assert_eq!(adcs_commands[0].component_id.as_str(), "adcs");
    assert_eq!(adcs_commands[0].sample_index, 0);
    assert_eq!(adcs_commands[0].time_s, 0.0);
    assert_eq!(
        adcs_commands[0]
            .state
            .active()
            .expect("ADCS tick command should be active")
            .wheel_torques_nm
            .len(),
        3
    );
    assert_eq!(
        adcs_run
            .latest_actuator_command_sample("adcs")
            .expect("latest ADCS actuator command should be present")
            .time_s,
        60.0
    );
    assert!(
        adcs_commands
            .last()
            .expect("terminal ADCS command state should be present")
            .state
            .is_ceased()
    );
    let adcs_command_records = adcs_run
        .component_record_history(StateChannel::Actuation, "adcs", "actuator_command")
        .expect("ADCS actuator commands should be in the generic state store");
    assert_eq!(adcs_command_records.len(), 61);
    assert_eq!(
        adcs_command_records[0].provenance().component_id.as_ref(),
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

    let run = Simulation::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
    let sat = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    let commands = sat.actuator_command_samples("adcs");
    assert_eq!(commands.len(), 61);
    assert!(
        commands
            .last()
            .expect("terminal ADCS command state should be present")
            .state
            .is_ceased()
    );
    let first_command = &commands[0];
    assert_eq!(first_command.sample_index, 0);
    assert_eq!(first_command.time_s, 0.0);
    let first_active_command = first_command
        .state
        .active()
        .expect("first ADCS command should be active");
    assert!(
        first_active_command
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
        .zip(&first_active_command.wheel_torques_nm)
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

    let run = Simulation::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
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

    let final_object_state = object_state_samples[60].state.to_state_vector();
    let adcs = sat
        .adcs_component("adcs")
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

    let run = Simulation::run(commanded_adcs_trajectory_spec()?, ctx, Some(1))?;
    let sat = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs result should be addressable by id");
    let object_state_samples = sat.object_state_samples();
    let adcs = sat
        .adcs_component("adcs")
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

    let sequential = Simulation::run(mixed_orbit_rpo_spec()?, ctx.clone(), Some(1))?;
    let default_parallel = Simulation::run(mixed_orbit_rpo_spec()?, ctx, None)?;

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
    // Every object-state record is provenanced to the synthesized dynamics
    // component; the RPO component never writes ObjectState (K4 single-truth).
    // The t0 record is distinguished by its kernel-seed stage and absent tick,
    // not by pretending that the kernel is the domain producer.
    for meta in rpo_run
        .state_record_index()
        .into_iter()
        .filter(|meta| meta.channel() == StateChannel::ObjectState)
    {
        assert_eq!(
            meta.provenance().component_id.as_ref(),
            "trajectory",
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
        .rpo_component("rpo")
        .expect("mixed orbit+RPO spacecraft should carry RPO output");
    assert_eq!(rpo.seed, RPO_SEED);
    assert_eq!(rpo.outcome, RpoRunOutcome::SpanComplete);
    assert_eq!(rpo.telemetry.len(), 31);
    assert_eq!(rpo.telemetry.times_s.first().copied(), Some(0.0));
    assert_eq!(rpo.telemetry.times_s.last().copied(), Some(60.0));
    let rpo_translational_commands = rpo_run.translational_command_samples("rpo");
    assert_eq!(rpo_translational_commands.len(), 31);
    assert_eq!(rpo_translational_commands[0].component_id.as_str(), "rpo");
    assert_eq!(rpo_translational_commands[0].sample_index, 0);
    assert_eq!(rpo_translational_commands[0].time_s, 0.0);
    assert!(matches!(
        rpo_translational_commands[0]
            .state
            .active()
            .map(|payload| payload.command),
        Some(
            TranslationalCommand::Coast
                | TranslationalCommand::Impulse { .. }
                | TranslationalCommand::VelocitySetpoint { .. }
        )
    ));
    let rpo_actuator_commands = rpo_run.actuator_command_samples("rpo");
    assert_eq!(rpo_actuator_commands.len(), 31);
    assert_eq!(rpo_actuator_commands[0].component_id.as_str(), "rpo");
    assert_eq!(rpo_actuator_commands[0].sample_index, 0);
    assert_eq!(rpo_actuator_commands[0].time_s, 0.0);
    assert_eq!(
        rpo_actuator_commands[0]
            .state
            .active()
            .expect("RPO tick command should be active")
            .wheel_torques_nm
            .len(),
        3
    );
    assert_eq!(
        rpo_run
            .latest_translational_command_sample("rpo")
            .expect("latest RPO translational command should be present")
            .time_s,
        60.0
    );
    assert!(
        rpo_translational_commands
            .last()
            .expect("terminal RPO translational command state should be present")
            .state
            .is_ceased()
    );
    assert!(
        rpo_actuator_commands
            .last()
            .expect("terminal RPO actuator command state should be present")
            .state
            .is_ceased()
    );
    let rpo_actuator_records = rpo_run
        .component_record_history(StateChannel::Actuation, "rpo", "actuator_command")
        .expect("RPO actuator commands should be in the generic state store");
    assert_eq!(rpo_actuator_records.len(), 31);
    assert_eq!(
        rpo_actuator_records[0].provenance().component_id.as_ref(),
        "rpo"
    );
    assert_eq!(
        rpo_actuator_records[0].provenance().phase,
        native_core::simulation::SimulationPhase::Guidance
    );
    assert_eq!(rpo_actuator_records[0].provenance().tick_index, Some(0));

    let parallel_rpo = default_parallel
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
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

    let run = Simulation::run(spacecraft_sourced_rpo_spec()?, ctx, Some(1))?;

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
        .rpo_component("rpo")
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

    Ok(())
}

#[test]
fn mixed_rpo_uses_authoritative_object_state_without_private_truth_propagation() -> LeibnizResult<()>
{
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = Simulation::run(mixed_chaser_trajectory_rpo_spec()?, ctx, Some(1))?;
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

    // K6: the final chaser truth-state payload field was deleted; the
    // terminal truth is pinned on the kernel object-state trace instead.
    assert_rpo_terminal_truth_on_kernel_trace(rpo_run, 30);

    Ok(())
}

#[test]
fn mixed_rpo_impulsive_commands_are_realized_by_trajectory_lane() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let impulsive = Simulation::run(
        mixed_chaser_trajectory_rpo_impulsive_spec()?,
        context(&spice, &bodies),
        Some(1),
    )?;
    let coast = Simulation::run(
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
        .find_map(|sample| {
            sample
                .state
                .active()
                .and_then(|payload| payload.resolved_delta_v_inertial_km_s)
        })
        .expect("impulsive RPO should publish at least one resolved inertial delta-v");
    assert!(
        norm3(resolved_delta_v) > 1.0e-12,
        "resolved impulse should be non-zero, got {resolved_delta_v:?}"
    );

    let rpo = impulsive_run
        .rpo_component("rpo")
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
    let err = match Simulation::run(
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

    let nominal = Simulation::run(spacecraft_sourced_rpo_spec()?, ctx.clone(), Some(1))?;
    let maneuvered = Simulation::run(
        spacecraft_sourced_rpo_spec_with_target_plan(target_impulse_plan())?,
        ctx,
        Some(1),
    )?;

    let target = maneuvered
        .spacecraft_by_id("target")
        .expect("target result should be present");
    let target_samples = target.object_state_samples();
    assert_eq!(target_samples.len(), 31);
    assert_eq!(target_samples[0].time_s, 0.0);
    assert_eq!(target_samples[1].time_s, RPO_CONTROL_DT_S);

    let nominal_rpo = nominal
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
        .expect("nominal RPO output should be present");
    let maneuvered_rpo = maneuvered
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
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

#[test]
fn rpo_reads_live_rotating_target_attitude_and_rate_from_target_lane() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let live = Simulation::run(
        target_attitude_capture_spec(false)?,
        context(&spice, &bodies),
        Some(1),
    )?;

    let target_sample = &live
        .spacecraft_by_id("target")
        .expect("target lane should be present")
        .object_state_samples()[1];
    let chaser_sample = &live
        .spacecraft_by_id("sat-rpo")
        .expect("chaser lane should be present")
        .object_state_samples()[1];
    let (target_r, target_v) = target_sample.state.translational_components()?;
    let (chaser_r, chaser_v) = chaser_sample.state.translational_components()?;
    let target_q = target_sample
        .state
        .attitude()
        .expect("rotating target truth carries attitude");
    let target_w = target_sample
        .state
        .angular_rate()
        .expect("rotating target truth carries angular rate");
    let chaser_q = chaser_sample
        .state
        .attitude()
        .expect("RPO chaser truth carries attitude");
    let chaser_w = chaser_sample
        .state
        .angular_rate()
        .expect("RPO chaser truth carries angular rate");
    let expected_port = PortRelativeState::compute(
        target_r,
        target_v,
        chaser_r,
        chaser_v,
        target_q,
        target_w,
        chaser_q,
        chaser_w,
        &chaser_docking_port()?,
        &target_docking_port()?,
    )?;

    let live_rpo = live
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
        .expect("live RPO output should be present");
    assert_eq!(
        live_rpo.target_attitude_provenance,
        RpoTargetAttitudeProvenance::AuthoritativeObjectState {
            object_id: "target".to_string(),
        }
    );
    assert_eq!(
        live_rpo.telemetry.port_misalignment_rad[1].to_bits(),
        expected_port.misalignment_rad.to_bits(),
        "RPO port geometry must use the target lane's authoritative quaternion",
    );
    assert_eq!(
        norm3(target_w).to_bits(),
        0.2_f64.to_bits(),
        "the target lane's authoritative angular rate must survive into the sampled truth",
    );
    assert!(
        !matches!(live_rpo.outcome, RpoRunOutcome::Captured { .. }),
        "the live 0.2 rad/s target violates the capture relative-rate limit",
    );

    let scripted = Simulation::run(
        target_attitude_capture_spec(true)?,
        context(&spice, &bodies),
        Some(1),
    )?;
    let scripted_rpo = scripted
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
        .expect("scripted RPO output should be present");
    assert!(
        live_rpo.telemetry.port_misalignment_rad[1]
            > scripted_rpo.telemetry.port_misalignment_rad[1] + 0.1,
        "the rotating target truth must materially change docking-port pose",
    );
    assert_eq!(
        scripted_rpo.outcome,
        RpoRunOutcome::Captured {
            t_capture_s: RPO_CONTROL_DT_S,
        },
        "the explicit LVLH override should satisfy the same capture geometry",
    );
    Ok(())
}

#[test]
fn scripted_target_attitude_override_records_explicit_provenance() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let sequential = Simulation::run(
        target_attitude_capture_spec(true)?,
        context(&spice, &bodies),
        Some(1),
    )?;
    let parallel = Simulation::run(
        target_attitude_capture_spec(true)?,
        context(&spice, &bodies),
        Some(2),
    )?;
    assert_ordered_ids_and_trajectories_match(&sequential, &parallel);

    let sequential_rpo = sequential
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
        .expect("sequential RPO output should be present");
    let parallel_rpo = parallel
        .spacecraft_by_id("sat-rpo")
        .and_then(|spacecraft| spacecraft.rpo_component("rpo"))
        .expect("parallel RPO output should be present");
    let expected = RpoTargetAttitudeProvenance::ScriptedOverride {
        object_id: "target".to_string(),
        mode: "lvlh_hold".to_string(),
    };
    assert_eq!(sequential_rpo.target_attitude_provenance, expected);
    assert_eq!(
        parallel_rpo.target_attitude_provenance,
        sequential_rpo.target_attitude_provenance,
    );
    assert_eq!(parallel_rpo.telemetry, sequential_rpo.telemetry);
    assert_eq!(parallel_rpo.outcome, sequential_rpo.outcome);
    Ok(())
}

#[test]
fn rpo_missing_target_is_a_compile_error() -> LeibnizResult<()> {
    let spec = SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![spacecraft_sourced_rpo_chaser(
            "sat-rpo",
            "missing-target",
            30,
        )?],
        propagation_options()?,
    )?;
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let error = Simulation::prepare(spec, context(&spice, &bodies))
        .err()
        .expect("a missing RPO target must fail compilation");
    let message = error.to_string();
    assert!(message.contains("target object 'missing-target'"));
    assert!(message.contains("was not found in the simulation spec"));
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
                Vec::new(),
            )?,
            spacecraft_sourced_rpo_chaser_with_config("sat-rpo", rpo_config, false)?,
        ],
        propagation_options()?,
    )
}

/// Terminal paths exercised while the same long finite RCS burn is active.
/// Each path makes the RPO component complete early, so the scheduler must
/// cease the command before trajectory integrates that tick.
#[derive(Debug, Clone, Copy)]
enum FiniteBurnTerminalCase {
    Capture,
    SafetyStop,
    BudgetExhaustion,
    SequenceComplete,
    PhaseTimeout,
}

impl FiniteBurnTerminalCase {
    const ALL: [Self; 5] = [
        Self::Capture,
        Self::SafetyStop,
        Self::BudgetExhaustion,
        Self::SequenceComplete,
        Self::PhaseTimeout,
    ];

    const fn name(self) -> &'static str {
        match self {
            Self::Capture => "capture",
            Self::SafetyStop => "safety stop",
            Self::BudgetExhaustion => "delta-v budget exhaustion",
            Self::SequenceComplete => "sequence completion",
            Self::PhaseTimeout => "phase-timeout abort",
        }
    }
}

fn finite_burn_terminal_target() -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?.with_docking_ports(vec![target_docking_port()?])?;
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [RPO_TARGET_RADIUS_KM, 0.0, 0.0],
        [0.0, (MU_EARTH_KM3_S2 / RPO_TARGET_RADIUS_KM).sqrt(), 0.0],
    )?;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new("target")?,
        spacecraft,
        state,
        Vec::new(),
        LaneDynamicsSpec::scenario(),
    )
}

fn nonzero_finite_burn_terminal_spec(
    terminal_case: FiniteBurnTerminalCase,
) -> LeibnizResult<Validated<SimulationSpec>> {
    let mut rpo_config = spacecraft_sourced_rpo_config("target", 30)?;
    rpo_config.phases = vec![RpoPhaseSpec {
        name: "terminal-finite-burn".to_string(),
        translational: TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: [0.0, -0.1, 0.0],
            rho_dot_0_km_s: -1.0e-3,
            rho_dot_t_km_s: -2.0e-4,
            impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
        },
        attitude: GuidanceModeConfig::LvlhHold,
        exit: Vec::new(),
        max_duration_s: None,
    }];
    rpo_config.burn_model = RpoBurnModelConfig::RcsFinite {
        max_burn_ticks: 10_000,
        direction_tolerance_rad: 0.5,
    };
    match terminal_case {
        FiniteBurnTerminalCase::Capture => {
            let RpoTargetSource::Object {
                docking_port_name, ..
            } = &mut rpo_config.target;
            *docking_port_name = Some("target-port".to_string());
            rpo_config.docking = Some(RpoDockingConfig {
                chaser_port: chaser_docking_port()?,
                criteria: CaptureCriteria {
                    max_axial_offset_m: 1_000.0,
                    max_lateral_offset_m: 1_000.0,
                    min_closing_rate_m_s: -10.0,
                    max_closing_rate_m_s: 10.0,
                    max_misalignment_rad: 0.05,
                    max_roll_error_rad: 0.5,
                    max_relative_rate_rad_s: 0.05,
                    hold_time_s: RPO_CONTROL_DT_S,
                },
            });
        }
        FiniteBurnTerminalCase::SafetyStop => {
            // The t=0 relative range-rate is exactly zero. The nonzero
            // finite burn then crosses this small closing-rate envelope
            // inside the first integration interval, so the next scheduler
            // tick must cease the still-live command before integrating.
            rpo_config.safety = SafetyConfig {
                conditions: vec![SafetyConditionSpec::ClosingRateEnvelope {
                    knots: vec![(0.1, 1.0e-5), (1.0, 1.0e-5)],
                    policy: ViolationPolicy::Terminate,
                }],
                passive_abort: None,
            };
        }
        FiniteBurnTerminalCase::BudgetExhaustion => {
            rpo_config.abort.dv_budget_km_s = Some(1.0e-10);
        }
        FiniteBurnTerminalCase::SequenceComplete => {
            rpo_config.phases[0].exit = vec![RpoExitRule::ElapsedInPhase { duration_s: 2.0 }];
        }
        FiniteBurnTerminalCase::PhaseTimeout => {
            rpo_config.phases[0].max_duration_s = Some(4.0);
        }
    }
    SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            finite_burn_terminal_target()?,
            finite_burn_terminal_chaser("sat-rpo", rpo_config)?,
        ],
        propagation_options()?,
    )
}

fn assert_finite_burn_terminal_case(
    terminal_case: FiniteBurnTerminalCase,
    spice: &NoOpSpice,
    bodies: &BodyRegistry,
) -> LeibnizResult<()> {
    let sequential = Simulation::run(
        nonzero_finite_burn_terminal_spec(terminal_case)?,
        context(spice, bodies),
        Some(1),
    )?;
    let parallel = Simulation::run(
        nonzero_finite_burn_terminal_spec(terminal_case)?,
        context(spice, bodies),
        Some(2),
    )?;
    assert_ordered_ids_and_trajectories_match(&sequential, &parallel);

    let sequential_chaser = sequential
        .spacecraft_by_id("sat-rpo")
        .expect("finite-burn chaser result should be present");
    let parallel_chaser = parallel
        .spacecraft_by_id("sat-rpo")
        .expect("parallel finite-burn chaser result should be present");
    let sequential_commands = sequential_chaser.actuator_command_samples("rpo");
    let parallel_commands = parallel_chaser.actuator_command_samples("rpo");
    assert_eq!(
        sequential_commands.len(),
        parallel_commands.len(),
        "{} command count must be deterministic",
        terminal_case.name(),
    );
    for (left, right) in sequential_commands.iter().zip(parallel_commands) {
        assert_eq!(left.sample_index, right.sample_index);
        assert_eq!(left.time_s.to_bits(), right.time_s.to_bits());
        assert_eq!(left.state, right.state);
    }

    let sequential_translational = sequential_chaser.translational_command_samples("rpo");
    let parallel_translational = parallel_chaser.translational_command_samples("rpo");
    assert_eq!(sequential_translational.len(), parallel_translational.len(),);
    for (left, right) in sequential_translational.iter().zip(parallel_translational) {
        assert_eq!(left.sample_index, right.sample_index);
        assert_eq!(left.time_s.to_bits(), right.time_s.to_bits());
        assert_eq!(left.state, right.state);
    }

    let commands = sequential_commands;
    let first_active_index = commands
        .iter()
        .position(|sample| {
            sample
                .state
                .active()
                .is_some_and(|command| command.rcs_throttles.iter().any(|throttle| *throttle > 0.0))
        })
        .unwrap_or_else(|| {
            panic!(
                "{} fixture must issue a nonzero finite-burn command",
                terminal_case.name(),
            )
        });
    let ceased_indices = commands
        .iter()
        .enumerate()
        .filter_map(|(index, sample)| sample.state.is_ceased().then_some(index))
        .collect::<Vec<_>>();
    assert_eq!(
        ceased_indices.len(),
        1,
        "{} must publish exactly one explicit cessation",
        terminal_case.name(),
    );
    let ceased_index = ceased_indices[0];
    assert!(
        ceased_index > first_active_index,
        "{} must become terminal only after a live burn",
        terminal_case.name(),
    );
    assert_eq!(
        ceased_index + 1,
        commands.len(),
        "{} component must not retick after cessation",
        terminal_case.name(),
    );
    let ceased = commands[ceased_index];
    let final_translational = sequential_translational
        .last()
        .expect("finite-burn RPO must publish translational command state");
    assert!(final_translational.state.is_ceased());
    assert_eq!(
        final_translational.time_s.to_bits(),
        ceased.time_s.to_bits(),
        "both command ports must cease at the same scheduler boundary",
    );

    let propulsion = terminal_regression_rcs()?;
    let active_command = commands[first_active_index]
        .state
        .active()
        .expect("the selected command must be active");
    assert!(
        norm3(propulsion.total_force_b(&active_command.rcs_throttles)?) > 0.0,
        "{} fixture must exert nonzero pre-terminal force",
        terminal_case.name(),
    );
    assert!(
        norm3(propulsion.total_torque_b(&active_command.rcs_throttles)?) > 0.0,
        "{} fixture must exert nonzero pre-terminal torque",
        terminal_case.name(),
    );
    assert!(
        propulsion.total_mass_flow(&active_command.rcs_throttles)? > 0.0,
        "{} fixture must have nonzero pre-terminal mass flow",
        terminal_case.name(),
    );

    // `Ceased` is consumed by trajectory as no held actuator command. Map
    // that explicit state through the same propulsion oracle used by the
    // coupled dynamics and pin every physical RCS input to exact zero.
    let ceased_throttles = ceased.state.active().map_or_else(
        || vec![0.0; propulsion.thrusters().len()],
        |command| command.rcs_throttles.clone(),
    );
    assert!(
        ceased_throttles
            .iter()
            .all(|throttle| throttle.to_bits() == 0.0_f64.to_bits()),
        "{} post-terminal throttles must be exactly zero",
        terminal_case.name(),
    );
    assert_eq!(propulsion.total_force_b(&ceased_throttles)?, [0.0; 3]);
    assert_eq!(propulsion.total_torque_b(&ceased_throttles)?, [0.0; 3]);
    assert_eq!(
        propulsion.total_mass_flow(&ceased_throttles)?.to_bits(),
        0.0_f64.to_bits(),
    );

    let states = sequential_chaser.object_state_samples();
    let ceased_state_index = states
        .iter()
        .position(|sample| sample.time_s.to_bits() == ceased.time_s.to_bits())
        .expect("truth sample must exist at the cessation boundary");
    let initial_mass = states[0]
        .state
        .mass_kg()
        .expect("finite-burn fixture carries mass state");
    let ceased_mass = states[ceased_state_index]
        .state
        .mass_kg()
        .expect("cessation boundary carries mass state");
    assert!(
        ceased_mass < initial_mass,
        "{} pre-terminal burn must consume propellant",
        terminal_case.name(),
    );
    assert!(
        states.len() > ceased_state_index + 1,
        "{} must have a subsequent integration interval after cessation",
        terminal_case.name(),
    );
    for sample in &states[ceased_state_index + 1..] {
        assert_eq!(
            sample
                .state
                .mass_kg()
                .expect("post-terminal truth carries mass state")
                .to_bits(),
            ceased_mass.to_bits(),
            "{} Ceased must remove mass flow before every later integration",
            terminal_case.name(),
        );
    }

    let sequential_rpo = sequential_chaser
        .rpo_component("rpo")
        .expect("finite-burn chaser should carry RPO output");
    let parallel_rpo = parallel_chaser
        .rpo_component("rpo")
        .expect("parallel finite-burn chaser should carry RPO output");
    assert_eq!(parallel_rpo.outcome, sequential_rpo.outcome);
    assert_eq!(parallel_rpo.telemetry, sequential_rpo.telemetry);
    assert_eq!(
        parallel_rpo.total_dv_km_s.to_bits(),
        sequential_rpo.total_dv_km_s.to_bits(),
    );
    assert_eq!(
        parallel_rpo.t_final_s.to_bits(),
        sequential_rpo.t_final_s.to_bits(),
    );

    match (terminal_case, &sequential_rpo.outcome) {
        (FiniteBurnTerminalCase::Capture, RpoRunOutcome::Captured { t_capture_s }) => {
            assert_eq!(t_capture_s.to_bits(), ceased.time_s.to_bits());
        }
        (
            FiniteBurnTerminalCase::SafetyStop,
            RpoRunOutcome::KozViolation {
                condition_id,
                t_violation_s,
            },
        ) => {
            assert_eq!(condition_id, "closing_rate[0]");
            assert!(*t_violation_s > 0.0);
            assert!(*t_violation_s < ceased.time_s);
        }
        (FiniteBurnTerminalCase::BudgetExhaustion, RpoRunOutcome::Aborted { reason }) => {
            assert!(
                reason.contains("delta-v budget"),
                "unexpected reason: {reason}"
            );
        }
        (FiniteBurnTerminalCase::SequenceComplete, RpoRunOutcome::SequenceComplete) => {}
        (FiniteBurnTerminalCase::PhaseTimeout, RpoRunOutcome::Aborted { reason }) => {
            assert!(
                reason.contains("exceeded its max_duration_s"),
                "unexpected reason: {reason}",
            );
        }
        (_, outcome) => panic!(
            "{} fixture produced unexpected outcome {outcome:?}",
            terminal_case.name(),
        ),
    }
    assert_eq!(
        sequential_rpo
            .telemetry
            .times_s
            .last()
            .expect("terminal telemetry row must exist")
            .to_bits(),
        sequential_rpo.t_final_s.to_bits(),
        "{} must not record an RPO tick after completion",
        terminal_case.name(),
    );
    let terminal_adcs_index = sequential_rpo.adcs.times_s.len() - 1;
    assert_eq!(
        sequential_rpo.adcs.torque_cmd_b_nm[terminal_adcs_index],
        [0.0; 3],
        "{} terminal component telemetry must agree with authoritative Ceased command state",
        terminal_case.name(),
    );
    assert_eq!(
        sequential_rpo.adcs.torque_achieved_b_nm[terminal_adcs_index],
        [0.0; 3],
        "{} terminal achieved torque must be zero after command cessation",
        terminal_case.name(),
    );
    let terminal_wheel_start = terminal_adcs_index * sequential_rpo.adcs.wheel_count;
    assert!(
        sequential_rpo.adcs.wheel_torque_nm
            [terminal_wheel_start..terminal_wheel_start + sequential_rpo.adcs.wheel_count]
            .iter()
            .all(|torque| torque.to_bits() == 0.0_f64.to_bits()),
        "{} terminal wheel telemetry must be ceased",
        terminal_case.name(),
    );
    if let Some(terminal_dipole) = sequential_rpo.adcs.mtq_dipole_cmd_b_a_m2.last() {
        assert_eq!(
            *terminal_dipole,
            [0.0; 3],
            "{} terminal MTQ telemetry must be ceased",
            terminal_case.name(),
        );
    }
    Ok(())
}

#[test]
fn terminal_outcome_latched_at_tick_zero_completes_with_a_command_free_coast() -> LeibnizResult<()>
{
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    // A tick-zero terminal outcome is represented explicitly on both command
    // ports. The dynamics lane must consume `Ceased` before its Integrate
    // phase instead of inferring lifecycle from a missing sample.
    let run = Simulation::run(tick_zero_terminate_rpo_spec()?, ctx, Some(1))?;
    let rpo_run = run
        .spacecraft_by_id("sat-rpo")
        .expect("sat-rpo result should be addressable by id");

    // The FSW never staged an active command. The scheduler staged one
    // explicit cessation for each declared command port, and the lane
    // dynamics coasted the whole span command-free.
    let actuator_commands = rpo_run.actuator_command_samples("rpo");
    assert_eq!(actuator_commands.len(), 1);
    assert_eq!(actuator_commands[0].sample_index, 0);
    assert_eq!(actuator_commands[0].time_s, 0.0);
    assert!(actuator_commands[0].state.is_ceased());
    let translational_commands = rpo_run.translational_command_samples("rpo");
    assert_eq!(translational_commands.len(), 1);
    assert_eq!(translational_commands[0].sample_index, 0);
    assert_eq!(translational_commands[0].time_s, 0.0);
    assert!(translational_commands[0].state.is_ceased());
    assert_eq!(rpo_run.object_state_samples().len(), 31);

    let rpo = rpo_run
        .rpo_component("rpo")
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

#[test]
fn nonzero_finite_burn_ceases_force_torque_and_mass_flow_for_every_terminal_outcome()
-> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    for terminal_case in FiniteBurnTerminalCase::ALL {
        assert_finite_burn_terminal_case(terminal_case, &spice, &bodies)?;
    }
    Ok(())
}

/// K6 MILESTONE KEY TEST (frozen convention 7): across a mixed orbit + ADCS +
/// RPO run, every authoritative object-state record is attributed to the lane
/// dynamics component (`"trajectory"`) — including the compile-time t0
/// kernel-seed lifecycle stage — with exact string equality.
#[test]
fn authoritative_object_state_has_one_executable_writer_per_lane() -> LeibnizResult<()> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = context(&spice, &bodies);

    let run = Simulation::run(mixed_orbit_adcs_rpo_spec()?, ctx, Some(1))?;
    assert_eq!(
        run.spacecraft()
            .iter()
            .map(|spacecraft| spacecraft.id().as_str())
            .collect::<Vec<_>>(),
        vec!["sat-orbit", "sat-adcs", "target", "sat-rpo"]
    );
    // Sanity: the FSW lanes really ran to completion.
    assert!(
        run.spacecraft_by_id("sat-adcs")
            .and_then(|sat| sat.adcs_component("adcs"))
            .is_some(),
        "the mixed fixture must produce ADCS output"
    );
    assert!(
        run.spacecraft_by_id("sat-rpo")
            .and_then(|sat| sat.rpo_component("rpo"))
            .is_some(),
        "the mixed fixture must produce RPO output"
    );

    for lane in run.spacecraft() {
        // Every object-state record's producer is the lane dynamics component.
        // KernelSeed is a lifecycle stage, not an invented producer identity.
        for meta in lane.state_record_index() {
            if meta.channel() == StateChannel::ObjectState && meta.quantity() == "object_state" {
                let producer: &str = meta.provenance().component_id.as_ref();
                assert!(
                    producer == "trajectory",
                    "lane {} object-state record produced by {producer:?}; only the \
                     lane dynamics component may own truth",
                    lane.id().as_str()
                );
            }
        }
    }
    Ok(())
}
