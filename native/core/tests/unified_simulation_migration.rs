//! K5 fixture change only: `AocsComponentRunRequest` lost its truth seeds
//! (`q0_bi`, `omega0_b_rad_s`, `wheel_momenta0_nms`) and
//! `AocsComponentRunRequest`/`AdcsSpacecraftConfig` lost `integrator` (the
//! lane truth initial state comes from the `SpacecraftState::rigid_body`
//! constructions below, truth integration from the run's
//! `PropagationOptions`), so the fixture literals simply dropped them.
//! Every pinned number is byte-for-byte unchanged.

use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, ModeTimeline,
        ModeTimelineEntry, PdGains, SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::quaternion::QUAT_IDENTITY,
    mission::{
        attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
    simulation::{
        AdcsSpacecraftConfig, LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation,
        SimulationSpec, SpacecraftComponentSpec,
    },
};

mod simulation_component_harness;
use simulation_component_harness::AocsComponentRunRequest;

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

fn earth_two_body_scenario()
-> LeibnizResult<native_core::runtime::validation::Validated<ScenarioSpec>> {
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

fn simulated_spacecraft(id: &str) -> LeibnizResult<SimulatedSpacecraft> {
    let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
    let spacecraft = Spacecraft::new(physical)?;
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [6678.0, 0.0, 0.0],
        [0.0, 7.72585, 0.0],
    )?;

    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        state,
        Vec::new(),
        LaneDynamicsSpec::scenario(),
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
                mu_km3_s2: 398600.4418,
                r0_km: [7000.0, 0.0, 0.0],
                v0_km_s: [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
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

fn adcs_attitude_subsystem() -> LeibnizResult<AttitudeSubsystem> {
    let request = adcs_request(1)?;
    let actuators = request
        .rigid_body
        .actuators
        .expect("test ADCS request should declare actuators");
    AttitudeSubsystem::new(request.rigid_body.mass_properties)
        .with_reaction_wheels(actuators.reaction_wheels)
}

fn adcs_spacecraft_config(tick_count: usize) -> LeibnizResult<AdcsSpacecraftConfig> {
    // K3: the ADCS lane truth (coupled two-body base) comes from the lane's
    // explicit `trajectory` dynamics component; the ADCS config carries FSW
    // only (no truth/torques/truth field).
    Ok(AdcsSpacecraftConfig {
        control_dt_s: 1.0,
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

fn run_unified_spec(
    spec: native_core::runtime::validation::Validated<SimulationSpec>,
) -> LeibnizResult<native_core::simulation::SimulationRun> {
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    Simulation::run(spec, ctx, None)
}

#[test]
fn public_simulation_prepare_exposes_only_schedule_metadata() -> LeibnizResult<()> {
    let spec = SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![simulated_spacecraft("sat-a")?],
        propagation_options()?,
    )?;
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();

    let prepared = Simulation::prepare(spec, Context::new(&spice, &bodies))?;

    assert_eq!(
        (prepared.time_grid_s(), prepared.spacecraft_count()),
        (&[0.0, 60.0][..], 1)
    );
    Ok(())
}

#[test]
fn public_simulation_validate_uses_executable_preparation() -> LeibnizResult<()> {
    let spec = SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![simulated_spacecraft("sat-a")?],
        propagation_options()?,
    )?;
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();

    Simulation::validate(spec, Context::new(&spice, &bodies))
}

#[test]
fn simulation_run_returns_outputs_lookup_by_spacecraft_id() -> LeibnizResult<()> {
    let spec = SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![
            simulated_spacecraft("sat-a")?,
            simulated_spacecraft("sat-b")?,
        ],
        propagation_options()?,
    )?;

    let run = run_unified_spec(spec)?;

    assert_eq!(run.time_grid_s(), &[0.0, 60.0]);
    assert_eq!(run.spacecraft().len(), 2);
    assert_eq!(
        run.spacecraft_by_id("sat-a")
            .expect("sat-a output should be keyed by id")
            .trajectory()
            .expect("sat-a should include trajectory output")
            .n_points(),
        2
    );
    assert!(run.spacecraft_by_id("missing").is_none());
    Ok(())
}

#[test]
fn mixed_propagation_and_adcs_outputs_share_one_simulation_service() -> LeibnizResult<()> {
    let spec = SimulationSpec::new(
        earth_two_body_scenario()?,
        vec![SimulatedSpacecraft::new(
            SimulatedObjectId::new("sat-adcs")?,
            {
                let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?;
                Spacecraft::new(physical)?.with_attitude(adcs_attitude_subsystem()?)?
            },
            SpacecraftState::rigid_body(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                RigidBodyLayout::new(true, false, 3, 0)?,
                Some(([6678.0, 0.0, 0.0], [0.0, 7.72585, 0.0])),
                None,
                QUAT_IDENTITY,
                [0.0; 3],
                vec![0.0; 3],
                Vec::new(),
            )?,
            vec![SpacecraftComponentSpec::adcs(
                "adcs",
                adcs_spacecraft_config(60)?.into(),
            )?],
            LaneDynamicsSpec::scenario(),
        )?],
        propagation_options()?,
    )?;

    let run = run_unified_spec(spec)?;
    let spacecraft_run = run
        .spacecraft_by_id("sat-adcs")
        .expect("sat-adcs output should be keyed by id");

    assert_eq!(
        spacecraft_run
            .trajectory()
            .expect("sat-adcs should include trajectory output")
            .n_points(),
        2
    );
    let adcs = spacecraft_run
        .adcs_component("adcs")
        .expect("mixed propagation+ADCS run should carry ADCS output");
    assert_eq!(adcs.telemetry.len(), 61);
    assert_eq!(adcs.nav.times_s.len(), 60);
    Ok(())
}
