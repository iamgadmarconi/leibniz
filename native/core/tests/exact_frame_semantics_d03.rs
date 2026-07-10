use native_core::{
    dynamics::{
        dynamics::context::UnitSystem,
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{FrameAxes, InertialAxes},
        spice::SpiceBackend,
    },
    mission::{
        attitude::{AttitudeSubsystem, MassProperties},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationSpec,
    },
};

const MU_EARTH_KM3_S2: f64 = 398_600.441_8;

struct NoSpice;

impl SpiceBackend for NoSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Err(LeibnizError::runtime("SPICE is not used by this test"))
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(LeibnizError::runtime("SPICE is not used by this test"))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Err(LeibnizError::runtime("SPICE is not used by this test"))
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Err(LeibnizError::runtime("SPICE is not used by this test"))
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime("SPICE is not used by this test"))
    }
}

fn body(id: &str) -> BodyRegistryKey {
    BodyRegistryKey::new(id).expect("test body key should build")
}

fn scenario(frame: &str) -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        frame,
        Some(0.0),
        Some(body("earth")),
        vec![body("earth")],
        Vec::new(),
    )
    .expect("test scenario should build")
}

fn spacecraft() -> Spacecraft {
    Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("test physical properties should build"),
    )
    .expect("test spacecraft should build")
}

fn options() -> PropagationOptions {
    PropagationOptions::new(
        vec![0.0, 60.0],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: 60.0,
            min_step: 1.0e-9,
            max_steps: 100_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("test propagation options should build")
}

fn translational_spec(frame: &str) -> Validated<SimulationSpec> {
    let circular_speed = (MU_EARTH_KM3_S2 / 7_000.0).sqrt();
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical(frame),
        [7_000.0, 0.0, 0.0],
        [0.0, circular_speed, 0.0],
    )
    .expect("test translational state should build");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("spacecraft").expect("object id should build"),
        spacecraft(),
        state,
        LaneDynamicsSpec::scenario(),
    )
    .expect("test translational lane should build");
    SimulationSpec::new(scenario(frame), vec![object], options())
        .expect("test translational simulation should build")
}

fn context<'a>(spice: &'a NoSpice, bodies: &'a BodyRegistry) -> Context<'a> {
    Context::new(spice, bodies)
}

fn rigid_body_spec(frame: &str) -> Validated<SimulationSpec> {
    let layout =
        RigidBodyLayout::new(true, false, 0, 0).expect("test rigid-body layout should build");
    let circular_speed = (MU_EARTH_KM3_S2 / 7_000.0).sqrt();
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical(frame),
        layout,
        Some(([7_000.0, 0.0, 0.0], [0.0, circular_speed, 0.0])),
        None,
        [1.0, 0.0, 0.0, 0.0],
        [0.0; 3],
        Vec::new(),
        Vec::new(),
    )
    .expect("test rigid-body state should build");
    let mass_properties = MassProperties::new(
        [[120.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 80.0]],
        [0.0; 3],
    )
    .expect("test mass properties should build");
    let spacecraft = spacecraft()
        .with_attitude(AttitudeSubsystem::new(mass_properties))
        .expect("test attitude subsystem should build");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("spacecraft").expect("object id should build"),
        spacecraft,
        state,
        LaneDynamicsSpec::scenario(),
    )
    .expect("test rigid-body lane should build");
    SimulationSpec::new(scenario(frame), vec![object], options())
        .expect("test rigid-body simulation should build")
}

#[test]
fn eclipj2000_translational_output_retains_exact_axes_and_units() {
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = Simulation::run(
        translational_spec("ECLIPJ2000"),
        context(&spice, &bodies),
        None,
    )
    .expect("ECLIPJ2000 translational propagation should succeed");
    let trajectory = run
        .trajectory_analysis()
        .trajectory("spacecraft")
        .expect("trajectory should exist");

    assert_eq!(
        trajectory.frame().axes,
        FrameAxes::Inertial(InertialAxes::EclipJ2000)
    );
    assert_eq!(trajectory.units(), UnitSystem::DimensionalKm);
}

#[test]
fn eclipj2000_rigid_body_input_fails_before_preparation() {
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();
    let error = Simulation::validate(rigid_body_spec("ECLIPJ2000"), context(&spice, &bodies))
        .expect_err("ECLIPJ2000 rigid-body propagation must fail explicitly");

    let message = error.to_string();
    assert!(message.contains("rigid-body propagation"));
    assert!(message.contains("J2000 or ICRF"));
    assert!(message.contains("ECLIPJ2000"));
}

#[test]
fn j2000_nominal_output_keeps_j2000_axes_and_initial_state() {
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = Simulation::run(translational_spec("J2000"), context(&spice, &bodies), None)
        .expect("J2000 translational propagation should remain supported");
    let trajectory = run
        .trajectory_analysis()
        .trajectory("spacecraft")
        .expect("trajectory should exist");

    assert_eq!(
        trajectory.frame().axes,
        FrameAxes::Inertial(InertialAxes::J2000)
    );
    assert_eq!(trajectory.units(), UnitSystem::DimensionalKm);
    let circular_speed = (MU_EARTH_KM3_S2 / 7_000.0).sqrt();
    assert_eq!(
        &trajectory.states_flat()[..6],
        &[7_000.0, 0.0, 0.0, 0.0, circular_speed, 0.0]
    );
}

#[test]
fn icrf_rigid_body_input_remains_supported_as_j2000_equivalent() {
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();
    Simulation::validate(rigid_body_spec("ICRF"), context(&spice, &bodies))
        .expect("ICRF rigid-body propagation should remain supported");
}
