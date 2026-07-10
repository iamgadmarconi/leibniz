//! Shared utilities for leibniz Rust examples.
//!
//! Provides a [`NullSpice`] backend so that examples can construct a
//! [`Context`](native_core::runtime::context::Context) without loading real
//! SPICE kernels.  This is sufficient for analytical dynamics (two-body, CR3BP)
//! and any computation that does not query planetary ephemerides.

use native_core::{
    adcs::{
        AocsComponentRunResponse, AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig,
        EstimatorConfig, ModeTimeline, MomentumManagerConfig, SensorSuiteSpec, SlewConfig,
        WheelAllocatorConfig,
    },
    dynamics::{
        attitude::RigidBodySpec,
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::spice::SpiceBackend,
    mission::{
        attitude::AttitudeSubsystem,
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
    simulation::{
        AdcsComponentConfig, AdcsSpacecraftConfig, LaneDynamicsSpec, SimulatedObjectId,
        SimulatedSpacecraft, Simulation, SimulationRun, SimulationSpec, SpacecraftComponentSpec,
    },
};

/// Example-side ADCS fixture. Production execution is always lowered through
/// the unified [`AdcsSpacecraftConfig`] surface.
#[derive(Debug, Clone)]
pub struct AocsComponentRunRequest {
    pub rigid_body: RigidBodySpec,
    pub t_start_s: f64,
    pub control_dt_s: f64,
    pub tick_count: usize,
    pub estimator: EstimatorConfig,
    pub sensors: SensorSuiteSpec,
    pub environment: AocsEnvironmentSpec,
    pub guidance: ModeTimeline,
    pub controller: ControllerConfig,
    pub allocator: WheelAllocatorConfig,
    pub slew: Option<SlewConfig>,
    pub cmg_allocator: Option<CmgSteeringConfig>,
    pub momentum_manager: Option<MomentumManagerConfig>,
    pub seed: u64,
}

/// A SPICE backend that returns identity transforms and zero-state vectors.
///
/// Use this when your example only needs the body registry for physical
/// constants (mu, radius, J2, …) and does not require real ephemeris data.
///
/// For examples that need planetary positions (n-body, interplanetary
/// transfers with real epochs), load real SPICE kernels via
/// [`NativeSpiceBackend`](native_core::environment::spice::NativeSpiceBackend)
/// instead.
pub struct NullSpice;

impl SpiceBackend for NullSpice {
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
        let mut m = [[0.0f64; 6]; 6];
        for i in 0..6 {
            m[i][i] = 1.0;
        }
        Ok(m)
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

/// Build the default solar-system [`BodyRegistry`](native_core::environment::bodies::BodyRegistry).
///
/// Returns the registry only; callers construct a [`NullSpice`] backend
/// separately when they need to assemble a
/// [`Context`](native_core::runtime::context::Context).
pub fn default_bodies() -> native_core::environment::bodies::BodyRegistry {
    native_core::environment::bodies::BodyRegistry::default_solar_system()
}

/// Execute one dynamics-only spacecraft through the unified simulation
/// boundary used by the introductory propagation examples.
pub fn run_single_spacecraft(
    object_id: &str,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    scenario: native_core::runtime::validation::Validated<ScenarioSpec>,
    options: PropagationOptions,
    dynamics: LaneDynamicsSpec,
    context: Context<'_>,
) -> LeibnizResult<SimulationRun> {
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new(object_id)?,
        spacecraft,
        initial_state,
        dynamics,
    )?;
    let spec = SimulationSpec::new(scenario, vec![object], options)?;
    Simulation::run(spec, context, None)
}

/// Lane-truth initial-state seeds and truth-segment integrator for an ADCS
/// example lane.
///
/// K5 moved these out of the FSW request (the pure FSW runtime never read
/// them): the example truth now owns them. Conventions: scalar-first
/// Hamilton body-to-inertial quaternion `[qw, qx, qy, qz]`; body rates in
/// rad/s; wheel momenta in N*m*s.
pub struct AdcsExampleTruth {
    /// Initial body-to-inertial quaternion, scalar-first Hamilton.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta0_nms: Vec<f64>,
    /// Truth-segment integrator used to build the lane propagation options.
    pub integrator: IntegratorConfig,
}

/// The plan-frozen DOP853 truth-segment integrator defaults (K5: relocated
/// from the deleted FSW-request integrator default).
pub fn example_truth_integrator() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 4,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: 1.0e6,
        min_step: 1.0e-12,
        max_steps: 1_000_000,
    }
}

/// Run an ADCS request through the unified spacecraft simulation API.
///
/// The examples still assemble an [`AocsComponentRunRequest`] because it is a
/// compact way to describe the flight-software stack. Execution, however, is
/// owned by [`Simulation`]: this helper converts the request into a
/// spacecraft object with one ADCS component plus an attitude-only lane
/// dynamics spec (K3: the ADCS component owns FSW only; truth is a lane
/// property), and extracts that component's output from the unified per-object
/// simulation result. The lane truth is the analytic reference orbit declared
/// on `request.rigid_body.reference_orbit`; the lane initial state and the
/// truth-segment integrator come from `truth` (K5).
pub fn run_adcs_request(
    request: AocsComponentRunRequest,
    truth: AdcsExampleTruth,
) -> LeibnizResult<AocsComponentRunResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = PropagationOptions::new(
        vec![t_start_s, t_end_s],
        truth.integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?;
    let spacecraft = spacecraft_from_adcs_request(&request)?;
    let initial_state = initial_state_from_adcs_request(&request, &truth)?;
    let component_config = adcs_component_config_from_request(&request)?;
    let dynamics = adcs_attitude_only_dynamics(&request)?;
    let object = SimulatedSpacecraft::new(
        SimulatedObjectId::new("adcs")?,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs("adcs", component_config)?],
        dynamics,
    )?;
    let spec = SimulationSpec::new(earth_two_body_scenario(t_start_s)?, vec![object], options)?;
    let spice = NullSpice;
    let bodies = default_bodies();
    let ctx = Context::new(&spice, &bodies);
    let run = Simulation::run(spec, ctx, None)?;
    run.spacecraft_by_id("adcs")
        .and_then(|object| object.adcs_component("adcs"))
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("ADCS component produced no output"))
}

fn earth_two_body_scenario(
    t_start_s: f64,
) -> LeibnizResult<native_core::runtime::validation::Validated<ScenarioSpec>> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(t_start_s),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )
}

fn spacecraft_from_adcs_request(request: &AocsComponentRunRequest) -> LeibnizResult<Spacecraft> {
    let actuators = request.rigid_body.actuators.as_ref();
    let mut attitude = AttitudeSubsystem::new(request.rigid_body.mass_properties.clone());
    if let Some(actuators) = actuators {
        attitude = attitude
            .with_reaction_wheels(actuators.reaction_wheels.clone())?
            .with_cmgs(actuators.cmgs.clone())?
            .with_magnetorquers(actuators.magnetorquers.clone())?;
    }
    attitude = attitude
        .with_gyros(request.sensors.gyros.clone())?
        .with_star_trackers(request.sensors.star_trackers.clone())?
        .with_magnetometers(request.sensors.magnetometers.clone())?
        .with_sun_sensors(request.sensors.sun_sensors.clone())?;
    if let Some(orbit_knowledge) = request.sensors.orbit.clone() {
        attitude = attitude.with_orbit_knowledge(orbit_knowledge)?;
    }

    // Attitude-only helper: the lane truth is a massless reference-orbit base,
    // so the spacecraft mass is the neutral 1.0 kg default.
    let mut spacecraft =
        Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0)?)?.with_attitude(attitude)?;
    if let Some(propulsion) = actuators.and_then(|actuators| actuators.rcs.clone()) {
        spacecraft = spacecraft.with_propulsion(propulsion)?;
    }
    Ok(spacecraft)
}

fn initial_state_from_adcs_request(
    request: &AocsComponentRunRequest,
    truth: &AdcsExampleTruth,
) -> LeibnizResult<SpacecraftState> {
    // Attitude-only rigid body: no translational block, no mass state.
    // K5: the truth seeds come from the example truth, not the FSW request.
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.rigid_body.layout,
        None,
        None,
        truth.q0_bi,
        truth.omega0_b_rad_s,
        truth.wheel_momenta0_nms.clone(),
        vec![0.0; request.rigid_body.layout.gimbal_count()],
    )
}

/// Build the attitude-only lane dynamics for an ADCS example request: the
/// analytic reference orbit carrying the request torques and (when the actuator
/// suite declares one) the truth magnetic field for magnetorquer realization.
fn adcs_attitude_only_dynamics(
    request: &AocsComponentRunRequest,
) -> LeibnizResult<LaneDynamicsSpec> {
    let orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
        LeibnizError::validation(
            "ADCS example helper requires reference_orbit for attitude-only truth",
        )
    })?;
    let mut dynamics =
        LaneDynamicsSpec::reference_orbit(orbit).with_torques(request.rigid_body.torques.clone());
    if let Some(field) = request
        .rigid_body
        .actuators
        .as_ref()
        .and_then(|actuators| actuators.magnetic_field)
    {
        dynamics = dynamics.with_truth_magnetic_field(field);
    }
    Ok(dynamics)
}

fn adcs_component_config_from_request(
    request: &AocsComponentRunRequest,
) -> LeibnizResult<AdcsComponentConfig> {
    // K3: truth (coupled/attitude-only), torques, and the truth magnetic field
    // moved onto the lane dynamics spec; the ADCS component carries FSW only.
    Ok(AdcsSpacecraftConfig {
        control_dt_s: request.control_dt_s,
        tick_count: request.tick_count,
        estimator: request.estimator.clone(),
        environment: request.environment.clone(),
        guidance: request.guidance.clone(),
        controller: request.controller.clone(),
        allocator: request.allocator.clone(),
        slew: request.slew.clone(),
        cmg_allocator: request.cmg_allocator.clone(),
        momentum_manager: request.momentum_manager.clone(),
        seed: request.seed,
    }
    .into())
}
