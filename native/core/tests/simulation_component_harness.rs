#![allow(dead_code)]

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
        rpo::{
            RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig, RpoChaserConfig,
            RpoComponentRunResponse, RpoDockingConfig, RpoPhaseSpec, RpoTargetConfig, SafetyConfig,
        },
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::math::{add3, cross3, norm3, normalize3, scale3, transpose_mul_mat3_vec3},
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
        AdcsComponentConfig, AdcsSpacecraftConfig, LaneDynamicsSpec, RpoComponentConfig,
        RpoSpacecraftConfig, RpoTargetSource, SimulatedObjectId, SimulatedSpacecraft, Simulation,
        SimulationRun, SimulationSpec, SpacecraftComponentSpec,
    },
};

/// Integration-test fixture matching the former direct ADCS component request.
/// Production execution is always lowered through [`AdcsSpacecraftConfig`].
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

impl AocsComponentRunRequest {
    /// Exercise the production unified-simulation preparation boundary.
    pub fn validate(self) -> LeibnizResult<()> {
        let truth = AdcsHarnessTruth {
            q0_bi: [1.0, 0.0, 0.0, 0.0],
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; self.rigid_body.layout.wheel_count()],
            integrator: default_truth_integrator(),
            dynamics: None,
            translational: None,
            mass0_kg: None,
        };
        validate_adcs_component(self, truth)
    }
}

/// Integration-test fixture matching the former direct RPO component request.
/// Production execution is always lowered through [`RpoSpacecraftConfig`].
#[derive(Debug, Clone)]
pub struct RpoComponentRunRequest {
    pub target: RpoTargetConfig,
    pub chaser: RpoChaserConfig,
    pub phases: Vec<RpoPhaseSpec>,
    pub abort: RpoAbortPolicy,
    pub navigation: RelativeNavConfig,
    pub safety: SafetyConfig,
    pub docking: Option<RpoDockingConfig>,
    pub burn_model: RpoBurnModelConfig,
    pub t_start_s: f64,
    pub control_dt_s: f64,
    pub tick_count: usize,
    pub seed: u64,
}

impl RpoComponentRunRequest {
    /// Exercise the production unified-simulation preparation boundary.
    pub fn validate(self) -> LeibnizResult<()> {
        let layout = self.chaser.rigid_body.layout;
        let truth = RpoHarnessTruth {
            q0_bi: [1.0, 0.0, 0.0, 0.0],
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; layout.wheel_count()],
            mass0_kg: layout.has_mass().then_some(1.0),
            integrator: default_truth_integrator(),
        };
        validate_rpo_component(self, truth)
    }
}

#[derive(Clone, Copy)]
struct HarnessSpice;

impl SpiceBackend for HarnessSpice {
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
            "HarnessSpice does not provide ephemeris states",
        ))
    }
}

fn scenario(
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

fn lane_object(
    id: &str,
    t_start_s: f64,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    components: Vec<SpacecraftComponentSpec>,
    dynamics: LaneDynamicsSpec,
) -> LeibnizResult<SimulatedSpacecraft> {
    let _ = t_start_s;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        initial_state,
        components,
        dynamics,
    )
}

fn spacecraft_from_adcs_request(
    request: &AocsComponentRunRequest,
    mass0_kg: Option<f64>,
) -> LeibnizResult<Spacecraft> {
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

    let mass_kg = mass0_kg.unwrap_or(1.0);
    let mut spacecraft = Spacecraft::new(PhysicalProperties::new(mass_kg, 0.0, 0.0, 0.0)?)?
        .with_attitude(attitude)?;
    if let Some(propulsion) = actuators.and_then(|actuators| actuators.rcs.clone()) {
        spacecraft = spacecraft.with_propulsion(propulsion)?;
    }
    Ok(spacecraft)
}

fn initial_state_from_adcs_request(
    request: &AocsComponentRunRequest,
    truth: &AdcsHarnessTruth,
) -> LeibnizResult<SpacecraftState> {
    // K5: the FSW request carries no truth seeds — the lane initial state
    // (scalar-first Hamilton body-to-inertial quaternion, body rates in
    // rad/s, wheel momenta in N*m*s) comes from the harness truth.
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.rigid_body.layout,
        truth.translational,
        truth.mass0_kg,
        truth.q0_bi,
        truth.omega0_b_rad_s,
        truth.wheel_momenta0_nms.clone(),
        vec![0.0; request.rigid_body.layout.gimbal_count()],
    )
}

fn adcs_component_config_from_request(
    request: &AocsComponentRunRequest,
) -> LeibnizResult<AdcsComponentConfig> {
    // K3: truth (coupled/attitude-only), torques, and the truth magnetic field
    // moved out of the ADCS component config onto the lane dynamics spec. The
    // ADCS component now carries FSW only.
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

/// Truth models attached to an ADCS lane through the lane dynamics spec.
///
/// K3 moved truth out of the ADCS component config: every ADCS lane now
/// REQUIRES a [`LaneDynamicsSpec`] to own its truth. `translational`/`mass0_kg`
/// carry the coupled two-body base initial state that used to live in
/// `AocsComponentRunRequest.coupled`; both are `None` for attitude-only lanes.
///
/// K5 moved the lane-truth initial-state seeds and the truth-segment
/// integrator out of the FSW request (the pure FSW runtime never read them):
/// the harness truth now owns them.
pub struct AdcsHarnessTruth {
    /// Initial body-to-inertial quaternion, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta0_nms: Vec<f64>,
    /// Truth-segment integrator used to build the lane propagation options.
    pub integrator: IntegratorConfig,
    /// Lane dynamics owning the ADCS truth (torques + optional truth field
    /// should already be attached by the caller). `None` selects the
    /// attitude-only lane truth derived from the request's reference orbit
    /// (see [`run_adcs_component_attitude_only`]).
    pub dynamics: Option<LaneDynamicsSpec>,
    /// Coupled two-body base initial `(r0_km, v0_km_s)`; `None` = attitude only.
    pub translational: Option<([f64; 3], [f64; 3])>,
    /// Coupled base initial mass, kg; `None` selects a massless base.
    pub mass0_kg: Option<f64>,
}

/// Truth-state seeds and truth-segment integrator for an RPO chaser lane.
///
/// K5 moved these out of `RpoChaserConfig`/`RpoComponentRunRequest` (the pure
/// FSW runtime never read them): the harness truth now owns them. The chaser
/// inertial `r`/`v` are still derived from the surviving
/// `request.chaser.r0_lvlh_km`/`v0_lvlh_km_s` and the target `r0`/`v0`.
pub struct RpoHarnessTruth {
    /// Initial body-to-inertial quaternion, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta0_nms: Vec<f64>,
    /// Initial chaser mass, kg; `Some` exactly when the layout carries a
    /// mass state.
    pub mass0_kg: Option<f64>,
    /// Truth-segment integrator used to build the lane propagation options.
    pub integrator: IntegratorConfig,
}

/// The plan-frozen DOP853 truth-segment integrator defaults (K5: relocated
/// from the deleted FSW-request integrator-default associated fn; values
/// mirrored from `tests/attitude_actuators_m3.rs` — FROZEN: DOP853
/// rtol 1e-10 atol 1e-12).
pub fn default_truth_integrator() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 4,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: 1.0e6,
        min_step: 1.0e-12,
        // The longest two-lane RPO fixture remains below the aggregate
        // force-stage ceiling while retaining ample adaptive-step headroom.
        max_steps: 90_000,
    }
}

/// Attach the request's truth torques and (when the actuator suite carries a
/// magnetic field) the truth magnetic field to a lane dynamics base.
fn adcs_dynamics_with_truth_models(
    request: &AocsComponentRunRequest,
    base: LaneDynamicsSpec,
) -> LaneDynamicsSpec {
    let mut dynamics = base.with_torques(request.rigid_body.torques.clone());
    if let Some(field) = request
        .rigid_body
        .actuators
        .as_ref()
        .and_then(|actuators| actuators.magnetic_field)
    {
        dynamics = dynamics.with_truth_magnetic_field(field);
    }
    dynamics
}

fn spacecraft_from_rpo_chaser(
    request: &RpoComponentRunRequest,
    mass0_kg: Option<f64>,
) -> LeibnizResult<Spacecraft> {
    let actuators = request.chaser.rigid_body.actuators.as_ref();
    let mut attitude = AttitudeSubsystem::new(request.chaser.rigid_body.mass_properties.clone());
    if let Some(actuators) = actuators {
        attitude = attitude
            .with_reaction_wheels(actuators.reaction_wheels.clone())?
            .with_cmgs(actuators.cmgs.clone())?
            .with_magnetorquers(actuators.magnetorquers.clone())?;
    }
    attitude = attitude
        .with_gyros(request.chaser.sensors.gyros.clone())?
        .with_star_trackers(request.chaser.sensors.star_trackers.clone())?
        .with_magnetometers(request.chaser.sensors.magnetometers.clone())?
        .with_sun_sensors(request.chaser.sensors.sun_sensors.clone())?;
    if let Some(orbit_knowledge) = request.chaser.sensors.orbit.clone() {
        attitude = attitude.with_orbit_knowledge(orbit_knowledge)?;
    }

    let mass_kg = mass0_kg.unwrap_or(1.0);
    let mut spacecraft = Spacecraft::new(PhysicalProperties::new(mass_kg, 0.0, 0.0, 0.0)?)?
        .with_attitude(attitude)?;
    if let Some(propulsion) = actuators.and_then(|actuators| actuators.rcs.clone()) {
        spacecraft = spacecraft.with_propulsion(propulsion)?;
    }
    Ok(spacecraft)
}

fn rsw_basis_from_rv(r: [f64; 3], v: [f64; 3]) -> LeibnizResult<[[f64; 3]; 3]> {
    let r_hat = normalize3(r).ok_or_else(|| {
        LeibnizError::validation("RPO component harness target position must be non-zero")
    })?;
    let w_hat = normalize3(cross3(r, v)).ok_or_else(|| {
        LeibnizError::validation(
            "RPO component harness target position and velocity must not be parallel",
        )
    })?;
    let s_hat = cross3(w_hat, r_hat);
    Ok([r_hat, s_hat, w_hat])
}

fn chaser_inertial_state_from_rpo_request(
    request: &RpoComponentRunRequest,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    let c_li = rsw_basis_from_rv(request.target.r0_km, request.target.v0_km_s)?;
    let dr_i = transpose_mul_mat3_vec3(&c_li, request.chaser.r0_lvlh_km);
    let radius_km = norm3(request.target.r0_km);
    let omega_i = scale3(
        cross3(request.target.r0_km, request.target.v0_km_s),
        1.0 / (radius_km * radius_km),
    );
    let dv_i = add3(
        transpose_mul_mat3_vec3(&c_li, request.chaser.v0_lvlh_km_s),
        cross3(omega_i, dr_i),
    );
    Ok((
        add3(request.target.r0_km, dr_i),
        add3(request.target.v0_km_s, dv_i),
    ))
}

fn chaser_initial_state_from_rpo_request(
    request: &RpoComponentRunRequest,
    truth: &RpoHarnessTruth,
) -> LeibnizResult<SpacecraftState> {
    // K5: the chaser inertial r/v are still derived from the surviving FSW
    // activation anchor (request.chaser.r0_lvlh_km/v0_lvlh_km_s + target
    // r0/v0); the attitude/rate/wheel/mass truth seeds come from the
    // harness truth.
    let (position, velocity) = chaser_inertial_state_from_rpo_request(request)?;
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.chaser.rigid_body.layout,
        Some((position, velocity)),
        truth.mass0_kg,
        truth.q0_bi,
        truth.omega0_b_rad_s,
        truth.wheel_momenta0_nms.clone(),
        vec![0.0; request.chaser.rigid_body.layout.gimbal_count()],
    )
}

fn target_object_from_rpo_request(
    request: &RpoComponentRunRequest,
) -> LeibnizResult<SimulatedSpacecraft> {
    let mut spacecraft = Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0)?)?;
    if let Some(port) = request.target.port.clone() {
        spacecraft = spacecraft.with_docking_ports(vec![port])?;
    }
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.target.r0_km,
        request.target.v0_km_s,
    )?;
    SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new(request.target.object_id.clone())?,
        spacecraft,
        state,
        LaneDynamicsSpec::scenario(),
    )
}

fn rpo_component_config_from_request(
    request: &RpoComponentRunRequest,
) -> LeibnizResult<RpoComponentConfig> {
    // K4: chaser truth torques and the truth magnetic field moved out of the
    // RPO component config onto the lane dynamics spec (see
    // `rpo_dynamics_with_truth_models`). The RPO component now carries FSW,
    // guidance, and safety policy only.
    Ok(RpoSpacecraftConfig {
        target: RpoTargetSource::Object {
            object_id: SimulatedObjectId::new(request.target.object_id.clone())?,
            mu_km3_s2: request.target.mu_km3_s2,
            attitude: request.target.attitude_override.clone(),
            docking_port_name: request
                .target
                .port
                .as_ref()
                .map(|port| port.name().to_string()),
        },
        phases: request.phases.clone(),
        abort: request.abort.clone(),
        navigation: request.navigation.clone(),
        safety: request.safety.clone(),
        docking: request.docking.clone(),
        burn_model: request.burn_model.clone(),
        control_dt_s: request.control_dt_s,
        tick_count: request.tick_count,
        estimator: request.chaser.estimator.clone(),
        environment: request.chaser.environment.clone(),
        controller: request.chaser.controller.clone(),
        allocator: request.chaser.allocator.clone(),
        slew: request.chaser.slew.clone(),
        cmg_allocator: request.chaser.cmg_allocator.clone(),
        momentum_manager: request.chaser.momentum_manager.clone(),
        seed: request.seed,
    }
    .into())
}

fn options(
    t_start_s: f64,
    t_end_s: f64,
    integrator: IntegratorConfig,
) -> LeibnizResult<PropagationOptions> {
    PropagationOptions::new(
        vec![t_start_s, t_end_s],
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
}

/// Run one ADCS component lane, attaching the caller-supplied lane dynamics as
/// the lane truth (K3: the ADCS component no longer owns truth), returning the
/// whole kernel run alongside the cloned ADCS payload.
///
/// K6 (frozen convention 7): the component payload no longer carries
/// authoritative absolute state — oracle tests read the terminal state from
/// the run trace (`object_state_samples` / `latest_object_state`), which this
/// entry point exposes.
pub fn run_adcs_component_with_run(
    request: AocsComponentRunRequest,
    truth: AdcsHarnessTruth,
) -> LeibnizResult<(SimulationRun, AocsComponentRunResponse)> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, truth.integrator)?;
    let spacecraft = spacecraft_from_adcs_request(&request, truth.mass0_kg)?;
    let initial_state = initial_state_from_adcs_request(&request, &truth)?;
    let dynamics = match truth.dynamics {
        Some(dynamics) => dynamics,
        None => {
            // Attitude-only lane truth: an analytic reference orbit from the
            // request, carrying the request torques and (when declared) the
            // truth magnetic field.
            let orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
                LeibnizError::validation(
                    "ADCS attitude-only harness requires reference_orbit for the lane truth",
                )
            })?;
            adcs_dynamics_with_truth_models(&request, LaneDynamicsSpec::reference_orbit(orbit))
        }
    };
    let component_config = adcs_component_config_from_request(&request)?;
    let object = lane_object(
        "adcs",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs("adcs", component_config)?],
        dynamics,
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = Simulation::run(spec, ctx, None)?;
    let response = run
        .spacecraft_by_id("adcs")
        .and_then(|object| object.adcs_component("adcs"))
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("ADCS component produced no output"))?;
    Ok((run, response))
}

fn validate_adcs_component(
    request: AocsComponentRunRequest,
    truth: AdcsHarnessTruth,
) -> LeibnizResult<()> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, truth.integrator)?;
    let spacecraft = spacecraft_from_adcs_request(&request, truth.mass0_kg)?;
    let initial_state = initial_state_from_adcs_request(&request, &truth)?;
    let orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
        LeibnizError::validation(
            "ADCS validation fixture requires reference_orbit for attitude-only truth",
        )
    })?;
    let dynamics =
        adcs_dynamics_with_truth_models(&request, LaneDynamicsSpec::reference_orbit(orbit));
    let component_config = adcs_component_config_from_request(&request)?;
    let object = lane_object(
        "adcs",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs("adcs", component_config)?],
        dynamics,
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    Simulation::validate(spec, Context::new(&spice, &bodies))
}

/// Run one ADCS component lane and return only the cloned ADCS payload (see
/// [`run_adcs_component_with_run`] for the trace-carrying variant).
pub fn run_adcs_component(
    request: AocsComponentRunRequest,
    truth: AdcsHarnessTruth,
) -> LeibnizResult<AocsComponentRunResponse> {
    run_adcs_component_with_run(request, truth).map(|(_, response)| response)
}

/// Run one attitude-only ADCS component lane: the lane truth is an analytic
/// reference orbit (from `request.rigid_body.reference_orbit`) carrying the
/// request torques and, when the actuator suite declares one, the truth
/// magnetic field for magnetorquer torque realization. The `truth` carries
/// the K5-relocated initial-state seeds and truth-segment integrator; its
/// `dynamics`/`translational`/`mass0_kg` must be `None` (attitude only).
pub fn run_adcs_component_attitude_only(
    request: AocsComponentRunRequest,
    truth: AdcsHarnessTruth,
) -> LeibnizResult<AocsComponentRunResponse> {
    if truth.dynamics.is_some() || truth.translational.is_some() || truth.mass0_kg.is_some() {
        return Err(LeibnizError::validation(
            "ADCS attitude-only harness truth must not carry coupled lane \
             dynamics, a translational base, or a base mass",
        ));
    }
    run_adcs_component(request, truth)
}

/// Chaser lane dynamics for an RPO run: a coupled two-body base at the
/// target's mu, carrying the request's truth torques and (when the actuator
/// suite declares one) the truth magnetic field for magnetorquer torque
/// realization (K4: the RPO component no longer owns truth).
fn rpo_dynamics_with_truth_models(request: &RpoComponentRunRequest) -> LaneDynamicsSpec {
    let mut dynamics = LaneDynamicsSpec::two_body(request.target.mu_km3_s2)
        .with_torques(request.chaser.rigid_body.torques.clone());
    if let Some(field) = request
        .chaser
        .rigid_body
        .actuators
        .as_ref()
        .and_then(|actuators| actuators.magnetic_field)
    {
        dynamics = dynamics.with_truth_magnetic_field(field);
    }
    dynamics
}

/// Run one RPO component lane. K4: the chaser lane carries explicit two-body
/// lane dynamics as the single truth writer (the pre-K4 internal-fallback
/// chaser integration is gone).
pub fn run_rpo_component(
    request: RpoComponentRunRequest,
    truth: RpoHarnessTruth,
) -> LeibnizResult<RpoComponentRunResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, truth.integrator)?;
    let target = target_object_from_rpo_request(&request)?;
    let spacecraft = spacecraft_from_rpo_chaser(&request, truth.mass0_kg)?;
    let initial_state = chaser_initial_state_from_rpo_request(&request, &truth)?;
    let dynamics = rpo_dynamics_with_truth_models(&request);
    let component_config = rpo_component_config_from_request(&request)?;
    let object = lane_object(
        "rpo",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::rpo("rpo", component_config)?],
        dynamics,
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![target, object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = Simulation::run(spec, ctx, None)?;
    run.spacecraft_by_id("rpo")
        .and_then(|object| object.rpo_component("rpo"))
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("RPO component produced no output"))
}

fn validate_rpo_component(
    request: RpoComponentRunRequest,
    truth: RpoHarnessTruth,
) -> LeibnizResult<()> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, truth.integrator)?;
    let target = target_object_from_rpo_request(&request)?;
    let spacecraft = spacecraft_from_rpo_chaser(&request, truth.mass0_kg)?;
    let initial_state = chaser_initial_state_from_rpo_request(&request, &truth)?;
    let dynamics = rpo_dynamics_with_truth_models(&request);
    let component_config = rpo_component_config_from_request(&request)?;
    let object = lane_object(
        "rpo",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::rpo("rpo", component_config)?],
        dynamics,
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![target, object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    Simulation::validate(spec, Context::new(&spice, &bodies))
}
