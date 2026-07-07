use native_core::{
    adcs::{AocsComponentRunRequest, AocsComponentRunResponse},
    dynamics::{
        maneuvers::types::ManeuverPlan,
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{RpoComponentRunRequest, RpoComponentRunResponse},
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::math::{add3, cross3, norm3, normalize3, scale3, transpose_mul_mat3_vec3},
    mission::{
        attitude::AttitudeSubsystem,
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
    simulation::{
        AdcsComponentConfig, AdcsSpacecraftConfig, LaneDynamicsSpec, RpoComponentConfig,
        RpoSpacecraftConfig, RpoTargetSource, SimulatedObjectId, SimulatedSpacecraft,
        SimulationKernel, SimulationSpec, SpacecraftComponentSpec,
    },
};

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
        Some(BodyId::new("earth")?),
        vec![BodyId::new("earth")?],
        Vec::new(),
    )
}

fn lane_object(
    id: &str,
    t_start_s: f64,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    components: Vec<SpacecraftComponentSpec>,
) -> LeibnizResult<SimulatedSpacecraft> {
    let _ = t_start_s;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        initial_state,
        components,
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
    translational_km: Option<([f64; 3], [f64; 3])>,
    mass0_kg: Option<f64>,
) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.rigid_body.layout,
        translational_km,
        mass0_kg,
        request.q0_bi,
        request.omega0_b_rad_s,
        request.wheel_momenta0_nms.clone(),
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
        integrator: request.integrator,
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
pub struct AdcsHarnessTruth {
    /// Lane dynamics owning the ADCS truth (torques + optional truth field
    /// should already be attached by the caller).
    pub dynamics: LaneDynamicsSpec,
    /// Coupled two-body base initial `(r0_km, v0_km_s)`; `None` = attitude only.
    pub translational: Option<([f64; 3], [f64; 3])>,
    /// Coupled base initial mass, kg; `None` selects a massless base.
    pub mass0_kg: Option<f64>,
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

fn spacecraft_from_rpo_chaser(request: &RpoComponentRunRequest) -> LeibnizResult<Spacecraft> {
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

    let mass_kg = request.chaser.mass0_kg.unwrap_or(1.0);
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
) -> LeibnizResult<SpacecraftState> {
    let (position, velocity) = chaser_inertial_state_from_rpo_request(request)?;
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.chaser.rigid_body.layout,
        Some((position, velocity)),
        request.chaser.mass0_kg,
        request.chaser.q0_bi,
        request.chaser.omega0_b_rad_s,
        request.chaser.wheel_momenta0_nms.clone(),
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
    SimulatedSpacecraft::new(
        SimulatedObjectId::new("rpo-target")?,
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::trajectory(
            "trajectory",
            ManeuverPlan::default(),
        )?],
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
            object_id: SimulatedObjectId::new("rpo-target")?,
            mu_km3_s2: request.target.mu_km3_s2,
            attitude: Some(request.target.attitude.clone()),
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
        integrator: request.integrator,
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
    integrator: native_core::dynamics::integrators::IntegratorConfig,
) -> LeibnizResult<PropagationOptions> {
    PropagationOptions::new(
        vec![t_start_s, t_end_s],
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
}

/// Run one ADCS component lane, attaching the caller-supplied lane dynamics as
/// the lane truth (K3: the ADCS component no longer owns truth).
pub fn run_adcs_component(
    request: AocsComponentRunRequest,
    truth: AdcsHarnessTruth,
) -> LeibnizResult<AocsComponentRunResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, request.integrator)?;
    let spacecraft = spacecraft_from_adcs_request(&request, truth.mass0_kg)?;
    let initial_state =
        initial_state_from_adcs_request(&request, truth.translational, truth.mass0_kg)?;
    let component_config = adcs_component_config_from_request(&request)?;
    let object = lane_object(
        "adcs",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs("adcs", component_config)?],
    )?
    .with_dynamics(truth.dynamics)?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = SimulationKernel::run(spec, ctx, None)?;
    run.spacecraft_by_id("adcs")
        .and_then(|object| object.component_payload::<AocsComponentRunResponse>("adcs"))
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("ADCS component produced no output"))
}

/// Run one attitude-only ADCS component lane: the lane truth is an analytic
/// reference orbit (from `request.rigid_body.reference_orbit`) carrying the
/// request torques and, when the actuator suite declares one, the truth
/// magnetic field for magnetorquer torque realization.
pub fn run_adcs_component_attitude_only(
    request: AocsComponentRunRequest,
) -> LeibnizResult<AocsComponentRunResponse> {
    let orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
        LeibnizError::validation(
            "ADCS attitude-only harness requires reference_orbit for the lane truth",
        )
    })?;
    let dynamics =
        adcs_dynamics_with_truth_models(&request, LaneDynamicsSpec::reference_orbit(orbit));
    run_adcs_component(
        request,
        AdcsHarnessTruth {
            dynamics,
            translational: None,
            mass0_kg: None,
        },
    )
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
) -> LeibnizResult<RpoComponentRunResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, request.integrator.clone())?;
    let target = target_object_from_rpo_request(&request)?;
    let spacecraft = spacecraft_from_rpo_chaser(&request)?;
    let initial_state = chaser_initial_state_from_rpo_request(&request)?;
    let dynamics = rpo_dynamics_with_truth_models(&request);
    let component_config = rpo_component_config_from_request(&request)?;
    let object = lane_object(
        "rpo",
        t_start_s,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::rpo("rpo", component_config)?],
    )?
    .with_dynamics(dynamics)?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![target, object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = SimulationKernel::run(spec, ctx, None)?;
    run.spacecraft_by_id("rpo")
        .and_then(|object| object.component_payload::<RpoComponentRunResponse>("rpo"))
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("RPO component produced no output"))
}
