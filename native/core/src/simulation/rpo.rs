//! RPO component configuration for the unified simulation API.

use super::SimulatedObjectId;
use crate::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig, EstimatorConfig,
        MomentumManagerConfig, SensorSuiteSpec, SlewConfig, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec, torques::TorqueModelConfig},
        integrators::IntegratorConfig,
        rpo::{
            RelativeNavConfig, RelativeState, RpoAbortPolicy, RpoBurnModelConfig, RpoChaserConfig,
            RpoDockingConfig, RpoPhaseSpec, RpoSimulationRequest, RpoTargetAttitudeConfig,
            RpoTargetConfig, SafetyConfig, ScriptedAttitudeMode,
        },
    },
    mission::spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::Validatable,
    },
};

/// Target source for a spacecraft-derived RPO component.
#[derive(Debug, Clone)]
pub enum RpoTargetSource {
    /// Resolve the target spacecraft from the same [`super::SimulationSpec`].
    Object {
        /// Simulation object id for the target spacecraft.
        object_id: SimulatedObjectId,
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
        /// Optional scripted target attitude. When absent, a target
        /// `SpacecraftState` attitude becomes `InertialHold`; otherwise the
        /// target defaults to `LvlhHold`.
        attitude: Option<RpoTargetAttitudeConfig>,
        /// Optional target docking-port name sourced from the target
        /// spacecraft model.
        docking_port_name: Option<String>,
    },
}

impl RpoTargetSource {
    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Object {
                mu_km3_s2,
                attitude,
                docking_port_name,
                ..
            } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(
                        "RPO target mu_km3_s2 must be finite and positive",
                    ));
                }
                if let Some(attitude) = attitude {
                    attitude.validate()?;
                }
                if let Some(name) = docking_port_name
                    && name.trim().is_empty()
                {
                    return Err(LeibnizError::validation(
                        "RPO target docking_port_name must be non-empty when provided",
                    ));
                }
                Ok(())
            }
        }
    }

    pub(crate) fn object_id(&self) -> &SimulatedObjectId {
        match self {
            Self::Object { object_id, .. } => object_id,
        }
    }
}

/// RPO component behavior that is compiled from canonical spacecraft objects.
#[derive(Debug, Clone)]
pub struct RpoSpacecraftConfig {
    /// Target source resolved from the simulation object catalog.
    pub target: RpoTargetSource,
    /// Environmental torque models applied by chaser rigid-body truth dynamics.
    pub torques: Vec<TorqueModelConfig>,
    /// Declarative RPO phases, in order.
    pub phases: Vec<RpoPhaseSpec>,
    /// Run-level abort policy.
    pub abort: RpoAbortPolicy,
    /// Relative navigation configuration.
    pub navigation: RelativeNavConfig,
    /// Safety configuration.
    pub safety: SafetyConfig,
    /// Docking/capture configuration.
    pub docking: Option<RpoDockingConfig>,
    /// Burn realization model.
    pub burn_model: RpoBurnModelConfig,
    /// Simulation control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Truth-segment integrator configuration.
    pub integrator: IntegratorConfig,
    /// Attitude estimator configuration.
    pub estimator: EstimatorConfig,
    /// FSW-side AOCS environment model.
    pub environment: AocsEnvironmentSpec,
    /// Attitude controller configuration.
    pub controller: ControllerConfig,
    /// Wheel torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Optional eigenaxis slew shaping for attitude guidance transitions.
    pub slew: Option<SlewConfig>,
    /// Optional CMG steering allocator.
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Optional wheel momentum manager.
    pub momentum_manager: Option<MomentumManagerConfig>,
    /// Master determinism seed.
    pub seed: u64,
}

impl RpoSpacecraftConfig {
    fn validate(&self) -> LeibnizResult<()> {
        self.target.validate()?;
        for torque in &self.torques {
            torque.validate()?;
        }
        if !self.control_dt_s.is_finite() || self.control_dt_s <= 0.0 {
            return Err(LeibnizError::validation(
                "RPO component control_dt_s must be finite and positive",
            ));
        }
        if self.tick_count == 0 {
            return Err(LeibnizError::validation(
                "RPO component tick_count must be at least 1",
            ));
        }
        self.navigation.validate()?;
        self.safety.validate()?;
        if let Some(docking) = &self.docking {
            docking.validate()?;
        }
        self.burn_model.validate()?;
        self.estimator.validate()?;
        self.environment.validate()?;
        self.controller.validate()?;
        self.allocator.validate()?;
        if let Some(slew) = &self.slew {
            slew.validate()?;
        }
        if let Some(cmg_allocator) = &self.cmg_allocator {
            cmg_allocator.validate()?;
        }
        if let Some(momentum_manager) = &self.momentum_manager {
            momentum_manager.validate()?;
        }
        Ok(())
    }

    fn compile_request(
        &self,
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: Option<(&Spacecraft, &SpacecraftState)>,
        simulation_start_s: f64,
    ) -> LeibnizResult<RpoSimulationRequest> {
        self.validate()?;
        validate_rpo_state_time("chaser", chaser_initial_state.time(), simulation_start_s)?;
        let (target_spacecraft, target_initial_state) = target.ok_or_else(|| {
            LeibnizError::validation(format!(
                "spacecraft-derived RPO component target object '{}' was not found in the simulation spec",
                self.target.object_id().as_str()
            ))
        })?;
        validate_rpo_state_time("target", target_initial_state.time(), simulation_start_s)?;
        let target_config = self.compile_target(target_spacecraft, target_initial_state)?;
        let chaser_config =
            self.compile_chaser(chaser_spacecraft, chaser_initial_state, &target_config)?;

        Ok(RpoSimulationRequest {
            target: target_config,
            chaser: chaser_config,
            phases: self.phases.clone(),
            abort: self.abort.clone(),
            navigation: self.navigation.clone(),
            safety: self.safety.clone(),
            docking: self.docking.clone(),
            burn_model: self.burn_model.clone(),
            t_start_s: simulation_start_s,
            control_dt_s: self.control_dt_s,
            tick_count: self.tick_count,
            integrator: self.integrator,
            seed: self.seed,
        })
    }

    fn compile_target(
        &self,
        target_spacecraft: &Spacecraft,
        target_initial_state: &SpacecraftState,
    ) -> LeibnizResult<RpoTargetConfig> {
        let RpoTargetSource::Object {
            mu_km3_s2,
            attitude,
            docking_port_name,
            ..
        } = &self.target;
        let (r0_km, v0_km_s) = target_initial_state.translational_components()?;
        let attitude = match attitude {
            Some(attitude) => attitude.clone(),
            None => target_initial_state.attitude().map_or_else(
                || RpoTargetAttitudeConfig::Scripted(ScriptedAttitudeMode::LvlhHold),
                |q_bi| {
                    RpoTargetAttitudeConfig::Scripted(ScriptedAttitudeMode::InertialHold { q_bi })
                },
            ),
        };
        let port = docking_port_name
            .as_ref()
            .map(|name| -> LeibnizResult<_> {
                target_spacecraft
                    .docking_ports()
                    .iter()
                    .find(|port| port.name() == name)
                    .cloned()
                    .ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "RPO target object '{}' does not define docking port '{}'",
                            self.target.object_id().as_str(),
                            name
                        ))
                    })
            })
            .transpose()?;

        Ok(RpoTargetConfig {
            mu_km3_s2: *mu_km3_s2,
            r0_km,
            v0_km_s,
            attitude,
            port,
        })
    }

    fn compile_chaser(
        &self,
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: &RpoTargetConfig,
    ) -> LeibnizResult<RpoChaserConfig> {
        let attitude = chaser_spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived RPO components require chaser spacecraft.attitude",
            )
        })?;
        let layout = match chaser_initial_state.state_layout() {
            StateLayout::RigidBody(layout) if layout.coupled() => layout,
            StateLayout::RigidBody(_) => {
                return Err(LeibnizError::validation(
                    "spacecraft-derived RPO components require a coupled RigidBody initial_state layout",
                ));
            }
            other => {
                return Err(LeibnizError::validation(format!(
                    "spacecraft-derived RPO components require a coupled RigidBody initial_state layout, got {other:?}",
                )));
            }
        };
        let q0_bi = chaser_initial_state.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived RPO components require chaser initial_state.attitude",
            )
        })?;
        let omega0_b_rad_s = chaser_initial_state.angular_rate().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived RPO components require chaser initial_state.angular_rate",
            )
        })?;
        let (chaser_r0_km, chaser_v0_km_s) = chaser_initial_state.translational_components()?;
        let relative = RelativeState::compute_translational(
            target.r0_km,
            target.v0_km_s,
            chaser_r0_km,
            chaser_v0_km_s,
        )?;

        let wheel_count = layout.wheel_count();
        let gimbal_count = layout.gimbal_count();
        let additional = chaser_initial_state.additional_state();
        if additional.len() != wheel_count + gimbal_count {
            return Err(LeibnizError::validation(format!(
                "spacecraft-derived RPO chaser state requires {} wheel/gimbal additional values, got {}",
                wheel_count + gimbal_count,
                additional.len()
            )));
        }
        let wheel_momenta0_nms = additional[..wheel_count].to_vec();
        if additional[wheel_count..]
            .iter()
            .any(|gimbal_angle| gimbal_angle.abs() > 1.0e-12)
        {
            return Err(LeibnizError::validation(
                "spacecraft-derived RPO components do not yet support non-zero initial CMG gimbal angles",
            ));
        }

        let magnetic_field = if attitude.magnetorquers().is_empty() {
            None
        } else {
            self.environment.magnetic_field.clone()
        };
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: attitude.reaction_wheels().to_vec(),
            magnetorquers: attitude.magnetorquers().to_vec(),
            magnetic_field,
            cmgs: attitude.cmgs().to_vec(),
            rcs: chaser_spacecraft.propulsion().cloned(),
        };
        let sensors = SensorSuiteSpec {
            gyros: attitude.gyros().to_vec(),
            star_trackers: attitude.star_trackers().to_vec(),
            magnetometers: attitude.magnetometers().to_vec(),
            sun_sensors: attitude.sun_sensors().to_vec(),
            orbit: attitude.orbit_knowledge().cloned(),
        };

        Ok(RpoChaserConfig {
            rigid_body: RigidBodySpec {
                mass_properties: attitude.mass_properties().clone(),
                layout,
                torques: self.torques.clone(),
                reference_orbit: None,
                actuators: Some(actuators),
            },
            r0_lvlh_km: relative.position_lvlh_km,
            v0_lvlh_km_s: relative.velocity_lvlh_km_s,
            q0_bi,
            omega0_b_rad_s,
            wheel_momenta0_nms,
            mass0_kg: chaser_initial_state.mass_kg(),
            estimator: self.estimator.clone(),
            sensors,
            environment: self.environment.clone(),
            controller: self.controller.clone(),
            allocator: self.allocator.clone(),
            slew: self.slew.clone(),
            cmg_allocator: self.cmg_allocator.clone(),
            momentum_manager: self.momentum_manager.clone(),
        })
    }
}

/// RPO component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct RpoComponentConfig {
    source: RpoComponentSource,
}

#[derive(Debug, Clone)]
enum RpoComponentSource {
    Spacecraft(Box<RpoSpacecraftConfig>),
    FrozenRequest(Box<RpoSimulationRequest>),
}

impl RpoComponentConfig {
    /// Build an RPO config whose chaser hardware/state and target state come
    /// from modeled simulation spacecraft objects.
    pub fn from_spacecraft(config: RpoSpacecraftConfig) -> Self {
        Self {
            source: RpoComponentSource::Spacecraft(Box::new(config)),
        }
    }

    /// Bridge a frozen standalone RPO request into the unified component
    /// config.
    pub fn from_frozen_request(request: RpoSimulationRequest) -> Self {
        Self {
            source: RpoComponentSource::FrozenRequest(Box::new(request)),
        }
    }

    pub(crate) fn target_object_id(&self) -> Option<&SimulatedObjectId> {
        match &self.source {
            RpoComponentSource::Spacecraft(config) => Some(config.target.object_id()),
            RpoComponentSource::FrozenRequest(_) => None,
        }
    }

    pub(crate) fn t_start_s(&self, simulation_start_s: f64) -> f64 {
        match &self.source {
            RpoComponentSource::Spacecraft(_) => simulation_start_s,
            RpoComponentSource::FrozenRequest(request) => request.t_start_s,
        }
    }

    pub(crate) fn control_dt_s(&self) -> f64 {
        match &self.source {
            RpoComponentSource::Spacecraft(config) => config.control_dt_s,
            RpoComponentSource::FrozenRequest(request) => request.control_dt_s,
        }
    }

    pub(crate) fn tick_count(&self) -> usize {
        match &self.source {
            RpoComponentSource::Spacecraft(config) => config.tick_count,
            RpoComponentSource::FrozenRequest(request) => request.tick_count,
        }
    }

    pub(crate) fn validate(&self) -> LeibnizResult<()> {
        match &self.source {
            RpoComponentSource::Spacecraft(config) => config.validate(),
            RpoComponentSource::FrozenRequest(request) => {
                request.as_ref().clone().validate().map(|_| ())
            }
        }
    }

    pub(crate) fn compile_request(
        &self,
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: Option<(&Spacecraft, &SpacecraftState)>,
        simulation_start_s: f64,
    ) -> LeibnizResult<RpoSimulationRequest> {
        match &self.source {
            RpoComponentSource::FrozenRequest(request) => Ok(request.as_ref().clone()),
            RpoComponentSource::Spacecraft(config) => config.compile_request(
                chaser_spacecraft,
                chaser_initial_state,
                target,
                simulation_start_s,
            ),
        }
    }
}

impl From<RpoSimulationRequest> for RpoComponentConfig {
    fn from(request: RpoSimulationRequest) -> Self {
        Self::from_frozen_request(request)
    }
}

impl From<RpoSpacecraftConfig> for RpoComponentConfig {
    fn from(config: RpoSpacecraftConfig) -> Self {
        Self::from_spacecraft(config)
    }
}

fn validate_rpo_state_time(
    role: &str,
    time: &TimeTag,
    simulation_start_s: f64,
) -> LeibnizResult<()> {
    let state_time_s = match time {
        TimeTag::EphemerisTime(value)
        | TimeTag::RelativeSeconds(value)
        | TimeTag::Nondimensional(value) => *value,
    };
    if (state_time_s - simulation_start_s).abs() > 1.0e-9 {
        return Err(LeibnizError::validation(format!(
            "spacecraft-derived RPO {role} initial_state time {state_time_s} must match simulation start {simulation_start_s}",
        )));
    }
    Ok(())
}
