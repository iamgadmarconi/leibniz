//! ADCS component configuration for the unified simulation API.

use crate::{
    adcs::{
        AocsEnvironmentSpec, AocsSimulationRequest, CmgSteeringConfig, ControllerConfig,
        CoupledTruthConfig, EstimatorConfig, ModeTimeline, MomentumManagerConfig, SensorSuiteSpec,
        SlewConfig, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig},
        integrators::IntegratorConfig,
    },
    mission::spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::Validatable,
    },
};

/// ADCS truth source declared by a spacecraft-derived component config.
#[derive(Debug, Clone)]
pub enum AdcsTruthConfig {
    /// Attitude-only truth samples this reference orbit for translational context.
    AttitudeOnly { reference_orbit: ReferenceOrbit },
    /// Coupled 6DOF truth takes translational initial state from
    /// [`SpacecraftState`] and uses this gravitational parameter for the
    /// two-body translational base.
    Coupled { mu_km3_s2: f64 },
}

impl AdcsTruthConfig {
    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::AttitudeOnly { reference_orbit } => reference_orbit.validate(),
            Self::Coupled { mu_km3_s2 } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(
                        "ADCS coupled truth mu_km3_s2 must be finite and positive",
                    ));
                }
                Ok(())
            }
        }
    }
}

/// ADCS component behavior that is compiled from canonical spacecraft hardware
/// and initial object state.
#[derive(Debug, Clone)]
pub struct AdcsSpacecraftConfig {
    /// Attitude truth mode.
    pub truth: AdcsTruthConfig,
    /// Environmental torque models applied by the rigid-body truth dynamics.
    pub torques: Vec<TorqueModelConfig>,
    /// Simulation control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Estimator configuration.
    pub estimator: EstimatorConfig,
    /// AOCS environment model.
    pub environment: AocsEnvironmentSpec,
    /// Guidance mode timeline.
    pub guidance: ModeTimeline,
    /// Controller configuration.
    pub controller: ControllerConfig,
    /// Torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Truth-segment integrator configuration.
    pub integrator: IntegratorConfig,
    /// Optional slew shaping for guidance transitions.
    pub slew: Option<SlewConfig>,
    /// Optional CMG steering allocator.
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Optional momentum manager.
    pub momentum_manager: Option<MomentumManagerConfig>,
    /// Master determinism seed.
    pub seed: u64,
}

impl AdcsSpacecraftConfig {
    fn validate(&self) -> LeibnizResult<()> {
        self.truth.validate()?;
        for torque in &self.torques {
            torque.validate()?;
        }
        if !self.control_dt_s.is_finite() || self.control_dt_s <= 0.0 {
            return Err(LeibnizError::validation(
                "ADCS component control_dt_s must be finite and positive",
            ));
        }
        if self.tick_count == 0 {
            return Err(LeibnizError::validation(
                "ADCS component tick_count must be at least 1",
            ));
        }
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
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        simulation_start_s: f64,
    ) -> LeibnizResult<AocsSimulationRequest> {
        self.validate()?;
        validate_adcs_state_time(initial_state.time(), simulation_start_s)?;
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require spacecraft.attitude",
            )
        })?;
        let layout = match initial_state.state_layout() {
            StateLayout::RigidBody(layout) => layout,
            other => {
                return Err(LeibnizError::validation(format!(
                    "spacecraft-derived ADCS components require a RigidBody initial_state layout, got {other:?}",
                )));
            }
        };
        match (&self.truth, layout.coupled()) {
            (AdcsTruthConfig::AttitudeOnly { .. }, false)
            | (AdcsTruthConfig::Coupled { .. }, true) => {}
            (AdcsTruthConfig::AttitudeOnly { .. }, true) => {
                return Err(LeibnizError::validation(
                    "ADCS attitude-only truth requires an attitude-only RigidBody state layout",
                ));
            }
            (AdcsTruthConfig::Coupled { .. }, false) => {
                return Err(LeibnizError::validation(
                    "ADCS coupled truth requires a coupled RigidBody state layout",
                ));
            }
        }

        let q0_bi = initial_state.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require initial_state.attitude",
            )
        })?;
        let omega0_b_rad_s = initial_state.angular_rate().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require initial_state.angular_rate",
            )
        })?;
        let wheel_count = layout.wheel_count();
        let gimbal_count = layout.gimbal_count();
        let additional = initial_state.additional_state();
        if additional.len() != wheel_count + gimbal_count {
            return Err(LeibnizError::validation(format!(
                "spacecraft-derived ADCS state requires {} wheel/gimbal additional values, got {}",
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
                "spacecraft-derived ADCS components do not yet support non-zero initial CMG gimbal angles",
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
            rcs: spacecraft.propulsion().cloned(),
        };
        let sensors = SensorSuiteSpec {
            gyros: attitude.gyros().to_vec(),
            star_trackers: attitude.star_trackers().to_vec(),
            magnetometers: attitude.magnetometers().to_vec(),
            sun_sensors: attitude.sun_sensors().to_vec(),
            orbit: attitude.orbit_knowledge().cloned(),
        };
        let (reference_orbit, coupled) = match &self.truth {
            AdcsTruthConfig::AttitudeOnly { reference_orbit } => {
                (Some(reference_orbit.clone()), None)
            }
            AdcsTruthConfig::Coupled { mu_km3_s2 } => {
                let (r0_km, v0_km_s) = initial_state.translational_components()?;
                (
                    None,
                    Some(CoupledTruthConfig {
                        mu_km3_s2: *mu_km3_s2,
                        r0_km,
                        v0_km_s,
                        mass0_kg: initial_state.mass_kg(),
                    }),
                )
            }
        };

        Ok(AocsSimulationRequest {
            rigid_body: RigidBodySpec {
                mass_properties: attitude.mass_properties().clone(),
                layout,
                torques: self.torques.clone(),
                reference_orbit,
                actuators: Some(actuators),
            },
            q0_bi,
            omega0_b_rad_s,
            wheel_momenta0_nms,
            t_start_s: simulation_start_s,
            control_dt_s: self.control_dt_s,
            tick_count: self.tick_count,
            estimator: self.estimator.clone(),
            sensors,
            environment: self.environment.clone(),
            guidance: self.guidance.clone(),
            controller: self.controller.clone(),
            allocator: self.allocator.clone(),
            integrator: self.integrator,
            slew: self.slew.clone(),
            cmg_allocator: self.cmg_allocator.clone(),
            momentum_manager: self.momentum_manager.clone(),
            coupled,
            seed: self.seed,
        })
    }
}

/// ADCS component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct AdcsComponentConfig {
    source: AdcsComponentSource,
}

#[derive(Debug, Clone)]
enum AdcsComponentSource {
    Spacecraft(AdcsSpacecraftConfig),
    FrozenRequest(Box<AocsSimulationRequest>),
}

impl AdcsComponentConfig {
    /// Build an ADCS config whose hardware and initial truth state come from
    /// the modeled spacecraft object.
    pub fn from_spacecraft(config: AdcsSpacecraftConfig) -> Self {
        Self {
            source: AdcsComponentSource::Spacecraft(config),
        }
    }

    /// Bridge a frozen standalone ADCS request into the unified component
    /// config. This preserves existing callers while keeping the simulation
    /// component boundary typed as a component config instead of a request.
    pub fn from_frozen_request(request: AocsSimulationRequest) -> Self {
        Self {
            source: AdcsComponentSource::FrozenRequest(Box::new(request)),
        }
    }

    pub(crate) fn t_start_s(&self, simulation_start_s: f64) -> f64 {
        match &self.source {
            AdcsComponentSource::Spacecraft(_) => simulation_start_s,
            AdcsComponentSource::FrozenRequest(request) => request.t_start_s,
        }
    }

    pub(crate) fn control_dt_s(&self) -> f64 {
        match &self.source {
            AdcsComponentSource::Spacecraft(config) => config.control_dt_s,
            AdcsComponentSource::FrozenRequest(request) => request.control_dt_s,
        }
    }

    pub(crate) fn tick_count(&self) -> usize {
        match &self.source {
            AdcsComponentSource::Spacecraft(config) => config.tick_count,
            AdcsComponentSource::FrozenRequest(request) => request.tick_count,
        }
    }

    pub(crate) fn validate(&self) -> LeibnizResult<()> {
        match &self.source {
            AdcsComponentSource::Spacecraft(config) => config.validate(),
            AdcsComponentSource::FrozenRequest(request) => {
                request.as_ref().clone().validate().map(|_| ())
            }
        }
    }

    pub(crate) fn compile_request(
        &self,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        simulation_start_s: f64,
    ) -> LeibnizResult<AocsSimulationRequest> {
        match &self.source {
            AdcsComponentSource::FrozenRequest(request) => Ok(request.as_ref().clone()),
            AdcsComponentSource::Spacecraft(config) => {
                config.compile_request(spacecraft, initial_state, simulation_start_s)
            }
        }
    }
}

impl From<AocsSimulationRequest> for AdcsComponentConfig {
    fn from(request: AocsSimulationRequest) -> Self {
        Self::from_frozen_request(request)
    }
}

impl From<AdcsSpacecraftConfig> for AdcsComponentConfig {
    fn from(config: AdcsSpacecraftConfig) -> Self {
        Self::from_spacecraft(config)
    }
}

fn validate_adcs_state_time(time: &TimeTag, simulation_start_s: f64) -> LeibnizResult<()> {
    let state_time_s = match time {
        TimeTag::EphemerisTime(value)
        | TimeTag::RelativeSeconds(value)
        | TimeTag::Nondimensional(value) => *value,
    };
    if (state_time_s - simulation_start_s).abs() > 1.0e-9 {
        return Err(LeibnizError::validation(format!(
            "spacecraft-derived ADCS initial_state time {state_time_s} must match simulation start {simulation_start_s}",
        )));
    }
    Ok(())
}
