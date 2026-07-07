//! ADCS component configuration for the unified simulation API.

use std::{any::Any, num::NonZeroU32};

use super::{
    ComponentClockRequirement, ComponentCommandOutputs, ComponentObjectStateRole,
    SpacecraftComponentBlueprint,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, ObjectStateStore,
        SimulationComponent, SimulationPhase, SimulationTickContext, StateChannel, StateUnitOfWork,
        clock::ClockPlan,
        dynamics::{
            ComponentTruthSource, advance_object_state_driven_runtime,
            finish_object_state_driven_runtime, object_state_reads_for_truth_source,
        },
    },
};
use crate::{
    adcs::{
        AocsComponentRunRequest, AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig,
        CoupledTruthConfig, EstimatorConfig, ModeTimeline, MomentumManagerConfig, SensorSuiteSpec,
        SlewConfig, WheelAllocatorConfig,
        simulation::{AocsComponentCompiler, AocsLaneRuntime},
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig},
        integrators::IntegratorConfig,
    },
    environment::magnetics::MagneticFieldConfig,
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
    /// Truth-side magnetic field physically seen by magnetorquers.
    pub truth_magnetic_field: Option<MagneticFieldConfig>,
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
        if let Some(field) = &self.truth_magnetic_field {
            field.validate()?;
        }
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
    ) -> LeibnizResult<AocsComponentRunRequest> {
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

        let magnetic_field = match (
            attitude.magnetorquers().is_empty(),
            self.truth_magnetic_field,
        ) {
            (true, None) => None,
            (true, Some(_)) => {
                return Err(LeibnizError::validation(
                    "ADCS truth_magnetic_field requires spacecraft.attitude.magnetorquers",
                ));
            }
            (false, field) => field,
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

        Ok(AocsComponentRunRequest {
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
    config: AdcsSpacecraftConfig,
}

impl AdcsComponentConfig {
    /// Build an ADCS config whose hardware and initial truth state come from
    /// the modeled spacecraft object.
    pub fn from_spacecraft(config: AdcsSpacecraftConfig) -> Self {
        Self { config }
    }

    pub(crate) fn clock_requirement(&self, simulation_start_s: f64) -> ComponentClockRequirement {
        ComponentClockRequirement::new(
            simulation_start_s,
            self.config.control_dt_s,
            self.config.tick_count,
        )
    }

    pub(crate) fn validate(&self) -> LeibnizResult<()> {
        self.config.validate()
    }

    pub(crate) fn compile_request(
        &self,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        simulation_start_s: f64,
    ) -> LeibnizResult<AocsComponentRunRequest> {
        self.config
            .compile_request(spacecraft, initial_state, simulation_start_s)
    }
}

impl SpacecraftComponentBlueprint for AdcsComponentConfig {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn kind(&self) -> ComponentKind {
        ComponentKind::Adcs
    }

    fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        Some(AdcsComponentConfig::clock_requirement(
            self,
            simulation_start_s,
        ))
    }

    fn object_state_role(&self) -> ComponentObjectStateRole {
        ComponentObjectStateRole::InternalFallback
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        ComponentCommandOutputs::actuator_only()
    }

    fn validate(&self) -> LeibnizResult<()> {
        AdcsComponentConfig::validate(self)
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

pub(in crate::simulation) struct AdcsComponent {
    contract: ComponentContract,
    runtime: Option<AocsLaneRuntime>,
    state_template: SpacecraftState,
    truth_source: ComponentTruthSource,
}

impl AdcsComponent {
    pub(in crate::simulation) fn prepare(
        component_id: String,
        config: AdcsComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        clock: &ClockPlan,
        truth_source: ComponentTruthSource,
    ) -> LeibnizResult<Self> {
        let requirement = config.clock_requirement(clock.t_start_s());
        let request = config.compile_request(spacecraft, initial_state, clock.t_start_s())?;
        clock.require_component_grid("ADCS", requirement)?;
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let validated = request.validate()?;
        let prepared = AocsComponentCompiler::prepare(validated)?;
        let runtime = AocsLaneRuntime::new(prepared)?;
        let mut writes = vec![
            StateChannel::Actuation,
            StateChannel::Attitude,
            StateChannel::Diagnostics,
        ];
        if truth_source.publishes_object_state() {
            writes.insert(0, StateChannel::ObjectState);
        }
        let reads = object_state_reads_for_truth_source(truth_source);
        let mut contract = ComponentContract::new(
            component_id,
            ComponentKind::Adcs,
            SimulationPhase::Control,
            ComponentCadence::ControlTick {
                dt_s: control_dt_s,
                tick_count,
            },
            reads,
            writes,
        );
        // K1: surface the runtime's interior gyro sub-grid as a declared
        // sub-cadence (multiplicity 1 means no interior sub-grid — declare
        // nothing). Declaration only; execution is unchanged.
        let interior_multiplicity = runtime.interior_multiplicity();
        if interior_multiplicity > 1 {
            contract = contract.with_sub_cadence(
                NonZeroU32::new(interior_multiplicity as u32)
                    .expect("interior multiplicity > 1 is a valid NonZeroU32"),
            );
        }
        Ok(Self {
            contract,
            runtime: Some(runtime),
            state_template: initial_state.clone(),
            truth_source,
        })
    }
}

impl SimulationComponent for AdcsComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed after it was finalized")
        })?;
        let state_sample = advance_object_state_driven_runtime(
            runtime,
            &self.contract,
            "ADCS",
            self.truth_source,
            &self.state_template,
            context,
            writes,
        )?;
        let advanced = state_sample.is_some();
        if let Some(sample) = state_sample {
            let actuator_commands = runtime.last_actuator_commands().cloned().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "ADCS component '{}' advanced tick {} without publishing actuator commands",
                    self.contract.id(),
                    context.tick().index
                ))
            })?;
            writes.put_actuator_command_sample(
                self.contract.id().to_string(),
                context.tick().index,
                context.tick().time_s,
                actuator_commands,
            );
            writes.put_component_state_sample(
                StateChannel::Attitude,
                self.contract.id().to_string(),
                sample.sample_index,
                sample.time_s,
                sample.state_flat,
            );
        }
        Ok(advanced)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed more than once in one lane")
        })?;
        let response = finish_object_state_driven_runtime(
            runtime,
            &self.contract,
            "ADCS",
            self.truth_source,
            &self.state_template,
            state,
            writes,
        )?;
        writes.put_component_output(ComponentOutput::new(
            self.contract.id().to_string(),
            ComponentKind::Adcs,
            StateChannel::Attitude,
            response,
        ));
        Ok(())
    }
}
