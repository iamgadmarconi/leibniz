//! RPO component configuration for the unified simulation API.
//!
//! K4 pure-FSW cutover: the RPO component owns no truth. Chaser truth models
//! (two-body base, rigid-body layout realization, torques, truth magnetic
//! field) are lane properties (see [`crate::simulation::lane_dynamics`]); the
//! RPO component reads the kernel-published `ObjectState`, the lane's dense
//! `TrajectoryInterval` (gyro sub-tick sensing), the dynamics-located safety
//! events, and the target lane's trajectory (cross-object), runs the RPO FSW
//! stack, and stages actuator + translational commands (the resolved
//! inertial delta-v is the ONLY burn realization channel) plus telemetry.
//! The component never writes `StateChannel::ObjectState`; lane truth comes
//! from the lane dynamics component.
//!
//! K5: FSW requests carry no truth seeds and no truth-segment integration
//! configuration; the lane dynamics component is the single writer of truth
//! and performs all truth integration.
//!
//! K6 (frozen convention 7): no component payload carries authoritative
//! absolute state. The per-tick `RelativeMotion` echo of the authoritative
//! object state was deleted; `StateChannel::RelativeMotion` carries
//! FSW-derived telemetry only (the finalize-staged
//! `RpoComponentRunResponse`), and the kernel `ObjectState`/`Trajectory`
//! trace is the only authoritative surface.

use std::{num::NonZeroU32, sync::Arc};

use super::{
    ComponentClockRequirement, RpoOutputResources, SimulatedObjectId,
    SimulationComponentOutputResources, SimulationComponentOutputWork,
    fsw::{
        FswSpacecraftInputs, FswSpacecraftUse, PhysicalFswStateRole,
        require_authoritative_sample_at_tick, validate_physical_simulation_time,
    },
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, ComponentStateReader,
        ComponentTickOutcome, CrossObjectStateRead, SimulationComponent, SimulationPhase,
        SimulationTickContext, StatePort, StateReadDependency, StateUnitOfWork, clock::ClockPlan,
        compile::ObjectSourceCatalog,
    },
    trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID,
};
use crate::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig, EstimatorConfig,
        MomentumManagerConfig, SlewConfig, WheelAllocatorConfig, simulation::FswTrajectoryInterval,
    },
    dynamics::rpo::{
        LocatedSafetyEvent, MAX_RPO_PHASES, RelativeNavConfig, RelativeState, RpoAbortPolicy,
        RpoBurnModelConfig, RpoChaserConfig, RpoComponentRunRequest, RpoDockingConfig,
        RpoPhaseSpec, RpoTargetAttitudeConfig, RpoTargetConfig, SafetyConfig, TargetAttitudeSource,
        TrajectoryTargetEphemeris, ViolationPolicy,
        simulation::{PreparedRpoComponentRun, RpoComponentCompiler, RpoFswRuntime},
    },
    mission::spacecraft::{
        DockingPort, MAX_SPACECRAFT_ITEM_NAME_BYTES, Spacecraft, SpacecraftState,
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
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
        /// Optional scripted target-attitude override. When absent, the RPO
        /// component consumes the target lane's authoritative attitude and
        /// angular rate.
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
                    && (name.trim().is_empty() || name.len() > MAX_SPACECRAFT_ITEM_NAME_BYTES)
                {
                    return Err(LeibnizError::validation(
                        "RPO target docking_port_name must be non-empty and within the spacecraft item-name byte limit",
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
///
/// K5 frozen field set: FSW, guidance, and safety configuration only. Truth
/// models (coupled two-body base, torques, truth magnetic field, and the
/// truth-segment integration configuration) are lane properties and no
/// longer live here.
#[derive(Debug, Clone)]
pub struct RpoSpacecraftConfig {
    /// Target source resolved from the simulation object catalog.
    pub target: RpoTargetSource,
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
        if self.phases.is_empty() {
            return Err(LeibnizError::validation(
                "RPO component requires at least one phase",
            ));
        }
        if self.phases.len() > MAX_RPO_PHASES {
            return Err(LeibnizError::validation(format!(
                "RPO component declares {} phases, exceeding the supported limit of {MAX_RPO_PHASES}",
                self.phases.len()
            )));
        }
        for phase in &self.phases {
            phase.validate()?;
        }
        self.abort.validate()?;
        if let Some(index) = self.abort.abort_phase_index
            && index >= self.phases.len()
        {
            return Err(LeibnizError::validation(format!(
                "RPO component abort_phase_index {index} is out of range for {} phases",
                self.phases.len()
            )));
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
        target: (&Spacecraft, &SpacecraftState),
        scenario_epoch_et: Option<f64>,
        simulation_start_s: f64,
    ) -> LeibnizResult<RpoComponentRunRequest> {
        self.validate()?;
        validate_physical_simulation_time(
            PhysicalFswStateRole::RpoChaser,
            chaser_initial_state.time(),
            scenario_epoch_et,
            simulation_start_s,
        )?;
        let (target_spacecraft, target_initial_state) = target;
        validate_physical_simulation_time(
            PhysicalFswStateRole::RpoTarget,
            target_initial_state.time(),
            scenario_epoch_et,
            simulation_start_s,
        )?;
        let target_config = self.compile_target(target_spacecraft, target_initial_state)?;
        let chaser_config =
            self.compile_chaser(chaser_spacecraft, chaser_initial_state, &target_config)?;

        Ok(RpoComponentRunRequest {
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
        if attitude.is_none() {
            target_initial_state.attitude().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "RPO target object '{}' must carry authoritative attitude when no scripted override is configured",
                    self.target.object_id().as_str(),
                ))
            })?;
            target_initial_state.angular_rate().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "RPO target object '{}' must carry authoritative angular rate when no scripted override is configured",
                    self.target.object_id().as_str(),
                ))
            })?;
        }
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
            object_id: self.target.object_id().as_str().to_string(),
            mu_km3_s2: *mu_km3_s2,
            r0_km,
            v0_km_s,
            attitude_override: attitude.clone(),
            port,
        })
    }

    fn compile_chaser(
        &self,
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: &RpoTargetConfig,
    ) -> LeibnizResult<RpoChaserConfig> {
        let FswSpacecraftInputs {
            rigid_body,
            sensors,
            translational_state: Some((chaser_r0_km, chaser_v0_km_s)),
        } = FswSpacecraftInputs::lower(
            chaser_spacecraft,
            chaser_initial_state,
            FswSpacecraftUse::RpoChaser,
        )?
        else {
            return Err(LeibnizError::validation(
                "spacecraft-derived RPO chaser common inputs require coupled translational state",
            ));
        };
        let relative = RelativeState::compute_translational(
            target.r0_km,
            target.v0_km_s,
            chaser_r0_km,
            chaser_v0_km_s,
        )?;

        Ok(RpoChaserConfig {
            rigid_body,
            r0_lvlh_km: relative.position_lvlh_km,
            v0_lvlh_km_s: relative.velocity_lvlh_km_s,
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

/// Safety-event arming contract handed from an RPO config to its lane's
/// dynamics component at compile time (K4).
#[derive(Debug, Clone)]
pub(crate) struct RpoDynamicsSafetyArming {
    pub(crate) target_object_id: String,
    pub(crate) safety: SafetyConfig,
}

/// RPO component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct RpoComponentConfig {
    config: Box<RpoSpacecraftConfig>,
}

impl RpoComponentConfig {
    /// Build an RPO config whose chaser hardware/state and target state come
    /// from modeled simulation spacecraft objects.
    pub fn from_spacecraft(config: RpoSpacecraftConfig) -> Self {
        Self {
            config: Box::new(config),
        }
    }

    pub(crate) fn target_object_id(&self) -> &SimulatedObjectId {
        self.config.target.object_id()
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

    pub(crate) fn armable_safety_condition_count(&self) -> usize {
        self.config
            .safety
            .conditions
            .iter()
            .filter(|condition| {
                matches!(
                    condition.policy(),
                    ViolationPolicy::Abort | ViolationPolicy::Terminate
                )
            })
            .count()
    }

    pub(crate) fn output_work(
        &self,
        spacecraft: &Spacecraft,
        component_id_bytes: usize,
    ) -> LeibnizResult<SimulationComponentOutputWork> {
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "simulation RPO output descriptor requires spacecraft attitude hardware",
            )
        })?;
        let gyro_count = attitude.gyros().len();
        let sensor_count = gyro_count
            .checked_add(attitude.star_trackers().len())
            .and_then(|value| value.checked_add(attitude.magnetometers().len()))
            .and_then(|value| value.checked_add(attitude.sun_sensors().len()))
            .and_then(|value| value.checked_add(usize::from(attitude.orbit_knowledge().is_some())))
            .ok_or_else(|| {
                LeibnizError::validation("simulation RPO output sensor-count arithmetic overflow")
            })?;
        let gyro_interior_multiplicity = crate::adcs::validated_gyro_interior_multiplicity(
            attitude.gyros(),
            self.config.control_dt_s,
            "simulation RPO output descriptor",
        )? as usize;
        let phase_profile_point_count =
            self.config.phases.iter().try_fold(0usize, |total, phase| {
                total
                    .checked_add(phase.attitude.profile_point_count())
                    .and_then(|value| value.checked_add(phase.translational.profile_point_count()))
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "simulation RPO guidance profile-point count arithmetic overflow",
                        )
                    })
            })?;
        let profile_point_count = phase_profile_point_count
            .checked_add(self.config.safety.profile_point_count()?)
            .ok_or_else(|| {
                LeibnizError::validation("simulation RPO profile-point count arithmetic overflow")
            })?;
        let exit_rule_count = self.config.phases.iter().try_fold(0usize, |total, phase| {
            total.checked_add(phase.exit.len()).ok_or_else(|| {
                LeibnizError::validation("simulation RPO exit-rule count arithmetic overflow")
            })
        })?;
        Ok(SimulationComponentOutputWork::rpo(RpoOutputResources {
            component: SimulationComponentOutputResources {
                tick_count: self.config.tick_count,
                component_id_bytes,
                sensor_count,
                gyro_count,
                gyro_interior_multiplicity,
            },
            phase_count: self.config.phases.len(),
            exit_rule_count,
            profile_point_count,
            safety_condition_count: self.config.safety.conditions.len(),
            docking: self.config.docking.is_some(),
            passive_abort: self.config.safety.passive_abort.is_some(),
        }))
    }

    pub(crate) fn compile_request(
        &self,
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: (&Spacecraft, &SpacecraftState),
        scenario_epoch_et: Option<f64>,
        simulation_start_s: f64,
    ) -> LeibnizResult<RpoComponentRunRequest> {
        self.config.compile_request(
            chaser_spacecraft,
            chaser_initial_state,
            target,
            scenario_epoch_et,
            simulation_start_s,
        )
    }

    /// Some iff at least one safety condition has an armable policy
    /// (Abort or Terminate; Log never arms — mirrors SafetyMonitor::armed_snapshot).
    pub(crate) fn dynamics_safety_arming(&self) -> Option<RpoDynamicsSafetyArming> {
        let armable = self.config.safety.conditions.iter().any(|condition| {
            matches!(
                condition.policy(),
                ViolationPolicy::Abort | ViolationPolicy::Terminate
            )
        });
        if !armable {
            return None;
        }
        Some(RpoDynamicsSafetyArming {
            target_object_id: self.config.target.object_id().as_str().to_string(),
            safety: self.config.safety.clone(),
        })
    }
}

impl From<RpoSpacecraftConfig> for RpoComponentConfig {
    fn from(config: RpoSpacecraftConfig) -> Self {
        Self::from_spacecraft(config)
    }
}

pub(in crate::simulation) struct RpoComponent {
    contract: ComponentContract,
    prepared: Option<PreparedRpoComponentRun>,
    runtime: Option<RpoFswRuntime>,
    target_object_id: String,
    target_attitude_source: TargetAttitudeSource,
    target_port: Option<DockingPort>,
    /// Consumed-count cursor over the lane's append-ordered dynamics-located
    /// event history (`located_event_samples`).
    located_events_consumed: usize,
}

impl RpoComponent {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub(in crate::simulation) fn prepare(
        component_id: String,
        config: RpoComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        scenario_epoch_et: Option<f64>,
        catalog: &ObjectSourceCatalog,
        clock: &ClockPlan,
    ) -> LeibnizResult<Self> {
        let requirement = config.clock_requirement(clock.t_start_s());
        let target_id = config.target_object_id();
        let target = catalog.get(target_id.as_str()).ok_or_else(|| {
            LeibnizError::validation(format!(
                "spacecraft-derived RPO component target object '{}' was not found in the simulation spec",
                target_id.as_str(),
            ))
        })?;
        let request = config.compile_request(
            spacecraft,
            initial_state,
            (&target.spacecraft, &target.initial_state),
            scenario_epoch_et,
            clock.t_start_s(),
        )?;
        let target_object_id = target_id.as_str().to_string();
        let target_attitude_source = match &request.target.attitude_override {
            Some(RpoTargetAttitudeConfig::Scripted(mode)) => {
                TargetAttitudeSource::Scripted(mode.clone())
            }
            None => TargetAttitudeSource::AuthoritativeState,
        };
        let target_port = request.target.port.clone();
        clock.require_component_grid("RPO", requirement)?;
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let validated = request.validate()?;
        let prepared = RpoComponentCompiler::prepare(validated)?;
        // K2: the target's dynamics component runs in the Integrate phase (last),
        // so its interval is no longer same-tick-visible at Guidance. The
        // execution seed + one-interval lookahead guarantee the latest
        // committed interval is [t_k, t_{k+1}] at every phase of tick k, so a
        // latest-available read observes byte-identical interval content.
        let cross_object_reads = vec![
            CrossObjectStateRead::new(
                target_object_id.clone(),
                StatePort::object_state(SYNTHESIZED_DYNAMICS_COMPONENT_ID),
            ),
            CrossObjectStateRead::new(
                target_object_id.clone(),
                StatePort::trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID),
            ),
        ];
        // K4 pure-FSW contract: reads = the authoritative boundary state, the
        // own-lane dense interval (gyro sub-tick sensing; exempt from the
        // same-tick gate because the lane's dynamics component writes it), and
        // the dynamics-located safety events (a latest-available read of the
        // previous tick's events; the lane's dynamics component at Integrate
        // is the producer the local gate checks). Writes never include
        // ObjectState. K6 (frozen convention 7): the RelativeMotion channel
        // carries FSW-derived telemetry only — the finalize-staged component
        // response — never a per-tick echo of the authoritative object state.
        let reads = vec![
            StateReadDependency::new(StatePort::object_state(SYNTHESIZED_DYNAMICS_COMPONENT_ID)),
            StateReadDependency::new(StatePort::trajectory_interval(
                SYNTHESIZED_DYNAMICS_COMPONENT_ID,
            )),
            StateReadDependency::new(StatePort::located_event(SYNTHESIZED_DYNAMICS_COMPONENT_ID)),
        ];
        let writes = vec![
            StatePort::translational_command(component_id.as_str()),
            StatePort::actuator_command(component_id.as_str()),
            StatePort::event_arming(component_id.as_str()),
            StatePort::rpo_output(component_id.as_str()),
        ];
        let mut contract = ComponentContract::new(
            component_id.as_str(),
            ComponentKind::Rpo,
            SimulationPhase::Guidance,
            ComponentCadence::ControlTick {
                dt_s: control_dt_s,
                tick_count,
            },
            reads,
            writes,
        )
        .with_cross_object_reads(cross_object_reads);
        // Surface the runtime's interior gyro sub-grid as a declared
        // sub-cadence (multiplicity 1 means no interior sub-grid — declare
        // nothing) so the lane dynamics component folds the matching interior
        // grid into its dense trajectory intervals.
        let interior_multiplicity = prepared.interior_multiplicity();
        if interior_multiplicity > 1 {
            contract = contract.with_sub_cadence(
                NonZeroU32::new(interior_multiplicity as u32)
                    .expect("interior multiplicity > 1 is a valid NonZeroU32"),
            );
        }
        Ok(Self {
            contract,
            prepared: Some(prepared),
            runtime: None,
            target_object_id,
            target_attitude_source,
            target_port,
            located_events_consumed: 0,
        })
    }

    fn target_ephemeris_from_context(
        &self,
        context: SimulationTickContext<'_>,
    ) -> LeibnizResult<Box<dyn crate::dynamics::rpo::TargetEphemeris>> {
        let target_object_id = &self.target_object_id;
        let target_state = context
            .simulation_state()
            .object_state(target_object_id.as_str())?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' target object '{}' was absent from the simulation snapshot",
                    self.contract.id(),
                    target_object_id
                ))
            })?;
        let tick = context.tick();
        target_state.require_lane_valid_at(tick.time_s)?;
        let target_sample = target_state
            .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' requires target object '{}' authoritative state at tick {} (t={} s)",
                    self.contract.id(),
                    target_object_id,
                    tick.index,
                    tick.time_s,
                ))
            })?;
        require_authoritative_sample_at_tick(
            self.contract.id(),
            target_sample.time_s,
            tick.index,
            tick.time_s,
        )?;
        if matches!(
            &self.target_attitude_source,
            TargetAttitudeSource::AuthoritativeState
        ) {
            target_sample.state.attitude().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' target object '{}' has no authoritative attitude at tick {}",
                    self.contract.id(),
                    target_object_id,
                    tick.index,
                ))
            })?;
            target_sample.state.angular_rate().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' target object '{}' has no authoritative angular rate at tick {}",
                    self.contract.id(),
                    target_object_id,
                    tick.index,
                ))
            })?;
        }
        let interval = target_state
            .latest_trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' requires target object '{}' trajectory interval at tick {} (t={} s)",
                    self.contract.id(),
                    target_object_id,
                    tick.index,
                    tick.time_s
                ))
            })?;
        if tick.time_s < interval.start_time_s - ClockPlan::ENDPOINT_TOL_S
            || tick.time_s > interval.end_time_s + ClockPlan::ENDPOINT_TOL_S
        {
            return Err(LeibnizError::runtime(format!(
                "RPO component '{}' target interval [{}, {}] s does not cover tick {} at {} s",
                self.contract.id(),
                interval.start_time_s,
                interval.end_time_s,
                tick.index,
                tick.time_s
            )));
        }
        let ephemeris = TrajectoryTargetEphemeris::new(
            Arc::clone(&interval.trajectory),
            self.target_attitude_source.clone(),
            self.target_port.clone(),
        )?;
        Ok(Box::new(ephemeris))
    }
}

impl SimulationComponent for RpoComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn initialize(
        &mut self,
        _environment: &super::kernel::environment::ResolvedSimulationEnvironment,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let prepared = self.prepared.take().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' lost its prepared runtime before execution initialization",
                self.contract.id()
            ))
        })?;
        self.runtime = Some(RpoFswRuntime::new(prepared)?);
        Ok(())
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<ComponentTickOutcome> {
        let tick = context.tick();
        let snapshot = context.local_state();
        snapshot.require_lane_valid_at(tick.time_s)?;

        // Observe newly-appended dynamics-located safety events FIRST (they
        // belong to the previous tick's integrated segment): a Terminate hit
        // latches the early outcome before this tick runs, and an Abort hit
        // sets the forced abort consumed by this tick's sequencer step. When
        // an early outcome latches here, the target ephemeris deliberately
        // stays at the previous tick's interval, which covers the refined
        // event time for the terminal rows.
        {
            let runtime = self.runtime.as_mut().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' ticked before execution initialization",
                    self.contract.id()
                ))
            })?;
            let located = snapshot.located_event_samples(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?;
            if self.located_events_consumed < located.len() {
                runtime.observe_located_safety_events(
                    located[self.located_events_consumed..]
                        .iter()
                        .map(|sample| {
                            let sample = sample.as_ref();
                            LocatedSafetyEvent::new(
                                sample.time_s,
                                sample.event_index,
                                &sample.event_id,
                                sample.value,
                                &sample.state_flat,
                            )
                        }),
                )?;
                self.located_events_consumed = located.len();
            }
            if runtime.terminal_outcome_latched() {
                return Ok(ComponentTickOutcome::Complete);
            }
        }

        let target_ephemeris = self.target_ephemeris_from_context(context)?;
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' ticked before execution initialization",
                self.contract.id()
            ))
        })?;
        runtime.set_target_ephemeris(target_ephemeris);

        let object_sample = snapshot
            .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' requires authoritative object state at tick {} (t={} s)",
                    self.contract.id(),
                    tick.index,
                    tick.time_s
                ))
            })?;
        require_authoritative_sample_at_tick(
            self.contract.id(),
            object_sample.time_s,
            tick.index,
            tick.time_s,
        )?;
        let object_flat = object_sample.state.to_state_vector();
        let object_time_s = object_sample.time_s;
        let latest_interval =
            snapshot.latest_trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?;
        let fsw_interval = latest_interval.map(|interval| {
            FswTrajectoryInterval::new(interval.end_time_s, interval.trajectory.as_ref())
        });

        let advanced = runtime.advance_tick(
            tick.index,
            tick.time_s,
            &object_flat,
            object_time_s,
            fsw_interval.as_ref(),
        )?;
        if advanced {
            let translational_command =
                runtime.last_translational_command().ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "RPO component '{}' advanced tick {} without publishing a translational command",
                        self.contract.id(),
                        tick.index
                    ))
                })?;
            let actuator_commands = runtime.last_actuator_commands().cloned().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' advanced tick {} without publishing actuator commands",
                    self.contract.id(),
                    tick.index
                ))
            })?;
            // The staged resolved inertial delta-v is the ONLY burn
            // realization channel: the lane dynamics component applies it at
            // the anchored tick boundary (apply_inertial_delta_v).
            writes.put_translational_command_sample(
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                translational_command,
                runtime.last_resolved_delta_v_inertial_km_s(),
            );
            writes.put_actuator_command_sample(
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                actuator_commands,
            );
            // Per-tick armed-condition declaration for the lane dynamics
            // component's in-segment safety events. Published only on
            // advanced ticks, so a stale sample after an early outcome
            // naturally disarms the segment integration.
            writes.put_event_arming_sample(
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                runtime.armed_safety_condition_indices(),
            );
            // K6: the per-tick RelativeMotion echo of the authoritative
            // object state was deleted (frozen convention 7 — no component
            // payload carries authoritative absolute state); the kernel
            // ObjectState/Trajectory trace is the only authoritative surface.
        }
        Ok(if advanced {
            ComponentTickOutcome::Continue
        } else {
            ComponentTickOutcome::Complete
        })
    }

    fn finalize(
        self: Box<Self>,
        state: ComponentStateReader<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let Self {
            contract,
            runtime,
            located_events_consumed,
            ..
        } = *self;
        let mut runtime = runtime.ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' finalized before execution initialization",
                contract.id()
            ))
        })?;
        // Consume any located events not yet observed by a tick (the FINAL
        // tick's integrated segment has no successor tick), so a
        // final-segment armed hit keeps outcome parity (Terminate ->
        // KozViolation at the refined event time; Abort -> latched record).
        let located = state.located_event_samples(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?;
        if located_events_consumed < located.len() {
            runtime.observe_located_safety_events(
                located[located_events_consumed..].iter().map(|sample| {
                    let sample = sample.as_ref();
                    LocatedSafetyEvent::new(
                        sample.time_s,
                        sample.event_index,
                        &sample.event_id,
                        sample.value,
                        &sample.state_flat,
                    )
                }),
            )?;
        }
        let terminal = state
            .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' requires terminal authoritative object state during finalization",
                    contract.id()
                ))
            })?;
        let terminal_flat = terminal.state.to_state_vector();
        let response = runtime.finish(&terminal_flat, terminal.time_s)?;
        // K6: the staged response carries FSW-derived telemetry, the burn
        // ledger, and the outcome only — never authoritative absolute state.
        writes.put_component_output(ComponentOutput::rpo(contract.id().to_string(), response));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{PdGains, guidance::GuidanceModeConfig},
        dynamics::rpo::{
            KeepOutZoneShape, SafetyConditionSpec, ScriptedAttitudeMode,
            TranslationalGuidanceConfig,
        },
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
            spacecraft::{FrameSpec, PhysicalProperties, TimeTag},
        },
        runtime::rigid_body_layout::RigidBodyLayout,
    };

    fn rpo_component_config(safety: SafetyConfig) -> RpoComponentConfig {
        RpoComponentConfig::from_spacecraft(rpo_spacecraft_config(safety))
    }

    fn rpo_spacecraft_config(safety: SafetyConfig) -> RpoSpacecraftConfig {
        RpoSpacecraftConfig {
            target: RpoTargetSource::Object {
                object_id: SimulatedObjectId::new("rpo-target").expect("id valid"),
                mu_km3_s2: 398_600.441_8,
                attitude: Some(RpoTargetAttitudeConfig::Scripted(
                    ScriptedAttitudeMode::LvlhHold,
                )),
                docking_port_name: None,
            },
            phases: vec![RpoPhaseSpec {
                name: "coast".to_string(),
                translational: TranslationalGuidanceConfig::Coast,
                attitude: GuidanceModeConfig::LvlhHold,
                exit: Vec::new(),
                max_duration_s: None,
            }],
            abort: RpoAbortPolicy::default(),
            navigation: RelativeNavConfig::Truth,
            safety,
            docking: None,
            burn_model: RpoBurnModelConfig::Impulsive,
            control_dt_s: 1.0,
            tick_count: 4,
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
            seed: 7,
        }
    }

    fn koz_condition(policy: ViolationPolicy) -> SafetyConditionSpec {
        SafetyConditionSpec::KeepOutZone {
            shape: KeepOutZoneShape::Sphere { radius_km: 0.05 },
            policy,
        }
    }

    #[test]
    fn dynamics_safety_arming_is_none_without_armable_conditions() {
        let empty = rpo_component_config(SafetyConfig::default());
        assert!(empty.dynamics_safety_arming().is_none());

        let log_only = rpo_component_config(SafetyConfig {
            conditions: vec![koz_condition(ViolationPolicy::Log)],
            passive_abort: None,
        });
        assert!(
            log_only.dynamics_safety_arming().is_none(),
            "Log-policy conditions never arm in-segment events"
        );
    }

    #[test]
    fn dynamics_safety_arming_carries_target_and_full_safety_config() {
        let safety = SafetyConfig {
            conditions: vec![
                koz_condition(ViolationPolicy::Log),
                koz_condition(ViolationPolicy::Abort),
                koz_condition(ViolationPolicy::Terminate),
            ],
            passive_abort: None,
        };
        let config = rpo_component_config(safety.clone());

        let arming = config
            .dynamics_safety_arming()
            .expect("Abort/Terminate conditions must produce an arming contract");
        assert_eq!(arming.target_object_id, "rpo-target");
        assert_eq!(arming.safety, safety);
    }

    #[test]
    fn armable_safety_count_includes_only_abort_and_terminate_conditions() {
        let config = rpo_component_config(SafetyConfig {
            conditions: vec![
                koz_condition(ViolationPolicy::Log),
                koz_condition(ViolationPolicy::Abort),
                koz_condition(ViolationPolicy::Terminate),
            ],
            passive_abort: None,
        });
        assert_eq!(config.armable_safety_condition_count(), 2);
    }

    const MU_EARTH_KM3_S2: f64 = 398_600.441_8;
    const TARGET_R0_KM: [f64; 3] = [7000.0, 0.0, 0.0];

    fn target_v0_km_s() -> [f64; 3] {
        [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0]
    }

    fn mass_properties() -> MassProperties {
        MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds")
    }

    fn bare_spacecraft() -> Spacecraft {
        let physical =
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build");
        Spacecraft::new(physical).expect("spacecraft builds")
    }

    fn chaser_spacecraft() -> Spacecraft {
        let wheels: Vec<ReactionWheelSpec> = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            .iter()
            .enumerate()
            .map(|(index, &axis)| {
                ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect();
        let attitude = AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(wheels)
            .expect("attitude subsystem builds");
        bare_spacecraft()
            .with_attitude(attitude)
            .expect("spacecraft attitude builds")
    }

    fn target_state() -> SpacecraftState {
        target_state_at_time(TimeTag::EphemerisTime(0.0))
    }

    fn target_state_at_time(time: TimeTag) -> SpacecraftState {
        SpacecraftState::translational(
            time,
            FrameSpec::physical("J2000"),
            TARGET_R0_KM,
            target_v0_km_s(),
        )
        .expect("target state builds")
    }

    fn coupled_chaser_state(gimbal_count: u8, gimbal_angles: Vec<f64>) -> SpacecraftState {
        coupled_chaser_state_with_momenta(vec![0.0, 0.0, 0.0], gimbal_count, gimbal_angles)
    }

    fn coupled_chaser_state_with_momenta(
        wheel_momenta_nms: Vec<f64>,
        gimbal_count: u8,
        gimbal_angles: Vec<f64>,
    ) -> SpacecraftState {
        coupled_chaser_state_at_time(
            TimeTag::EphemerisTime(0.0),
            wheel_momenta_nms,
            gimbal_count,
            gimbal_angles,
        )
    }

    fn coupled_chaser_state_at_time(
        time: TimeTag,
        wheel_momenta_nms: Vec<f64>,
        gimbal_count: u8,
        gimbal_angles: Vec<f64>,
    ) -> SpacecraftState {
        SpacecraftState::rigid_body(
            time,
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(true, false, 3, gimbal_count).expect("coupled layout builds"),
            Some(([7000.1, 0.0, 0.0], target_v0_km_s())),
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            wheel_momenta_nms,
            gimbal_angles,
        )
        .expect("coupled chaser state builds")
    }

    /// K5 surviving-behavior pin: `compile_request` still derives the FSW
    /// a-priori LVLH anchor (`r0_lvlh_km`/`v0_lvlh_km_s`) from the chaser
    /// and target initial states via `RelativeState::compute_translational`
    /// (the anchor is FSW guidance knowledge, not authoritative truth).
    #[test]
    fn compile_request_derives_the_lvlh_guidance_anchor() {
        let config = rpo_spacecraft_config(SafetyConfig::default());
        let chaser = chaser_spacecraft();
        let chaser_state = coupled_chaser_state(0, Vec::new());
        let target = bare_spacecraft();
        let request = config
            .compile_request(
                &chaser,
                &chaser_state,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect("spacecraft-derived RPO request compiles");
        let expected = RelativeState::compute_translational(
            TARGET_R0_KM,
            target_v0_km_s(),
            [7000.1, 0.0, 0.0],
            target_v0_km_s(),
        )
        .expect("relative state computes");
        assert_eq!(request.chaser.r0_lvlh_km, expected.position_lvlh_km);
        assert_eq!(request.chaser.v0_lvlh_km_s, expected.velocity_lvlh_km_s);
    }

    #[test]
    fn request_preparation_rejects_nondimensional_rpo_chaser_state_time() {
        let chaser_state = coupled_chaser_state_at_time(
            TimeTag::Nondimensional(0.0),
            vec![0.0, 0.0, 0.0],
            0,
            Vec::new(),
        );
        let target = bare_spacecraft();
        let error = rpo_spacecraft_config(SafetyConfig::default())
            .compile_request(
                &chaser_spacecraft(),
                &chaser_state,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect_err("nondimensional chaser time must fail RPO preparation");

        assert!(error.to_string().contains("RPO chaser"));
        assert!(error.to_string().contains("Physical Simulation Time"));
    }

    #[test]
    fn request_preparation_rejects_nondimensional_rpo_target_state_time() {
        let target = bare_spacecraft();
        let target_state = target_state_at_time(TimeTag::Nondimensional(0.0));
        let error = rpo_spacecraft_config(SafetyConfig::default())
            .compile_request(
                &chaser_spacecraft(),
                &coupled_chaser_state(0, Vec::new()),
                (&target, &target_state),
                None,
                0.0,
            )
            .expect_err("nondimensional target time must fail RPO preparation");

        assert!(error.to_string().contains("RPO target"));
        assert!(error.to_string().contains("Physical Simulation Time"));
    }

    /// K5 surviving-behavior pin: the chaser attitude-subsystem gate in
    /// `compile_chaser` outlives the truth-seed deletion, message unchanged.
    #[test]
    fn chaser_without_attitude_subsystem_rejected() {
        let config = rpo_spacecraft_config(SafetyConfig::default());
        let chaser = bare_spacecraft();
        let chaser_state = coupled_chaser_state(0, Vec::new());
        let target = bare_spacecraft();
        let err = config
            .compile_request(
                &chaser,
                &chaser_state,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect_err("chaser without an attitude subsystem must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("require chaser spacecraft.attitude"),
            "error should name the missing attitude subsystem: {msg}"
        );
    }

    /// K5 surviving-behavior pin: the coupled-layout gate in
    /// `compile_chaser` outlives the truth-seed deletion, message unchanged.
    #[test]
    fn attitude_only_chaser_layout_rejected() {
        let config = rpo_spacecraft_config(SafetyConfig::default());
        let chaser = chaser_spacecraft();
        let chaser_state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("attitude-only layout builds"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.0, 0.0, 0.0],
            Vec::new(),
        )
        .expect("attitude-only state builds");
        let target = bare_spacecraft();
        let err = config
            .compile_request(
                &chaser,
                &chaser_state,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect_err("attitude-only chaser layout must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("require a coupled RigidBody initial_state layout"),
            "error should name the coupled-layout requirement: {msg}"
        );
    }

    /// K5 surviving-behavior pin: the non-zero-gimbal gate in
    /// `compile_chaser` outlives the truth-seed deletion, message unchanged.
    #[test]
    fn non_zero_initial_gimbal_angles_rejected() {
        let config = rpo_spacecraft_config(SafetyConfig::default());
        let chaser = chaser_spacecraft();
        let chaser_state = coupled_chaser_state(1, vec![0.5]);
        let target = bare_spacecraft();
        let err = config
            .compile_request(
                &chaser,
                &chaser_state,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect_err("non-zero initial gimbal angles must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("non-zero initial CMG gimbal angles"),
            "error should name the non-zero gimbal rejection: {msg}"
        );
    }

    /// K5 relocated gate (resurrects the pre-K5 request-level
    /// `wheel_momenta_beyond_spec_limit_rejected` for the chaser): an
    /// initial wheel momentum whose magnitude exceeds that wheel's
    /// `max_momentum_nms` is rejected at compile — the truth dynamics
    /// zeroes motor torque commanded into a saturated wheel while telemetry
    /// records the commanded torque, so an over-limit seed silently
    /// corrupts closed-loop results from tick 0.
    #[test]
    fn initial_wheel_momentum_beyond_spec_limit_rejected() {
        let config = rpo_spacecraft_config(SafetyConfig::default());
        let chaser = chaser_spacecraft();
        let target = bare_spacecraft();
        // The fixture wheels carry max_momentum_nms = 50.
        let over = coupled_chaser_state_with_momenta(vec![0.0, 60.0, 0.0], 0, Vec::new());
        let err = config
            .compile_request(&chaser, &over, (&target, &target_state()), None, 0.0)
            .expect_err("over-limit initial wheel momentum must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("wheel momentum")
                && msg.contains("[1]")
                && msg.contains("max_momentum_nms")
                && msg.contains("rw-1"),
            "error should name the over-limit wheel and its momentum limit: {msg}"
        );

        // Saturation is symmetric: a negative over-limit momentum is rejected too.
        let negative_over =
            coupled_chaser_state_with_momenta(vec![-50.001, 0.0, 0.0], 0, Vec::new());
        let err = config
            .compile_request(
                &chaser,
                &negative_over,
                (&target, &target_state()),
                None,
                0.0,
            )
            .expect_err("negative over-limit initial wheel momentum must be rejected");
        assert!(
            err.to_string().contains("[0]"),
            "error should name the over-limit wheel: {err}"
        );

        // Exactly at the limit is allowed (the gate is strict-greater).
        let at_limit = coupled_chaser_state_with_momenta(vec![50.0, -50.0, 0.0], 0, Vec::new());
        config
            .compile_request(&chaser, &at_limit, (&target, &target_state()), None, 0.0)
            .expect("at-limit initial wheel momenta compile");
    }

    /// Malformed state shapes are unconstructable through `SpacecraftState`;
    /// keep their defense-in-depth gates in the shared lowerer rather than
    /// reintroducing an RPO copy.
    #[test]
    fn compile_chaser_delegates_state_shape_gates_to_shared_fsw_lowerer() {
        let source = include_str!("rpo.rs");
        assert!(source.contains("FswSpacecraftInputs::lower"));
        assert!(!source.contains(&["wheel/gimbal", " additional values"].concat()));
    }

    #[test]
    fn mandatory_target_identity_has_no_targetless_component_branches() {
        let source = include_str!("rpo.rs");
        let deleted = [
            ["target_object_id: ", "Option"].concat(),
            ["target: ", "Option<(&Spacecraft"].concat(),
            ["let Some(", "target_object_id)"].concat(),
            ["if target_object_id", ".is_some()"].concat(),
            [
                "LeibnizResult<",
                "Option<Box<dyn crate::dynamics::rpo::TargetEphemeris>>>",
            ]
            .concat(),
        ];
        for deleted in &deleted {
            assert!(
                !source.contains(deleted.as_str()),
                "unreachable targetless branch resurfaced: {deleted}",
            );
        }
    }
}
