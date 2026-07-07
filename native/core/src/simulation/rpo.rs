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
//! The component declares [`ComponentObjectStateRole::None`] and never writes
//! `StateChannel::ObjectState`.

use std::{any::Any, num::NonZeroU32, sync::Arc};

use super::{
    ComponentClockRequirement, ComponentCommandOutputs, ComponentObjectStateRole,
    SimulatedObjectId, SpacecraftComponentBlueprint,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, CrossObjectStateRead,
        ObjectStateStore, SimulationComponent, SimulationPhase, SimulationTickContext,
        StateChannel, StateUnitOfWork, clock::ClockPlan, compile::ObjectSourceCatalog,
    },
};
use crate::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig, EstimatorConfig,
        MomentumManagerConfig, SensorSuiteSpec, SlewConfig, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec},
        integrators::IntegratorConfig,
        rpo::{
            RelativeNavConfig, RelativeState, RpoAbortPolicy, RpoBurnModelConfig, RpoChaserConfig,
            RpoComponentRunRequest, RpoDockingConfig, RpoPhaseSpec, RpoTargetAttitudeConfig,
            RpoTargetConfig, SafetyConfig, ScriptedAttitudeMode, TargetAttitudeSource,
            TrajectoryTargetEphemeris, ViolationPolicy,
            simulation::{RpoComponentCompiler, RpoFswRuntime},
        },
    },
    mission::spacecraft::{DockingPort, Spacecraft, SpacecraftState, TimeTag},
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
///
/// K4 frozen field set: FSW, guidance, and safety configuration only. Truth
/// models (coupled two-body base, torques, truth magnetic field) are lane
/// properties and no longer live here.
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
    ) -> LeibnizResult<RpoComponentRunRequest> {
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

        // FSW actuator suite: the RPO allocator chain reads the actuator
        // geometry only. The truth-side magnetic field magnetorquers actuate
        // against is a lane property (enforced by the lane dynamics
        // rigid-body spec build), so the FSW suite carries no field.
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: attitude.reaction_wheels().to_vec(),
            magnetorquers: attitude.magnetorquers().to_vec(),
            magnetic_field: None,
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
                // Torques are lane properties consumed by the dynamics
                // component only; the FSW request carries none.
                torques: Vec::new(),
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

/// Safety-event arming contract handed from an RPO blueprint to its lane's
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

    pub(crate) fn target_object_id(&self) -> Option<&SimulatedObjectId> {
        Some(self.config.target.object_id())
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
        chaser_spacecraft: &Spacecraft,
        chaser_initial_state: &SpacecraftState,
        target: Option<(&Spacecraft, &SpacecraftState)>,
        simulation_start_s: f64,
    ) -> LeibnizResult<RpoComponentRunRequest> {
        self.config.compile_request(
            chaser_spacecraft,
            chaser_initial_state,
            target,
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

impl SpacecraftComponentBlueprint for RpoComponentConfig {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn kind(&self) -> ComponentKind {
        ComponentKind::Rpo
    }

    fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        Some(RpoComponentConfig::clock_requirement(
            self,
            simulation_start_s,
        ))
    }

    fn object_state_role(&self) -> ComponentObjectStateRole {
        // K4: the RPO component reads truth and never writes ObjectState.
        ComponentObjectStateRole::None
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        ComponentCommandOutputs::actuator_and_translational()
    }

    fn validate(&self) -> LeibnizResult<()> {
        RpoComponentConfig::validate(self)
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
    if (state_time_s - simulation_start_s).abs() > ClockPlan::ENDPOINT_TOL_S {
        return Err(LeibnizError::validation(format!(
            "spacecraft-derived RPO {role} initial_state time {state_time_s} must match simulation start {simulation_start_s}",
        )));
    }
    Ok(())
}

pub(in crate::simulation) struct RpoComponent {
    contract: ComponentContract,
    runtime: Option<RpoFswRuntime>,
    target_object_id: Option<String>,
    target_attitude: Option<TargetAttitudeSource>,
    target_port: Option<DockingPort>,
    /// Consumed-count cursor over the lane's append-ordered dynamics-located
    /// event history (`located_event_samples`).
    located_events_consumed: usize,
}

impl RpoComponent {
    pub(in crate::simulation) fn prepare(
        component_id: String,
        config: RpoComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        catalog: &ObjectSourceCatalog,
        clock: &ClockPlan,
    ) -> LeibnizResult<Self> {
        let requirement = config.clock_requirement(clock.t_start_s());
        let target = config
            .target_object_id()
            .and_then(|id| catalog.get(id.as_str()))
            .map(|target| (&target.spacecraft, &target.initial_state));
        let request =
            config.compile_request(spacecraft, initial_state, target, clock.t_start_s())?;
        let target_object_id = config.target_object_id().map(|id| id.as_str().to_string());
        let (target_attitude, target_port) = if target_object_id.is_some() {
            let RpoTargetAttitudeConfig::Scripted(mode) = &request.target.attitude;
            (
                Some(TargetAttitudeSource::Scripted(mode.clone())),
                request.target.port.clone(),
            )
        } else {
            (None, None)
        };
        clock.require_component_grid("RPO", requirement)?;
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let validated = request.validate()?;
        let prepared = RpoComponentCompiler::prepare(validated)?;
        let runtime = RpoFswRuntime::new(prepared)?;
        // K2: the target's dynamics component runs in the Integrate phase (last),
        // so its interval is no longer same-tick-visible at Guidance. The
        // compile-time seed + one-interval lookahead guarantee the latest
        // committed interval is [t_k, t_{k+1}] at every phase of tick k, so a
        // latest-available read observes byte-identical interval content.
        let cross_object_reads = target_object_id
            .iter()
            .map(|id| CrossObjectStateRead::new(id.clone(), StateChannel::Trajectory))
            .collect();
        // K4 pure-FSW contract: reads = the authoritative boundary state, the
        // own-lane dense interval (gyro sub-tick sensing; exempt from the
        // same-tick gate because the lane's dynamics component writes it), and
        // the dynamics-located safety events (passes the local gate because
        // RPO itself also declares an Events write). Writes never include
        // ObjectState.
        let reads = vec![
            StateChannel::ObjectState,
            StateChannel::Trajectory,
            StateChannel::Events,
        ];
        let writes = vec![
            StateChannel::Actuation,
            StateChannel::RelativeMotion,
            StateChannel::Maneuver,
            StateChannel::Events,
            StateChannel::Diagnostics,
        ];
        let mut contract = ComponentContract::new(
            component_id,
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
            target_object_id,
            target_attitude,
            target_port,
            located_events_consumed: 0,
        })
    }

    fn target_ephemeris_from_context(
        &self,
        context: SimulationTickContext<'_>,
    ) -> LeibnizResult<Option<Box<dyn crate::dynamics::rpo::TargetEphemeris>>> {
        let Some(target_object_id) = &self.target_object_id else {
            return Ok(None);
        };
        let target_state = context
            .simulation_state()
            .object_state(target_object_id.as_str())
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' target object '{}' was absent from the simulation snapshot",
                    self.contract.id(),
                    target_object_id
                ))
            })?;
        let interval = target_state.latest_trajectory_interval().ok_or_else(|| {
            let tick = context.tick();
            LeibnizError::runtime(format!(
                "RPO component '{}' requires target object '{}' trajectory interval at tick {} (t={} s)",
                self.contract.id(),
                target_object_id,
                tick.index,
                tick.time_s
            ))
        })?;
        let tick = context.tick();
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
        let attitude = self.target_attitude.clone().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' has a target object but no target attitude source",
                self.contract.id()
            ))
        })?;
        let ephemeris = TrajectoryTargetEphemeris::new(
            Arc::clone(&interval.trajectory),
            attitude,
            self.target_port.clone(),
        )?;
        Ok(Some(Box::new(ephemeris)))
    }
}

impl SimulationComponent for RpoComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let tick = context.tick();
        let snapshot = context.local_state();

        // Observe newly-appended dynamics-located safety events FIRST (they
        // belong to the previous tick's integrated segment): a Terminate hit
        // latches the early outcome before this tick runs, and an Abort hit
        // sets the forced abort consumed by this tick's sequencer step. When
        // an early outcome latches here, the target ephemeris deliberately
        // stays at the previous tick's interval, which covers the refined
        // event time for the terminal rows.
        {
            let runtime = self.runtime.as_mut().ok_or_else(|| {
                LeibnizError::runtime("RPO component was executed after it was finalized")
            })?;
            let located = snapshot.located_event_samples();
            if self.located_events_consumed < located.len() {
                runtime.observe_located_safety_events(&located[self.located_events_consumed..])?;
                self.located_events_consumed = located.len();
            }
            if !runtime.has_pending_tick() {
                return Ok(false);
            }
        }

        let target_ephemeris = self.target_ephemeris_from_context(context)?;
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed after it was finalized")
        })?;
        if let Some(target_ephemeris) = target_ephemeris {
            runtime.set_target_ephemeris(target_ephemeris);
        }

        let object_sample = snapshot.latest_object_state_sample().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' requires authoritative object state at tick {} (t={} s)",
                self.contract.id(),
                tick.index,
                tick.time_s
            ))
        })?;
        let object_flat = object_sample.state.to_state_vector();
        let object_time_s = object_sample.time_s;
        let latest_interval = snapshot.latest_trajectory_interval();

        let advanced = runtime.advance_next_tick(&object_flat, object_time_s, latest_interval)?;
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
            // Per-tick RelativeMotion echo of the authoritative object state
            // (kept for parity with the ADCS Attitude echo; K6 removes it).
            writes.put_component_state_sample(
                StateChannel::RelativeMotion,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                object_flat,
            );
        }
        Ok(advanced)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let mut runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed more than once in one lane")
        })?;
        // Consume any located events not yet observed by a tick (the FINAL
        // tick's integrated segment has no successor tick), so a
        // final-segment armed hit keeps outcome parity (Terminate ->
        // KozViolation at the refined event time; Abort -> latched record).
        let located = state.located_event_samples();
        if self.located_events_consumed < located.len() {
            runtime.observe_located_safety_events(&located[self.located_events_consumed..])?;
            self.located_events_consumed = located.len();
        }
        let terminal = state.latest_object_state_sample().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "RPO component '{}' requires terminal authoritative object state during finalization",
                self.contract.id()
            ))
        })?;
        let terminal_flat = terminal.state.to_state_vector();
        let response = runtime.finish(&terminal_flat, terminal.time_s)?;
        writes.put_component_output(ComponentOutput::new(
            self.contract.id().to_string(),
            ComponentKind::Rpo,
            StateChannel::RelativeMotion,
            response,
        ));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{AocsComponentRunRequest, PdGains},
        dynamics::rpo::{KeepOutZoneShape, SafetyConditionSpec},
    };

    fn rpo_component_config(safety: SafetyConfig) -> RpoComponentConfig {
        RpoComponentConfig::from_spacecraft(RpoSpacecraftConfig {
            target: RpoTargetSource::Object {
                object_id: SimulatedObjectId::new("rpo-target").expect("id valid"),
                mu_km3_s2: 398_600.441_8,
                attitude: Some(RpoTargetAttitudeConfig::Scripted(
                    ScriptedAttitudeMode::LvlhHold,
                )),
                docking_port_name: None,
            },
            phases: Vec::new(),
            abort: RpoAbortPolicy::default(),
            navigation: RelativeNavConfig::Truth,
            safety,
            docking: None,
            burn_model: RpoBurnModelConfig::Impulsive,
            control_dt_s: 1.0,
            tick_count: 4,
            integrator: AocsComponentRunRequest::default_integrator(),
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
        })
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
}
