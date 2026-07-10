//! Kernel compile-time lane construction and pre-run validation gates.
//!
//! [`KernelCompiler::compile`] turns a validated [`SimulationSpec`] into a
//! [`CompiledSimulation`]: the shared [`ClockPlan`], the object source catalog,
//! and one deferred-execution [`SpacecraftLane`] per modeled object. All static
//! rejection paths (channel writer uniqueness, component cadence, component
//! dependencies) run here at compile time so the scheduler only ever executes a
//! structurally valid plan.

use std::{collections::BTreeMap, sync::Arc};

use super::{
    clock::ClockPlan,
    component::{
        ComponentCadence, ComponentContract, ComponentKind, SimulationComponent, StateChannel,
        StateReadTiming,
    },
    environment::SimulationEnvironmentPlan,
    lane::SpacecraftLane,
};
use crate::{
    dynamics::propagation::PropagationOptions,
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
    simulation::{
        AdcsComponentConfig, LaneDynamicsModel, RpoComponentConfig, SimulatedObjectId,
        SimulatedSpacecraft, SimulationSpec, SpacecraftComponentConfig, SpacecraftComponentSpec,
        adcs::AdcsComponent,
        budget::fold_sub_cadence_multiplicities,
        lane_dynamics::LaneDynamicsSpec,
        rpo::{RpoComponent, RpoDynamicsSafetyArming},
        trajectory::{TrajectoryCommandBindings, TrajectoryComponent, TrajectoryPrepareParams},
    },
};

/// Structurally compiled simulation plan with execution-only runtime state
/// still deferred.
///
/// Produced by [`KernelCompiler::compile`] and consumed by the scheduler; all
/// rejection paths have already run by the time this value exists.
pub(crate) struct CompiledSimulation<'ctx> {
    pub(in crate::simulation::kernel) clock: ClockPlan,
    pub(in crate::simulation::kernel) lanes: Vec<SpacecraftLane<'ctx>>,
    pub(in crate::simulation::kernel) environment: SimulationEnvironmentPlan<'ctx>,
}

impl CompiledSimulation<'_> {
    pub(in crate::simulation) fn time_grid_s(&self) -> &[f64] {
        self.clock.samples_s()
    }

    pub(in crate::simulation) fn spacecraft_count(&self) -> usize {
        self.lanes.len()
    }

    /// Resolve the exact run-scoped provider world without initializing a
    /// component or advancing simulation time.
    pub(in crate::simulation) fn validate_runtime_providers(self) -> LeibnizResult<()> {
        self.environment.resolve().map(drop)
    }
}

/// Compile-time front end for the simulation kernel.
pub(crate) struct KernelCompiler;

impl KernelCompiler {
    /// Compile a validated simulation spec into a structurally ready plan.
    ///
    /// Builds the shared clock, object catalog, and per-object lanes, then runs
    /// every pre-run validation gate (channel writer uniqueness, component
    /// cadence, component dependencies). Runtime provider resolution and
    /// stateful pipeline initialization remain scheduler-owned execution work.
    pub(crate) fn compile<'ctx>(
        spec: Validated<SimulationSpec>,
        ctx: Context<'ctx>,
    ) -> LeibnizResult<CompiledSimulation<'ctx>> {
        let (scenario, spacecraft, options) = spec.into_inner().into_parts();
        let clock = ClockPlan::from_options_and_spacecraft(&options, &spacecraft)?;
        let catalog = ObjectSourceCatalog::new(&spacecraft);
        let lanes = spacecraft
            .into_iter()
            .enumerate()
            .map(|(index, object)| {
                SpacecraftLane::from_object(
                    index,
                    object,
                    scenario.clone(),
                    options.clone(),
                    &clock,
                    &catalog,
                )
            })
            .collect::<LeibnizResult<Vec<_>>>()?;
        let environment = SimulationEnvironmentPlan::new(
            Arc::clone(&scenario),
            options.t_eval.clone(),
            ctx,
            lanes.iter().map(SpacecraftLane::environment_demand),
        );
        environment.validate_work()?;

        validate_component_cadences(&clock, &lanes)?;
        validate_component_dependencies(&lanes)?;

        Ok(CompiledSimulation {
            clock,
            lanes,
            environment,
        })
    }
}

/// Per-lane record of the declared writers the compiler arbitrates: the
/// actuator/translational command sources feeding the lane dynamics.
///
/// Command quantities are keyed per publishing role and must be unique per
/// role (`unique_command_source`). `object_state`/`trajectory` exclusivity is
/// enforced contract-side by `enforce_exclusive_channel_writers` and
/// structurally by the single dynamics component per lane. Other channels
/// (Events, Maneuver, Diagnostics, telemetry) are NOT registered here and
/// carry no writer uniqueness enforcement; their samples are component-scoped
/// by provenance.
struct ChannelRegistry<'a> {
    spacecraft_id: &'a SimulatedObjectId,
    actuator_command_sources: Vec<String>,
    translational_command_sources: Vec<String>,
}

impl<'a> ChannelRegistry<'a> {
    /// Register every config-level channel writer declared by a lane's
    /// component specs, before any component runtime is constructed.
    fn from_component_specs(
        spacecraft_id: &'a SimulatedObjectId,
        component_specs: &[SpacecraftComponentSpec],
    ) -> Self {
        let mut registry = Self {
            spacecraft_id,
            actuator_command_sources: Vec::new(),
            translational_command_sources: Vec::new(),
        };
        for component in component_specs {
            let outputs = component.command_outputs();
            if outputs.publishes_actuator() {
                registry
                    .actuator_command_sources
                    .push(component.id().to_string());
            }
            if outputs.publishes_translational() {
                registry
                    .translational_command_sources
                    .push(component.id().to_string());
            }
        }
        registry
    }

    /// Derive the trajectory component's live command bindings from the
    /// registered command sources.
    fn trajectory_command_bindings(&self) -> LeibnizResult<TrajectoryCommandBindings> {
        let translational_source =
            self.unique_command_source("translational", &self.translational_command_sources)?;
        let actuator_source =
            self.unique_command_source("actuator", &self.actuator_command_sources)?;
        Ok(TrajectoryCommandBindings {
            actuator_source,
            translational_source,
        })
    }

    fn unique_command_source(
        &self,
        command_role: &str,
        sources: &[String],
    ) -> LeibnizResult<Option<String>> {
        match sources {
            [source] => Ok(Some(source.clone())),
            [] => Ok(None),
            _ => Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' has a trajectory component and multiple {command_role} command sources {:?}; command arbitration must be explicit",
                self.spacecraft_id.as_str(),
                sources
            ))),
        }
    }

    /// Reject a built component whose config-level command declarations
    /// disagree with its contract writes: a config publishing actuator or
    /// translational commands must declare an `Actuation` contract write (or
    /// its staged commands would be rejected at commit time), and a contract
    /// writing `Actuation` must have declared its command outputs (or it
    /// would bypass the `trajectory_command_bindings` source arbitration).
    fn enforce_command_output_consistency(
        &self,
        components: &[Box<dyn SimulationComponent + '_>],
    ) -> LeibnizResult<()> {
        for component in components {
            let contract = component.contract();
            let declares_command_outputs = self
                .actuator_command_sources
                .iter()
                .chain(&self.translational_command_sources)
                .any(|source| source == contract.id());
            let writes_actuation = contract.writes_channel(StateChannel::Actuation);
            if declares_command_outputs && !writes_actuation {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' component '{}' declares config command outputs, but its contract does not write channel 'actuation'; command declarations must match contract writes",
                    self.spacecraft_id.as_str(),
                    contract.id()
                )));
            }
            if writes_actuation && !declares_command_outputs {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' component '{}' contract writes channel 'actuation', but its config declares no command outputs; command declarations must match contract writes",
                    self.spacecraft_id.as_str(),
                    contract.id()
                )));
            }
        }
        Ok(())
    }

    /// Reject two components in one lane writing the same exclusive
    /// channel-level quantity (e.g. two `object_state` or two `trajectory`
    /// writers), checked over each built component's declared contract writes.
    fn enforce_exclusive_channel_writers(
        spacecraft_id: &SimulatedObjectId,
        components: &[Box<dyn SimulationComponent + '_>],
    ) -> LeibnizResult<()> {
        const EXCLUSIVE_CHANNELS: [StateChannel; 2] =
            [StateChannel::ObjectState, StateChannel::Trajectory];
        for channel in EXCLUSIVE_CHANNELS {
            let writers = components
                .iter()
                .filter(|component| component.contract().writes_channel(channel))
                .map(|component| component.contract().id().to_string())
                .collect::<Vec<_>>();
            if writers.len() > 1 {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' has multiple writers {:?} for exclusive object-state channel '{}'; each channel-level quantity accepts a single lane writer",
                    spacecraft_id.as_str(),
                    writers,
                    channel.as_str()
                )));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub(in crate::simulation) struct ObjectSourceSnapshot {
    pub(in crate::simulation) spacecraft: Spacecraft,
    pub(in crate::simulation) initial_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub(in crate::simulation) struct ObjectSourceCatalog {
    pub(in crate::simulation) objects: BTreeMap<String, ObjectSourceSnapshot>,
}

impl ObjectSourceCatalog {
    pub(in crate::simulation::kernel) fn new(spacecraft: &[SimulatedSpacecraft]) -> Self {
        let objects = spacecraft
            .iter()
            .map(|object| {
                (
                    object.id().as_str().to_string(),
                    ObjectSourceSnapshot {
                        spacecraft: object.spacecraft().clone(),
                        initial_state: object.initial_state().clone(),
                    },
                )
            })
            .collect();
        Self { objects }
    }

    pub(in crate::simulation) fn get(&self, id: &str) -> Option<&ObjectSourceSnapshot> {
        self.objects.get(id)
    }
}

struct ComponentBuildRequest<'a> {
    component_id: &'a str,
    spacecraft: &'a Spacecraft,
    initial_state: &'a SpacecraftState,
    /// Scenario epoch anchor, when set. The kernel clock is epoch-RELATIVE
    /// (FROZEN input time-axis normalization,
    /// `dynamics/propagation/time_axis.rs`), so factories comparing absolute
    /// state anchors (`TimeTag::EphemerisTime`) against clock times must
    /// rebase through this epoch.
    scenario_epoch_et: Option<f64>,
    catalog: &'a ObjectSourceCatalog,
    clock: &'a ClockPlan,
    /// Lane dynamics spec attached to this object; the ADCS factory
    /// extracts the attitude-only reference-orbit decode context from it.
    dynamics: &'a LaneDynamicsSpec,
}

fn build_component_runtime(
    config: SpacecraftComponentConfig,
    request: &ComponentBuildRequest<'_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    match config {
        SpacecraftComponentConfig::Adcs(config) => build_adcs_component_runtime(&config, request),
        SpacecraftComponentConfig::Rpo(config) => build_rpo_component_runtime(&config, request),
    }
}

fn build_adcs_component_runtime(
    config: &AdcsComponentConfig,
    request: &ComponentBuildRequest<'_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    // Attitude-only ADCS lanes decode position/velocity from the lane's
    // reference-orbit dynamics model; coupled lanes read r, v from the state
    // block and pass no reference orbit.
    let reference_orbit = match &request.dynamics.model {
        LaneDynamicsModel::ReferenceOrbit { orbit } => Some(orbit.clone()),
        _ => None,
    };
    AdcsComponent::prepare(
        request.component_id.to_string(),
        config.clone(),
        request.spacecraft,
        request.initial_state,
        request.scenario_epoch_et,
        request.clock,
        reference_orbit,
    )
    .map(|component| Box::new(component) as Box<dyn SimulationComponent>)
}

fn build_rpo_component_runtime(
    config: &RpoComponentConfig,
    request: &ComponentBuildRequest<'_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    RpoComponent::prepare(
        request.component_id.to_string(),
        config.clone(),
        request.spacecraft,
        request.initial_state,
        request.scenario_epoch_et,
        request.catalog,
        request.clock,
    )
    .map(|component| Box::new(component) as Box<dyn SimulationComponent>)
}

impl<'ctx> SpacecraftLane<'ctx> {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub(in crate::simulation::kernel) fn from_object(
        index: usize,
        object: SimulatedSpacecraft,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        clock: &ClockPlan,
        catalog: &ObjectSourceCatalog,
    ) -> LeibnizResult<Self> {
        let (id, spacecraft, initial_state, component_specs, dynamics) = object.into_parts();
        let registry = ChannelRegistry::from_component_specs(&id, &component_specs);
        let trajectory_command_bindings = registry.trajectory_command_bindings()?;
        // K4: at most one RPO component hands its armed safety conditions to
        // the lane dynamics; collected before any component build so the
        // duplication rejection is deterministic and early.
        let safety_arming = collect_rpo_safety_arming(&id, &component_specs)?;

        // Build every non-dynamics component first so the synthesized dynamics
        // component can observe sibling contracts (declared interior
        // sub-cadences) before it is constructed.
        let mut components: Vec<Box<dyn SimulationComponent + 'ctx>> = Vec::new();
        for component_spec in component_specs {
            let (component_id, config) = component_spec.into_parts();
            let request = ComponentBuildRequest {
                component_id: component_id.as_str(),
                spacecraft: &spacecraft,
                initial_state: &initial_state,
                scenario_epoch_et: scenario.epoch_et(),
                catalog,
                clock,
                dynamics: &dynamics,
            };
            components.push(build_component_runtime(config, &request)?);
        }

        // Fold sibling sub-cadences with the LCM so every component's
        // interior grid points are represented in the dynamics interval
        // t_eval (max() would drop points of non-divisible multiplicities,
        // e.g. m=2 alongside m=3).
        let sub_cadence_multiplicity = fold_sub_cadence_multiplicities(
            &id,
            components
                .iter()
                .filter_map(|component| component.contract().sub_cadence())
                .map(|samples| samples.get()),
        )?;
        let dynamics_component = build_dynamics_component(
            &spacecraft,
            &initial_state,
            &scenario,
            &options,
            clock,
            &dynamics,
            trajectory_command_bindings,
            sub_cadence_multiplicity,
            safety_arming,
        )?;
        let environment_demand = dynamics_component.environment_demand().clone();
        components.push(Box::new(dynamics_component));

        components.sort_by_key(|component| component.contract().phase());
        ChannelRegistry::enforce_exclusive_channel_writers(&id, &components)?;
        registry.enforce_command_output_consistency(&components)?;

        let reference_orbit = match &dynamics.model {
            LaneDynamicsModel::ReferenceOrbit { orbit } => Some(orbit.clone()),
            LaneDynamicsModel::Scenario | LaneDynamicsModel::TwoBody { .. } => None,
        };
        Ok(Self::from_components(
            index,
            id,
            components,
            Default::default(),
            clock.shared_samples_s(),
        )
        .with_reference_orbit(reference_orbit)
        .with_environment_demand(environment_demand))
    }
}

/// Collect the lane's single RPO safety-arming contract (K4).
///
/// At most one RPO component per lane may hand its armed safety conditions to
/// the lane dynamics; two arming requests are rejected naming the lane. Runs
/// over the raw component specs BEFORE any component runtime is built so the
/// rejection is deterministic and early.
fn collect_rpo_safety_arming(
    id: &SimulatedObjectId,
    component_specs: &[SpacecraftComponentSpec],
) -> LeibnizResult<Option<(String, RpoDynamicsSafetyArming)>> {
    let mut collected: Option<(String, RpoDynamicsSafetyArming)> = None;
    for component in component_specs {
        let config = match component.config() {
            SpacecraftComponentConfig::Adcs(_) => continue,
            SpacecraftComponentConfig::Rpo(config) => config,
        };
        let Some(arming) = config.dynamics_safety_arming() else {
            continue;
        };
        if let Some((existing, _)) = &collected {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' has multiple RPO components ('{}', '{}') requesting dynamics safety arming; a lane's dynamics accepts a single arming source",
                id.as_str(),
                existing,
                component.id()
            )));
        }
        collected = Some((component.id().to_string(), arming));
    }
    Ok(collected)
}

/// Build the single dynamics ("trajectory") component synthesized from the
/// lane's required [`LaneDynamicsSpec`].
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
fn build_dynamics_component(
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    scenario: &Arc<Validated<ScenarioSpec>>,
    options: &PropagationOptions,
    clock: &ClockPlan,
    dynamics: &LaneDynamicsSpec,
    command_bindings: TrajectoryCommandBindings,
    sub_cadence_multiplicity: u32,
    safety_arming: Option<(String, RpoDynamicsSafetyArming)>,
) -> LeibnizResult<TrajectoryComponent> {
    let component = TrajectoryComponent::prepare(
        TrajectoryPrepareParams {
            component_id: crate::simulation::trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID
                .to_string(),
            spacecraft: spacecraft.clone(),
            initial_state: initial_state.clone(),
            scenario: Arc::clone(scenario),
            options: options.clone(),
            model: dynamics.model.clone(),
            maneuver_plan: dynamics.maneuver_plan.clone(),
            torques: dynamics.torques.clone(),
            truth_magnetic_field: dynamics.truth_magnetic_field,
            sub_cadence_multiplicity,
            command_bindings,
            safety_arming,
        },
        clock,
    )?;
    Ok(component)
}

pub(in crate::simulation::kernel) fn validate_component_cadences(
    clock: &ClockPlan,
    lanes: &[SpacecraftLane<'_>],
) -> LeibnizResult<()> {
    for lane in lanes {
        for contract in lane.component_contracts() {
            validate_component_cadence(lane.id.as_str(), clock, contract)?;
        }
    }
    Ok(())
}

fn validate_component_cadence(
    object_id: &str,
    clock: &ClockPlan,
    contract: &ComponentContract,
) -> LeibnizResult<()> {
    match contract.cadence() {
        ComponentCadence::OutputSample => {
            if clock.control_dt_s().is_some() {
                return Err(LeibnizError::validation(format!(
                    "simulation kernel: component '{}' on object '{}' declares output-sample cadence, but the simulation clock has a control grid; control-grid simulations require component cadence to match the shared control tick",
                    contract.id(),
                    object_id
                )));
            }
            Ok(())
        }
        ComponentCadence::ControlTick { dt_s, tick_count } => {
            let Some(clock_dt_s) = clock.control_dt_s() else {
                return Err(LeibnizError::validation(format!(
                    "simulation kernel: component '{}' on object '{}' declares control-tick cadence, but the simulation clock has no control grid",
                    contract.id(),
                    object_id
                )));
            };
            if (dt_s - clock_dt_s).abs() <= ClockPlan::ENDPOINT_TOL_S
                && tick_count == clock.control_tick_count()
            {
                return Ok(());
            }
            Err(LeibnizError::validation(format!(
                "simulation kernel: component '{}' on object '{}' declares control grid [dt={}, ticks={}], but simulation clock control grid is [dt={}, ticks={}]",
                contract.id(),
                object_id,
                dt_s,
                tick_count,
                clock_dt_s,
                clock.control_tick_count()
            )))
        }
    }
}

pub(in crate::simulation::kernel) fn validate_component_dependencies(
    lanes: &[SpacecraftLane<'_>],
) -> LeibnizResult<()> {
    validate_local_component_dependencies(lanes)?;
    validate_cross_object_dependencies(lanes)
}

fn validate_local_component_dependencies(lanes: &[SpacecraftLane<'_>]) -> LeibnizResult<()> {
    for lane in lanes {
        for contract in lane.component_contracts() {
            for dependency in contract.read_dependencies() {
                if dependency.timing() == StateReadTiming::LatestAvailable
                    && is_dynamics_seeded_read(dependency.port(), lane)
                {
                    continue;
                }
                // Earliest producer phase EXCLUDING the reader's own writes:
                // a component must not satisfy its own dependency gate by
                // declaring a write to the channel it reads.
                let earliest_producer_phase = lane
                    .component_contracts()
                    .filter(|producer| producer.id() != contract.id())
                    .filter(|producer| producer.writes().contains(dependency.port()))
                    .map(ComponentContract::phase)
                    .min();
                match dependency.timing() {
                    // A latest-available read observes the newest value
                    // committed before the reader's phase barrier — at worst
                    // the previous tick's — so a later-phase producer is
                    // valid. Only a channel with no producer at all is
                    // rejected (the reader's own writes count here: reading
                    // one's own previous-tick output is well-defined).
                    StateReadTiming::LatestAvailable => {
                        if earliest_producer_phase.is_none()
                            && !contract.writes().contains(dependency.port())
                        {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' reads local exact port {}, but no component declares that write",
                                contract.id(),
                                lane.id.as_str(),
                                dependency.port().describe()
                            )));
                        }
                    }
                    // A same-tick read requires a strictly earlier-phase
                    // producer this tick; the reader's own write can never
                    // provide it.
                    StateReadTiming::SameTick => {
                        let Some(earliest_producer_phase) = earliest_producer_phase else {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' requires same-tick local exact port {}, but no other component declares that write",
                                contract.id(),
                                lane.id.as_str(),
                                dependency.port().describe()
                            )));
                        };
                        if earliest_producer_phase >= contract.phase() {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' requires same-tick local exact port {}, but producer phase {:?} must run before reader phase {:?}",
                                contract.id(),
                                lane.id.as_str(),
                                dependency.port().describe(),
                                earliest_producer_phase,
                                contract.phase()
                            )));
                        }
                    }
                }
            }
        }
    }
    Ok(())
}

/// Whether a lane's dynamics component seeds the tick-0 `Trajectory` interval
/// at execution start (command-free run mode with one-interval lookahead).
///
/// Live-input dynamics lanes do NOT seed: their interval for tick k is
/// committed during tick k's Integrate phase, so at tick 0 no interval exists
/// until after the Integrate phase has run.
fn lane_seeds_tick_zero_trajectory(lane: &SpacecraftLane<'_>) -> bool {
    lane.component_contracts().any(|contract| {
        contract.kind() == ComponentKind::Trajectory && contract.seeds_tick_zero_trajectory()
    })
}

/// Whether a LOCAL `LatestAvailable` read is exempt from producer-phase
/// ordering.
///
/// `ObjectState` is always kernel-seeded. A local `Trajectory` read against
/// the lane's own dynamics writer is exempt regardless of run mode: frozen
/// convention 3 defines the visible bracket per mode (command-free readers at
/// tick k see the seeded/lookahead `[t_k, t_{k+1}]`; live-input readers see
/// `[t_{k-1}, t_k]`, vacuously absent at tick 0, where FSW senses the
/// kernel-seeded initial object state instead).
fn is_dynamics_seeded_read(
    port: &super::state::StatePort,
    producer_lane: &SpacecraftLane<'_>,
) -> bool {
    producer_lane.component_contracts().any(|producer| {
        producer.kind() == ComponentKind::Trajectory
            && producer.id() == port.producer_id()
            && (port.is_object_state() || port.is_trajectory_interval())
    })
}

/// Whether a CROSS-OBJECT `LatestAvailable` read is exempt from producer-phase
/// ordering.
///
/// Unlike local FSW reads, cross-object trajectory consumers (e.g. an RPO
/// chaser sampling a target ephemeris) require an interval covering `t_k` at
/// EVERY tick including tick 0, which only a tick-0-seeded (command-free)
/// producer guarantees. Reads against an unseeded producer whose Integrate
/// phase runs after the reader are rejected at compile time instead of
/// hard-failing at tick 0.
fn is_cross_object_dynamics_seeded_read(
    port: &super::state::StatePort,
    producer_lane: &SpacecraftLane<'_>,
) -> bool {
    let exact_dynamics_producer = producer_lane.component_contracts().any(|producer| {
        producer.kind() == ComponentKind::Trajectory && producer.id() == port.producer_id()
    });
    exact_dynamics_producer
        && (port.is_object_state()
            || (port.is_trajectory_interval() && lane_seeds_tick_zero_trajectory(producer_lane)))
}

fn validate_cross_object_dependencies(lanes: &[SpacecraftLane<'_>]) -> LeibnizResult<()> {
    for lane in lanes {
        for contract in lane.component_contracts() {
            for dependency in contract.cross_object_reads() {
                let producer_lane = lanes
                    .iter()
                    .find(|candidate| candidate.id.as_str() == dependency.object_id())
                    .ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "simulation kernel: component '{}' on object '{}' reads channel '{}' from missing object '{}'",
                            contract.id(),
                            lane.id.as_str(),
                            dependency.channel().as_str(),
                            dependency.object_id()
                        ))
                    })?;
                if dependency.timing() == StateReadTiming::LatestAvailable
                    && is_cross_object_dynamics_seeded_read(dependency.port(), producer_lane)
                {
                    continue;
                }
                let earliest_writer_phase = producer_lane
                    .component_contracts()
                    .filter(|producer| producer.writes().contains(dependency.port()))
                    .map(ComponentContract::phase)
                    .min();
                let Some(earliest_writer_phase) = earliest_writer_phase else {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' reads exact port {} from object '{}', but that object has no component declaring that write",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.port().describe(),
                        dependency.object_id()
                    )));
                };
                if dependency.timing() == StateReadTiming::LatestAvailable
                    && dependency.port().is_trajectory_interval()
                    && earliest_writer_phase > contract.phase()
                {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' reads the trajectory interval of object '{}' at phase {:?}, but that object's dynamics consumes live commands: its tick-k interval is committed in the later {:?} phase and no tick-0 interval is seeded, so the read would fail at tick 0; target a command-free dynamics lane instead",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.object_id(),
                        contract.phase(),
                        earliest_writer_phase
                    )));
                }
                if earliest_writer_phase > contract.phase() {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' reads exact port {} from object '{}', but producer phase {:?} must not run after reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.port().describe(),
                        dependency.object_id(),
                        earliest_writer_phase,
                        contract.phase()
                    )));
                }
                if dependency.timing() == StateReadTiming::SameTick
                    && earliest_writer_phase >= contract.phase()
                {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' requires same-tick exact port {} from object '{}', but producer phase {:?} must run before reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.port().describe(),
                        dependency.object_id(),
                        earliest_writer_phase,
                        contract.phase()
                    )));
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        ChannelRegistry, KernelCompiler, validate_component_cadences,
        validate_component_dependencies,
    };
    use crate::{
        dynamics::{
            integrators::{IntegratorConfig, IntegratorMethod},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::{
            scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            validation::Validated,
        },
        simulation::{
            LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, SimulationSpec,
            SpacecraftComponentSpec,
            kernel::{
                ClockPlan, SpacecraftLane,
                component::{
                    ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader,
                    ComponentTickOutcome, CrossObjectStateRead, SimulationComponent,
                    SimulationPhase, SimulationTickContext, StateReadDependency,
                },
                state::{ObjectStateStore, StateKey, StatePort},
                unit_of_work::StateUnitOfWork,
            },
        },
    };

    // --- Spec fixtures (minimal copies of the mod.rs test helpers) -------------

    #[derive(Clone, Copy)]
    struct NoOpSpice;

    impl SpiceBackend for NoOpSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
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

    fn earth_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("earth id should be valid")),
            vec![BodyRegistryKey::new("earth").expect("earth id should be valid")],
            Vec::new(),
        )
        .expect("scenario should validate")
    }

    fn options() -> PropagationOptions {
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
        .expect("options should validate")
    }

    fn spacecraft_with_components(
        id: &str,
        components: Vec<SpacecraftComponentSpec>,
    ) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical).expect("spacecraft should validate");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
        )
        .expect("initial state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
            components,
            LaneDynamicsSpec::scenario(),
        )
        .expect("simulated spacecraft should validate")
    }

    fn context<'a>(spice: &'a NoOpSpice, bodies: &'a BodyRegistry) -> Context<'a> {
        Context::new(spice, bodies)
    }

    #[test]
    fn bounded_large_grid_compile_has_explicit_grid_memory_ceiling() {
        // A large grid remains useful for proving shared ownership while the
        // canonical transport budget deliberately rejects maximum-width
        // materialization before it can create a multi-hundred-MiB result.
        const LANE_COUNT: usize = 1;
        const RETAINED_TIME_ELEMENT_CEILING: usize = 10_000;
        const RETAINED_TIME_PAYLOAD_CEILING_BYTES: usize =
            RETAINED_TIME_ELEMENT_CEILING * std::mem::size_of::<f64>();

        let base = options();
        let grid = (0..RETAINED_TIME_ELEMENT_CEILING)
            .map(|index| index as f64)
            .collect::<Vec<_>>();
        let options = PropagationOptions::new(
            grid,
            IntegratorConfig {
                // This compile-only probe isolates retained-grid sharing. A
                // one-step bound per one-second kernel segment keeps the
                // independent scenario force-stage budget in scope.
                max_steps: 1,
                ..base.integrator
            },
            base.event,
            base.diagnostics,
        )
        .expect("bounded large grid should validate");
        let source_grid = options.shared_t_eval();
        let spacecraft = (0..LANE_COUNT)
            .map(|index| spacecraft_with_components(&format!("sat-{index}"), Vec::new()))
            .collect();
        let spec = SimulationSpec::new(earth_two_body_scenario(), spacecraft, options)
            .expect("bounded large-grid spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();

        let compiled = KernelCompiler::compile(spec, context(&spice, &bodies))
            .expect("bounded large-grid spec should compile without copying the grid");

        assert!(Arc::ptr_eq(&compiled.clock.samples_s, &source_grid));
        assert_eq!(compiled.lanes.len(), LANE_COUNT);
        for lane in &compiled.lanes {
            assert!(Arc::ptr_eq(&lane.time_grid_s, &source_grid));
        }
        // Structural accounting is deterministic: every schedule owner above
        // points at one allocation, so unique retained grid elements equal N,
        // not N * (clock + lanes + prepare payloads).
        let retained_unique_time_elements = source_grid.len();
        let retained_unique_time_payload_bytes =
            retained_unique_time_elements * std::mem::size_of::<f64>();
        assert_eq!(retained_unique_time_elements, RETAINED_TIME_ELEMENT_CEILING,);
        assert_eq!(
            retained_unique_time_payload_bytes,
            RETAINED_TIME_PAYLOAD_CEILING_BYTES,
        );
    }

    #[test]
    fn compile_keeps_command_free_trajectory_execution_products_unseeded() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components("sat-unseeded", Vec::new())],
            options(),
        )
        .expect("command-free simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();

        let compiled = KernelCompiler::compile(spec, context(&spice, &bodies))
            .expect("preparation should construct an unexecuted lane");
        let state = &compiled.lanes[0].state;

        assert!(state.latest_object_state_sample().is_none());
        assert!(state.latest(&StateKey::trajectory_sample()).is_none());
        assert!(state.latest(&StateKey::trajectory_interval()).is_none());
        assert!(state.trajectory().is_none());
    }

    // --- Hand-built lane / contract probes for the validation gates -------------

    struct ProbeComponent {
        contract: ComponentContract,
    }

    impl ProbeComponent {
        fn boxed(contract: ComponentContract) -> Box<dyn SimulationComponent> {
            Box::new(Self { contract })
        }
    }

    impl SimulationComponent for ProbeComponent {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            _context: SimulationTickContext<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    fn control_tick(tick_count: usize) -> ComponentCadence {
        ComponentCadence::ControlTick {
            dt_s: 1.0,
            tick_count,
        }
    }

    fn probe_contract(
        id: &str,
        phase: SimulationPhase,
        cadence: ComponentCadence,
        reads: Vec<StateReadDependency>,
        writes: Vec<StatePort>,
    ) -> ComponentContract {
        ComponentContract::new(
            id,
            ComponentKind::CommsTerminal,
            phase,
            cadence,
            reads,
            writes,
        )
    }

    fn control_clock() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 2.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 2,
        }
    }

    fn probe_lane(
        index: usize,
        id: &str,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane<'static>> {
        Ok(SpacecraftLane::from_components(
            index,
            SimulatedObjectId::new(id)?,
            components,
            ObjectStateStore::default(),
            Arc::from([0.0, 1.0]),
        ))
    }

    // --- K4 RPO safety-arming collection -----------------------------------------

    fn armed_rpo_component_config(target_id: &str) -> crate::simulation::RpoComponentConfig {
        use crate::{
            adcs::{
                AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig,
                PdGains, WheelAllocatorConfig,
            },
            dynamics::rpo::{
                KeepOutZoneShape, RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig,
                RpoPhaseSpec, RpoTargetAttitudeConfig, SafetyConditionSpec, SafetyConfig,
                ScriptedAttitudeMode, TranslationalGuidanceConfig, ViolationPolicy,
            },
            simulation::{RpoComponentConfig, RpoSpacecraftConfig, RpoTargetSource},
        };
        RpoComponentConfig::from_spacecraft(RpoSpacecraftConfig {
            target: RpoTargetSource::Object {
                object_id: SimulatedObjectId::new(target_id).expect("target id should validate"),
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
            safety: SafetyConfig {
                conditions: vec![SafetyConditionSpec::KeepOutZone {
                    shape: KeepOutZoneShape::Sphere { radius_km: 0.05 },
                    policy: ViolationPolicy::Terminate,
                }],
                passive_abort: None,
            },
            docking: None,
            burn_model: RpoBurnModelConfig::Impulsive,
            control_dt_s: 1.0,
            tick_count: 60,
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

    #[test]
    fn collect_rpo_safety_arming_collects_the_single_arming_source() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("chaser")?;
        let specs = vec![SpacecraftComponentSpec::rpo(
            "rpo",
            armed_rpo_component_config("rpo-target"),
        )?];
        let (source, arming) = super::collect_rpo_safety_arming(&id, &specs)?
            .expect("an armable RPO component must hand arming to the lane dynamics");
        assert_eq!(source, "rpo");
        assert_eq!(arming.target_object_id, "rpo-target");
        Ok(())
    }

    #[test]
    fn collect_rpo_safety_arming_rejects_two_arming_rpo_components() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("chaser")?;
        let specs = vec![
            SpacecraftComponentSpec::rpo("rpo-a", armed_rpo_component_config("rpo-target"))?,
            SpacecraftComponentSpec::rpo("rpo-b", armed_rpo_component_config("rpo-target"))?,
        ];
        let err = super::collect_rpo_safety_arming(&id, &specs)
            .expect_err("two RPO arming sources on one lane must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("multiple RPO components") && msg.contains("chaser"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("rpo-a") && msg.contains("rpo-b"),
            "error should name both arming sources: {msg}"
        );
        Ok(())
    }

    // --- Sub-cadence folding -------------------------------------------------

    #[test]
    fn sub_cadence_fold_uses_lcm_not_max() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("sat-lcm")?;
        assert_eq!(
            super::fold_sub_cadence_multiplicities(&id, [2_u32, 3_u32].into_iter())?,
            6,
            "non-divisible multiplicities must fold to their LCM so both grids survive"
        );
        assert_eq!(
            super::fold_sub_cadence_multiplicities(&id, [4_u32, 2_u32].into_iter())?,
            4
        );
        assert_eq!(
            super::fold_sub_cadence_multiplicities(&id, std::iter::empty())?,
            1
        );
        Ok(())
    }

    #[test]
    fn sub_cadence_fold_rejects_u64_overflow_instead_of_wrapping() -> LeibnizResult<()> {
        // Production multiplicities are capped (1..=100), so force the fold
        // directly: three pairwise-coprime values whose LCM exceeds u64
        // (2^32-5 and 2^32-17 are prime; their product is just under
        // u64::MAX, so the final *3 must hit the checked_mul path, not wrap).
        let id = SimulatedObjectId::new("sat-overflow")?;
        let err = super::fold_sub_cadence_multiplicities(
            &id,
            [4_294_967_291_u32, 4_294_967_279_u32, 3_u32].into_iter(),
        )
        .expect_err("a u64-overflowing LCM must be a validation error");
        let msg = err.to_string();
        assert!(
            msg.contains("least common multiple") && msg.contains("sat-overflow"),
            "unexpected error: {msg}"
        );
        Ok(())
    }

    #[test]
    fn sub_cadence_fold_rejects_lcm_exceeding_u32() -> LeibnizResult<()> {
        // Coprime pair whose LCM fits u64 but not u32.
        let id = SimulatedObjectId::new("sat-too-dense")?;
        let err = super::fold_sub_cadence_multiplicities(&id, [u32::MAX, u32::MAX - 1].into_iter())
            .expect_err("an LCM above u32::MAX must be a validation error");
        assert!(
            err.to_string().contains("least common multiple"),
            "unexpected error: {err}"
        );
        Ok(())
    }

    // --- Cross-object trajectory reads vs producer run mode ---------------------

    fn trajectory_writer_contract(seeded: bool) -> ComponentContract {
        let contract = ComponentContract::new(
            "trajectory",
            ComponentKind::Trajectory,
            SimulationPhase::Integrate,
            control_tick(2),
            Vec::new(),
            vec![
                StatePort::object_state("trajectory"),
                StatePort::trajectory_interval("trajectory"),
            ],
        );
        if seeded {
            contract.with_tick_zero_trajectory_seed()
        } else {
            contract
        }
    }

    fn cross_trajectory_reader_contract(phase: SimulationPhase) -> ComponentContract {
        ComponentContract::new(
            "chaser-fsw",
            ComponentKind::CommsTerminal,
            phase,
            control_tick(2),
            Vec::new(),
            vec![StatePort::accel_diagnostics("chaser-fsw")],
        )
        .with_cross_object_reads(vec![CrossObjectStateRead::new(
            "target",
            StatePort::trajectory_interval("trajectory"),
        )])
    }

    #[test]
    fn cross_object_trajectory_read_against_unseeded_producer_is_rejected() -> LeibnizResult<()> {
        // A live-input (unseeded) dynamics producer commits tick k's interval in
        // the Integrate phase; a pre-Integrate reader would find nothing at
        // tick 0, so the compile gate must reject it up front.
        let producer = probe_lane(
            0,
            "target",
            vec![ProbeComponent::boxed(trajectory_writer_contract(false))],
        )?;
        let reader = probe_lane(
            1,
            "chaser",
            vec![ProbeComponent::boxed(cross_trajectory_reader_contract(
                SimulationPhase::Guidance,
            ))],
        )?;

        let err = validate_component_dependencies(&[producer, reader]).expect_err(
            "latest-available trajectory read against an unseeded live-input producer must be \
             rejected at compile time",
        );
        let msg = err.to_string();
        assert!(
            msg.contains("no tick-0 interval is seeded") && msg.contains("target"),
            "unexpected error: {msg}"
        );
        Ok(())
    }

    #[test]
    fn cross_object_trajectory_read_against_seeded_producer_is_exempt() -> LeibnizResult<()> {
        let producer = probe_lane(
            0,
            "target",
            vec![ProbeComponent::boxed(trajectory_writer_contract(true))],
        )?;
        let reader = probe_lane(
            1,
            "chaser",
            vec![ProbeComponent::boxed(cross_trajectory_reader_contract(
                SimulationPhase::Guidance,
            ))],
        )?;

        validate_component_dependencies(&[producer, reader])
            .expect("tick-0-seeded (command-free) producers satisfy latest-available reads");
        Ok(())
    }

    // --- Duplicate-writer rejection --------------------------------------------

    #[test]
    fn compile_rejects_multiple_translational_command_sources() {
        let spacecraft_id =
            SimulatedObjectId::new("sat-arbitration").expect("spacecraft id should validate");
        let components = vec![
            SpacecraftComponentSpec::rpo("cmd-a", armed_rpo_component_config("rpo-target"))
                .expect("first RPO component should validate"),
            SpacecraftComponentSpec::rpo("cmd-b", armed_rpo_component_config("rpo-target"))
                .expect("second RPO component should validate"),
        ];
        let registry = ChannelRegistry::from_component_specs(&spacecraft_id, &components);
        let err = registry
            .trajectory_command_bindings()
            .err()
            .expect("two translational command sources must require explicit arbitration");
        let msg = err.to_string();
        assert!(
            msg.contains("multiple translational command sources"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("cmd-a") && msg.contains("cmd-b"),
            "error should name both translational command producers: {msg}"
        );
    }

    #[test]
    fn compile_rejects_two_object_state_channel_writers_in_one_lane() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("sat-duplicate")?;
        let components = vec![
            ProbeComponent::boxed(probe_contract(
                "dyn-a",
                SimulationPhase::Integrate,
                control_tick(2),
                Vec::new(),
                vec![StatePort::object_state("dyn-a")],
            )),
            ProbeComponent::boxed(probe_contract(
                "dyn-b",
                SimulationPhase::Integrate,
                control_tick(2),
                Vec::new(),
                vec![StatePort::object_state("dyn-b")],
            )),
        ];

        let err = ChannelRegistry::enforce_exclusive_channel_writers(&id, &components)
            .expect_err("two object-state writers should be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("multiple writers") && msg.contains("object_state"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("dyn-a") && msg.contains("dyn-b"),
            "error should name both object-state writers: {msg}"
        );
        Ok(())
    }

    // --- Component-config command outputs vs contract writes ---------------------

    fn command_registry<'a>(
        spacecraft_id: &'a SimulatedObjectId,
        actuator_sources: Vec<String>,
    ) -> ChannelRegistry<'a> {
        ChannelRegistry {
            spacecraft_id,
            actuator_command_sources: actuator_sources,
            translational_command_sources: Vec::new(),
        }
    }

    #[test]
    fn command_consistency_rejects_config_commands_without_actuation_write() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("sat-consistency")?;
        let registry = command_registry(&id, vec!["fsw".to_string()]);
        let components = vec![ProbeComponent::boxed(probe_contract(
            "fsw",
            SimulationPhase::Control,
            control_tick(2),
            Vec::new(),
            vec![StatePort::accel_diagnostics("fsw")],
        ))];

        let err = registry
            .enforce_command_output_consistency(&components)
            .expect_err("config command outputs without an Actuation contract write must fail");
        let msg = err.to_string();
        assert!(
            msg.contains("declares config command outputs")
                && msg.contains("fsw")
                && msg.contains("sat-consistency"),
            "unexpected error: {msg}"
        );
        Ok(())
    }

    #[test]
    fn command_consistency_rejects_actuation_write_without_config_commands() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("sat-consistency")?;
        let registry = command_registry(&id, Vec::new());
        let components = vec![ProbeComponent::boxed(probe_contract(
            "stealth-commander",
            SimulationPhase::Control,
            control_tick(2),
            Vec::new(),
            vec![StatePort::actuator_command("stealth-commander")],
        ))];

        let err = registry
            .enforce_command_output_consistency(&components)
            .expect_err("an Actuation contract write without config command outputs must fail");
        let msg = err.to_string();
        assert!(
            msg.contains("declares no command outputs") && msg.contains("stealth-commander"),
            "unexpected error: {msg}"
        );
        Ok(())
    }

    #[test]
    fn command_consistency_accepts_matching_declarations() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("sat-consistency")?;
        let registry = command_registry(&id, vec!["fsw".to_string()]);
        let components = vec![
            ProbeComponent::boxed(probe_contract(
                "fsw",
                SimulationPhase::Control,
                control_tick(2),
                Vec::new(),
                vec![StatePort::actuator_command("fsw")],
            )),
            // A non-command component with no Actuation write is consistent.
            ProbeComponent::boxed(probe_contract(
                "telemetry",
                SimulationPhase::CommsTerminal,
                control_tick(2),
                Vec::new(),
                vec![StatePort::accel_diagnostics("telemetry")],
            )),
        ];

        registry
            .enforce_command_output_consistency(&components)
            .expect("matching config command outputs and contract writes must pass");
        Ok(())
    }

    // --- Clock-mismatch rejection ----------------------------------------------

    #[test]
    fn compile_gate_rejects_control_tick_cadence_that_does_not_match_clock() -> LeibnizResult<()> {
        let lane = probe_lane(
            0,
            "source",
            vec![ProbeComponent::boxed(probe_contract(
                "wrong-grid",
                SimulationPhase::Payload,
                ComponentCadence::ControlTick {
                    dt_s: 0.5,
                    tick_count: 4,
                },
                Vec::new(),
                vec![StatePort::accel_diagnostics("wrong-grid")],
            ))],
        )?;

        let err = validate_component_cadences(&control_clock(), &[lane])
            .expect_err("mismatched cadence should fail validation");
        let message = err.to_string();
        assert!(
            message.contains("component 'wrong-grid' on object 'source' declares control grid"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("simulation clock control grid"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn compile_gate_rejects_output_sample_cadence_on_control_grid() -> LeibnizResult<()> {
        let lane = probe_lane(
            0,
            "source",
            vec![ProbeComponent::boxed(probe_contract(
                "sample-only",
                SimulationPhase::Payload,
                ComponentCadence::OutputSample,
                Vec::new(),
                vec![StatePort::accel_diagnostics("sample-only")],
            ))],
        )?;

        let err = validate_component_cadences(&control_clock(), &[lane])
            .expect_err("output sample cadence on a control grid should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'sample-only' on object 'source' declares output-sample cadence"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("control-grid simulations require component cadence"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    // --- Dependency-gate coverage (recreated from the scheduler tests) ----------

    #[test]
    fn compile_gate_rejects_local_read_without_declared_producer() -> LeibnizResult<()> {
        let lane = probe_lane(
            0,
            "source",
            vec![ProbeComponent::boxed(probe_contract(
                "payload-reader",
                SimulationPhase::Payload,
                control_tick(2),
                vec![StateReadDependency::new(StatePort::event_arming("missing"))],
                vec![StatePort::accel_diagnostics("payload-reader")],
            ))],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("missing local producer should fail validation");
        let message = err.to_string();
        assert!(
            message
                .contains("component 'payload-reader' on object 'source' reads local exact port"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("no component declares that write"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn compile_gate_allows_latest_available_local_read_with_later_phase_producer()
    -> LeibnizResult<()> {
        // A latest-available read is defined to observe the previous tick's
        // committed value, so a producer whose phase runs later in the tick
        // is valid.
        let lane = probe_lane(
            0,
            "source",
            vec![
                ProbeComponent::boxed(probe_contract(
                    "guidance-reader",
                    SimulationPhase::Guidance,
                    control_tick(2),
                    vec![StateReadDependency::new(StatePort::accel_diagnostics(
                        "writer",
                    ))],
                    vec![StatePort::located_event("guidance-reader")],
                )),
                ProbeComponent::boxed(probe_contract(
                    "writer",
                    SimulationPhase::CommsTerminal,
                    control_tick(2),
                    Vec::new(),
                    vec![StatePort::accel_diagnostics("writer")],
                )),
            ],
        )?;

        validate_component_dependencies(&[lane])
            .expect("latest-available readers observe the previous tick's value");
        Ok(())
    }

    #[test]
    fn compile_gate_rejects_same_tick_read_when_only_producer_is_the_reader_itself()
    -> LeibnizResult<()> {
        // The self-exemption laundering path: a same-tick reader must not
        // neutralize the gate by declaring its own write to the channel it
        // reads. The only Diagnostics producers are the reader itself and a
        // later-phase writer, so the strict same-tick ordering must fail.
        let reader = probe_contract(
            "guidance-reader",
            SimulationPhase::Guidance,
            control_tick(2),
            Vec::new(),
            vec![
                StatePort::located_event("guidance-reader"),
                StatePort::accel_diagnostics("guidance-reader"),
            ],
        )
        .with_same_tick_reads(vec![StatePort::accel_diagnostics("late-writer")]);
        let lane = probe_lane(
            0,
            "source",
            vec![
                ProbeComponent::boxed(reader),
                ProbeComponent::boxed(probe_contract(
                    "late-writer",
                    SimulationPhase::CommsTerminal,
                    control_tick(2),
                    Vec::new(),
                    vec![StatePort::accel_diagnostics("late-writer")],
                )),
            ],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("a same-tick reader's own write must not satisfy the dependency gate");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' requires same-tick local exact port"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase CommsTerminal must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn compile_gate_rejects_same_tick_read_with_no_other_producer() -> LeibnizResult<()> {
        // Same-tick self-feedback is unsatisfiable: the reader's own write
        // lands at its own phase barrier, never before it.
        let reader = probe_contract(
            "self-feedback",
            SimulationPhase::Guidance,
            control_tick(2),
            Vec::new(),
            vec![StatePort::accel_diagnostics("self-feedback")],
        )
        .with_same_tick_reads(vec![StatePort::accel_diagnostics("self-feedback")]);
        let lane = probe_lane(0, "source", vec![ProbeComponent::boxed(reader)])?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("a same-tick read with no other producer must fail validation");
        let message = err.to_string();
        assert!(
            message.contains("no other component declares that write"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn compile_gate_allows_latest_available_self_feedback_read() -> LeibnizResult<()> {
        // Reading one's own previous-tick output is well-defined; the
        // own-write exclusion applies to phase ordering, not existence.
        let reader = probe_contract(
            "self-feedback",
            SimulationPhase::Guidance,
            control_tick(2),
            vec![StateReadDependency::new(StatePort::accel_diagnostics(
                "self-feedback",
            ))],
            vec![StatePort::accel_diagnostics("self-feedback")],
        );
        let lane = probe_lane(0, "source", vec![ProbeComponent::boxed(reader)])?;

        validate_component_dependencies(&[lane])
            .expect("latest-available self-feedback reads the previous tick's own value");
        Ok(())
    }

    #[test]
    fn compile_gate_rejects_same_tick_local_read_when_producer_phase_is_same() -> LeibnizResult<()>
    {
        let reader = probe_contract(
            "guidance-reader",
            SimulationPhase::Guidance,
            control_tick(2),
            Vec::new(),
            vec![StatePort::located_event("guidance-reader")],
        )
        .with_same_tick_reads(vec![StatePort::accel_diagnostics("writer")]);
        let lane = probe_lane(
            0,
            "source",
            vec![
                ProbeComponent::boxed(probe_contract(
                    "writer",
                    SimulationPhase::Guidance,
                    control_tick(2),
                    Vec::new(),
                    vec![StatePort::accel_diagnostics("writer")],
                )),
                ProbeComponent::boxed(reader),
            ],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("same-phase same-tick local dependency should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' requires same-tick local exact port"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Guidance must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn compile_gate_rejects_same_tick_cross_object_read_when_producer_phase_is_same()
    -> LeibnizResult<()> {
        let writer_lane = probe_lane(
            0,
            "source",
            vec![ProbeComponent::boxed(probe_contract(
                "writer",
                SimulationPhase::Guidance,
                control_tick(2),
                Vec::new(),
                vec![StatePort::accel_diagnostics("writer")],
            ))],
        )?;
        let reader_lane = probe_lane(
            1,
            "observer",
            vec![ProbeComponent::boxed(
                probe_contract(
                    "reader",
                    SimulationPhase::Guidance,
                    control_tick(2),
                    Vec::new(),
                    vec![StatePort::accel_diagnostics("reader")],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick(
                        "source",
                        StatePort::accel_diagnostics("writer"),
                    ),
                ]),
            )],
        )?;

        let err = validate_component_dependencies(&[writer_lane, reader_lane])
            .expect_err("same-phase same-tick cross-object dependency should fail validation");
        let message = err.to_string();
        assert!(
            message
                .contains("component 'reader' on object 'observer' requires same-tick exact port"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Guidance must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }
}
