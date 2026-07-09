//! Kernel compile-time lane construction and pre-run validation gates.
//!
//! [`KernelCompiler::compile`] turns a validated [`SimulationSpec`] into a
//! [`CompiledSimulation`]: the shared [`ClockPlan`], the object source catalog,
//! and one executable [`SpacecraftLane`] per modeled object. All pre-run
//! rejection paths (channel writer uniqueness, component cadence, component
//! dependencies) run here at compile time so the scheduler only ever executes a
//! structurally valid plan.

use std::{
    any::TypeId,
    collections::{BTreeMap, HashMap},
    sync::Arc,
};

use super::{
    clock::ClockPlan,
    component::{
        ComponentCadence, ComponentContract, ComponentKind, SimulationComponent, StateChannel,
        StateReadTiming,
    },
    lane::SpacecraftLane,
    state::ObjectStateStore,
    unit_of_work::StateUnitOfWork,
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
        SimulatedSpacecraft, SimulationSpec, SpacecraftComponentBlueprint, SpacecraftComponentSpec,
        adcs::AdcsComponent,
        lane_dynamics::LaneDynamicsSpec,
        rpo::{RpoComponent, RpoDynamicsSafetyArming},
        trajectory::{
            TrajectoryCommandBindings, TrajectoryComponent, TrajectoryComponentConfig,
            TrajectoryPrepareParams,
        },
    },
};

/// Fully compiled, execution-ready simulation plan.
///
/// Produced by [`KernelCompiler::compile`] and consumed by the scheduler; all
/// rejection paths have already run by the time this value exists.
pub(crate) struct CompiledSimulation {
    pub(in crate::simulation::kernel) clock: ClockPlan,
    pub(in crate::simulation::kernel) lanes: Vec<SpacecraftLane>,
}

/// Compile-time front end for the simulation kernel.
pub(crate) struct KernelCompiler;

impl KernelCompiler {
    /// Compile a validated simulation spec into an execution-ready plan.
    ///
    /// Builds the shared clock, object catalog, and per-object lanes, then runs
    /// every pre-run validation gate (channel writer uniqueness, component
    /// cadence, component dependencies).
    pub(crate) fn compile(
        spec: Validated<SimulationSpec>,
        ctx: Context<'_>,
    ) -> LeibnizResult<CompiledSimulation> {
        let (scenario, spacecraft, options) = spec.into_inner().into_parts();
        let clock = ClockPlan::from_options_and_spacecraft(&options, &spacecraft)?;
        let catalog = ObjectSourceCatalog::new(&spacecraft);
        let runtime_registry = ComponentRuntimeRegistry::default_registry();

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
                    &runtime_registry,
                    ctx,
                )
            })
            .collect::<LeibnizResult<Vec<_>>>()?;

        validate_component_cadences(&clock, &lanes)?;
        validate_component_dependencies(&lanes)?;

        Ok(CompiledSimulation { clock, lanes })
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
    /// Register every blueprint-level channel writer declared by a lane's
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
            command_source_may_stop: false,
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

    /// Reject a built component whose blueprint-level command declarations
    /// disagree with its contract writes: a blueprint publishing actuator or
    /// translational commands must declare an `Actuation` contract write (or
    /// its staged commands would be rejected at commit time), and a contract
    /// writing `Actuation` must have declared its command outputs (or it
    /// would bypass the `trajectory_command_bindings` source arbitration).
    fn enforce_command_output_consistency(
        &self,
        components: &[Box<dyn SimulationComponent>],
    ) -> LeibnizResult<()> {
        for component in components {
            let contract = component.contract();
            let declares_command_outputs = self
                .actuator_command_sources
                .iter()
                .chain(&self.translational_command_sources)
                .any(|source| source == contract.id());
            let writes_actuation = contract.writes().contains(&StateChannel::Actuation);
            if declares_command_outputs && !writes_actuation {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' component '{}' declares blueprint command outputs, but its contract does not write channel 'actuation'; command declarations must match contract writes",
                    self.spacecraft_id.as_str(),
                    contract.id()
                )));
            }
            if writes_actuation && !declares_command_outputs {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' component '{}' contract writes channel 'actuation', but its blueprint declares no command outputs; command declarations must match contract writes",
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
        components: &[Box<dyn SimulationComponent>],
    ) -> LeibnizResult<()> {
        const EXCLUSIVE_CHANNELS: [StateChannel; 2] =
            [StateChannel::ObjectState, StateChannel::Trajectory];
        for channel in EXCLUSIVE_CHANNELS {
            let writers = components
                .iter()
                .filter(|component| component.contract().writes().contains(&channel))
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
    blueprint: &'a dyn SpacecraftComponentBlueprint,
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
    /// Lane dynamics spec attached to this object, when present; the ADCS factory
    /// extracts the attitude-only reference-orbit decode context from it.
    dynamics: Option<&'a LaneDynamicsSpec>,
}

type ComponentRuntimeFactory =
    for<'a> fn(&ComponentBuildRequest<'a>) -> LeibnizResult<Box<dyn SimulationComponent>>;

/// Open registry mapping a blueprint's concrete type to its runtime factory.
///
/// Keyed by [`TypeId`] of the blueprint's concrete type, so adding a new
/// component kind (Extension, CommsTerminal, ...) is a single `register` call
/// rather than a match-arm or array edit.
pub(in crate::simulation::kernel) struct ComponentRuntimeRegistry {
    factories: HashMap<TypeId, ComponentRuntimeFactory>,
}

impl ComponentRuntimeRegistry {
    fn new() -> Self {
        Self {
            factories: HashMap::new(),
        }
    }

    /// Register a runtime factory for the concrete blueprint type `C`.
    fn register<C>(&mut self, factory: ComponentRuntimeFactory)
    where
        C: SpacecraftComponentBlueprint + 'static,
    {
        self.factories.insert(TypeId::of::<C>(), factory);
    }

    /// Registry with the built-in FSW component runtimes registered.
    ///
    /// The trajectory (universal dynamics) component is NOT registered here: it
    /// is synthesized once per lane by [`build_dynamics_component`] so it can
    /// observe sibling contracts before construction.
    fn default_registry() -> Self {
        let mut registry = Self::new();
        registry.register::<AdcsComponentConfig>(build_adcs_component_runtime);
        registry.register::<RpoComponentConfig>(build_rpo_component_runtime);
        registry
    }

    fn build(
        &self,
        request: &ComponentBuildRequest<'_>,
    ) -> LeibnizResult<Box<dyn SimulationComponent>> {
        let type_id = request.blueprint.as_any().type_id();
        match self.factories.get(&type_id) {
            Some(factory) => factory(request),
            None => Err(LeibnizError::validation(format!(
                "simulation component '{}' kind '{}' has no registered runtime factory for blueprint '{}'",
                request.component_id,
                request.blueprint.kind().as_str(),
                request.blueprint.blueprint_type_name()
            ))),
        }
    }
}

fn build_adcs_component_runtime(
    request: &ComponentBuildRequest<'_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    let config = downcast_blueprint::<AdcsComponentConfig>(request)?;
    // Attitude-only ADCS lanes decode position/velocity from the lane's
    // reference-orbit dynamics model; coupled lanes read r, v from the state
    // block and pass no reference orbit.
    let reference_orbit = match request.dynamics.map(|dynamics| &dynamics.model) {
        Some(LaneDynamicsModel::ReferenceOrbit { orbit }) => Some(orbit.clone()),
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
    request: &ComponentBuildRequest<'_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    let config = downcast_blueprint::<RpoComponentConfig>(request)?;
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

fn downcast_blueprint<'a, C>(request: &ComponentBuildRequest<'a>) -> LeibnizResult<&'a C>
where
    C: SpacecraftComponentBlueprint + 'static,
{
    request.blueprint.downcast_ref::<C>().ok_or_else(|| {
        LeibnizError::runtime(format!(
            "simulation component '{}' runtime factory received a mismatched blueprint '{}'",
            request.component_id,
            request.blueprint.blueprint_type_name()
        ))
    })
}

impl SpacecraftLane {
    #[allow(clippy::too_many_arguments)]
    pub(in crate::simulation::kernel) fn from_object(
        index: usize,
        object: SimulatedSpacecraft,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        clock: &ClockPlan,
        catalog: &ObjectSourceCatalog,
        runtime_registry: &ComponentRuntimeRegistry,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let (id, spacecraft, initial_state, component_specs, dynamics) = object.into_parts();
        let registry = ChannelRegistry::from_component_specs(&id, &component_specs);
        // Lane truth comes from the synthesized "trajectory" dynamics component
        // or an explicit kind-Trajectory component spec
        // (SimulatedSpacecraft::validate already rejected an explicit trajectory
        // component alongside dynamics).
        let has_truth_writer = dynamics.is_some()
            || component_specs
                .iter()
                .any(|component| component.kind() == ComponentKind::Trajectory);
        if !has_truth_writer {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' has no object-state authority; attach lane dynamics (SimulatedSpacecraft::with_dynamics) or a trajectory component",
                id.as_str()
            )));
        }
        let mut trajectory_command_bindings = registry.trajectory_command_bindings()?;
        // K4: an RPO FSW may legitimately stop commanding mid-span after
        // latching a terminal outcome (capture, budget abort, safety
        // dispatch); the lane dynamics then coasts holding the last commands
        // instead of hard-erroring on the stale sample.
        trajectory_command_bindings.command_source_may_stop =
            component_specs.iter().any(|component| {
                component
                    .blueprint()
                    .downcast_ref::<RpoComponentConfig>()
                    .is_some()
            });
        // K4: at most one RPO component hands its armed safety conditions to
        // the lane dynamics; collected before any component build so the
        // duplication rejection is deterministic and early.
        let safety_arming = collect_rpo_safety_arming(&id, &component_specs)?;

        // Build every non-dynamics component first so the synthesized dynamics
        // component can observe sibling contracts (declared interior
        // sub-cadences) before it is constructed.
        let mut components: Vec<Box<dyn SimulationComponent>> = Vec::new();
        let mut explicit_trajectory_spec: Option<SpacecraftComponentSpec> = None;
        for component_spec in component_specs {
            if component_spec.kind() == ComponentKind::Trajectory {
                explicit_trajectory_spec = Some(component_spec);
                continue;
            }
            let (component_id, blueprint) = component_spec.into_parts();
            let request = ComponentBuildRequest {
                component_id: component_id.as_str(),
                blueprint: blueprint.as_ref(),
                spacecraft: &spacecraft,
                initial_state: &initial_state,
                scenario_epoch_et: scenario.epoch_et(),
                catalog,
                clock,
                dynamics: dynamics.as_ref(),
            };
            components.push(runtime_registry.build(&request)?);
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
            &id,
            &spacecraft,
            &initial_state,
            &scenario,
            &options,
            clock,
            ctx,
            dynamics.as_ref(),
            explicit_trajectory_spec.as_ref(),
            trajectory_command_bindings,
            sub_cadence_multiplicity,
            safety_arming,
        )?;
        // K6 (frozen convention: single truth writer, one flat layout per
        // trace): seed tick 0 with the state the LANE RUNTIME will emit when
        // its prepare-time layout promotion changed the flat dimension
        // (`Translational6` to `TranslationalMass7` for mass-sensitive
        // dynamics — drag/SRP/finite burns). When the dimensions agree the
        // caller-supplied initial state is kept bit-identical.
        let truth_seed_state = {
            let truth_state = dynamics_component.initial_truth_state()?;
            if truth_state.to_state_vector().len() == initial_state.to_state_vector().len() {
                initial_state.clone()
            } else {
                truth_state
            }
        };
        components.push(Box::new(dynamics_component));

        components.sort_by_key(|component| component.contract().phase());
        ChannelRegistry::enforce_exclusive_channel_writers(&id, &components)?;
        registry.enforce_command_output_consistency(&components)?;

        let mut state = ObjectStateStore::default();
        let mut source_writes = StateUnitOfWork::new();
        source_writes.put_object_state_sample(0, clock.t_start_s(), truth_seed_state);
        source_writes.commit(&mut state)?;

        // Run each component's compile-time seed hook right after the kernel's
        // initial object-state seed, committed with the component's provenance.
        for component in &mut components {
            let mut seed_writes = StateUnitOfWork::new();
            component.seed(&state, &mut seed_writes)?;
            seed_writes.commit_from_component(&mut state, component.contract(), None)?;
        }

        Ok(Self {
            index,
            id,
            components,
            state,
        })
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
        let Some(config) = component.blueprint().downcast_ref::<RpoComponentConfig>() else {
            continue;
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

/// Fold declared sibling sub-cadences into one interval multiplicity via the
/// least common multiple, so the enriched interval grid contains every
/// component's exact interior sample points.
fn fold_sub_cadence_multiplicities(
    id: &SimulatedObjectId,
    multiplicities: impl Iterator<Item = u32>,
) -> LeibnizResult<u32> {
    let overflow_error = || {
        LeibnizError::validation(format!(
            "simulation spacecraft '{}' declared sub-cadences whose least common multiple \
             exceeds the supported interior grid density",
            id.as_str()
        ))
    };
    let mut folded: u64 = 1;
    for multiplicity in multiplicities {
        let multiplicity = u64::from(multiplicity.max(1));
        // The division by the gcd is exact; only the multiplication can
        // overflow, and it must surface as the validation error rather than
        // wrapping in release builds.
        folded = (folded / gcd(folded, multiplicity))
            .checked_mul(multiplicity)
            .ok_or_else(overflow_error)?;
    }
    u32::try_from(folded).map_err(|_| overflow_error())
}

fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

/// Build the single dynamics ("trajectory") component for a lane, from either an
/// explicit trajectory component spec or a synthesized [`LaneDynamicsSpec`].
#[allow(clippy::too_many_arguments)]
fn build_dynamics_component(
    id: &SimulatedObjectId,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    scenario: &Arc<Validated<ScenarioSpec>>,
    options: &PropagationOptions,
    clock: &ClockPlan,
    ctx: Context<'_>,
    dynamics: Option<&LaneDynamicsSpec>,
    explicit_trajectory_spec: Option<&SpacecraftComponentSpec>,
    command_bindings: TrajectoryCommandBindings,
    sub_cadence_multiplicity: u32,
    safety_arming: Option<(String, RpoDynamicsSafetyArming)>,
) -> LeibnizResult<TrajectoryComponent> {
    let (component_id, model, maneuver_plan, torques, truth_magnetic_field) = match dynamics {
        Some(spec) => (
            // Frozen K2 id so record provenance and command-binding behavior
            // match the explicit-component path.
            crate::simulation::trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID.to_string(),
            spec.model.clone(),
            spec.maneuver_plan.clone(),
            spec.torques.clone(),
            spec.truth_magnetic_field,
        ),
        None => {
            let spec = explicit_trajectory_spec.ok_or_else(|| {
                // Unreachable: `from_object` only calls this after its truth-writer
                // check, which guarantees a lane dynamics spec or a kind-Trajectory
                // component spec exists.
                LeibnizError::validation(format!(
                    "simulation spacecraft '{}' has a trajectory authority but neither a lane dynamics spec nor an explicit trajectory component",
                    id.as_str()
                ))
            })?;
            let config = spec
                .blueprint()
                .downcast_ref::<TrajectoryComponentConfig>()
                .ok_or_else(|| {
                    // User-reachable: a custom blueprint may declare kind
                    // Trajectory; kind-Trajectory specs are rejected loudly,
                    // never silently dropped.
                    LeibnizError::validation(format!(
                        "simulation spacecraft '{}' component '{}' has kind 'trajectory' but is not a trajectory component config; it cannot be lowered into the lane dynamics component",
                        id.as_str(),
                        spec.id()
                    ))
                })?;
            (
                spec.id().to_string(),
                LaneDynamicsModel::Scenario,
                config.maneuver_plan().clone(),
                Vec::new(),
                None,
            )
        }
    };
    let component = TrajectoryComponent::prepare(
        TrajectoryPrepareParams {
            component_id,
            spacecraft: spacecraft.clone(),
            initial_state: initial_state.clone(),
            scenario: Arc::clone(scenario),
            options: options.clone(),
            model,
            maneuver_plan,
            torques,
            truth_magnetic_field,
            sub_cadence_multiplicity,
            command_bindings,
            safety_arming,
        },
        clock,
        ctx,
    )?;
    Ok(component)
}

pub(in crate::simulation::kernel) fn validate_component_cadences(
    clock: &ClockPlan,
    lanes: &[SpacecraftLane],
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
        ComponentCadence::Finalize => Ok(()),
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
    lanes: &[SpacecraftLane],
) -> LeibnizResult<()> {
    validate_local_component_dependencies(lanes)?;
    validate_cross_object_dependencies(lanes)
}

fn validate_local_component_dependencies(lanes: &[SpacecraftLane]) -> LeibnizResult<()> {
    for lane in lanes {
        let lane_has_trajectory = lane_has_trajectory_writer(lane);
        for contract in lane.component_contracts() {
            for dependency in contract.read_dependencies() {
                let channel = dependency.channel();
                if dependency.timing() == StateReadTiming::LatestAvailable
                    && is_dynamics_seeded_read(channel, lane_has_trajectory)
                {
                    continue;
                }
                // Earliest producer phase EXCLUDING the reader's own writes:
                // a component must not satisfy its own dependency gate by
                // declaring a write to the channel it reads.
                let earliest_producer_phase = lane
                    .component_contracts()
                    .filter(|producer| producer.id() != contract.id())
                    .filter(|producer| producer.writes().contains(&channel))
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
                            && !contract.writes().contains(&channel)
                        {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' reads local channel '{}', but no component declares a write to that channel",
                                contract.id(),
                                lane.id.as_str(),
                                channel.as_str()
                            )));
                        }
                    }
                    // A same-tick read requires a strictly earlier-phase
                    // producer this tick; the reader's own write can never
                    // provide it.
                    StateReadTiming::SameTick => {
                        let Some(earliest_producer_phase) = earliest_producer_phase else {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' requires same-tick local channel '{}', but no other component declares a write to that channel",
                                contract.id(),
                                lane.id.as_str(),
                                channel.as_str()
                            )));
                        };
                        if earliest_producer_phase >= contract.phase() {
                            return Err(LeibnizError::validation(format!(
                                "simulation kernel: component '{}' on object '{}' requires same-tick local channel '{}', but producer phase {:?} must run before reader phase {:?}",
                                contract.id(),
                                lane.id.as_str(),
                                channel.as_str(),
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

/// Whether a lane declares the single dynamics ("trajectory") writer.
fn lane_has_trajectory_writer(lane: &SpacecraftLane) -> bool {
    lane.component_contracts()
        .any(|contract| contract.kind() == ComponentKind::Trajectory)
}

/// Whether a lane's dynamics component seeds the tick-0 `Trajectory` interval
/// at compile time (command-free run mode with one-interval lookahead).
///
/// Live-input dynamics lanes do NOT seed: their interval for tick k is
/// committed during tick k's Integrate phase, so at tick 0 no interval exists
/// until after the Integrate phase has run.
fn lane_seeds_tick_zero_trajectory(lane: &SpacecraftLane) -> bool {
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
fn is_dynamics_seeded_read(channel: StateChannel, producer_has_trajectory: bool) -> bool {
    match channel {
        StateChannel::ObjectState => true,
        StateChannel::Trajectory => producer_has_trajectory,
        _ => false,
    }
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
    channel: StateChannel,
    producer_lane: &SpacecraftLane,
) -> bool {
    match channel {
        StateChannel::ObjectState => true,
        StateChannel::Trajectory => lane_seeds_tick_zero_trajectory(producer_lane),
        _ => false,
    }
}

fn validate_cross_object_dependencies(lanes: &[SpacecraftLane]) -> LeibnizResult<()> {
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
                    && is_cross_object_dynamics_seeded_read(dependency.channel(), producer_lane)
                {
                    continue;
                }
                let earliest_writer_phase = producer_lane
                    .component_contracts()
                    .filter(|producer| producer.writes().contains(&dependency.channel()))
                    .map(ComponentContract::phase)
                    .min();
                let Some(earliest_writer_phase) = earliest_writer_phase else {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' reads channel '{}' from object '{}', but that object has no component declaring a write to that channel",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.channel().as_str(),
                        dependency.object_id()
                    )));
                };
                if dependency.timing() == StateReadTiming::LatestAvailable
                    && dependency.channel() == StateChannel::Trajectory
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
                        "simulation kernel: component '{}' on object '{}' reads channel '{}' from object '{}', but producer phase {:?} must not run after reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.channel().as_str(),
                        dependency.object_id(),
                        earliest_writer_phase,
                        contract.phase()
                    )));
                }
                if dependency.timing() == StateReadTiming::SameTick
                    && earliest_writer_phase >= contract.phase()
                {
                    return Err(LeibnizError::validation(format!(
                        "simulation kernel: component '{}' on object '{}' requires same-tick channel '{}' from object '{}', but producer phase {:?} must run before reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.channel().as_str(),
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
    use std::{any::Any, sync::Arc};

    use super::{
        ChannelRegistry, KernelCompiler, validate_component_cadences,
        validate_component_dependencies,
    };
    use crate::{
        dynamics::{
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::ManeuverPlan,
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::{
            scenario::{BodyId, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            validation::Validated,
        },
        simulation::{
            ComponentClockRequirement, ComponentCommandOutputs, SimulatedObjectId,
            SimulatedSpacecraft, SimulationSpec, SpacecraftComponentBlueprint,
            SpacecraftComponentSpec,
            kernel::{
                ClockPlan, SpacecraftLane,
                component::{
                    ComponentCadence, ComponentContract, ComponentKind, CrossObjectStateRead,
                    SimulationComponent, SimulationPhase, SimulationTickContext, StateChannel,
                },
                state::ObjectStateStore,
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
            Some(BodyId::new("earth").expect("earth id should be valid")),
            vec![BodyId::new("earth").expect("earth id should be valid")],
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
        )
        .expect("simulated spacecraft should validate")
    }

    fn context<'a>(spice: &'a NoOpSpice, bodies: &'a BodyRegistry) -> Context<'a> {
        Context::new(spice, bodies)
    }

    // --- Test-only blueprints ---------------------------------------------------

    #[derive(Debug, Clone)]
    struct UnregisteredExtensionComponentConfig;

    impl SpacecraftComponentBlueprint for UnregisteredExtensionComponentConfig {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn kind(&self) -> ComponentKind {
            ComponentKind::Extension
        }

        fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
            None
        }

        fn command_outputs(&self) -> ComponentCommandOutputs {
            ComponentCommandOutputs::none()
        }

        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }
    }

    #[derive(Debug, Clone)]
    struct LiveCommandComponentConfig;

    impl SpacecraftComponentBlueprint for LiveCommandComponentConfig {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn kind(&self) -> ComponentKind {
            ComponentKind::Extension
        }

        fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
            None
        }

        fn command_outputs(&self) -> ComponentCommandOutputs {
            ComponentCommandOutputs::actuator_and_translational()
        }

        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }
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
        ) -> LeibnizResult<bool> {
            Ok(false)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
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
        reads: Vec<StateChannel>,
        writes: Vec<StateChannel>,
    ) -> ComponentContract {
        ComponentContract::new(id, ComponentKind::Extension, phase, cadence, reads, writes)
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
    ) -> LeibnizResult<SpacecraftLane> {
        Ok(SpacecraftLane {
            index,
            id: SimulatedObjectId::new(id)?,
            components,
            state: ObjectStateStore::default(),
        })
    }

    // --- Zero-authority rejection ------------------------------------------------

    #[test]
    fn compile_rejects_lane_with_no_object_state_authority() {
        // LiveCommandComponentConfig publishes commands only and owns no truth
        // (translational+actuator command outputs — exactly the K4 RPO
        // component shape) — so a lane with only this component and no lane
        // dynamics has no truth writer and must be rejected.
        let component = SpacecraftComponentSpec::new("cmd-only", LiveCommandComponentConfig)
            .expect("live-command component should validate");
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components("sat-no-truth", vec![component])],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let err = KernelCompiler::compile(spec, context(&spice, &bodies))
            .err()
            .expect("a lane without an object-state authority must be rejected at compile");
        let msg = err.to_string();
        assert!(
            msg.contains("no object-state authority"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("sat-no-truth"),
            "error should name the offending lane: {msg}"
        );
    }

    // --- K4 RPO safety-arming collection -----------------------------------------

    fn armed_rpo_component_config(target_id: &str) -> crate::simulation::RpoComponentConfig {
        use crate::{
            adcs::{
                AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, PdGains,
                WheelAllocatorConfig,
            },
            dynamics::rpo::{
                KeepOutZoneShape, RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig,
                RpoTargetAttitudeConfig, SafetyConditionSpec, SafetyConfig, ScriptedAttitudeMode,
                ViolationPolicy,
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
            phases: Vec::new(),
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
        })
    }

    #[test]
    fn collect_rpo_safety_arming_collects_the_single_arming_source() -> LeibnizResult<()> {
        let id = SimulatedObjectId::new("chaser")?;
        let specs = vec![
            SpacecraftComponentSpec::new("cmd-only", LiveCommandComponentConfig)?,
            SpacecraftComponentSpec::new("rpo", armed_rpo_component_config("rpo-target"))?,
        ];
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
            SpacecraftComponentSpec::new("rpo-a", armed_rpo_component_config("rpo-target"))?,
            SpacecraftComponentSpec::new("rpo-b", armed_rpo_component_config("rpo-target"))?,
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
            vec![StateChannel::ObjectState, StateChannel::Trajectory],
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
            ComponentKind::Extension,
            phase,
            control_tick(2),
            Vec::new(),
            vec![StateChannel::Diagnostics],
        )
        .with_cross_object_reads(vec![CrossObjectStateRead::new(
            "target",
            StateChannel::Trajectory,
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

    #[test]
    fn cross_object_trajectory_read_after_integrate_is_allowed_for_unseeded_producer()
    -> LeibnizResult<()> {
        // A reader at/after the Integrate phase sees the same-tick interval, so
        // an unseeded producer is fine.
        let producer = probe_lane(
            0,
            "target",
            vec![ProbeComponent::boxed(trajectory_writer_contract(false))],
        )?;
        let reader = probe_lane(
            1,
            "chaser",
            vec![ProbeComponent::boxed(cross_trajectory_reader_contract(
                SimulationPhase::Trace,
            ))],
        )?;

        validate_component_dependencies(&[producer, reader])
            .expect("post-Integrate readers observe the same-tick interval");
        Ok(())
    }

    // --- Unknown-blueprint rejection (ported from mod.rs) -----------------------

    #[test]
    fn compile_rejects_unregistered_component_blueprints() {
        // A truth writer is required so the lane reaches the runtime-registry
        // build (the truth-writer check runs first).
        let trajectory = SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
            .expect("trajectory component should validate");
        let component =
            SpacecraftComponentSpec::new("extension", UnregisteredExtensionComponentConfig)
                .expect("extension component should validate");
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components(
                "sat-extension",
                vec![trajectory, component],
            )],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let err = KernelCompiler::compile(spec, context(&spice, &bodies))
            .err()
            .expect("unregistered component blueprints must fail loudly");
        let msg = err.to_string();

        assert!(
            msg.contains("no registered runtime factory"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("kind 'extension'"),
            "error should include the generic component kind: {msg}"
        );
    }

    // --- Non-config kind-Trajectory blueprint rejection --------------------------

    #[derive(Debug, Clone)]
    struct FakeTrajectoryBlueprintConfig;

    impl SpacecraftComponentBlueprint for FakeTrajectoryBlueprintConfig {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn kind(&self) -> ComponentKind {
            ComponentKind::Trajectory
        }

        fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
            None
        }

        fn command_outputs(&self) -> ComponentCommandOutputs {
            ComponentCommandOutputs::none()
        }

        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// Pins the not-silently-dropped guarantee that replaced the deleted role
    /// check: a kind-Trajectory blueprint that is not a
    /// `TrajectoryComponentConfig` is rejected loudly at compile.
    #[test]
    fn compile_rejects_kind_trajectory_blueprint_that_is_not_a_trajectory_config() {
        let component =
            SpacecraftComponentSpec::new("fake-trajectory", FakeTrajectoryBlueprintConfig)
                .expect("fake trajectory component should validate");
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components("sat-fake-traj", vec![component])],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let err = KernelCompiler::compile(spec, context(&spice, &bodies))
            .err()
            .expect("a non-config kind-Trajectory blueprint must be rejected at compile");
        let msg = err.to_string();
        assert!(
            msg.contains("sat-fake-traj"),
            "error should name the offending lane: {msg}"
        );
        assert!(
            msg.contains("fake-trajectory"),
            "error should name the offending component: {msg}"
        );
        assert!(msg.contains("cannot be lowered"), "unexpected error: {msg}");
    }

    // --- Duplicate-writer rejection --------------------------------------------

    #[test]
    fn compile_rejects_multiple_translational_command_sources() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components(
                "sat-arbitration",
                vec![
                    SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
                        .expect("trajectory component should validate"),
                    SpacecraftComponentSpec::new("cmd-a", LiveCommandComponentConfig)
                        .expect("first live-command component should validate"),
                    SpacecraftComponentSpec::new("cmd-b", LiveCommandComponentConfig)
                        .expect("second live-command component should validate"),
                ],
            )],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let err = KernelCompiler::compile(spec, context(&spice, &bodies))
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
                vec![StateChannel::ObjectState],
            )),
            ProbeComponent::boxed(probe_contract(
                "dyn-b",
                SimulationPhase::Integrate,
                control_tick(2),
                Vec::new(),
                vec![StateChannel::ObjectState],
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

    // --- Blueprint command outputs vs contract writes ----------------------------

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
    fn command_consistency_rejects_blueprint_commands_without_actuation_write() -> LeibnizResult<()>
    {
        let id = SimulatedObjectId::new("sat-consistency")?;
        let registry = command_registry(&id, vec!["fsw".to_string()]);
        let components = vec![ProbeComponent::boxed(probe_contract(
            "fsw",
            SimulationPhase::Control,
            control_tick(2),
            Vec::new(),
            vec![StateChannel::Diagnostics],
        ))];

        let err = registry
            .enforce_command_output_consistency(&components)
            .expect_err("blueprint command outputs without an Actuation contract write must fail");
        let msg = err.to_string();
        assert!(
            msg.contains("declares blueprint command outputs")
                && msg.contains("fsw")
                && msg.contains("sat-consistency"),
            "unexpected error: {msg}"
        );
        Ok(())
    }

    #[test]
    fn command_consistency_rejects_actuation_write_without_blueprint_commands() -> LeibnizResult<()>
    {
        let id = SimulatedObjectId::new("sat-consistency")?;
        let registry = command_registry(&id, Vec::new());
        let components = vec![ProbeComponent::boxed(probe_contract(
            "stealth-commander",
            SimulationPhase::Control,
            control_tick(2),
            Vec::new(),
            vec![StateChannel::Actuation],
        ))];

        let err = registry
            .enforce_command_output_consistency(&components)
            .expect_err("an Actuation contract write without blueprint command outputs must fail");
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
                vec![StateChannel::Actuation],
            )),
            // A non-command component with no Actuation write is consistent.
            ProbeComponent::boxed(probe_contract(
                "tracer",
                SimulationPhase::Trace,
                control_tick(2),
                Vec::new(),
                vec![StateChannel::Diagnostics],
            )),
        ];

        registry
            .enforce_command_output_consistency(&components)
            .expect("matching blueprint command outputs and contract writes must pass");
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
                SimulationPhase::Trace,
                ComponentCadence::ControlTick {
                    dt_s: 0.5,
                    tick_count: 4,
                },
                Vec::new(),
                vec![StateChannel::Diagnostics],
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
                SimulationPhase::Trace,
                ComponentCadence::OutputSample,
                Vec::new(),
                vec![StateChannel::Diagnostics],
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
                vec![StateChannel::Payload],
                vec![StateChannel::Diagnostics],
            ))],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("missing local producer should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'payload-reader' on object 'source' reads local channel 'payload'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("no component declares a write"),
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
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Events],
                )),
                ProbeComponent::boxed(probe_contract(
                    "writer",
                    SimulationPhase::Trace,
                    control_tick(2),
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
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
            vec![StateChannel::Events, StateChannel::Diagnostics],
        )
        .with_same_tick_reads(vec![StateChannel::Diagnostics]);
        let lane = probe_lane(
            0,
            "source",
            vec![
                ProbeComponent::boxed(reader),
                ProbeComponent::boxed(probe_contract(
                    "late-writer",
                    SimulationPhase::Trace,
                    control_tick(2),
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )),
            ],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("a same-tick reader's own write must not satisfy the dependency gate");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' requires same-tick local channel 'diagnostics'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Trace must run before reader phase Guidance"),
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
            vec![StateChannel::Diagnostics],
        )
        .with_same_tick_reads(vec![StateChannel::Diagnostics]);
        let lane = probe_lane(0, "source", vec![ProbeComponent::boxed(reader)])?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("a same-tick read with no other producer must fail validation");
        let message = err.to_string();
        assert!(
            message.contains("no other component declares a write"),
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
            vec![StateChannel::Diagnostics],
            vec![StateChannel::Diagnostics],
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
            vec![StateChannel::Events],
        )
        .with_same_tick_reads(vec![StateChannel::Diagnostics]);
        let lane = probe_lane(
            0,
            "source",
            vec![
                ProbeComponent::boxed(probe_contract(
                    "writer",
                    SimulationPhase::Guidance,
                    control_tick(2),
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )),
                ProbeComponent::boxed(reader),
            ],
        )?;

        let err = validate_component_dependencies(&[lane])
            .expect_err("same-phase same-tick local dependency should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' requires same-tick local channel 'diagnostics'"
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
                vec![StateChannel::Diagnostics],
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
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", StateChannel::Diagnostics),
                ]),
            )],
        )?;

        let err = validate_component_dependencies(&[writer_lane, reader_lane])
            .expect_err("same-phase same-tick cross-object dependency should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'reader' on object 'observer' requires same-tick channel 'diagnostics' from object 'source'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Guidance must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }
}
