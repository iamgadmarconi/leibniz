//! Kernel compile-time lane construction and pre-run validation gates.

use std::{collections::BTreeMap, sync::Arc};

use super::{
    component::{
        ComponentCadence, ComponentContract, SimulationComponent, StateChannel, StateReadTiming,
    },
    dynamics::ComponentTruthSource,
    lane::{CLOCK_ENDPOINT_TOL_S, SimulationClock, SpacecraftLane},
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
        AdcsComponentConfig, ComponentObjectStateRole, RpoComponentConfig, SimulatedObjectId,
        SimulatedSpacecraft, SpacecraftComponentBlueprint, SpacecraftComponentSpec,
        adcs::AdcsComponent,
        rpo::RpoComponent,
        trajectory::{TrajectoryCommandBindings, TrajectoryComponent, TrajectoryComponentConfig},
    },
};

#[derive(Debug, Clone)]
enum ObjectTruthAuthority {
    Trajectory,
    InternalComponent { component_id: String },
}

impl ObjectTruthAuthority {
    fn has_trajectory_component(&self) -> bool {
        matches!(self, Self::Trajectory)
    }

    fn component_truth_source(&self, component_id: &str) -> ComponentTruthSource {
        match self {
            Self::Trajectory => ComponentTruthSource::ObjectState,
            Self::InternalComponent {
                component_id: authority,
            } if authority == component_id => ComponentTruthSource::InternalPropagation,
            Self::InternalComponent { .. } => ComponentTruthSource::ObjectState,
        }
    }
}

fn object_truth_authority(
    spacecraft_id: &SimulatedObjectId,
    component_specs: &[SpacecraftComponentSpec],
) -> LeibnizResult<ObjectTruthAuthority> {
    if component_specs
        .iter()
        .any(|component| component.object_state_role() == ComponentObjectStateRole::Primary)
    {
        return Ok(ObjectTruthAuthority::Trajectory);
    }
    let internal_sources = component_specs
        .iter()
        .filter(|component| {
            component.object_state_role() == ComponentObjectStateRole::InternalFallback
        })
        .map(|component| component.id().to_string())
        .collect::<Vec<_>>();
    match internal_sources.as_slice() {
        [component_id] => Ok(ObjectTruthAuthority::InternalComponent {
            component_id: component_id.clone(),
        }),
        [] => Err(LeibnizError::validation(format!(
            "simulation spacecraft '{}' has no object-state authority; attach a primary or internal-fallback object-state component",
            spacecraft_id.as_str()
        ))),
        _ => Err(LeibnizError::validation(format!(
            "simulation spacecraft '{}' has multiple internal object-state authorities {:?}; attach a trajectory component or split truth ownership explicitly",
            spacecraft_id.as_str(),
            internal_sources
        ))),
    }
}

fn trajectory_command_bindings(
    spacecraft_id: &SimulatedObjectId,
    component_specs: &[SpacecraftComponentSpec],
    has_trajectory_component: bool,
) -> LeibnizResult<TrajectoryCommandBindings> {
    if !has_trajectory_component {
        return Ok(TrajectoryCommandBindings::default());
    }
    let actuator_sources = component_specs
        .iter()
        .filter(|component| component.command_outputs().publishes_actuator())
        .map(|component| component.id().to_string())
        .collect::<Vec<_>>();
    let translational_sources = component_specs
        .iter()
        .filter(|component| component.command_outputs().publishes_translational())
        .map(|component| component.id().to_string())
        .collect::<Vec<_>>();
    let translational_source =
        unique_trajectory_command_source(spacecraft_id, "translational", translational_sources)?;
    let actuator_source =
        unique_trajectory_command_source(spacecraft_id, "actuator", actuator_sources)?;
    Ok(TrajectoryCommandBindings {
        actuator_source,
        translational_source,
    })
}

fn unique_trajectory_command_source(
    spacecraft_id: &SimulatedObjectId,
    command_role: &str,
    sources: Vec<String>,
) -> LeibnizResult<Option<String>> {
    match sources.as_slice() {
        [source] => Ok(Some(source.clone())),
        [] => Ok(None),
        _ => Err(LeibnizError::validation(format!(
            "simulation spacecraft '{}' has a trajectory component and multiple {command_role} command sources {:?}; command arbitration must be explicit",
            spacecraft_id.as_str(),
            sources
        ))),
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

struct ComponentBuildRequest<'a, 'ctx> {
    component_id: &'a str,
    blueprint: &'a dyn SpacecraftComponentBlueprint,
    spacecraft: &'a Spacecraft,
    initial_state: &'a SpacecraftState,
    scenario: &'a Arc<Validated<ScenarioSpec>>,
    options: &'a PropagationOptions,
    catalog: &'a ObjectSourceCatalog,
    clock: &'a SimulationClock,
    ctx: Context<'ctx>,
    truth_source: ComponentTruthSource,
    trajectory_command_bindings: &'a TrajectoryCommandBindings,
}

type ComponentRuntimeFactory =
    for<'a, 'ctx> fn(
        &ComponentBuildRequest<'a, 'ctx>,
    ) -> Option<LeibnizResult<Box<dyn SimulationComponent>>>;

const COMPONENT_RUNTIME_FACTORIES: &[ComponentRuntimeFactory] = &[
    build_trajectory_component_runtime,
    build_adcs_component_runtime,
    build_rpo_component_runtime,
];

fn build_trajectory_component_runtime(
    request: &ComponentBuildRequest<'_, '_>,
) -> Option<LeibnizResult<Box<dyn SimulationComponent>>> {
    let config = request
        .blueprint
        .downcast_ref::<TrajectoryComponentConfig>()?;
    Some(
        TrajectoryComponent::prepare(
            request.component_id.to_string(),
            request.spacecraft.clone(),
            request.initial_state.clone(),
            Arc::clone(request.scenario),
            request.options.clone(),
            config.maneuver_plan().clone(),
            request.clock,
            request.trajectory_command_bindings.clone(),
            request.ctx,
        )
        .map(|component| Box::new(component) as Box<dyn SimulationComponent>),
    )
}

fn build_adcs_component_runtime(
    request: &ComponentBuildRequest<'_, '_>,
) -> Option<LeibnizResult<Box<dyn SimulationComponent>>> {
    let config = request.blueprint.downcast_ref::<AdcsComponentConfig>()?;
    Some(
        AdcsComponent::prepare(
            request.component_id.to_string(),
            config.clone(),
            request.spacecraft,
            request.initial_state,
            request.clock,
            request.truth_source,
        )
        .map(|component| Box::new(component) as Box<dyn SimulationComponent>),
    )
}

fn build_rpo_component_runtime(
    request: &ComponentBuildRequest<'_, '_>,
) -> Option<LeibnizResult<Box<dyn SimulationComponent>>> {
    let config = request.blueprint.downcast_ref::<RpoComponentConfig>()?;
    Some(
        RpoComponent::prepare(
            request.component_id.to_string(),
            config.clone(),
            request.spacecraft,
            request.initial_state,
            request.catalog,
            request.clock,
            request.truth_source,
        )
        .map(|component| Box::new(component) as Box<dyn SimulationComponent>),
    )
}

fn build_component_runtime(
    request: &ComponentBuildRequest<'_, '_>,
) -> LeibnizResult<Box<dyn SimulationComponent>> {
    for factory in COMPONENT_RUNTIME_FACTORIES {
        if let Some(component) = factory(request) {
            return component;
        }
    }
    Err(LeibnizError::validation(format!(
        "simulation component '{}' kind '{}' has no registered runtime factory for blueprint '{}'",
        request.component_id,
        request.blueprint.kind().as_str(),
        request.blueprint.blueprint_type_name()
    )))
}

impl SpacecraftLane {
    pub(in crate::simulation::kernel) fn from_object(
        index: usize,
        object: SimulatedSpacecraft,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        clock: &SimulationClock,
        catalog: &ObjectSourceCatalog,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let (id, spacecraft, initial_state, component_specs) = object.into_parts();
        let truth_authority = object_truth_authority(&id, &component_specs)?;
        let has_trajectory_component = truth_authority.has_trajectory_component();
        let trajectory_command_bindings =
            trajectory_command_bindings(&id, &component_specs, has_trajectory_component)?;
        let mut components: Vec<Box<dyn SimulationComponent>> = Vec::new();
        for component_spec in component_specs {
            let (component_id, blueprint) = component_spec.into_parts();
            let truth_source = truth_authority.component_truth_source(component_id.as_str());
            let request = ComponentBuildRequest {
                component_id: component_id.as_str(),
                blueprint: blueprint.as_ref(),
                spacecraft: &spacecraft,
                initial_state: &initial_state,
                scenario: &scenario,
                options: &options,
                catalog,
                clock,
                ctx,
                truth_source,
                trajectory_command_bindings: &trajectory_command_bindings,
            };
            components.push(build_component_runtime(&request)?);
        }
        components.sort_by_key(|component| component.contract().phase());
        let mut state = ObjectStateStore::default();
        let mut source_writes = StateUnitOfWork::new();
        source_writes.put_object_state_sample(0, clock.t_start_s(), initial_state.clone());
        source_writes.commit(&mut state)?;

        Ok(Self {
            index,
            id,
            clock: clock.clone(),
            components,
            state,
        })
    }
}

pub(in crate::simulation::kernel) fn validate_lane_clocks(
    lanes: &[SpacecraftLane],
) -> LeibnizResult<()> {
    let Some(first) = lanes.first() else {
        return Ok(());
    };
    for lane in lanes.iter().skip(1) {
        if lane.clock.control_dt_s != first.clock.control_dt_s
            || lane.clock.control_tick_count != first.clock.control_tick_count
            || lane.clock.samples_s.as_ref() != first.clock.samples_s.as_ref()
        {
            return Err(LeibnizError::validation(format!(
                "simulation engine: object '{}' uses a different simulation clock than object '{}'; all spacecraft lanes must share one time grid",
                lane.id.as_str(),
                first.id.as_str()
            )));
        }
    }
    Ok(())
}

pub(in crate::simulation::kernel) fn validate_component_cadences(
    lanes: &[SpacecraftLane],
) -> LeibnizResult<()> {
    for lane in lanes {
        for contract in lane.component_contracts() {
            validate_component_cadence(lane.id.as_str(), &lane.clock, contract)?;
        }
    }
    Ok(())
}

fn validate_component_cadence(
    object_id: &str,
    clock: &SimulationClock,
    contract: &ComponentContract,
) -> LeibnizResult<()> {
    match contract.cadence() {
        ComponentCadence::Finalize => Ok(()),
        ComponentCadence::OutputSample => {
            if clock.control_dt_s().is_some() {
                return Err(LeibnizError::validation(format!(
                    "simulation engine: component '{}' on object '{}' declares output-sample cadence, but the simulation clock has a control grid; control-grid simulations require component cadence to match the shared control tick",
                    contract.id(),
                    object_id
                )));
            }
            Ok(())
        }
        ComponentCadence::ControlTick { dt_s, tick_count } => {
            let Some(clock_dt_s) = clock.control_dt_s() else {
                return Err(LeibnizError::validation(format!(
                    "simulation engine: component '{}' on object '{}' declares control-tick cadence, but the simulation clock has no control grid",
                    contract.id(),
                    object_id
                )));
            };
            if (dt_s - clock_dt_s).abs() <= CLOCK_ENDPOINT_TOL_S
                && tick_count == clock.control_tick_count()
            {
                return Ok(());
            }
            Err(LeibnizError::validation(format!(
                "simulation engine: component '{}' on object '{}' declares control grid [dt={}, ticks={}], but simulation clock control grid is [dt={}, ticks={}]",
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
        let earliest_writer_phases =
            lane.component_contracts()
                .fold(BTreeMap::new(), |mut phases, contract| {
                    for channel in contract.writes() {
                        phases
                            .entry(*channel)
                            .and_modify(|phase| {
                                if contract.phase() < *phase {
                                    *phase = contract.phase();
                                }
                            })
                            .or_insert_with(|| contract.phase());
                    }
                    phases
                });

        for contract in lane.component_contracts() {
            for dependency in contract.read_dependencies() {
                let channel = dependency.channel();
                if is_kernel_seeded_channel(channel)
                    && dependency.timing() == StateReadTiming::LatestAvailable
                {
                    continue;
                }
                let Some(earliest_writer_phase) = earliest_writer_phases.get(&channel).copied()
                else {
                    return Err(LeibnizError::validation(format!(
                        "simulation engine: component '{}' on object '{}' reads local channel '{}', but no component declares a write to that channel",
                        contract.id(),
                        lane.id.as_str(),
                        channel.as_str()
                    )));
                };
                if earliest_writer_phase > contract.phase() {
                    return Err(LeibnizError::validation(format!(
                        "simulation engine: component '{}' on object '{}' reads local channel '{}', but producer phase {:?} must not run after reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        channel.as_str(),
                        earliest_writer_phase,
                        contract.phase()
                    )));
                }
                if dependency.timing() == StateReadTiming::SameTick
                    && earliest_writer_phase >= contract.phase()
                {
                    return Err(LeibnizError::validation(format!(
                        "simulation engine: component '{}' on object '{}' requires same-tick local channel '{}', but producer phase {:?} must run before reader phase {:?}",
                        contract.id(),
                        lane.id.as_str(),
                        channel.as_str(),
                        earliest_writer_phase,
                        contract.phase()
                    )));
                }
            }
        }
    }
    Ok(())
}

fn is_kernel_seeded_channel(channel: StateChannel) -> bool {
    matches!(channel, StateChannel::ObjectState)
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
                            "simulation engine: component '{}' on object '{}' reads channel '{}' from missing object '{}'",
                            contract.id(),
                            lane.id.as_str(),
                            dependency.channel().as_str(),
                            dependency.object_id()
                        ))
                    })?;
                let earliest_writer_phase = producer_lane
                    .component_contracts()
                    .filter(|producer| producer.writes().contains(&dependency.channel()))
                    .map(ComponentContract::phase)
                    .min();
                let Some(earliest_writer_phase) = earliest_writer_phase else {
                    return Err(LeibnizError::validation(format!(
                        "simulation engine: component '{}' on object '{}' reads channel '{}' from object '{}', but that object has no component declaring a write to that channel",
                        contract.id(),
                        lane.id.as_str(),
                        dependency.channel().as_str(),
                        dependency.object_id()
                    )));
                };
                if earliest_writer_phase > contract.phase() {
                    return Err(LeibnizError::validation(format!(
                        "simulation engine: component '{}' on object '{}' reads channel '{}' from object '{}', but producer phase {:?} must not run after reader phase {:?}",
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
                        "simulation engine: component '{}' on object '{}' requires same-tick channel '{}' from object '{}', but producer phase {:?} must run before reader phase {:?}",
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
