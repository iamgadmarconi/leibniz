//! Unified spacecraft-centric simulation boundary.
//!
//! This module is the public simulation surface: callers provide one
//! [`SimulationSpec`] containing all modeled spacecraft and receive one
//! [`SimulationRun`] with per-object telemetry. Execution is owned by the
//! engine module, which builds object lanes over one shared simulation clock.

use std::{
    any::Any,
    collections::{BTreeMap, HashSet},
    fmt,
    sync::Arc,
};

pub mod adcs;
pub mod comms;
pub mod engine;
pub mod kernel;
pub mod rpo;
pub use adcs::{AdcsComponentConfig, AdcsSpacecraftConfig, AdcsTruthConfig};
pub use comms::SimulationRunCommsAdapter;
pub use engine::{SimulationClock, SimulationEngine, SpacecraftLane};
pub use kernel::{
    ActuatorCommandSample, ComponentCadence, ComponentContract, ComponentKind, ComponentOutput,
    ComponentState, ComponentStateSample, ComponentStateValue, CrossObjectStateRead,
    ObjectStateSample, ObjectStateSnapshot, ObjectStateStore, SimulationComponent, SimulationPhase,
    SimulationStateSnapshot, SimulationTick, SimulationTickContext, StateChannel, StateKey,
    StateProvenance, StateReadDependency, StateReadTiming, StateRecord, StateRecordMetadata,
    StateUnitOfWork, StateValue, TrajectoryInterval, TrajectorySample, TranslationalCommandSample,
};
pub use rpo::{RpoComponentConfig, RpoSpacecraftConfig, RpoTargetSource};

use crate::{
    dynamics::{
        maneuvers::types::ManeuverPlan,
        propagation::{PropagationOptions, service::EventOutcome},
        trajectory::Trajectory,
    },
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Stable identifier for an object in a simulation run.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct SimulatedObjectId(String);

impl SimulatedObjectId {
    /// Create an object id, rejecting empty or whitespace-only values.
    pub fn new(value: impl Into<String>) -> LeibnizResult<Self> {
        let value = value.into();
        let trimmed = value.trim();
        if trimmed.is_empty() {
            return Err(LeibnizError::validation(
                "simulation object id must be non-empty",
            ));
        }
        Ok(Self(trimmed.to_string()))
    }

    /// Borrow the canonical string value.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// One spacecraft object modeled by a [`SimulationSpec`].
#[derive(Debug, Clone)]
pub struct SimulatedSpacecraft {
    id: SimulatedObjectId,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    components: Vec<SpacecraftComponentSpec>,
}

impl SimulatedSpacecraft {
    /// Create a spacecraft entry for a unified simulation run.
    pub fn new(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        components: Vec<SpacecraftComponentSpec>,
    ) -> LeibnizResult<Self> {
        let object = Self {
            id,
            spacecraft,
            initial_state,
            components,
        };
        object.validate()?;
        Ok(object)
    }

    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Canonical spacecraft model.
    pub fn spacecraft(&self) -> &Spacecraft {
        &self.spacecraft
    }

    /// Initial simulation state.
    pub fn initial_state(&self) -> &SpacecraftState {
        &self.initial_state
    }

    /// Components attached to this spacecraft lane.
    pub fn components(&self) -> &[SpacecraftComponentSpec] {
        &self.components
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.spacecraft.validate()?;
        self.initial_state.validate()?;
        if self.components.is_empty() {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' requires at least one component",
                self.id.as_str()
            )));
        }
        let mut ids = HashSet::with_capacity(self.components.len());
        let mut primary_object_state_authority_count = 0_usize;
        for component in &self.components {
            component.validate()?;
            if !ids.insert(component.id()) {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' has duplicate component id '{}'",
                    self.id.as_str(),
                    component.id()
                )));
            }
            if component.object_state_role() == ComponentObjectStateRole::Primary {
                primary_object_state_authority_count += 1;
            }
        }
        if primary_object_state_authority_count > 1 {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' accepts at most one primary object-state authority component, got {primary_object_state_authority_count}",
                self.id.as_str()
            )));
        }
        validate_planned_trajectory_has_no_live_command_sources(&self.id, &self.components)?;
        Ok(())
    }

    fn into_parts(
        self,
    ) -> (
        SimulatedObjectId,
        Spacecraft,
        SpacecraftState,
        Vec<SpacecraftComponentSpec>,
    ) {
        (
            self.id,
            self.spacecraft,
            self.initial_state,
            self.components,
        )
    }
}

/// Component role for producing authoritative object state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComponentObjectStateRole {
    /// Component does not own object-state authority.
    None,
    /// Component is the primary object-state authority when present.
    Primary,
    /// Component can internally advance object state when no primary authority exists.
    InternalFallback,
}

/// Command channels a component can publish for trajectory realization.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ComponentCommandOutputs {
    actuator: bool,
    translational: bool,
}

impl ComponentCommandOutputs {
    /// Component publishes no trajectory-realization commands.
    pub fn none() -> Self {
        Self::default()
    }

    /// Component publishes actuator commands.
    pub fn actuator_only() -> Self {
        Self {
            actuator: true,
            translational: false,
        }
    }

    /// Component publishes actuator and translational commands.
    pub fn actuator_and_translational() -> Self {
        Self {
            actuator: true,
            translational: true,
        }
    }

    /// Whether this component publishes actuator commands.
    pub fn publishes_actuator(self) -> bool {
        self.actuator
    }

    /// Whether this component publishes translational commands.
    pub fn publishes_translational(self) -> bool {
        self.translational
    }
}

/// Time-grid requirement declared by one executable component.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComponentClockRequirement {
    t_start_s: f64,
    dt_s: f64,
    tick_count: usize,
}

impl ComponentClockRequirement {
    /// Build a component clock requirement.
    pub fn new(t_start_s: f64, dt_s: f64, tick_count: usize) -> Self {
        Self {
            t_start_s,
            dt_s,
            tick_count,
        }
    }

    /// First component tick time, seconds.
    pub fn t_start_s(self) -> f64 {
        self.t_start_s
    }

    /// Component tick length, seconds.
    pub fn dt_s(self) -> f64 {
        self.dt_s
    }

    /// Number of component control ticks.
    pub fn tick_count(self) -> usize {
        self.tick_count
    }

    /// End time implied by this component clock.
    pub fn t_final_s(self) -> f64 {
        self.t_start_s + self.tick_count as f64 * self.dt_s
    }
}

/// Erased executable component blueprint attached to one spacecraft lane.
pub trait SpacecraftComponentBlueprint: fmt::Debug + Send + Sync {
    /// Expose this blueprint for runtime factory downcasting.
    fn as_any(&self) -> &dyn Any;

    /// Concrete Rust blueprint type name.
    fn blueprint_type_name(&self) -> &'static str {
        std::any::type_name::<Self>()
    }

    /// Component family.
    fn kind(&self) -> ComponentKind;

    /// Shared-clock requirement declared by this component config, when it is tick-driven.
    fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement>;

    /// Object-state authority role declared by this component config.
    fn object_state_role(&self) -> ComponentObjectStateRole;

    /// Command outputs declared by this component config.
    fn command_outputs(&self) -> ComponentCommandOutputs;

    /// Whether this component executes a preplanned trajectory that cannot
    /// consume live trajectory-realization commands.
    fn has_planned_trajectory(&self) -> bool {
        false
    }

    /// Validate the domain payload represented by this component config.
    fn validate(&self) -> LeibnizResult<()>;
}

impl dyn SpacecraftComponentBlueprint + '_ {
    pub(crate) fn downcast_ref<T>(&self) -> Option<&T>
    where
        T: SpacecraftComponentBlueprint + 'static,
    {
        self.as_any().downcast_ref::<T>()
    }
}

/// Trajectory component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct TrajectoryComponentConfig {
    maneuver_plan: ManeuverPlan,
}

impl TrajectoryComponentConfig {
    /// Build a trajectory component config.
    pub fn new(maneuver_plan: ManeuverPlan) -> Self {
        Self { maneuver_plan }
    }

    /// Maneuver plan executed by the trajectory runtime.
    pub fn maneuver_plan(&self) -> &ManeuverPlan {
        &self.maneuver_plan
    }
}

impl SpacecraftComponentBlueprint for TrajectoryComponentConfig {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn kind(&self) -> ComponentKind {
        ComponentKind::Trajectory
    }

    fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        None
    }

    fn object_state_role(&self) -> ComponentObjectStateRole {
        ComponentObjectStateRole::Primary
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        ComponentCommandOutputs::none()
    }

    fn has_planned_trajectory(&self) -> bool {
        !self.maneuver_plan.is_empty()
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.maneuver_plan.clone().validate().map(|_| ())
    }
}

/// Executable component configuration attached to one spacecraft lane.
#[derive(Debug, Clone)]
pub struct SpacecraftComponentSpec {
    id: String,
    blueprint: Arc<dyn SpacecraftComponentBlueprint>,
}

impl SpacecraftComponentSpec {
    /// Build a trajectory component with an optional maneuver plan.
    pub fn trajectory(id: impl Into<String>, maneuver_plan: ManeuverPlan) -> LeibnizResult<Self> {
        Self::new(id, TrajectoryComponentConfig::new(maneuver_plan))
    }

    /// Build an ADCS component.
    pub fn adcs(id: impl Into<String>, config: AdcsComponentConfig) -> LeibnizResult<Self> {
        Self::new(id, config)
    }

    /// Build an RPO/guidance component.
    pub fn rpo(id: impl Into<String>, config: RpoComponentConfig) -> LeibnizResult<Self> {
        Self::new(id, config)
    }

    /// Build a component from a validated config payload.
    pub fn new<C>(id: impl Into<String>, config: C) -> LeibnizResult<Self>
    where
        C: SpacecraftComponentBlueprint + 'static,
    {
        let component = Self {
            id: id.into().trim().to_string(),
            blueprint: Arc::new(config),
        };
        component.validate()?;
        Ok(component)
    }

    /// Stable component id within its spacecraft lane.
    pub fn id(&self) -> &str {
        &self.id
    }

    /// Component family.
    pub fn kind(&self) -> ComponentKind {
        self.blueprint.kind()
    }

    /// Component blueprint.
    pub fn blueprint(&self) -> &dyn SpacecraftComponentBlueprint {
        self.blueprint.as_ref()
    }

    /// Shared-clock requirement declared by this component, when it is tick-driven.
    pub fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        self.blueprint.clock_requirement(simulation_start_s)
    }

    /// Object-state authority role declared by this component.
    pub fn object_state_role(&self) -> ComponentObjectStateRole {
        self.blueprint.object_state_role()
    }

    /// Command outputs declared by this component.
    pub fn command_outputs(&self) -> ComponentCommandOutputs {
        self.blueprint.command_outputs()
    }

    fn has_planned_trajectory(&self) -> bool {
        self.blueprint.has_planned_trajectory()
    }

    fn into_parts(self) -> (String, Arc<dyn SpacecraftComponentBlueprint>) {
        (self.id, self.blueprint)
    }

    fn validate(&self) -> LeibnizResult<()> {
        if self.id.is_empty() {
            return Err(LeibnizError::validation(
                "simulation component id must be non-empty",
            ));
        }
        self.blueprint.validate()
    }
}

fn validate_planned_trajectory_has_no_live_command_sources(
    spacecraft_id: &SimulatedObjectId,
    components: &[SpacecraftComponentSpec],
) -> LeibnizResult<()> {
    let Some(trajectory_id) = components
        .iter()
        .find(|component| component.has_planned_trajectory())
        .map(|component| component.id())
    else {
        return Ok(());
    };

    let command_sources = components
        .iter()
        .filter_map(|component| {
            let outputs = component.command_outputs();
            if outputs.publishes_actuator() || outputs.publishes_translational() {
                Some(component.id().to_string())
            } else {
                None
            }
        })
        .collect::<Vec<_>>();
    if command_sources.is_empty() {
        return Ok(());
    }

    Err(LeibnizError::validation(format!(
        "simulation spacecraft '{}' trajectory component '{}' has a maneuver plan and live command sources {:?}; planned trajectory lanes cannot consume live actuator or translational commands",
        spacecraft_id.as_str(),
        trajectory_id,
        command_sources
    )))
}

/// Root simulation request over one scenario and one or more spacecraft.
#[derive(Debug, Clone)]
pub struct SimulationSpec {
    scenario: Arc<Validated<ScenarioSpec>>,
    spacecraft: Vec<SimulatedSpacecraft>,
    options: PropagationOptions,
}

impl SimulationSpec {
    /// Build a unified simulation spec.
    pub fn new(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
    ) -> LeibnizResult<Validated<Self>> {
        let spec = Self {
            scenario: Arc::new(scenario),
            spacecraft,
            options,
        };
        spec.validate()
    }

    /// Borrow the validated scenario.
    pub fn scenario(&self) -> &Validated<ScenarioSpec> {
        &self.scenario
    }

    /// Borrow modeled spacecraft entries.
    pub fn spacecraft(&self) -> &[SimulatedSpacecraft] {
        &self.spacecraft
    }

    /// Borrow shared propagation/run options.
    pub fn options(&self) -> &PropagationOptions {
        &self.options
    }

    fn into_parts(
        self,
    ) -> (
        Arc<Validated<ScenarioSpec>>,
        Vec<SimulatedSpacecraft>,
        PropagationOptions,
    ) {
        (self.scenario, self.spacecraft, self.options)
    }
}

impl Validatable for SimulationSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        if self.spacecraft.is_empty() {
            return Err(LeibnizError::validation(
                "simulation spec requires at least one spacecraft",
            ));
        }

        let mut ids = HashSet::with_capacity(self.spacecraft.len());
        for object in &self.spacecraft {
            object.validate()?;
            if !ids.insert(object.id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft ids must be unique, got duplicate '{}'",
                    object.id.as_str()
                )));
            }
        }

        self.options.validate()?;
        Ok(Validated::new(self))
    }
}

/// Per-spacecraft telemetry emitted by a [`SimulationRun`].
#[derive(Debug, Clone)]
pub struct SpacecraftRun {
    id: SimulatedObjectId,
    state: ObjectStateStore,
}

impl SpacecraftRun {
    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Generic per-object state-channel snapshot emitted by the kernel.
    pub fn state(&self) -> &ObjectStateStore {
        &self.state
    }

    /// Propagated state trajectory for this object, when a trajectory
    /// component was attached.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.state.trajectory()
    }

    /// Latest authoritative object state published by the kernel.
    pub fn latest_object_state(&self) -> Option<&SpacecraftState> {
        self.state.latest_object_state()
    }

    /// Authoritative object-state history published by the kernel.
    pub fn object_state_samples(&self) -> Vec<&ObjectStateSample> {
        self.state.object_state_samples()
    }

    /// Generic state-record metadata emitted by every component and kernel seed.
    pub fn state_record_index(&self) -> Vec<StateRecordMetadata> {
        self.state.record_index()
    }

    /// Latest actuator command sample emitted by one component.
    pub fn latest_actuator_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&ActuatorCommandSample> {
        self.state.latest_actuator_command_sample(component_id)
    }

    /// Actuator command history emitted by one component.
    pub fn actuator_command_samples(&self, component_id: &str) -> Vec<&ActuatorCommandSample> {
        self.state.actuator_command_samples(component_id)
    }

    /// Latest translational guidance command sample emitted by one component.
    pub fn latest_translational_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&TranslationalCommandSample> {
        self.state.latest_translational_command_sample(component_id)
    }

    /// Translational guidance command history emitted by one component.
    pub fn translational_command_samples(
        &self,
        component_id: &str,
    ) -> Vec<&TranslationalCommandSample> {
        self.state.translational_command_samples(component_id)
    }

    /// Propagation event for this object, when event detection was requested
    /// and a surface crossing was located.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.state.event()
    }

    /// Maneuver report for this object, when a plan was executed.
    pub fn maneuver_report(
        &self,
    ) -> Option<&crate::dynamics::propagation::ManeuverExecutionReport> {
        self.state.maneuver_report()
    }

    /// Acceleration diagnostics for this object, when requested.
    pub fn accel_diagnostics(
        &self,
    ) -> Option<&crate::dynamics::dynamics::perturbations::diagnostics::AccelDiagnostics> {
        self.state.accel_diagnostics()
    }

    /// Environment provider cache stats emitted by trajectory propagation.
    pub fn provider_cache_stats(
        &self,
    ) -> Option<&crate::dynamics::dynamics::providers::ProviderCacheStats> {
        self.state.provider_cache_stats()
    }

    /// Gravity-coefficient cache stats emitted by trajectory propagation.
    pub fn egm_cache_stats(&self) -> Option<&crate::dynamics::dynamics::cache::CacheStats> {
        self.state.egm_cache_stats()
    }

    /// Component outputs keyed by component id.
    pub fn components(&self) -> BTreeMap<String, &ComponentOutput> {
        self.state.components()
    }

    /// Lookup one component output by id.
    pub fn component(&self, id: &str) -> Option<&ComponentOutput> {
        self.state.component(id)
    }

    /// Borrow one component output payload by component id and concrete type.
    pub fn component_payload<T>(&self, id: &str) -> Option<&T>
    where
        T: std::any::Any,
    {
        self.state.component_payload(id)
    }
}

impl ObjectStateStore {
    /// Borrow one component output payload by component id and concrete type.
    pub fn component_payload<T>(&self, id: &str) -> Option<&T>
    where
        T: std::any::Any,
    {
        self.component(id).and_then(ComponentOutput::payload::<T>)
    }
}

/// Unified result of one simulation execution.
#[derive(Debug, Clone)]
pub struct SimulationRun {
    time_grid_s: Arc<[f64]>,
    spacecraft: Vec<SpacecraftRun>,
}

impl SimulationRun {
    /// Canonical observable time grid shared by every object lane.
    pub fn time_grid_s(&self) -> &[f64] {
        &self.time_grid_s
    }

    /// Per-spacecraft results in request order.
    pub fn spacecraft(&self) -> &[SpacecraftRun] {
        &self.spacecraft
    }

    /// Lookup a spacecraft result by id.
    pub fn spacecraft_by_id(&self, id: &str) -> Option<&SpacecraftRun> {
        self.spacecraft
            .iter()
            .find(|object| object.id.as_str() == id)
    }
}

const DEFAULT_SPACECRAFT_LANE_PARALLELISM: Option<usize> = None;

/// Unified simulation orchestration service.
pub struct SimulationService;

impl SimulationService {
    /// Run a validated simulation spec on the default parallel spacecraft-lane scheduler.
    pub fn run(spec: Validated<SimulationSpec>, ctx: Context<'_>) -> LeibnizResult<SimulationRun> {
        Self::run_with_parallelism(spec, ctx, DEFAULT_SPACECRAFT_LANE_PARALLELISM)
    }

    /// Run a validated simulation spec with parallel spacecraft lanes.
    ///
    /// `None` uses rayon's global pool. `Some(1)` is deterministic sequential
    /// execution. `Some(0)` is invalid.
    pub fn run_with_parallelism(
        spec: Validated<SimulationSpec>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<SimulationRun> {
        SimulationEngine::run_with_parallelism(spec, ctx, max_threads)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            AocsComponentRunRequest, AocsComponentRunResponse, AocsEnvironmentSpec,
            ControllerConfig, EstimatorConfig, GuidanceModeConfig, ModeTimeline, ModeTimelineEntry,
            PdGains, SensorSuiteSpec, WheelAllocatorConfig,
        },
        dynamics::{
            attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
            scenario::{BodyId, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            rigid_body_layout::RigidBodyLayout,
        },
    };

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

    fn spacecraft(id: &str) -> SimulatedSpacecraft {
        spacecraft_with_components(
            id,
            vec![
                SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
                    .expect("trajectory component should validate"),
            ],
        )
    }

    #[derive(Debug, Clone)]
    struct UnregisteredInternalComponentConfig;

    impl SpacecraftComponentBlueprint for UnregisteredInternalComponentConfig {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn kind(&self) -> ComponentKind {
            ComponentKind::Extension
        }

        fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
            None
        }

        fn object_state_role(&self) -> ComponentObjectStateRole {
            ComponentObjectStateRole::InternalFallback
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

        fn object_state_role(&self) -> ComponentObjectStateRole {
            ComponentObjectStateRole::None
        }

        fn command_outputs(&self) -> ComponentCommandOutputs {
            ComponentCommandOutputs::actuator_and_translational()
        }

        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }
    }

    fn adcs_mass_properties() -> MassProperties {
        MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("mass properties should validate")
    }

    fn adcs_reaction_wheels() -> Vec<ReactionWheelSpec> {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            .iter()
            .enumerate()
            .map(|(index, &axis)| {
                ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                    .expect("reaction wheel should validate")
            })
            .collect()
    }

    fn adcs_request(tick_count: usize) -> AocsComponentRunRequest {
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: adcs_reaction_wheels(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        };
        AocsComponentRunRequest {
            rigid_body: RigidBodySpec {
                mass_properties: adcs_mass_properties(),
                layout: RigidBodyLayout::new(false, false, 3, 0)
                    .expect("rigid-body layout should validate"),
                torques: Vec::new(),
                reference_orbit: Some(ReferenceOrbit::Kepler {
                    mu_km3_s2: 398600.4418,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
                }),
                actuators: Some(actuators),
            },
            q0_bi: QUAT_IDENTITY,
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; 3],
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            sensors: SensorSuiteSpec::default(),
            environment: AocsEnvironmentSpec::default(),
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("mode timeline should validate"),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsComponentRunRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            coupled: None,
            seed: 42,
        }
    }

    fn adcs_spacecraft_config(tick_count: usize) -> AdcsSpacecraftConfig {
        AdcsSpacecraftConfig {
            truth: AdcsTruthConfig::AttitudeOnly {
                reference_orbit: ReferenceOrbit::Kepler {
                    mu_km3_s2: 398600.4418,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
                },
            },
            torques: Vec::new(),
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            environment: AocsEnvironmentSpec::default(),
            truth_magnetic_field: None,
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("mode timeline should validate"),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsComponentRunRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    fn coupled_adcs_spacecraft_config(tick_count: usize) -> AdcsSpacecraftConfig {
        AdcsSpacecraftConfig {
            truth: AdcsTruthConfig::Coupled {
                mu_km3_s2: 398600.4418,
            },
            torques: Vec::new(),
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            environment: AocsEnvironmentSpec::default(),
            truth_magnetic_field: None,
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("mode timeline should validate"),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsComponentRunRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    fn spacecraft_with_canonical_adcs(id: &str, tick_count: usize) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate");
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("layout should validate"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.125, -0.25, 0.5],
            Vec::new(),
        )
        .expect("rigid-body state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
            vec![
                SpacecraftComponentSpec::adcs("adcs", adcs_spacecraft_config(tick_count).into())
                    .expect("ADCS component should validate"),
            ],
        )
        .expect("simulated spacecraft should validate")
    }

    fn spacecraft_with_two_internal_adcs(id: &str, tick_count: usize) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate");
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("layout should validate"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.125, -0.25, 0.5],
            Vec::new(),
        )
        .expect("rigid-body state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
            vec![
                SpacecraftComponentSpec::adcs("adcs-a", adcs_spacecraft_config(tick_count).into())
                    .expect("first ADCS component should validate"),
                SpacecraftComponentSpec::adcs("adcs-b", adcs_spacecraft_config(tick_count).into())
                    .expect("second ADCS component should validate"),
            ],
        )
        .expect("simulated spacecraft should validate")
    }

    #[test]
    fn component_specs_expose_generic_clock_requirements() {
        let adcs = SpacecraftComponentSpec::adcs("body-loop", adcs_spacecraft_config(60).into())
            .expect("ADCS component should validate");
        let trajectory = SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
            .expect("trajectory component should validate");

        let clock = adcs
            .clock_requirement(12.5)
            .expect("ADCS should declare a control-grid clock requirement");

        assert_eq!(clock.t_start_s(), 12.5);
        assert_eq!(clock.dt_s(), 1.0);
        assert_eq!(clock.tick_count(), 60);
        assert_eq!(clock.t_final_s(), 72.5);
        assert_eq!(trajectory.clock_requirement(12.5), None);
    }

    #[test]
    fn simulation_service_rejects_unregistered_component_blueprints() {
        let component =
            SpacecraftComponentSpec::new("extension", UnregisteredInternalComponentConfig)
                .expect("extension component should validate");
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components("sat-extension", vec![component])],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let err = SimulationService::run(spec, ctx)
            .expect_err("unregistered component blueprints must fail loudly");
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

    fn spacecraft_with_canonical_trajectory_and_adcs(
        id: &str,
        tick_count: usize,
    ) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate");
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(true, false, 3, 0).expect("layout should validate"),
            Some((
                [7000.0, 0.0, 0.0],
                [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
            )),
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.125, -0.25, 0.5],
            Vec::new(),
        )
        .expect("rigid-body state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
            vec![
                SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
                    .expect("trajectory component should validate"),
                SpacecraftComponentSpec::adcs(
                    "adcs",
                    coupled_adcs_spacecraft_config(tick_count).into(),
                )
                .expect("ADCS component should validate"),
            ],
        )
        .expect("simulated spacecraft should validate")
    }

    fn maneuver_plan() -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner()
    }

    #[test]
    fn simulated_spacecraft_rejects_planned_trajectory_with_live_command_source() {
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
        let components = vec![
            SpacecraftComponentSpec::trajectory("trajectory", maneuver_plan())
                .expect("trajectory component should validate"),
            SpacecraftComponentSpec::new("rpo-like", LiveCommandComponentConfig)
                .expect("live command component should validate"),
        ];

        let err = SimulatedSpacecraft::new(
            SimulatedObjectId::new("sat-rpo").expect("id should validate"),
            spacecraft,
            state,
            components,
        )
        .expect_err("planned trajectory lanes must reject live command sources");
        let msg = err.to_string();

        assert!(
            msg.contains("sat-rpo"),
            "error should include spacecraft id: {msg}"
        );
        assert!(
            msg.contains("trajectory"),
            "error should include trajectory component id: {msg}"
        );
        assert!(
            msg.contains("maneuver plan"),
            "error should identify the planned trajectory: {msg}"
        );
        assert!(
            msg.contains("live command sources [\"rpo-like\"]"),
            "error should include live command source ids: {msg}"
        );
    }

    #[test]
    fn adcs_component_can_compile_from_canonical_spacecraft_model() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_canonical_adcs("sat-1", 60)],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("canonical ADCS component should run");

        let sat = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        assert!(sat.trajectory().is_none());
        let adcs = sat
            .component_payload::<AocsComponentRunResponse>("adcs")
            .expect("sat-1 should include ADCS output");
        assert_eq!(adcs.telemetry.times_s.len(), 61);
        assert_eq!(adcs.telemetry.wheel_count, 3);
        assert_eq!(
            &adcs.telemetry.wheel_momentum_nms[..3],
            &[0.125, -0.25, 0.5]
        );
        let object_state_samples = sat.object_state_samples();
        assert_eq!(object_state_samples.len(), 61);
        assert_eq!(object_state_samples[0].time_s, 0.0);
        assert_eq!(object_state_samples[60].time_s, 60.0);
        let latest_object_record = sat
            .state()
            .latest(&StateKey::object_state())
            .expect("latest ADCS-owned object state should be present");
        assert_eq!(
            latest_object_record.provenance().component_id.as_str(),
            "adcs"
        );
        let samples = sat
            .state()
            .component_state_samples(StateChannel::Attitude, "adcs");
        assert_eq!(samples.len(), 60);
    }

    #[test]
    fn simulation_spec_rejects_duplicate_spacecraft_ids() {
        let err = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1"), spacecraft("sat-1")],
            options(),
        )
        .expect_err("duplicate ids must be rejected");

        assert!(
            err.to_string().contains("duplicate 'sat-1'"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn simulation_service_returns_per_spacecraft_trajectories_by_id() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1"), spacecraft("sat-2")],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("orbit-only simulation should run");

        assert_eq!(run.time_grid_s(), &[0.0, 60.0]);
        assert_eq!(run.spacecraft().len(), 2);
        let sat_1 = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        assert_eq!(
            sat_1
                .trajectory()
                .expect("sat-1 should include trajectory output")
                .n_points(),
            2
        );
    }

    #[test]
    fn simulation_service_run_uses_parallel_lane_scheduler_by_default() {
        assert_eq!(
            DEFAULT_SPACECRAFT_LANE_PARALLELISM, None,
            "SimulationService::run should use the default parallel lane scheduler; \
             callers can still request deterministic sequential execution through run_with_parallelism(..., Some(1))"
        );
    }

    #[test]
    fn simulation_run_exposes_generic_trajectory_state_channels_with_provenance() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1")],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("simulation should run");

        assert_eq!(run.time_grid_s(), &[0.0, 60.0]);
        let sat = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        let object_records = sat
            .state()
            .history(&StateKey::object_state())
            .expect("object states should be written to the generic state store");
        assert_eq!(object_records.len(), 2);
        let initial_object_state = object_records[0]
            .payload::<ObjectStateSample>()
            .expect("initial object state should carry an ObjectStateSample payload");
        assert_eq!(initial_object_state.sample_index, 0);
        assert_eq!(initial_object_state.time_s, 0.0);
        assert_eq!(
            object_records[0].provenance().component_id.as_str(),
            "kernel"
        );
        assert_eq!(
            object_records[0].provenance().phase,
            SimulationPhase::Environment
        );
        assert_eq!(object_records[0].provenance().tick_index, None);
        let final_object_state = object_records[1]
            .payload::<ObjectStateSample>()
            .expect("final object state should carry an ObjectStateSample payload");
        assert_eq!(final_object_state.sample_index, 1);
        assert_eq!(final_object_state.time_s, 60.0);
        assert_eq!(
            object_records[1].provenance().component_id.as_str(),
            "trajectory"
        );
        assert_eq!(sat.object_state_samples().len(), 2);
        assert_eq!(
            sat.latest_object_state()
                .expect("latest object state should be present")
                .time(),
            final_object_state.state.time()
        );

        let records = sat
            .state()
            .history(&StateKey::trajectory_sample())
            .expect("trajectory samples should be written to the generic state store");
        assert_eq!(records.len(), 2);

        let first = records[0]
            .payload::<TrajectorySample>()
            .expect("first trajectory record should carry a TrajectorySample payload");
        assert_eq!(first.sample_index, 0);
        assert_eq!(first.time_s, 0.0);
        assert_eq!(records[0].provenance().component_id.as_str(), "trajectory");
        assert_eq!(records[0].provenance().phase, SimulationPhase::Trajectory);
        assert_eq!(records[0].provenance().tick_index, Some(0));
        assert_eq!(records[0].provenance().time_s, Some(0.0));

        let final_sample = records[1]
            .payload::<TrajectorySample>()
            .expect("final trajectory record should carry a TrajectorySample payload");
        assert_eq!(final_sample.sample_index, 1);
        assert_eq!(final_sample.time_s, 60.0);
        assert_eq!(records[1].provenance().tick_index, None);
        let interval_records = sat
            .state()
            .history(&StateKey::trajectory_interval())
            .expect("trajectory intervals should be written to the generic state store");
        assert_eq!(interval_records.len(), 1);
        let interval = interval_records[0]
            .payload::<TrajectoryInterval>()
            .expect("trajectory interval record should carry a TrajectoryInterval payload");
        assert_eq!(interval.interval_index, 0);
        assert_eq!(interval.start_time_s, 0.0);
        assert_eq!(interval.end_time_s, 60.0);
        assert!(interval.trajectory.n_points() >= 2);
        assert_eq!(
            interval_records[0].provenance().component_id.as_str(),
            "trajectory"
        );
        assert_eq!(
            interval_records[0].provenance().phase,
            SimulationPhase::Trajectory
        );
        assert_eq!(interval_records[0].provenance().tick_index, None);
        assert!(sat.state().trajectory().is_some());
        assert!(sat.trajectory().is_some());
    }

    #[test]
    fn simulation_service_returns_propagation_and_adcs_outputs_under_one_object_id() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_canonical_trajectory_and_adcs("sat-1", 60)],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("mixed simulation should run");

        assert_eq!(run.time_grid_s(), &[0.0, 60.0]);
        let sat_1 = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        assert_eq!(
            sat_1
                .trajectory()
                .expect("sat-1 should include trajectory output")
                .n_points(),
            2
        );
        let components = sat_1.state().components();
        let adcs_output = components
            .get("adcs")
            .expect("ADCS output should be visible through the generic state snapshot");
        assert_eq!(adcs_output.component_id(), "adcs");
        assert_eq!(adcs_output.kind(), ComponentKind::Adcs);
        assert_eq!(adcs_output.channel(), StateChannel::Attitude);
        assert!(
            adcs_output.payload::<AocsComponentRunResponse>().is_some(),
            "ADCS component output should carry an AOCS payload, got {}",
            adcs_output.payload_type_name()
        );
        let adcs_output_record = sat_1
            .state()
            .latest(&StateKey::for_component(
                StateChannel::Attitude,
                "adcs",
                "component_output",
            ))
            .expect("ADCS output should be stored under the generic component output key");
        let adcs_output_state = adcs_output_record
            .payload::<ComponentState>()
            .expect("ADCS output record should carry a ComponentState payload");
        let stored_adcs_output = adcs_output_state
            .payload::<ComponentOutput>()
            .expect("component output record should carry a ComponentOutput payload");
        assert_eq!(stored_adcs_output.component_id(), "adcs");
        assert!(
            stored_adcs_output
                .payload::<AocsComponentRunResponse>()
                .is_some()
        );
        let adcs_via_generic = sat_1
            .component_payload::<AocsComponentRunResponse>("adcs")
            .expect("ADCS output should be available through generic component payload lookup");
        assert!(
            sat_1
                .state()
                .component_payload::<AocsComponentRunResponse>("missing")
                .is_none()
        );
        assert_eq!(adcs_via_generic.telemetry.len(), 61);
        assert_eq!(adcs_via_generic.nav.times_s.len(), 60);
        let adcs_samples = sat_1
            .state()
            .component_state_samples(StateChannel::Attitude, "adcs");
        assert_eq!(adcs_samples.len(), 60);
        assert_eq!(adcs_samples[0].component_id.as_str(), "adcs");
        assert_eq!(adcs_samples[0].sample_index, 0);
        assert_eq!(adcs_samples[0].time_s, 0.0);
        assert_eq!(adcs_samples[0].channel, StateChannel::Attitude);
        assert!(
            adcs_samples[0].numeric_vector_values().is_some(),
            "ADCS component state should expose a numeric vector payload"
        );
        let adcs_state_records = sat_1
            .state()
            .history(&StateKey::for_component(
                StateChannel::Attitude,
                "adcs",
                "state",
            ))
            .expect(
                "ADCS state samples should be published through the generic component state store",
            );
        assert_eq!(adcs_state_records.len(), 60);
        let first_adcs_state = adcs_state_records[0]
            .payload::<ComponentState>()
            .expect("ADCS state record should carry a ComponentState payload");
        assert_eq!(first_adcs_state.component_id.as_str(), "adcs");
        assert_eq!(first_adcs_state.sample_index, 0);
        assert_eq!(first_adcs_state.time_s, 0.0);
        assert_eq!(
            adcs_state_records[0].provenance().component_id.as_str(),
            "adcs"
        );
        assert_eq!(adcs_state_records[0].provenance().tick_index, Some(0));

        let trajectory_records = sat_1
            .state()
            .history(&StateKey::trajectory_sample())
            .expect("trajectory samples should be published through the generic state store");
        assert_eq!(trajectory_records.len(), 61);
        let object_state_samples = sat_1.object_state_samples();
        assert_eq!(object_state_samples.len(), 61);
        assert_eq!(object_state_samples[0].time_s, 0.0);
        assert_eq!(object_state_samples[0].sample_index, 0);
        assert_eq!(object_state_samples[1].time_s, 1.0);
        assert_eq!(object_state_samples[1].sample_index, 1);
        assert_eq!(object_state_samples[60].time_s, 60.0);
        assert_eq!(object_state_samples[60].sample_index, 60);
        assert_eq!(
            sat_1
                .latest_object_state()
                .expect("latest object state should be present")
                .time(),
            object_state_samples[60].state.time()
        );
        let latest_object_record = sat_1
            .state()
            .latest(&StateKey::object_state())
            .expect("latest object state record should be present");
        assert_eq!(
            latest_object_record.provenance().component_id.as_str(),
            "trajectory"
        );
        let last_tick_sample = trajectory_records[59]
            .payload::<TrajectorySample>()
            .expect("trajectory tick record should carry a TrajectorySample payload");
        assert_eq!(last_tick_sample.sample_index, 59);
        assert_eq!(last_tick_sample.time_s, 59.0);
        assert_eq!(trajectory_records[59].provenance().tick_index, Some(58));
        let final_sample = trajectory_records[60]
            .payload::<TrajectorySample>()
            .expect("final trajectory record should carry a TrajectorySample payload");
        assert_eq!(final_sample.sample_index, 60);
        assert_eq!(final_sample.time_s, 60.0);
        assert_eq!(trajectory_records[60].provenance().tick_index, Some(59));

        let interval_records = sat_1
            .state()
            .history(&StateKey::trajectory_interval())
            .expect("trajectory intervals should be published through the generic state store");
        assert_eq!(interval_records.len(), 60);
        let first_interval = interval_records[0]
            .payload::<TrajectoryInterval>()
            .expect("first interval record should carry a TrajectoryInterval payload");
        assert_eq!(first_interval.interval_index, 0);
        assert_eq!(first_interval.start_time_s, 0.0);
        assert_eq!(first_interval.end_time_s, 1.0);
        assert_eq!(interval_records[0].provenance().tick_index, Some(0));
        let final_interval = interval_records[59]
            .payload::<TrajectoryInterval>()
            .expect("final interval record should carry a TrajectoryInterval payload");
        assert_eq!(final_interval.interval_index, 59);
        assert_eq!(final_interval.start_time_s, 59.0);
        assert_eq!(final_interval.end_time_s, 60.0);
        assert_eq!(interval_records[59].provenance().tick_index, Some(59));
    }

    #[test]
    fn simulation_service_returns_component_outputs_without_forcing_trajectory() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_canonical_adcs("sat-adcs-only", 60)],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("adcs-only simulation should run");

        let sat = run
            .spacecraft_by_id("sat-adcs-only")
            .expect("sat-adcs-only result should be present");
        assert!(sat.trajectory().is_none());
        let object_state_samples = sat.object_state_samples();
        assert_eq!(object_state_samples.len(), 61);
        assert_eq!(object_state_samples[0].time_s, 0.0);
        assert_eq!(object_state_samples[60].time_s, 60.0);
        let adcs = sat
            .component_payload::<AocsComponentRunResponse>("adcs")
            .expect("sat-adcs-only should include ADCS output");
        assert_eq!(adcs.telemetry.len(), 61);
        assert_eq!(adcs.nav.times_s.len(), 60);
    }

    #[test]
    fn simulation_service_rejects_multiple_internal_object_state_authorities() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_two_internal_adcs("sat-double-adcs", 60)],
            options(),
        )
        .expect("simulation spec should validate before lane authority resolution");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let err = SimulationService::run(spec, ctx)
            .expect_err("multiple internal truth owners must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("multiple internal object-state authorities"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("adcs-a") && msg.contains("adcs-b"),
            "error should name both internal truth owners: {msg}"
        );
    }

    #[test]
    fn simulation_service_executes_per_spacecraft_maneuver_plan() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components(
                "sat-burn",
                vec![
                    SpacecraftComponentSpec::trajectory("trajectory", maneuver_plan())
                        .expect("trajectory component should validate"),
                ],
            )],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("maneuver simulation should run");

        let sat = run
            .spacecraft_by_id("sat-burn")
            .expect("sat-burn result should be present");
        let report = sat
            .maneuver_report()
            .expect("maneuver report should be attached to spacecraft result");
        assert_eq!(
            sat.trajectory()
                .expect("sat-burn should include trajectory output")
                .n_points(),
            2
        );
        assert_eq!(report.outcomes.len(), 1);
        assert!(report.executed_delta_v_mps > 0.0);
    }
}
