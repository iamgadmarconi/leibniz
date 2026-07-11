//! Unified spacecraft-centric simulation boundary.
//!
//! This module is the public simulation surface: callers provide one
//! [`SimulationSpec`] containing all modeled spacecraft and receive one
//! [`SimulationRun`] with per-object telemetry. Execution is owned by the
//! kernel module, which builds object lanes over one shared simulation clock.

use std::{
    any::Any,
    collections::{BTreeMap, HashSet},
    fmt,
    sync::Arc,
};

pub mod adcs;
pub mod comms;
pub mod kernel;
pub mod lane_dynamics;
pub mod power;
pub mod rpo;
pub mod trajectory;
pub use adcs::{AdcsComponentConfig, AdcsSpacecraftConfig};
pub use comms::SimulationRunCommsAdapter;
pub use kernel::{
    ActuatorCommandSample, ClockPlan, ComponentCadence, ComponentContract, ComponentKind,
    ComponentOutput, ComponentState, ComponentStateSample, ComponentStateValue,
    CrossObjectStateRead, EventArmingSample, LocatedEventSample, ObjectStateSample,
    ObjectStateSnapshot, ObjectStateStore, SimulationComponent, SimulationKernel, SimulationPhase,
    SimulationStateSnapshot, SimulationTick, SimulationTickContext, SpacecraftLane, StateChannel,
    StateKey, StateProvenance, StateReadDependency, StateReadTiming, StateRecord,
    StateRecordMetadata, StateUnitOfWork, StateValue, TrajectoryInterval, TrajectorySample,
    TranslationalCommandSample,
};
pub use lane_dynamics::{LaneDynamicsModel, LaneDynamicsSpec};
pub use power::SimulationRunPowerAdapter;
pub use rpo::{RpoComponentConfig, RpoSpacecraftConfig, RpoTargetSource};
pub use trajectory::TrajectoryComponentConfig;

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
    dynamics: Option<LaneDynamicsSpec>,
}

impl SimulatedSpacecraft {
    /// Create a spacecraft entry for a unified simulation run.
    pub fn new(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        components: Vec<SpacecraftComponentSpec>,
    ) -> LeibnizResult<Self> {
        Self::new_with_dynamics(id, spacecraft, initial_state, components, None)
    }

    /// Create a spacecraft entry with an optional lane dynamics spec attached
    /// BEFORE validation runs.
    ///
    /// This is the single-validation entry point for lowering layers
    /// (bindings, config): a component-free lane with a dynamics block is
    /// valid, but `Self::new(...).with_dynamics(...)` would reject it because
    /// `new` validates before the dynamics is attached.
    pub fn new_with_dynamics(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        components: Vec<SpacecraftComponentSpec>,
        dynamics: Option<LaneDynamicsSpec>,
    ) -> LeibnizResult<Self> {
        let object = Self {
            id,
            spacecraft,
            initial_state,
            components,
            dynamics,
        };
        object.validate()?;
        Ok(object)
    }

    /// Attach a lane dynamics spec to this spacecraft.
    ///
    /// Validates the dynamics spec, then re-runs the spacecraft-level
    /// validation so the object always upholds its invariants.
    pub fn with_dynamics(mut self, dynamics: LaneDynamicsSpec) -> LeibnizResult<Self> {
        dynamics.validate()?;
        self.dynamics = Some(dynamics);
        self.validate()?;
        Ok(self)
    }

    /// Build a dynamics-only spacecraft lane (no FSW components).
    ///
    /// The compiler synthesizes the single `trajectory` dynamics component from
    /// `dynamics`; this is the K2 replacement for attaching an explicit
    /// trajectory component to a truth-only lane.
    pub fn from_dynamics(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        dynamics: LaneDynamicsSpec,
    ) -> LeibnizResult<Self> {
        Self::new_with_dynamics(id, spacecraft, initial_state, Vec::new(), Some(dynamics))
    }

    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Lane dynamics spec attached to this spacecraft, when present.
    pub fn dynamics(&self) -> Option<&LaneDynamicsSpec> {
        self.dynamics.as_ref()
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

    /// Rebase every clock-anchored payload time on this lane by `-shift_s`:
    /// component blueprints (see
    /// [`SpacecraftComponentBlueprint::rebased_by_s`]) and the lane dynamics
    /// block's maneuver plan. The initial state's epoch tag is an ANCHOR, not
    /// an axis time, and stays unchanged. `span_s` is the epoch-relative
    /// grid span, forwarded so ambiguous payload times are rejected rather
    /// than misclassified.
    fn rebase_time_axis(&mut self, shift_s: f64, span_s: f64) -> LeibnizResult<()> {
        for component in &mut self.components {
            component.rebase_time_axis(shift_s, span_s)?;
        }
        if let Some(dynamics) = &mut self.dynamics
            && !dynamics.maneuver_plan.is_empty()
        {
            dynamics.maneuver_plan = dynamics.maneuver_plan.rebased_by_s(shift_s, span_s)?;
        }
        Ok(())
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.spacecraft.validate()?;
        self.initial_state.validate()?;
        if let Some(dynamics) = &self.dynamics {
            dynamics.validate()?;
        }
        if self.components.is_empty() && self.dynamics.is_none() {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' requires at least one component or a lane dynamics spec",
                self.id.as_str()
            )));
        }
        let mut ids = HashSet::with_capacity(self.components.len());
        let mut trajectory_component_count = 0_usize;
        for component in &self.components {
            component.validate()?;
            if !ids.insert(component.id()) {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' has duplicate component id '{}'",
                    self.id.as_str(),
                    component.id()
                )));
            }
            if component.kind() == ComponentKind::Trajectory {
                trajectory_component_count += 1;
            }
        }
        if trajectory_component_count > 1 {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' accepts at most one trajectory (truth-writer) component, got {trajectory_component_count}",
                self.id.as_str()
            )));
        }
        if self.dynamics.is_some()
            && self
                .components
                .iter()
                .any(|component| component.kind() == ComponentKind::Trajectory)
        {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' declares both an explicit lane dynamics block and a \
                 trajectory component; lane truth comes from exactly one source (the dynamics \
                 block synthesizes its own trajectory)",
                self.id.as_str()
            )));
        }
        if self.dynamics.is_some()
            && self
                .components
                .iter()
                .any(|component| component.id() == trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID)
        {
            return Err(LeibnizError::validation(format!(
                "simulation spacecraft '{}' component id '{}' is reserved for the dynamics \
                 component synthesized from the lane dynamics block; rename the component",
                self.id.as_str(),
                trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID
            )));
        }
        let dynamics_has_plan = self
            .dynamics
            .as_ref()
            .is_some_and(|dynamics| !dynamics.maneuver_plan.is_empty());
        validate_planned_trajectory_has_no_live_command_sources(
            &self.id,
            &self.components,
            dynamics_has_plan,
        )?;
        Ok(())
    }

    fn into_parts(
        self,
    ) -> (
        SimulatedObjectId,
        Spacecraft,
        SpacecraftState,
        Vec<SpacecraftComponentSpec>,
        Option<LaneDynamicsSpec>,
    ) {
        (
            self.id,
            self.spacecraft,
            self.initial_state,
            self.components,
            self.dynamics,
        )
    }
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

    /// Command outputs declared by this component config.
    fn command_outputs(&self) -> ComponentCommandOutputs;

    /// Whether this component executes a preplanned trajectory that cannot
    /// consume live trajectory-realization commands.
    fn has_planned_trajectory(&self) -> bool {
        false
    }

    /// Copy of this blueprint with every simulation-clock-anchored time
    /// shifted by `-shift_s`, or `None` when the blueprint carries none
    /// (durations, tick counts, and offsets are deltas and never shift).
    ///
    /// Part of the FROZEN input time-axis normalization
    /// (`dynamics/propagation/time_axis.rs`): when the run's `t_eval` rides
    /// the absolute `et` axis, every component payload anchored to that same
    /// axis (maneuver-plan epochs, guidance-timeline starts) is rebased by
    /// the same shift at the [`SimulationSpec`] boundary. `span_s` is the
    /// epoch-relative grid span (`t_eval.last() - shift_s`), passed through
    /// so implementors can reject payload times that are ambiguous under the
    /// magnitude heuristic (see
    /// [`crate::dynamics::propagation::time_axis::is_ambiguous_axis_time`])
    /// instead of silently misclassifying them.
    ///
    /// # Errors
    /// Returns a validation error when a payload time is ambiguous for the
    /// given `span_s`, or when the shifted payload no longer upholds its own
    /// ordering invariants.
    fn rebased_by_s(
        &self,
        _shift_s: f64,
        _span_s: f64,
    ) -> LeibnizResult<Option<Arc<dyn SpacecraftComponentBlueprint>>> {
        Ok(None)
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

    /// Command outputs declared by this component.
    pub fn command_outputs(&self) -> ComponentCommandOutputs {
        self.blueprint.command_outputs()
    }

    fn has_planned_trajectory(&self) -> bool {
        self.blueprint.has_planned_trajectory()
    }

    /// Rebase this component's clock-anchored payload times by `-shift_s`
    /// (see [`SpacecraftComponentBlueprint::rebased_by_s`]); a no-op for
    /// blueprints that carry none. `span_s` is the epoch-relative grid span.
    fn rebase_time_axis(&mut self, shift_s: f64, span_s: f64) -> LeibnizResult<()> {
        if let Some(blueprint) = self.blueprint.rebased_by_s(shift_s, span_s)? {
            self.blueprint = blueprint;
        }
        Ok(())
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
    dynamics_has_plan: bool,
) -> LeibnizResult<()> {
    let trajectory_id = components
        .iter()
        .find(|component| component.has_planned_trajectory())
        .map(|component| component.id().to_string())
        .or_else(|| {
            dynamics_has_plan.then(|| trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID.to_string())
        });
    let Some(trajectory_id) = trajectory_id else {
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
        let mut spec = Self {
            scenario: Arc::new(scenario),
            spacecraft,
            options,
        };
        spec.normalize_time_axis()?;
        spec.validate()
    }

    /// FROZEN input time-axis normalization at the unified-kernel boundary
    /// (single rule: `dynamics/propagation/time_axis.rs`).
    ///
    /// When the requested output grid rides the ABSOLUTE `et` axis (its
    /// first sample equals the non-zero scenario epoch), rebase the run onto
    /// the epoch-RELATIVE axis by subtracting the epoch from every
    /// clock-anchored input: the shared `t_eval` (and with it the kernel
    /// `ClockPlan`, component control grids, and trace times, which all
    /// anchor to `t_eval[0]`), plus per-lane maneuver-plan epochs and
    /// guidance-timeline starts. Emitted trajectories then satisfy the
    /// frozen convention (`metadata.epoch_et` = scenario epoch, `times`
    /// epoch-relative), and epoch-anchored environment lookups
    /// (`epoch + t`) stop double-counting the epoch.
    ///
    /// The rebase happens BEFORE lane propagation requests are derived, so
    /// the per-request normalization in
    /// `PropagationRequest::normalize_time_axis` sees an already-relative
    /// grid and is a no-op (the rule is idempotent).
    fn normalize_time_axis(&mut self) -> LeibnizResult<()> {
        let Some(shift_s) = crate::dynamics::propagation::time_axis::absolute_axis_shift_s(
            self.scenario.epoch_et(),
            &self.options.t_eval,
        ) else {
            return Ok(());
        };
        // Grid first sample == shift_s (the absolute-axis detection rule),
        // so the last sample minus the shift is the full epoch-relative
        // span; compute it BEFORE rebasing the grid in place.
        let span_s = self.options.t_eval.last().copied().unwrap_or(shift_s) - shift_s;
        crate::dynamics::propagation::time_axis::rebase_times_in_place(
            &mut self.options.t_eval,
            shift_s,
        );
        for object in &mut self.spacecraft {
            object.rebase_time_axis(shift_s, span_s)?;
        }
        Ok(())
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            AocsComponentRunResponse, AocsEnvironmentSpec, ControllerConfig, EstimatorConfig,
            GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains, WheelAllocatorConfig,
        },
        dynamics::{
            attitude::ReferenceOrbit,
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, magnetics::MagneticFieldConfig, spice::SpiceBackend},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{
                AttitudeSubsystem, GyroSpec, MagnetorquerSpec, MassProperties, ReactionWheelSpec,
            },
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

    const EARTH_MU_KM3_S2: f64 = 398600.4418;

    fn circular_reference_orbit() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: EARTH_MU_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (EARTH_MU_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    /// ADCS FSW config (K3: no truth fields — truth is a lane property).
    fn adcs_spacecraft_config(tick_count: usize) -> AdcsSpacecraftConfig {
        AdcsSpacecraftConfig {
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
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
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    /// The ADCS FSW config is truth-agnostic in K3, so the coupled and
    /// attitude-only lanes share one config; the lane's initial state layout and
    /// attached dynamics select the truth model.
    fn coupled_adcs_spacecraft_config(tick_count: usize) -> AdcsSpacecraftConfig {
        adcs_spacecraft_config(tick_count)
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
        // K3: the attitude-only ADCS lane needs a truth writer; attach
        // reference-orbit lane dynamics to supply position/velocity truth.
        .with_dynamics(LaneDynamicsSpec::reference_orbit(circular_reference_orbit()))
        .expect("reference-orbit lane dynamics should attach")
    }

    /// An attitude-only spacecraft carrying an ADCS component but NO truth writer
    /// (no lane dynamics, no trajectory component).
    fn spacecraft_with_adcs_and_no_truth_writer(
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
        let run =
            SimulationKernel::run(spec, ctx, None).expect("canonical ADCS component should run");

        let sat = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        // K3: the reference-orbit lane dynamics is the truth writer, so the lane
        // publishes an (attitude) trajectory; the ADCS component only reads it.
        assert!(sat.trajectory().is_some());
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
            .expect("latest lane-dynamics object state should be present");
        assert_eq!(
            latest_object_record.provenance().component_id.as_str(),
            "trajectory"
        );
        // K6 (frozen convention 7): the ADCS component no longer echoes the
        // authoritative object state on `StateChannel::Attitude` per tick —
        // the run trace (`object_state_samples` above) is the only carrier of
        // absolute state, so no per-tick component-state samples exist.
        let samples = sat
            .state()
            .component_state_samples(StateChannel::Attitude, "adcs");
        assert!(
            samples.is_empty(),
            "K6: no per-tick Attitude component-state samples may exist"
        );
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
        let run = SimulationKernel::run(spec, ctx, None).expect("orbit-only simulation should run");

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

    // ── Input time-axis normalization (FROZEN rule: propagation/time_axis.rs) ──

    fn anchored_two_body_scenario(epoch_et: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(epoch_et),
            Some(BodyId::new("earth").expect("earth id should be valid")),
            vec![BodyId::new("earth").expect("earth id should be valid")],
            Vec::new(),
        )
        .expect("scenario should validate")
    }

    fn anchored_options(t_eval: Vec<f64>) -> PropagationOptions {
        PropagationOptions::new(
            t_eval,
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

    fn anchored_spacecraft(id: &str, epoch_et: f64, plan: ManeuverPlan) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical).expect("spacecraft should validate");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(epoch_et),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
        )
        .expect("initial state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
            vec![
                SpacecraftComponentSpec::trajectory("trajectory", plan)
                    .expect("trajectory component should validate"),
            ],
        )
        .expect("simulated spacecraft should validate")
    }

    /// FROZEN time-axis normalization at the unified-kernel boundary: a
    /// `t_eval` riding the ABSOLUTE `et` axis (first sample == the non-zero
    /// scenario epoch) is rebased onto the epoch-relative axis, together
    /// with ABSOLUTE-axis lane maneuver-plan epochs, BEFORE the clock plan
    /// is compiled.
    #[test]
    fn absolute_axis_simulation_spec_is_rebased_at_the_boundary() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            epoch + 30.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner();
        let spec = SimulationSpec::new(
            anchored_two_body_scenario(epoch),
            vec![anchored_spacecraft("sat-1", epoch, plan)],
            anchored_options(vec![epoch, epoch + 30.0, epoch + 60.0]),
        )
        .expect("simulation spec should validate");

        assert_eq!(spec.options().t_eval, vec![0.0, 30.0, 60.0]);
        let config = spec.spacecraft()[0].components()[0]
            .blueprint()
            .downcast_ref::<TrajectoryComponentConfig>()
            .expect("trajectory blueprint should downcast");
        let burn_epoch = config
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should keep its burn")
            .epoch()
            .expect("burn should keep a fixed epoch");
        assert_eq!(burn_epoch, 30.0);
    }

    /// Relative-axis maneuver epochs must survive an absolute `t_eval`
    /// rebase unchanged. The common Python/CLI form schedules burns at
    /// relative `t=30 s` while requesting `time_span=(epoch, epoch+span)`;
    /// blindly subtracting the epoch would move the burn to `30 - epoch`
    /// and it would never fire on the rebased clock.
    #[test]
    fn absolute_t_eval_leaves_relative_maneuver_epochs_unchanged() {
        let epoch = 8.0e8;
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            30.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner();
        let spec = SimulationSpec::new(
            anchored_two_body_scenario(epoch),
            vec![anchored_spacecraft("sat-1", epoch, plan)],
            anchored_options(vec![epoch, epoch + 30.0, epoch + 60.0]),
        )
        .expect("simulation spec should validate");

        assert_eq!(spec.options().t_eval, vec![0.0, 30.0, 60.0]);
        let config = spec.spacecraft()[0].components()[0]
            .blueprint()
            .downcast_ref::<TrajectoryComponentConfig>()
            .expect("trajectory blueprint should downcast");
        let burn_epoch = config
            .maneuver_plan()
            .impulsive_burns()
            .next()
            .expect("plan should keep its burn")
            .epoch()
            .expect("burn should keep a fixed epoch");
        assert_eq!(burn_epoch, 30.0);
    }

    /// End-to-end: the ABSOLUTE and RELATIVE input forms of the same run
    /// emit IDENTICAL trajectories that satisfy the frozen convention —
    /// `metadata.epoch_et` = the scenario epoch and epoch-RELATIVE sample
    /// times (absolute `et` = `epoch_et + times`).
    #[test]
    fn absolute_and_relative_input_forms_emit_the_same_epoch_relative_trajectory() {
        let epoch = 8.0e8;
        let run_with_grid = |t_eval: Vec<f64>| {
            let spec = SimulationSpec::new(
                anchored_two_body_scenario(epoch),
                vec![anchored_spacecraft("sat-1", epoch, ManeuverPlan::default())],
                anchored_options(t_eval),
            )
            .expect("simulation spec should validate");
            let spice = NoOpSpice;
            let bodies = BodyRegistry::default_solar_system();
            let ctx = Context::new(&spice, &bodies);
            SimulationKernel::run(spec, ctx, None).expect("simulation should run")
        };

        let absolute_run = run_with_grid(vec![epoch, epoch + 30.0, epoch + 60.0]);
        let relative_run = run_with_grid(vec![0.0, 30.0, 60.0]);

        for run in [&absolute_run, &relative_run] {
            assert_eq!(run.time_grid_s(), &[0.0, 30.0, 60.0]);
            let trajectory = run
                .spacecraft_by_id("sat-1")
                .expect("sat-1 result should be present")
                .trajectory()
                .expect("sat-1 should include trajectory output");
            assert_eq!(trajectory.times(), &[0.0, 30.0, 60.0]);
            assert_eq!(trajectory.metadata().epoch_et, Some(epoch));
        }

        let absolute_states = absolute_run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present")
            .trajectory()
            .expect("trajectory output")
            .states_flat()
            .to_vec();
        let relative_states = relative_run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present")
            .trajectory()
            .expect("trajectory output")
            .states_flat()
            .to_vec();
        assert_eq!(
            absolute_states, relative_states,
            "both input forms must integrate the identical epoch-relative grid"
        );
    }

    #[test]
    fn simulation_service_run_uses_parallel_lane_scheduler_by_default() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1"), spacecraft("sat-2")],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let default_run =
            SimulationKernel::run(spec.clone(), ctx, None).expect("default scheduler should run");
        let sequential_run =
            SimulationKernel::run(spec, ctx, Some(1)).expect("sequential scheduler should run");
        let default_signature = default_run
            .spacecraft()
            .iter()
            .map(|spacecraft| {
                let trajectory = spacecraft
                    .trajectory()
                    .expect("orbit-only spacecraft should include trajectory output");
                (
                    spacecraft.id().as_str(),
                    trajectory.times(),
                    trajectory.states_flat(),
                )
            })
            .collect::<Vec<_>>();
        let sequential_signature = sequential_run
            .spacecraft()
            .iter()
            .map(|spacecraft| {
                let trajectory = spacecraft
                    .trajectory()
                    .expect("orbit-only spacecraft should include trajectory output");
                (
                    spacecraft.id().as_str(),
                    trajectory.times(),
                    trajectory.states_flat(),
                )
            })
            .collect::<Vec<_>>();

        assert_eq!(
            default_signature, sequential_signature,
            "SimulationKernel::run(..., None) should match the explicit sequential \
             scheduler override SimulationKernel::run(..., Some(1)) for deterministic specs"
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
        let run = SimulationKernel::run(spec, ctx, None).expect("simulation should run");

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
        assert_eq!(records[0].provenance().phase, SimulationPhase::Integrate);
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
            SimulationPhase::Integrate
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
        let run = SimulationKernel::run(spec, ctx, None).expect("mixed simulation should run");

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
        // K6 (frozen convention 7): the per-tick Attitude echo of the
        // authoritative object state is deleted — `StateChannel::Attitude`
        // carries only the finalize-staged `ComponentOutput` pinned above; the
        // run trace (`object_state_samples` below) is the only carrier of
        // absolute state.
        let adcs_samples = sat_1
            .state()
            .component_state_samples(StateChannel::Attitude, "adcs");
        assert!(
            adcs_samples.is_empty(),
            "K6: no per-tick Attitude component-state samples may exist"
        );
        assert!(
            sat_1
                .state()
                .history(&StateKey::for_component(
                    StateChannel::Attitude,
                    "adcs",
                    "state",
                ))
                .is_none(),
            "K6: the for_component(Attitude, adcs, state) history key must be absent",
        );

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
    fn adcs_lane_with_reference_orbit_dynamics_runs_over_the_shared_grid() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_canonical_adcs("sat-adcs-only", 60)],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationKernel::run(spec, ctx, None).expect("adcs-only simulation should run");

        let sat = run
            .spacecraft_by_id("sat-adcs-only")
            .expect("sat-adcs-only result should be present");
        // K3: the reference-orbit dynamics writes the (attitude) trajectory truth.
        assert!(sat.trajectory().is_some());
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
    fn adcs_lane_without_a_truth_writer_is_rejected() {
        // K3: the ADCS component never owns object-state truth, so an ADCS lane
        // with no lane dynamics and no trajectory component has no truth writer.
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_adcs_and_no_truth_writer("sat-no-truth", 60)],
            options(),
        )
        .expect("simulation spec should validate before lane authority resolution");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let err = SimulationKernel::run(spec, ctx, None)
            .expect_err("an ADCS lane with no truth writer must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("no object-state authority"),
            "unexpected error: {msg}"
        );
        assert!(
            msg.contains("lane dynamics") && msg.contains("trajectory component"),
            "error should point at attaching lane dynamics or a trajectory component: {msg}"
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
        let run = SimulationKernel::run(spec, ctx, None).expect("maneuver simulation should run");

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

    // ── K2 lane-dynamics synthesis + model variants ─────────────────────────

    fn coupled_rigid_body_spacecraft() -> Spacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate");
        Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate")
    }

    fn coupled_rigid_body_state() -> SpacecraftState {
        SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(true, false, 3, 0).expect("layout should validate"),
            Some((
                [7000.0, 0.0, 0.0],
                [0.0, (EARTH_MU_KM3_S2 / 7000.0).sqrt(), 0.0],
            )),
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.0, 0.0, 0.0],
            Vec::new(),
        )
        .expect("coupled rigid-body state should validate")
    }

    fn run_single(object: SimulatedSpacecraft) -> LeibnizResult<SimulationRun> {
        let spec = SimulationSpec::new(earth_two_body_scenario(), vec![object], options())?;
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
    }

    #[test]
    fn lane_dynamics_synthesizes_single_trajectory_component_with_empty_components() {
        let object = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
        )
        .expect("dynamics-only spacecraft should validate");
        let run = run_single(object).expect("two-body coupled dynamics lane should run");
        let sat = run
            .spacecraft_by_id("dyn")
            .expect("dyn result should be present");
        assert!(
            sat.trajectory().is_some(),
            "dynamics lane should publish a trajectory"
        );
        let latest = sat
            .state()
            .latest(&StateKey::object_state())
            .expect("dynamics lane should publish object state");
        assert_eq!(
            latest.provenance().component_id.as_str(),
            "trajectory",
            "the synthesized dynamics component id is frozen to 'trajectory'"
        );
    }

    #[test]
    fn lane_dynamics_with_explicit_trajectory_component_is_rejected() {
        let err = SimulatedSpacecraft::new(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            vec![
                SpacecraftComponentSpec::trajectory("trajectory", ManeuverPlan::default())
                    .expect("trajectory component should validate"),
            ],
        )
        .expect("base spacecraft should validate")
        .with_dynamics(LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2))
        .expect_err("dynamics plus an explicit trajectory component must be rejected");
        assert!(
            err.to_string().contains("trajectory") && err.to_string().contains("dynamics"),
            "error should name both truth sources: {err}"
        );
    }

    #[test]
    fn new_with_dynamics_accepts_component_free_lane() {
        // The single-validation constructor used by bindings/config lowering:
        // a component-free lane is valid because the dynamics is attached
        // BEFORE validation runs (new(...).with_dynamics(...) would reject it).
        let object = SimulatedSpacecraft::new_with_dynamics(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            Vec::new(),
            Some(LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2)),
        )
        .expect("component-free lane with dynamics should validate");
        assert!(object.components().is_empty());
        assert!(object.dynamics().is_some());
    }

    #[test]
    fn new_with_dynamics_without_dynamics_still_rejects_empty_lane() {
        let err = SimulatedSpacecraft::new_with_dynamics(
            SimulatedObjectId::new("empty").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            Vec::new(),
            None,
        )
        .expect_err("a lane with neither components nor dynamics must be rejected");
        assert!(
            err.to_string().contains("at least one component"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn dynamics_reserves_synthesized_trajectory_component_id() {
        let component = SpacecraftComponentSpec::new("trajectory", LiveCommandComponentConfig)
            .expect("live-command component should validate");
        let err = SimulatedSpacecraft::new_with_dynamics(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            vec![component],
            Some(LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2)),
        )
        .expect_err(
            "a user component id colliding with the synthesized dynamics id must be rejected",
        );
        assert!(
            err.to_string().contains("reserved"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn reference_orbit_lane_dynamics_compiles_and_runs() {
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
            vec![0.0, 0.0, 0.0],
            Vec::new(),
        )
        .expect("attitude-only state should validate");
        let orbit = ReferenceOrbit::Kepler {
            mu_km3_s2: EARTH_MU_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (EARTH_MU_KM3_S2 / 7000.0).sqrt(), 0.0],
        };
        let object = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("ref").expect("id should validate"),
            spacecraft,
            state,
            LaneDynamicsSpec::reference_orbit(orbit),
        )
        .expect("reference-orbit dynamics-only spacecraft should validate");
        let run = run_single(object).expect("reference-orbit dynamics lane should run");
        let sat = run
            .spacecraft_by_id("ref")
            .expect("ref result should be present");
        assert!(
            !sat.object_state_samples().is_empty(),
            "reference-orbit lane should publish attitude object-state samples"
        );
    }

    fn magnetorquer_attitude() -> AttitudeSubsystem {
        AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate")
            .with_magnetorquers(vec![
                MagnetorquerSpec::new("mtq-x", [1.0, 0.0, 0.0], 10.0)
                    .expect("magnetorquer should validate"),
                MagnetorquerSpec::new("mtq-y", [0.0, 1.0, 0.0], 10.0)
                    .expect("magnetorquer should validate"),
                MagnetorquerSpec::new("mtq-z", [0.0, 0.0, 1.0], 10.0)
                    .expect("magnetorquer should validate"),
            ])
            .expect("magnetorquer suite should validate")
    }

    #[test]
    fn magnetorquer_dynamics_without_truth_field_is_rejected() {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(magnetorquer_attitude())
            .expect("spacecraft attitude should validate");
        let object = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("mtq").expect("id should validate"),
            spacecraft,
            coupled_rigid_body_state(),
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
        )
        .expect("dynamics-only spacecraft should validate");
        let err = run_single(object)
            .expect_err("magnetorquers without a truth magnetic field must be rejected");
        assert!(
            err.to_string().contains("truth_magnetic_field")
                || err.to_string().contains("magnetic field"),
            "error should point at the missing truth magnetic field: {err}"
        );
    }

    #[test]
    fn magnetorquer_dynamics_with_truth_field_propagates() {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(magnetorquer_attitude())
            .expect("spacecraft attitude should validate");
        let field = MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2020.0,
            gmst0_rad: 0.0,
        };
        let object = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("mtq").expect("id should validate"),
            spacecraft,
            coupled_rigid_body_state(),
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2).with_truth_magnetic_field(field),
        )
        .expect("dynamics-only spacecraft should validate");
        let run =
            run_single(object).expect("magnetorquers with a truth magnetic field should propagate");
        assert!(
            run.spacecraft_by_id("mtq")
                .and_then(|sat| sat.trajectory())
                .is_some(),
            "magnetorquer lane should publish a trajectory"
        );
    }

    #[test]
    fn command_free_lane_dynamics_seeds_tick_zero_interval() {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical).expect("spacecraft should validate");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [7000.0, 0.0, 0.0],
            [0.0, (EARTH_MU_KM3_S2 / 7000.0).sqrt(), 0.0],
        )
        .expect("translational state should validate");
        let dynamics_lane = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            spacecraft,
            state,
            LaneDynamicsSpec::scenario(),
        )
        .expect("dynamics-only lane should validate");
        // A sibling ADCS lane forces the shared control grid, so the dynamics
        // lane runs command-free on a control grid (the seeded path).
        let grid_lane = spacecraft_with_canonical_adcs("grid", 60);
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![dynamics_lane, grid_lane],
            options(),
        )
        .expect("simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("command-free control-grid lane should run");
        let sat = run
            .spacecraft_by_id("dyn")
            .expect("dyn result should be present");
        let intervals = sat.state().trajectory_intervals();
        assert_eq!(
            intervals.len(),
            60,
            "command-free control-grid lane emits one interval per tick"
        );
        // The tick-0 interval [t_0, t_1] is the compile-time seed product,
        // present before any tick and observable to a latest-available reader.
        assert_eq!(intervals[0].start_time_s, 0.0);
        assert_eq!(intervals[0].end_time_s, 1.0);
    }

    #[test]
    fn sub_cadence_interior_grid_present_in_intervals() {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate")
            .with_gyros(vec![
                GyroSpec::new("gyro", 4.0, 0.0, 0.0, 0.0, None).expect("gyro should validate"),
            ])
            .expect("gyro suite should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate");
        let object = SimulatedSpacecraft::new(
            SimulatedObjectId::new("dyn-gyro").expect("id should validate"),
            spacecraft,
            coupled_rigid_body_state(),
            vec![
                SpacecraftComponentSpec::adcs("adcs", coupled_adcs_spacecraft_config(60).into())
                    .expect("ADCS component should validate"),
            ],
        )
        .expect("base spacecraft should validate")
        .with_dynamics(LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2))
        .expect("two-body dynamics should attach");
        let spec = SimulationSpec::new(earth_two_body_scenario(), vec![object], options())
            .expect("simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("sub-cadence dynamics lane should run");
        let sat = run
            .spacecraft_by_id("dyn-gyro")
            .expect("dyn-gyro result should be present");
        let intervals = sat.state().trajectory_intervals();
        assert!(
            !intervals.is_empty(),
            "lane should publish trajectory intervals"
        );
        // The gyro's 4 Hz sample rate declares interior multiplicity 4, so each
        // [t_k, t_{k+1}] interval must contain the interior grid t_k + j*dt/4.
        let times = intervals[0].trajectory.times();
        for target in [0.25_f64, 0.5, 0.75] {
            assert!(
                times.iter().any(|t| (t - target).abs() <= 1.0e-9),
                "interval times {times:?} must contain interior grid point {target}"
            );
        }
    }
}
