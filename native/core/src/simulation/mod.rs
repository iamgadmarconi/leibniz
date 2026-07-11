//! Unified spacecraft-centric simulation boundary.
//!
//! This module is the public simulation surface: callers provide one
//! [`SimulationSpec`] containing all modeled spacecraft and receive one
//! [`SimulationRun`] with per-object telemetry. [`Simulation`] is the sole
//! public preparation, validation, and execution service; its kernel remains
//! an implementation detail.

use std::{
    collections::{BTreeMap, HashSet},
    sync::Arc,
};

pub mod adcs;
pub mod budget;
pub mod comms;
mod fsw;
pub(crate) mod kernel;
pub mod lane_dynamics;
pub mod power;
pub mod rpo;
mod service;
pub mod trajectory;
pub use adcs::{AdcsComponentConfig, AdcsSpacecraftConfig};
pub use budget::{
    AdcsOutputResources, MAX_SIMULATION_ALLOCATION_UNITS, MAX_SIMULATION_COMPONENTS,
    MAX_SIMULATION_ID_BYTES, MAX_SIMULATION_LANES, MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS,
    MAX_SIMULATION_RETAINED_OUTPUT_BYTES, MAX_SIMULATION_TRANSPORT_COPY_BYTES, MAX_SIMULATION_WORK,
    RpoOutputResources, SIMULATION_ALLOCATION_UNIT_BYTES, SIMULATION_TRANSPORT_COPY_COUNT,
    SIMULATION_TRANSPORT_EXPANSION_FACTOR, SimulationBudget, SimulationComponentOutputResources,
    SimulationComponentOutputWork, SimulationDiagnosticsOutputWork, SimulationLaneOutputResources,
    SimulationLaneOutputWork, SimulationTransportCopyBudget, SimulationWorkBudget,
    integration_step_work,
};
pub use comms::SimulationRunTrajectoryAdapter;
use kernel::state::{ObjectStateStore, StateKey};
pub use kernel::{
    component::{ComponentKind, SimulationPhase, StateChannel},
    state::{
        ActuatorCommandSample, CommandState, ComponentOutput, EventArmingSample,
        LocatedEventSample, ObjectStateSample, StatePayloadWireTag, StateProvenance, StateRecord,
        StateRecordMetadata, StateValue, TrajectoryInterval, TrajectorySample,
        TranslationalCommandPayload, TranslationalCommandSample, WriteStage,
    },
};
pub use lane_dynamics::{LaneDynamicsModel, LaneDynamicsSpec};
pub use power::SimulationRunPowerAdapter;
pub use rpo::{RpoComponentConfig, RpoSpacecraftConfig, RpoTargetSource};
#[cfg(test)]
pub(crate) use service::Simulation as SimulationKernel;
pub use service::{PreparedSimulation, Simulation};

use crate::{
    adcs::{AocsComponentRunResponse, validated_gyro_interior_multiplicity},
    dynamics::{
        attitude::ReferenceOrbit,
        maneuvers::types::ManeuverPlanWorkBudget,
        propagation::{OutputSampling, PropagationOptions, service::EventOutcome},
        rpo::RpoComponentRunResponse,
        trajectory::Trajectory,
    },
    mission::{
        scenario::{ScenarioSpec, ScenarioWorkBudget},
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::{Validatable, Validated},
    },
};

/// Serialized contract version of [`SimulationRun`].
///
/// Transport adapters must emit this value together with the complete run
/// record. Bumping it is required for any incompatible serialized-shape
/// change.
pub const SIMULATION_RUN_SCHEMA_VERSION: &str = "3";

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
        if trimmed.len() > MAX_SIMULATION_ID_BYTES {
            return Err(LeibnizError::validation(format!(
                "simulation object id is {} UTF-8 bytes, exceeding the supported limit of {MAX_SIMULATION_ID_BYTES}",
                trimmed.len()
            )));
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
    dynamics: LaneDynamicsSpec,
}

impl SimulatedSpacecraft {
    /// Create a spacecraft entry for a unified simulation run.
    pub fn new(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        components: Vec<SpacecraftComponentSpec>,
        dynamics: LaneDynamicsSpec,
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
        Self::new(id, spacecraft, initial_state, Vec::new(), dynamics)
    }

    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Required lane dynamics spec for this spacecraft.
    pub fn dynamics(&self) -> &LaneDynamicsSpec {
        &self.dynamics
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
    /// component configurations and the lane dynamics
    /// block's maneuver plan. The initial state's epoch tag is an ANCHOR, not
    /// an axis time, and stays unchanged. `span_s` is the epoch-relative
    /// grid span, forwarded so ambiguous payload times are rejected rather
    /// than misclassified.
    fn rebase_time_axis(&mut self, shift_s: f64, span_s: f64) -> LeibnizResult<()> {
        for component in &mut self.components {
            component.rebase_time_axis(shift_s, span_s)?;
        }
        if !self.dynamics.maneuver_plan.is_empty() {
            self.dynamics.maneuver_plan =
                self.dynamics.maneuver_plan.rebased_by_s(shift_s, span_s)?;
        }
        Ok(())
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.spacecraft.validate()?;
        self.initial_state.validate()?;
        self.dynamics.validate()?;
        let mut ids = HashSet::with_capacity(self.components.len());
        for component in &self.components {
            component.validate()?;
            if !ids.insert(component.id()) {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft '{}' has duplicate component id '{}'",
                    self.id.as_str(),
                    component.id()
                )));
            }
        }
        if self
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
        validate_planned_trajectory_has_no_live_command_sources(
            &self.id,
            &self.components,
            !self.dynamics.maneuver_plan.is_empty(),
        )?;
        Ok(())
    }

    fn budgeted_prepared_state_dimension(&self) -> usize {
        let declared_dimension = self
            .initial_state
            .expected_dim()
            .unwrap_or_else(|| self.initial_state.to_state_vector().len());
        // Translational6 is the sole prepare-time promotion seam. Budget the
        // promoted width declaratively even when this particular lane later
        // proves not to need mass, so every adapter can reject before runtime
        // preparation without reimplementing perturbation resolution.
        if self.initial_state.state_layout() == StateLayout::Translational6 {
            declared_dimension.max(7)
        } else {
            declared_dimension
        }
    }

    fn declared_acceleration_term_count(&self, scenario: &ScenarioSpec) -> LeibnizResult<usize> {
        let count = match &self.dynamics().model {
            LaneDynamicsModel::Scenario => scenario.declared_force_term_count()?,
            LaneDynamicsModel::TwoBody { .. } => 1,
            LaneDynamicsModel::ReferenceOrbit { .. } => 0,
        };
        Ok(count)
    }

    fn declared_torque_term_count(&self) -> usize {
        self.dynamics().torques.len()
    }

    fn declared_force_term_count(&self, scenario: &ScenarioSpec) -> LeibnizResult<usize> {
        self.declared_acceleration_term_count(scenario)?
            .checked_add(self.declared_torque_term_count())
            .ok_or_else(|| {
                LeibnizError::validation(
                    "simulation lane aggregate force/diagnostic term count overflowed",
                )
            })
    }

    fn armed_safety_split_segment_count(&self) -> LeibnizResult<usize> {
        self.components.iter().try_fold(0usize, |total, component| {
            total
                .checked_add(component.config.armed_safety_split_segment_count()?)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation armed safety split-segment count arithmetic overflowed",
                    )
                })
        })
    }

    fn output_work_shape(
        &self,
        scenario: &ScenarioSpec,
        execution_tick_count: usize,
        output_sample_count: usize,
        event_enabled: bool,
        diagnostics: crate::dynamics::propagation::DiagnosticsOptions,
    ) -> LeibnizResult<SimulationLaneOutputWork> {
        let attitude = self.spacecraft.attitude();
        let wheel_count = attitude.map_or(0, |subsystem| subsystem.reaction_wheels().len());
        let attitude_actuator_count = match attitude {
            Some(subsystem) => subsystem
                .reaction_wheels()
                .len()
                .checked_add(subsystem.magnetorquers().len())
                .and_then(|value| value.checked_add(subsystem.cmgs().len()))
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation attitude actuator scalar-count arithmetic overflow",
                    )
                })?,
            None => 0,
        };
        let actuator_scalar_count = attitude_actuator_count
            .checked_add(
                self.spacecraft
                    .propulsion()
                    .map_or(0, |propulsion| propulsion.thrusters().len()),
            )
            .ok_or_else(|| {
                LeibnizError::validation("simulation actuator scalar-count arithmetic overflow")
            })?;
        let component_work = self
            .components
            .iter()
            .map(|component| component.output_work(self.spacecraft()))
            .collect::<LeibnizResult<Vec<_>>>()?;
        SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            prepared_state_dimension: self.budgeted_prepared_state_dimension(),
            execution_tick_count,
            output_sample_count,
            wheel_count,
            actuator_scalar_count,
            object_id_bytes: self.id.as_str().len(),
            event_enabled,
            maneuver: self
                .dynamics
                .maneuver_plan
                .execution_estimate(execution_tick_count)?,
            diagnostics: SimulationDiagnosticsOutputWork::new(
                diagnostics.return_accel_diagnostics,
                diagnostics.return_torque_diagnostics,
                diagnostics.max_points,
                self.declared_acceleration_term_count(scenario)?,
                self.declared_torque_term_count(),
            ),
            components: component_work,
        })
    }

    fn into_parts(
        self,
    ) -> (
        SimulatedObjectId,
        Spacecraft,
        SpacecraftState,
        Vec<SpacecraftComponentSpec>,
        LaneDynamicsSpec,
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
    pub(crate) const ENDPOINT_TOLERANCE_S: f64 = 1.0e-9;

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

    /// Resolve explicit component clock inputs against the enclosing
    /// simulation span.
    ///
    /// This is the canonical conflict rule used by the kernel and serialized
    /// config adapters. The span duration must be an integer multiple of
    /// `dt_s`, and the explicit `tick_count` must equal that derived count.
    pub fn resolve_for_span(
        t_start_s: f64,
        t_end_s: f64,
        dt_s: f64,
        tick_count: usize,
    ) -> LeibnizResult<Self> {
        if !t_start_s.is_finite() || !t_end_s.is_finite() || t_end_s <= t_start_s {
            return Err(LeibnizError::validation(format!(
                "simulation clock span must be finite and ordered, got [{t_start_s}, {t_end_s}]",
            )));
        }
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(LeibnizError::validation(
                "component control_dt_s must be finite and positive",
            ));
        }
        if tick_count == 0 {
            return Err(LeibnizError::validation(
                "component tick_count must be at least 1",
            ));
        }

        let duration_s = t_end_s - t_start_s;
        let exact_tick_count = duration_s / dt_s;
        let rounded_tick_count = exact_tick_count.round();
        if !rounded_tick_count.is_finite()
            || rounded_tick_count < 1.0
            || rounded_tick_count > usize::MAX as f64
            || (duration_s - rounded_tick_count * dt_s).abs() > Self::ENDPOINT_TOLERANCE_S
        {
            return Err(LeibnizError::validation(format!(
                "simulation clock span duration {duration_s} s must be an integer multiple of component control_dt_s {dt_s} s",
            )));
        }
        let expected_tick_count = rounded_tick_count as usize;
        if tick_count != expected_tick_count {
            return Err(LeibnizError::validation(format!(
                "component tick_count {tick_count} must match simulation clock span [{t_start_s}, {t_end_s}] s at control_dt_s {dt_s} s; expected {expected_tick_count}",
            )));
        }
        Ok(Self::new(t_start_s, dt_s, tick_count))
    }
}

/// Exhaustive set of component configurations supported by the simulation
/// kernel.
///
/// This is intentionally a closed sum. Adding a built-in component requires
/// updating every exhaustive match in the compiler and adapters, so a config
/// can never be accepted without a runtime and output representation.
#[derive(Debug, Clone)]
pub enum SpacecraftComponentConfig {
    /// Attitude determination and control.
    Adcs(AdcsComponentConfig),
    /// Rendezvous and proximity operations.
    Rpo(RpoComponentConfig),
}

impl SpacecraftComponentConfig {
    fn kind(&self) -> ComponentKind {
        match self {
            Self::Adcs(_) => ComponentKind::Adcs,
            Self::Rpo(_) => ComponentKind::Rpo,
        }
    }

    fn clock_requirement(&self, simulation_start_s: f64) -> ComponentClockRequirement {
        match self {
            Self::Adcs(config) => config.clock_requirement(simulation_start_s),
            Self::Rpo(config) => config.clock_requirement(simulation_start_s),
        }
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        match self {
            Self::Adcs(_) => ComponentCommandOutputs::actuator_only(),
            Self::Rpo(_) => ComponentCommandOutputs::actuator_and_translational(),
        }
    }

    fn rebase_time_axis(&mut self, shift_s: f64, span_s: f64) -> LeibnizResult<()> {
        match self {
            Self::Adcs(config) => {
                if let Some(rebased) = config.rebased_by_s(shift_s, span_s)? {
                    *config = rebased;
                }
                Ok(())
            }
            Self::Rpo(_) => Ok(()),
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Adcs(config) => config.validate(),
            Self::Rpo(config) => config.validate(),
        }
    }

    fn armed_safety_split_segment_count(&self) -> LeibnizResult<usize> {
        match self {
            Self::Adcs(_) => Ok(0),
            // Abort hits latch their condition and a Terminate hit ends the
            // run, so no condition can add more than one split dispatch.
            Self::Rpo(config) => Ok(config.armable_safety_condition_count()),
        }
    }
}

impl From<AdcsComponentConfig> for SpacecraftComponentConfig {
    fn from(config: AdcsComponentConfig) -> Self {
        Self::Adcs(config)
    }
}

impl From<RpoComponentConfig> for SpacecraftComponentConfig {
    fn from(config: RpoComponentConfig) -> Self {
        Self::Rpo(config)
    }
}

/// Executable component configuration attached to one spacecraft lane.
#[derive(Debug, Clone)]
pub struct SpacecraftComponentSpec {
    id: String,
    config: SpacecraftComponentConfig,
}

impl SpacecraftComponentSpec {
    /// Build an ADCS component.
    pub fn adcs(id: impl Into<String>, config: AdcsComponentConfig) -> LeibnizResult<Self> {
        Self::new(id, SpacecraftComponentConfig::Adcs(config))
    }

    /// Build an RPO/guidance component.
    pub fn rpo(id: impl Into<String>, config: RpoComponentConfig) -> LeibnizResult<Self> {
        Self::new(id, SpacecraftComponentConfig::Rpo(config))
    }

    /// Build a component from the exhaustive built-in config sum.
    pub fn new(id: impl Into<String>, config: SpacecraftComponentConfig) -> LeibnizResult<Self> {
        let component = Self {
            id: id.into().trim().to_string(),
            config,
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
        self.config.kind()
    }

    /// Exhaustive built-in component configuration.
    pub fn config(&self) -> &SpacecraftComponentConfig {
        &self.config
    }

    /// Shared-clock requirement declared by this component, when it is tick-driven.
    pub fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        Some(self.config.clock_requirement(simulation_start_s))
    }

    fn sub_cadence_multiplicity(&self, spacecraft: &Spacecraft) -> LeibnizResult<u32> {
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(format!(
                "simulation {} component '{}' requires spacecraft attitude hardware",
                self.kind().as_str(),
                self.id
            ))
        })?;
        let control_dt_s = self.config.clock_requirement(0.0).dt_s();
        validated_gyro_interior_multiplicity(attitude.gyros(), control_dt_s, "simulation component")
    }

    /// Command outputs declared by this component.
    pub fn command_outputs(&self) -> ComponentCommandOutputs {
        self.config.command_outputs()
    }

    fn output_work(&self, spacecraft: &Spacecraft) -> LeibnizResult<SimulationComponentOutputWork> {
        match &self.config {
            SpacecraftComponentConfig::Adcs(config) => {
                config.output_work(spacecraft, self.id.len())
            }
            SpacecraftComponentConfig::Rpo(config) => config.output_work(spacecraft, self.id.len()),
        }
    }

    /// Rebase this component's clock-anchored payload times by `-shift_s`
    /// a no-op for configs that carry none. `span_s` is the epoch-relative
    /// grid span.
    fn rebase_time_axis(&mut self, shift_s: f64, span_s: f64) -> LeibnizResult<()> {
        self.config.rebase_time_axis(shift_s, span_s)
    }

    fn into_parts(self) -> (String, SpacecraftComponentConfig) {
        (self.id, self.config)
    }

    fn validate(&self) -> LeibnizResult<()> {
        if self.id.is_empty() {
            return Err(LeibnizError::validation(
                "simulation component id must be non-empty",
            ));
        }
        if self.id.len() > MAX_SIMULATION_ID_BYTES {
            return Err(LeibnizError::validation(format!(
                "simulation component id is {} UTF-8 bytes, exceeding the supported limit of {MAX_SIMULATION_ID_BYTES}",
                self.id.len()
            )));
        }
        self.config.validate()
    }
}

fn validate_planned_trajectory_has_no_live_command_sources(
    spacecraft_id: &SimulatedObjectId,
    components: &[SpacecraftComponentSpec],
    dynamics_has_plan: bool,
) -> LeibnizResult<()> {
    let trajectory_id =
        dynamics_has_plan.then(|| trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID.to_string());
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
    budget: SimulationBudget,
}

impl SimulationSpec {
    /// Build a unified simulation spec.
    pub fn new(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
    ) -> LeibnizResult<Validated<Self>> {
        Self::new_with_budget(scenario, spacecraft, options, SimulationBudget::default())
    }

    /// Build a unified simulation spec with explicit per-run resource limits.
    pub fn new_with_budget(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
        budget: SimulationBudget,
    ) -> LeibnizResult<Validated<Self>> {
        Self::new_shared_with_budget(Arc::new(scenario), spacecraft, options, budget)
    }

    /// Build a unified simulation spec while retaining a shared validated
    /// scenario handle for post-run analysis request construction.
    ///
    /// This is the canonical boundary for external analysis payloads that
    /// need both a [`SimulationRun`] and the exact scenario that produced it.
    pub fn new_shared(
        scenario: Arc<Validated<ScenarioSpec>>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
    ) -> LeibnizResult<Validated<Self>> {
        Self::new_shared_with_budget(scenario, spacecraft, options, SimulationBudget::default())
    }

    /// Build a shared-scenario simulation with explicit per-run limits.
    pub fn new_shared_with_budget(
        scenario: Arc<Validated<ScenarioSpec>>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
        budget: SimulationBudget,
    ) -> LeibnizResult<Validated<Self>> {
        let mut spec = Self {
            scenario,
            spacecraft,
            options,
            budget,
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
    /// The grid rebase happens BEFORE lane propagation requests are derived.
    /// Per-request normalization then selectively checks clock payloads once
    /// more against the non-zero epoch; already-rebased values remain
    /// relative, so the rule is idempotent.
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
            self.options.t_eval_mut(),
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

    fn validate_work_budget(&self) -> LeibnizResult<()> {
        let lane_count = self.spacecraft.len();
        let component_count = self
            .spacecraft
            .iter()
            .try_fold(lane_count, |count, object| {
                count.checked_add(object.components().len()).ok_or_else(|| {
                    LeibnizError::validation("simulation component-count arithmetic overflow")
                })
            })?;
        let requested_output_sample_count = self.options.t_eval.len();
        let output_sample_count = match self.options.output_sampling {
            OutputSampling::RequestedGrid => requested_output_sample_count,
            OutputSampling::RuntimeAcceptedSteps => self
                .options
                .integrator
                .maximum_steps_for_grid(requested_output_sample_count)
                .checked_add(1)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation runtime-accepted output sample count arithmetic overflow",
                    )
                })?,
        };
        let t_start_s = self.options.t_eval.first().copied().unwrap_or(0.0);
        let component_tick_count = self
            .spacecraft
            .iter()
            .flat_map(|object| object.components())
            .filter_map(|component| component.clock_requirement(t_start_s))
            .map(ComponentClockRequirement::tick_count)
            .max();
        let execution_tick_count =
            component_tick_count.unwrap_or_else(|| output_sample_count.saturating_sub(1));
        self.validate_scenario_work_budget(execution_tick_count)?;

        let sub_cadence_scalar_work = SimulationWorkBudget.checked_sub_cadence_scalar_work(
            execution_tick_count,
            self.spacecraft.iter().map(|object| {
                let state_dimension = object.budgeted_prepared_state_dimension();
                let multiplicity =
                    object
                        .components()
                        .iter()
                        .try_fold(1_u32, |folded, component| {
                            let component_multiplicity =
                                component.sub_cadence_multiplicity(object.spacecraft())?;
                            budget::fold_sub_cadence_multiplicities(
                                object.id(),
                                [folded, component_multiplicity].into_iter(),
                            )
                        })?;
                Ok((state_dimension, multiplicity))
            }),
        )?;
        let maneuver_execution_work =
            self.spacecraft
                .iter()
                .try_fold(0_usize, |aggregate, object| {
                    let estimate = object
                        .dynamics()
                        .maneuver_plan
                        .execution_estimate(execution_tick_count)?;
                    let integration_work =
                        integration_step_work(estimate, self.options.integrator, 0)?;
                    let lane_work = ManeuverPlanWorkBudget.validate_execution_with_limit(
                        estimate,
                        integration_work,
                        self.budget.max_maneuver_work(),
                    )?;
                    aggregate.checked_add(lane_work).ok_or_else(|| {
                        LeibnizError::validation(
                            "simulation maneuver execution-work arithmetic overflow",
                        )
                    })
                })?;
        self.budget
            .validate_maneuver_work(maneuver_execution_work)?;

        SimulationWorkBudget.validate_lane_outputs_with_budget(
            self.budget,
            lane_count,
            component_count,
            execution_tick_count,
            self.spacecraft.iter().map(|object| {
                object.output_work_shape(
                    self.scenario.as_ref(),
                    execution_tick_count,
                    output_sample_count,
                    self.options.event.event_type.is_some(),
                    self.options.diagnostics,
                )
            }),
            sub_cadence_scalar_work,
            maneuver_execution_work,
        )
    }

    fn validate_scenario_work_budget(&self, execution_tick_count: usize) -> LeibnizResult<()> {
        let stages_per_step = self
            .options
            .integrator
            .method
            .stages_per_step(self.options.integrator.order)?;
        let mut force_stage_items = Vec::with_capacity(self.spacecraft.len());

        for object in &self.spacecraft {
            let force_term_count = object.declared_force_term_count(self.scenario.as_ref())?;
            ScenarioWorkBudget.validate_declaration(
                self.scenario.body_ids().len(),
                self.scenario.perturbations().len(),
                force_term_count,
            )?;
            let execution = object
                .dynamics()
                .maneuver_plan
                .execution_estimate(execution_tick_count)?;
            let maximum_steps = integration_step_work(
                execution,
                self.options.integrator,
                object.armed_safety_split_segment_count()?,
            )?;
            force_stage_items.push((force_term_count, maximum_steps, stages_per_step, 1));
        }

        ScenarioWorkBudget.validate_force_stage_work(force_stage_items)?;
        Ok(())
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
        if self.options.output_sampling != OutputSampling::RequestedGrid {
            return Err(LeibnizError::validation(
                "unified simulation requires OutputSampling::RequestedGrid; RuntimeAcceptedSteps cannot define the shared run schedule",
            ));
        }
        self.validate_work_budget()?;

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
    /// Analytic translational truth retained for attitude-only lanes whose
    /// propagated trajectory contains rotational state only.
    reference_orbit: Option<ReferenceOrbit>,
}

/// Stable block layout for the canonical flat vector carried by every
/// [`ObjectStateSample`] in one spacecraft lane.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ObjectStateLayoutDescriptor {
    name: &'static str,
    dim: usize,
    position_offset: Option<usize>,
    velocity_offset: Option<usize>,
    mass_index: Option<usize>,
    quat_offset: Option<usize>,
    omega_offset: Option<usize>,
    wheel_offset: Option<usize>,
    gimbal_offset: Option<usize>,
    wheel_count: usize,
    gimbal_count: usize,
}

impl ObjectStateLayoutDescriptor {
    fn offsets_none(name: &'static str, dim: usize) -> Self {
        Self {
            name,
            dim,
            position_offset: None,
            velocity_offset: None,
            mass_index: None,
            quat_offset: None,
            omega_offset: None,
            wheel_offset: None,
            gimbal_offset: None,
            wheel_count: 0,
            gimbal_count: 0,
        }
    }

    fn from_layout(layout: StateLayout, vector_len: usize) -> Self {
        match layout {
            StateLayout::Translational6 => Self {
                position_offset: Some(0),
                velocity_offset: Some(3),
                ..Self::offsets_none("translational6", 6)
            },
            StateLayout::TranslationalMass7 => Self {
                position_offset: Some(0),
                velocity_offset: Some(3),
                mass_index: Some(6),
                ..Self::offsets_none("translational_mass7", 7)
            },
            StateLayout::Hamiltonian6 => Self::offsets_none("hamiltonian6", 6),
            StateLayout::Variational42 => Self {
                position_offset: Some(36),
                velocity_offset: Some(39),
                ..Self::offsets_none("variational42", 42)
            },
            StateLayout::RigidBody(layout) => {
                let (position_offset, velocity_offset, mass_index) = if layout.coupled() {
                    (Some(0), Some(3), layout.mass_index())
                } else {
                    (None, None, None)
                };
                Self {
                    position_offset,
                    velocity_offset,
                    mass_index,
                    quat_offset: Some(layout.quat_offset()),
                    omega_offset: Some(layout.omega_offset()),
                    wheel_offset: Some(layout.wheel_offset()),
                    gimbal_offset: Some(layout.gimbal_offset()),
                    wheel_count: layout.wheel_count(),
                    gimbal_count: layout.gimbal_count(),
                    ..Self::offsets_none("rigid_body", layout.dim())
                }
            }
            StateLayout::Arbitrary => Self::offsets_none("arbitrary", vector_len),
        }
    }

    /// Stable layout name.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// Canonical flat-vector dimension.
    pub fn dim(&self) -> usize {
        self.dim
    }

    /// Position block offset, when the state carries Cartesian translation.
    pub fn position_offset(&self) -> Option<usize> {
        self.position_offset
    }

    /// Velocity block offset, when the state carries Cartesian translation.
    pub fn velocity_offset(&self) -> Option<usize> {
        self.velocity_offset
    }

    /// Mass scalar index, when present.
    pub fn mass_index(&self) -> Option<usize> {
        self.mass_index
    }

    /// Scalar-first quaternion block offset, when present.
    pub fn quat_offset(&self) -> Option<usize> {
        self.quat_offset
    }

    /// Body-rate block offset, when present.
    pub fn omega_offset(&self) -> Option<usize> {
        self.omega_offset
    }

    /// Reaction-wheel momentum block offset, when present.
    pub fn wheel_offset(&self) -> Option<usize> {
        self.wheel_offset
    }

    /// Gimbal-angle block offset, when present.
    pub fn gimbal_offset(&self) -> Option<usize> {
        self.gimbal_offset
    }

    /// Number of reaction-wheel momentum entries.
    pub fn wheel_count(&self) -> usize {
        self.wheel_count
    }

    /// Number of gimbal-angle entries.
    pub fn gimbal_count(&self) -> usize {
        self.gimbal_count
    }
}

impl SpacecraftRun {
    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    pub(in crate::simulation) fn reference_orbit(&self) -> Option<&ReferenceOrbit> {
        self.reference_orbit.as_ref()
    }

    /// Last physical time for which this lane's object truth is valid.
    ///
    /// Completed runs normally return `Some`: the terminal event time for an
    /// early-ended lane or the run-end time for a full-span lane. `None`
    /// indicates an unsealed store.
    pub fn valid_until_s(&self) -> Option<f64> {
        self.state.valid_until_s()
    }

    /// Internal state store backing the public, read-only run queries.
    #[cfg(test)]
    pub(crate) fn state(&self) -> &ObjectStateStore {
        &self.state
    }

    /// Retained payload history for one component-owned channel quantity.
    ///
    /// Latest-only scheduler projections intentionally return `None`; their
    /// exhaustive, payload-free provenance remains available through
    /// [`Self::state_record_index`].
    pub fn component_record_history(
        &self,
        channel: StateChannel,
        component_id: &str,
        quantity: &str,
    ) -> Option<&[StateRecord]> {
        self.state
            .history(&StateKey::for_component(channel, component_id, quantity))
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
        self.object_state_samples_iter().collect()
    }

    /// Allocation-free authoritative object-state history iterator.
    pub fn object_state_samples_iter(
        &self,
    ) -> impl ExactSizeIterator<Item = &ObjectStateSample> + '_ {
        self.state
            .history(&StateKey::object_state())
            .unwrap_or(&[])
            .iter()
            .map(|record| {
                record
                    .payload::<ObjectStateSample>()
                    .expect("object-state history key must contain ObjectStateSample payloads")
            })
    }

    /// Number of authoritative object-state samples without allocating a
    /// temporary reference vector.
    pub fn object_state_sample_count(&self) -> usize {
        self.object_state_samples_iter().len()
    }

    /// Stable descriptor for the canonical object-state vector layout.
    ///
    /// A lane has one authoritative truth writer, so every sample in the
    /// history shares the first sample's layout and dimension.
    pub fn object_state_layout(&self) -> Option<ObjectStateLayoutDescriptor> {
        self.object_state_samples_iter().next().map(|sample| {
            ObjectStateLayoutDescriptor::from_layout(
                sample.state.state_layout(),
                sample.state.state_vector_len(),
            )
        })
    }

    /// Append the rectangular authoritative state trace into one caller-owned
    /// flat buffer, returning `(sample_count, dimension)`.
    pub fn append_object_state_vectors(
        &self,
        output: &mut Vec<f64>,
    ) -> LeibnizResult<(usize, usize)> {
        let mut samples = self.object_state_samples_iter();
        let sample_count = samples.len();
        let Some(first) = samples.next() else {
            return Ok((0, 0));
        };
        let dimension = first.state.state_vector_len();
        first.state.append_state_vector_to(output);
        for sample in samples {
            let row_dimension = sample.state.state_vector_len();
            if row_dimension != dimension {
                return Err(LeibnizError::validation(format!(
                    "object-state trace for spacecraft '{}' is not rectangular: sample_index {} has flat-state length {row_dimension}, expected {dimension}",
                    self.id.as_str(),
                    sample.sample_index,
                )));
            }
            sample.state.append_state_vector_to(output);
        }
        Ok((sample_count, dimension))
    }

    /// Generic state-record metadata emitted by every component and kernel seed.
    pub fn state_record_index(&self) -> impl Iterator<Item = StateRecordMetadata<'_>> + '_ {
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

    /// Body-frame rigid-body torque diagnostics for this object, when requested.
    pub fn torque_diagnostics(
        &self,
    ) -> Option<&crate::dynamics::attitude::torques::TorqueDiagnostics> {
        self.state.torque_diagnostics()
    }

    /// Component outputs keyed by component id.
    pub fn components(&self) -> BTreeMap<String, &ComponentOutput> {
        self.state.components()
    }

    /// Lookup one component output by id.
    pub fn component(&self, id: &str) -> Option<&ComponentOutput> {
        self.state.component(id)
    }

    /// Component outputs keyed by component id, sharing the immutable payload
    /// allocations retained by this run.
    pub fn components_shared(&self) -> BTreeMap<String, Arc<ComponentOutput>> {
        self.state.components_shared()
    }

    /// Clone one immutable component-output allocation without cloning any
    /// response buffers.
    pub fn component_shared(&self, id: &str) -> Option<Arc<ComponentOutput>> {
        self.state.component_shared(id)
    }

    /// Borrow one ADCS result by component id.
    pub fn adcs_component(&self, id: &str) -> Option<&AocsComponentRunResponse> {
        self.state.component(id).and_then(ComponentOutput::as_adcs)
    }

    /// Borrow one RPO result by component id.
    pub fn rpo_component(&self, id: &str) -> Option<&RpoComponentRunResponse> {
        self.state.component(id).and_then(ComponentOutput::as_rpo)
    }
}

/// Unified result of one simulation execution.
#[derive(Debug, Clone)]
pub struct SimulationRun {
    time_grid_s: Arc<[f64]>,
    spacecraft: Vec<SpacecraftRun>,
}

impl SimulationRun {
    /// Version of the complete serialized run contract.
    pub fn schema_version(&self) -> &'static str {
        SIMULATION_RUN_SCHEMA_VERSION
    }

    /// Canonical run schedule shared by object lanes. A lane that terminates
    /// early exposes its shorter physical span through
    /// [`SpacecraftRun::valid_until_s`] and its exact terminal sample; peers
    /// continue on this schedule.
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
    use std::sync::{
        Mutex,
        atomic::{AtomicUsize, Ordering},
    };

    use super::*;
    use crate::{
        adcs::{
            AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig,
            ModeTimeline, ModeTimelineEntry, PdGains, WheelAllocatorConfig,
        },
        dynamics::{
            attitude::{ReferenceOrbit, torques::TorqueModelConfig},
            dynamics::{ModelSpec, providers::EnvironmentResolutionRequirements},
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::{
                guidance::FixedGuidance,
                types::{
                    BurnFrame, BurnTrigger, EventBodyRef, EventCondition, EventTrigger,
                    FiniteBurnDuration, FiniteBurnSpec, FrameReference, ImpulsiveBurnSpec,
                    ManeuverCommand, ManeuverPlan,
                },
            },
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
                PropagationRequest, PropagationService, SharedPropagationContext,
            },
        },
        environment::{
            bodies::BodyRegistry,
            eclipse::EclipseModel,
            magnetics::MagneticFieldConfig,
            spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
        },
        math::numerics::{
            math::norm3,
            quaternion::{QUAT_IDENTITY, quat_from_axis_angle},
        },
        mission::{
            attitude::{
                AttitudeSubsystem, GyroSpec, MagnetorquerSpec, MassProperties, ReactionWheelSpec,
            },
            scenario::{
                AtmosphereModelId, BodyRegistryKey, DragPerturbationDecl, DynamicsSpec,
                GravityPerturbationDecl, PerturbationSpec, ScenarioSpec, SrpPerturbationDecl,
            },
            spacecraft::{
                FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft,
                SpacecraftState, ThrusterSpec, TimeTag,
            },
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            rigid_body_layout::RigidBodyLayout,
            units::{AreaM2, BodyRadiusKm, GravitationalParameterKm3S2},
            validation::Validatable,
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

    struct CountingNoneSpice<'a> {
        calls: &'a AtomicUsize,
    }

    impl CountingNoneSpice<'_> {
        fn called(&self) {
            self.calls.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl SpiceBackend for CountingNoneSpice<'_> {
        fn load_kernels(&self) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            self.called();
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            self.called();
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            self.called();
            Ok(std::array::from_fn(|row| {
                std::array::from_fn(|column| if row == column { 1.0 } else { 0.0 })
            }))
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            self.called();
            Ok([0.0; 6])
        }
    }

    #[derive(Default)]
    struct CountingEphemerisSpice {
        batch_calls: AtomicUsize,
        batch_targets: Mutex<Vec<String>>,
    }

    impl CountingEphemerisSpice {
        fn state(target: &str, et: f64, observer: &str) -> [f64; 6] {
            if target == observer {
                return [0.0; 6];
            }
            match target.to_ascii_lowercase().as_str() {
                "301" | "moon" => [384_400.0, 1.022 * et, 0.0, 0.0, 1.022, 0.0],
                "10" | "sun" => [149_597_870.7, 0.0, 0.0, 0.0, 0.0, 0.0],
                _ => [1_000_000.0, et, 0.0, 0.0, 1.0, 0.0],
            }
        }

        fn batch_call_count(&self) -> usize {
            self.batch_calls.load(Ordering::SeqCst)
        }

        fn batch_targets(&self) -> Vec<String> {
            self.batch_targets
                .lock()
                .expect("test target log mutex should not be poisoned")
                .clone()
        }
    }

    impl SpiceBackend for CountingEphemerisSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::only(SpiceCapability::EphemerisStates)
                .with(SpiceCapability::FrameTransforms)
        }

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
            Ok(std::array::from_fn(|row| {
                std::array::from_fn(|column| if row == column { 1.0 } else { 0.0 })
            }))
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok(Self::state(target, et, observer))
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            self.batch_calls.fetch_add(1, Ordering::SeqCst);
            self.batch_targets
                .lock()
                .expect("test target log mutex should not be poisoned")
                .push(target.to_string());
            Ok(ets
                .iter()
                .map(|&et| Self::state(target, et, observer))
                .collect())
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

    fn earth_j2_scenario() -> Validated<ScenarioSpec> {
        let earth = BodyRegistryKey::new("earth").expect("earth id should be valid");
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth.clone()],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth,
                degree: 2,
            })],
        )
        .expect("J2 scenario should validate")
    }

    fn earth_drag_scenario() -> Validated<ScenarioSpec> {
        let earth = BodyRegistryKey::new("earth").expect("earth id should be valid");
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth.clone()],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: earth,
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("drag scenario should validate")
    }

    fn earth_moon_nbody_scenario(perturbations: Vec<PerturbationSpec>) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::from_static("earth")),
            vec![
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("moon"),
            ],
            perturbations,
        )
        .expect("Earth-Moon n-body scenario should validate")
    }

    fn propagation_spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should validate"),
        )
        .expect("spacecraft should validate")
    }

    fn propagation_state() -> SpacecraftState {
        SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
        )
        .expect("initial state should validate")
    }

    fn finite_burn_spacecraft() -> Spacecraft {
        let propulsion = PropulsionSystem::new(
            vec![FuelTank::new("tank", 25.0).expect("fuel tank should validate")],
            vec![
                ThrusterSpec::new("main", [0.0; 3], [1.0, 0.0, 0.0], 5.0, 220.0)
                    .expect("thruster should validate"),
            ],
            vec![0],
        )
        .expect("propulsion should validate");
        propagation_spacecraft()
            .with_propulsion(propulsion)
            .expect("spacecraft propulsion should validate")
    }

    fn fixed_duration_plan() -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![("main".to_string(), 0.5)],
            trigger: BurnTrigger::Epoch(10.0),
            duration: FiniteBurnDuration::FixedSeconds(5.0),
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: std::sync::Arc::new(
                FixedGuidance::new([1.0, 0.0, 0.0], 0.5).expect("fixed guidance should validate"),
            ),
        })])
        .expect("finite-burn plan should validate")
        .into_inner()
    }

    fn srp_torque() -> TorqueModelConfig {
        TorqueModelConfig::Srp {
            occulting_body: BodyRegistryKey::from_static("earth"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m: [0.3, -0.2, 0.5],
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Conical,
        }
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

    #[test]
    fn completed_run_reuses_the_requested_grid_allocation() {
        let options = options();
        let requested_grid = options.shared_t_eval();
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_components("sat-shared-grid", Vec::new())],
            options,
        )
        .expect("simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();

        let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("simulation should run");

        assert_eq!(run.time_grid_s().as_ptr(), requested_grid.as_ptr());
    }

    fn spacecraft_with_components(
        id: &str,
        components: Vec<SpacecraftComponentSpec>,
    ) -> SimulatedSpacecraft {
        spacecraft_with_dynamics(id, components, LaneDynamicsSpec::scenario())
    }

    fn spacecraft_with_dynamics(
        id: &str,
        components: Vec<SpacecraftComponentSpec>,
        dynamics: LaneDynamicsSpec,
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
            dynamics,
        )
        .expect("simulated spacecraft should validate")
    }

    fn spacecraft(id: &str) -> SimulatedSpacecraft {
        spacecraft_with_components(id, Vec::new())
    }

    fn high_area_drag_spacecraft(id: &str) -> SimulatedSpacecraft {
        let radius_km = 6378.137 + 200.0;
        let physical = PhysicalProperties::new(100.0, 100.0, 2.5, 1.2)
            .expect("drag spacecraft physical properties should validate");
        let spacecraft = Spacecraft::new(physical).expect("drag spacecraft should validate");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [radius_km, 0.0, 0.0],
            [0.0, (EARTH_MU_KM3_S2 / radius_km).sqrt(), 0.0],
        )
        .expect("drag spacecraft state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("drag spacecraft id should validate"),
            spacecraft,
            state,
            Vec::new(),
            LaneDynamicsSpec::scenario(),
        )
        .expect("drag simulated spacecraft should validate")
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
        spacecraft_with_canonical_adcs_at_time_and_attitude(
            id,
            tick_count,
            TimeTag::EphemerisTime(0.0),
            QUAT_IDENTITY,
        )
    }

    fn spacecraft_with_canonical_adcs_at_time(
        id: &str,
        tick_count: usize,
        time: TimeTag,
    ) -> SimulatedSpacecraft {
        spacecraft_with_canonical_adcs_at_time_and_attitude(id, tick_count, time, QUAT_IDENTITY)
    }

    fn spacecraft_with_canonical_adcs_at_time_and_attitude(
        id: &str,
        tick_count: usize,
        time: TimeTag,
        attitude_q_bi: [f64; 4],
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
            time,
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("layout should validate"),
            None,
            None,
            attitude_q_bi,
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
            LaneDynamicsSpec::reference_orbit(circular_reference_orbit()),
        )
        .expect("simulated spacecraft should validate")
    }

    #[test]
    fn component_specs_expose_built_in_clock_requirements() {
        let adcs = SpacecraftComponentSpec::adcs("body-loop", adcs_spacecraft_config(60).into())
            .expect("ADCS component should validate");

        let clock = adcs
            .clock_requirement(12.5)
            .expect("ADCS should declare a control-grid clock requirement");

        assert_eq!(clock.t_start_s(), 12.5);
        assert_eq!(clock.dt_s(), 1.0);
        assert_eq!(clock.tick_count(), 60);
        assert_eq!(clock.t_final_s(), 72.5);
    }

    #[test]
    fn simulation_ids_accept_exact_byte_ceiling_and_reject_plus_one() {
        let exact = "x".repeat(MAX_SIMULATION_ID_BYTES);
        SimulatedObjectId::new(exact.clone())
            .expect("the exact object-id byte ceiling should validate");
        assert!(SimulatedObjectId::new(format!("{exact}x")).is_err());

        SpacecraftComponentSpec::adcs(exact.clone(), adcs_spacecraft_config(1).into())
            .expect("the exact component-id byte ceiling should validate");
        assert!(
            SpacecraftComponentSpec::adcs(format!("{exact}x"), adcs_spacecraft_config(1).into(),)
                .is_err()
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
                SpacecraftComponentSpec::adcs(
                    "adcs",
                    coupled_adcs_spacecraft_config(tick_count).into(),
                )
                .expect("ADCS component should validate"),
            ],
            LaneDynamicsSpec::scenario(),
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
            .adcs_component("adcs")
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
            latest_object_record.provenance().component_id.as_ref(),
            "trajectory"
        );
    }

    #[test]
    fn runtime_canonical_initial_state_is_single_tick_zero_object_and_projection_authority() {
        let rotation_vector = [0.005, -0.007, 0.003];
        let attitude = quat_from_axis_angle(rotation_vector, norm3(rotation_vector))
            .expect("nontrivial initial attitude should build");
        let object = spacecraft_with_canonical_adcs_at_time_and_attitude(
            "sat-canonical-seed",
            60,
            TimeTag::EphemerisTime(0.0),
            attitude,
        );
        let caller_state = object.initial_state().clone();
        let runtime_canonical_state = SpacecraftState::from_state_vector(
            caller_state.time().clone(),
            caller_state.frame().clone(),
            caller_state.state_layout(),
            caller_state.to_state_vector(),
        )
        .expect("prepared runtime canonicalization should remain valid");
        assert_ne!(
            caller_state.to_state_vector(),
            runtime_canonical_state.to_state_vector(),
            "fixture must detect a repeated-canonicalization bit drift"
        );

        let spec = SimulationSpec::new(earth_two_body_scenario(), vec![object], options())
            .expect("simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("runtime-canonical tick-zero state must seed both projections");
        let first_state = &run
            .spacecraft_by_id("sat-canonical-seed")
            .expect("spacecraft result should exist")
            .object_state_samples()[0]
            .state;

        assert_eq!(
            first_state.to_state_vector(),
            runtime_canonical_state.to_state_vector()
        );
    }

    #[test]
    fn simulation_preparation_rejects_nondimensional_adcs_lane_time() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_canonical_adcs_at_time(
                "sat-1",
                60,
                TimeTag::Nondimensional(0.0),
            )],
            options(),
        )
        .expect("structural simulation spec should build before FSW preparation");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let error = Simulation::prepare(spec, Context::new(&spice, &bodies))
            .err()
            .expect("nondimensional time must fail ADCS preparation");

        assert!(error.to_string().contains("Physical Simulation Time"));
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
    fn simulation_shared_body_provider_work_is_not_multiplied_by_lane_count() {
        let body_ids = (0..crate::mission::scenario::MAX_SCENARIO_BODY_IDS)
            .map(|index| {
                BodyRegistryKey::new(format!("body_{index}"))
                    .expect("generated body id should validate")
            })
            .collect::<Vec<_>>();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body_ids[0].clone()),
            body_ids,
            Vec::new(),
        )
        .expect("each lane should fit the body-sample work ceiling");

        SimulationSpec::new(
            scenario,
            vec![spacecraft("sat-1"), spacecraft("sat-2")],
            options(),
        )
        .expect("one run-scoped provider world must be charged once across all lanes");
    }

    #[test]
    fn simulation_force_stage_work_accepts_exact_limit_and_rejects_limit_plus_one() {
        let earth = BodyRegistryKey::new("earth").expect("earth id should validate");
        let perturbations = std::iter::repeat_with(|| {
            PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth.clone(),
                degree: 2,
            })
        })
        .take(crate::mission::scenario::MAX_SCENARIO_FORCE_TERMS - 1)
        .collect();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth],
            perturbations,
        )
        .expect("exact force-term ceiling should build");
        let spec_for_steps = |max_steps| {
            let options = PropagationOptions::new(
                vec![0.0, 1.0],
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-9,
                    atol: 1.0e-9,
                    max_step: 1.0,
                    min_step: 1.0e-12,
                    max_steps,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )?;
            SimulationSpec::new(
                scenario.clone(),
                vec![spacecraft("sat-1"), spacecraft("sat-2")],
                options,
            )
        };
        let exact_steps = crate::mission::scenario::MAX_SCENARIO_FORCE_STAGE_WORK
            / crate::mission::scenario::MAX_SCENARIO_FORCE_TERMS
            / 16
            / 2;

        spec_for_steps(exact_steps).expect("exact aggregate force-stage ceiling should validate");
        let error = spec_for_steps(exact_steps + 1)
            .err()
            .expect("aggregate force-stage limit + 1 must fail at simulation preflight");
        assert!(
            error.to_string().contains("force-stage work"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn default_integrator_budget_accepts_ordinary_thousand_point_run() {
        let options = PropagationOptions::new(
            (0..1_000).map(f64::from).collect(),
            IntegratorConfig::default(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("default integrator options should validate");

        SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1")],
            options,
        )
        .expect("the public default must fit unified run resource budgets");
    }

    #[test]
    fn simulation_spec_rejects_runtime_accepted_step_sampling() {
        let error = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1")],
            options().with_output_sampling(OutputSampling::RuntimeAcceptedSteps),
        )
        .expect_err("the shared run schedule requires requested-grid sampling");

        assert_eq!(
            error.to_string(),
            "validation: unified simulation requires OutputSampling::RequestedGrid; RuntimeAcceptedSteps cannot define the shared run schedule",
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

        assert_eq!(run.schema_version(), SIMULATION_RUN_SCHEMA_VERSION);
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
        assert_eq!(
            sat_1
                .object_state_layout()
                .expect("completed lane should expose its state layout"),
            ObjectStateLayoutDescriptor {
                name: "translational6",
                dim: 6,
                position_offset: Some(0),
                velocity_offset: Some(3),
                mass_index: None,
                quat_offset: None,
                omega_offset: None,
                wheel_offset: None,
                gimbal_offset: None,
                wheel_count: 0,
                gimbal_count: 0,
            },
        );
    }

    #[test]
    fn hamiltonian_layout_does_not_advertise_translational_offsets() {
        let descriptor = ObjectStateLayoutDescriptor::from_layout(StateLayout::Hamiltonian6, 6);

        assert_eq!(
            (descriptor.position_offset(), descriptor.velocity_offset()),
            (None, None)
        );
    }

    #[test]
    fn pure_two_body_simulation_needs_no_backend_capability_or_invocation() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1")],
            options(),
        )
        .expect("simulation spec should validate");
        let calls = AtomicUsize::new(0);
        let spice = CountingNoneSpice { calls: &calls };
        let bodies = BodyRegistry::default_solar_system();

        let run = Simulation::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("pure two-body simulation should remain analytic");

        assert_eq!(run.time_grid_s(), &[0.0, 60.0]);
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn drag_simulation_with_short_output_segments_stays_within_provider_horizon() {
        const END: f64 = 600.0;
        const POINTS: usize = 80;
        let time_grid = (0..POINTS)
            .map(|index| END * index as f64 / (POINTS - 1) as f64)
            .collect::<Vec<_>>();
        let options = PropagationOptions::new(
            time_grid.clone(),
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 8,
                rtol: 1.0e-10,
                atol: 1.0e-10,
                max_step: 30.0,
                min_step: 1.0e-12,
                max_steps: 100_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("drag propagation options should validate");
        let spec = SimulationSpec::new(
            earth_drag_scenario(),
            vec![high_area_drag_spacecraft("drag-sat")],
            options,
        )
        .expect("drag simulation should validate");
        let spice = CountingEphemerisSpice::default();
        let bodies = BodyRegistry::default_solar_system();

        let run = Simulation::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("integrator probes must remain inside prepared drag-provider coverage");

        assert_eq!(run.time_grid_s(), time_grid.as_slice());
    }

    #[test]
    fn zonal_simulation_requires_frame_transform_capability_before_execution() {
        let spec = SimulationSpec::new(earth_j2_scenario(), vec![spacecraft("sat-1")], options())
            .expect("simulation spec should validate");
        let calls = AtomicUsize::new(0);
        let spice = CountingNoneSpice { calls: &calls };
        let bodies = BodyRegistry::default_solar_system();

        let prepared = Simulation::prepare(spec.clone(), Context::new(&spice, &bodies))
            .expect("preparation must remain provider-execution-free");
        assert_eq!(prepared.spacecraft_count(), 1);
        assert_eq!(calls.load(Ordering::SeqCst), 0);

        let validation_error = Simulation::validate(spec.clone(), Context::new(&spice, &bodies))
            .expect_err("zonal validation must require SPICE rotation authority");
        assert!(
            validation_error
                .to_string()
                .contains("frame-transform capability")
        );
        let execution_error = Simulation::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect_err("zonal execution must fail before using an unavailable rotation provider");
        assert!(
            execution_error
                .to_string()
                .contains("frame-transform capability")
        );
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn executable_validation_resolves_required_runtime_providers() {
        let spec = SimulationSpec::new(
            earth_moon_nbody_scenario(Vec::new()),
            vec![spacecraft("sat-1")],
            options(),
        )
        .expect("simulation spec should validate");
        let calls = AtomicUsize::new(0);
        let spice = CountingNoneSpice { calls: &calls };
        let bodies = BodyRegistry::default_solar_system();

        Simulation::prepare(spec.clone(), Context::new(&spice, &bodies))
            .expect("structural preparation must remain provider-resolution-free");
        let error = Simulation::validate(spec, Context::new(&spice, &bodies))
            .expect_err("executable validation must reject unavailable ephemeris providers");

        assert!(error.to_string().contains("ephemeris states"));
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn mixed_nbody_and_detached_finite_burn_requests_keep_their_model_families() {
        let scenario = earth_moon_nbody_scenario(Vec::new());
        let spice = CountingEphemerisSpice::default();
        let bodies = BodyRegistry::default_solar_system();
        let context = Context::new(&spice, &bodies);

        let full_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario.clone(),
            propagation_spacecraft(),
            propagation_state(),
            options(),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed request should build");
        let detached_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario.clone(),
            finite_burn_spacecraft(),
            propagation_state(),
            options(),
            fixed_duration_plan(),
        )
        .expect("detached finite-burn request should build")
        .with_base_model_override(ModelSpec::TwoBody {
            mu: GravitationalParameterKm3S2::new(EARTH_MU_KM3_S2)
                .expect("Earth mu should validate"),
        });
        let full_request =
            Validatable::validate(full_request).expect("scenario-backed request should validate");
        let detached_request = Validatable::validate(detached_request)
            .expect("detached finite-burn request should validate");

        let full_environment = SharedPropagationContext::from_scenario_with_requirements(
            scenario.as_ref(),
            &[0.0, 60.0],
            context,
            &EnvironmentResolutionRequirements::default(),
        )
        .expect("n-body force world should resolve once");
        let providers = full_environment.environment_arc();
        let full = PropagationService::prepare_validated_with_execution_environment(
            full_request,
            Some(full_environment),
            Some(providers),
        )
        .expect("scenario request should accept the n-body force world");
        let detached = PropagationService::prepare_validated_with_execution_environment(
            detached_request,
            None,
            None,
        )
        .expect("detached two-body finite burn must not inherit the n-body force world");

        let full = PropagationService::run(full).expect("n-body request should run");
        let detached =
            PropagationService::run(detached).expect("detached finite-burn request should run");
        let detached_outcome = &detached
            .maneuver_report
            .expect("finite burn should emit a maneuver report")
            .outcomes[0];

        assert_eq!(full.trajectory.times(), &[0.0, 60.0]);
        assert_eq!(
            detached_outcome.status,
            crate::dynamics::propagation::ManeuverOutcomeStatus::Executed
        );
        assert_eq!(
            spice.batch_call_count(),
            1,
            "only the n-body force world should sample the Moon"
        );
    }

    #[test]
    fn provider_only_indexed_event_is_canonicalized_and_executes_symbolically() {
        let scenario = earth_moon_nbody_scenario(Vec::new());
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::ClosestApproach {
                        body: EventBodyRef::Index(1),
                    },
                    occurrence: 1,
                    window: Some([0.0, 60.0]),
                    offset: 0.0,
                },
                [0.0, 0.001, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("indexed event plan should validate")
        .into_inner();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            propagation_spacecraft(),
            propagation_state(),
            options(),
            plan,
        )
        .expect("indexed request should canonicalize")
        .with_base_model_override(ModelSpec::TwoBody {
            mu: GravitationalParameterKm3S2::new(EARTH_MU_KM3_S2)
                .expect("Earth mu should validate"),
        });
        let ManeuverCommand::Impulsive(burn) = &request.maneuver_plan().commands()[0] else {
            panic!("expected impulsive burn")
        };
        let BurnTrigger::Event(trigger) = &burn.trigger else {
            panic!("expected event trigger")
        };
        assert_eq!(
            trigger.condition,
            EventCondition::ClosestApproach {
                body: EventBodyRef::Name(BodyRegistryKey::from_static("moon")),
            }
        );

        let spice = CountingEphemerisSpice::default();
        let bodies = BodyRegistry::default_solar_system();
        let prepared =
            PropagationService::prepare_with_context(request, Context::new(&spice, &bodies))
                .expect("provider-only symbolic event should prepare");
        let response =
            PropagationService::run(prepared).expect("provider-only symbolic event should run");

        assert_eq!(response.trajectory.times(), &[0.0, 60.0]);
        assert_eq!(spice.batch_targets(), ["301".to_string()]);
    }

    #[test]
    fn mixed_nbody_snapshot_and_detached_srp_torque_share_external_sun_provider() {
        let full_lane = spacecraft("full-nbody");
        let detached_lane = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("detached-srp").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2).with_torques(vec![srp_torque()]),
        )
        .expect("detached SRP-torque lane should validate");
        let spec = SimulationSpec::new(
            earth_moon_nbody_scenario(Vec::new()),
            vec![full_lane, detached_lane],
            options(),
        )
        .expect("mixed simulation should validate");
        let spice = CountingEphemerisSpice::default();
        let bodies = BodyRegistry::default_solar_system();

        let run = Simulation::run(spec, Context::new(&spice, &bodies), Some(2))
            .expect("mixed n-body and detached-provider simulation should run");
        let mut targets = spice.batch_targets();
        targets.sort();

        assert!(
            ["full-nbody", "detached-srp"].into_iter().all(|id| run
                .spacecraft_by_id(id)
                .and_then(SpacecraftRun::trajectory)
                .is_some()),
            "both force-model families should publish trajectories"
        );
        assert_eq!(
            targets,
            ["10".to_string(), "301".to_string()],
            "Moon belongs to the n-body snapshot while external Sun is sampled only as a provider"
        );
    }

    #[test]
    fn same_scenario_lanes_share_exactly_one_provider_sampling_pass() {
        let spec = SimulationSpec::new(
            earth_moon_nbody_scenario(Vec::new()),
            vec![spacecraft("sat-1"), spacecraft("sat-2")],
            options(),
        )
        .expect("two-lane n-body simulation should validate");
        let spice = CountingEphemerisSpice::default();
        let bodies = BodyRegistry::default_solar_system();

        Simulation::run(spec, Context::new(&spice, &bodies), Some(2))
            .expect("two lanes should execute from one run-scoped snapshot");

        assert_eq!(
            spice.batch_call_count(),
            1,
            "the Moon ephemeris must be sampled once for the run, not once per lane"
        );
    }

    #[test]
    fn reference_orbit_only_run_skips_unavailable_provider_heavy_scenario() {
        let earth = BodyRegistryKey::from_static("earth");
        let scenario = earth_moon_nbody_scenario(vec![
            PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth.clone(),
                degree: 2,
            }),
            PerturbationSpec::Srp(SrpPerturbationDecl {
                body: earth,
                eclipse_model: EclipseModel::Conical,
            }),
        ]);
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("layout should validate"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.0; 3],
            Vec::new(),
        )
        .expect("attitude-only state should validate");
        let lane = SimulatedSpacecraft::from_dynamics(
            SimulatedObjectId::new("reference-only").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            state,
            LaneDynamicsSpec::reference_orbit(circular_reference_orbit()),
        )
        .expect("reference-orbit lane should validate");
        let spec = SimulationSpec::new(scenario, vec![lane], options())
            .expect("reference-only simulation should validate");
        let calls = AtomicUsize::new(0);
        let spice = CountingNoneSpice { calls: &calls };
        let bodies = BodyRegistry::default_solar_system();

        Simulation::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("detached reference orbit should not resolve the unused scenario world");

        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    // ── Input time-axis normalization (FROZEN rule: propagation/time_axis.rs) ──

    fn anchored_two_body_scenario(epoch_et: f64) -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(epoch_et),
            Some(BodyRegistryKey::new("earth").expect("earth id should be valid")),
            vec![BodyRegistryKey::new("earth").expect("earth id should be valid")],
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
            Vec::new(),
            LaneDynamicsSpec::scenario().with_maneuver_plan(plan),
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

        assert_eq!(spec.options().t_eval.as_ref(), &[0.0, 30.0, 60.0]);
        let burn_epoch = spec.spacecraft()[0]
            .dynamics()
            .maneuver_plan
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

        assert_eq!(spec.options().t_eval.as_ref(), &[0.0, 30.0, 60.0]);
        let burn_epoch = spec.spacecraft()[0]
            .dynamics()
            .maneuver_plan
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
        let default_run = SimulationKernel::run(spec.clone(), ctx.clone(), None)
            .expect("default scheduler should run");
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
            object_records[0].provenance().component_id.as_ref(),
            "trajectory"
        );
        assert_eq!(
            object_records[0].provenance().phase,
            SimulationPhase::Environment
        );
        assert_eq!(object_records[0].provenance().tick_index, None);
        assert_eq!(object_records[0].provenance().stage, WriteStage::KernelSeed);
        assert_eq!(object_records[0].provenance().time_s, Some(0.0));
        let final_object_state = object_records[1]
            .payload::<ObjectStateSample>()
            .expect("final object state should carry an ObjectStateSample payload");
        assert_eq!(final_object_state.sample_index, 1);
        assert_eq!(final_object_state.time_s, 60.0);
        assert_eq!(
            object_records[1].provenance().component_id.as_ref(),
            "trajectory"
        );
        assert_eq!(object_records[1].provenance().stage, WriteStage::Finalize);
        assert_eq!(object_records[1].provenance().time_s, Some(60.0));
        assert_eq!(sat.object_state_samples().len(), 2);
        assert_eq!(
            sat.latest_object_state()
                .expect("latest object state should be present")
                .time(),
            final_object_state.state.time()
        );

        assert!(
            sat.state()
                .history(&StateKey::trajectory_sample())
                .is_none(),
            "trajectory sample payloads are latest-only projections"
        );
        let final_sample = sat
            .state()
            .latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
            .expect("latest trajectory projection should remain readable");
        assert_eq!(final_sample.sample_index, 1);
        assert_eq!(final_sample.time_s, 60.0);
        let transient_records = sat.state_record_index().collect::<Vec<_>>();
        let trajectory_sample_records = transient_records
            .iter()
            .filter(|record| {
                record.channel() == StateChannel::Trajectory && record.quantity() == "sample"
            })
            .collect::<Vec<_>>();
        assert_eq!(trajectory_sample_records.len(), 2);
        assert_eq!(
            trajectory_sample_records[0].provenance().tick_index,
            Some(0)
        );
        assert_eq!(
            trajectory_sample_records[1].provenance().stage,
            WriteStage::Finalize
        );
        assert!(
            sat.state()
                .history(&StateKey::trajectory_interval())
                .is_none(),
            "dense interval payloads are latest-only projections"
        );
        let interval = sat
            .state()
            .latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
            .expect("latest dense interval should remain readable");
        assert_eq!(interval.interval_index, 0);
        assert_eq!(interval.start_time_s, 0.0);
        assert_eq!(interval.end_time_s, 60.0);
        assert!(interval.trajectory.n_points() >= 2);
        let interval_records = transient_records
            .iter()
            .filter(|record| record.quantity() == "interval")
            .collect::<Vec<_>>();
        assert_eq!(interval_records.len(), 1);
        assert_eq!(interval_records[0].provenance().stage, WriteStage::Finalize);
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
            adcs_output.as_adcs().is_some(),
            "ADCS component output should carry an AOCS payload, got {}",
            adcs_output.payload_type_name()
        );
        let adcs_output_key =
            StateKey::for_component(StateChannel::Attitude, "adcs", "component_output");
        let adcs_output_record = sat_1
            .state()
            .latest(&adcs_output_key)
            .expect("ADCS output should be stored under the generic component output key");
        let stored_adcs_output = adcs_output_record
            .component_output()
            .expect("component output record should carry a closed ComponentOutput");
        assert_eq!(stored_adcs_output.component_id(), "adcs");
        assert!(stored_adcs_output.as_adcs().is_some());
        let latest_shared = adcs_output_record
            .component_output_shared()
            .expect("latest record should share the immutable component output");
        let history_shared = sat_1
            .state()
            .history(&adcs_output_key)
            .and_then(|records| records.first())
            .and_then(StateRecord::component_output_shared)
            .expect("retained history should share the immutable component output");
        let typed_shared = sat_1
            .component_shared("adcs")
            .expect("typed consumers should clone only the component-output Arc");
        assert!(Arc::ptr_eq(&latest_shared, &history_shared));
        assert!(Arc::ptr_eq(&latest_shared, &typed_shared));
        let adcs_via_generic = sat_1
            .adcs_component("adcs")
            .expect("ADCS output should be available through generic component payload lookup");
        assert!(sat_1.adcs_component("missing").is_none());
        assert_eq!(adcs_via_generic.telemetry.len(), 61);
        assert_eq!(adcs_via_generic.nav.times_s.len(), 60);
        assert!(
            sat_1
                .state()
                .history(&StateKey::trajectory_sample())
                .is_none()
        );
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
            latest_object_record.provenance().component_id.as_ref(),
            "trajectory"
        );
        let final_sample = sat_1
            .state()
            .latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
            .expect("latest trajectory projection should be retained");
        assert_eq!(final_sample.sample_index, 60);
        assert_eq!(final_sample.time_s, 60.0);
        let record_index = sat_1.state_record_index().collect::<Vec<_>>();
        let object_records = record_index
            .iter()
            .filter(|record| record.quantity() == "object_state")
            .collect::<Vec<_>>();
        assert_eq!(object_records.len(), object_state_samples.len());
        for (record, sample) in object_records.iter().zip(&object_state_samples) {
            assert_eq!(
                record.provenance().time_s.map(f64::to_bits),
                Some(sample.time_s.to_bits()),
                "command-free lookahead provenance must carry the logical sample epoch"
            );
        }
        let trajectory_records = record_index
            .iter()
            .filter(|record| record.quantity() == "sample")
            .collect::<Vec<_>>();
        assert_eq!(trajectory_records.len(), 61);
        for (record, sample) in trajectory_records.iter().zip(&object_state_samples) {
            assert_eq!(
                record.provenance().time_s.map(f64::to_bits),
                Some(sample.time_s.to_bits()),
                "trajectory projection provenance must match its authoritative sample epoch"
            );
        }
        assert_eq!(trajectory_records[59].provenance().tick_index, Some(58));
        assert_eq!(trajectory_records[60].provenance().tick_index, Some(59));

        assert!(
            sat_1
                .state()
                .history(&StateKey::trajectory_interval())
                .is_none()
        );
        let final_interval = sat_1
            .state()
            .latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
            .expect("latest interval projection should be retained");
        assert_eq!(final_interval.interval_index, 59);
        assert_eq!(final_interval.start_time_s, 59.0);
        assert_eq!(final_interval.end_time_s, 60.0);
        let interval_records = record_index
            .iter()
            .filter(|record| record.quantity() == "interval")
            .collect::<Vec<_>>();
        assert_eq!(interval_records.len(), 60);
        assert_eq!(interval_records[59].provenance().tick_index, Some(59));
        assert_eq!(interval_records[59].provenance().stage, WriteStage::Tick);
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
            .adcs_component("adcs")
            .expect("sat-adcs-only should include ADCS output");
        assert_eq!(adcs.telemetry.len(), 61);
        assert_eq!(adcs.nav.times_s.len(), 60);
    }

    #[test]
    fn simulation_service_executes_per_spacecraft_maneuver_plan() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft_with_dynamics(
                "sat-burn",
                Vec::new(),
                LaneDynamicsSpec::scenario().with_maneuver_plan(maneuver_plan()),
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
            latest.provenance().component_id.as_ref(),
            "trajectory",
            "the synthesized dynamics component id is frozen to 'trajectory'"
        );
    }

    #[test]
    fn new_accepts_component_free_lane_with_required_dynamics() {
        let object = SimulatedSpacecraft::new(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            Vec::new(),
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
        )
        .expect("component-free lane with dynamics should validate");
        assert!(object.components().is_empty());
        assert!(matches!(
            object.dynamics().model,
            LaneDynamicsModel::TwoBody { .. }
        ));
    }

    #[test]
    fn dynamics_reserves_synthesized_trajectory_component_id() {
        let component =
            SpacecraftComponentSpec::adcs("trajectory", coupled_adcs_spacecraft_config(60).into())
                .expect("ADCS component should validate");
        let err = SimulatedSpacecraft::new(
            SimulatedObjectId::new("dyn").expect("id should validate"),
            coupled_rigid_body_spacecraft(),
            coupled_rigid_body_state(),
            vec![component],
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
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
        let interval_records = sat
            .state_record_index()
            .into_iter()
            .filter(|record| record.quantity() == "interval")
            .collect::<Vec<_>>();
        assert_eq!(
            interval_records.len(),
            60,
            "command-free control-grid lane emits one interval per tick"
        );
        assert!(
            sat.state()
                .history(&StateKey::trajectory_interval())
                .is_none()
        );
        let latest = sat
            .state()
            .latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
            .expect("latest interval remains available without retaining its history");
        assert_eq!(latest.start_time_s, 59.0);
        assert_eq!(latest.end_time_s, 60.0);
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
            LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
        )
        .expect("spacecraft with two-body dynamics should validate");
        let spec = SimulationSpec::new(earth_two_body_scenario(), vec![object], options())
            .expect("simulation spec should validate");
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let run = SimulationKernel::run(spec, Context::new(&spice, &bodies), Some(1))
            .expect("sub-cadence dynamics lane should run");
        let sat = run
            .spacecraft_by_id("dyn-gyro")
            .expect("dyn-gyro result should be present");
        let interval = sat
            .state()
            .latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
            .expect("lane should publish a latest trajectory interval");
        // The gyro's 4 Hz sample rate declares interior multiplicity 4, so each
        // [t_k, t_{k+1}] interval must contain the interior grid t_k + j*dt/4.
        let times = interval.trajectory.times();
        for target in [59.25_f64, 59.5, 59.75] {
            assert!(
                times.iter().any(|t| (t - target).abs() <= 1.0e-9),
                "interval times {times:?} must contain interior grid point {target}"
            );
        }
    }

    #[test]
    fn simulation_spec_rejects_sensor_amplified_retention_before_compilation() {
        let tick_count = 250_000;
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let attitude = AttitudeSubsystem::new(adcs_mass_properties())
            .with_reaction_wheels(adcs_reaction_wheels())
            .expect("attitude subsystem should validate")
            .with_gyros(vec![
                GyroSpec::new("gyro", 100.0, 0.0, 0.0, 0.0, None)
                    .expect("maximum supported gyro multiplicity should validate"),
            ])
            .expect("gyro suite should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should validate")
            .with_attitude(attitude)
            .expect("spacecraft attitude should validate");
        let make_lane = |id: &str| {
            SimulatedSpacecraft::new(
                SimulatedObjectId::new(id).expect("id should validate"),
                spacecraft.clone(),
                coupled_rigid_body_state(),
                vec![
                    SpacecraftComponentSpec::adcs(
                        "adcs",
                        coupled_adcs_spacecraft_config(tick_count).into(),
                    )
                    .expect("ADCS component should validate"),
                ],
                LaneDynamicsSpec::two_body(EARTH_MU_KM3_S2),
            )
            .expect("spacecraft lane should validate")
        };
        let options = PropagationOptions::new(
            vec![0.0, tick_count as f64],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 8,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 60.0,
                min_step: 1.0e-6,
                // This fixture isolates aggregate sub-cadence retention. One
                // adaptive step per kernel segment keeps the independent
                // scenario force-stage budget below its ceiling.
                max_steps: 1,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("two-point output grid should validate");

        let error = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![make_lane("sat-a"), make_lane("sat-b")],
            options,
        )
        .expect_err("sensor-amplified retained output must be preflighted");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work"),
            "unexpected error: {error}"
        );
    }
}
