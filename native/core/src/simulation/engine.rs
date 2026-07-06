//! Simulation engine and lane scheduler.
//!
//! The engine owns the shared clock and the object-lane execution model. Domain
//! components plug into lanes and write their outputs into the lane state store;
//! the public [`SimulationRun`](super::SimulationRun) is assembled from those
//! stores after all lanes complete.

use std::{collections::BTreeMap, sync::Arc, time::Instant};

use rayon::prelude::*;

use super::{
    AdcsComponentConfig, ComponentClockRequirement, ComponentObjectStateRole, RpoComponentConfig,
    SimulatedObjectId, SimulationRun, SimulationSpec, SpacecraftComponentBlueprint,
    SpacecraftComponentSpec, SpacecraftRun, TrajectoryComponentConfig,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, CrossObjectStateRead,
        ObjectStateSample, ObjectStateSnapshot, ObjectStateStore, SimulationComponent,
        SimulationPhase, SimulationStateSnapshot, SimulationTick, SimulationTickContext,
        StateChannel, StateReadTiming, StateUnitOfWork,
    },
};
use crate::{
    adcs::simulation::{AocsComponentCompiler, AocsLaneRuntime},
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec},
        maneuvers::types::ManeuverPlan,
        propagation::{
            PropagationLaneRuntime, PropagationOptions, PropagationRequest, PropagationService,
            PropagationTickSample,
        },
        rpo::{
            RpoTargetAttitudeConfig, TargetAttitudeSource, TrajectoryTargetEphemeris,
            simulation::{RpoComponentCompiler, RpoLaneRuntime},
        },
    },
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{DockingPort, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        state_layout::StateLayout,
        validation::{Validatable, Validated},
    },
};

const CLOCK_ENDPOINT_TOL_S: f64 = 1.0e-9;

/// Canonical observable time grid for one simulation run.
#[derive(Debug, Clone)]
pub struct SimulationClock {
    samples_s: Arc<[f64]>,
    control_dt_s: Option<f64>,
    control_tick_count: usize,
}

impl SimulationClock {
    /// Build a clock from the validated shared propagation options.
    pub fn from_options(options: &PropagationOptions) -> LeibnizResult<Self> {
        Self::from_options_and_spacecraft(options, &[])
    }

    /// Build a clock from propagation output samples plus every tick-driven
    /// component declared by the modeled spacecraft.
    pub fn from_options_and_spacecraft(
        options: &PropagationOptions,
        spacecraft: &[super::SimulatedSpacecraft],
    ) -> LeibnizResult<Self> {
        crate::dynamics::propagation::validate_t_eval(&options.t_eval)?;
        let samples_s: Arc<[f64]> = Arc::from(options.t_eval.clone().into_boxed_slice());
        let mut control_grid: Option<ComponentClockRequirement> = None;
        for object in spacecraft {
            for component in object.components() {
                if let Some(requirement) = component.clock_requirement(samples_s[0]) {
                    record_component_clock(
                        &mut control_grid,
                        component.id(),
                        requirement,
                        &samples_s,
                    )?;
                }
            }
        }
        let (control_dt_s, control_tick_count) = match control_grid {
            Some(grid) => {
                validate_output_samples_on_control_grid(&samples_s, grid)?;
                (Some(grid.dt_s()), grid.tick_count())
            }
            None => (None, 0),
        };
        Ok(Self {
            samples_s,
            control_dt_s,
            control_tick_count,
        })
    }

    /// Shared output/sample grid in seconds.
    pub fn samples_s(&self) -> &[f64] {
        &self.samples_s
    }

    /// First sample time in seconds.
    pub fn t_start_s(&self) -> f64 {
        self.samples_s[0]
    }

    /// Last sample time in seconds.
    pub fn t_end_s(&self) -> f64 {
        self.samples_s[self.samples_s.len() - 1]
    }

    /// Number of intervals between output samples.
    pub fn interval_count(&self) -> usize {
        self.samples_s.len().saturating_sub(1)
    }

    /// Shared control tick count for executable components.
    pub fn control_tick_count(&self) -> usize {
        self.control_tick_count
    }

    /// Shared control tick length, when a control-grid component exists.
    pub fn control_dt_s(&self) -> Option<f64> {
        self.control_dt_s
    }

    /// Number of kernel ticks used to drive lane components.
    pub fn execution_tick_count(&self) -> usize {
        match self.control_dt_s {
            Some(_) => self.control_tick_count,
            None => self.interval_count(),
        }
    }

    /// Kernel tick start time in seconds.
    pub fn tick_time_s(&self, index: usize) -> LeibnizResult<f64> {
        if index >= self.execution_tick_count() {
            return Err(LeibnizError::validation(format!(
                "simulation clock tick index {index} is out of range for {} execution ticks",
                self.execution_tick_count()
            )));
        }
        Ok(match self.control_dt_s {
            Some(dt_s) => self.t_start_s() + index as f64 * dt_s,
            None => self.samples_s[index],
        })
    }

    fn require_component_grid(
        &self,
        component: &str,
        requirement: ComponentClockRequirement,
    ) -> LeibnizResult<()> {
        let Some(clock_dt_s) = self.control_dt_s else {
            return Err(LeibnizError::validation(format!(
                "{component} component cannot attach to a simulation clock without a control grid",
            )));
        };
        let t_start_s = requirement.t_start_s();
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let t_final_s = requirement.t_final_s();
        if (t_start_s - self.t_start_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (t_final_s - self.t_end_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (control_dt_s - clock_dt_s).abs() <= CLOCK_ENDPOINT_TOL_S
            && tick_count == self.control_tick_count
        {
            return Ok(());
        }

        Err(LeibnizError::validation(format!(
            "{component} component grid [start={t_start_s}, dt={control_dt_s}, ticks={tick_count}, end={t_final_s}] must match simulation control grid [start={}, dt={}, ticks={}, end={}]",
            self.t_start_s(),
            clock_dt_s,
            self.control_tick_count,
            self.t_end_s()
        )))
    }
}

fn record_component_clock(
    clock: &mut Option<ComponentClockRequirement>,
    component: &str,
    requirement: ComponentClockRequirement,
    samples_s: &[f64],
) -> LeibnizResult<()> {
    let t_start_s = requirement.t_start_s();
    let t_final_s = requirement.t_final_s();
    let output_start_s = samples_s[0];
    let output_end_s = samples_s[samples_s.len() - 1];
    if (t_start_s - output_start_s).abs() > CLOCK_ENDPOINT_TOL_S
        || (t_final_s - output_end_s).abs() > CLOCK_ENDPOINT_TOL_S
    {
        return Err(LeibnizError::validation(format!(
            "{component} component span [{t_start_s}, {t_final_s}] s must match simulation clock span [{output_start_s}, {output_end_s}] s",
        )));
    }

    let candidate = requirement;
    match clock {
        Some(existing)
            if (existing.t_start_s() - candidate.t_start_s()).abs() > CLOCK_ENDPOINT_TOL_S
                || (existing.dt_s() - candidate.dt_s()).abs() > CLOCK_ENDPOINT_TOL_S
                || existing.tick_count() != candidate.tick_count() =>
        {
            Err(LeibnizError::validation(format!(
                "{component} component grid [start={}, dt={}, ticks={}] must match simulation control grid [start={}, dt={}, ticks={}]",
                candidate.t_start_s(),
                candidate.dt_s(),
                candidate.tick_count(),
                existing.t_start_s(),
                existing.dt_s(),
                existing.tick_count()
            )))
        }
        Some(_) => Ok(()),
        None => {
            *clock = Some(candidate);
            Ok(())
        }
    }
}

fn validate_output_samples_on_control_grid(
    samples_s: &[f64],
    control: ComponentClockRequirement,
) -> LeibnizResult<()> {
    for &sample_s in samples_s {
        let tick = (sample_s - control.t_start_s()) / control.dt_s();
        let nearest = tick.round();
        if nearest < 0.0
            || nearest > control.tick_count() as f64
            || (tick - nearest).abs() > CLOCK_ENDPOINT_TOL_S
        {
            return Err(LeibnizError::validation(format!(
                "simulation output sample {sample_s} s must land on the shared control grid dt={} s",
                control.dt_s()
            )));
        }
    }
    Ok(())
}

struct TrajectoryComponent {
    contract: ComponentContract,
    runtime: Option<PropagationLaneRuntime>,
    control_dt_s: Option<f64>,
    command_bindings: TrajectoryCommandBindings,
}

#[derive(Debug, Clone, Default)]
struct TrajectoryCommandBindings {
    actuator_source: Option<String>,
    translational_source: Option<String>,
}

impl TrajectoryCommandBindings {
    fn has_live_inputs(&self) -> bool {
        self.actuator_source.is_some() || self.translational_source.is_some()
    }
}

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

impl TrajectoryComponent {
    fn prepare(
        component_id: String,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        maneuver_plan: ManeuverPlan,
        clock: &SimulationClock,
        command_bindings: TrajectoryCommandBindings,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let rigid_body = trajectory_rigid_body_spec(&spacecraft, &initial_state)?;
        let mut request =
            PropagationRequest::new_shared(spacecraft, initial_state, scenario, options)?;
        if let Some(rigid_body) = rigid_body {
            request = request.with_rigid_body(rigid_body);
        }
        let request = request.with_plan(maneuver_plan);
        let prepared = PropagationService::prepare_with_context(request, ctx)?;
        let runtime = PropagationLaneRuntime::new(prepared);
        let cadence = match clock.control_dt_s() {
            Some(dt_s) => ComponentCadence::ControlTick {
                dt_s,
                tick_count: clock.control_tick_count(),
            },
            None => ComponentCadence::OutputSample,
        };
        let has_live_inputs = command_bindings.has_live_inputs();
        let phase = if has_live_inputs {
            SimulationPhase::Actuation
        } else {
            SimulationPhase::Trajectory
        };
        let reads = if has_live_inputs {
            vec![StateChannel::Actuation]
        } else {
            Vec::new()
        };
        let mut contract = ComponentContract::new(
            component_id,
            ComponentKind::Trajectory,
            phase,
            cadence,
            reads,
            vec![
                StateChannel::ObjectState,
                StateChannel::Trajectory,
                StateChannel::Maneuver,
                StateChannel::Events,
                StateChannel::Diagnostics,
            ],
        );
        if has_live_inputs {
            contract = contract.with_same_tick_reads(vec![StateChannel::Actuation]);
        }
        Ok(Self {
            contract,
            runtime: Some(runtime),
            control_dt_s: clock.control_dt_s(),
            command_bindings,
        })
    }
}

fn trajectory_rigid_body_spec(
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
) -> LeibnizResult<Option<RigidBodySpec>> {
    let StateLayout::RigidBody(layout) = initial_state.state_layout() else {
        return Ok(None);
    };
    if !layout.coupled() {
        return Err(LeibnizError::validation(
            "trajectory components require coupled rigid-body initial states; \
             attitude-only rigid-body states do not carry translational dynamics",
        ));
    }
    let attitude = spacecraft.attitude().ok_or_else(|| {
        LeibnizError::validation(
            "trajectory rigid-body propagation requires spacecraft.attitude \
             mass properties and actuator hardware",
        )
    })?;
    if !attitude.magnetorquers().is_empty() {
        return Err(LeibnizError::validation(
            "trajectory rigid-body propagation with magnetorquers requires a magnetic-field \
             model, which is not yet part of trajectory component config",
        ));
    }

    Ok(Some(RigidBodySpec {
        mass_properties: attitude.mass_properties().clone(),
        layout,
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels: attitude.reaction_wheels().to_vec(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            cmgs: attitude.cmgs().to_vec(),
            rcs: spacecraft.propulsion().cloned(),
        }),
    }))
}

impl SimulationComponent for TrajectoryComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was executed after it was finalized")
        })?;
        let tick = context.tick();
        if let Some(sample) = runtime.advance_to(tick.time_s)? {
            stage_trajectory_sample(context.local_state(), writes, sample);
        }
        if let Some(dt_s) = self.control_dt_s {
            if let Some(source) = &self.command_bindings.actuator_source {
                let command = context
                    .local_state()
                    .latest_actuator_command_sample(source)
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "trajectory component '{}' requires actuator command sample from '{}' at tick {} (t={} s)",
                            self.contract.id(),
                            source,
                            tick.index,
                            tick.time_s
                        ))
                    })?;
                if (command.time_s - tick.time_s).abs() > CLOCK_ENDPOINT_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "trajectory component '{}' actuator command from '{}' is stale at tick {}: command time {} s, tick time {} s",
                        self.contract.id(),
                        source,
                        tick.index,
                        command.time_s,
                        tick.time_s
                    )));
                }
                runtime.set_held_attitude_commands(command.commands.clone())?;
            }
            if let Some(source) = &self.command_bindings.translational_source {
                let command = context
                    .local_state()
                    .latest_translational_command_sample(source)
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "trajectory component '{}' requires translational command sample from '{}' at tick {} (t={} s)",
                            self.contract.id(),
                            source,
                            tick.index,
                            tick.time_s
                        ))
                    })?;
                if (command.time_s - tick.time_s).abs() > CLOCK_ENDPOINT_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "trajectory component '{}' translational command from '{}' is stale at tick {}: command time {} s, tick time {} s",
                        self.contract.id(),
                        source,
                        tick.index,
                        command.time_s,
                        tick.time_s
                    )));
                }
                if let Some(delta_v_km_s) = command.resolved_delta_v_inertial_km_s {
                    runtime.apply_inertial_delta_v(tick.time_s, delta_v_km_s)?;
                }
            }
            let interval_end_s = (tick.time_s + dt_s).min(runtime.t_end_s());
            if let Some(interval) = runtime.advance_interval_to(interval_end_s)? {
                writes.put_trajectory_interval(
                    interval.interval_index,
                    interval.start_time_s,
                    interval.end_time_s,
                    interval.trajectory,
                );
            }
            if let Some(sample) = runtime.advance_to(interval_end_s)? {
                stage_trajectory_sample(context.local_state(), writes, sample);
            }
        }
        Ok(true)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was finalized more than once")
        })?;
        if let Some(sample) = runtime.advance_to_end()? {
            stage_trajectory_sample(state, writes, sample);
        }
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("trajectory component did not materialize a runtime")
        })?;
        let response = runtime.finish()?;
        writes.put_trajectory(response.trajectory);
        writes.put_event(response.event);
        writes.put_maneuver_report(response.maneuver_report);
        writes.put_accel_diagnostics(response.accel_diagnostics);
        writes.put_provider_cache_stats(response.provider_cache_stats);
        writes.put_egm_cache_stats(response.egm_cache_stats);
        Ok(())
    }
}

fn stage_trajectory_sample(
    state: &impl ObjectStateRead,
    writes: &mut StateUnitOfWork,
    sample: PropagationTickSample,
) {
    if let Some(interval) = sample.interval {
        writes.put_trajectory_interval(
            interval.interval_index,
            interval.start_time_s,
            interval.end_time_s,
            interval.trajectory,
        );
    }
    let publish_object_state = should_publish_object_state(state, sample.time_s);
    let sample_state = sample.state;
    if publish_object_state {
        writes.put_object_state_sample(sample.sample_index, sample.time_s, sample_state.clone());
    }
    writes.put_trajectory_sample(sample.sample_index, sample.time_s, sample_state);
}

trait ObjectStateRead {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample>;
}

impl ObjectStateRead for ObjectStateStore {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateStore::latest_object_state_sample(self)
    }
}

impl ObjectStateRead for ObjectStateSnapshot {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateSnapshot::latest_object_state_sample(self)
    }
}

fn should_publish_object_state(state: &impl ObjectStateRead, time_s: f64) -> bool {
    state
        .latest_object_state_sample()
        .is_none_or(|sample| (sample.time_s - time_s).abs() > CLOCK_ENDPOINT_TOL_S)
}

fn component_object_state(
    template: &SpacecraftState,
    time_s: f64,
    state_flat: &[f64],
) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::from_state_vector(
        time_tag_like(template.time(), time_s),
        template.frame().clone(),
        template.state_layout(),
        state_flat.to_vec(),
    )
}

fn time_tag_like(template: &TimeTag, value: f64) -> TimeTag {
    match template {
        TimeTag::EphemerisTime(_) => TimeTag::EphemerisTime(value),
        TimeTag::RelativeSeconds(_) => TimeTag::RelativeSeconds(value),
        TimeTag::Nondimensional(_) => TimeTag::Nondimensional(value),
    }
}

trait ObjectStateDrivenRuntime {
    type Output;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool>;
    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool>;
    fn current_time_s(&self) -> f64;
    fn current_state_flat(&self) -> &[f64];
    fn next_tick_index(&self) -> usize;
    fn finish(self) -> LeibnizResult<Self::Output>;
    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output>;
}

impl ObjectStateDrivenRuntime for AocsLaneRuntime {
    type Output = crate::adcs::AocsComponentRunResponse;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        AocsLaneRuntime::advance_next_tick(self)
    }

    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        AocsLaneRuntime::advance_next_tick_from_authoritative_state(self, state, time_s)
    }

    fn current_time_s(&self) -> f64 {
        AocsLaneRuntime::current_time_s(self)
    }

    fn current_state_flat(&self) -> &[f64] {
        AocsLaneRuntime::current_state_flat(self)
    }

    fn next_tick_index(&self) -> usize {
        AocsLaneRuntime::next_tick_index(self)
    }

    fn finish(self) -> LeibnizResult<Self::Output> {
        AocsLaneRuntime::finish(self)
    }

    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output> {
        AocsLaneRuntime::finish_from_authoritative_state(self, state, time_s)
    }
}

impl ObjectStateDrivenRuntime for RpoLaneRuntime {
    type Output = crate::dynamics::rpo::RpoComponentRunResponse;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        RpoLaneRuntime::advance_next_tick(self)
    }

    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        RpoLaneRuntime::advance_next_tick_from_authoritative_state(self, state, time_s)
    }

    fn current_time_s(&self) -> f64 {
        RpoLaneRuntime::current_time_s(self)
    }

    fn current_state_flat(&self) -> &[f64] {
        RpoLaneRuntime::current_state_flat(self)
    }

    fn next_tick_index(&self) -> usize {
        RpoLaneRuntime::next_tick_index(self)
    }

    fn finish(self) -> LeibnizResult<Self::Output> {
        RpoLaneRuntime::finish(self)
    }

    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output> {
        RpoLaneRuntime::finish_from_authoritative_state(self, state, time_s)
    }
}

struct RuntimeStateSample {
    sample_index: usize,
    time_s: f64,
    state_flat: Vec<f64>,
}

fn advance_object_state_driven_runtime<R>(
    runtime: &mut R,
    contract: &ComponentContract,
    component_label: &str,
    truth_source: ComponentTruthSource,
    state_template: &SpacecraftState,
    context: SimulationTickContext<'_>,
    writes: &mut StateUnitOfWork,
) -> LeibnizResult<Option<RuntimeStateSample>>
where
    R: ObjectStateDrivenRuntime,
{
    let tick = context.tick();
    let authoritative_state = match truth_source {
        ComponentTruthSource::InternalPropagation => None,
        ComponentTruthSource::ObjectState => {
            let sample = context.local_state().latest_object_state_sample().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "{component_label} component '{}' requires authoritative object state at tick {} (t={} s)",
                    contract.id(),
                    tick.index,
                    tick.time_s
                ))
            })?;
            if (sample.time_s - tick.time_s).abs() > CLOCK_ENDPOINT_TOL_S {
                return Err(LeibnizError::runtime(format!(
                    "{component_label} component '{}' authoritative object state is stale at tick {}: state time {} s, tick time {} s",
                    contract.id(),
                    tick.index,
                    sample.time_s,
                    tick.time_s
                )));
            }
            Some(sample.state.to_state_vector())
        }
    };

    let advanced = match authoritative_state.as_deref() {
        Some(state) => runtime.advance_next_tick_from_authoritative_state(state, tick.time_s)?,
        None => runtime.advance_next_tick()?,
    };
    if !advanced {
        return Ok(None);
    }

    if truth_source.publishes_object_state() {
        let object_state = component_object_state(
            state_template,
            runtime.current_time_s(),
            runtime.current_state_flat(),
        )?;
        writes.put_object_state_sample(
            runtime.next_tick_index(),
            runtime.current_time_s(),
            object_state,
        );
    }

    let sample = match authoritative_state {
        Some(state_flat) => RuntimeStateSample {
            sample_index: tick.index,
            time_s: tick.time_s,
            state_flat,
        },
        None => RuntimeStateSample {
            sample_index: runtime.next_tick_index(),
            time_s: runtime.current_time_s(),
            state_flat: runtime.current_state_flat().to_vec(),
        },
    };
    Ok(Some(sample))
}

fn finish_object_state_driven_runtime<R>(
    runtime: R,
    contract: &ComponentContract,
    component_label: &str,
    truth_source: ComponentTruthSource,
    state_template: &SpacecraftState,
    state: &ObjectStateStore,
    writes: &mut StateUnitOfWork,
) -> LeibnizResult<R::Output>
where
    R: ObjectStateDrivenRuntime,
{
    if truth_source.publishes_object_state()
        && should_publish_object_state(state, runtime.current_time_s())
    {
        let object_state = component_object_state(
            state_template,
            runtime.current_time_s(),
            runtime.current_state_flat(),
        )?;
        writes.put_object_state_sample(
            runtime.next_tick_index(),
            runtime.current_time_s(),
            object_state,
        );
    }

    match truth_source {
        ComponentTruthSource::InternalPropagation => runtime.finish(),
        ComponentTruthSource::ObjectState => {
            let sample = state.latest_object_state_sample().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "{component_label} component '{}' requires terminal authoritative object state during finalization",
                    contract.id()
                ))
            })?;
            runtime.finish_from_authoritative_state(&sample.state.to_state_vector(), sample.time_s)
        }
    }
}

struct AdcsComponent {
    contract: ComponentContract,
    runtime: Option<AocsLaneRuntime>,
    state_template: SpacecraftState,
    truth_source: ComponentTruthSource,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ComponentTruthSource {
    InternalPropagation,
    ObjectState,
}

impl ComponentTruthSource {
    fn publishes_object_state(self) -> bool {
        matches!(self, Self::InternalPropagation)
    }
}

fn object_state_reads_for_truth_source(truth_source: ComponentTruthSource) -> Vec<StateChannel> {
    match truth_source {
        ComponentTruthSource::InternalPropagation => Vec::new(),
        ComponentTruthSource::ObjectState => vec![StateChannel::ObjectState],
    }
}

impl AdcsComponent {
    fn prepare(
        component_id: String,
        config: AdcsComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        clock: &SimulationClock,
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
        Ok(Self {
            contract: ComponentContract::new(
                component_id,
                ComponentKind::Adcs,
                SimulationPhase::Control,
                ComponentCadence::ControlTick {
                    dt_s: control_dt_s,
                    tick_count,
                },
                reads,
                writes,
            ),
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

struct RpoComponent {
    contract: ComponentContract,
    runtime: Option<RpoLaneRuntime>,
    target_object_id: Option<String>,
    target_attitude: Option<TargetAttitudeSource>,
    target_port: Option<DockingPort>,
    state_template: SpacecraftState,
    truth_source: ComponentTruthSource,
}

impl RpoComponent {
    fn prepare(
        component_id: String,
        config: RpoComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        catalog: &ObjectSourceCatalog,
        clock: &SimulationClock,
        truth_source: ComponentTruthSource,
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
        let runtime = RpoLaneRuntime::new(prepared)?;
        let cross_object_reads = target_object_id
            .iter()
            .map(|id| CrossObjectStateRead::new_same_tick(id.clone(), StateChannel::Trajectory))
            .collect();
        let mut writes = vec![
            StateChannel::Actuation,
            StateChannel::RelativeMotion,
            StateChannel::Maneuver,
            StateChannel::Events,
            StateChannel::Diagnostics,
        ];
        if truth_source.publishes_object_state() {
            writes.insert(0, StateChannel::ObjectState);
        }
        let reads = object_state_reads_for_truth_source(truth_source);
        Ok(Self {
            contract: ComponentContract::new(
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
            .with_cross_object_reads(cross_object_reads),
            runtime: Some(runtime),
            target_object_id,
            target_attitude,
            target_port,
            state_template: initial_state.clone(),
            truth_source,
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
        if tick.time_s < interval.start_time_s - CLOCK_ENDPOINT_TOL_S
            || tick.time_s > interval.end_time_s + CLOCK_ENDPOINT_TOL_S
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
        let runtime = self.runtime.as_ref().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed after it was finalized")
        })?;
        if !runtime.has_pending_tick() {
            return Ok(false);
        }
        let target_ephemeris = self.target_ephemeris_from_context(context)?;
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed after it was finalized")
        })?;
        if let Some(target_ephemeris) = target_ephemeris {
            runtime.set_target_ephemeris(target_ephemeris);
        }
        let state_sample = advance_object_state_driven_runtime(
            runtime,
            &self.contract,
            "RPO",
            self.truth_source,
            &self.state_template,
            context,
            writes,
        )?;
        let advanced = state_sample.is_some();
        if let Some(sample) = state_sample {
            let translational_command =
                runtime.last_translational_command().ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "RPO component '{}' advanced tick {} without publishing a translational command",
                        self.contract.id(),
                        context.tick().index
                    ))
                })?;
            let actuator_commands = runtime.last_actuator_commands().cloned().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "RPO component '{}' advanced tick {} without publishing actuator commands",
                    self.contract.id(),
                    context.tick().index
                ))
            })?;
            writes.put_translational_command_sample(
                self.contract.id().to_string(),
                context.tick().index,
                context.tick().time_s,
                translational_command,
                runtime.last_resolved_delta_v_inertial_km_s(),
            );
            writes.put_actuator_command_sample(
                self.contract.id().to_string(),
                context.tick().index,
                context.tick().time_s,
                actuator_commands,
            );
            writes.put_component_state_sample(
                StateChannel::RelativeMotion,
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
            LeibnizError::runtime("RPO component was executed more than once in one lane")
        })?;
        let response = finish_object_state_driven_runtime(
            runtime,
            &self.contract,
            "RPO",
            self.truth_source,
            &self.state_template,
            state,
            writes,
        )?;
        writes.put_component_output(ComponentOutput::new(
            self.contract.id().to_string(),
            ComponentKind::Rpo,
            StateChannel::RelativeMotion,
            response,
        ));
        Ok(())
    }
}

/// One independently schedulable spacecraft execution lane.
pub struct SpacecraftLane {
    index: usize,
    id: SimulatedObjectId,
    clock: SimulationClock,
    components: Vec<Box<dyn SimulationComponent>>,
    state: ObjectStateStore,
}

#[derive(Debug, Clone)]
struct ObjectSourceSnapshot {
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
}

#[derive(Debug, Clone)]
struct ObjectSourceCatalog {
    objects: BTreeMap<String, ObjectSourceSnapshot>,
}

impl ObjectSourceCatalog {
    fn new(spacecraft: &[super::SimulatedSpacecraft]) -> Self {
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

    fn get(&self, id: &str) -> Option<&ObjectSourceSnapshot> {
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
    fn simulation_tick(&self, index: usize) -> LeibnizResult<SimulationTick> {
        Ok(SimulationTick {
            index,
            time_s: self.clock.tick_time_s(index)?,
        })
    }

    fn from_object(
        index: usize,
        object: super::SimulatedSpacecraft,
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

    fn component_phases(&self) -> impl Iterator<Item = SimulationPhase> + '_ {
        self.components
            .iter()
            .map(|component| component.contract().phase())
    }

    fn component_contracts(&self) -> impl Iterator<Item = &ComponentContract> {
        self.components.iter().map(|component| component.contract())
    }

    fn run_phase(
        &mut self,
        tick: SimulationTick,
        phase: SimulationPhase,
        simulation_state: &SimulationStateSnapshot,
    ) -> LeibnizResult<()> {
        let local_state = simulation_state
            .object_state(self.id.as_str())
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "simulation engine: phase snapshot was missing local object '{}'",
                    self.id.as_str()
                ))
            })?;
        for component in &mut self.components {
            if component.contract().phase() != phase {
                continue;
            }
            let mut writes = StateUnitOfWork::new();
            let context = SimulationTickContext::new(tick, local_state, simulation_state);
            component.tick(context, &mut writes)?;
            writes.commit_from_component(&mut self.state, component.contract(), Some(tick))?;
        }
        Ok(())
    }

    fn finalize_components(&mut self) -> LeibnizResult<()> {
        for component in &mut self.components {
            let mut writes = StateUnitOfWork::new();
            component.finalize(&self.state, &mut writes)?;
            writes.commit_from_component(&mut self.state, component.contract(), None)?;
        }
        Ok(())
    }

    fn into_output(self) -> LaneOutput {
        LaneOutput {
            index: self.index,
            run: SpacecraftRun {
                id: self.id,
                state: self.state,
            },
        }
    }
}

struct LaneOutput {
    index: usize,
    run: SpacecraftRun,
}

/// Engine-owned scheduler for unified simulation runs.
pub struct SimulationEngine;

impl SimulationEngine {
    /// Run the simulation using parallel spacecraft lanes.
    pub fn run_with_parallelism(
        spec: Validated<SimulationSpec>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<SimulationRun> {
        if max_threads == Some(0) {
            return Err(LeibnizError::validation(
                "simulation engine: max_threads must be at least 1 (Some(0) is invalid; use None for the global pool)",
            ));
        }

        run_observed("simulation.engine", || {
            let started = Instant::now();
            let (scenario, spacecraft, options) = spec.into_inner().into_parts();
            let clock = SimulationClock::from_options_and_spacecraft(&options, &spacecraft)?;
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
                        ctx,
                    )
                })
                .collect::<LeibnizResult<Vec<_>>>()?;
            let lane_count = lanes.len();
            let completed = run_lanes(lanes, max_threads)?;
            let mut slots = (0..lane_count).map(|_| None).collect::<Vec<_>>();
            for output in completed {
                slots[output.index] = Some(output.run);
            }
            let spacecraft = slots
                .into_iter()
                .map(|slot| {
                    slot.ok_or_else(|| {
                        LeibnizError::runtime(
                            "simulation engine: every lane must produce exactly one result",
                        )
                    })
                })
                .collect::<LeibnizResult<Vec<_>>>()?;
            let _wall_time_ms = started.elapsed().as_millis() as u64;
            Ok(SimulationRun {
                time_grid_s: Arc::clone(&clock.samples_s),
                spacecraft,
            })
        })
    }
}

fn run_lanes(
    mut lanes: Vec<SpacecraftLane>,
    max_threads: Option<usize>,
) -> LeibnizResult<Vec<LaneOutput>> {
    validate_lane_clocks(&lanes)?;
    validate_component_cadences(&lanes)?;
    validate_component_dependencies(&lanes)?;
    match max_threads {
        Some(1) => run_lanes_sequential(&mut lanes)?,
        Some(n) => {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .map_err(|e| LeibnizError::Runtime(format!("failed to create thread pool: {e}")))?;
            pool.install(|| run_lanes_parallel(&mut lanes))?;
        }
        None => run_lanes_parallel(&mut lanes)?,
    };

    Ok(lanes.into_iter().map(SpacecraftLane::into_output).collect())
}

fn run_lanes_sequential(lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
    let tick_count = lanes
        .first()
        .map(|lane| lane.clock.execution_tick_count())
        .unwrap_or(0);
    let phases = scheduler_phases(lanes);
    for index in 0..tick_count {
        let tick = lanes[0].simulation_tick(index)?;
        for phase in &phases {
            let snapshot = snapshot_lanes(lanes);
            for lane in lanes.iter_mut() {
                lane.run_phase(tick, *phase, &snapshot)?;
            }
        }
    }
    for lane in lanes.iter_mut() {
        lane.finalize_components()?;
    }
    Ok(())
}

fn run_lanes_parallel(lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
    let tick_count = lanes
        .first()
        .map(|lane| lane.clock.execution_tick_count())
        .unwrap_or(0);
    let phases = scheduler_phases(lanes);
    for index in 0..tick_count {
        let tick = lanes[0].simulation_tick(index)?;
        for phase in &phases {
            let snapshot = snapshot_lanes(lanes);
            let results = lanes
                .par_iter_mut()
                .map(|lane| lane.run_phase(tick, *phase, &snapshot))
                .collect::<Vec<_>>();
            collect_lane_results(results)?;
        }
    }
    let results = lanes
        .par_iter_mut()
        .map(SpacecraftLane::finalize_components)
        .collect::<Vec<_>>();
    collect_lane_results(results)
}

fn scheduler_phases(lanes: &[SpacecraftLane]) -> Vec<SimulationPhase> {
    let mut phases = lanes
        .iter()
        .flat_map(SpacecraftLane::component_phases)
        .collect::<Vec<_>>();
    phases.sort();
    phases.dedup();
    phases
}

fn validate_lane_clocks(lanes: &[SpacecraftLane]) -> LeibnizResult<()> {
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

fn validate_component_cadences(lanes: &[SpacecraftLane]) -> LeibnizResult<()> {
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

fn validate_component_dependencies(lanes: &[SpacecraftLane]) -> LeibnizResult<()> {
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

fn snapshot_lanes(lanes: &[SpacecraftLane]) -> SimulationStateSnapshot {
    SimulationStateSnapshot::from_objects(
        lanes
            .iter()
            .map(|lane| (lane.id.as_str().to_string(), lane.state.snapshot_latest())),
    )
}

fn collect_lane_results(results: Vec<LeibnizResult<()>>) -> LeibnizResult<()> {
    for result in results {
        result?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
    };

    #[test]
    fn object_state_reads_for_truth_source_matches_authoritative_state_source() {
        assert_eq!(
            object_state_reads_for_truth_source(ComponentTruthSource::InternalPropagation),
            Vec::<StateChannel>::new()
        );
        assert_eq!(
            object_state_reads_for_truth_source(ComponentTruthSource::ObjectState),
            vec![StateChannel::ObjectState]
        );
    }

    struct BarrierWriter {
        contract: ComponentContract,
    }

    impl BarrierWriter {
        fn new() -> Self {
            Self::new_at_phase(SimulationPhase::Trace)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self {
                contract: ComponentContract::new(
                    "writer",
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for BarrierWriter {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct BarrierReader {
        contract: ComponentContract,
    }

    impl BarrierReader {
        fn new() -> Self {
            Self::new_at_phase(SimulationPhase::Trace)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self::with_cross_object_read(
                CrossObjectStateRead::new("source", StateChannel::Diagnostics),
                phase,
            )
        }

        fn new_same_tick_at_phase(phase: SimulationPhase) -> Self {
            Self::with_cross_object_read(
                CrossObjectStateRead::new_same_tick("source", StateChannel::Diagnostics),
                phase,
            )
        }

        fn with_cross_object_read(read: CrossObjectStateRead, phase: SimulationPhase) -> Self {
            Self {
                contract: ComponentContract::new(
                    "reader",
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![read]),
            }
        }
    }

    impl SimulationComponent for BarrierReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let source_sample =
                context
                    .simulation_state()
                    .object_state("source")
                    .and_then(|state| {
                        state.latest_component_state_sample(StateChannel::Diagnostics, "writer")
                    });

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "tick-0 barrier snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(false);
            }

            let sample = source_sample.ok_or_else(|| {
                LeibnizError::runtime("tick-1 barrier snapshot should contain source tick-0 write")
            })?;
            if sample.sample_index != 0 || sample.time_s != 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "expected source tick-0 sample in tick-1 snapshot, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected source writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalBarrierReader {
        contract: ComponentContract,
    }

    impl LocalBarrierReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "local-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for LocalBarrierReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let source_sample = context
                .local_state()
                .latest_component_state_sample(StateChannel::Diagnostics, "writer");

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "same-lane phase snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(false);
            }

            let sample = source_sample.ok_or_else(|| {
                LeibnizError::runtime(
                    "tick-1 local phase snapshot should contain local tick-0 write",
                )
            })?;
            if sample.sample_index != 0 || sample.time_s != 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "expected local tick-0 sample in tick-1 snapshot, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected local writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalPhaseReader {
        contract: ComponentContract,
    }

    impl LocalPhaseReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "local-phase-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_same_tick_reads(vec![StateChannel::Diagnostics]),
            }
        }
    }

    impl SimulationComponent for LocalPhaseReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let sample = context
                .local_state()
                .latest_component_state_sample(StateChannel::Diagnostics, "writer")
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "same-lane phase barrier snapshot should contain source write at tick {}",
                        tick.index
                    ))
                })?;
            if sample.sample_index != tick.index || sample.time_s != tick.time_s {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick local sample, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected local phase state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct PhaseReader {
        contract: ComponentContract,
    }

    impl PhaseReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "phase-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", StateChannel::Diagnostics),
                ]),
            }
        }
    }

    impl SimulationComponent for PhaseReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let sample = context
                .simulation_state()
                .object_state("source")
                .and_then(|state| {
                    state.latest_component_state_sample(StateChannel::Diagnostics, "writer")
                })
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "phase barrier snapshot should contain source write at tick {}",
                        tick.index
                    ))
                })?;
            if sample.sample_index != tick.index || sample.time_s != tick.time_s {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick source sample, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected phase writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct IntervalWriter {
        contract: ComponentContract,
    }

    impl IntervalWriter {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "interval-writer",
                    ComponentKind::Trajectory,
                    SimulationPhase::Trajectory,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Trajectory],
                ),
            }
        }
    }

    impl SimulationComponent for IntervalWriter {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_trajectory_interval(
                tick.index,
                tick.time_s,
                tick.time_s + 1.0,
                test_interval_trajectory(tick.time_s, tick.time_s + 1.0)?,
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct IntervalReader {
        contract: ComponentContract,
    }

    impl IntervalReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "interval-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", StateChannel::Trajectory),
                ]),
            }
        }
    }

    impl SimulationComponent for IntervalReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let interval = context
                .simulation_state()
                .object_state("source")
                .and_then(|state| state.latest_trajectory_interval())
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "phase barrier snapshot should contain source trajectory interval at tick {}",
                        tick.index
                    ))
                })?;
            if interval.interval_index != tick.index
                || interval.start_time_s != tick.time_s
                || interval.end_time_s != tick.time_s + 1.0
            {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick interval [{}, {}], got index={} [{}, {}]",
                    tick.time_s,
                    tick.time_s + 1.0,
                    interval.interval_index,
                    interval.start_time_s,
                    interval.end_time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![interval.trajectory.n_points() as f64],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalDependencyProbe {
        contract: ComponentContract,
    }

    impl LocalDependencyProbe {
        fn new(
            id: &str,
            phase: SimulationPhase,
            reads: Vec<StateChannel>,
            writes: Vec<StateChannel>,
        ) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    reads,
                    writes,
                ),
            }
        }

        fn new_same_tick(
            id: &str,
            phase: SimulationPhase,
            reads: Vec<StateChannel>,
            writes: Vec<StateChannel>,
        ) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    writes,
                )
                .with_same_tick_reads(reads),
            }
        }
    }

    impl SimulationComponent for LocalDependencyProbe {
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

    struct CadenceProbe {
        contract: ComponentContract,
    }

    impl CadenceProbe {
        fn new(id: &str, cadence: ComponentCadence) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    cadence,
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for CadenceProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![tick.time_s],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    fn test_interval_trajectory(
        start_time_s: f64,
        end_time_s: f64,
    ) -> LeibnizResult<Arc<Trajectory>> {
        let states = vec![
            start_time_s,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            end_time_s,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
        ];
        let derivatives = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        Ok(Arc::new(Trajectory::new(
            vec![start_time_s, end_time_s],
            states,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            Some(derivatives),
        )?))
    }

    fn barrier_clock() -> SimulationClock {
        SimulationClock {
            samples_s: Arc::from(vec![0.0, 2.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 2,
        }
    }

    fn output_sample_clock() -> SimulationClock {
        SimulationClock {
            samples_s: Arc::from(vec![0.0, 60.0, 120.0].into_boxed_slice()),
            control_dt_s: None,
            control_tick_count: 0,
        }
    }

    fn test_lane(
        index: usize,
        id: &str,
        component: Box<dyn SimulationComponent>,
    ) -> LeibnizResult<SpacecraftLane> {
        test_lane_with_components(index, id, vec![component])
    }

    fn test_lane_with_components(
        index: usize,
        id: &str,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane> {
        test_lane_with_clock(index, id, barrier_clock(), components)
    }

    fn test_lane_with_clock(
        index: usize,
        id: &str,
        clock: SimulationClock,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane> {
        Ok(SpacecraftLane {
            index,
            id: SimulatedObjectId::new(id)?,
            clock,
            components,
            state: ObjectStateStore::default(),
        })
    }

    #[test]
    fn run_lanes_rejects_local_read_without_declared_producer() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(LocalDependencyProbe::new(
                "payload-reader",
                SimulationPhase::Payload,
                vec![StateChannel::Payload],
                vec![StateChannel::Diagnostics],
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("missing local producer should fail validation");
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
    fn run_lanes_rejects_local_read_when_producer_phase_is_later() -> LeibnizResult<()> {
        let lane = test_lane_with_components(
            0,
            "source",
            vec![
                Box::new(LocalDependencyProbe::new(
                    "guidance-reader",
                    SimulationPhase::Guidance,
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Events],
                )),
                Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trace)),
            ],
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("late local producer should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' reads local channel 'diagnostics'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Trace must not run after reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_same_tick_local_read_when_producer_phase_is_same() -> LeibnizResult<()> {
        let lane = test_lane_with_components(
            0,
            "source",
            vec![
                Box::new(BarrierWriter::new_at_phase(SimulationPhase::Guidance)),
                Box::new(LocalDependencyProbe::new_same_tick(
                    "guidance-reader",
                    SimulationPhase::Guidance,
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Events],
                )),
            ],
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("same-phase same-tick local dependency should fail validation");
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
    fn run_lanes_rejects_same_tick_cross_object_read_when_producer_phase_is_same()
    -> LeibnizResult<()> {
        let err = run_lanes(
            vec![
                test_lane(
                    0,
                    "source",
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Guidance)),
                )?,
                test_lane(
                    1,
                    "observer",
                    Box::new(BarrierReader::new_same_tick_at_phase(
                        SimulationPhase::Guidance,
                    )),
                )?,
            ],
            Some(2),
        )
        .err()
        .expect("same-phase same-tick cross-object dependency should fail validation");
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

    #[test]
    fn run_lanes_rejects_spacecraft_lanes_with_different_clocks() -> LeibnizResult<()> {
        let lane_a = test_lane(
            0,
            "a",
            Box::new(CadenceProbe::new(
                "probe-a",
                ComponentCadence::ControlTick {
                    dt_s: 1.0,
                    tick_count: 2,
                },
            )),
        )?;
        let lane_b = test_lane_with_clock(
            1,
            "b",
            SimulationClock {
                samples_s: Arc::from(vec![0.0, 3.0].into_boxed_slice()),
                control_dt_s: Some(1.0),
                control_tick_count: 3,
            },
            vec![Box::new(CadenceProbe::new(
                "probe-b",
                ComponentCadence::ControlTick {
                    dt_s: 1.0,
                    tick_count: 3,
                },
            ))],
        )?;

        let err = run_lanes(vec![lane_a, lane_b], Some(2))
            .err()
            .expect("mixed lane clocks should fail validation");
        let message = err.to_string();
        assert!(
            message.contains("object 'b' uses a different simulation clock than object 'a'"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("all spacecraft lanes must share one time grid"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_control_tick_cadence_that_does_not_match_clock() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(CadenceProbe::new(
                "wrong-grid",
                ComponentCadence::ControlTick {
                    dt_s: 0.5,
                    tick_count: 4,
                },
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("mismatched cadence should fail validation");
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
    fn run_lanes_rejects_output_sample_cadence_on_control_grid() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(CadenceProbe::new(
                "sample-only",
                ComponentCadence::OutputSample,
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("output sample cadence on a control grid should fail validation");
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

    #[test]
    fn run_lanes_accepts_output_sample_cadence_on_output_grid() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_clock(
                0,
                "source",
                output_sample_clock(),
                vec![Box::new(CadenceProbe::new(
                    "sample-only",
                    ComponentCadence::OutputSample,
                ))],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "sample-only");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 60.0);
        Ok(())
    }

    #[test]
    fn run_lanes_uses_global_tick_barriers_between_parallel_lane_steps() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(0, "source", Box::new(BarrierWriter::new()))?,
                test_lane(1, "observer", Box::new(BarrierReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "reader");
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_uses_phase_barrier_for_same_lane_component_reads() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(BarrierWriter::new()),
                    Box::new(LocalBarrierReader::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "local-reader");
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_same_lane_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trajectory)),
                    Box::new(LocalPhaseReader::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "local-phase-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[1.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_global_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(
                    0,
                    "source",
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trajectory)),
                )?,
                test_lane(1, "observer", Box::new(PhaseReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "phase-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[1.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_trajectory_intervals_after_global_phase_barriers()
    -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(0, "source", Box::new(IntervalWriter::new()))?,
                test_lane(1, "observer", Box::new(IntervalReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "interval-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[2.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[2.0][..]));
        Ok(())
    }
}
