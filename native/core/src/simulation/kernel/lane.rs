//! Executable spacecraft lane.

use std::sync::Arc;

use super::{
    component::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader,
        ComponentTickOutcome, SimulationComponent, SimulationPhase, SimulationTick,
        SimulationTickContext,
    },
    environment::ResolvedSimulationEnvironment,
    state::{ObjectStateSnapshot, ObjectStateStore, SimulationStateSnapshot},
    unit_of_work::StateUnitOfWork,
};
use crate::{
    dynamics::{attitude::ReferenceOrbit, propagation::EnvironmentDemand},
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{SimulatedObjectId, SpacecraftRun},
};

/// One independently schedulable spacecraft execution lane.
pub(crate) struct SpacecraftLane<'ctx> {
    pub(in crate::simulation::kernel) index: usize,
    pub(in crate::simulation::kernel) id: SimulatedObjectId,
    pub(in crate::simulation::kernel) components: Vec<ScheduledComponent<'ctx>>,
    pub(in crate::simulation::kernel) state: ObjectStateStore,
    /// Shared immutable run schedule retained by this prepared lane.
    pub(in crate::simulation::kernel) time_grid_s: Arc<[f64]>,
    /// Analytic translational truth for an attitude-only reference-orbit lane.
    reference_orbit: Option<ReferenceOrbit>,
    environment_demand: EnvironmentDemand,
    terminated: bool,
}

/// Scheduler-owned lifecycle for one component runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ComponentLifecycle {
    Prepared,
    Initialized,
    Active,
    Complete,
    LaneTerminated,
    Finalized,
}

/// One component plus all mutable scheduling state.
pub(in crate::simulation::kernel) struct ScheduledComponent<'ctx> {
    contract: ComponentContract,
    component: Option<Box<dyn SimulationComponent + 'ctx>>,
    lifecycle: ComponentLifecycle,
    next_tick_index: usize,
    commands_ceased: bool,
}

impl<'ctx> ScheduledComponent<'ctx> {
    fn new(component: Box<dyn SimulationComponent + 'ctx>) -> Self {
        Self {
            contract: component.contract().clone(),
            component: Some(component),
            lifecycle: ComponentLifecycle::Prepared,
            next_tick_index: 0,
            commands_ceased: false,
        }
    }

    pub(in crate::simulation::kernel) fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn initialize_once(
        &mut self,
        state: &mut ObjectStateStore,
        time_s: f64,
        environment: &ResolvedSimulationEnvironment,
    ) -> LeibnizResult<()> {
        if self.lifecycle != ComponentLifecycle::Prepared {
            return Err(LeibnizError::runtime(format!(
                "simulation scheduler attempted to initialize component '{}' outside its prepared lifecycle",
                self.contract.id()
            )));
        }
        let component = self.component.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation scheduler lost prepared component '{}' before execution initialization",
                self.contract.id()
            ))
        })?;
        let mut writes = StateUnitOfWork::new();
        component.initialize(environment, &mut writes)?;
        if self.contract.kind() == ComponentKind::Trajectory {
            writes.commit_kernel_seed(state, &self.contract, time_s)?;
        } else {
            writes.commit_component_seed(state, &self.contract, time_s)?;
        }
        self.lifecycle = ComponentLifecycle::Initialized;
        Ok(())
    }

    fn tick_limit(&self, execution_tick_count: usize) -> usize {
        match self.contract.cadence() {
            ComponentCadence::ControlTick { tick_count, .. } => tick_count,
            ComponentCadence::OutputSample => execution_tick_count,
        }
    }

    fn seed_once(&mut self, state: &mut ObjectStateStore, time_s: f64) -> LeibnizResult<()> {
        if self.lifecycle != ComponentLifecycle::Initialized {
            return Err(LeibnizError::runtime(format!(
                "simulation scheduler attempted to seed component '{}' outside its initialized lifecycle",
                self.contract.id()
            )));
        }
        let component = self.component.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation scheduler lost prepared component '{}' before execution seeding",
                self.contract.id()
            ))
        })?;
        let reader = ComponentStateReader::from_store(self.contract.reader_scope(), state);
        let mut writes = StateUnitOfWork::new();
        component.seed(reader, &mut writes)?;
        writes.commit_component_seed(state, &self.contract, time_s)?;
        self.lifecycle = ComponentLifecycle::Active;
        Ok(())
    }

    fn run_tick(
        &mut self,
        tick: SimulationTick,
        execution_tick_count: usize,
        local_state: &ObjectStateSnapshot,
        simulation_state: &SimulationStateSnapshot,
        state: &mut ObjectStateStore,
    ) -> LeibnizResult<Option<ComponentTickOutcome>> {
        match self.lifecycle {
            ComponentLifecycle::Prepared | ComponentLifecycle::Initialized => {
                return Err(LeibnizError::runtime(format!(
                    "simulation scheduler attempted to tick component '{}' before execution seeding",
                    self.contract.id()
                )));
            }
            ComponentLifecycle::Active => {}
            ComponentLifecycle::Complete
            | ComponentLifecycle::LaneTerminated
            | ComponentLifecycle::Finalized => return Ok(None),
        }
        let tick_limit = self.tick_limit(execution_tick_count);
        if self.next_tick_index >= tick_limit {
            self.lifecycle = ComponentLifecycle::Complete;
            return Ok(None);
        }
        if tick.index != self.next_tick_index {
            return Err(LeibnizError::runtime(format!(
                "simulation scheduler expected component '{}' tick {}, got tick {}",
                self.contract.id(),
                self.next_tick_index,
                tick.index
            )));
        }
        let component = self.component.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation scheduler lost active component '{}' before finalization",
                self.contract.id()
            ))
        })?;
        let context = SimulationTickContext::new(
            tick,
            self.contract.reader_scope(),
            local_state,
            simulation_state,
        );
        let mut writes = StateUnitOfWork::new();
        let outcome = component.tick(context, &mut writes)?;
        let next_tick_index = self.next_tick_index.checked_add(1).ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation component '{}' tick index overflow",
                self.contract.id()
            ))
        })?;
        if matches!(
            outcome,
            ComponentTickOutcome::Complete | ComponentTickOutcome::LaneTerminated
        ) {
            writes.put_declared_command_cessation(&self.contract, tick);
            self.commands_ceased = true;
        }
        writes.commit_tick(state, &self.contract, tick)?;
        self.next_tick_index = next_tick_index;
        self.lifecycle = match outcome {
            ComponentTickOutcome::Continue if self.next_tick_index < tick_limit => {
                ComponentLifecycle::Active
            }
            ComponentTickOutcome::Continue | ComponentTickOutcome::Complete => {
                ComponentLifecycle::Complete
            }
            ComponentTickOutcome::LaneTerminated => ComponentLifecycle::LaneTerminated,
        };
        Ok(Some(outcome))
    }

    fn finalize_once(&mut self, state: &mut ObjectStateStore, time_s: f64) -> LeibnizResult<()> {
        if self.lifecycle == ComponentLifecycle::Finalized {
            return Ok(());
        }
        let component = self.component.take().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation scheduler lost component '{}' before exactly-once finalization",
                self.contract.id()
            ))
        })?;
        let cease_on_finalize = matches!(
            self.lifecycle,
            ComponentLifecycle::Active | ComponentLifecycle::Complete
        ) && !self.commands_ceased;
        self.lifecycle = ComponentLifecycle::Finalized;
        let reader = ComponentStateReader::from_store(self.contract.reader_scope(), state);
        let mut writes = StateUnitOfWork::new();
        component.finalize(reader, &mut writes)?;
        if cease_on_finalize {
            // Natural cadence exhaustion and sibling-triggered lane
            // termination have no terminal outcome from this component. Add
            // one explicit final command state so a completed run can never
            // expose a stale active zero-order hold.
            writes.put_declared_command_cessation(
                &self.contract,
                SimulationTick {
                    index: self.next_tick_index,
                    time_s,
                },
            );
        }
        writes.commit_finalize(state, &self.contract, time_s)
    }
}

impl<'ctx> SpacecraftLane<'ctx> {
    pub(in crate::simulation::kernel) fn from_components(
        index: usize,
        id: SimulatedObjectId,
        components: Vec<Box<dyn SimulationComponent + 'ctx>>,
        state: ObjectStateStore,
        time_grid_s: Arc<[f64]>,
    ) -> Self {
        Self {
            index,
            id,
            components: components
                .into_iter()
                .map(ScheduledComponent::new)
                .collect(),
            state,
            time_grid_s,
            reference_orbit: None,
            environment_demand: EnvironmentDemand::default(),
            terminated: false,
        }
    }

    pub(in crate::simulation::kernel) fn with_reference_orbit(
        mut self,
        reference_orbit: Option<ReferenceOrbit>,
    ) -> Self {
        self.reference_orbit = reference_orbit;
        self
    }

    pub(in crate::simulation::kernel) fn with_environment_demand(
        mut self,
        environment_demand: EnvironmentDemand,
    ) -> Self {
        self.environment_demand = environment_demand;
        self
    }

    pub(in crate::simulation::kernel) fn environment_demand(&self) -> &EnvironmentDemand {
        &self.environment_demand
    }

    pub(in crate::simulation::kernel) fn component_phases(
        &self,
    ) -> impl Iterator<Item = SimulationPhase> + '_ {
        self.components
            .iter()
            .map(|component| component.contract().phase())
    }

    pub(in crate::simulation::kernel) fn component_contracts(
        &self,
    ) -> impl Iterator<Item = &ComponentContract> {
        self.components.iter().map(|component| component.contract())
    }

    /// Resolve and initialize the lane's dynamics runtime before any FSW
    /// runtime is initialized or any seed-time integration begins.
    pub(in crate::simulation::kernel) fn initialize_dynamics_component(
        &mut self,
        time_s: f64,
        environment: &ResolvedSimulationEnvironment,
    ) -> LeibnizResult<()> {
        for component in self
            .components
            .iter_mut()
            .filter(|component| component.contract().kind() == ComponentKind::Trajectory)
        {
            component.initialize_once(&mut self.state, time_s, environment)?;
        }
        Ok(())
    }

    /// Initialize every non-dynamics component after all lanes have resolved
    /// their dynamics providers successfully.
    pub(in crate::simulation::kernel) fn initialize_fsw_components(
        &mut self,
        time_s: f64,
        environment: &ResolvedSimulationEnvironment,
    ) -> LeibnizResult<()> {
        for component in self
            .components
            .iter_mut()
            .filter(|component| component.contract().kind() != ComponentKind::Trajectory)
        {
            component.initialize_once(&mut self.state, time_s, environment)?;
        }
        Ok(())
    }

    /// Seed every initialized component exactly once.
    pub(in crate::simulation::kernel) fn seed_components(
        &mut self,
        time_s: f64,
    ) -> LeibnizResult<()> {
        for component in &mut self.components {
            component.seed_once(&mut self.state, time_s)?;
        }
        Ok(())
    }

    pub(in crate::simulation::kernel) fn run_phase(
        &mut self,
        tick: SimulationTick,
        execution_tick_count: usize,
        phase: SimulationPhase,
        simulation_state: &SimulationStateSnapshot,
    ) -> LeibnizResult<()> {
        if self.terminated {
            return Ok(());
        }
        let local_state = simulation_state
            .object_state(self.id.as_str())
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "simulation kernel: phase snapshot was missing local object '{}'",
                    self.id.as_str()
                ))
            })?;
        for component in &mut self.components {
            if component.contract().phase() != phase {
                continue;
            }
            let outcome = component.run_tick(
                tick,
                execution_tick_count,
                local_state,
                simulation_state,
                &mut self.state,
            )?;
            if outcome == Some(ComponentTickOutcome::LaneTerminated) {
                // A trajectory terminal event may occur strictly inside the
                // shared scheduler tick. Its committed sample carries the
                // authoritative event epoch; other terminal components fall
                // back to the scheduler tick boundary.
                let valid_until_s = self
                    .state
                    .latest_trajectory_sample()
                    .map_or(tick.time_s, |sample| sample.time_s);
                self.state.seal_valid_until_s(valid_until_s)?;
                self.terminated = true;
                break;
            }
        }
        Ok(())
    }

    pub(in crate::simulation::kernel) fn finalize_components(
        &mut self,
        run_end_s: f64,
    ) -> LeibnizResult<()> {
        // The trajectory's final advance can discover a terminal event that
        // was not reached by the shared scheduler grid. Commit trajectory
        // truth first so it can determine the lane's authoritative endpoint
        // before any remaining component publishes its finalize records.
        let trajectory_finalize_time_s = self.state.valid_until_s().unwrap_or(run_end_s);
        for component in self
            .components
            .iter_mut()
            .filter(|component| component.contract().kind() == ComponentKind::Trajectory)
        {
            component.finalize_once(&mut self.state, trajectory_finalize_time_s)?;
        }

        // A previously terminated lane keeps its refined boundary. Otherwise
        // the last trajectory sample is the truth epoch reached by the final
        // advance (the run endpoint for a full-span propagation, or the exact
        // event epoch for a newly discovered terminal event).
        let final_time_s = self.state.valid_until_s().unwrap_or_else(|| {
            self.state
                .latest_trajectory_sample()
                .map_or(run_end_s, |sample| sample.time_s)
        });
        self.state.seal_valid_until_s(final_time_s)?;

        for component in self
            .components
            .iter_mut()
            .filter(|component| component.contract().kind() != ComponentKind::Trajectory)
        {
            component.finalize_once(&mut self.state, final_time_s)?;
        }
        Ok(())
    }

    pub(in crate::simulation::kernel) fn into_output(self) -> LaneOutput {
        LaneOutput {
            index: self.index,
            time_grid_s: self.time_grid_s,
            run: SpacecraftRun {
                id: self.id,
                state: self.state,
                reference_orbit: self.reference_orbit,
            },
        }
    }
}

pub(in crate::simulation::kernel) struct LaneOutput {
    pub(in crate::simulation::kernel) index: usize,
    pub(in crate::simulation::kernel) time_grid_s: Arc<[f64]>,
    pub(in crate::simulation::kernel) run: SpacecraftRun,
}
