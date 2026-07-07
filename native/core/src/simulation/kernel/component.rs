//! Component contracts for the spacecraft-centered simulation kernel.
//!
//! Components are the only executable domain units inside the kernel. They
//! declare the state channels they read and write so scheduling stays explicit
//! and cross-domain coupling does not become hidden service-to-service calls.

use super::{
    state::{ObjectStateSnapshot, ObjectStateStore, SimulationStateSnapshot},
    unit_of_work::StateUnitOfWork,
};
use crate::runtime::errors::LeibnizResult;

/// Stable component family understood by the kernel scheduler.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ComponentKind {
    /// Translational state propagation and maneuver execution.
    Trajectory,
    /// Closed-loop attitude determination and control.
    Adcs,
    /// Rendezvous/proximity guidance and relative navigation.
    Rpo,
    /// Stateful communication terminal behavior.
    CommsTerminal,
    /// Post-run or sampled visualization trace producer.
    Trace,
    /// Domain extension not modeled by a built-in kind.
    Extension,
}

impl ComponentKind {
    /// Stable serialized component key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Trajectory => "trajectory",
            Self::Adcs => "adcs",
            Self::Rpo => "rpo",
            Self::CommsTerminal => "comms_terminal",
            Self::Trace => "trace",
            Self::Extension => "extension",
        }
    }
}

/// Scheduler phase used for deterministic in-lane ordering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SimulationPhase {
    /// Environment and shared ephemeris updates.
    Environment,
    /// Sensor measurement generation.
    Sensor,
    /// Navigation or attitude estimation.
    Estimation,
    /// Guidance law updates.
    Guidance,
    /// Controller update.
    Control,
    /// Actuator realization.
    Actuation,
    /// Power accounting.
    Power,
    /// Payload state updates.
    Payload,
    /// Communication terminal state updates.
    CommsTerminal,
    /// Authoritative truth integration; ALWAYS the last executable phase before Trace.
    Integrate,
    /// Trace capture.
    Trace,
}

impl SimulationPhase {
    /// Stable serialized phase key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Environment => "environment",
            Self::Sensor => "sensor",
            Self::Estimation => "estimation",
            Self::Guidance => "guidance",
            Self::Control => "control",
            Self::Actuation => "actuation",
            Self::Power => "power",
            Self::Payload => "payload",
            Self::CommsTerminal => "comms_terminal",
            Self::Integrate => "integrate",
            Self::Trace => "trace",
        }
    }
}

/// Typed object-state channel advertised by component contracts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum StateChannel {
    /// Authoritative physical state for the simulated object.
    ObjectState,
    /// Translational trajectory/state history.
    Trajectory,
    /// Maneuver execution metadata.
    Maneuver,
    /// Actuator or guidance commands visible to dynamics components.
    Actuation,
    /// Attitude truth or ADCS telemetry.
    Attitude,
    /// Relative navigation/RPO telemetry.
    RelativeMotion,
    /// Power state.
    Power,
    /// Communication terminal state.
    Comms,
    /// Payload state.
    Payload,
    /// Events emitted during execution.
    Events,
    /// Diagnostics and execution metadata.
    Diagnostics,
    /// Visualization trace records.
    Trace,
}

impl StateChannel {
    /// Stable serialized channel key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ObjectState => "object_state",
            Self::Trajectory => "trajectory",
            Self::Maneuver => "maneuver",
            Self::Actuation => "actuation",
            Self::Attitude => "attitude",
            Self::RelativeMotion => "relative_motion",
            Self::Power => "power",
            Self::Comms => "comms",
            Self::Payload => "payload",
            Self::Events => "events",
            Self::Diagnostics => "diagnostics",
            Self::Trace => "trace",
        }
    }
}

/// Time boundary a component requires when reading a state channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum StateReadTiming {
    /// Read the newest state committed before the component phase begins.
    LatestAvailable,
    /// Read a state value produced earlier in the current scheduler tick.
    SameTick,
}

/// Kernel-visible local state read dependency.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct StateReadDependency {
    channel: StateChannel,
    timing: StateReadTiming,
}

impl StateReadDependency {
    /// Build a latest-available read dependency.
    pub fn new(channel: StateChannel) -> Self {
        Self {
            channel,
            timing: StateReadTiming::LatestAvailable,
        }
    }

    /// Build a same-tick read dependency.
    pub fn same_tick(channel: StateChannel) -> Self {
        Self {
            channel,
            timing: StateReadTiming::SameTick,
        }
    }

    /// State channel read by the component.
    pub fn channel(self) -> StateChannel {
        self.channel
    }

    /// Required read timing boundary.
    pub fn timing(self) -> StateReadTiming {
        self.timing
    }
}

/// Kernel-visible read dependency on another simulation object's state.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CrossObjectStateRead {
    object_id: String,
    channel: StateChannel,
    timing: StateReadTiming,
}

impl CrossObjectStateRead {
    /// Build a cross-object state read dependency.
    pub fn new(object_id: impl Into<String>, channel: StateChannel) -> Self {
        Self {
            object_id: object_id.into(),
            channel,
            timing: StateReadTiming::LatestAvailable,
        }
    }

    /// Build a cross-object dependency that requires a same-tick producer.
    pub fn new_same_tick(object_id: impl Into<String>, channel: StateChannel) -> Self {
        Self {
            object_id: object_id.into(),
            channel,
            timing: StateReadTiming::SameTick,
        }
    }

    /// Source object id read by the component.
    pub fn object_id(&self) -> &str {
        &self.object_id
    }

    /// Source state channel read by the component.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Required read timing boundary.
    pub fn timing(&self) -> StateReadTiming {
        self.timing
    }
}

/// Execution metadata declared by every kernel component.
#[derive(Debug, Clone)]
pub struct ComponentContract {
    id: String,
    kind: ComponentKind,
    phase: SimulationPhase,
    cadence: ComponentCadence,
    reads: Vec<StateChannel>,
    read_dependencies: Vec<StateReadDependency>,
    cross_object_reads: Vec<CrossObjectStateRead>,
    writes: Vec<StateChannel>,
    sub_cadence: Option<std::num::NonZeroU32>,
    seeds_tick_zero_trajectory: bool,
}

impl ComponentContract {
    /// Build a component contract.
    pub fn new(
        id: impl Into<String>,
        kind: ComponentKind,
        phase: SimulationPhase,
        cadence: ComponentCadence,
        reads: Vec<StateChannel>,
        writes: Vec<StateChannel>,
    ) -> Self {
        let read_dependencies = reads
            .iter()
            .copied()
            .map(StateReadDependency::new)
            .collect();
        Self {
            id: id.into(),
            kind,
            phase,
            cadence,
            reads,
            read_dependencies,
            cross_object_reads: Vec::new(),
            writes,
            sub_cadence: None,
            seeds_tick_zero_trajectory: false,
        }
    }

    /// Declare that this component's compile-time seed hook stages a tick-0
    /// `Trajectory` interval (`[t_0, t_1]`) plus one-interval lookahead, so a
    /// latest-available `Trajectory` read is satisfiable at every tick even
    /// when this producer's phase runs after the reader's.
    ///
    /// Only a command-free dynamics component can make this guarantee;
    /// live-input dynamics lanes commit `[t_k, t_{k+1}]` during tick k, so at
    /// tick 0 no interval exists yet.
    pub fn with_tick_zero_trajectory_seed(mut self) -> Self {
        self.seeds_tick_zero_trajectory = true;
        self
    }

    /// Declare an interior sub-cadence for this component: it samples or
    /// integrates `samples_per_tick` interior points per kernel control tick.
    ///
    /// The compiler records it on the
    /// [`ClockPlan`](crate::simulation::kernel::clock::ClockPlan) via
    /// `declare_sub_cadence` and folds the lane's declarations into the
    /// dynamics interval `t_eval`, so published dense trajectory intervals
    /// contain the declared interior sample grid.
    pub fn with_sub_cadence(mut self, samples_per_tick: std::num::NonZeroU32) -> Self {
        self.sub_cadence = Some(samples_per_tick);
        self
    }

    /// Require same-tick state for the listed local channels.
    pub fn with_same_tick_reads(mut self, reads: Vec<StateChannel>) -> Self {
        for channel in reads {
            if !self.reads.contains(&channel) {
                self.reads.push(channel);
            }
            if let Some(dependency) = self
                .read_dependencies
                .iter_mut()
                .find(|dependency| dependency.channel == channel)
            {
                dependency.timing = StateReadTiming::SameTick;
            } else {
                self.read_dependencies
                    .push(StateReadDependency::same_tick(channel));
            }
        }
        self
    }

    /// Attach cross-object read dependencies to this component contract.
    pub fn with_cross_object_reads(mut self, reads: Vec<CrossObjectStateRead>) -> Self {
        self.cross_object_reads = reads;
        self
    }

    /// Stable component id within one object lane.
    pub fn id(&self) -> &str {
        &self.id
    }

    /// Component family.
    pub fn kind(&self) -> ComponentKind {
        self.kind
    }

    /// Scheduler phase.
    pub fn phase(&self) -> SimulationPhase {
        self.phase
    }

    /// Component cadence declaration.
    pub fn cadence(&self) -> ComponentCadence {
        self.cadence
    }

    /// State channels read by the component.
    pub fn reads(&self) -> &[StateChannel] {
        &self.reads
    }

    /// Local state read dependencies declared by the component.
    pub fn read_dependencies(&self) -> &[StateReadDependency] {
        &self.read_dependencies
    }

    /// State channels read from other simulation objects.
    pub fn cross_object_reads(&self) -> &[CrossObjectStateRead] {
        &self.cross_object_reads
    }

    /// State channels written by the component.
    pub fn writes(&self) -> &[StateChannel] {
        &self.writes
    }

    /// Declared interior sub-cadence, when the component samples or integrates
    /// more than once per kernel control tick.
    ///
    /// Recorded on the
    /// [`ClockPlan`](crate::simulation::kernel::clock::ClockPlan) and folded
    /// into the lane dynamics interval `t_eval` by the compiler.
    pub fn sub_cadence(&self) -> Option<std::num::NonZeroU32> {
        self.sub_cadence
    }

    /// Whether this component stages a tick-0 `Trajectory` interval (plus
    /// one-interval lookahead) at compile time. See
    /// [`Self::with_tick_zero_trajectory_seed`].
    pub fn seeds_tick_zero_trajectory(&self) -> bool {
        self.seeds_tick_zero_trajectory
    }
}

/// Component cadence relative to the simulation time authority.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ComponentCadence {
    /// Component materializes during finalization.
    Finalize,
    /// Component runs once per kernel control tick.
    ControlTick { dt_s: f64, tick_count: usize },
    /// Component observes output samples only.
    OutputSample,
}

/// One scheduler tick in the shared kernel time authority.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimulationTick {
    /// Zero-based kernel tick index.
    pub index: usize,
    /// Time at the start of this tick, seconds in the run's simulation timebase.
    pub time_s: f64,
}

/// Read context visible to a component during one scheduler tick.
#[derive(Debug, Clone, Copy)]
pub struct SimulationTickContext<'a> {
    tick: SimulationTick,
    local_state: &'a ObjectStateSnapshot,
    simulation_state: &'a SimulationStateSnapshot,
}

impl<'a> SimulationTickContext<'a> {
    pub(crate) fn new(
        tick: SimulationTick,
        local_state: &'a ObjectStateSnapshot,
        simulation_state: &'a SimulationStateSnapshot,
    ) -> Self {
        Self {
            tick,
            local_state,
            simulation_state,
        }
    }

    /// Current shared scheduler tick.
    pub fn tick(self) -> SimulationTick {
        self.tick
    }

    /// Local object state captured at the current phase barrier.
    pub fn local_state(self) -> &'a ObjectStateSnapshot {
        self.local_state
    }

    /// Simulation-wide latest-value snapshot captured at the current phase barrier.
    pub fn simulation_state(self) -> &'a SimulationStateSnapshot {
        self.simulation_state
    }
}

/// Executable simulation component.
pub trait SimulationComponent: Send {
    /// Static scheduler contract for this component.
    fn contract(&self) -> &ComponentContract;

    /// Stage compile-time seed products before the first kernel tick.
    ///
    /// Invoked once by the compiler right after the kernel seeds the lane's
    /// initial object state. A command-free dynamics component uses this to
    /// stage its tick-0 products (`sample(t_0)`, the dense interval
    /// `[t_0, t_1]`, and a buffered `t_1` sample) so a one-interval lookahead
    /// keeps the latest committed interval equal to `[t_k, t_{k+1}]` at every
    /// phase of tick k. The default is a no-op.
    ///
    /// `state` is the lane store after the kernel's initial object-state seed,
    /// so a dynamics component can avoid re-publishing `t_0` object state.
    fn seed(
        &mut self,
        _state: &ObjectStateStore,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        Ok(())
    }

    /// Advance one kernel control tick and stage any state updates.
    fn tick(
        &mut self,
        _context: SimulationTickContext<'_>,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        Ok(false)
    }

    /// Finalize this component and stage final state/output writes.
    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()>;
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroU32;

    use super::*;

    fn sample_contract() -> ComponentContract {
        ComponentContract::new(
            "adcs",
            ComponentKind::Adcs,
            SimulationPhase::Control,
            ComponentCadence::ControlTick {
                dt_s: 1.0,
                tick_count: 10,
            },
            vec![StateChannel::ObjectState],
            vec![StateChannel::Actuation],
        )
    }

    #[test]
    fn sub_cadence_defaults_to_none() {
        assert_eq!(sample_contract().sub_cadence(), None);
    }

    #[test]
    fn with_sub_cadence_records_declaration() {
        let contract = sample_contract().with_sub_cadence(NonZeroU32::new(4).unwrap());
        assert_eq!(contract.sub_cadence(), NonZeroU32::new(4));
    }

    #[test]
    fn with_sub_cadence_does_not_disturb_other_fields() {
        let contract = sample_contract().with_sub_cadence(NonZeroU32::new(3).unwrap());
        assert_eq!(contract.kind(), ComponentKind::Adcs);
        assert_eq!(contract.phase(), SimulationPhase::Control);
        assert_eq!(contract.reads(), &[StateChannel::ObjectState]);
        assert_eq!(contract.writes(), &[StateChannel::Actuation]);
    }
}
