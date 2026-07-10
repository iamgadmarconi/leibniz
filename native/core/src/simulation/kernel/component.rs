//! Component contracts for the spacecraft-centered simulation kernel.
//!
//! Components are the only executable domain units inside the kernel. They
//! declare exact producer, quantity, payload, and timing ports for every read
//! and write so scheduling stays explicit and cross-domain coupling does not
//! become hidden service-to-service calls.

use std::sync::Arc;

use super::{
    environment::ResolvedSimulationEnvironment,
    state::{
        ActuatorCommandSample, EventArmingSample, LocatedEventSample, ObjectStateSample,
        ObjectStateSnapshot, ObjectStateStore, SimulationStateSnapshot, StatePort, StateRecord,
        TrajectoryInterval, TranslationalCommandSample,
    },
    unit_of_work::StateUnitOfWork,
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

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
}

impl ComponentKind {
    /// Stable serialized component key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Trajectory => "trajectory",
            Self::Adcs => "adcs",
            Self::Rpo => "rpo",
            Self::CommsTerminal => "comms_terminal",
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
    /// Authoritative truth integration; always the last executable phase.
    Integrate,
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
        }
    }
}

/// Time boundary a component requires when reading a state channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum StateReadTiming {
    /// Read the newest state committed before the component phase begins.
    LatestAvailable,
    /// Read a state value produced earlier in the current scheduler tick.
    SameTick,
}

/// Kernel-visible local state read dependency.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct StateReadDependency {
    port: StatePort,
    timing: StateReadTiming,
}

impl StateReadDependency {
    /// Build a latest-available read dependency.
    pub fn new(port: StatePort) -> Self {
        Self {
            port,
            timing: StateReadTiming::LatestAvailable,
        }
    }

    /// Build a same-tick read dependency.
    pub fn same_tick(port: StatePort) -> Self {
        Self {
            port,
            timing: StateReadTiming::SameTick,
        }
    }

    /// Exact state port read by the component.
    pub fn port(&self) -> &StatePort {
        &self.port
    }

    /// State channel read by the component.
    pub fn channel(&self) -> StateChannel {
        self.port.channel()
    }

    /// Required read timing boundary.
    pub fn timing(&self) -> StateReadTiming {
        self.timing
    }
}

/// Kernel-visible read dependency on another simulation object's state.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct CrossObjectStateRead {
    object_id: String,
    port: StatePort,
    timing: StateReadTiming,
}

impl CrossObjectStateRead {
    /// Build a cross-object state read dependency.
    pub fn new(object_id: impl Into<String>, port: StatePort) -> Self {
        Self {
            object_id: object_id.into(),
            port,
            timing: StateReadTiming::LatestAvailable,
        }
    }

    /// Build a cross-object dependency that requires a same-tick producer.
    #[cfg(test)]
    pub fn new_same_tick(object_id: impl Into<String>, port: StatePort) -> Self {
        Self {
            object_id: object_id.into(),
            port,
            timing: StateReadTiming::SameTick,
        }
    }

    /// Source object id read by the component.
    pub fn object_id(&self) -> &str {
        &self.object_id
    }

    /// Source state channel read by the component.
    pub fn channel(&self) -> StateChannel {
        self.port.channel()
    }

    /// Exact state port read on the source object.
    pub fn port(&self) -> &StatePort {
        &self.port
    }

    /// Required read timing boundary.
    pub fn timing(&self) -> StateReadTiming {
        self.timing
    }
}

/// Execution metadata declared by every kernel component.
#[derive(Debug, Clone)]
pub(crate) struct ComponentContract {
    id: Arc<str>,
    kind: ComponentKind,
    phase: SimulationPhase,
    cadence: ComponentCadence,
    read_dependencies: Arc<[StateReadDependency]>,
    cross_object_reads: Arc<[CrossObjectStateRead]>,
    writes: Arc<[StatePort]>,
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
        reads: Vec<StateReadDependency>,
        writes: Vec<StatePort>,
    ) -> Self {
        Self {
            id: Arc::from(id.into()),
            kind,
            phase,
            cadence,
            read_dependencies: Arc::from(reads),
            cross_object_reads: Arc::from(Vec::new()),
            writes: Arc::from(writes),
            sub_cadence: None,
            seeds_tick_zero_trajectory: false,
        }
    }

    /// Declare that this component's execution seed hook stages a tick-0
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
    /// The compiler folds the lane's declarations (LCM across components)
    /// into the dynamics interval `t_eval`, so published dense trajectory
    /// intervals contain the declared interior sample grid.
    pub fn with_sub_cadence(mut self, samples_per_tick: std::num::NonZeroU32) -> Self {
        self.sub_cadence = Some(samples_per_tick);
        self
    }

    /// Require same-tick state for the listed local channels.
    pub fn with_same_tick_reads(mut self, reads: Vec<StatePort>) -> Self {
        let mut dependencies = self.read_dependencies.to_vec();
        for port in reads {
            if let Some(dependency) = dependencies
                .iter_mut()
                .find(|dependency| dependency.port == port)
            {
                dependency.timing = StateReadTiming::SameTick;
            } else {
                dependencies.push(StateReadDependency::same_tick(port));
            }
        }
        self.read_dependencies = Arc::from(dependencies);
        self
    }

    /// Attach cross-object read dependencies to this component contract.
    pub fn with_cross_object_reads(mut self, reads: Vec<CrossObjectStateRead>) -> Self {
        self.cross_object_reads = Arc::from(reads);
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

    /// Local state read dependencies declared by the component.
    pub fn read_dependencies(&self) -> &[StateReadDependency] {
        &self.read_dependencies
    }

    /// State channels read from other simulation objects.
    pub fn cross_object_reads(&self) -> &[CrossObjectStateRead] {
        &self.cross_object_reads
    }

    /// State channels written by the component.
    pub fn writes(&self) -> &[StatePort] {
        &self.writes
    }

    /// Whether this contract writes any exact port on `channel`.
    pub fn writes_channel(&self, channel: StateChannel) -> bool {
        self.writes.iter().any(|port| port.channel() == channel)
    }

    pub(crate) fn reader_scope(&self) -> ComponentReaderScope {
        ComponentReaderScope {
            component_id: Arc::clone(&self.id),
            local_reads: Arc::clone(&self.read_dependencies),
            cross_object_reads: Arc::clone(&self.cross_object_reads),
        }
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

#[derive(Debug, Clone)]
pub(crate) struct ComponentReaderScope {
    component_id: Arc<str>,
    local_reads: Arc<[StateReadDependency]>,
    cross_object_reads: Arc<[CrossObjectStateRead]>,
}

#[derive(Debug, Clone, Copy)]
enum StateReaderSource<'a> {
    Store(&'a ObjectStateStore),
    Snapshot(&'a ObjectStateSnapshot),
}

impl<'a> StateReaderSource<'a> {
    fn latest(self, port: &StatePort) -> Option<&'a StateRecord> {
        match self {
            Self::Store(state) => state.latest(port.key()),
            Self::Snapshot(state) => state.latest(port.key()),
        }
    }

    fn located_event_samples(self) -> &'a [Arc<LocatedEventSample>] {
        match self {
            Self::Store(state) => state.located_event_samples(),
            Self::Snapshot(state) => state.located_event_samples(),
        }
    }

    fn valid_until_s(self) -> Option<f64> {
        match self {
            Self::Store(state) => state.valid_until_s(),
            Self::Snapshot(state) => state.valid_until_s(),
        }
    }

    fn is_valid_at(self, time_s: f64) -> bool {
        match self {
            Self::Store(state) => state.is_valid_at(time_s),
            Self::Snapshot(state) => state.is_valid_at(time_s),
        }
    }
}

#[derive(Debug, Clone)]
enum ReaderLocation {
    Local,
    CrossObject(String),
}

/// Exact, contract-scoped read capability handed to one component.
#[derive(Debug, Clone)]
pub(crate) struct ComponentStateReader<'a> {
    scope: ComponentReaderScope,
    location: ReaderLocation,
    source: StateReaderSource<'a>,
}

impl<'a> ComponentStateReader<'a> {
    pub(crate) fn from_store(scope: ComponentReaderScope, state: &'a ObjectStateStore) -> Self {
        Self {
            scope,
            location: ReaderLocation::Local,
            source: StateReaderSource::Store(state),
        }
    }

    fn from_snapshot(
        scope: ComponentReaderScope,
        location: ReaderLocation,
        state: &'a ObjectStateSnapshot,
    ) -> Self {
        Self {
            scope,
            location,
            source: StateReaderSource::Snapshot(state),
        }
    }

    fn require_declared(&self, port: &StatePort) -> LeibnizResult<()> {
        let declared = match &self.location {
            ReaderLocation::Local => self
                .scope
                .local_reads
                .iter()
                .any(|dependency| dependency.port() == port),
            ReaderLocation::CrossObject(object_id) => {
                self.scope.cross_object_reads.iter().any(|dependency| {
                    dependency.object_id() == object_id && dependency.port() == port
                })
            }
        };
        if declared {
            return Ok(());
        }
        let location = match &self.location {
            ReaderLocation::Local => "local object".to_string(),
            ReaderLocation::CrossObject(object_id) => format!("object '{object_id}'"),
        };
        Err(LeibnizError::runtime(format!(
            "component '{}' attempted an undeclared read from {location}: {}",
            self.scope.component_id,
            port.describe()
        )))
    }

    /// Require the source lane to remain physically valid at `time_s`.
    ///
    /// Cross-lane consumers call this before using sampled state or an
    /// interval that reaches into `time_s`; it prevents a terminated lane's
    /// final state from masquerading as live state on later shared ticks.
    pub(crate) fn require_lane_valid_at(&self, time_s: f64) -> LeibnizResult<()> {
        if self.source.is_valid_at(time_s) {
            return Ok(());
        }
        let location = match &self.location {
            ReaderLocation::Local => "local object".to_string(),
            ReaderLocation::CrossObject(object_id) => format!("object '{object_id}'"),
        };
        let valid_until_s = self
            .source
            .valid_until_s()
            .expect("an invalid finite-time lane read must have a validity boundary");
        Err(LeibnizError::runtime(format!(
            "component '{}' cannot consume {location} state at {time_s} s: the lane is valid only through {valid_until_s} s",
            self.scope.component_id
        )))
    }

    fn latest_typed<T>(&self, port: &StatePort) -> LeibnizResult<Option<&'a T>>
    where
        T: 'static,
    {
        self.require_declared(port)?;
        let requested_payload = std::any::type_name::<T>();
        if requested_payload != port.payload_type_name() {
            return Err(LeibnizError::runtime(format!(
                "component '{}' read port {} as payload '{}'; the port declares '{}'",
                self.scope.component_id,
                port.describe(),
                requested_payload,
                port.payload_type_name()
            )));
        }
        let Some(record) = self.source.latest(port) else {
            return Ok(None);
        };
        if record.provenance().component_id.as_ref() != port.producer_id() {
            return Err(LeibnizError::runtime(format!(
                "component '{}' read {} but the latest record was produced by '{}'",
                self.scope.component_id,
                port.describe(),
                record.provenance().component_id
            )));
        }
        if record.value().port_payload_type_name() != port.payload_type_name() {
            return Err(LeibnizError::runtime(format!(
                "component '{}' read {} but the latest record stores payload '{}'",
                self.scope.component_id,
                port.describe(),
                record.value().port_payload_type_name()
            )));
        }
        record.payload::<T>().map(Some).ok_or_else(|| {
            LeibnizError::runtime(format!(
                "component '{}' could not materialize declared read payload '{}'",
                self.scope.component_id,
                port.payload_type_name()
            ))
        })
    }

    pub(crate) fn latest_object_state_sample(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a ObjectStateSample>> {
        self.latest_typed(&StatePort::object_state(producer_id))
    }

    pub(crate) fn latest_trajectory_interval(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a TrajectoryInterval>> {
        self.latest_typed(&StatePort::trajectory_interval(producer_id))
    }

    pub(crate) fn latest_actuator_command_sample(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a ActuatorCommandSample>> {
        self.latest_typed(&StatePort::actuator_command(producer_id))
    }

    pub(crate) fn latest_translational_command_sample(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a TranslationalCommandSample>> {
        self.latest_typed(&StatePort::translational_command(producer_id))
    }

    pub(crate) fn latest_event_arming_sample(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a EventArmingSample>> {
        self.latest_typed(&StatePort::event_arming(producer_id))
    }

    pub(crate) fn located_event_samples(
        &self,
        producer_id: &str,
    ) -> LeibnizResult<&'a [Arc<LocatedEventSample>]> {
        self.require_declared(&StatePort::located_event(producer_id))?;
        Ok(self.source.located_event_samples())
    }
}

/// Cross-object reader scoped to one component's declared dependencies.
#[derive(Debug, Clone)]
pub(crate) struct SimulationStateReader<'a> {
    scope: ComponentReaderScope,
    state: &'a SimulationStateSnapshot,
}

impl<'a> SimulationStateReader<'a> {
    pub(crate) fn object_state(
        &self,
        object_id: &str,
    ) -> LeibnizResult<Option<ComponentStateReader<'a>>> {
        if !self
            .scope
            .cross_object_reads
            .iter()
            .any(|dependency| dependency.object_id() == object_id)
        {
            return Err(LeibnizError::runtime(format!(
                "component '{}' attempted an undeclared cross-object read from object '{}'",
                self.scope.component_id, object_id
            )));
        }
        Ok(self.state.object_state(object_id).map(|state| {
            ComponentStateReader::from_snapshot(
                self.scope.clone(),
                ReaderLocation::CrossObject(object_id.to_string()),
                state,
            )
        }))
    }

    #[cfg(test)]
    pub(crate) fn latest_trajectory_interval(
        &self,
        object_id: &str,
        producer_id: &str,
    ) -> LeibnizResult<Option<&'a TrajectoryInterval>> {
        let Some(reader) = self.object_state(object_id)? else {
            return Ok(None);
        };
        reader.latest_trajectory_interval(producer_id)
    }
}

/// Component cadence relative to the simulation time authority.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum ComponentCadence {
    /// Component runs once per kernel control tick.
    ControlTick { dt_s: f64, tick_count: usize },
    /// Component observes output samples only.
    OutputSample,
}

/// One scheduler tick in the shared kernel time authority.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SimulationTick {
    /// Zero-based kernel tick index.
    pub index: usize,
    /// Time at the start of this tick, seconds in the run's simulation timebase.
    pub time_s: f64,
}

/// Read context visible to a component during one scheduler tick.
#[derive(Debug, Clone)]
pub(crate) struct SimulationTickContext<'a> {
    tick: SimulationTick,
    reader_scope: ComponentReaderScope,
    local_state: &'a ObjectStateSnapshot,
    simulation_state: &'a SimulationStateSnapshot,
}

impl<'a> SimulationTickContext<'a> {
    pub(crate) fn new(
        tick: SimulationTick,
        reader_scope: ComponentReaderScope,
        local_state: &'a ObjectStateSnapshot,
        simulation_state: &'a SimulationStateSnapshot,
    ) -> Self {
        Self {
            tick,
            reader_scope,
            local_state,
            simulation_state,
        }
    }

    /// Current shared scheduler tick.
    pub fn tick(&self) -> SimulationTick {
        self.tick
    }

    /// Local object state captured at the current phase barrier.
    pub fn local_state(&self) -> ComponentStateReader<'a> {
        ComponentStateReader::from_snapshot(
            self.reader_scope.clone(),
            ReaderLocation::Local,
            self.local_state,
        )
    }

    /// Simulation-wide latest-value snapshot captured at the current phase barrier.
    pub fn simulation_state(&self) -> SimulationStateReader<'a> {
        SimulationStateReader {
            scope: self.reader_scope.clone(),
            state: self.simulation_state,
        }
    }
}

/// Explicit result of one component tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ComponentTickOutcome {
    /// The component remains eligible for its next scheduled cadence tick.
    Continue,
    /// The component completed early; the lane may continue without reticking it.
    Complete,
    /// The component terminated the entire lane.
    LaneTerminated,
}

/// Executable simulation component.
pub(crate) trait SimulationComponent: Send {
    /// Static scheduler contract for this component.
    fn contract(&self) -> &ComponentContract;

    /// Initialize execution-only runtime state immediately before seeding.
    ///
    /// Kernel compilation may assemble and validate immutable plans, but it
    /// must not initialize stateful FSW pipelines, resolve runtime providers,
    /// or integrate truth. Those operations begin here, after the caller has
    /// explicitly entered [`crate::simulation::Simulation::run`]. The default
    /// is a no-op for components whose prepared representation is already
    /// execution-ready.
    fn initialize(
        &mut self,
        _environment: &ResolvedSimulationEnvironment,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        Ok(())
    }

    /// Stage execution seed products before the first kernel tick.
    ///
    /// Invoked exactly once by the scheduler right after the kernel-seeded
    /// initial object state enters execution. A command-free dynamics
    /// component uses this to stage its tick-0 products (`sample(t_0)`, the
    /// dense interval `[t_0, t_1]`, and a buffered `t_1` sample) so a one-interval lookahead
    /// keeps the latest committed interval equal to `[t_k, t_{k+1}]` at every
    /// phase of tick k. The default is a no-op.
    ///
    /// `state` is the lane store after the kernel's initial object-state seed,
    /// so a dynamics component can avoid re-publishing `t_0` object state.
    fn seed(
        &mut self,
        _state: ComponentStateReader<'_>,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        Ok(())
    }

    /// Advance one kernel control tick and stage any state updates.
    fn tick(
        &mut self,
        _context: SimulationTickContext<'_>,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<ComponentTickOutcome> {
        Ok(ComponentTickOutcome::Continue)
    }

    /// Consume and finalize this component, staging final state/output writes.
    ///
    /// Consuming `Box<Self>` makes exactly-once finalization structural: only
    /// the scheduler owns the box and it can take that box only once.
    fn finalize(
        self: Box<Self>,
        state: ComponentStateReader<'_>,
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
            vec![StateReadDependency::new(StatePort::object_state(
                "trajectory",
            ))],
            vec![StatePort::actuator_command("adcs")],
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
        assert_eq!(
            contract.read_dependencies(),
            &[StateReadDependency::new(StatePort::object_state(
                "trajectory"
            ))]
        );
        assert_eq!(contract.writes(), &[StatePort::actuator_command("adcs")]);
    }

    #[test]
    fn kernel_vocabulary_contains_only_executable_component_kinds_phases_channels_and_cadences() {
        let production_prefix = |source: &'static str| {
            source
                .split("\n#[cfg(test)]")
                .next()
                .expect("production source prefix")
        };
        for (source_name, source, forbidden) in [
            (
                "component.rs",
                production_prefix(include_str!("component.rs")),
                &[
                    "ComponentKind::Trace",
                    "SimulationPhase::Trace",
                    "StateChannel::Trace",
                    "ComponentCadence::Finalize",
                ][..],
            ),
            (
                "compile.rs",
                production_prefix(include_str!("compile.rs")),
                &["ComponentCadence::Finalize"][..],
            ),
            (
                "lane.rs",
                production_prefix(include_str!("lane.rs")),
                &["ComponentCadence::Finalize"][..],
            ),
            ("kernel/mod.rs", include_str!("mod.rs"), &["mod trace"][..]),
        ] {
            for spelling in forbidden {
                assert!(
                    !source.contains(spelling),
                    "{source_name} reintroduced non-executable vocabulary {spelling:?}",
                );
            }
        }

        assert_eq!(
            [
                ComponentKind::Trajectory,
                ComponentKind::Adcs,
                ComponentKind::Rpo,
                ComponentKind::CommsTerminal,
            ]
            .map(ComponentKind::as_str),
            ["trajectory", "adcs", "rpo", "comms_terminal"],
        );
        assert_eq!(
            [
                SimulationPhase::Environment,
                SimulationPhase::Sensor,
                SimulationPhase::Estimation,
                SimulationPhase::Guidance,
                SimulationPhase::Control,
                SimulationPhase::Actuation,
                SimulationPhase::Power,
                SimulationPhase::Payload,
                SimulationPhase::CommsTerminal,
                SimulationPhase::Integrate,
            ]
            .map(SimulationPhase::as_str),
            [
                "environment",
                "sensor",
                "estimation",
                "guidance",
                "control",
                "actuation",
                "power",
                "payload",
                "comms_terminal",
                "integrate",
            ],
        );
        assert_eq!(
            [
                StateChannel::ObjectState,
                StateChannel::Trajectory,
                StateChannel::Maneuver,
                StateChannel::Actuation,
                StateChannel::Attitude,
                StateChannel::RelativeMotion,
                StateChannel::Power,
                StateChannel::Comms,
                StateChannel::Payload,
                StateChannel::Events,
                StateChannel::Diagnostics,
            ]
            .map(StateChannel::as_str),
            [
                "object_state",
                "trajectory",
                "maneuver",
                "actuation",
                "attitude",
                "relative_motion",
                "power",
                "comms",
                "payload",
                "events",
                "diagnostics",
            ],
        );

        let cadence_tags = [
            ComponentCadence::ControlTick {
                dt_s: 1.0,
                tick_count: 1,
            },
            ComponentCadence::OutputSample,
        ]
        .map(|cadence| match cadence {
            ComponentCadence::ControlTick { .. } => "control_tick",
            ComponentCadence::OutputSample => "output_sample",
        });
        assert_eq!(cadence_tags, ["control_tick", "output_sample"]);
    }
}
