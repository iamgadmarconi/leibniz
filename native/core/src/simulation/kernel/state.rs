//! Typed per-object state store for simulation kernel lanes.

use std::{
    any::Any,
    collections::{BTreeMap, BTreeSet},
    fmt,
    sync::Arc,
};

use super::component::{ComponentKind, SimulationPhase, StateChannel};
use crate::{
    dynamics::{
        attitude::ActuatorCommands,
        dynamics::{
            cache::CacheStats, perturbations::diagnostics::AccelDiagnostics,
            providers::ProviderCacheStats,
        },
        propagation::{ManeuverExecutionReport, service::EventOutcome},
        rpo::TranslationalCommand,
        trajectory::Trajectory,
    },
    mission::spacecraft::SpacecraftState,
};

const TRAJECTORY_QUANTITY: &str = "trajectory";
const OBJECT_STATE_QUANTITY: &str = "object_state";
const TRAJECTORY_SAMPLE_QUANTITY: &str = "sample";
const TRAJECTORY_INTERVAL_QUANTITY: &str = "interval";
const EVENT_QUANTITY: &str = "event";
const MANEUVER_REPORT_QUANTITY: &str = "maneuver_report";
const ACTUATOR_COMMAND_QUANTITY: &str = "actuator_command";
const TRANSLATIONAL_COMMAND_QUANTITY: &str = "translational_command";
const LOCATED_EVENT_QUANTITY: &str = "located_event";
const EVENT_ARMING_QUANTITY: &str = "event_arming";
const ACCEL_DIAGNOSTICS_QUANTITY: &str = "accel_diagnostics";
const PROVIDER_CACHE_STATS_QUANTITY: &str = "provider_cache_stats";
const EGM_CACHE_STATS_QUANTITY: &str = "egm_cache_stats";
const COMPONENT_OUTPUT_QUANTITY: &str = "component_output";
const COMPONENT_STATE_QUANTITY: &str = "state";

trait ErasedPayload: Any + Send + Sync + fmt::Debug {
    fn as_any(&self) -> &dyn Any;
    fn type_name(&self) -> &'static str;
}

impl<T> ErasedPayload for T
where
    T: Any + Send + Sync + fmt::Debug,
{
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn type_name(&self) -> &'static str {
        std::any::type_name::<T>()
    }
}

/// Final payload produced by one simulation component.
#[derive(Clone)]
pub struct ComponentOutput {
    component_id: String,
    kind: ComponentKind,
    channel: StateChannel,
    payload: Arc<dyn ErasedPayload>,
}

impl ComponentOutput {
    /// Build a generic component output over a typed payload.
    pub fn new<T>(
        component_id: impl Into<String>,
        kind: ComponentKind,
        channel: StateChannel,
        payload: T,
    ) -> Self
    where
        T: Any + Send + Sync + fmt::Debug,
    {
        Self {
            component_id: component_id.into(),
            kind,
            channel,
            payload: Arc::new(payload),
        }
    }

    /// Stable component id that produced this output.
    pub fn component_id(&self) -> &str {
        &self.component_id
    }

    /// Component family represented by this output.
    pub fn kind(&self) -> ComponentKind {
        self.kind
    }

    /// State channel represented by this output.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Concrete Rust payload type name.
    pub fn payload_type_name(&self) -> &'static str {
        self.payload.as_ref().type_name()
    }

    /// Borrow the output payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        self.payload.as_ref().as_any().downcast_ref::<T>()
    }
}

impl fmt::Debug for ComponentOutput {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ComponentOutput")
            .field("component_id", &self.component_id)
            .field("kind", &self.kind)
            .field("channel", &self.channel)
            .field("payload_type", &self.payload_type_name())
            .field("payload", &self.payload)
            .finish()
    }
}

/// Stable address for one state channel value inside a spacecraft lane.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct StateKey {
    channel: StateChannel,
    component_id: Option<String>,
    quantity: String,
}

impl StateKey {
    /// Build a state key for a channel-level quantity.
    pub fn new(channel: StateChannel, quantity: impl Into<String>) -> Self {
        Self {
            channel,
            component_id: None,
            quantity: quantity.into(),
        }
    }

    /// Build a state key owned by a specific component.
    pub fn for_component(
        channel: StateChannel,
        component_id: impl Into<String>,
        quantity: impl Into<String>,
    ) -> Self {
        Self {
            channel,
            component_id: Some(component_id.into()),
            quantity: quantity.into(),
        }
    }

    /// The channel this key belongs to.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Optional component owner for this key.
    pub fn component_id(&self) -> Option<&str> {
        self.component_id.as_deref()
    }

    /// Quantity name within the channel.
    pub fn quantity(&self) -> &str {
        &self.quantity
    }

    pub(crate) fn trajectory() -> Self {
        Self::new(StateChannel::Trajectory, TRAJECTORY_QUANTITY)
    }

    pub(crate) fn object_state() -> Self {
        Self::new(StateChannel::ObjectState, OBJECT_STATE_QUANTITY)
    }

    pub(crate) fn trajectory_sample() -> Self {
        Self::new(StateChannel::Trajectory, TRAJECTORY_SAMPLE_QUANTITY)
    }

    pub(crate) fn trajectory_interval() -> Self {
        Self::new(StateChannel::Trajectory, TRAJECTORY_INTERVAL_QUANTITY)
    }

    pub(crate) fn event() -> Self {
        Self::new(StateChannel::Events, EVENT_QUANTITY)
    }

    pub(crate) fn maneuver_report() -> Self {
        Self::new(StateChannel::Maneuver, MANEUVER_REPORT_QUANTITY)
    }

    pub(crate) fn actuator_command(component_id: impl Into<String>) -> Self {
        Self::for_component(
            StateChannel::Actuation,
            component_id,
            ACTUATOR_COMMAND_QUANTITY,
        )
    }

    pub(crate) fn translational_command(component_id: impl Into<String>) -> Self {
        Self::for_component(
            StateChannel::Actuation,
            component_id,
            TRANSLATIONAL_COMMAND_QUANTITY,
        )
    }

    pub(crate) fn located_event() -> Self {
        Self::new(StateChannel::Events, LOCATED_EVENT_QUANTITY)
    }

    pub(crate) fn event_arming(component_id: impl Into<String>) -> Self {
        Self::for_component(StateChannel::Actuation, component_id, EVENT_ARMING_QUANTITY)
    }

    pub(crate) fn accel_diagnostics() -> Self {
        Self::new(StateChannel::Diagnostics, ACCEL_DIAGNOSTICS_QUANTITY)
    }

    pub(crate) fn provider_cache_stats() -> Self {
        Self::new(StateChannel::Diagnostics, PROVIDER_CACHE_STATS_QUANTITY)
    }

    pub(crate) fn egm_cache_stats() -> Self {
        Self::new(StateChannel::Diagnostics, EGM_CACHE_STATS_QUANTITY)
    }

    pub(crate) fn component_output(channel: StateChannel, component_id: impl Into<String>) -> Self {
        Self::for_component(channel, component_id, COMPONENT_OUTPUT_QUANTITY)
    }

    pub(crate) fn component_state(channel: StateChannel, component_id: impl Into<String>) -> Self {
        Self::for_component(channel, component_id, COMPONENT_STATE_QUANTITY)
    }
}

/// One authoritative physical-state sample for a simulated object.
#[derive(Debug, Clone)]
pub struct ObjectStateSample {
    /// Index in the object-state history.
    pub sample_index: usize,
    /// Sample time, seconds.
    pub time_s: f64,
    /// Typed spacecraft state at this sample.
    pub state: SpacecraftState,
}

/// One sampled trajectory state published during kernel execution.
#[derive(Debug, Clone)]
pub struct TrajectorySample {
    /// Index in the trajectory/output history.
    pub sample_index: usize,
    /// Sample time, seconds.
    pub time_s: f64,
    /// Typed spacecraft state at this sample.
    pub state: SpacecraftState,
}

/// One integrated trajectory interval published during kernel execution.
#[derive(Debug, Clone)]
pub struct TrajectoryInterval {
    /// Index in the trajectory interval history.
    pub interval_index: usize,
    /// Inclusive interval start time, seconds.
    pub start_time_s: f64,
    /// Inclusive interval end time, seconds.
    pub end_time_s: f64,
    /// Canonical trajectory segment over `[start_time_s, end_time_s]`.
    pub trajectory: Arc<Trajectory>,
}

/// One actuator command set issued by a component during kernel execution.
#[derive(Debug, Clone)]
pub struct ActuatorCommandSample {
    /// Component id that produced this command set.
    pub component_id: String,
    /// Index in the component's command history.
    pub sample_index: usize,
    /// Command issue time, seconds.
    pub time_s: f64,
    /// Canonical dynamics actuator command payload.
    pub commands: ActuatorCommands,
}

/// One translational guidance command issued by a component during kernel execution.
#[derive(Debug, Clone)]
pub struct TranslationalCommandSample {
    /// Component id that produced this command.
    pub component_id: String,
    /// Index in the component's command history.
    pub sample_index: usize,
    /// Command issue time, seconds.
    pub time_s: f64,
    /// Canonical RPO translational guidance command payload.
    pub command: TranslationalCommand,
    /// Resolved instantaneous inertial delta-v for trajectory realization,
    /// when this command is intended to mutate the authoritative translational
    /// state at the command boundary.
    pub resolved_delta_v_inertial_km_s: Option<[f64; 3]>,
}

/// Sub-tick event located by a lane's dynamics component while integrating one
/// control-tick interval; staged on StateChannel::Events. K4: RPO armed-safety
/// crossings (frozen convention 6 — events are located by dynamics, FSW reacts
/// at the next tick boundary).
#[derive(Debug, Clone)]
pub struct LocatedEventSample {
    /// Tick k whose [t_k, t_{k+1}] segment located the event.
    pub tick_index: usize,
    /// Refined event time t_e, seconds.
    pub time_s: f64,
    /// Domain condition index (RPO safety-condition index).
    pub event_index: usize,
    /// Domain condition id (e.g. "koz[0]").
    pub event_id: String,
    /// Switching-function value (margin) at t_e.
    pub value: f64,
    /// Full lane state vector at t_e (raw, un-renormalized).
    pub state_flat: Vec<f64>,
}

/// Per-tick event-arming declaration published by an FSW component on the
/// Actuation channel: the set of safety-condition indices the lane dynamics
/// must arm as in-segment events for this tick's integration.
#[derive(Debug, Clone)]
pub struct EventArmingSample {
    pub source_component: String,
    pub tick_index: usize,
    pub time_s: f64,
    pub armed_indices: Vec<usize>,
}

/// Component-owned state payload published during kernel execution.
#[derive(Clone)]
pub struct ComponentStateValue {
    payload: Arc<dyn ErasedPayload>,
}

impl ComponentStateValue {
    /// Build a generic component state value over a typed payload.
    pub fn new<T>(payload: T) -> Self
    where
        T: Any + Send + Sync + fmt::Debug,
    {
        Self {
            payload: Arc::new(payload),
        }
    }

    /// Build a vector-valued component state payload.
    pub fn from_numeric_vector(values: Vec<f64>) -> Self {
        Self::new(values)
    }

    /// Concrete Rust payload type name.
    pub fn payload_type_name(&self) -> &'static str {
        self.payload.as_ref().type_name()
    }

    /// Borrow the component-state payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        self.payload.as_ref().as_any().downcast_ref::<T>()
    }

    /// Borrow the numeric vector payload, when this component state is vector-valued.
    pub fn numeric_vector(&self) -> Option<&[f64]> {
        self.payload::<Vec<f64>>().map(Vec::as_slice)
    }
}

impl fmt::Debug for ComponentStateValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ComponentStateValue")
            .field("payload_type", &self.payload_type_name())
            .field("payload", &self.payload)
            .finish()
    }
}

/// One component-owned state sample published during kernel execution.
#[derive(Debug, Clone)]
pub struct ComponentState {
    /// Channel represented by this component sample.
    pub channel: StateChannel,
    /// Component id that owns this state.
    pub component_id: String,
    /// Index in the component's execution history.
    pub sample_index: usize,
    /// Sample time, seconds.
    pub time_s: f64,
    /// Component-native state payload.
    pub value: ComponentStateValue,
}

impl ComponentState {
    /// Build a component-output envelope.
    ///
    /// Component outputs are final result payloads stored through the generic
    /// component-state value path; the state key and record provenance identify
    /// this as a final output rather than a per-tick component state sample.
    pub fn from_component_output(output: ComponentOutput) -> Self {
        Self {
            channel: output.channel(),
            component_id: output.component_id().to_string(),
            sample_index: 0,
            time_s: f64::NAN,
            value: ComponentStateValue::new(output),
        }
    }

    /// Build a numeric vector component-state sample.
    pub fn numeric_vector(
        channel: StateChannel,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
        values: Vec<f64>,
    ) -> Self {
        Self {
            channel,
            component_id: component_id.into(),
            sample_index,
            time_s,
            value: ComponentStateValue::from_numeric_vector(values),
        }
    }

    /// Build a component-state sample over an arbitrary typed payload.
    pub fn new<T>(
        channel: StateChannel,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
        value: T,
    ) -> Self
    where
        T: Any + Send + Sync + fmt::Debug,
    {
        Self {
            channel,
            component_id: component_id.into(),
            sample_index,
            time_s,
            value: ComponentStateValue::new(value),
        }
    }

    /// Concrete Rust payload type name for this component state sample.
    pub fn payload_type_name(&self) -> &'static str {
        self.value.payload_type_name()
    }

    /// Borrow the component-state payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        self.value.payload::<T>()
    }

    /// Borrow the numeric vector payload, when this component state is vector-valued.
    pub fn numeric_vector_values(&self) -> Option<&[f64]> {
        self.value.numeric_vector()
    }
}

/// Compatibility alias for vector-valued component state samples.
pub type ComponentStateSample = ComponentState;

/// Typed payload stored in a simulation state channel.
#[derive(Clone)]
pub struct StateValue {
    channel: StateChannel,
    payload: Arc<dyn ErasedPayload>,
}

impl StateValue {
    /// Build a generic state-channel value over a typed payload.
    pub fn new<T>(channel: StateChannel, payload: T) -> Self
    where
        T: Any + Send + Sync + fmt::Debug,
    {
        Self {
            channel,
            payload: Arc::new(payload),
        }
    }

    /// State channel represented by this value envelope.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Concrete Rust payload type name.
    pub fn payload_type_name(&self) -> &'static str {
        self.payload.as_ref().type_name()
    }

    /// Borrow the state payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        self.payload.as_ref().as_any().downcast_ref::<T>()
    }
}

impl fmt::Debug for StateValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("StateValue")
            .field("channel", &self.channel)
            .field("payload_type", &self.payload_type_name())
            .field("payload", &self.payload)
            .finish()
    }
}

/// Provenance attached to one state-channel write.
#[derive(Debug, Clone, PartialEq)]
pub struct StateProvenance {
    /// Component id that produced the value.
    pub component_id: String,
    /// Scheduler phase in which the value was produced.
    pub phase: SimulationPhase,
    /// Kernel tick index, when produced during a tick.
    pub tick_index: Option<usize>,
    /// Kernel time, when known.
    pub time_s: Option<f64>,
}

impl StateProvenance {
    pub(crate) fn system() -> Self {
        Self {
            component_id: "kernel".to_string(),
            phase: SimulationPhase::Environment,
            tick_index: None,
            time_s: None,
        }
    }
}

/// Stored state value plus write provenance.
#[derive(Debug, Clone)]
pub struct StateRecord {
    value: StateValue,
    provenance: StateProvenance,
}

impl StateRecord {
    /// Borrow the typed value.
    pub fn value(&self) -> &StateValue {
        &self.value
    }

    /// Borrow the stored payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        self.value.payload::<T>()
    }

    /// Borrow write provenance.
    pub fn provenance(&self) -> &StateProvenance {
        &self.provenance
    }
}

/// Public metadata index entry for one generic state-store record.
#[derive(Debug, Clone, PartialEq)]
pub struct StateRecordMetadata {
    channel: StateChannel,
    component_id: Option<String>,
    quantity: String,
    payload_type_name: String,
    provenance: StateProvenance,
    history_index: usize,
}

impl StateRecordMetadata {
    fn new(key: &StateKey, record: &StateRecord, history_index: usize) -> Self {
        Self {
            channel: key.channel(),
            component_id: key.component_id().map(str::to_string),
            quantity: key.quantity().to_string(),
            payload_type_name: record.value().payload_type_name().to_string(),
            provenance: record.provenance().clone(),
            history_index,
        }
    }

    /// State channel represented by this record.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Optional component owner for this state key.
    pub fn component_id(&self) -> Option<&str> {
        self.component_id.as_deref()
    }

    /// Quantity name within the channel.
    pub fn quantity(&self) -> &str {
        &self.quantity
    }

    /// Concrete Rust payload type name stored in the record.
    pub fn payload_type_name(&self) -> &str {
        &self.payload_type_name
    }

    /// Write provenance attached to this record.
    pub fn provenance(&self) -> &StateProvenance {
        &self.provenance
    }

    /// Zero-based index of this record within its key history.
    pub fn history_index(&self) -> usize {
        self.history_index
    }
}

/// K7 (FROZEN): one channel's copy-on-write latest-value map plus its
/// per-channel write version.
///
/// The records map is `Arc`-shared with barrier snapshots; every mutation
/// goes through [`Arc::make_mut`], so a snapshot taken before a write can
/// never observe that write — the phase-barrier isolation invariant now
/// rests on `Arc::make_mut` cloning the map when a snapshot still holds it.
/// No `Weak` reference may ever be created to these `Arc`s (`make_mut` also
/// clones on a nonzero weak count, which would skew the COW instrumentation).
#[derive(Debug, Clone, Default)]
struct ChannelSlot {
    records: Arc<BTreeMap<StateKey, StateRecord>>,
    version: u64,
}

/// Per-object state accumulated by simulation components.
///
/// K7 (FROZEN): the latest-value storage is per-channel copy-on-write — a
/// barrier snapshot is O(channels-in-scope) `Arc` clones, never a deep clone
/// of every record. Barrier snapshots are taken via
/// [`ObjectStateStore::snapshot_scoped`], NEVER by cloning the store.
///
/// The derived `Clone` is NOT a cheap COW share. Only the per-channel
/// latest-value maps and the located-event snapshot mirrors are `Arc`-shared;
/// the `history` map (every record ever committed) and the authoritative
/// located-event vector are deep-cloned, so cloning a store costs O(total
/// committed records) — exactly the full-copy profile K7 removed from the
/// barrier path. Do not clone the store per tick or per barrier. A clone
/// additionally shares the channel `Arc`s, so the next write on either copy
/// counts as a real copy-on-write clone in the `cow_clones` instrumentation
/// (K7 tests assert exact values on it). Pinned by
/// `store_clone_deep_copies_history_and_shares_channel_arcs`.
#[derive(Debug, Clone, Default)]
pub struct ObjectStateStore {
    latest: BTreeMap<StateChannel, ChannelSlot>,
    history: BTreeMap<StateKey, Vec<StateRecord>>,
    /// Append-ordered dynamics-located event history, mirrored out of the
    /// generic record history so consumers can keep a plain slice cursor and
    /// so the full history survives the per-phase latest-value snapshot.
    /// Authoritative and uniquely owned: every push is an O(1) append that
    /// never re-clones already-recorded events.
    located_events: Vec<LocatedEventSample>,
    /// Snapshot-facing contiguous located-event buffer, handed to barrier
    /// snapshots as a cheap `Arc` clone. Re-synced to `located_events` after
    /// every event write, extending a buffer only while it is uniquely owned
    /// (`Arc::get_mut`), so a snapshot taken before a write can never observe
    /// that write. Ping-pongs with `located_events_spare` so the one buffer a
    /// live barrier snapshot pins never forces a full-history re-clone (see
    /// [`ObjectStateStore::sync_located_event_mirror`]).
    located_events_mirror: Arc<Vec<LocatedEventSample>>,
    /// Alternate snapshot-facing located-event buffer for the ping-pong sync.
    located_events_spare: Arc<Vec<LocatedEventSample>>,
    /// Total located-event payload clones performed by mirror maintenance
    /// (suffix syncs plus full rebuilds): O(E) under the production
    /// one-cached-snapshot sharing pattern; the growth test pins the linear
    /// bound.
    located_event_mirror_clones: u64,
    /// K7: monotonic count of committed writes, bumped on every `set_channel`.
    /// Backs `store_version` so the scoped snapshot builder can skip re-cloning
    /// unchanged lanes at phase barriers.
    write_count: u64,
    /// K7: number of real copy-on-write channel-map clones (a live snapshot
    /// holding the channel `Arc` forces `Arc::make_mut` to clone the map).
    cow_clones: u64,
}

/// Read-only latest-value snapshot for one object at a scheduler barrier.
///
/// K7 (FROZEN): holds per-channel `Arc` shares of the store's latest-value
/// maps plus one `Arc` share of the store's located-event mirror. A snapshot
/// taken before a write can never observe that write — the channel maps
/// mutate exclusively through `Arc::make_mut`, which clones any map a live
/// snapshot still shares, and the located-event mirror is only extended while
/// uniquely owned.
#[derive(Debug, Clone, Default)]
pub struct ObjectStateSnapshot {
    channels: BTreeMap<StateChannel, Arc<BTreeMap<StateKey, StateRecord>>>,
    located_events: Arc<Vec<LocatedEventSample>>,
}

/// K7 (FINAL at scaffold time): set of state channels one lane's components
/// read at phase barriers — the read scope a barrier snapshot must cover.
///
/// Backed by a `BTreeSet` (never `HashSet` — deterministic iteration order is
/// a frozen kernel convention).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct ChannelReadScope {
    channels: BTreeSet<StateChannel>,
}

impl ChannelReadScope {
    /// Empty read scope.
    pub(crate) fn new() -> Self {
        Self::default()
    }

    /// Add one channel to the scope.
    pub(crate) fn insert(&mut self, channel: StateChannel) {
        self.channels.insert(channel);
    }

    /// Whether the scope covers `channel`.
    pub(crate) fn contains(&self, channel: StateChannel) -> bool {
        self.channels.contains(&channel)
    }

    /// Iterate the channels in this scope, in deterministic (BTree) order.
    ///
    /// Production code only builds and queries scopes; iteration is test-only
    /// introspection.
    #[cfg(test)]
    pub(crate) fn channels(&self) -> impl Iterator<Item = StateChannel> + '_ {
        self.channels.iter().copied()
    }
}

/// Read-only latest-value snapshot for every object at one scheduler barrier.
///
/// K7: per-object snapshots are `Arc`-shared so the scoped snapshot builder
/// can reuse an unchanged lane's snapshot across barriers without re-cloning.
#[derive(Debug, Clone, Default)]
pub struct SimulationStateSnapshot {
    objects: BTreeMap<String, Arc<ObjectStateSnapshot>>,
}

impl ObjectStateStore {
    /// Borrow the latest record for a state key.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.latest
            .get(&key.channel())
            .and_then(|slot| slot.records.get(key))
    }

    /// Borrow every record written for a state key, in commit order.
    pub fn history(&self, key: &StateKey) -> Option<&[StateRecord]> {
        self.history.get(key).map(Vec::as_slice)
    }

    /// Generic metadata for every state record in this object store.
    pub fn record_index(&self) -> Vec<StateRecordMetadata> {
        self.history
            .iter()
            .flat_map(|(key, records)| {
                records
                    .iter()
                    .enumerate()
                    .map(move |(index, record)| StateRecordMetadata::new(key, record, index))
            })
            .collect()
    }

    /// Recorded translational trajectory, when a trajectory component exists.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.latest(&StateKey::trajectory())
            .and_then(StateRecord::payload::<Trajectory>)
    }

    /// Latest authoritative physical state for this simulated object.
    pub fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        self.latest(&StateKey::object_state())
            .and_then(StateRecord::payload::<ObjectStateSample>)
    }

    /// Latest typed spacecraft state for this simulated object.
    pub fn latest_object_state(&self) -> Option<&SpacecraftState> {
        self.latest_object_state_sample()
            .map(|sample| &sample.state)
    }

    /// Authoritative physical-state history for this simulated object.
    pub fn object_state_samples(&self) -> Vec<&ObjectStateSample> {
        self.history(&StateKey::object_state())
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<ObjectStateSample>)
            .collect()
    }

    /// Latest sampled trajectory state published by the trajectory component.
    pub fn latest_trajectory_sample(&self) -> Option<&TrajectorySample> {
        self.latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
    }

    /// Latest integrated trajectory interval published by the trajectory component.
    pub fn latest_trajectory_interval(&self) -> Option<&TrajectoryInterval> {
        self.latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
    }

    /// Recorded trajectory sample history.
    pub fn trajectory_samples(&self) -> Vec<&TrajectorySample> {
        self.history(&StateKey::trajectory_sample())
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<TrajectorySample>)
            .collect()
    }

    /// Recorded trajectory interval history.
    pub fn trajectory_intervals(&self) -> Vec<&TrajectoryInterval> {
        self.history(&StateKey::trajectory_interval())
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<TrajectoryInterval>)
            .collect()
    }

    /// Recorded component-native state sample history.
    pub fn component_state_samples(
        &self,
        channel: StateChannel,
        component_id: &str,
    ) -> Vec<&ComponentStateSample> {
        self.component_states(channel, component_id)
    }

    /// Recorded component-owned state history.
    pub fn component_states(
        &self,
        channel: StateChannel,
        component_id: &str,
    ) -> Vec<&ComponentState> {
        self.history(&StateKey::component_state(channel, component_id))
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<ComponentState>)
            .collect()
    }

    /// Latest actuator command sample emitted by one component.
    pub fn latest_actuator_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&ActuatorCommandSample> {
        self.latest(&StateKey::actuator_command(component_id))
            .and_then(StateRecord::payload::<ActuatorCommandSample>)
    }

    /// Recorded actuator command history for one component.
    pub fn actuator_command_samples(&self, component_id: &str) -> Vec<&ActuatorCommandSample> {
        self.history(&StateKey::actuator_command(component_id))
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<ActuatorCommandSample>)
            .collect()
    }

    /// Latest translational guidance command sample emitted by one component.
    pub fn latest_translational_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&TranslationalCommandSample> {
        self.latest(&StateKey::translational_command(component_id))
            .and_then(StateRecord::payload::<TranslationalCommandSample>)
    }

    /// Recorded translational guidance command history for one component.
    pub fn translational_command_samples(
        &self,
        component_id: &str,
    ) -> Vec<&TranslationalCommandSample> {
        self.history(&StateKey::translational_command(component_id))
            .unwrap_or(&[])
            .iter()
            .filter_map(StateRecord::payload::<TranslationalCommandSample>)
            .collect()
    }

    /// Append-ordered history of sub-tick events located by the lane
    /// dynamics component (consumers keep their own cursor).
    pub fn located_event_samples(&self) -> &[LocatedEventSample] {
        self.located_events.as_slice()
    }

    /// Latest per-tick event-arming declaration published by one component.
    pub fn latest_event_arming_sample(&self, source_component: &str) -> Option<&EventArmingSample> {
        self.latest(&StateKey::event_arming(source_component))
            .and_then(StateRecord::payload::<EventArmingSample>)
    }

    /// Recorded maneuver execution report.
    pub fn maneuver_report(&self) -> Option<&ManeuverExecutionReport> {
        self.latest(&StateKey::maneuver_report())
            .and_then(StateRecord::payload::<ManeuverExecutionReport>)
    }

    /// Located propagation event, when event detection was requested.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.latest(&StateKey::event())
            .and_then(StateRecord::payload::<EventOutcome>)
    }

    /// Recorded acceleration diagnostics.
    pub fn accel_diagnostics(&self) -> Option<&AccelDiagnostics> {
        self.latest(&StateKey::accel_diagnostics())
            .and_then(StateRecord::payload::<AccelDiagnostics>)
    }

    /// Provider cache stats from the trajectory component.
    pub fn provider_cache_stats(&self) -> Option<&ProviderCacheStats> {
        self.latest(&StateKey::provider_cache_stats())
            .and_then(StateRecord::payload::<ProviderCacheStats>)
    }

    /// EGM cache stats from the trajectory component.
    pub fn egm_cache_stats(&self) -> Option<&CacheStats> {
        self.latest(&StateKey::egm_cache_stats())
            .and_then(StateRecord::payload::<CacheStats>)
    }

    /// Recorded component outputs keyed by component id.
    ///
    /// K7: iterates channels in `BTreeMap` order and, within each channel, the
    /// per-channel map in `StateKey` order — bit-identical to the pre-K7 flat
    /// `StateKey` order because `StateKey` orders by channel first.
    pub fn components(&self) -> BTreeMap<String, &ComponentOutput> {
        self.latest
            .values()
            .flat_map(|slot| slot.records.iter())
            .filter_map(|(key, record)| {
                if key.quantity() != COMPONENT_OUTPUT_QUANTITY {
                    return None;
                }
                record
                    .payload::<ComponentState>()
                    .and_then(ComponentState::payload::<ComponentOutput>)
                    .map(|output| (output.component_id().to_string(), output))
            })
            .collect()
    }

    /// Lookup one recorded component output by component id.
    ///
    /// K7: channel-major iteration preserves the pre-K7 flat `StateKey` order
    /// (channel is the first `Ord` field of `StateKey`).
    pub fn component(&self, component_id: &str) -> Option<&ComponentOutput> {
        self.latest
            .values()
            .flat_map(|slot| slot.records.iter())
            .find_map(|(key, record)| {
                if key.quantity() != COMPONENT_OUTPUT_QUANTITY
                    || key.component_id() != Some(component_id)
                {
                    return None;
                }
                record
                    .payload::<ComponentState>()
                    .and_then(ComponentState::payload::<ComponentOutput>)
            })
    }

    /// Borrow one component output payload by component id and concrete type.
    pub fn component_payload<T>(&self, id: &str) -> Option<&T>
    where
        T: Any,
    {
        self.component(id).and_then(ComponentOutput::payload::<T>)
    }

    /// K7 (FROZEN): full latest-value snapshot — O(channels) `Arc` clones of
    /// every channel slot plus one `Arc` clone of the located-event mirror.
    ///
    /// A snapshot taken before a write can never observe that write: the
    /// channel maps mutate exclusively through `Arc::make_mut`, which clones
    /// any map this snapshot still shares, and the located-event mirror is
    /// only extended while uniquely owned (the phase-barrier isolation
    /// invariant rests on those uniqueness checks).
    ///
    /// Production barriers take [`ObjectStateStore::snapshot_scoped`]; the
    /// full snapshot remains as the reference behavior for isolation tests.
    #[cfg(test)]
    pub(crate) fn snapshot_latest(&self) -> ObjectStateSnapshot {
        ObjectStateSnapshot {
            channels: self
                .latest
                .iter()
                .map(|(channel, slot)| (*channel, Arc::clone(&slot.records)))
                .collect(),
            located_events: Arc::clone(&self.located_events_mirror),
        }
    }

    /// K7 (FINAL): monotonic store-wide write version.
    ///
    /// Bumped on every committed write; the scoped snapshot builder compares
    /// this against its cached version to skip re-cloning unchanged lanes.
    pub(crate) fn store_version(&self) -> u64 {
        self.write_count
    }

    /// K7 (FROZEN): monotonic write version for one state channel.
    ///
    /// Each write stamps its channel slot with the store-wide write count
    /// (globally monotonic implies per-channel monotonic). A channel that was
    /// never written reports version 0.
    ///
    /// Test-only introspection of the versioning invariant; production reuse
    /// decisions compare [`ObjectStateStore::store_version`].
    #[cfg(test)]
    pub(crate) fn channel_version(&self, channel: StateChannel) -> u64 {
        self.latest.get(&channel).map_or(0, |slot| slot.version)
    }

    /// K7 (FROZEN): number of real copy-on-write channel-map clones performed
    /// by this store — a live snapshot holding a channel `Arc` forces the next
    /// write to that channel to clone the map via `Arc::make_mut`.
    ///
    /// Test-only instrumentation over the always-maintained `cow_clones`
    /// counter.
    #[cfg(test)]
    pub(in crate::simulation::kernel) fn cow_channel_clone_count(&self) -> u64 {
        self.cow_clones
    }

    /// K7 (FROZEN): latest-value snapshot restricted to the channels in
    /// `scope` — O(channels-in-scope) `Arc` clones.
    ///
    /// The located-event mirror is included only when the scope covers
    /// [`StateChannel::Events`]; otherwise the snapshot carries an empty
    /// default `Arc`. The same isolation invariant as
    /// `ObjectStateStore::snapshot_latest` (test-only reference behavior)
    /// applies: a scoped snapshot taken before a write can never observe that
    /// write.
    pub(crate) fn snapshot_scoped(&self, scope: &ChannelReadScope) -> ObjectStateSnapshot {
        ObjectStateSnapshot {
            channels: self
                .latest
                .iter()
                .filter(|(channel, _)| scope.contains(**channel))
                .map(|(channel, slot)| (*channel, Arc::clone(&slot.records)))
                .collect(),
            located_events: if scope.contains(StateChannel::Events) {
                Arc::clone(&self.located_events_mirror)
            } else {
                Arc::default()
            },
        }
    }

    /// Re-sync the snapshot-facing located-event buffer to the authoritative
    /// `located_events` history after one event write.
    ///
    /// Invariant: on return, `located_events_mirror` is bit-identical to
    /// `located_events`, and no buffer a live snapshot shares was mutated —
    /// buffers are only extended while uniquely owned (`Arc::get_mut`), so a
    /// snapshot taken before a write can never observe that write. Buffers
    /// only ever hold prefixes of the append-only history, so a sync appends
    /// the missing suffix.
    ///
    /// Cost: under the production sharing pattern (the `SnapshotBuilder`
    /// cache plus the current phase snapshot pin exactly one buffer at write
    /// time), the two buffers ping-pong and each event payload is copied at
    /// most twice over the whole run — O(E) total, replacing the pre-fix
    /// full-history re-clone on the first event write of every phase
    /// (O(E^2)). Only when BOTH buffers are pinned by distinct live snapshots
    /// (or store clones) does the sync fall back to one full rebuild — the
    /// pre-fix cost, never worse.
    fn sync_located_event_mirror(&mut self) {
        if let Some(mirror) = Arc::get_mut(&mut self.located_events_mirror) {
            let suffix = &self.located_events[mirror.len()..];
            self.located_event_mirror_clones += suffix.len() as u64;
            mirror.extend_from_slice(suffix);
            return;
        }
        if let Some(spare) = Arc::get_mut(&mut self.located_events_spare) {
            let suffix = &self.located_events[spare.len()..];
            self.located_event_mirror_clones += suffix.len() as u64;
            spare.extend_from_slice(suffix);
            std::mem::swap(
                &mut self.located_events_mirror,
                &mut self.located_events_spare,
            );
            return;
        }
        self.located_event_mirror_clones += self.located_events.len() as u64;
        self.located_events_mirror = Arc::new(self.located_events.clone());
    }

    /// Number of located-event payload clones performed by snapshot-mirror
    /// maintenance (suffix syncs plus full rebuilds).
    ///
    /// Test-only introspection over the always-maintained
    /// `located_event_mirror_clones` counter, backing the O(E) growth bound.
    #[cfg(test)]
    pub(in crate::simulation::kernel) fn located_event_mirror_clone_count(&self) -> u64 {
        self.located_event_mirror_clones
    }

    pub(crate) fn set_channel(
        &mut self,
        key: StateKey,
        value: StateValue,
        provenance: StateProvenance,
    ) {
        // K7: version the store on every committed write (first statement so
        // no early-return path can skip it).
        self.write_count += 1;
        let record = StateRecord { value, provenance };
        // Located-event mirror, byte-identical to the pre-COW behavior: the
        // authoritative history takes an O(1) append, then the snapshot-facing
        // buffer is re-synced without re-cloning events a live snapshot pins.
        if key == StateKey::located_event()
            && let Some(sample) = record.payload::<LocatedEventSample>()
        {
            self.located_events.push(sample.clone());
            self.sync_located_event_mirror();
        }
        let slot = self.latest.entry(key.channel()).or_default();
        // Globally monotonic write count implies per-channel monotonic version.
        slot.version = self.write_count;
        // Count real COW map clones BEFORE `make_mut`: a strong count above 1
        // means a live snapshot holds this channel's map and forces a clone.
        if Arc::strong_count(&slot.records) > 1 {
            self.cow_clones += 1;
        }
        Arc::make_mut(&mut slot.records).insert(key.clone(), record.clone());
        self.history.entry(key).or_default().push(record);
    }
}

impl ObjectStateSnapshot {
    /// Borrow the latest record for a state key in this barrier snapshot.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.channels
            .get(&key.channel())
            .and_then(|records| records.get(key))
    }

    /// Latest authoritative object state in this barrier snapshot.
    pub fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        self.latest(&StateKey::object_state())
            .and_then(StateRecord::payload::<ObjectStateSample>)
    }

    /// Latest typed spacecraft state in this barrier snapshot.
    pub fn latest_object_state(&self) -> Option<&SpacecraftState> {
        self.latest_object_state_sample()
            .map(|sample| &sample.state)
    }

    /// Latest sampled trajectory state in this barrier snapshot.
    pub fn latest_trajectory_sample(&self) -> Option<&TrajectorySample> {
        self.latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
    }

    /// Latest integrated trajectory interval in this barrier snapshot.
    pub fn latest_trajectory_interval(&self) -> Option<&TrajectoryInterval> {
        self.latest(&StateKey::trajectory_interval())
            .and_then(StateRecord::payload::<TrajectoryInterval>)
    }

    /// Latest component-owned state in this barrier snapshot.
    pub fn latest_component_state(
        &self,
        channel: StateChannel,
        component_id: &str,
    ) -> Option<&ComponentState> {
        self.latest(&StateKey::component_state(channel, component_id))
            .and_then(StateRecord::payload::<ComponentState>)
    }

    /// Latest vector-valued component state sample in this barrier snapshot.
    pub fn latest_component_state_sample(
        &self,
        channel: StateChannel,
        component_id: &str,
    ) -> Option<&ComponentStateSample> {
        self.latest_component_state(channel, component_id)
    }

    /// Latest actuator command sample in this barrier snapshot.
    pub fn latest_actuator_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&ActuatorCommandSample> {
        self.latest(&StateKey::actuator_command(component_id))
            .and_then(StateRecord::payload::<ActuatorCommandSample>)
    }

    /// Latest translational guidance command sample in this barrier snapshot.
    pub fn latest_translational_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&TranslationalCommandSample> {
        self.latest(&StateKey::translational_command(component_id))
            .and_then(StateRecord::payload::<TranslationalCommandSample>)
    }

    /// Append-ordered history of dynamics-located sub-tick events in this
    /// barrier snapshot (consumers keep their own cursor).
    pub fn located_event_samples(&self) -> &[LocatedEventSample] {
        self.located_events.as_slice()
    }

    /// Latest per-tick event-arming declaration in this barrier snapshot.
    pub fn latest_event_arming_sample(&self, source_component: &str) -> Option<&EventArmingSample> {
        self.latest(&StateKey::event_arming(source_component))
            .and_then(StateRecord::payload::<EventArmingSample>)
    }

    /// Latest full trajectory in this barrier snapshot, when already finalized.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.latest(&StateKey::trajectory())
            .and_then(StateRecord::payload::<Trajectory>)
    }
}

impl SimulationStateSnapshot {
    /// K7 (FINAL): assemble a barrier snapshot from already-shared per-object
    /// snapshots, so cached unchanged lanes are reused without re-cloning.
    pub(in crate::simulation::kernel) fn from_shared_objects(
        objects: impl IntoIterator<Item = (String, Arc<ObjectStateSnapshot>)>,
    ) -> Self {
        Self {
            objects: objects.into_iter().collect(),
        }
    }

    /// Borrow one object's latest-value snapshot by simulation object id.
    pub fn object_state(&self, object_id: &str) -> Option<&ObjectStateSnapshot> {
        self.objects.get(object_id).map(Arc::as_ref)
    }

    /// Iterate object ids present in this barrier snapshot.
    pub fn object_ids(&self) -> impl Iterator<Item = &str> {
        self.objects.keys().map(String::as_str)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq)]
    struct SensorState {
        sample_count: usize,
        healthy: bool,
    }

    #[test]
    fn component_state_accepts_typed_payloads() {
        let state = ComponentState::new(
            StateChannel::Diagnostics,
            "sensor",
            7,
            12.5,
            SensorState {
                sample_count: 3,
                healthy: true,
            },
        );

        assert_eq!(state.component_id, "sensor");
        assert_eq!(state.sample_index, 7);
        assert_eq!(state.time_s, 12.5);
        assert_eq!(state.numeric_vector_values(), None);
        assert_eq!(
            state.payload::<SensorState>(),
            Some(&SensorState {
                sample_count: 3,
                healthy: true,
            })
        );
        assert!(state.payload_type_name().contains("SensorState"));
    }

    #[test]
    fn vector_component_state_still_round_trips_through_generic_payload() {
        let state =
            ComponentState::numeric_vector(StateChannel::Attitude, "adcs", 1, 2.0, vec![1.0, 2.0]);

        assert_eq!(state.numeric_vector_values(), Some(&[1.0, 2.0][..]));
        assert_eq!(
            state.payload::<Vec<f64>>().map(Vec::as_slice),
            Some(&[1.0, 2.0][..])
        );
    }

    #[test]
    fn state_value_accepts_typed_payloads_without_quantity_variants() {
        let value = StateValue::new(
            StateChannel::Diagnostics,
            SensorState {
                sample_count: 5,
                healthy: false,
            },
        );

        assert_eq!(value.channel(), StateChannel::Diagnostics);
        assert_eq!(
            value.payload::<SensorState>(),
            Some(&SensorState {
                sample_count: 5,
                healthy: false,
            })
        );
        assert!(value.payload_type_name().contains("SensorState"));
    }

    #[test]
    fn record_index_exposes_generic_key_payload_and_provenance_metadata() {
        let mut store = ObjectStateStore::default();
        store.set_channel(
            StateKey::component_state(StateChannel::Diagnostics, "sensor"),
            StateValue::new(
                StateChannel::Diagnostics,
                ComponentState::numeric_vector(
                    StateChannel::Diagnostics,
                    "sensor",
                    0,
                    1.0,
                    vec![42.0],
                ),
            ),
            StateProvenance {
                component_id: "sensor".to_string(),
                phase: SimulationPhase::Sensor,
                tick_index: Some(7),
                time_s: Some(1.0),
            },
        );

        let records = store.record_index();

        assert_eq!(records.len(), 1);
        let record = &records[0];
        assert_eq!(record.channel(), StateChannel::Diagnostics);
        assert_eq!(record.component_id(), Some("sensor"));
        assert_eq!(record.quantity(), "state");
        assert!(record.payload_type_name().contains("ComponentState"));
        assert_eq!(record.provenance().component_id, "sensor");
        assert_eq!(record.provenance().phase, SimulationPhase::Sensor);
        assert_eq!(record.provenance().tick_index, Some(7));
        assert_eq!(record.provenance().time_s, Some(1.0));
        assert_eq!(record.history_index(), 0);
    }

    // ---- K7 copy-on-write store tests (exact assertions, tolerance 0) ----

    fn test_provenance(component_id: &str) -> StateProvenance {
        StateProvenance {
            component_id: component_id.to_string(),
            phase: SimulationPhase::Sensor,
            tick_index: Some(0),
            time_s: Some(0.0),
        }
    }

    /// Write a scalar component-state record on `channel` for `component_id`.
    fn write_scalar(
        store: &mut ObjectStateStore,
        channel: StateChannel,
        component_id: &str,
        value: f64,
    ) {
        store.set_channel(
            StateKey::component_state(channel, component_id),
            StateValue::new(channel, value),
            test_provenance(component_id),
        );
    }

    /// Write a component output (the shape `components()` surfaces).
    fn write_component_output(store: &mut ObjectStateStore, channel: StateChannel, id: &str) {
        let output = ComponentOutput::new(id, ComponentKind::Extension, channel, 42.0_f64);
        store.set_channel(
            StateKey::component_output(channel, id),
            StateValue::new(channel, ComponentState::new(channel, id, 0, 0.0, output)),
            test_provenance(id),
        );
    }

    fn test_located_event(tick_index: usize, time_s: f64) -> LocatedEventSample {
        LocatedEventSample {
            tick_index,
            time_s,
            event_index: tick_index,
            event_id: format!("koz[{tick_index}]"),
            value: -1.0e-3,
            state_flat: vec![time_s, 2.0 * time_s],
        }
    }

    fn write_located_event(store: &mut ObjectStateStore, sample: LocatedEventSample) {
        store.set_channel(
            StateKey::located_event(),
            StateValue::new(StateChannel::Events, sample),
            test_provenance("trajectory"),
        );
    }

    fn assert_located_events_equal(actual: &[LocatedEventSample], expected: &[LocatedEventSample]) {
        assert_eq!(actual.len(), expected.len());
        for (a, e) in actual.iter().zip(expected) {
            assert_eq!(a.tick_index, e.tick_index);
            assert_eq!(a.time_s, e.time_s);
            assert_eq!(a.event_index, e.event_index);
            assert_eq!(a.event_id, e.event_id);
            assert_eq!(a.value, e.value);
            assert_eq!(a.state_flat, e.state_flat);
        }
    }

    #[test]
    fn cow_write_after_snapshot_preserves_snapshot() {
        let mut store = ObjectStateStore::default();
        let key = StateKey::component_state(StateChannel::Diagnostics, "sensor");
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 1.0);

        let snapshot = store.snapshot_latest();
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 2.0);

        // The barrier snapshot can never observe a write taken after it.
        assert_eq!(
            snapshot.latest(&key).and_then(StateRecord::payload::<f64>),
            Some(&1.0)
        );
        assert_eq!(
            store.latest(&key).and_then(StateRecord::payload::<f64>),
            Some(&2.0)
        );
        // Exactly one real COW map clone: the live snapshot forced it.
        assert_eq!(store.cow_channel_clone_count(), 1);
    }

    #[test]
    fn unwritten_channels_never_clone() {
        let mut store = ObjectStateStore::default();
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 1.0);
        write_scalar(&mut store, StateChannel::Power, "eps", 2.0);
        write_scalar(&mut store, StateChannel::Attitude, "adcs", 3.0);

        let snapshot = store.snapshot_latest();
        write_scalar(&mut store, StateChannel::Power, "eps", 4.0);
        write_scalar(&mut store, StateChannel::Power, "eps", 5.0);

        // First Power write clones (live snapshot); the second mutates the
        // already-private map in place.
        assert_eq!(store.cow_channel_clone_count(), 1);
        // Untouched channels still share their map Arc with the snapshot.
        for channel in [StateChannel::Diagnostics, StateChannel::Attitude] {
            assert!(Arc::ptr_eq(
                &store.latest.get(&channel).expect("slot").records,
                snapshot.channels.get(&channel).expect("snapshot channel"),
            ));
        }
        // The written channel no longer shares its Arc with the snapshot.
        assert!(!Arc::ptr_eq(
            &store
                .latest
                .get(&StateChannel::Power)
                .expect("slot")
                .records,
            snapshot
                .channels
                .get(&StateChannel::Power)
                .expect("snapshot channel"),
        ));
    }

    #[test]
    fn writes_without_live_snapshot_do_not_clone() {
        let mut store = ObjectStateStore::default();
        for index in 0..16 {
            write_scalar(
                &mut store,
                StateChannel::Diagnostics,
                "sensor",
                index as f64,
            );
            write_scalar(&mut store, StateChannel::Power, "eps", index as f64);
        }
        assert_eq!(store.cow_channel_clone_count(), 0);
    }

    #[test]
    fn channel_versions_are_per_channel() {
        let mut store = ObjectStateStore::default();
        assert_eq!(store.channel_version(StateChannel::Diagnostics), 0);

        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 1.0);
        let diag_v1 = store.channel_version(StateChannel::Diagnostics);
        let power_v0 = store.channel_version(StateChannel::Power);

        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 2.0);
        let diag_v2 = store.channel_version(StateChannel::Diagnostics);
        assert!(diag_v2 > diag_v1);
        // The Diagnostics write did not move the Power version.
        assert_eq!(store.channel_version(StateChannel::Power), power_v0);

        write_scalar(&mut store, StateChannel::Power, "eps", 3.0);
        assert!(store.channel_version(StateChannel::Power) > power_v0);
        // The Power write did not move the Diagnostics version.
        assert_eq!(store.channel_version(StateChannel::Diagnostics), diag_v2);

        // Untouched channel reports version 0; three writes total.
        assert_eq!(store.channel_version(StateChannel::Attitude), 0);
        assert_eq!(store.store_version(), 3);
    }

    #[test]
    fn scoped_snapshot_filters_channels() {
        let mut store = ObjectStateStore::default();
        let object_state_key = StateKey::object_state();
        let power_key = StateKey::component_state(StateChannel::Power, "eps");
        store.set_channel(
            object_state_key.clone(),
            StateValue::new(StateChannel::ObjectState, 7.0_f64),
            test_provenance("kernel"),
        );
        write_scalar(&mut store, StateChannel::Power, "eps", 2.0);
        let events = vec![test_located_event(0, 1.5), test_located_event(1, 2.5)];
        for event in &events {
            write_located_event(&mut store, event.clone());
        }

        let mut scope = ChannelReadScope::new();
        scope.insert(StateChannel::ObjectState);
        let scoped = store.snapshot_scoped(&scope);
        assert!(scoped.latest(&object_state_key).is_some());
        assert!(scoped.latest(&power_key).is_none());
        assert!(scoped.located_event_samples().is_empty());

        scope.insert(StateChannel::Events);
        let scoped_with_events = store.snapshot_scoped(&scope);
        assert_located_events_equal(scoped_with_events.located_event_samples(), &events);
    }

    #[test]
    fn iteration_order_matches_flat_key_order() {
        let mut store = ObjectStateStore::default();
        // Mixed component ids and quantities across four channels.
        write_component_output(&mut store, StateChannel::Attitude, "zulu");
        write_component_output(&mut store, StateChannel::Diagnostics, "alpha");
        write_scalar(&mut store, StateChannel::Power, "eps", 1.0);
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 2.0);
        store.set_channel(
            StateKey::new(StateChannel::Trajectory, "sample"),
            StateValue::new(StateChannel::Trajectory, 3.0_f64),
            test_provenance("trajectory"),
        );
        store.set_channel(
            StateKey::object_state(),
            StateValue::new(StateChannel::ObjectState, 4.0_f64),
            test_provenance("kernel"),
        );

        // components() is the same map as before the restructure: keyed by
        // component id, one entry per component-output record.
        let components = store.components();
        assert_eq!(
            components.keys().cloned().collect::<Vec<_>>(),
            vec!["alpha".to_string(), "zulu".to_string()]
        );
        assert_eq!(
            components.get("zulu").map(|output| output.channel()),
            Some(StateChannel::Attitude)
        );
        assert_eq!(
            components.get("alpha").map(|output| output.channel()),
            Some(StateChannel::Diagnostics)
        );
        assert_eq!(
            store.component("zulu").map(ComponentOutput::component_id),
            Some("zulu")
        );

        // Channel-major flattening yields keys in globally sorted StateKey
        // order (channel is the first Ord field of StateKey).
        let flattened: Vec<StateKey> = store
            .latest
            .values()
            .flat_map(|slot| slot.records.keys().cloned())
            .collect();
        let reference: BTreeMap<StateKey, ()> =
            flattened.iter().cloned().map(|key| (key, ())).collect();
        let expected: Vec<StateKey> = reference.keys().cloned().collect();
        assert_eq!(flattened.len(), 6);
        assert_eq!(flattened, expected);
    }

    /// K7: pins the documented cost profile of the derived `Clone` — the
    /// history map is a DEEP copy (distinct record-vector allocations), while
    /// the per-channel latest maps stay `Arc`-shared, so the next write on the
    /// original counts as a real COW clone in the instrumentation and stays
    /// invisible to the clone. If the history ever becomes `Arc`-shared (or
    /// the latest maps stop being shared), this test fails and the
    /// `ObjectStateStore` doc comment must be rewritten to match.
    #[test]
    fn store_clone_deep_copies_history_and_shares_channel_arcs() {
        let mut store = ObjectStateStore::default();
        let key = StateKey::component_state(StateChannel::Diagnostics, "sensor");
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 1.0);
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 2.0);

        let cloned = store.clone();

        // History is deep-cloned — O(total committed records), NOT a cheap
        // COW share: the record vectors are distinct allocations.
        let original_history = store.history(&key).expect("history present");
        let cloned_history = cloned.history(&key).expect("history present");
        assert_eq!(original_history.len(), 2);
        assert_eq!(cloned_history.len(), 2);
        assert_ne!(
            original_history.as_ptr(),
            cloned_history.as_ptr(),
            "a store clone must deep-copy the history record vectors"
        );

        // The latest maps ARE Arc-shared with the clone, so the next write on
        // the original is a real copy-on-write map clone, visible in the
        // cow_clones instrumentation the K7 tests assert exact values on.
        assert_eq!(store.cow_channel_clone_count(), 0);
        write_scalar(&mut store, StateChannel::Diagnostics, "sensor", 3.0);
        assert_eq!(
            store.cow_channel_clone_count(),
            1,
            "a live store clone must force a COW map clone on the next write"
        );

        // The clone observes neither the new latest value nor a grown history.
        assert_eq!(
            cloned.latest(&key).and_then(StateRecord::payload::<f64>),
            Some(&2.0)
        );
        assert_eq!(cloned.history(&key).expect("history present").len(), 2);
        assert_eq!(
            store.latest(&key).and_then(StateRecord::payload::<f64>),
            Some(&3.0)
        );
        assert_eq!(store.history(&key).expect("history present").len(), 3);
    }

    #[test]
    fn located_events_cow() {
        let mut store = ObjectStateStore::default();
        let first_two = vec![test_located_event(0, 1.0), test_located_event(1, 2.0)];
        for event in &first_two {
            write_located_event(&mut store, event.clone());
        }

        let snapshot = store.snapshot_latest();
        let third = test_located_event(2, 3.0);
        write_located_event(&mut store, third.clone());

        assert_eq!(snapshot.located_event_samples().len(), 2);
        assert_eq!(store.located_event_samples().len(), 3);
        assert_located_events_equal(snapshot.located_event_samples(), &first_two);
        let mut all_three = first_two;
        all_three.push(third);
        assert_located_events_equal(store.located_event_samples(), &all_three);
    }

    /// Growth bound for the located-event mirror: with an event firing every
    /// phase and a live Events-scoped barrier snapshot cached across phases
    /// (the production `SnapshotBuilder` pattern — the cache slot replaces,
    /// and thereby drops, the previous snapshot at every barrier), mirror
    /// maintenance copies each event payload at most twice over the whole run
    /// (once into each ping-pong buffer): O(E) total. It never re-clones the
    /// full accumulated history on the phase-first write — the pre-fix
    /// profile, which would cost PHASES*(PHASES+1)/2 = 2080 payload clones at
    /// 64 phases.
    #[test]
    fn located_event_mirror_clones_stay_linear_under_live_snapshots() {
        let mut store = ObjectStateStore::default();
        let mut scope = ChannelReadScope::new();
        scope.insert(StateChannel::Events);

        const PHASES: usize = 64;
        let mut expected = Vec::with_capacity(PHASES);
        // Barrier 0: the cache takes its first snapshot before any event.
        let mut cache = store.snapshot_scoped(&scope);
        for index in 0..PHASES {
            // Phase body: one event write while the cached snapshot is live.
            let event = test_located_event(index, index as f64);
            write_located_event(&mut store, event.clone());
            expected.push(event);
            // The snapshot taken BEFORE this write never observes it.
            assert_eq!(cache.located_event_samples().len(), index);
            assert_located_events_equal(cache.located_event_samples(), &expected[..index]);
            // Next barrier: the cache slot replaces (drops) the old snapshot.
            cache = store.snapshot_scoped(&scope);
            assert_located_events_equal(cache.located_event_samples(), &expected);
        }
        assert_eq!(store.located_event_samples().len(), PHASES);
        assert_located_events_equal(store.located_event_samples(), &expected);

        let clones = store.located_event_mirror_clone_count();
        assert!(
            clones <= 2 * PHASES as u64,
            "located-event mirror maintenance must stay O(E): {clones} payload \
             clones for {PHASES} events exceeds the 2E ping-pong bound"
        );

        // Event-free barriers reuse the synced mirror without cloning any
        // event payload, even while earlier snapshots stay live.
        let before = store.located_event_mirror_clone_count();
        let idle_a = store.snapshot_scoped(&scope);
        let idle_b = store.snapshot_scoped(&scope);
        assert_located_events_equal(idle_a.located_event_samples(), &expected);
        assert_located_events_equal(idle_b.located_event_samples(), &expected);
        assert_eq!(store.located_event_mirror_clone_count(), before);
    }
}
