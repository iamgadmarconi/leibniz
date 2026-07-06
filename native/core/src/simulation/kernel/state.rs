//! Typed per-object state store for simulation kernel lanes.

use std::{any::Any, collections::BTreeMap, fmt, sync::Arc};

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
const ACCEL_DIAGNOSTICS_QUANTITY: &str = "accel_diagnostics";
const PROVIDER_CACHE_STATS_QUANTITY: &str = "provider_cache_stats";
const EGM_CACHE_STATS_QUANTITY: &str = "egm_cache_stats";
const COMPONENT_OUTPUT_QUANTITY: &str = "component_output";
const COMPONENT_STATE_QUANTITY: &str = "state";

trait ErasedComponentPayload: Any + Send + Sync + fmt::Debug {
    fn as_any(&self) -> &dyn Any;
    fn type_name(&self) -> &'static str;
}

impl<T> ErasedComponentPayload for T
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
    payload: Arc<dyn ErasedComponentPayload>,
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

/// Component-owned state payload published during kernel execution.
#[derive(Clone)]
pub struct ComponentStateValue {
    payload: Arc<dyn ErasedComponentPayload>,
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

/// Typed value stored in a simulation state channel.
#[derive(Debug, Clone)]
pub enum StateValue {
    /// Full propagated trajectory.
    Trajectory(Trajectory),
    /// Authoritative per-object physical state sample.
    ObjectState(ObjectStateSample),
    /// Per-sample trajectory state.
    TrajectorySample(TrajectorySample),
    /// Per-tick integrated trajectory interval.
    TrajectoryInterval(TrajectoryInterval),
    /// Component-native state sample.
    ComponentState(ComponentState),
    /// Actuator commands issued by a component.
    ActuatorCommand(ActuatorCommandSample),
    /// Translational guidance command issued by a component.
    TranslationalCommand(TranslationalCommandSample),
    /// Located propagation event.
    Event(EventOutcome),
    /// Maneuver execution report.
    ManeuverReport(ManeuverExecutionReport),
    /// Acceleration diagnostics.
    AccelDiagnostics(AccelDiagnostics),
    /// Environment provider cache stats.
    ProviderCacheStats(ProviderCacheStats),
    /// EGM cache stats.
    EgmCacheStats(CacheStats),
}

impl StateValue {
    /// State channel represented by this value.
    pub fn channel(&self) -> StateChannel {
        match self {
            Self::ObjectState(_) => StateChannel::ObjectState,
            Self::Trajectory(_) | Self::TrajectorySample(_) | Self::TrajectoryInterval(_) => {
                StateChannel::Trajectory
            }
            Self::ComponentState(state) => state.channel,
            Self::ActuatorCommand(_) | Self::TranslationalCommand(_) => StateChannel::Actuation,
            Self::Event(_) => StateChannel::Events,
            Self::ManeuverReport(_) => StateChannel::Maneuver,
            Self::AccelDiagnostics(_) | Self::ProviderCacheStats(_) | Self::EgmCacheStats(_) => {
                StateChannel::Diagnostics
            }
        }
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

    /// Borrow write provenance.
    pub fn provenance(&self) -> &StateProvenance {
        &self.provenance
    }
}

/// Per-object state accumulated by simulation components.
#[derive(Debug, Clone, Default)]
pub struct ObjectStateStore {
    latest: BTreeMap<StateKey, StateRecord>,
    history: BTreeMap<StateKey, Vec<StateRecord>>,
}

/// Read-only latest-value snapshot for one object at a scheduler barrier.
#[derive(Debug, Clone, Default)]
pub struct ObjectStateSnapshot {
    latest: BTreeMap<StateKey, StateRecord>,
}

/// Read-only latest-value snapshot for every object at one scheduler barrier.
#[derive(Debug, Clone, Default)]
pub struct SimulationStateSnapshot {
    objects: BTreeMap<String, ObjectStateSnapshot>,
}

impl ObjectStateStore {
    /// Borrow the latest record for a state key.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.latest.get(key)
    }

    /// Borrow every record written for a state key, in commit order.
    pub fn history(&self, key: &StateKey) -> Option<&[StateRecord]> {
        self.history.get(key).map(Vec::as_slice)
    }

    /// Recorded translational trajectory, when a trajectory component exists.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.latest(&StateKey::trajectory())
            .and_then(|record| match record.value() {
                StateValue::Trajectory(trajectory) => Some(trajectory),
                _ => None,
            })
    }

    /// Latest authoritative physical state for this simulated object.
    pub fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        self.latest(&StateKey::object_state())
            .and_then(|record| match record.value() {
                StateValue::ObjectState(sample) => Some(sample),
                _ => None,
            })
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
            .filter_map(|record| match record.value() {
                StateValue::ObjectState(sample) => Some(sample),
                _ => None,
            })
            .collect()
    }

    /// Latest sampled trajectory state published by the trajectory component.
    pub fn latest_trajectory_sample(&self) -> Option<&TrajectorySample> {
        self.latest(&StateKey::trajectory_sample())
            .and_then(|record| match record.value() {
                StateValue::TrajectorySample(sample) => Some(sample),
                _ => None,
            })
    }

    /// Latest integrated trajectory interval published by the trajectory component.
    pub fn latest_trajectory_interval(&self) -> Option<&TrajectoryInterval> {
        self.latest(&StateKey::trajectory_interval())
            .and_then(|record| match record.value() {
                StateValue::TrajectoryInterval(interval) => Some(interval),
                _ => None,
            })
    }

    /// Recorded trajectory sample history.
    pub fn trajectory_samples(&self) -> Vec<&TrajectorySample> {
        self.history(&StateKey::trajectory_sample())
            .unwrap_or(&[])
            .iter()
            .filter_map(|record| match record.value() {
                StateValue::TrajectorySample(sample) => Some(sample),
                _ => None,
            })
            .collect()
    }

    /// Recorded trajectory interval history.
    pub fn trajectory_intervals(&self) -> Vec<&TrajectoryInterval> {
        self.history(&StateKey::trajectory_interval())
            .unwrap_or(&[])
            .iter()
            .filter_map(|record| match record.value() {
                StateValue::TrajectoryInterval(interval) => Some(interval),
                _ => None,
            })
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
            .filter_map(|record| match record.value() {
                StateValue::ComponentState(state) => Some(state),
                _ => None,
            })
            .collect()
    }

    /// Latest actuator command sample emitted by one component.
    pub fn latest_actuator_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&ActuatorCommandSample> {
        self.latest(&StateKey::actuator_command(component_id))
            .and_then(|record| match record.value() {
                StateValue::ActuatorCommand(sample) => Some(sample),
                _ => None,
            })
    }

    /// Recorded actuator command history for one component.
    pub fn actuator_command_samples(&self, component_id: &str) -> Vec<&ActuatorCommandSample> {
        self.history(&StateKey::actuator_command(component_id))
            .unwrap_or(&[])
            .iter()
            .filter_map(|record| match record.value() {
                StateValue::ActuatorCommand(sample) => Some(sample),
                _ => None,
            })
            .collect()
    }

    /// Latest translational guidance command sample emitted by one component.
    pub fn latest_translational_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&TranslationalCommandSample> {
        self.latest(&StateKey::translational_command(component_id))
            .and_then(|record| match record.value() {
                StateValue::TranslationalCommand(sample) => Some(sample),
                _ => None,
            })
    }

    /// Recorded translational guidance command history for one component.
    pub fn translational_command_samples(
        &self,
        component_id: &str,
    ) -> Vec<&TranslationalCommandSample> {
        self.history(&StateKey::translational_command(component_id))
            .unwrap_or(&[])
            .iter()
            .filter_map(|record| match record.value() {
                StateValue::TranslationalCommand(sample) => Some(sample),
                _ => None,
            })
            .collect()
    }

    /// Recorded maneuver execution report.
    pub fn maneuver_report(&self) -> Option<&ManeuverExecutionReport> {
        self.latest(&StateKey::maneuver_report())
            .and_then(|record| match record.value() {
                StateValue::ManeuverReport(report) => Some(report),
                _ => None,
            })
    }

    /// Located propagation event, when event detection was requested.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.latest(&StateKey::event())
            .and_then(|record| match record.value() {
                StateValue::Event(event) => Some(event),
                _ => None,
            })
    }

    /// Recorded acceleration diagnostics.
    pub fn accel_diagnostics(&self) -> Option<&AccelDiagnostics> {
        self.latest(&StateKey::accel_diagnostics())
            .and_then(|record| match record.value() {
                StateValue::AccelDiagnostics(diagnostics) => Some(diagnostics),
                _ => None,
            })
    }

    /// Provider cache stats from the trajectory component.
    pub fn provider_cache_stats(&self) -> Option<&ProviderCacheStats> {
        self.latest(&StateKey::provider_cache_stats())
            .and_then(|record| match record.value() {
                StateValue::ProviderCacheStats(stats) => Some(stats),
                _ => None,
            })
    }

    /// EGM cache stats from the trajectory component.
    pub fn egm_cache_stats(&self) -> Option<&CacheStats> {
        self.latest(&StateKey::egm_cache_stats())
            .and_then(|record| match record.value() {
                StateValue::EgmCacheStats(stats) => Some(stats),
                _ => None,
            })
    }

    /// Recorded component outputs keyed by component id.
    pub fn components(&self) -> BTreeMap<String, &ComponentOutput> {
        self.latest
            .iter()
            .filter_map(|(key, record)| {
                if key.quantity() != COMPONENT_OUTPUT_QUANTITY {
                    return None;
                }
                match record.value() {
                    StateValue::ComponentState(state) => state
                        .payload::<ComponentOutput>()
                        .map(|output| (output.component_id().to_string(), output)),
                    _ => None,
                }
            })
            .collect()
    }

    /// Lookup one recorded component output by component id.
    pub fn component(&self, component_id: &str) -> Option<&ComponentOutput> {
        self.latest.iter().find_map(|(key, record)| {
            if key.quantity() != COMPONENT_OUTPUT_QUANTITY
                || key.component_id() != Some(component_id)
            {
                return None;
            }
            match record.value() {
                StateValue::ComponentState(state) => state.payload::<ComponentOutput>(),
                _ => None,
            }
        })
    }

    pub(crate) fn snapshot_latest(&self) -> ObjectStateSnapshot {
        ObjectStateSnapshot {
            latest: self.latest.clone(),
        }
    }

    pub(crate) fn set_channel(
        &mut self,
        key: StateKey,
        value: StateValue,
        provenance: StateProvenance,
    ) {
        let record = StateRecord { value, provenance };
        self.latest.insert(key.clone(), record.clone());
        self.history.entry(key).or_default().push(record);
    }
}

impl ObjectStateSnapshot {
    /// Borrow the latest record for a state key in this barrier snapshot.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.latest.get(key)
    }

    /// Latest authoritative object state in this barrier snapshot.
    pub fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        self.latest(&StateKey::object_state())
            .and_then(|record| match record.value() {
                StateValue::ObjectState(sample) => Some(sample),
                _ => None,
            })
    }

    /// Latest typed spacecraft state in this barrier snapshot.
    pub fn latest_object_state(&self) -> Option<&SpacecraftState> {
        self.latest_object_state_sample()
            .map(|sample| &sample.state)
    }

    /// Latest sampled trajectory state in this barrier snapshot.
    pub fn latest_trajectory_sample(&self) -> Option<&TrajectorySample> {
        self.latest(&StateKey::trajectory_sample())
            .and_then(|record| match record.value() {
                StateValue::TrajectorySample(sample) => Some(sample),
                _ => None,
            })
    }

    /// Latest integrated trajectory interval in this barrier snapshot.
    pub fn latest_trajectory_interval(&self) -> Option<&TrajectoryInterval> {
        self.latest(&StateKey::trajectory_interval())
            .and_then(|record| match record.value() {
                StateValue::TrajectoryInterval(interval) => Some(interval),
                _ => None,
            })
    }

    /// Latest component-owned state in this barrier snapshot.
    pub fn latest_component_state(
        &self,
        channel: StateChannel,
        component_id: &str,
    ) -> Option<&ComponentState> {
        self.latest(&StateKey::component_state(channel, component_id))
            .and_then(|record| match record.value() {
                StateValue::ComponentState(state) => Some(state),
                _ => None,
            })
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
            .and_then(|record| match record.value() {
                StateValue::ActuatorCommand(sample) => Some(sample),
                _ => None,
            })
    }

    /// Latest translational guidance command sample in this barrier snapshot.
    pub fn latest_translational_command_sample(
        &self,
        component_id: &str,
    ) -> Option<&TranslationalCommandSample> {
        self.latest(&StateKey::translational_command(component_id))
            .and_then(|record| match record.value() {
                StateValue::TranslationalCommand(sample) => Some(sample),
                _ => None,
            })
    }

    /// Latest full trajectory in this barrier snapshot, when already finalized.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.latest(&StateKey::trajectory())
            .and_then(|record| match record.value() {
                StateValue::Trajectory(trajectory) => Some(trajectory),
                _ => None,
            })
    }
}

impl SimulationStateSnapshot {
    pub(crate) fn from_objects(
        objects: impl IntoIterator<Item = (String, ObjectStateSnapshot)>,
    ) -> Self {
        Self {
            objects: objects.into_iter().collect(),
        }
    }

    /// Borrow one object's latest-value snapshot by simulation object id.
    pub fn object_state(&self, object_id: &str) -> Option<&ObjectStateSnapshot> {
        self.objects.get(object_id)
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
}
