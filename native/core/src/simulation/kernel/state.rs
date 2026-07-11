//! Typed per-object state store for simulation kernel lanes.

use std::{
    any::Any,
    collections::{BTreeMap, BTreeSet},
    fmt,
    sync::Arc,
};

use super::component::{ComponentKind, SimulationPhase, StateChannel};
use crate::{
    adcs::AocsComponentRunResponse,
    dynamics::{
        attitude::{ActuatorCommands, torques::TorqueDiagnostics},
        dynamics::perturbations::diagnostics::AccelDiagnostics,
        propagation::{ManeuverExecutionReport, service::EventOutcome},
        rpo::{RpoComponentRunResponse, TranslationalCommand},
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
const TORQUE_DIAGNOSTICS_QUANTITY: &str = "torque_diagnostics";
const COMPONENT_OUTPUT_QUANTITY: &str = "component_output";
const LANE_VALIDITY_TOL_S: f64 = 1.0e-9;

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

/// Exhaustive final result produced by a built-in simulation component.
#[derive(Debug, Clone)]
pub enum ComponentOutput {
    /// Attitude determination and control result.
    Adcs {
        /// Stable component id that produced this result.
        component_id: String,
        /// Typed ADCS response.
        response: AocsComponentRunResponse,
    },
    /// Rendezvous and proximity operations result.
    Rpo {
        /// Stable component id that produced this result.
        component_id: String,
        /// Typed RPO response.
        response: RpoComponentRunResponse,
    },
}

impl ComponentOutput {
    /// Build a typed ADCS result.
    pub(crate) fn adcs(
        component_id: impl Into<String>,
        response: AocsComponentRunResponse,
    ) -> Self {
        Self::Adcs {
            component_id: component_id.into(),
            response,
        }
    }

    /// Build a typed RPO result.
    pub(crate) fn rpo(component_id: impl Into<String>, response: RpoComponentRunResponse) -> Self {
        Self::Rpo {
            component_id: component_id.into(),
            response,
        }
    }

    /// Stable component id that produced this output.
    pub fn component_id(&self) -> &str {
        match self {
            Self::Adcs { component_id, .. } | Self::Rpo { component_id, .. } => component_id,
        }
    }

    /// Component family represented by this output.
    pub fn kind(&self) -> ComponentKind {
        match self {
            Self::Adcs { .. } => ComponentKind::Adcs,
            Self::Rpo { .. } => ComponentKind::Rpo,
        }
    }

    /// State channel represented by this output.
    pub fn channel(&self) -> StateChannel {
        match self {
            Self::Adcs { .. } => StateChannel::Attitude,
            Self::Rpo { .. } => StateChannel::RelativeMotion,
        }
    }

    /// Concrete Rust payload type name.
    pub fn payload_type_name(&self) -> &'static str {
        match self {
            Self::Adcs { .. } => std::any::type_name::<AocsComponentRunResponse>(),
            Self::Rpo { .. } => std::any::type_name::<RpoComponentRunResponse>(),
        }
    }

    /// Stable transport tag for the concrete component payload.
    pub fn wire_payload_tag(&self) -> &'static str {
        match self {
            Self::Adcs { .. } => "adcs_component_run",
            Self::Rpo { .. } => "rpo_component_run",
        }
    }

    /// Borrow the ADCS response when this is an ADCS result.
    pub fn as_adcs(&self) -> Option<&AocsComponentRunResponse> {
        match self {
            Self::Adcs { response, .. } => Some(response),
            Self::Rpo { .. } => None,
        }
    }

    /// Borrow the RPO response when this is an RPO result.
    pub fn as_rpo(&self) -> Option<&RpoComponentRunResponse> {
        match self {
            Self::Adcs { .. } => None,
            Self::Rpo { response, .. } => Some(response),
        }
    }
}

/// Stable address for one state channel value inside a spacecraft lane.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct StateKey {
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

    pub(crate) fn torque_diagnostics() -> Self {
        Self::new(StateChannel::Diagnostics, TORQUE_DIAGNOSTICS_QUANTITY)
    }

    pub(crate) fn component_output(channel: StateChannel, component_id: impl Into<String>) -> Self {
        Self::for_component(channel, component_id, COMPONENT_OUTPUT_QUANTITY)
    }

    /// Whether completed runs retain every payload written to this key.
    ///
    /// Trajectory samples, dense intervals, event arming, and located events
    /// are scheduler projections. Their exhaustive write metadata remains in
    /// the run record, while only the payload needed by live readers remains:
    /// the latest sample for point projections and the dedicated append-only
    /// located-event sequence for event consumers.
    fn history_retention(&self) -> HistoryRetention {
        if *self == Self::trajectory_sample()
            || *self == Self::trajectory_interval()
            || (self.channel == StateChannel::Actuation && self.quantity == EVENT_ARMING_QUANTITY)
            || *self == Self::located_event()
        {
            HistoryRetention::LatestOnly
        } else {
            HistoryRetention::Retained
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HistoryRetention {
    Retained,
    LatestOnly,
}

/// Exact state port advertised by a component contract.
///
/// A port names the logical producer, state key (channel, owner, and
/// quantity), and concrete payload type. Runtime reads and staged writes must
/// match all of these fields; channel-only declarations are intentionally not
/// representable.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct StatePort {
    producer_id: String,
    key: StateKey,
    payload_type_name: &'static str,
}

impl StatePort {
    fn typed<T>(producer_id: impl Into<String>, key: StateKey) -> Self
    where
        T: 'static,
    {
        Self {
            producer_id: producer_id.into(),
            key,
            payload_type_name: std::any::type_name::<T>(),
        }
    }

    pub(crate) fn from_value(
        producer_id: impl Into<String>,
        key: StateKey,
        value: &StateValue,
    ) -> Self {
        Self {
            producer_id: producer_id.into(),
            key,
            payload_type_name: value.port_payload_type_name(),
        }
    }

    pub(crate) fn object_state(producer_id: impl Into<String>) -> Self {
        Self::typed::<ObjectStateSample>(producer_id, StateKey::object_state())
    }

    pub(crate) fn trajectory_sample(producer_id: impl Into<String>) -> Self {
        Self::typed::<TrajectorySample>(producer_id, StateKey::trajectory_sample())
    }

    pub(crate) fn trajectory_interval(producer_id: impl Into<String>) -> Self {
        Self::typed::<TrajectoryInterval>(producer_id, StateKey::trajectory_interval())
    }

    pub(crate) fn trajectory(producer_id: impl Into<String>) -> Self {
        Self::typed::<Trajectory>(producer_id, StateKey::trajectory())
    }

    pub(crate) fn actuator_command(producer_id: impl Into<String>) -> Self {
        let producer_id = producer_id.into();
        Self::typed::<ActuatorCommandSample>(
            producer_id.clone(),
            StateKey::actuator_command(producer_id),
        )
    }

    pub(crate) fn translational_command(producer_id: impl Into<String>) -> Self {
        let producer_id = producer_id.into();
        Self::typed::<TranslationalCommandSample>(
            producer_id.clone(),
            StateKey::translational_command(producer_id),
        )
    }

    pub(crate) fn located_event(producer_id: impl Into<String>) -> Self {
        Self::typed::<LocatedEventSample>(producer_id, StateKey::located_event())
    }

    pub(crate) fn event_arming(producer_id: impl Into<String>) -> Self {
        let producer_id = producer_id.into();
        Self::typed::<EventArmingSample>(producer_id.clone(), StateKey::event_arming(producer_id))
    }

    pub(crate) fn event(producer_id: impl Into<String>) -> Self {
        Self::typed::<EventOutcome>(producer_id, StateKey::event())
    }

    pub(crate) fn maneuver_report(producer_id: impl Into<String>) -> Self {
        Self::typed::<ManeuverExecutionReport>(producer_id, StateKey::maneuver_report())
    }

    pub(crate) fn accel_diagnostics(producer_id: impl Into<String>) -> Self {
        Self::typed::<AccelDiagnostics>(producer_id, StateKey::accel_diagnostics())
    }

    pub(crate) fn torque_diagnostics(producer_id: impl Into<String>) -> Self {
        Self::typed::<TorqueDiagnostics>(producer_id, StateKey::torque_diagnostics())
    }

    pub(crate) fn adcs_output(producer_id: impl Into<String>) -> Self {
        let producer_id = producer_id.into();
        Self::typed::<AocsComponentRunResponse>(
            producer_id.clone(),
            StateKey::component_output(StateChannel::Attitude, producer_id),
        )
    }

    pub(crate) fn rpo_output(producer_id: impl Into<String>) -> Self {
        let producer_id = producer_id.into();
        Self::typed::<RpoComponentRunResponse>(
            producer_id.clone(),
            StateKey::component_output(StateChannel::RelativeMotion, producer_id),
        )
    }

    pub(crate) fn producer_id(&self) -> &str {
        &self.producer_id
    }

    pub(crate) fn key(&self) -> &StateKey {
        &self.key
    }

    pub(crate) fn channel(&self) -> StateChannel {
        self.key.channel()
    }

    pub(crate) fn quantity(&self) -> &str {
        self.key.quantity()
    }

    pub(crate) fn payload_type_name(&self) -> &'static str {
        self.payload_type_name
    }

    pub(crate) fn is_object_state(&self) -> bool {
        self.key == StateKey::object_state()
    }

    pub(crate) fn is_trajectory_interval(&self) -> bool {
        self.key == StateKey::trajectory_interval()
    }

    pub(crate) fn is_actuator_command(&self) -> bool {
        self.key.quantity() == ACTUATOR_COMMAND_QUANTITY
            && self.key.channel() == StateChannel::Actuation
    }

    pub(crate) fn is_translational_command(&self) -> bool {
        self.key.quantity() == TRANSLATIONAL_COMMAND_QUANTITY
            && self.key.channel() == StateChannel::Actuation
    }

    pub(crate) fn describe(&self) -> String {
        format!(
            "producer='{}', channel='{}', owner={}, quantity='{}', payload='{}'",
            self.producer_id,
            self.channel().as_str(),
            self.key
                .component_id()
                .map_or_else(|| "<channel>".to_string(), |owner| format!("'{owner}'")),
            self.quantity(),
            self.payload_type_name
        )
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
    pub state: Arc<SpacecraftState>,
}

/// One sampled trajectory state published during kernel execution.
#[derive(Debug, Clone)]
pub struct TrajectorySample {
    /// Index in the trajectory/output history.
    pub sample_index: usize,
    /// Sample time, seconds.
    pub time_s: f64,
    /// Typed spacecraft state at this sample.
    pub state: Arc<SpacecraftState>,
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

/// Explicit lifecycle state of a command port.
///
/// `Ceased` is a first-class write, not the absence of a new sample. This
/// prevents a zero-order hold from silently reusing force, torque, throttle,
/// or mass-flow commands after their producer completes.
#[derive(Debug, Clone, PartialEq)]
pub enum CommandState<T> {
    /// The producer is active and publishes a new command payload.
    Active(T),
    /// The producer has explicitly ceased commanding.
    Ceased,
}

impl<T> CommandState<T> {
    /// Borrow the active payload, or `None` when command production ceased.
    pub fn active(&self) -> Option<&T> {
        match self {
            Self::Active(payload) => Some(payload),
            Self::Ceased => None,
        }
    }

    /// Whether the producer explicitly ceased commanding.
    pub fn is_ceased(&self) -> bool {
        matches!(self, Self::Ceased)
    }
}

/// One actuator command-port state issued by a component during kernel execution.
#[derive(Debug, Clone)]
pub struct ActuatorCommandSample {
    /// Component id that produced this command set.
    pub component_id: String,
    /// Index in the component's command history.
    pub sample_index: usize,
    /// Command issue time, seconds.
    pub time_s: f64,
    /// Active canonical actuator command payload, or explicit cessation.
    pub state: CommandState<ActuatorCommands>,
}

/// Payload carried by an active translational command port.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TranslationalCommandPayload {
    /// Canonical RPO translational guidance command.
    pub command: TranslationalCommand,
    /// Resolved instantaneous inertial delta-v for trajectory realization,
    /// when this command mutates authoritative translational state at the
    /// command boundary.
    pub resolved_delta_v_inertial_km_s: Option<[f64; 3]>,
}

/// One translational guidance command-port state issued by a component.
#[derive(Debug, Clone)]
pub struct TranslationalCommandSample {
    /// Component id that produced this command.
    pub component_id: String,
    /// Index in the component's command history.
    pub sample_index: usize,
    /// Command issue time, seconds.
    pub time_s: f64,
    /// Active translational command payload, or explicit cessation.
    pub state: CommandState<TranslationalCommandPayload>,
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

/// Stable public identity for a state-record payload.
///
/// This is deliberately independent of Rust module paths, type names, and
/// `Debug` formatting so refactors cannot silently mutate the wire contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum StatePayloadWireTag {
    Trajectory,
    ObjectStateSample,
    TrajectorySample,
    TrajectoryInterval,
    EventOutcome,
    ManeuverExecutionReport,
    ActuatorCommandSample,
    TranslationalCommandSample,
    LocatedEventSample,
    EventArmingSample,
    AccelerationDiagnostics,
    TorqueDiagnostics,
    AdcsComponentRun,
    RpoComponentRun,
    Opaque,
}

impl StatePayloadWireTag {
    /// Frozen snake-case transport spelling.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Trajectory => "trajectory",
            Self::ObjectStateSample => "object_state_sample",
            Self::TrajectorySample => "trajectory_sample",
            Self::TrajectoryInterval => "trajectory_interval",
            Self::EventOutcome => "event_outcome",
            Self::ManeuverExecutionReport => "maneuver_execution_report",
            Self::ActuatorCommandSample => "actuator_command_sample",
            Self::TranslationalCommandSample => "translational_command_sample",
            Self::LocatedEventSample => "located_event_sample",
            Self::EventArmingSample => "event_arming_sample",
            Self::AccelerationDiagnostics => "acceleration_diagnostics",
            Self::TorqueDiagnostics => "torque_diagnostics",
            Self::AdcsComponentRun => "adcs_component_run",
            Self::RpoComponentRun => "rpo_component_run",
            Self::Opaque => "opaque",
        }
    }
}

#[derive(Clone)]
enum StatePayload {
    Erased(Arc<dyn ErasedPayload>),
    ComponentOutput(Arc<ComponentOutput>),
    LocatedEvent(Arc<LocatedEventSample>),
}

/// Typed payload stored in a simulation state channel.
#[derive(Clone)]
pub struct StateValue {
    channel: StateChannel,
    payload: StatePayload,
}

impl StateValue {
    /// Build a generic state-channel value over a typed payload.
    pub fn new<T>(channel: StateChannel, payload: T) -> Self
    where
        T: Any + Send + Sync + fmt::Debug,
    {
        Self {
            channel,
            payload: StatePayload::Erased(Arc::new(payload)),
        }
    }

    /// Build the closed component-result state value without type erasure.
    pub(crate) fn from_component_output(output: ComponentOutput) -> Self {
        Self {
            channel: output.channel(),
            payload: StatePayload::ComponentOutput(Arc::new(output)),
        }
    }

    /// Build one shared located-event allocation for the generic latest value,
    /// the dedicated append sequence, and all barrier snapshots.
    pub(crate) fn from_located_event(sample: LocatedEventSample) -> Self {
        Self {
            channel: StateChannel::Events,
            payload: StatePayload::LocatedEvent(Arc::new(sample)),
        }
    }

    /// State channel represented by this value envelope.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Concrete Rust payload type name.
    pub fn payload_type_name(&self) -> &'static str {
        match &self.payload {
            StatePayload::Erased(payload) => payload.as_ref().type_name(),
            StatePayload::ComponentOutput(output) => output.payload_type_name(),
            StatePayload::LocatedEvent(_) => std::any::type_name::<LocatedEventSample>(),
        }
    }

    /// Stable public payload identity for serialized state metadata.
    pub fn payload_wire_tag(&self) -> StatePayloadWireTag {
        match &self.payload {
            StatePayload::ComponentOutput(output) => match output.as_ref() {
                ComponentOutput::Adcs { .. } => StatePayloadWireTag::AdcsComponentRun,
                ComponentOutput::Rpo { .. } => StatePayloadWireTag::RpoComponentRun,
            },
            StatePayload::LocatedEvent(_) => StatePayloadWireTag::LocatedEventSample,
            StatePayload::Erased(payload) => {
                let payload = payload.as_ref().as_any();
                if payload.is::<Trajectory>() {
                    StatePayloadWireTag::Trajectory
                } else if payload.is::<ObjectStateSample>() {
                    StatePayloadWireTag::ObjectStateSample
                } else if payload.is::<TrajectorySample>() {
                    StatePayloadWireTag::TrajectorySample
                } else if payload.is::<TrajectoryInterval>() {
                    StatePayloadWireTag::TrajectoryInterval
                } else if payload.is::<EventOutcome>() {
                    StatePayloadWireTag::EventOutcome
                } else if payload.is::<ManeuverExecutionReport>() {
                    StatePayloadWireTag::ManeuverExecutionReport
                } else if payload.is::<ActuatorCommandSample>() {
                    StatePayloadWireTag::ActuatorCommandSample
                } else if payload.is::<TranslationalCommandSample>() {
                    StatePayloadWireTag::TranslationalCommandSample
                } else if payload.is::<EventArmingSample>() {
                    StatePayloadWireTag::EventArmingSample
                } else if payload.is::<AccelDiagnostics>() {
                    StatePayloadWireTag::AccelerationDiagnostics
                } else if payload.is::<TorqueDiagnostics>() {
                    StatePayloadWireTag::TorqueDiagnostics
                } else {
                    StatePayloadWireTag::Opaque
                }
            }
        }
    }

    /// Payload identity used by exact state-port validation.
    ///
    /// Component-output envelopes expose their concrete inner payload identity;
    /// every other value uses its stored Rust type.
    pub(crate) fn port_payload_type_name(&self) -> &'static str {
        match &self.payload {
            StatePayload::Erased(payload) => payload.as_ref().type_name(),
            StatePayload::ComponentOutput(output) => output.payload_type_name(),
            StatePayload::LocatedEvent(_) => std::any::type_name::<LocatedEventSample>(),
        }
    }

    /// Producer identity embedded in component-owned payloads, when present.
    pub(crate) fn embedded_producer_id(&self) -> Option<&str> {
        match &self.payload {
            StatePayload::ComponentOutput(output) => Some(output.component_id()),
            StatePayload::LocatedEvent(_) => None,
            StatePayload::Erased(payload) => {
                let payload = payload.as_ref().as_any();
                if let Some(sample) = payload.downcast_ref::<ActuatorCommandSample>() {
                    return Some(&sample.component_id);
                }
                if let Some(sample) = payload.downcast_ref::<TranslationalCommandSample>() {
                    return Some(&sample.component_id);
                }
                payload
                    .downcast_ref::<EventArmingSample>()
                    .map(|sample| sample.source_component.as_str())
            }
        }
    }

    /// Borrow the state payload as a concrete type, when it matches.
    pub fn payload<T>(&self) -> Option<&T>
    where
        T: Any,
    {
        match &self.payload {
            StatePayload::Erased(payload) => payload.as_ref().as_any().downcast_ref::<T>(),
            StatePayload::LocatedEvent(sample) => (sample.as_ref() as &dyn Any).downcast_ref::<T>(),
            StatePayload::ComponentOutput(_) => None,
        }
    }

    /// Borrow the closed component result, when this value stores one.
    pub fn component_output(&self) -> Option<&ComponentOutput> {
        match &self.payload {
            StatePayload::Erased(_) | StatePayload::LocatedEvent(_) => None,
            StatePayload::ComponentOutput(output) => Some(output.as_ref()),
        }
    }

    /// Clone the immutable component-result allocation without cloning any
    /// response buffers.
    pub(crate) fn component_output_shared(&self) -> Option<Arc<ComponentOutput>> {
        match &self.payload {
            StatePayload::ComponentOutput(output) => Some(Arc::clone(output)),
            StatePayload::Erased(_) | StatePayload::LocatedEvent(_) => None,
        }
    }

    fn located_event_shared(&self) -> Option<Arc<LocatedEventSample>> {
        match &self.payload {
            StatePayload::LocatedEvent(sample) => Some(Arc::clone(sample)),
            StatePayload::Erased(_) | StatePayload::ComponentOutput(_) => None,
        }
    }
}

impl fmt::Debug for StateValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut debug = f.debug_struct("StateValue");
        debug
            .field("channel", &self.channel)
            .field("payload_type", &self.payload_type_name());
        match &self.payload {
            StatePayload::Erased(payload) => debug.field("payload", payload),
            StatePayload::ComponentOutput(output) => debug.field("payload", output),
            StatePayload::LocatedEvent(sample) => debug.field("payload", sample),
        };
        debug.finish()
    }
}

/// Lifecycle stage that committed one state record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum WriteStage {
    /// Initial authoritative truth staged by the kernel for a lane producer.
    KernelSeed,
    /// Execution-start seed products staged by a component before tick zero.
    ComponentSeed,
    /// Products staged while executing one scheduler tick.
    Tick,
    /// Terminal products staged during exactly-once finalization.
    Finalize,
}

impl WriteStage {
    /// Stable serialized lifecycle-stage key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::KernelSeed => "kernel_seed",
            Self::ComponentSeed => "component_seed",
            Self::Tick => "tick",
            Self::Finalize => "finalize",
        }
    }
}

/// Provenance attached to one state-channel write.
#[derive(Debug, Clone, PartialEq)]
pub struct StateProvenance {
    /// Component id that produced the value.
    pub component_id: Arc<str>,
    /// Scheduler phase in which the value was produced.
    pub phase: SimulationPhase,
    /// Lifecycle stage that committed the value.
    pub stage: WriteStage,
    /// Kernel tick index, when produced during a tick.
    pub tick_index: Option<usize>,
    /// Logical value time, when known. For point samples produced by a
    /// command-free lookahead lane this is the sample epoch, while
    /// [`Self::tick_index`] still identifies the scheduler tick that committed
    /// it.
    pub time_s: Option<f64>,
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

    /// Borrow the closed component result, when this record stores one.
    pub fn component_output(&self) -> Option<&ComponentOutput> {
        self.value.component_output()
    }

    /// Clone the immutable component-result allocation without cloning its
    /// response buffers.
    pub(crate) fn component_output_shared(&self) -> Option<Arc<ComponentOutput>> {
        self.value.component_output_shared()
    }

    /// Borrow write provenance.
    pub fn provenance(&self) -> &StateProvenance {
        &self.provenance
    }
}

/// Borrowed public metadata view for one generic state-store record.
///
/// The view deliberately exposes only the stable wire payload tag. Internal
/// Rust type names are runtime implementation details and are not duplicated
/// into retained transient ledgers or public transports.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StateRecordMetadata<'a> {
    channel: StateChannel,
    component_id: Option<&'a str>,
    quantity: &'a str,
    payload_wire_tag: StatePayloadWireTag,
    provenance: &'a StateProvenance,
    history_index: usize,
}

impl<'a> StateRecordMetadata<'a> {
    fn new(key: &'a StateKey, record: &'a StateRecord, history_index: usize) -> Self {
        Self {
            channel: key.channel(),
            component_id: key.component_id(),
            quantity: key.quantity(),
            payload_wire_tag: record.value().payload_wire_tag(),
            provenance: record.provenance(),
            history_index,
        }
    }

    fn from_transient(
        key: &'a StateKey,
        record: &'a TransientStateRecordMetadata,
        history_index: usize,
    ) -> Self {
        Self {
            channel: key.channel(),
            component_id: key.component_id(),
            quantity: key.quantity(),
            payload_wire_tag: record.payload_wire_tag,
            provenance: &record.provenance,
            history_index,
        }
    }

    /// State channel represented by this record.
    pub fn channel(&self) -> StateChannel {
        self.channel
    }

    /// Optional component owner for this state key.
    pub fn component_id(&self) -> Option<&str> {
        self.component_id
    }

    /// Quantity name within the channel.
    pub fn quantity(&self) -> &str {
        self.quantity
    }

    /// Stable payload tag suitable for public transport schemas.
    pub fn payload_wire_tag(&self) -> StatePayloadWireTag {
        self.payload_wire_tag
    }

    /// Write provenance attached to this record.
    pub fn provenance(&self) -> &StateProvenance {
        self.provenance
    }

    /// Zero-based index of this record within its key history.
    pub fn history_index(&self) -> usize {
        self.history_index
    }
}

/// Payload-free ledger entry for a latest-only scheduler projection.
#[derive(Debug, Clone)]
struct TransientStateRecordMetadata {
    payload_wire_tag: StatePayloadWireTag,
    provenance: StateProvenance,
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
/// latest-value maps and immutable located-event sequence are `Arc`-shared;
/// the retained `history` map and compact transient provenance index are
/// deep-cloned, so cloning a store costs O(total retained records plus record
/// metadata) — exactly the full-copy profile K7 removed from the barrier path.
/// Do not clone the store per tick or per barrier. A clone
/// additionally shares the channel `Arc`s, so the next write on either copy
/// counts as a real copy-on-write clone in the `cow_clones` instrumentation
/// (K7 tests assert exact values on it). Pinned by
/// `store_clone_deep_copies_history_and_shares_channel_arcs`.
#[derive(Debug, Clone, Default)]
pub(crate) struct ObjectStateStore {
    latest: BTreeMap<StateChannel, ChannelSlot>,
    history: BTreeMap<StateKey, Vec<StateRecord>>,
    /// Exhaustive provenance for latest-only scheduler projections. Payloads
    /// are deliberately absent so completed runs do not retain every dense
    /// interval and duplicate trajectory sample.
    transient_record_index: BTreeMap<StateKey, Vec<TransientStateRecordMetadata>>,
    /// Append-ordered dynamics-located event history. Each event payload has
    /// one immutable allocation shared by the latest generic record, this
    /// sequence, and every barrier snapshot. COW may clone the pointer list
    /// while an older snapshot is live, but never an event payload.
    located_events: Arc<Vec<Arc<LocatedEventSample>>>,
    /// K7: monotonic count of committed writes, bumped on every `set_channel`.
    /// Backs `store_version` so the scoped snapshot builder can skip re-cloning
    /// unchanged lanes at phase barriers.
    write_count: u64,
    /// K7: number of real copy-on-write channel-map clones (a live snapshot
    /// holding the channel `Arc` forces `Arc::make_mut` to clone the map).
    cow_clones: u64,
    /// Inclusive time through which this lane's physical state is valid.
    /// `None` while the lane remains active and unsealed.
    valid_until_s: Option<f64>,
}

/// Read-only latest-value snapshot for one object at a scheduler barrier.
///
/// K7 (FROZEN): holds per-channel `Arc` shares of the store's latest-value
/// maps plus one `Arc` share of the store's located-event sequence. A snapshot
/// taken before a write can never observe that write — the channel maps
/// mutate exclusively through `Arc::make_mut`, which clones any map a live
/// snapshot still shares, and the event pointer list follows the same COW
/// rule.
#[derive(Debug, Clone, Default)]
pub(crate) struct ObjectStateSnapshot {
    channels: BTreeMap<StateChannel, Arc<BTreeMap<StateKey, StateRecord>>>,
    located_events: Arc<Vec<Arc<LocatedEventSample>>>,
    valid_until_s: Option<f64>,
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
pub(crate) struct SimulationStateSnapshot {
    objects: BTreeMap<String, Arc<ObjectStateSnapshot>>,
}

impl ObjectStateStore {
    /// Inclusive time through which this lane's state is valid. Active lanes
    /// return `None` until the scheduler seals them at termination or run end.
    pub(crate) fn valid_until_s(&self) -> Option<f64> {
        self.valid_until_s
    }

    /// Seal lane validity at the earliest observed terminal/run boundary.
    pub(in crate::simulation::kernel) fn seal_valid_until_s(
        &mut self,
        time_s: f64,
    ) -> crate::runtime::errors::LeibnizResult<()> {
        if !time_s.is_finite() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "lane valid-until time must be finite",
            ));
        }
        let should_update = self
            .valid_until_s
            .is_none_or(|current| time_s < current - LANE_VALIDITY_TOL_S);
        if should_update {
            self.valid_until_s = Some(time_s);
            // Validity is snapshot-visible state even though it is not a
            // channel payload. Bump the store version so cached phase
            // snapshots cannot retain the previous active-lane view.
            self.write_count += 1;
        }
        Ok(())
    }

    /// Whether state from this lane may be consumed at `time_s`.
    pub(crate) fn is_valid_at(&self, time_s: f64) -> bool {
        time_s.is_finite()
            && self
                .valid_until_s
                .is_none_or(|valid_until| time_s <= valid_until + LANE_VALIDITY_TOL_S)
    }

    /// Validate the logical epoch of a staged write before any batch mutation.
    /// Once a lane is sealed, every write must prove that it belongs at or
    /// before the terminal boundary.
    pub(crate) fn validate_write_time(
        &self,
        time_s: Option<f64>,
        component_id: &str,
    ) -> crate::runtime::errors::LeibnizResult<()> {
        let Some(time_s) = time_s else {
            if let Some(valid_until_s) = self.valid_until_s {
                return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                    "component '{component_id}' attempted an un-timed write after lane validity was sealed at {valid_until_s} s"
                )));
            }
            return Ok(());
        };
        if !time_s.is_finite() {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "component '{component_id}' state-write time must be finite"
            )));
        }
        if let Some(valid_until_s) = self.valid_until_s
            && time_s > valid_until_s + LANE_VALIDITY_TOL_S
        {
            return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                "component '{component_id}' attempted a state write at {time_s} s after lane validity ended at {valid_until_s} s"
            )));
        }
        Ok(())
    }

    /// Borrow the latest record for a state key.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.latest
            .get(&key.channel())
            .and_then(|slot| slot.records.get(key))
    }

    /// Borrow retained payload history for a state key, in commit order.
    ///
    /// Dense scheduler projections use latest-only retention and therefore
    /// expose their exhaustive provenance through [`Self::record_index`]
    /// instead of retaining every payload here.
    pub fn history(&self, key: &StateKey) -> Option<&[StateRecord]> {
        self.history.get(key).map(Vec::as_slice)
    }

    /// Allocation-free borrowed metadata for every state record in this
    /// object store. Ordering is deterministic: retained keys in map order,
    /// followed by latest-only projection keys in map order.
    pub fn record_index(&self) -> impl Iterator<Item = StateRecordMetadata<'_>> + '_ {
        self.history
            .iter()
            .flat_map(|(key, records)| {
                records
                    .iter()
                    .enumerate()
                    .map(move |(index, record)| StateRecordMetadata::new(key, record, index))
            })
            .chain(
                self.transient_record_index
                    .iter()
                    .flat_map(|(key, records)| {
                        records.iter().enumerate().map(move |(index, record)| {
                            StateRecordMetadata::from_transient(key, record, index)
                        })
                    }),
            )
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
            .map(|sample| sample.state.as_ref())
    }

    /// Latest sampled trajectory state published by the trajectory component.
    pub fn latest_trajectory_sample(&self) -> Option<&TrajectorySample> {
        self.latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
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
    pub fn located_event_samples(&self) -> &[Arc<LocatedEventSample>] {
        self.located_events.as_slice()
    }

    /// Latest per-tick event-arming declaration published by one component.
    #[cfg(test)]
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

    /// Recorded body-frame rigid-body torque diagnostics.
    pub fn torque_diagnostics(&self) -> Option<&TorqueDiagnostics> {
        self.latest(&StateKey::torque_diagnostics())
            .and_then(StateRecord::payload::<TorqueDiagnostics>)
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
                    .component_output()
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
                record.component_output()
            })
    }

    /// Clone all immutable component-result allocations keyed by component id.
    /// Cloning this map never clones response buffers.
    pub(crate) fn components_shared(&self) -> BTreeMap<String, Arc<ComponentOutput>> {
        self.latest
            .values()
            .flat_map(|slot| slot.records.iter())
            .filter_map(|(key, record)| {
                if key.quantity() != COMPONENT_OUTPUT_QUANTITY {
                    return None;
                }
                record
                    .component_output_shared()
                    .map(|output| (output.component_id().to_string(), output))
            })
            .collect()
    }

    /// Clone one immutable component-result allocation without cloning its
    /// response buffers.
    pub(crate) fn component_shared(&self, component_id: &str) -> Option<Arc<ComponentOutput>> {
        self.latest
            .values()
            .flat_map(|slot| slot.records.iter())
            .find_map(|(key, record)| {
                if key.quantity() != COMPONENT_OUTPUT_QUANTITY
                    || key.component_id() != Some(component_id)
                {
                    return None;
                }
                record.component_output_shared()
            })
    }

    /// K7 (FROZEN): full latest-value snapshot — O(channels) `Arc` clones of
    /// every channel slot plus one `Arc` clone of the located-event sequence.
    ///
    /// A snapshot taken before a write can never observe that write: the
    /// channel maps mutate exclusively through `Arc::make_mut`, which clones
    /// any map this snapshot still shares, and the located-event pointer list
    /// follows the same copy-on-write rule.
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
            located_events: Arc::clone(&self.located_events),
            valid_until_s: self.valid_until_s,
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
    /// The located-event sequence is included only when the scope covers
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
                Arc::clone(&self.located_events)
            } else {
                Arc::default()
            },
            valid_until_s: self.valid_until_s,
        }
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
        // Located events have one immutable payload allocation. The generic
        // latest record and dedicated append sequence share that allocation;
        // a live snapshot can force only a pointer-list COW clone.
        if key == StateKey::located_event()
            && let Some(sample) = record.value.located_event_shared()
        {
            Arc::make_mut(&mut self.located_events).push(sample);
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
        match key.history_retention() {
            HistoryRetention::Retained => self.history.entry(key).or_default().push(record),
            HistoryRetention::LatestOnly => {
                self.transient_record_index.entry(key).or_default().push(
                    TransientStateRecordMetadata {
                        payload_wire_tag: record.value().payload_wire_tag(),
                        provenance: record.provenance().clone(),
                    },
                );
            }
        }
    }
}

impl ObjectStateSnapshot {
    /// Inclusive time through which this lane's state is valid in this
    /// barrier snapshot. Active lanes remain unsealed (`None`).
    pub(crate) fn valid_until_s(&self) -> Option<f64> {
        self.valid_until_s
    }

    /// Whether state from this lane may be consumed at `time_s`.
    pub(crate) fn is_valid_at(&self, time_s: f64) -> bool {
        time_s.is_finite()
            && self
                .valid_until_s
                .is_none_or(|valid_until| time_s <= valid_until + LANE_VALIDITY_TOL_S)
    }

    /// Borrow the latest record for a state key in this barrier snapshot.
    pub fn latest(&self, key: &StateKey) -> Option<&StateRecord> {
        self.channels
            .get(&key.channel())
            .and_then(|records| records.get(key))
    }

    /// Latest authoritative object state in this barrier snapshot.
    #[cfg(test)]
    pub fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        self.latest(&StateKey::object_state())
            .and_then(StateRecord::payload::<ObjectStateSample>)
    }

    /// Append-ordered history of dynamics-located sub-tick events in this
    /// barrier snapshot (consumers keep their own cursor).
    pub fn located_event_samples(&self) -> &[Arc<LocatedEventSample>] {
        self.located_events.as_slice()
    }

    /// Latest per-tick event-arming declaration in this barrier snapshot.
    #[cfg(test)]
    pub fn latest_event_arming_sample(&self, source_component: &str) -> Option<&EventArmingSample> {
        self.latest(&StateKey::event_arming(source_component))
            .and_then(StateRecord::payload::<EventArmingSample>)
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
    fn canonical_simulation_schema_has_no_unreachable_numeric_component_state_variant() {
        let production_prefix = |source: &'static str| {
            source
                .split("\n#[cfg(test)]")
                .next()
                .expect("production source prefix")
        };
        for (source_name, source, forbidden) in [
            (
                "state.rs",
                production_prefix(include_str!("state.rs")),
                &[
                    "pub struct ComponentState",
                    "StatePayload::ComponentState",
                    "StatePayloadWireTag::ComponentState",
                    "fn component_state(",
                    "fn component_state_samples(",
                ][..],
            ),
            (
                "component.rs",
                production_prefix(include_str!("component.rs")),
                &[
                    "latest_component_state_sample",
                    "StatePort::component_state",
                ][..],
            ),
            (
                "unit_of_work.rs",
                include_str!("unit_of_work.rs"),
                &["put_component_state"][..],
            ),
            (
                "simulation/mod.rs",
                include_str!("../mod.rs"),
                &["component_state_samples", "ComponentState,"][..],
            ),
            (
                "kernel/mod.rs",
                include_str!("mod.rs"),
                &["ComponentState,"][..],
            ),
            (
                "config/output/mod.rs",
                include_str!("../../../../config/src/output/mod.rs"),
                &["\"component_state\""][..],
            ),
        ] {
            for spelling in forbidden {
                assert!(
                    !source.contains(spelling),
                    "{source_name} reintroduced unreachable schema spelling {spelling:?}",
                );
            }
        }

        let pinned = [
            (StatePayloadWireTag::Trajectory, "trajectory"),
            (
                StatePayloadWireTag::ObjectStateSample,
                "object_state_sample",
            ),
            (StatePayloadWireTag::TrajectorySample, "trajectory_sample"),
            (
                StatePayloadWireTag::TrajectoryInterval,
                "trajectory_interval",
            ),
            (StatePayloadWireTag::EventOutcome, "event_outcome"),
            (
                StatePayloadWireTag::ManeuverExecutionReport,
                "maneuver_execution_report",
            ),
            (
                StatePayloadWireTag::ActuatorCommandSample,
                "actuator_command_sample",
            ),
            (
                StatePayloadWireTag::TranslationalCommandSample,
                "translational_command_sample",
            ),
            (
                StatePayloadWireTag::LocatedEventSample,
                "located_event_sample",
            ),
            (
                StatePayloadWireTag::EventArmingSample,
                "event_arming_sample",
            ),
            (
                StatePayloadWireTag::AccelerationDiagnostics,
                "acceleration_diagnostics",
            ),
            (StatePayloadWireTag::TorqueDiagnostics, "torque_diagnostics"),
            (StatePayloadWireTag::AdcsComponentRun, "adcs_component_run"),
            (StatePayloadWireTag::RpoComponentRun, "rpo_component_run"),
            (StatePayloadWireTag::Opaque, "opaque"),
        ];
        for (tag, expected) in pinned {
            assert_eq!(tag.as_str(), expected);
        }
        assert_eq!(
            StateValue::new(StateChannel::Diagnostics, TorqueDiagnostics::default())
                .payload_wire_tag(),
            StatePayloadWireTag::TorqueDiagnostics,
        );
        assert_eq!(
            StateValue::new(
                StateChannel::Diagnostics,
                SensorState {
                    sample_count: 1,
                    healthy: true,
                }
            )
            .payload_wire_tag(),
            StatePayloadWireTag::Opaque
        );
    }

    #[test]
    fn lane_validity_is_snapshot_isolated_and_keeps_the_earliest_boundary() {
        let mut store = ObjectStateStore::default();
        let active_snapshot = store.snapshot_latest();
        let version_before_seal = store.store_version();

        assert_eq!(store.valid_until_s(), None);
        assert!(active_snapshot.is_valid_at(1_000.0));

        store
            .seal_valid_until_s(35.0)
            .expect("finite validity boundary should seal");
        assert_eq!(store.valid_until_s(), Some(35.0));
        assert_eq!(store.store_version(), version_before_seal + 1);
        assert!(store.is_valid_at(35.0));
        assert!(!store.is_valid_at(35.0 + 1.0e-6));

        // A barrier snapshot taken before termination remains immutable; the
        // next barrier observes the newly sealed lane.
        assert!(active_snapshot.is_valid_at(1_000.0));
        let sealed_snapshot = store.snapshot_latest();
        assert_eq!(sealed_snapshot.valid_until_s(), Some(35.0));
        assert!(!sealed_snapshot.is_valid_at(35.0 + 1.0e-6));

        // Run-end finalization must not widen an earlier terminal boundary or
        // invalidate the snapshot cache with a no-op version bump.
        let version_after_terminal = store.store_version();
        store
            .seal_valid_until_s(60.0)
            .expect("later run boundary should be a no-op");
        assert_eq!(store.valid_until_s(), Some(35.0));
        assert_eq!(store.store_version(), version_after_terminal);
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
            StateKey::for_component(StateChannel::Diagnostics, "sensor", "sensor_state"),
            StateValue::new(
                StateChannel::Diagnostics,
                SensorState {
                    sample_count: 42,
                    healthy: true,
                },
            ),
            StateProvenance {
                component_id: Arc::from("sensor"),
                phase: SimulationPhase::Sensor,
                stage: WriteStage::Tick,
                tick_index: Some(7),
                time_s: Some(1.0),
            },
        );

        let records = store.record_index().collect::<Vec<_>>();

        assert_eq!(records.len(), 1);
        let record = &records[0];
        assert_eq!(record.channel(), StateChannel::Diagnostics);
        assert_eq!(record.component_id(), Some("sensor"));
        assert_eq!(record.quantity(), "sensor_state");
        assert_eq!(record.payload_wire_tag(), StatePayloadWireTag::Opaque);
        assert_eq!(record.provenance().component_id.as_ref(), "sensor");
        assert_eq!(record.provenance().phase, SimulationPhase::Sensor);
        assert_eq!(record.provenance().stage, WriteStage::Tick);
        assert_eq!(record.provenance().tick_index, Some(7));
        assert_eq!(record.provenance().time_s, Some(1.0));
        assert_eq!(record.history_index(), 0);
    }

    #[test]
    fn high_volume_scheduler_projections_retain_latest_payloads_with_exhaustive_metadata() {
        const WRITE_COUNT: usize = 4_096;
        const RETAINED_TRANSIENT_PAYLOAD_CEILING: usize = 3;

        let mut store = ObjectStateStore::default();
        let sample_key = StateKey::trajectory_sample();
        let interval_key = StateKey::trajectory_interval();
        let arming_key = StateKey::event_arming("rpo");
        for index in 0..WRITE_COUNT {
            let provenance = StateProvenance {
                component_id: Arc::from("trajectory"),
                phase: SimulationPhase::Integrate,
                stage: WriteStage::Tick,
                tick_index: Some(index),
                time_s: Some(index as f64),
            };
            store.set_channel(
                sample_key.clone(),
                StateValue::new(StateChannel::Trajectory, index),
                provenance.clone(),
            );
            store.set_channel(
                interval_key.clone(),
                StateValue::new(StateChannel::Trajectory, index),
                provenance.clone(),
            );
            store.set_channel(
                arming_key.clone(),
                StateValue::new(
                    StateChannel::Actuation,
                    EventArmingSample {
                        source_component: "rpo".to_string(),
                        tick_index: index,
                        time_s: index as f64,
                        armed_indices: vec![index % 3],
                    },
                ),
                provenance,
            );
        }

        assert!(store.history(&sample_key).is_none());
        assert!(store.history(&interval_key).is_none());
        assert!(store.history(&arming_key).is_none());
        assert_eq!(
            store
                .latest(&sample_key)
                .and_then(StateRecord::payload::<usize>),
            Some(&(WRITE_COUNT - 1)),
        );
        assert_eq!(
            store
                .latest(&interval_key)
                .and_then(StateRecord::payload::<usize>),
            Some(&(WRITE_COUNT - 1)),
        );
        assert_eq!(
            store
                .latest_event_arming_sample("rpo")
                .map(|sample| (sample.tick_index, sample.armed_indices.as_slice())),
            Some((WRITE_COUNT - 1, &[(WRITE_COUNT - 1) % 3][..])),
        );

        let retained_transient_payloads = [&sample_key, &interval_key, &arming_key]
            .into_iter()
            .filter(|key| store.latest(key).is_some())
            .count();
        assert_eq!(
            retained_transient_payloads,
            RETAINED_TRANSIENT_PAYLOAD_CEILING,
        );
        let transient_metadata_count = store
            .record_index()
            .into_iter()
            .filter(|record| {
                record.quantity() == TRAJECTORY_SAMPLE_QUANTITY
                    || record.quantity() == TRAJECTORY_INTERVAL_QUANTITY
                    || record.quantity() == EVENT_ARMING_QUANTITY
            })
            .count();
        assert_eq!(transient_metadata_count, WRITE_COUNT * 3);
    }

    // ---- K7 copy-on-write store tests (exact assertions, tolerance 0) ----

    fn test_provenance(component_id: &str) -> StateProvenance {
        StateProvenance {
            component_id: Arc::from(component_id),
            phase: SimulationPhase::Sensor,
            stage: WriteStage::Tick,
            tick_index: Some(0),
            time_s: Some(0.0),
        }
    }

    /// Write a typed test scalar record on `channel` for `component_id`.
    fn write_scalar(
        store: &mut ObjectStateStore,
        channel: StateChannel,
        component_id: &str,
        value: f64,
    ) {
        store.set_channel(
            StateKey::for_component(channel, component_id, "test_scalar"),
            StateValue::new(channel, value),
            test_provenance(component_id),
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
            StateValue::from_located_event(sample),
            test_provenance("trajectory"),
        );
    }

    fn assert_located_events_equal(
        actual: &[Arc<LocatedEventSample>],
        expected: &[LocatedEventSample],
    ) {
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
        let key = StateKey::for_component(StateChannel::Diagnostics, "sensor", "test_scalar");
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
        let power_key = StateKey::for_component(StateChannel::Power, "eps", "test_scalar");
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
    fn channel_iteration_order_matches_flat_key_order() {
        let mut store = ObjectStateStore::default();
        // Mixed component ids and quantities across channels.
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
        assert_eq!(flattened.len(), 4);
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
        let key = StateKey::for_component(StateChannel::Diagnostics, "sensor", "test_scalar");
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

    /// With an event firing every phase and a live Events-scoped barrier
    /// snapshot cached across phases, COW clones only the pointer list. Every
    /// snapshot and the latest generic record continue to point at the one
    /// durable allocation for each event payload.
    #[test]
    fn located_event_payloads_remain_shared_under_live_snapshots() {
        let mut store = ObjectStateStore::default();
        let mut scope = ChannelReadScope::new();
        scope.insert(StateChannel::Events);

        const PHASES: usize = 4_096;
        let mut expected = Vec::with_capacity(PHASES);
        let mut payloads = Vec::with_capacity(PHASES);
        // Barrier 0: the cache takes its first snapshot before any event.
        let mut cache = store.snapshot_scoped(&scope);
        for index in 0..PHASES {
            // Phase body: one event write while the cached snapshot is live.
            let event = test_located_event(index, index as f64);
            write_located_event(&mut store, event.clone());
            expected.push(event);
            payloads.push(Arc::clone(
                store
                    .located_event_samples()
                    .last()
                    .expect("event append should retain its shared payload"),
            ));
            // The snapshot taken BEFORE this write never observes it.
            assert_eq!(cache.located_event_samples().len(), index);
            assert_located_events_equal(cache.located_event_samples(), &expected[..index]);
            // Next barrier: the cache slot replaces (drops) the old snapshot.
            cache = store.snapshot_scoped(&scope);
            assert_located_events_equal(cache.located_event_samples(), &expected);
        }
        assert_eq!(store.located_event_samples().len(), PHASES);
        assert_located_events_equal(store.located_event_samples(), &expected);

        for (stored, pinned) in store.located_event_samples().iter().zip(&payloads) {
            assert!(
                Arc::ptr_eq(stored, pinned),
                "event payload {}/{} was deep-cloned",
                stored.event_index,
                PHASES
            );
        }
        let latest = store
            .latest(&StateKey::located_event())
            .and_then(|record| record.value.located_event_shared())
            .expect("latest located-event record should retain the shared payload");
        assert!(Arc::ptr_eq(
            &latest,
            store
                .located_event_samples()
                .last()
                .expect("event sequence should be nonempty")
        ));
        assert!(store.history(&StateKey::located_event()).is_none());
        assert_eq!(
            store
                .record_index()
                .into_iter()
                .filter(|record| record.quantity() == LOCATED_EVENT_QUANTITY)
                .count(),
            PHASES
        );

        // Event-free barriers share the same sequence allocation.
        let idle_a = store.snapshot_scoped(&scope);
        let idle_b = store.snapshot_scoped(&scope);
        assert_located_events_equal(idle_a.located_event_samples(), &expected);
        assert_located_events_equal(idle_b.located_event_samples(), &expected);
        assert!(Arc::ptr_eq(&idle_a.located_events, &idle_b.located_events));
    }
}
