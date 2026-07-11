//! Staged per-phase state writes for deterministic component execution.

use std::sync::Arc;

use super::{
    component::{ComponentContract, SimulationPhase, SimulationTick, StateChannel},
    state::{
        ActuatorCommandSample, CommandState, ComponentOutput, EventArmingSample,
        LocatedEventSample, ObjectStateSample, ObjectStateStore, StateKey, StatePort,
        StateProvenance, StateValue, TrajectoryInterval, TrajectorySample,
        TranslationalCommandPayload, TranslationalCommandSample, WriteStage,
    },
};
use crate::{
    dynamics::{
        attitude::ActuatorCommands,
        dynamics::perturbations::diagnostics::AccelDiagnostics,
        propagation::{ManeuverExecutionReport, service::EventOutcome},
        rpo::TranslationalCommand,
        trajectory::Trajectory,
    },
    mission::spacecraft::SpacecraftState,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Staged write emitted by a component during a scheduler tick or finalize step.
#[derive(Debug)]
pub struct StateWrite {
    key: StateKey,
    value: StateValue,
    /// Logical epoch of a point sample. This may differ from the scheduler
    /// tick that commits a command-free lookahead sample.
    provenance_time_s: Option<f64>,
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            component::{ComponentCadence, ComponentKind, SimulationPhase},
            state::StateRecord,
        },
        *,
    };
    use crate::mission::spacecraft::{FrameSpec, TimeTag};

    fn contract_with_writes(id: &str, writes: Vec<StatePort>) -> ComponentContract {
        ComponentContract::new(
            id,
            ComponentKind::Trajectory,
            SimulationPhase::Guidance,
            ComponentCadence::ControlTick {
                dt_s: 1.0,
                tick_count: 4,
            },
            Vec::new(),
            writes,
        )
    }

    fn tick(index: usize, time_s: f64) -> SimulationTick {
        SimulationTick { index, time_s }
    }

    #[test]
    fn located_event_samples_commit_and_survive_the_snapshot() {
        let contract = contract_with_writes("dynamics", vec![StatePort::located_event("dynamics")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_located_event_sample(
            2,
            2.375,
            0,
            "koz[0]".to_string(),
            -1.5e-4,
            vec![1.0, 2.0, 3.0],
        );
        writes.put_located_event_sample(
            2,
            2.5,
            1,
            "corridor[1]".to_string(),
            0.0,
            vec![4.0, 5.0, 6.0],
        );
        writes
            .commit_tick(&mut state, &contract, tick(2, 2.0))
            .expect("declared Events write should commit");

        let samples = state.located_event_samples();
        assert_eq!(samples.len(), 2, "append-ordered full history");
        assert_eq!(samples[0].tick_index, 2);
        assert_eq!(samples[0].time_s, 2.375);
        assert_eq!(samples[0].event_index, 0);
        assert_eq!(samples[0].event_id, "koz[0]");
        assert_eq!(samples[0].value, -1.5e-4);
        assert_eq!(samples[0].state_flat, vec![1.0, 2.0, 3.0]);
        assert_eq!(samples[1].event_id, "corridor[1]");

        let records = state
            .record_index()
            .into_iter()
            .filter(|record| record.quantity() == "located_event")
            .collect::<Vec<_>>();
        assert_eq!(records.len(), 2);
        assert_eq!(records[0].provenance().tick_index, Some(2));
        assert_eq!(records[0].provenance().time_s, Some(2.375));
        assert_eq!(records[1].provenance().tick_index, Some(2));
        assert_eq!(records[1].provenance().time_s, Some(2.5));

        let snapshot = state.snapshot_latest();
        let snapshot_samples = snapshot.located_event_samples();
        assert_eq!(
            snapshot_samples.len(),
            2,
            "full event history must survive the per-phase snapshot clone"
        );
        assert_eq!(snapshot_samples[0].event_id, "koz[0]");
        assert_eq!(snapshot_samples[1].state_flat, vec![4.0, 5.0, 6.0]);
    }

    #[test]
    fn located_event_commit_requires_a_declared_events_write() {
        let contract = contract_with_writes("fsw", vec![StatePort::actuator_command("fsw")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_located_event_sample(0, 0.5, 0, "koz[0]".to_string(), 0.0, vec![1.0]);
        let err = writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect_err("undeclared Events write must be rejected");

        assert!(
            err.to_string()
                .contains("attempted to write undeclared exact state port"),
            "unexpected error: {err}"
        );
        assert!(state.located_event_samples().is_empty());
    }

    #[test]
    fn event_arming_samples_commit_and_survive_the_snapshot() {
        let contract = contract_with_writes("rpo", vec![StatePort::event_arming("rpo")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 0, 0.0, vec![0, 2]);
        writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect("declared Actuation write should commit");

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 1, 1.0, vec![2]);
        writes
            .commit_tick(&mut state, &contract, tick(1, 1.0))
            .expect("declared Actuation write should commit");

        let latest = state
            .latest_event_arming_sample("rpo")
            .expect("latest arming sample");
        assert_eq!(latest.source_component, "rpo");
        assert_eq!(latest.tick_index, 1);
        assert_eq!(latest.time_s, 1.0);
        assert_eq!(latest.armed_indices, vec![2]);
        assert!(state.latest_event_arming_sample("other").is_none());

        let snapshot = state.snapshot_latest();
        let snapshot_latest = snapshot
            .latest_event_arming_sample("rpo")
            .expect("arming sample must survive the per-phase snapshot clone");
        assert_eq!(snapshot_latest.tick_index, 1);
        assert_eq!(snapshot_latest.armed_indices, vec![2]);
        assert!(snapshot.latest_event_arming_sample("other").is_none());

        assert!(state.history(&StateKey::event_arming("rpo")).is_none());
        let arming_records = state
            .record_index()
            .into_iter()
            .filter(|record| record.quantity() == "event_arming")
            .collect::<Vec<_>>();
        assert_eq!(arming_records.len(), 2);
        assert_eq!(arming_records[0].provenance().tick_index, Some(0));
        assert_eq!(arming_records[1].provenance().tick_index, Some(1));
    }

    #[test]
    fn event_arming_commit_requires_a_declared_actuation_write() {
        let contract = contract_with_writes("rpo", vec![StatePort::located_event("rpo")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 0, 0.0, vec![0]);
        let err = writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect_err("undeclared Actuation write must be rejected");

        assert!(
            err.to_string()
                .contains("attempted to write undeclared exact state port"),
            "unexpected error: {err}"
        );
        assert!(state.latest_event_arming_sample("rpo").is_none());
    }

    #[test]
    fn commit_rejects_component_scoped_key_owned_by_another_component() {
        // "impostor" declares an Actuation write, but stages its actuator
        // command under ANOTHER component's id; the commit-time ownership
        // gate must reject it naming both ids.
        let contract =
            contract_with_writes("impostor", vec![StatePort::actuator_command("impostor")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample(
            "victim".to_string(),
            0,
            0.0,
            ActuatorCommands::default(),
        );
        let err = writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect_err("a component-scoped key under another component's id must be rejected");

        let msg = err.to_string();
        assert!(
            msg.contains("component 'impostor'") && msg.contains("owner='victim'"),
            "error should name both the committer and the key owner: {msg}"
        );
        assert!(state.actuator_command_samples("victim").is_empty());
    }

    #[test]
    fn commit_accepts_component_scoped_key_owned_by_the_committer() {
        let contract = contract_with_writes("fsw", vec![StatePort::actuator_command("fsw")]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("fsw".to_string(), 0, 0.0, ActuatorCommands::default());
        writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect("a component's own scoped key must commit");
        assert_eq!(state.actuator_command_samples("fsw").len(), 1);
    }

    #[test]
    fn commit_rejects_mismatched_key_and_value_channels() {
        let mut writes = StateUnitOfWork::new();
        writes.put_channel(
            StateKey::trajectory(),
            StateValue::new(StateChannel::Diagnostics, vec![1.0, 2.0, 3.0]),
        );

        let mut state = ObjectStateStore::default();
        let contract = contract_with_writes("kernel", vec![StatePort::trajectory("kernel")]);
        let err = writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect_err("mismatched state channel should fail");

        assert!(
            err.to_string().contains("did not match value channel"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn invalid_later_write_leaves_store_byte_identical() {
        let contract = contract_with_writes("fsw", vec![StatePort::actuator_command("fsw")]);
        let mut state = ObjectStateStore::default();
        let mut initial = StateUnitOfWork::new();
        initial.put_actuator_command_sample("fsw", 0, 0.0, ActuatorCommands::default());
        initial
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect("initial exact write should commit");
        let before_debug = format!("{state:#?}");
        let before_index = state
            .record_index()
            .map(|record| {
                (
                    record.channel(),
                    record.component_id().map(str::to_string),
                    record.quantity().to_string(),
                    record.payload_wire_tag(),
                    record.provenance().clone(),
                    record.history_index(),
                )
            })
            .collect::<Vec<_>>();
        let before_version = state.store_version();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("fsw", 1, 1.0, ActuatorCommands::default());
        writes.put_channel(
            StateKey::actuator_command("fsw"),
            StateValue::new(StateChannel::Actuation, vec![3.0]),
        );
        let error = writes
            .commit_tick(&mut state, &contract, tick(1, 1.0))
            .expect_err("the later wrong-payload write must reject the whole batch");

        assert!(error.to_string().contains("undeclared exact state port"));
        assert_eq!(state.store_version(), before_version);
        let after_index = state
            .record_index()
            .map(|record| {
                (
                    record.channel(),
                    record.component_id().map(str::to_string),
                    record.quantity().to_string(),
                    record.payload_wire_tag(),
                    record.provenance().clone(),
                    record.history_index(),
                )
            })
            .collect::<Vec<_>>();
        assert_eq!(after_index, before_index);
        assert_eq!(format!("{state:#?}"), before_debug);
    }

    #[test]
    fn embedded_wrong_producer_fails_before_mutation() {
        let contract = contract_with_writes("fsw", vec![StatePort::actuator_command("fsw")]);
        let mut writes = StateUnitOfWork::new();
        writes.put_channel(
            StateKey::actuator_command("fsw"),
            StateValue::new(
                StateChannel::Actuation,
                ActuatorCommandSample {
                    component_id: "impostor".to_string(),
                    sample_index: 0,
                    time_s: 0.0,
                    state: CommandState::Active(ActuatorCommands::default()),
                },
            ),
        );
        let mut state = ObjectStateStore::default();

        let error = writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect_err("embedded producer identity must match the exact port producer");

        assert!(
            error
                .to_string()
                .contains("payload for producer 'impostor'")
        );
        assert_eq!(state.store_version(), 0);
        assert!(state.record_index().next().is_none());
    }

    #[test]
    fn lifecycle_commit_methods_stamp_truthful_stage_and_time() {
        let contract = contract_with_writes("fsw", vec![StatePort::actuator_command("fsw")]);
        let key = StateKey::actuator_command("fsw");
        let mut state = ObjectStateStore::default();

        for (sample_index, stage) in [
            (0, WriteStage::ComponentSeed),
            (1, WriteStage::Tick),
            (2, WriteStage::Finalize),
        ] {
            let mut writes = StateUnitOfWork::new();
            writes.put_actuator_command_sample(
                "fsw",
                sample_index,
                sample_index as f64,
                ActuatorCommands::default(),
            );
            match stage {
                WriteStage::ComponentSeed => writes
                    .commit_component_seed(&mut state, &contract, 0.0)
                    .expect("component seed should commit"),
                WriteStage::Tick => writes
                    .commit_tick(&mut state, &contract, tick(1, 1.0))
                    .expect("tick should commit"),
                WriteStage::Finalize => writes
                    .commit_finalize(&mut state, &contract, 2.0)
                    .expect("finalize should commit"),
                WriteStage::KernelSeed => unreachable!(),
            }
        }

        let records = state.history(&key).expect("all lifecycle records");
        assert_eq!(records[0].provenance().stage, WriteStage::ComponentSeed);
        assert_eq!(records[0].provenance().time_s, Some(0.0));
        assert_eq!(records[0].provenance().tick_index, None);
        assert_eq!(records[1].provenance().stage, WriteStage::Tick);
        assert_eq!(records[1].provenance().time_s, Some(1.0));
        assert_eq!(records[1].provenance().tick_index, Some(1));
        assert_eq!(records[2].provenance().stage, WriteStage::Finalize);
        assert_eq!(records[2].provenance().time_s, Some(2.0));
        assert_eq!(records[2].provenance().tick_index, None);
    }

    #[test]
    fn sealed_lane_rejects_late_writes_atomically_including_refined_samples() {
        let contract = contract_with_writes(
            "dynamics",
            vec![
                StatePort::actuator_command("dynamics"),
                StatePort::located_event("dynamics"),
            ],
        );
        let state_key = StateKey::actuator_command("dynamics");
        let mut state = ObjectStateStore::default();
        state
            .seal_valid_until_s(1.0)
            .expect("finite lane boundary should seal");
        let version_before = state.store_version();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("dynamics", 1, 1.0, ActuatorCommands::default());
        writes.put_located_event_sample(1, 1.25, 0, "late-event".to_string(), 0.0, vec![1.0]);
        let error = writes
            .commit_tick(&mut state, &contract, tick(1, 1.0))
            .expect_err("refined event time after lane validity must reject the whole batch");
        assert!(error.to_string().contains("after lane validity ended"));
        assert_eq!(state.store_version(), version_before);
        assert!(state.latest(&state_key).is_none());
        assert!(state.located_event_samples().is_empty());

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("dynamics", 2, 4.0, ActuatorCommands::default());
        let error = writes
            .commit_finalize(&mut state, &contract, 4.0)
            .expect_err("run-end finalization must not write after a terminal boundary");
        assert!(error.to_string().contains("after lane validity ended"));
        assert_eq!(state.store_version(), version_before);
        assert!(state.latest(&state_key).is_none());
    }

    #[test]
    fn kernel_seed_records_dynamics_producer_and_seed_time() {
        let contract =
            contract_with_writes("trajectory", vec![StatePort::object_state("trajectory")]);
        let state_value = SpacecraftState::translational(
            TimeTag::EphemerisTime(12.0),
            FrameSpec::physical("J2000"),
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
        )
        .expect("state should validate");
        let mut writes = StateUnitOfWork::new();
        writes.put_object_state_sample(0, 12.0, state_value);
        let mut state = ObjectStateStore::default();

        writes
            .commit_kernel_seed(&mut state, &contract, 12.0)
            .expect("kernel seed should commit through the exact dynamics port");

        let record = state
            .latest(&StateKey::object_state())
            .expect("kernel seed record");
        assert_eq!(record.provenance().component_id.as_ref(), "trajectory");
        assert_eq!(record.provenance().phase, SimulationPhase::Environment);
        assert_eq!(record.provenance().stage, WriteStage::KernelSeed);
        assert_eq!(record.provenance().tick_index, None);
        assert_eq!(record.provenance().time_s, Some(12.0));
    }

    #[test]
    fn dynamics_state_and_trajectory_projection_share_one_state_allocation() {
        let contract = contract_with_writes(
            "trajectory",
            vec![
                StatePort::object_state("trajectory"),
                StatePort::trajectory_sample("trajectory"),
            ],
        );
        let sample = SpacecraftState::translational(
            TimeTag::RelativeSeconds(1.0),
            FrameSpec::physical("J2000"),
            [7000.0, 1.0, 0.0],
            [0.0, 7.5, 0.0],
        )
        .expect("state should validate");
        let mut writes = StateUnitOfWork::new();
        writes.put_dynamics_state_sample(1, 1.0, sample);
        let mut state = ObjectStateStore::default();

        writes
            .commit_tick(&mut state, &contract, tick(0, 0.0))
            .expect("paired truth write should commit");

        let authoritative = state
            .history(&StateKey::object_state())
            .expect("authoritative history")
            .first()
            .and_then(StateRecord::payload::<ObjectStateSample>)
            .expect("object-state payload");
        let projection = state
            .latest(&StateKey::trajectory_sample())
            .and_then(StateRecord::payload::<TrajectorySample>)
            .expect("latest trajectory projection");
        assert!(Arc::ptr_eq(&authoritative.state, &projection.state));
        assert!(state.history(&StateKey::trajectory_sample()).is_none());
        assert_eq!(
            state
                .record_index()
                .filter(|record| record.quantity() == "sample")
                .count(),
            1,
        );
    }
}

/// Staged writes emitted by components during a scheduler tick or finalize step.
#[derive(Debug, Default)]
pub(crate) struct StateUnitOfWork {
    writes: Vec<StateWrite>,
}

impl StateUnitOfWork {
    /// Create an empty staged write set.
    pub fn new() -> Self {
        Self::default()
    }

    /// Stage an arbitrary state-channel value.
    pub fn put_channel(&mut self, key: StateKey, value: StateValue) {
        self.writes.push(StateWrite {
            key,
            value,
            provenance_time_s: None,
        });
    }

    /// Stage a point sample whose logical epoch must survive independently of
    /// the scheduler tick that happens to commit it.
    fn put_sample_channel(&mut self, key: StateKey, value: StateValue, time_s: f64) {
        self.writes.push(StateWrite {
            key,
            value,
            provenance_time_s: Some(time_s),
        });
    }

    /// Stage a trajectory output.
    pub fn put_trajectory(&mut self, trajectory: Trajectory) {
        self.put_channel(
            StateKey::trajectory(),
            StateValue::new(StateChannel::Trajectory, trajectory),
        );
    }

    /// Stage one authoritative object-state sample.
    pub fn put_object_state_sample(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: SpacecraftState,
    ) {
        self.put_object_state_sample_shared(sample_index, time_s, Arc::new(state));
    }

    fn put_object_state_sample_shared(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: Arc<SpacecraftState>,
    ) {
        self.put_sample_channel(
            StateKey::object_state(),
            StateValue::new(
                StateChannel::ObjectState,
                ObjectStateSample {
                    sample_index,
                    time_s,
                    state,
                },
            ),
            time_s,
        );
    }

    fn put_trajectory_sample_shared(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: Arc<SpacecraftState>,
    ) {
        self.put_sample_channel(
            StateKey::trajectory_sample(),
            StateValue::new(
                StateChannel::Trajectory,
                TrajectorySample {
                    sample_index,
                    time_s,
                    state,
                },
            ),
            time_s,
        );
    }

    /// Stage the authoritative object-state write and its transient trajectory
    /// projection over one shared immutable state allocation.
    pub fn put_dynamics_state_sample(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: SpacecraftState,
    ) {
        let state = Arc::new(state);
        self.put_object_state_sample_shared(sample_index, time_s, Arc::clone(&state));
        self.put_trajectory_sample_shared(sample_index, time_s, state);
    }

    /// Stage only the transient trajectory projection of an already-published
    /// authoritative state.
    pub fn put_trajectory_state_projection(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: Arc<SpacecraftState>,
    ) {
        self.put_trajectory_sample_shared(sample_index, time_s, state);
    }

    /// Stage one integrated trajectory interval.
    pub fn put_trajectory_interval(
        &mut self,
        interval_index: usize,
        start_time_s: f64,
        end_time_s: f64,
        trajectory: Arc<Trajectory>,
    ) {
        self.put_channel(
            StateKey::trajectory_interval(),
            StateValue::new(
                StateChannel::Trajectory,
                TrajectoryInterval {
                    interval_index,
                    start_time_s,
                    end_time_s,
                    trajectory,
                },
            ),
        );
    }

    /// Stage one active actuator command sample.
    pub fn put_actuator_command_sample(
        &mut self,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
        commands: ActuatorCommands,
    ) {
        let component_id = component_id.into();
        self.put_channel(
            StateKey::actuator_command(component_id.clone()),
            StateValue::new(
                StateChannel::Actuation,
                ActuatorCommandSample {
                    component_id,
                    sample_index,
                    time_s,
                    state: CommandState::Active(commands),
                },
            ),
        );
    }

    /// Explicitly cease an actuator command port at this scheduler tick.
    pub fn put_actuator_command_ceased(
        &mut self,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
    ) {
        let component_id = component_id.into();
        self.put_channel(
            StateKey::actuator_command(component_id.clone()),
            StateValue::new(
                StateChannel::Actuation,
                ActuatorCommandSample {
                    component_id,
                    sample_index,
                    time_s,
                    state: CommandState::Ceased,
                },
            ),
        );
    }

    /// Stage one active translational guidance command sample.
    pub fn put_translational_command_sample(
        &mut self,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
        command: TranslationalCommand,
        resolved_delta_v_inertial_km_s: Option<[f64; 3]>,
    ) {
        let component_id = component_id.into();
        self.put_channel(
            StateKey::translational_command(component_id.clone()),
            StateValue::new(
                StateChannel::Actuation,
                TranslationalCommandSample {
                    component_id,
                    sample_index,
                    time_s,
                    state: CommandState::Active(TranslationalCommandPayload {
                        command,
                        resolved_delta_v_inertial_km_s,
                    }),
                },
            ),
        );
    }

    /// Explicitly cease a translational command port at this scheduler tick.
    pub fn put_translational_command_ceased(
        &mut self,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
    ) {
        let component_id = component_id.into();
        self.put_channel(
            StateKey::translational_command(component_id.clone()),
            StateValue::new(
                StateChannel::Actuation,
                TranslationalCommandSample {
                    component_id,
                    sample_index,
                    time_s,
                    state: CommandState::Ceased,
                },
            ),
        );
    }

    /// Stage explicit cessation for every command port declared by a
    /// component that just completed or terminated its lane.
    pub(crate) fn put_declared_command_cessation(
        &mut self,
        contract: &ComponentContract,
        tick: SimulationTick,
    ) {
        for port in contract.writes() {
            if port.is_actuator_command() {
                self.put_actuator_command_ceased(contract.id(), tick.index, tick.time_s);
            } else if port.is_translational_command() {
                self.put_translational_command_ceased(contract.id(), tick.index, tick.time_s);
            }
        }
    }

    /// Stage one sub-tick event located by the lane dynamics component
    /// (StateChannel::Events; the committing contract must declare an Events
    /// write).
    pub fn put_located_event_sample(
        &mut self,
        tick_index: usize,
        time_s: f64,
        event_index: usize,
        event_id: String,
        value: f64,
        state_flat: Vec<f64>,
    ) {
        self.put_sample_channel(
            StateKey::located_event(),
            StateValue::from_located_event(LocatedEventSample {
                tick_index,
                time_s,
                event_index,
                event_id,
                value,
                state_flat,
            }),
            time_s,
        );
    }

    /// Stage one per-tick event-arming declaration (StateChannel::Actuation;
    /// the committing contract must declare an Actuation write).
    pub fn put_event_arming_sample(
        &mut self,
        source_component: String,
        tick_index: usize,
        time_s: f64,
        armed_indices: Vec<usize>,
    ) {
        self.put_channel(
            StateKey::event_arming(source_component.clone()),
            StateValue::new(
                StateChannel::Actuation,
                EventArmingSample {
                    source_component,
                    tick_index,
                    time_s,
                    armed_indices,
                },
            ),
        );
    }

    /// Stage a propagation event output.
    pub fn put_event(&mut self, event: Option<EventOutcome>) {
        if let Some(event) = event {
            self.put_channel(
                StateKey::event(),
                StateValue::new(StateChannel::Events, event),
            );
        }
    }

    /// Stage a maneuver report output.
    pub fn put_maneuver_report(&mut self, report: Option<ManeuverExecutionReport>) {
        if let Some(report) = report {
            self.put_channel(
                StateKey::maneuver_report(),
                StateValue::new(StateChannel::Maneuver, report),
            );
        }
    }

    /// Stage acceleration diagnostics.
    pub fn put_accel_diagnostics(&mut self, diagnostics: Option<AccelDiagnostics>) {
        if let Some(diagnostics) = diagnostics {
            self.put_channel(
                StateKey::accel_diagnostics(),
                StateValue::new(StateChannel::Diagnostics, diagnostics),
            );
        }
    }

    /// Stage rigid-body torque diagnostics.
    pub fn put_torque_diagnostics(
        &mut self,
        diagnostics: Option<crate::dynamics::attitude::torques::TorqueDiagnostics>,
    ) {
        if let Some(diagnostics) = diagnostics {
            self.put_channel(
                StateKey::torque_diagnostics(),
                StateValue::new(StateChannel::Diagnostics, diagnostics),
            );
        }
    }

    /// Stage a component output under its stable component id.
    pub fn put_component_output(&mut self, output: ComponentOutput) {
        let channel = output.channel();
        let component_id = output.component_id().to_string();
        self.put_channel(
            StateKey::component_output(channel, component_id),
            StateValue::from_component_output(output),
        );
    }

    /// Commit the lane's initial authoritative state on behalf of its dynamics producer.
    pub fn commit_kernel_seed(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        time_s: f64,
    ) -> LeibnizResult<()> {
        self.commit_from_component(
            state,
            contract,
            StateProvenance {
                component_id: Arc::from(contract.id()),
                phase: SimulationPhase::Environment,
                stage: WriteStage::KernelSeed,
                tick_index: None,
                time_s: Some(time_s),
            },
        )
    }

    /// Commit products emitted by a component's execution seed hook.
    pub fn commit_component_seed(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        time_s: f64,
    ) -> LeibnizResult<()> {
        self.commit_from_component(
            state,
            contract,
            StateProvenance {
                component_id: Arc::from(contract.id()),
                phase: contract.phase(),
                stage: WriteStage::ComponentSeed,
                tick_index: None,
                time_s: Some(time_s),
            },
        )
    }

    /// Commit products emitted while executing one scheduler tick.
    pub fn commit_tick(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        tick: SimulationTick,
    ) -> LeibnizResult<()> {
        self.commit_from_component(
            state,
            contract,
            StateProvenance {
                component_id: Arc::from(contract.id()),
                phase: contract.phase(),
                stage: WriteStage::Tick,
                tick_index: Some(tick.index),
                time_s: Some(tick.time_s),
            },
        )
    }

    /// Commit products emitted during component finalization.
    pub fn commit_finalize(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        time_s: f64,
    ) -> LeibnizResult<()> {
        self.commit_from_component(
            state,
            contract,
            StateProvenance {
                component_id: Arc::from(contract.id()),
                phase: contract.phase(),
                stage: WriteStage::Finalize,
                tick_index: None,
                time_s: Some(time_s),
            },
        )
    }

    fn commit_from_component(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        provenance: StateProvenance,
    ) -> LeibnizResult<()> {
        // Validate the complete batch before the first mutation. `set_channel`
        // is infallible after this pass, so commit is atomic without cloning or
        // rollback of the potentially large state store.
        for write in &self.writes {
            if write.key.channel() != write.value.channel() {
                return Err(LeibnizError::runtime(format!(
                    "state write key channel '{}' did not match value channel '{}'",
                    write.key.channel().as_str(),
                    write.value.channel().as_str()
                )));
            }
            let actual = StatePort::from_value(contract.id(), write.key.clone(), &write.value);
            if !contract.writes().contains(&actual) {
                return Err(LeibnizError::runtime(format!(
                    "component '{}' attempted to write undeclared exact state port {}; declared ports: {:?}",
                    contract.id(),
                    actual.describe(),
                    contract
                        .writes()
                        .iter()
                        .map(StatePort::describe)
                        .collect::<Vec<_>>()
                )));
            }
            if let Some(embedded_producer) = write.value.embedded_producer_id()
                && embedded_producer != contract.id()
            {
                return Err(LeibnizError::runtime(format!(
                    "component '{}' staged payload for producer '{}' on exact state port {}",
                    contract.id(),
                    embedded_producer,
                    actual.describe()
                )));
            }
            state.validate_write_time(
                write.provenance_time_s.or(provenance.time_s),
                contract.id(),
            )?;
        }
        for write in self.writes {
            let mut write_provenance = provenance.clone();
            if let Some(time_s) = write.provenance_time_s {
                write_provenance.time_s = Some(time_s);
            }
            state.set_channel(write.key, write.value, write_provenance);
        }
        Ok(())
    }
}
