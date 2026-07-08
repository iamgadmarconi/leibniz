//! Staged per-phase state writes for deterministic component execution.

use std::sync::Arc;

use super::{
    component::{ComponentContract, SimulationTick, StateChannel},
    state::{
        ActuatorCommandSample, ComponentOutput, ComponentState, EventArmingSample,
        LocatedEventSample, ObjectStateSample, ObjectStateStore, StateKey, StateProvenance,
        StateValue, TrajectoryInterval, TrajectorySample, TranslationalCommandSample,
    },
};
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
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Staged write emitted by a component during a scheduler tick or finalize step.
#[derive(Debug)]
pub struct StateWrite {
    key: StateKey,
    value: StateValue,
}

impl StateWrite {
    /// State key being written.
    pub fn key(&self) -> &StateKey {
        &self.key
    }

    /// Typed state value being written.
    pub fn value(&self) -> &StateValue {
        &self.value
    }
}

#[cfg(test)]
mod tests {
    use super::{
        super::component::{ComponentCadence, ComponentKind, SimulationPhase},
        *,
    };

    fn contract_with_writes(id: &str, writes: Vec<StateChannel>) -> ComponentContract {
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

    #[test]
    fn located_event_samples_commit_and_survive_the_snapshot() {
        let contract = contract_with_writes("dynamics", vec![StateChannel::Events]);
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
            .commit_from_component(
                &mut state,
                &contract,
                Some(SimulationTick {
                    index: 2,
                    time_s: 2.0,
                }),
            )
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
        let contract = contract_with_writes("fsw", vec![StateChannel::Actuation]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_located_event_sample(0, 0.5, 0, "koz[0]".to_string(), 0.0, vec![1.0]);
        let err = writes
            .commit_from_component(&mut state, &contract, None)
            .expect_err("undeclared Events write must be rejected");

        assert!(
            err.to_string()
                .contains("attempted to write undeclared state channel 'events'"),
            "unexpected error: {err}"
        );
        assert!(state.located_event_samples().is_empty());
    }

    #[test]
    fn event_arming_samples_commit_and_survive_the_snapshot() {
        let contract = contract_with_writes("rpo", vec![StateChannel::Actuation]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 0, 0.0, vec![0, 2]);
        writes
            .commit_from_component(
                &mut state,
                &contract,
                Some(SimulationTick {
                    index: 0,
                    time_s: 0.0,
                }),
            )
            .expect("declared Actuation write should commit");

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 1, 1.0, vec![2]);
        writes
            .commit_from_component(
                &mut state,
                &contract,
                Some(SimulationTick {
                    index: 1,
                    time_s: 1.0,
                }),
            )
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
    }

    #[test]
    fn event_arming_commit_requires_a_declared_actuation_write() {
        let contract = contract_with_writes("rpo", vec![StateChannel::Events]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_event_arming_sample("rpo".to_string(), 0, 0.0, vec![0]);
        let err = writes
            .commit_from_component(&mut state, &contract, None)
            .expect_err("undeclared Actuation write must be rejected");

        assert!(
            err.to_string()
                .contains("attempted to write undeclared state channel 'actuation'"),
            "unexpected error: {err}"
        );
        assert!(state.latest_event_arming_sample("rpo").is_none());
    }

    #[test]
    fn commit_rejects_component_scoped_key_owned_by_another_component() {
        // "impostor" declares an Actuation write, but stages its actuator
        // command under ANOTHER component's id; the commit-time ownership
        // gate must reject it naming both ids.
        let contract = contract_with_writes("impostor", vec![StateChannel::Actuation]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample(
            "victim".to_string(),
            0,
            0.0,
            ActuatorCommands::default(),
        );
        let err = writes
            .commit_from_component(&mut state, &contract, None)
            .expect_err("a component-scoped key under another component's id must be rejected");

        let msg = err.to_string();
        assert!(
            msg.contains("component 'impostor'") && msg.contains("owned by component 'victim'"),
            "error should name both the committer and the key owner: {msg}"
        );
        assert!(state.actuator_command_samples("victim").is_empty());
    }

    #[test]
    fn commit_accepts_component_scoped_key_owned_by_the_committer() {
        let contract = contract_with_writes("fsw", vec![StateChannel::Actuation]);
        let mut state = ObjectStateStore::default();

        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("fsw".to_string(), 0, 0.0, ActuatorCommands::default());
        writes
            .commit_from_component(&mut state, &contract, None)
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
        let err = writes
            .commit(&mut state)
            .expect_err("mismatched state channel should fail");

        assert!(
            err.to_string().contains("did not match value channel"),
            "unexpected error: {err}"
        );
    }
}

/// Staged writes emitted by components during a scheduler tick or finalize step.
#[derive(Debug, Default)]
pub struct StateUnitOfWork {
    writes: Vec<StateWrite>,
}

impl StateUnitOfWork {
    /// Create an empty staged write set.
    pub fn new() -> Self {
        Self::default()
    }

    /// Stage an arbitrary state-channel value.
    pub fn put_channel(&mut self, key: StateKey, value: StateValue) {
        self.writes.push(StateWrite { key, value });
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
        self.put_channel(
            StateKey::object_state(),
            StateValue::new(
                StateChannel::ObjectState,
                ObjectStateSample {
                    sample_index,
                    time_s,
                    state,
                },
            ),
        );
    }

    /// Stage one trajectory sample.
    pub fn put_trajectory_sample(
        &mut self,
        sample_index: usize,
        time_s: f64,
        state: SpacecraftState,
    ) {
        self.put_channel(
            StateKey::trajectory_sample(),
            StateValue::new(
                StateChannel::Trajectory,
                TrajectorySample {
                    sample_index,
                    time_s,
                    state,
                },
            ),
        );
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

    /// Stage one component-owned state sample.
    pub fn put_component_state(&mut self, state: ComponentState) {
        let channel = state.channel;
        let key = StateKey::component_state(channel, state.component_id.clone());
        self.put_channel(key, StateValue::new(channel, state));
    }

    /// Stage one vector-valued component state sample.
    pub fn put_component_state_sample(
        &mut self,
        channel: StateChannel,
        component_id: impl Into<String>,
        sample_index: usize,
        time_s: f64,
        values: Vec<f64>,
    ) {
        self.put_component_state(ComponentState::numeric_vector(
            channel,
            component_id,
            sample_index,
            time_s,
            values,
        ));
    }

    /// Stage one actuator command sample.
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
                    commands,
                },
            ),
        );
    }

    /// Stage one translational guidance command sample.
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
                    command,
                    resolved_delta_v_inertial_km_s,
                },
            ),
        );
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
        self.put_channel(
            StateKey::located_event(),
            StateValue::new(
                StateChannel::Events,
                LocatedEventSample {
                    tick_index,
                    time_s,
                    event_index,
                    event_id,
                    value,
                    state_flat,
                },
            ),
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

    /// Stage provider cache stats.
    pub fn put_provider_cache_stats(&mut self, stats: ProviderCacheStats) {
        self.put_channel(
            StateKey::provider_cache_stats(),
            StateValue::new(StateChannel::Diagnostics, stats),
        );
    }

    /// Stage EGM cache stats.
    pub fn put_egm_cache_stats(&mut self, stats: CacheStats) {
        self.put_channel(
            StateKey::egm_cache_stats(),
            StateValue::new(StateChannel::Diagnostics, stats),
        );
    }

    /// Stage a component output under its stable component id.
    pub fn put_component_output(&mut self, output: ComponentOutput) {
        let channel = output.channel();
        let component_id = output.component_id().to_string();
        self.put_channel(
            StateKey::component_output(channel, component_id),
            StateValue::new(channel, ComponentState::from_component_output(output)),
        );
    }

    /// Borrow staged writes before commit.
    pub fn writes(&self) -> &[StateWrite] {
        &self.writes
    }

    /// Commit staged writes using generic kernel provenance.
    pub fn commit(self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        self.commit_with_provenance(state, StateProvenance::system())
    }

    /// Commit staged writes attributed to a component tick.
    pub fn commit_from_component(
        self,
        state: &mut ObjectStateStore,
        contract: &ComponentContract,
        tick: Option<SimulationTick>,
    ) -> LeibnizResult<()> {
        for write in &self.writes {
            if !contract.writes().contains(&write.key.channel()) {
                return Err(LeibnizError::runtime(format!(
                    "component '{}' attempted to write undeclared state channel '{}'",
                    contract.id(),
                    write.key.channel().as_str()
                )));
            }
            // Component-scoped keys (actuator/translational commands, event
            // arming, component state/output) are owned by the component id
            // embedded in the key: a committing component may only write keys
            // scoped to its own id, never another component's.
            if let Some(owner) = write.key.component_id() {
                if owner != contract.id() {
                    return Err(LeibnizError::runtime(format!(
                        "component '{}' attempted to write component-scoped state key '{}' on channel '{}' owned by component '{}'",
                        contract.id(),
                        write.key.quantity(),
                        write.key.channel().as_str(),
                        owner
                    )));
                }
            }
        }
        let provenance = StateProvenance {
            component_id: contract.id().to_string(),
            phase: contract.phase(),
            tick_index: tick.map(|tick| tick.index),
            time_s: tick.map(|tick| tick.time_s),
        };
        self.commit_with_provenance(state, provenance)
    }

    fn commit_with_provenance(
        self,
        state: &mut ObjectStateStore,
        provenance: StateProvenance,
    ) -> LeibnizResult<()> {
        for write in self.writes {
            if write.key.channel() != write.value.channel() {
                return Err(LeibnizError::runtime(format!(
                    "state write key channel '{}' did not match value channel '{}'",
                    write.key.channel().as_str(),
                    write.value.channel().as_str()
                )));
            }
            state.set_channel(write.key, write.value, provenance.clone());
        }
        Ok(())
    }
}
