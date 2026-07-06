//! Staged per-phase state writes for deterministic component execution.

use std::sync::Arc;

use super::{
    component::{ComponentContract, SimulationTick, StateChannel},
    state::{
        ActuatorCommandSample, ComponentOutput, ComponentState, ObjectStateSample,
        ObjectStateStore, StateKey, StateProvenance, StateValue, TrajectoryInterval,
        TrajectorySample, TranslationalCommandSample,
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
    use super::*;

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
