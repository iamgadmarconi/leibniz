//! Staged per-phase state writes for deterministic component execution.

use super::state::{ComponentOutput, ObjectStateStore};
use crate::{
    dynamics::{
        dynamics::{
            cache::CacheStats, perturbations::diagnostics::AccelDiagnostics,
            providers::ProviderCacheStats,
        },
        propagation::{ManeuverExecutionReport, service::EventOutcome},
        trajectory::Trajectory,
    },
    runtime::errors::LeibnizResult,
};

/// Staged writes emitted by components during a scheduler tick or finalize step.
#[derive(Debug, Default)]
pub struct StateUnitOfWork {
    trajectory: Option<Trajectory>,
    event: Option<Option<EventOutcome>>,
    maneuver_report: Option<Option<ManeuverExecutionReport>>,
    accel_diagnostics: Option<Option<AccelDiagnostics>>,
    provider_cache_stats: Option<ProviderCacheStats>,
    egm_cache_stats: Option<CacheStats>,
    component_outputs: Vec<(String, ComponentOutput)>,
}

impl StateUnitOfWork {
    /// Create an empty staged write set.
    pub fn new() -> Self {
        Self::default()
    }

    /// Stage a trajectory output.
    pub fn put_trajectory(&mut self, trajectory: Trajectory) {
        self.trajectory = Some(trajectory);
    }

    /// Stage a propagation event output.
    pub fn put_event(&mut self, event: Option<EventOutcome>) {
        self.event = Some(event);
    }

    /// Stage a maneuver report output.
    pub fn put_maneuver_report(&mut self, report: Option<ManeuverExecutionReport>) {
        self.maneuver_report = Some(report);
    }

    /// Stage acceleration diagnostics.
    pub fn put_accel_diagnostics(&mut self, diagnostics: Option<AccelDiagnostics>) {
        self.accel_diagnostics = Some(diagnostics);
    }

    /// Stage provider cache stats.
    pub fn put_provider_cache_stats(&mut self, stats: ProviderCacheStats) {
        self.provider_cache_stats = Some(stats);
    }

    /// Stage EGM cache stats.
    pub fn put_egm_cache_stats(&mut self, stats: CacheStats) {
        self.egm_cache_stats = Some(stats);
    }

    /// Stage a component output under its stable component id.
    pub fn put_component_output(
        &mut self,
        component_id: impl Into<String>,
        output: ComponentOutput,
    ) {
        self.component_outputs.push((component_id.into(), output));
    }

    /// Commit staged writes atomically into the object state store.
    pub fn commit(self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        if let Some(trajectory) = self.trajectory {
            state.set_trajectory(trajectory);
        }
        if let Some(event) = self.event {
            state.set_event(event);
        }
        if let Some(report) = self.maneuver_report {
            state.set_maneuver_report(report);
        }
        if let Some(diagnostics) = self.accel_diagnostics {
            state.set_accel_diagnostics(diagnostics);
        }
        if let Some(stats) = self.provider_cache_stats {
            state.set_provider_cache_stats(stats);
        }
        if let Some(stats) = self.egm_cache_stats {
            state.set_egm_cache_stats(stats);
        }
        for (id, output) in self.component_outputs {
            state.set_component_output(id, output);
        }
        Ok(())
    }
}
