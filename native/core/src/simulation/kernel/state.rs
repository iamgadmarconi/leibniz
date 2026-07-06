//! Typed per-object state store for simulation kernel lanes.

use std::collections::BTreeMap;

use super::component::ComponentKind;
use crate::{
    adcs::AocsSimulationResponse,
    dynamics::{
        dynamics::{
            cache::CacheStats, perturbations::diagnostics::AccelDiagnostics,
            providers::ProviderCacheStats,
        },
        propagation::{ManeuverExecutionReport, service::EventOutcome},
        rpo::RpoSimulationResponse,
        trajectory::Trajectory,
    },
};

/// Domain output produced by one component.
#[derive(Debug, Clone)]
pub enum ComponentOutput {
    /// ADCS/AOCS telemetry and final state.
    Adcs(AocsSimulationResponse),
    /// RPO/guidance telemetry and outcome.
    Rpo(RpoSimulationResponse),
}

impl ComponentOutput {
    /// Component family represented by this output.
    pub fn kind(&self) -> ComponentKind {
        match self {
            Self::Adcs(_) => ComponentKind::Adcs,
            Self::Rpo(_) => ComponentKind::Rpo,
        }
    }
}

/// Per-object state accumulated by simulation components.
#[derive(Debug, Default)]
pub struct ObjectStateStore {
    trajectory: Option<Trajectory>,
    event: Option<EventOutcome>,
    maneuver_report: Option<ManeuverExecutionReport>,
    accel_diagnostics: Option<AccelDiagnostics>,
    provider_cache_stats: Option<ProviderCacheStats>,
    egm_cache_stats: Option<CacheStats>,
    components: BTreeMap<String, ComponentOutput>,
}

impl ObjectStateStore {
    /// Recorded translational trajectory, when a trajectory component exists.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.trajectory.as_ref()
    }

    /// Recorded maneuver execution report.
    pub fn maneuver_report(&self) -> Option<&ManeuverExecutionReport> {
        self.maneuver_report.as_ref()
    }

    /// Located propagation event, when event detection was requested.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.event.as_ref()
    }

    /// Recorded acceleration diagnostics.
    pub fn accel_diagnostics(&self) -> Option<&AccelDiagnostics> {
        self.accel_diagnostics.as_ref()
    }

    /// Provider cache stats from the trajectory component.
    pub fn provider_cache_stats(&self) -> Option<&ProviderCacheStats> {
        self.provider_cache_stats.as_ref()
    }

    /// EGM cache stats from the trajectory component.
    pub fn egm_cache_stats(&self) -> Option<&CacheStats> {
        self.egm_cache_stats.as_ref()
    }

    /// Recorded component outputs keyed by component id.
    pub fn components(&self) -> &BTreeMap<String, ComponentOutput> {
        &self.components
    }

    /// Recorded ADCS telemetry.
    pub fn adcs(&self) -> Option<&AocsSimulationResponse> {
        self.components.values().find_map(|output| match output {
            ComponentOutput::Adcs(response) => Some(response),
            _ => None,
        })
    }

    /// Recorded RPO telemetry.
    pub fn rpo(&self) -> Option<&RpoSimulationResponse> {
        self.components.values().find_map(|output| match output {
            ComponentOutput::Rpo(response) => Some(response),
            _ => None,
        })
    }

    pub(crate) fn set_trajectory(&mut self, trajectory: Trajectory) {
        self.trajectory = Some(trajectory);
    }

    pub(crate) fn set_event(&mut self, event: Option<EventOutcome>) {
        self.event = event;
    }

    pub(crate) fn set_maneuver_report(&mut self, report: Option<ManeuverExecutionReport>) {
        self.maneuver_report = report;
    }

    pub(crate) fn set_accel_diagnostics(&mut self, diagnostics: Option<AccelDiagnostics>) {
        self.accel_diagnostics = diagnostics;
    }

    pub(crate) fn set_provider_cache_stats(&mut self, stats: ProviderCacheStats) {
        self.provider_cache_stats = Some(stats);
    }

    pub(crate) fn set_egm_cache_stats(&mut self, stats: CacheStats) {
        self.egm_cache_stats = Some(stats);
    }

    pub(crate) fn set_component_output(
        &mut self,
        component_id: impl Into<String>,
        output: ComponentOutput,
    ) {
        self.components.insert(component_id.into(), output);
    }

    pub(crate) fn take_trajectory(&mut self) -> Option<Trajectory> {
        self.trajectory.take()
    }

    pub(crate) fn take_event(&mut self) -> Option<EventOutcome> {
        self.event.take()
    }

    pub(crate) fn take_maneuver_report(&mut self) -> Option<ManeuverExecutionReport> {
        self.maneuver_report.take()
    }

    pub(crate) fn take_accel_diagnostics(&mut self) -> Option<AccelDiagnostics> {
        self.accel_diagnostics.take()
    }

    pub(crate) fn take_provider_cache_stats(&mut self) -> Option<ProviderCacheStats> {
        self.provider_cache_stats.take()
    }

    pub(crate) fn take_egm_cache_stats(&mut self) -> Option<CacheStats> {
        self.egm_cache_stats.take()
    }

    pub(crate) fn take_components(&mut self) -> BTreeMap<String, ComponentOutput> {
        std::mem::take(&mut self.components)
    }
}
