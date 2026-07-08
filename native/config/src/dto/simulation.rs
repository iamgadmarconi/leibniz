//! Unified spacecraft-centric simulation DTOs.
//!
//! This is the canonical serialized simulation surface for configs that lower
//! into [`native_core::simulation::SimulationSpec`]: one scenario, one shared
//! run/options block, and one or more named spacecraft objects with their own
//! physical model and initial state.

use serde::Deserialize;

use crate::dto::{
    adcs::EmbeddedAdcsComponentDto,
    lane_dynamics::LaneDynamicsDto,
    maneuvers::ManeuverPlanDto,
    options::{
        DiagnosticsOptionsDto, EventConfigDto, IntegratorConfigDto, OutputSamplingDto,
        PropagationOptionsDto, TEvalDto,
    },
    rpo::EmbeddedRpoComponentDto,
    scenario::ScenarioSpecDto,
    spacecraft::SpacecraftDto,
    state::SpacecraftStateDto,
};

/// Root DTO for the unified `simulate` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulationDto {
    /// Dynamics scenario shared by every simulated spacecraft.
    pub scenario: ScenarioSpecDto,
    /// One or more spacecraft objects, each with a stable serialized id.
    pub spacecraft: Vec<SimulatedSpacecraftDto>,
    /// Shared run/propagation options.
    pub options: SimulationOptionsDto,
}

/// One spacecraft entry inside a unified simulation spec.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulatedSpacecraftDto {
    /// Stable object id used to label output telemetry.
    pub id: String,
    /// Spacecraft physical and subsystem definition.
    pub spacecraft: SpacecraftDto,
    /// Initial state for this spacecraft.
    pub initial_state: SpacecraftStateDto,
    /// Executable components attached to this spacecraft lane.
    pub components: Vec<SimulationComponentDto>,
    /// Optional lane dynamics spec. Truth models (coupled two-body base,
    /// analytic reference orbit, truth magnetic field, torques, executed
    /// maneuver plan) are LANE properties; when present, the lane's truth is
    /// this block rather than an explicit trajectory component.
    #[serde(default)]
    pub dynamics: Option<LaneDynamicsDto>,
}

/// Executable component entry inside a spacecraft lane.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SimulationComponentDto {
    /// Translational propagation component.
    Trajectory {
        /// Stable component id; defaults to `trajectory` when omitted.
        #[serde(default)]
        id: Option<String>,
        /// Optional maneuver plan applied by this trajectory component.
        #[serde(default)]
        maneuvers: Option<ManeuverPlanDto>,
    },
    /// ADCS/AOCS component.
    Adcs {
        /// Stable component id; defaults to `adcs` when omitted.
        #[serde(default)]
        id: Option<String>,
        /// ADCS component payload.
        spec: EmbeddedAdcsComponentDto,
    },
    /// RPO/guidance component.
    Rpo {
        /// Stable component id; defaults to `rpo` when omitted.
        #[serde(default)]
        id: Option<String>,
        /// RPO component payload.
        spec: EmbeddedRpoComponentDto,
    },
}

/// Options accepted by the unified `simulate` operation.
///
/// Carries the shared propagation clock plus optional per-spacecraft
/// propagation telemetry controls. Unknown fields remain parse errors rather
/// than being accepted and ignored.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulationOptionsDto {
    /// Output evaluation grid (seconds).
    pub t_eval_s: TEvalDto,
    /// Integrator configuration.
    pub integrator: IntegratorConfigDto,
    /// Optional terminal/locating event.
    #[serde(default)]
    pub event: Option<EventConfigDto>,
    /// Optional acceleration diagnostics.
    #[serde(default)]
    pub diagnostics: Option<DiagnosticsOptionsDto>,
    /// Optional output sampling mode override.
    #[serde(default)]
    pub output_sampling: Option<OutputSamplingDto>,
}

impl SimulationOptionsDto {
    pub(crate) fn into_propagation_options(self) -> PropagationOptionsDto {
        PropagationOptionsDto {
            t_eval_s: self.t_eval_s,
            integrator: self.integrator,
            event: self.event,
            diagnostics: self.diagnostics,
            output_sampling: self.output_sampling,
        }
    }
}
