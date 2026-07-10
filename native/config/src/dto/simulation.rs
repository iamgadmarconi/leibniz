//! Unified spacecraft-centric simulation DTOs.
//!
//! This is the canonical serialized simulation surface for configs that lower
//! into [`native_core::simulation::SimulationSpec`]: one scenario, one shared
//! run/options block, and one or more named spacecraft objects with their own
//! physical model and initial state.

use serde::{Deserialize, Deserializer};

use crate::dto::{
    adcs::EmbeddedAdcsComponentDto,
    lane_dynamics::LaneDynamicsDto,
    options::{
        DiagnosticsOptionsDto, EventConfigDto, IntegratorConfigDto, PropagationOptionsDto, TEvalDto,
    },
    rpo::EmbeddedRpoComponentDto,
    scenario::ScenarioSpecDto,
    spacecraft::SpacecraftDto,
    state::SpacecraftStateDto,
};

fn deserialize_simulated_spacecraft<'de, D>(
    deserializer: D,
) -> Result<Vec<SimulatedSpacecraftDto>, D::Error>
where
    D: Deserializer<'de>,
{
    crate::dto::deserialize_bounded_vec::<_, _, { native_core::simulation::MAX_SIMULATION_LANES }>(
        deserializer,
    )
}

fn deserialize_simulation_components<'de, D>(
    deserializer: D,
) -> Result<Vec<SimulationComponentDto>, D::Error>
where
    D: Deserializer<'de>,
{
    crate::dto::deserialize_bounded_vec::<
        _,
        _,
        { native_core::simulation::MAX_SIMULATION_COMPONENTS },
    >(deserializer)
}

fn deserialize_simulation_id<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: Deserializer<'de>,
{
    crate::dto::deserialize_bounded_string::<_, { native_core::simulation::MAX_SIMULATION_ID_BYTES }>(
        deserializer,
    )
}

fn deserialize_optional_simulation_id<'de, D>(deserializer: D) -> Result<Option<String>, D::Error>
where
    D: Deserializer<'de>,
{
    crate::dto::deserialize_bounded_optional_string::<
        _,
        { native_core::simulation::MAX_SIMULATION_ID_BYTES },
    >(deserializer)
}

#[cfg(feature = "schema")]
fn schema_simulated_spacecraft(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        SimulatedSpacecraftDto,
        { native_core::simulation::MAX_SIMULATION_LANES },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_simulation_components(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        SimulationComponentDto,
        { native_core::simulation::MAX_SIMULATION_COMPONENTS },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_simulation_id(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_string_schema::<{ native_core::simulation::MAX_SIMULATION_ID_BYTES }>(
        generator,
    )
}

#[cfg(feature = "schema")]
fn schema_optional_simulation_id(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_optional_string_schema::<{ native_core::simulation::MAX_SIMULATION_ID_BYTES }>(
        generator,
    )
}

/// Root DTO for the unified `simulate` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulationDto {
    /// Dynamics scenario shared by every simulated spacecraft.
    pub scenario: ScenarioSpecDto,
    /// One or more spacecraft objects, each with a stable serialized id.
    #[serde(deserialize_with = "deserialize_simulated_spacecraft")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_simulated_spacecraft")
    )]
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
    #[serde(deserialize_with = "deserialize_simulation_id")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_simulation_id"))]
    pub id: String,
    /// Spacecraft physical and subsystem definition.
    pub spacecraft: SpacecraftDto,
    /// Initial state for this spacecraft.
    pub initial_state: SpacecraftStateDto,
    /// Executable components attached to this spacecraft lane.
    #[serde(deserialize_with = "deserialize_simulation_components")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_simulation_components")
    )]
    pub components: Vec<SimulationComponentDto>,
    /// Required lane dynamics spec. Truth models (coupled two-body base,
    /// analytic reference orbit, truth magnetic field, torques, executed
    /// maneuver plan) are LANE properties; when present, the lane's truth is
    /// this block; dynamics are never authored as a component.
    pub dynamics: LaneDynamicsDto,
}

/// Executable component entry inside a spacecraft lane.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SimulationComponentDto {
    /// ADCS/AOCS component.
    Adcs {
        /// Stable component id; defaults to `adcs` when omitted.
        #[serde(default, deserialize_with = "deserialize_optional_simulation_id")]
        #[cfg_attr(
            feature = "schema",
            schemars(schema_with = "schema_optional_simulation_id")
        )]
        id: Option<String>,
        /// ADCS component payload.
        spec: EmbeddedAdcsComponentDto,
    },
    /// RPO/guidance component.
    Rpo {
        /// Stable component id; defaults to `rpo` when omitted.
        #[serde(default, deserialize_with = "deserialize_optional_simulation_id")]
        #[cfg_attr(
            feature = "schema",
            schemars(schema_with = "schema_optional_simulation_id")
        )]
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
    #[serde(default)]
    pub integrator: IntegratorConfigDto,
    /// Optional terminal/locating event.
    #[serde(default)]
    pub event: Option<EventConfigDto>,
    /// Optional acceleration diagnostics.
    #[serde(default)]
    pub diagnostics: Option<DiagnosticsOptionsDto>,
    /// Per-run resource ceilings.
    #[serde(default)]
    pub budget: SimulationBudgetDto,
}

/// Typed per-run simulation resource ceilings.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulationBudgetDto {
    #[serde(default = "default_max_aggregate_work")]
    pub max_aggregate_work: usize,
    #[serde(default = "default_max_retained_output_bytes")]
    pub max_retained_output_bytes: usize,
    #[serde(default = "default_max_maneuver_work")]
    pub max_maneuver_work: usize,
}

fn default_max_aggregate_work() -> usize {
    native_core::simulation::MAX_SIMULATION_WORK
}

fn default_max_retained_output_bytes() -> usize {
    native_core::simulation::MAX_SIMULATION_RETAINED_OUTPUT_BYTES
}

fn default_max_maneuver_work() -> usize {
    native_core::dynamics::maneuvers::types::MAX_MANEUVER_EXECUTION_WORK
}

impl Default for SimulationBudgetDto {
    fn default() -> Self {
        Self {
            max_aggregate_work: default_max_aggregate_work(),
            max_retained_output_bytes: default_max_retained_output_bytes(),
            max_maneuver_work: default_max_maneuver_work(),
        }
    }
}

impl SimulationOptionsDto {
    pub(crate) fn into_parts(self) -> (PropagationOptionsDto, SimulationBudgetDto) {
        (
            PropagationOptionsDto {
                t_eval_s: self.t_eval_s,
                integrator: self.integrator,
                event: self.event,
                diagnostics: self.diagnostics,
                output_sampling: None,
            },
            self.budget,
        )
    }
}
