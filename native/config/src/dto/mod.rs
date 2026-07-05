//! Serde mirror DTOs for the JSON-config-driven interface.
//!
//! These DTOs are the ONLY place serde lives. `native-core` has no serde
//! derives, so each DTO is a faithful, public-surface mirror of a core type
//! that converts into the real core type through the core's *validated*
//! constructors (see [`crate::translate`]). DTOs do only string-enum parsing;
//! all structural validation is delegated to the core `::new()` constructors
//! and the `Validatable`/`Validated<T>` pattern.

pub mod adcs;
pub mod analysis;
pub mod assess;
pub mod comms;
pub mod cr3bp;
pub mod dynamics;
pub mod maneuvers;
pub mod options;
pub mod planning;
pub mod rpo;
pub mod scenario;
pub mod simulation;
pub mod spacecraft;
pub mod state;
pub mod transfers;

pub use maneuvers::{ManeuverCommandDto, ManeuverPlanDto};
pub use options::PropagationOptionsDto;
pub use scenario::ScenarioSpecDto;
use serde::Deserialize;
pub use simulation::SimulationDto;
pub use spacecraft::SpacecraftDto;
pub use state::SpacecraftStateDto;

/// Top-level mirror DTO for the scalar `propagate` operation spec.
///
/// This preserves the established serialized scalar shape (spacecraft +
/// initial state + scenario + options) while the runnable `propagate` path
/// lowers representable inputs into [`native_core::simulation::SimulationSpec`].
/// The standalone propagation-request lowering remains available for internal
/// config surfaces that still need native propagation features not yet exposed
/// by the unified simulation result.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PropagationDto {
    /// Spacecraft physical/propulsion properties.
    pub spacecraft: SpacecraftDto,
    /// Initial spacecraft state (position/velocity/mass + frame + time).
    pub initial_state: SpacecraftStateDto,
    /// Dynamics scenario (model, frame, bodies, perturbations).
    pub scenario: ScenarioSpecDto,
    /// Propagation options (t_eval, integrator, event, diagnostics).
    pub options: PropagationOptionsDto,
    /// Optional maneuver plan applied during propagation.
    #[serde(default)]
    pub maneuvers: Option<ManeuverPlanDto>,
}
