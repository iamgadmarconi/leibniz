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
pub mod environment;
pub mod lane_dynamics;
pub mod maneuvers;
pub mod options;
pub mod planning;
pub mod power;
pub mod rpo;
pub mod scenario;
pub mod simulation;
pub mod spacecraft;
pub mod state;
pub mod transfers;

pub use environment::{CustomBodyDto, CustomBodyEphemerisDto, EnvironmentSetupDto};
pub use maneuvers::{ManeuverCommandDto, ManeuverPlanDto};
pub use options::PropagationOptionsDto;
pub use scenario::ScenarioSpecDto;
pub use simulation::SimulationDto;
pub use spacecraft::SpacecraftDto;
pub use state::SpacecraftStateDto;
