//! Standalone power march and service (P6): the home of the ZOH power
//! march (`march.rs`) and the request/response service boundary
//! (`service.rs`) per the power master plan.
//!
//! Layering: this module inherits the frozen `power/` layering freeze —
//! it never imports the `comms`, `dynamics`, `runtime`, or `simulation`
//! crate roots. `Context` / `Validatable` / `Validated` are reached
//! ONLY via the `crate::analysis` root re-exports (same items, never a
//! second home). Fully deterministic — no RNG anywhere.
//!
//! This mod.rs is scaffold-owned; the P6 packages edit only
//! `march.rs` (p6-march) and `service.rs` (p6-service).

pub mod march;
pub mod service;

pub use march::{
    ElectricalMarchInput, ElectricalMarchOutput, EnergyMarchInput, EnergyMarchOutput,
    electrical_march, energy_balance_march,
};
pub use service::{
    MAX_POWER_SIM_SAMPLES, PowerSimulationRequest, PowerSimulationResponse, PowerSimulationService,
};
