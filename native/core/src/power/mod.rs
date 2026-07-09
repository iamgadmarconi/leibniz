//! Power domain module (sibling of `comms`), created in milestone P0 of
//! the power master plan.
//!
//! Architecture decision: the power subsystem is an ANALYSIS-LAYER
//! post-hoc march over a completed run (like comms) — never a kernel
//! component.
//!
//! Layering freeze: this module NEVER imports `comms/` (`comms` may
//! import `power/`) and never imports `dynamics/`; it may import
//! `mission/`, `environment/` (home of the shared `AU_KM` sun-flux
//! constant, re-exported by the SRP models), `math/` numerics, and
//! analysis contracts. serde/PyO3 are forbidden here (they live in
//! `native/config` and `native/bindings` only). Fully deterministic —
//! no RNG anywhere in this domain.
//!
//! Submodules per the plan: `electrical/` landed in P1; still future are
//! `eps/` (P2), `geometry/` (P4), `loads/` (P5), `simulation/` (P6),
//! `degradation/` (P9).

pub mod electrical;
pub mod energy;

pub use energy::{
    PowerFlowInput, SECONDS_PER_HOUR, SOLAR_CONSTANT_W_M2, battery_delta_wh, battery_step_wh,
    solar_input_w, solar_irradiance_w_m2, transmit_gate_allows,
};
