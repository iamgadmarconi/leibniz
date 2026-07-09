//! P0 compatibility shim — the single home of this math moved to
//! `native/core/src/power/energy.rs` in milestone P0. This legacy path
//! is kept so every pre-P0 public path stays valid:
//! `comms::simulation::power::*`, the `comms::simulation::` root
//! re-exports (`PowerFlowInput`, `SOLAR_CONSTANT_W_M2`,
//! `SECONDS_PER_HOUR`), and `comms::PowerFlowInput`. Scheduled for
//! DELETION in P7; add no code here.

pub use crate::power::energy::{
    PowerFlowInput, SECONDS_PER_HOUR, SOLAR_CONSTANT_W_M2, battery_delta_wh, battery_step_wh,
    solar_input_w, solar_irradiance_w_m2, transmit_gate_allows,
};
