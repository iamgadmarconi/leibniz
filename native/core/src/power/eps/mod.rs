//! EPS topology plus per-step bus solve — milestone P2 of the power
//! master plan.
//!
//! Inherits the `power/` layering freeze: never import `comms/` or
//! `dynamics/`, no serde/PyO3, no RNG anywhere.
//!
//! Decisions (gate/shed) are evaluated at step START on the explicit
//! grid (frozen convention 4). The per-step balance identity
//! `P_array = P_loads + P_battery_charge + P_shunt + P_losses`
//! (discharge as negative charge, 1e-12 relative) is the frozen
//! convention-3 invariant that every step result must satisfy.

pub mod det;
pub mod solve;
pub mod taper;

pub use det::{DetOperatingPoint, det_operating_point};
pub use solve::{EpsModel, EpsStepInput, EpsStepResult, EpsTopology};
pub use taper::{
    ChargeSplit, apply_charge, charge_headroom_current_a, charge_headroom_power_w, taper_factor,
};
