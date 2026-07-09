//! The Electrical fidelity tier's component math — milestone P1 of the
//! power master plan.
//!
//! Pure deterministic functions and small structs: no service and no
//! mission-spec plumbing here. The layering freeze is inherited from
//! `power/` (never import `comms/` or `dynamics/`; no serde/PyO3). No
//! RNG anywhere. Errors go via the `crate::analysis` re-export of the
//! runtime error type (the frozen convention-7 import list for `power/`
//! excludes `crate::runtime`).

pub mod array;
pub mod battery;
pub mod thermal;

pub use array::{
    ArrayCircuit, C2_SOLVE_BRACKET_HI, C2_SOLVE_BRACKET_LO, C2_SOLVE_MAX_ITER, C2_SOLVE_XTOL,
    MPP_BRACKET_TOL_V, MPP_GOLDEN_SECTION_MAX_ITER, MppPoint, SolarArrayModel, SolarCellDatasheet,
    SolarCellModel,
};
pub use battery::{
    BatteryCellModel, BatteryPackModel, VocSocTable, current_for_terminal_power_a,
    terminal_voltage_v,
};
pub use thermal::{FlatPlateThermalModel, STEFAN_BOLTZMANN_W_M2_K4};
