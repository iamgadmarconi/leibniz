//! Power DTO types (P8; owner: package `p8-bindings`).
//!
//! Argument DTOs (`specs`) and frozen result classes (`results`) for the
//! `compute_power_simulation` entry point. The scaffold-created shells
//! here freeze the FIFTEEN python class names locked by
//! `register_exports_power_dtos` in `crate::types`; the package fills in
//! constructors/getters without renaming anything.

pub mod results;
pub mod specs;
