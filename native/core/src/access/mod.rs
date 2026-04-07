//! Access computation: visibility windows between two [`StateProvider`]s.
//!
//! This module provides:
//!
//! - [`StateProvider`] — the universal position abstraction (analogous to
//!   Orekit's `PVCoordinatesProvider`).
//! - [`AccessConstraint`] — switching-function trait for access detection,
//!   plus built-in constraints (`RangeConstraint`, `AngularSeparationConstraint`,
//!   `CompositeConstraint`).
//!
//! Subsequent sub-phases will add:
//! - `compute_access` generic function (P3C)
//! - Python bindings via `PyStateProvider` (P3D)

pub mod constraint;
pub mod provider;

pub use constraint::AccessConstraint;
pub use provider::StateProvider;
