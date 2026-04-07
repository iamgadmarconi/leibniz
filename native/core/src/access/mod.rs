//! Access computation: the "anything that has a position at a time" abstraction.
//!
//! This module provides [`StateProvider`], the universal position abstraction
//! (analogous to Orekit's `PVCoordinatesProvider`).  All access computations
//! are between two `StateProvider`s.
//!
//! Subsequent sub-phases will add:
//! - `AccessConstraint` trait and built-in constraints (P3B)
//! - `compute_access` generic function (P3C)
//! - Python bindings via `PyStateProvider` (P3D)

pub mod provider;

pub use provider::StateProvider;
