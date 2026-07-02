//! Access computation: visibility windows between two [`StateProvider`]s.
//!
//! This module provides:
//!
//! - [`StateProvider`] — the universal position abstraction (analogous to
//!   Orekit's `PVCoordinatesProvider`).
//! - [`AccessConstraint`] — switching-function trait for access detection,
//!   plus built-in constraints (`RangeConstraint`, `AngularSeparationConstraint`,
//!   `CompositeConstraint`).
//! - [`compute_access`] — generic access window detection algorithm.
//! - [`AccessWindow`], [`AccessConfig`] — output and tuning types.

pub mod computation;
pub mod constraint;
pub mod grid;
pub mod provider;
pub mod request;
pub mod service;

pub use computation::{AccessConfig, AccessWindow, compute_access};
pub use constraint::{
    AccessConstraint, AngularSeparationConstraint, CompositeConstraint, CompositeMode,
    ElevationConstraint, FovConstraint, IlluminationConstraint, LineOfSightConstraint,
    OcclusionConstraint, RangeConstraint, SurfaceHorizonConstraint, sensor_observation_constraints,
};
pub use grid::compute_coverage_grid;
pub use provider::{StateProvider, SurfacePoint};
pub use request::{AccessEndpointSpec, ScenarioAccessRequest};
pub use service::AccessService;
