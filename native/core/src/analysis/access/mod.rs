//! Access computation: visibility windows between two [`StateProvider`]s.
//!
//! This module provides:
//!
//! - [`StateProvider`] — the universal position abstraction (analogous to
//!   Orekit's `PVCoordinatesProvider`).
//! - [`AccessConstraint`] — switching-function trait for access detection,
//!   plus built-in constraints (`RangeConstraint`, `AngularSeparationConstraint`,
//!   `CompositeConstraint`).
//! - [`compute_access`] — generic access-pass detection algorithm.
//! - [`AccessPass`], [`AccessConfig`] — output and tuning types.

pub mod computation;
pub mod constraint;
pub mod grid;
pub mod provider;
pub mod request;
pub mod service;
pub(crate) mod switching;
pub mod types;

pub use computation::{
    AccessConfig, ValidatedAccessConfig, compute_access, compute_access_with_budget,
};
pub use constraint::{
    AccessConstraint, AngularSeparationConstraint, CompositeConstraint, CompositeMode,
    ConstraintWork, ElevationConstraint, FovConstraint, IlluminationConstraint,
    LineOfSightConstraint, OcclusionConstraint, RangeConstraint, SurfaceHorizonConstraint,
    sensor_observation_constraints, validate_occultation_clearance,
    validate_occulting_body_radius_km, validate_skimming_altitude_km,
};
pub use grid::{compute_coverage_grid, compute_coverage_grid_with_budget};
pub use provider::{BodySurfacePoint, StateProvider};
pub use request::{AccessEndpointSpec, ScenarioAccessRequest};
pub use service::AccessService;
pub use types::{AccessCharacterization, AccessPass};
