//! Coverage analysis domain types: sensors, ground stations, and observation outputs.
//!
//! This module provides the foundational types for satellite coverage analysis
//! including sensor field-of-view specifications, ground station definitions,
//! and output types for access windows, footprints, and swath strips.
//!
//! # Submodules
//!
//! - [`footprint`] — Sensor footprint geometry (cone-sphere, ray-sphere, swath).
//! - [`grid`] — Coverage grid evaluation with revisit metrics.
//! - [`groundtrack`] — Spacecraft ground track (lat/lon/radius) computation.
//! - [`sensor`] — Sensor/instrument specifications with FOV geometry and pointing.
//! - [`station`] — Ground station specifications with geodetic positioning and elevation geometry.
//! - [`terminator`] — Day/night terminator curve and subsolar point computation.
//! - [`types`] — Output types for access windows, footprints, and swath strips.

pub mod batch;
pub mod footprint;
pub mod grid;
pub mod groundtrack;
pub mod request;
pub mod sensor;
pub mod service;
pub mod station;
pub mod terminator;
pub mod types;
pub use batch::{
    CoverageBatchItem, CoverageBatchItemResult, CoverageBatchResponse, CoverageBatchService,
    CoverageItemResponse,
};
pub use footprint::{
    FootprintConfig, compute_footprint, compute_footprint_series, compute_footprint_series_ecl,
    compute_swath,
};
pub use grid::{
    CoverageCell, CoverageGridSpec, CoverageResult, CoverageSummary, SatelliteEntry,
    compute_coverage_grid, compute_coverage_grid_multi,
};
pub use groundtrack::GroundTrack;
pub(crate) use groundtrack::{GroundTrackService, body_fixed_rotations, resample_positions};
pub use request::{CoverageGridRequest, GroundTrackRequest};
pub use sensor::{
    FovGeometry, IlluminationRequirement, ObservationConstraints, PointingMode, SensorSpec,
};
pub use service::CoverageService;
pub use station::{
    GroundStationSpec, compute_elevation_series, geodetic_to_ecef_spherical,
    surface_normal_spherical,
};
pub use terminator::{
    MAX_TERMINATOR_CURVE_POINTS, MAX_TERMINATOR_TIMES, Terminator, TerminatorService,
    validate_curve_points,
};
pub use types::{AccessWindow, Footprint, FootprintSeries, SurfacePoint, SwathStrip};
