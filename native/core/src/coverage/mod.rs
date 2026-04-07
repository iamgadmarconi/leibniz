//! Coverage analysis domain types: sensors, ground stations, and observation outputs.
//!
//! This module provides the foundational types for satellite coverage analysis
//! including sensor field-of-view specifications, ground station definitions,
//! and output types for access windows, footprints, and swath strips.
//!
//! # Submodules
//!
//! - [`access`] — Access window detection (elevation, AOS/LOS, TCA).
//! - [`footprint`] — Sensor footprint geometry (cone-sphere, ray-sphere, swath).
//! - [`grid`] — Coverage grid evaluation with revisit metrics.
//! - [`groundtrack`] — Spacecraft ground track (lat/lon/radius) computation.
//! - [`sensor`] — Sensor/instrument specifications with FOV geometry and pointing.
//! - [`station`] — Ground station specifications with geodetic positioning.
//! - [`terminator`] — Day/night terminator curve and subsolar point computation.
//! - [`types`] — Output types for access windows, footprints, and swath strips.

pub mod access;
pub mod batch;
pub mod footprint;
pub mod grid;
pub mod groundtrack;
pub mod sensor;
pub mod station;
pub mod terminator;
pub mod types;

pub use access::{
    AccessConfig, AccessSummary, compute_elevation_series, find_access_windows,
    find_access_windows_multi, summarise_access,
};
pub use batch::{
    CoverageBatchItem, CoverageBatchItemResult, CoverageBatchResponse, CoverageBatchService,
    CoverageItemResponse,
};
pub use groundtrack::{GroundTrack, GroundTrackService, body_fixed_rotations, resample_positions};
pub use footprint::{
    FootprintConfig, compute_footprint, compute_footprint_series, compute_footprint_series_ecl,
    compute_swath,
};
pub use grid::{
    CoverageCell, CoverageGridSpec, CoverageResult, CoverageSummary, SatelliteEntry,
    compute_coverage_grid, compute_coverage_grid_multi,
};
pub use sensor::{
    FovGeometry, IlluminationRequirement, ObservationConstraints, PointingMode, SensorSpec,
};
pub use station::{GroundStationSpec, geodetic_to_ecef_spherical, surface_normal_spherical};
pub use terminator::{
    MAX_TERMINATOR_CURVE_POINTS, MAX_TERMINATOR_TIMES, Terminator, TerminatorService,
    validate_curve_points,
};
pub use types::{AccessWindow, Footprint, FootprintSeries, SurfacePoint, SwathStrip};
