//! Coverage analysis domain types: sensors, ground stations, and observation outputs.
//!
//! This module provides the foundational types for satellite coverage analysis
//! including sensor field-of-view specifications, ground station definitions,
//! and output types for access passes, footprints, and swath strips.
//!
//! # Submodules
//!
//! - [`batch`] — Bounded raw footprint-series batching (not coverage-grid evaluation).
//! - [`footprint`] — Sensor footprint geometry (cone-sphere, ray-sphere, swath).
//! - [`grid`] — Validated coverage-grid specifications and result values.
//! - [`groundtrack`] — Spacecraft ground track (lat/lon/radius) computation.
//! - [`sensor`] — Sensor/instrument specifications with FOV geometry and pointing.
//! - [`station`] — Ground station specifications with geodetic positioning and elevation geometry.
//! - [`terminator`] — Day/night terminator curve and subsolar point computation.
//! - [`types`] — Output types for access passes, footprints, and swath strips.

pub mod batch;
pub mod footprint;
pub mod grid;
pub mod groundtrack;
pub mod request;
pub mod sample_series;
pub(crate) mod scan;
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
    FootprintConfig, FootprintSeriesRequest, compute_footprint, compute_footprint_series,
    compute_swath, compute_swath_with_budget,
};
pub use grid::{CoverageCell, CoverageGridSpec, CoverageResult, CoverageSummary};
pub use groundtrack::GroundTrack;
pub(crate) use groundtrack::GroundTrackService;
pub use request::{CoverageGridRequest, GroundTrackRequest};
pub use sample_series::{CoverageSampleSeries, CoverageSampleShape};
pub use sensor::{
    FovGeometry, IlluminationRequirement, LvlhToSensor, ObservationConstraints, PointingMode,
    SensorSpec, SensorToLvlh, ValidatedSensorSpec,
};
pub use service::CoverageService;
pub use station::{
    GroundStationSpec, compute_elevation_series, compute_elevation_series_with_budget,
    geodetic_to_ecef_spherical, surface_normal_spherical,
};
pub use terminator::{
    MAX_TERMINATOR_CURVE_POINTS, MAX_TERMINATOR_TIMES, Terminator, TerminatorService,
    validate_curve_points,
};
pub use types::{Footprint, FootprintSeries, GeodeticPoint, SwathStrip};
