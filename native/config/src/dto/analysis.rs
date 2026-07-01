//! Mirror DTOs for the analysis domain: access, coverage grid, and ground track.
//!
//! Each operation is scenario-backed: it needs a propagated trajectory (and the
//! validated scenario that produced it). The shared [`AnalysisPropagationDto`]
//! mirrors the same spacecraft + initial-state + scenario + options surface as
//! `propagate`, so the trajectory is produced by running the real
//! [`PropagationService`](native_core::dynamics::propagation::PropagationService)
//! before the analysis service is invoked.
//!
//! As with every DTO in this crate, these do only string-enum parsing; all
//! structural validation is delegated to the core validated constructors.

use serde::Deserialize;

use crate::dto::options::PropagationOptionsDto;
use crate::dto::scenario::ScenarioSpecDto;
use crate::dto::spacecraft::SpacecraftDto;
use crate::dto::state::SpacecraftStateDto;

/// The propagation inputs shared by every analysis operation.
///
/// Structurally identical to the `propagate` spec (minus maneuvers): it lowers
/// to a [`PropagationRequest`](native_core::dynamics::propagation::PropagationRequest)
/// whose trajectory feeds the analysis service, while the validated scenario is
/// reused directly by the access / coverage request.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AnalysisPropagationDto {
    /// Spacecraft physical properties.
    pub spacecraft: SpacecraftDto,
    /// Initial spacecraft state.
    pub initial_state: SpacecraftStateDto,
    /// Dynamics scenario (also reused by the analysis request).
    pub scenario: ScenarioSpecDto,
    /// Propagation options (t_eval / integrator / …).
    pub options: PropagationOptionsDto,
}

// ── Access ──────────────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `access` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AccessDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Observer endpoint.
    pub observer: AccessEndpointDto,
    /// Target endpoint.
    pub target: AccessEndpointDto,
    /// Access constraints (combined with AND semantics by the core). At least
    /// one is required.
    pub constraints: Vec<AccessConstraintDto>,
    /// Optional `[start_et_s, end_et_s]` search window. Defaults to the absolute
    /// span of the propagated trajectory (scenario epoch + trajectory times).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Coarse sample step (seconds) for the access scan.
    pub sample_step_s: f64,
    /// Optional root-finder / TCA tuning.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
}

/// Mirror of [`native_core::analysis::access::AccessEndpointSpec`].
///
/// `trajectory` refers to the propagated spacecraft trajectory produced by the
/// `propagation` block. `body` and `surface_point` are resolved against the
/// scenario environment (real SPICE).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AccessEndpointDto {
    /// A scenario body, resolved from its ephemeris.
    Body { body: String },
    /// The propagated spacecraft trajectory.
    Trajectory,
    /// A fixed geodetic point on a body surface.
    SurfacePoint {
        body: String,
        lat_deg: f64,
        lon_deg: f64,
        #[serde(default)]
        alt_km: f64,
    },
}

/// Mirror of the built-in access constraints this build exposes.
///
/// `range` and `elevation` are the data-only, hand-authorable constraints. The
/// remaining core constraints (`AngularSeparation`, `Fov`, `LineOfSight`,
/// `Occlusion`, …) require non-serializable state providers / sensor
/// composition and are not wired here.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AccessConstraintDto {
    /// Euclidean range: access while distance <= `max_km`.
    Range { max_km: f64 },
    /// Elevation above a ground station's local horizon.
    ///
    /// The station is defined by geodetic coordinates on `body`; access holds
    /// while the observer spacecraft is above `min_elevation_deg`.
    Elevation {
        #[serde(default = "default_station_id")]
        station_id: String,
        lat_deg: f64,
        lon_deg: f64,
        #[serde(default)]
        alt_km: f64,
        #[serde(default = "default_min_elevation_deg")]
        min_elevation_deg: f64,
        /// Parent body key (defaults to `"earth"`).
        #[serde(default = "default_station_body")]
        body: String,
        /// Parent-body equatorial radius (km); defaults to Earth's mean radius.
        #[serde(default = "default_earth_radius_km")]
        body_radius_km: f64,
    },
}

fn default_station_id() -> String {
    "station".to_string()
}

fn default_min_elevation_deg() -> f64 {
    5.0
}

fn default_station_body() -> String {
    "earth".to_string()
}

fn default_earth_radius_km() -> f64 {
    6378.137
}

/// Mirror of [`native_core::analysis::access::AccessConfig`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AccessConfigDto {
    #[serde(default = "default_brent_tol_s")]
    pub brent_tol_s: f64,
    #[serde(default = "default_brent_max_iter")]
    pub brent_max_iter: usize,
    #[serde(default = "default_tca_tol_s")]
    pub tca_tol_s: f64,
    #[serde(default = "default_tca_max_iter")]
    pub tca_max_iter: usize,
}

fn default_brent_tol_s() -> f64 {
    1e-3
}

fn default_brent_max_iter() -> usize {
    50
}

fn default_tca_tol_s() -> f64 {
    1.0
}

fn default_tca_max_iter() -> usize {
    50
}

// ── Sensor (shared by coverage) ─────────────────────────────────────────────

/// Mirror of [`native_core::analysis::coverage::SensorSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SensorDto {
    #[serde(default = "default_sensor_id")]
    pub id: String,
    /// Field-of-view geometry.
    pub fov: FovGeometryDto,
    /// Boresight pointing (defaults to nadir).
    #[serde(default)]
    pub pointing: Option<PointingModeDto>,
}

fn default_sensor_id() -> String {
    "sensor".to_string()
}

/// Mirror of [`native_core::analysis::coverage::FovGeometry`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum FovGeometryDto {
    /// Circular (conical) FOV.
    Circular { half_angle_deg: f64 },
    /// Rectangular FOV (cross-track / along-track half-angles).
    Rectangular {
        cross_track_deg: f64,
        along_track_deg: f64,
    },
}

/// Mirror of [`native_core::analysis::coverage::PointingMode`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum PointingModeDto {
    /// Boresight along nadir.
    Nadir,
    /// Fixed angular offset from nadir.
    OffNadir { roll_deg: f64, pitch_deg: f64 },
}

// ── Coverage grid ─────────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `coverage-grid` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CoverageGridDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Observing sensor.
    pub sensor: SensorDto,
    /// Lat/lon grid definition.
    pub grid: CoverageGridSpecDto,
    /// Optional reference body (defaults to the scenario central body).
    #[serde(default)]
    pub reference_body: Option<String>,
    /// Optional `[start_et_s, end_et_s]` window (defaults to the trajectory span).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Coverage sampling step (seconds).
    pub sample_step_s: f64,
}

/// Mirror of [`native_core::analysis::coverage::CoverageGridSpec`].
///
/// `global` spans the whole body at the given resolution; `region` restricts to
/// a lat/lon box.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum CoverageGridSpecDto {
    /// Global grid `[-90, 90] x [-180, 180]`.
    Global { resolution_deg: f64 },
    /// Regional grid over a lat/lon box.
    Region {
        lat_min_deg: f64,
        lat_max_deg: f64,
        lon_min_deg: f64,
        lon_max_deg: f64,
        resolution_deg: f64,
    },
}

// ── Ground track ─────────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `ground-track` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GroundTrackDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Optional reference body (defaults to the scenario central body).
    #[serde(default)]
    pub reference_body: Option<String>,
}
