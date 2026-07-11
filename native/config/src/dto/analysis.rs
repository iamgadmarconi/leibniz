//! Mirror DTOs for the analysis domain: access, coverage grid, and ground track.
//!
//! Each operation is scenario-backed: it needs a simulated trajectory and the
//! validated scenario that produced it. The shared [`AnalysisPropagationDto`]
//! carries one spacecraft lane plus its scenario and run options; the canonical
//! lowering turns it into a one-object
//! [`SimulationSpec`](native_core::simulation::SimulationSpec).
//!
//! As with every DTO in this crate, these do only string-enum parsing; all
//! structural validation is delegated to the core validated constructors.

use serde::{Deserialize, Deserializer};

use crate::dto::{
    deserialize_bounded_vec, options::PropagationOptionsDto, scenario::ScenarioSpecDto,
    spacecraft::SpacecraftDto, state::SpacecraftStateDto,
};

fn deserialize_access_constraints<'de, D>(
    deserializer: D,
) -> Result<Vec<AccessConstraintDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<
        _,
        _,
        { native_core::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE },
    >(deserializer)
}

fn deserialize_occlusion_bodies<'de, D>(deserializer: D) -> Result<Vec<String>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::analysis::budget::MAX_OCCLUSION_BODIES }>(
        deserializer,
    )
}

#[cfg(feature = "schema")]
fn schema_access_constraints(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        AccessConstraintDto,
        { native_core::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_occlusion_bodies(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<String, { native_core::analysis::budget::MAX_OCCLUSION_BODIES }>(
        generator,
    )
}

/// The propagation inputs shared by every analysis operation.
///
/// It lowers to a one-object unified simulation whose [`SimulationRun`](native_core::simulation::SimulationRun)
/// trajectory feeds the analysis service, while the validated scenario is
/// reused directly by the access or coverage request.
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

/// Optional overrides for the shared checked access/coverage resource budget.
///
/// Omitted fields retain the core defaults, so adding this block is fully
/// backwards compatible with existing operation envelopes.
#[derive(Debug, Clone, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AnalysisBudgetDto {
    #[serde(default)]
    pub max_samples: Option<usize>,
    #[serde(default)]
    pub max_cells: Option<usize>,
    #[serde(default)]
    pub max_total_work: Option<usize>,
    #[serde(default)]
    pub max_refinement_iterations: Option<usize>,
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
    #[serde(deserialize_with = "deserialize_access_constraints")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_access_constraints")
    )]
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
    /// Optional checked resource-budget overrides.
    #[serde(default)]
    pub budget: Option<AnalysisBudgetDto>,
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
/// `range` and `elevation` are the data-only, hand-authorable constraints.
/// `line_of_sight` checks Earth-limb (or another single body's) blockage,
/// with a radius that is either explicitly supplied or resolved from the
/// global body registry; `occlusion` checks blockage by any of a set of
/// bodies whose radii resolve from the global body registry (the typical
/// form for crosslinks). Both interpret the observer/target states in the
/// scenario central body's J2000 frame (falling back to the core defaults
/// when the scenario has no central body), and `skimming_altitude_km` raises
/// the effective blocking radius. The remaining core constraints (`Fov`,
/// `AngularSeparation`) require non-serializable state providers / sensor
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
    /// Direct line of sight not blocked by a single body sphere (C2).
    ///
    /// `body` must resolve in the global body registry (unknown keys are
    /// rejected at validate time).
    LineOfSight {
        /// Potentially blocking body key (defaults to `"earth"`).
        #[serde(default = "default_station_body")]
        body: String,
        /// Blocking-body radius (km); resolves from the global body
        /// registry for `body` when omitted.
        #[serde(default)]
        body_radius_km: Option<f64>,
        /// Grazing altitude added to the body radius (km; defaults to 0).
        #[serde(default)]
        skimming_altitude_km: f64,
    },
    /// Line of sight not occluded by any of a set of bodies (C2); radii
    /// resolve from the global body registry. This JSON surface requires a
    /// non-empty `bodies` list (the trivially-true empty never-blocks form
    /// is core/bindings-only and is rejected here with a validation error).
    Occlusion {
        /// Occluding body keys.
        #[serde(deserialize_with = "deserialize_occlusion_bodies")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_occlusion_bodies"))]
        bodies: Vec<String>,
        /// Grazing altitude added to each body radius (km; defaults to 0).
        #[serde(default)]
        skimming_altitude_km: f64,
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
    /// Optional checked resource-budget overrides.
    #[serde(default)]
    pub budget: Option<AnalysisBudgetDto>,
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
    /// Optional checked resource-budget overrides.
    #[serde(default)]
    pub budget: Option<AnalysisBudgetDto>,
}
