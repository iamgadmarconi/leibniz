//! Serde mirror DTOs for the `transfer-*` operations.
//!
//! These mirror the public constructors on
//! [`native_core::dynamics::transfers::TransferSpec`] and the explicit
//! [`native_core::dynamics::transfers::LambertSpec`]. As with every DTO in this
//! crate, only string-enum parsing happens here; all structural validation is
//! delegated to the core validated constructors (see
//! [`crate::translate`]).
//!
//! A single envelope routes to the concrete transfer by the discriminant of the
//! [`TransferDto`] `type` tag, which is mapped onto the catalog `transfer-*`
//! operation names by [`TransferDto::operation`].

use serde::Deserialize;

/// Transfer-path selector (`short_way` | `long_way`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum TransferPathDto {
    /// Short-way (transfer angle < pi) solution.
    ShortWay,
    /// Long-way (transfer angle > pi) solution.
    LongWay,
}

/// Multi-revolution branch selector (`left` | `right`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum MultiRevBranchDto {
    /// Left (low-energy) multi-rev branch.
    Left,
    /// Right (high-energy) multi-rev branch.
    Right,
}

/// Top-level transfer spec. The `type` tag selects the strategy and is mapped
/// to the corresponding `transfer-*` catalog operation by
/// [`TransferDto::operation`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum TransferDto {
    /// Analytic Lambert solve from explicit position vectors and a `mu`.
    Lambert(LambertDto),
    /// Named-body porkchop scan over departure/arrival epoch grids.
    Porkchop(PorkchopDto),
    /// Named-body single-flyby geometry.
    Flyby(FlybyDto),
    /// Named-body Tisserand-graph contour grids.
    Tisserand(TisserandDto),
    /// Combinatorial MGA flyby-sequence enumeration.
    MgaEnumeration(MgaEnumerationDto),
}

impl TransferDto {
    /// The catalog operation name this spec routes to.
    pub fn operation(&self) -> &'static str {
        match self {
            TransferDto::Lambert(_) => "transfer-lambert",
            TransferDto::Porkchop(_) => "transfer-porkchop",
            TransferDto::Flyby(_) => "transfer-flyby",
            TransferDto::Tisserand(_) => "transfer-tisserand",
            TransferDto::MgaEnumeration(_) => "transfer-mga-enumeration",
        }
    }
}

/// Mirror of [`native_core::dynamics::transfers::LambertSpec`].
///
/// A pure two-point boundary-value problem: given two position vectors, a
/// time-of-flight, and a gravitational parameter, find the connecting conic.
/// Fully analytic — no ephemeris/Context required.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LambertDto {
    /// Departure position vector (km).
    pub r1_km: [f64; 3],
    /// Arrival position vector (km).
    pub r2_km: [f64; 3],
    /// Time of flight (s); must be positive and finite.
    pub tof_s: f64,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_km3_s2: f64,
    /// Number of complete revolutions (0 = direct transfer).
    #[serde(default)]
    pub revolutions: usize,
    /// Prograde (`true`) vs retrograde (`false`) transfer sense.
    #[serde(default = "default_true")]
    pub prograde: bool,
    /// Short-way / long-way path selector.
    #[serde(default = "default_short_way")]
    pub path: TransferPathDto,
    /// Multi-revolution branch selector (only meaningful when `revolutions > 0`).
    #[serde(default = "default_right_branch")]
    pub branch: MultiRevBranchDto,
}

/// Mirror of [`TransferSpec::lambert_porkchop_body_lookup`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PorkchopDto {
    /// Departure body name (e.g. `"earth"`).
    pub departure_body: String,
    /// Arrival body name (e.g. `"mars"`).
    pub arrival_body: String,
    /// Departure epoch grid (ET seconds); strictly increasing.
    pub departure_epochs_et: Vec<f64>,
    /// Arrival epoch grid (ET seconds); strictly increasing.
    pub arrival_epochs_et: Vec<f64>,
    /// Optional central body; inferred from the endpoints when omitted.
    #[serde(default)]
    pub central_body: Option<String>,
    /// Number of complete revolutions.
    #[serde(default)]
    pub revolutions: usize,
    /// Prograde vs retrograde transfer sense.
    #[serde(default = "default_true")]
    pub prograde: bool,
    /// Short-way / long-way path selector.
    #[serde(default = "default_short_way")]
    pub path: TransferPathDto,
    /// Multi-revolution branch selector.
    #[serde(default = "default_right_branch")]
    pub branch: MultiRevBranchDto,
}

/// Mirror of [`TransferSpec::flyby_body_lookup`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FlybyDto {
    /// Flyby body name (e.g. `"jupiter"`).
    pub body: String,
    /// Incoming hyperbolic excess velocity vector (km/s), body-relative.
    pub v_inf_in_kms: [f64; 3],
    /// Optional periapsis radius (km); defaults to the body's minimum safe
    /// flyby radius when omitted.
    #[serde(default)]
    pub periapsis_radius_km: Option<f64>,
    /// B-plane angle beta (rad) orienting the bend plane.
    pub beta_rad: f64,
}

/// Mirror of [`TransferSpec::tisserand_body_lookup`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TisserandDto {
    /// Body names to compute Tisserand contour grids for.
    pub body_names: Vec<String>,
    /// `[min, max]` v-infinity range (km/s); `max` must exceed `min`.
    pub v_inf_range_kms: [f64; 2],
    /// Number of v-infinity contours.
    pub n_vinf: usize,
    /// Number of points per contour.
    pub n_points: usize,
}

/// Mirror of [`TransferSpec::mga_sequence_enumeration`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MgaEnumerationDto {
    /// Departure body name.
    pub departure_body: String,
    /// Arrival body name.
    pub arrival_body: String,
    /// Candidate flyby bodies the enumerator may insert between endpoints.
    pub flyby_candidates: Vec<String>,
    /// Maximum number of intermediate flybys per sequence.
    pub max_flybys: usize,
    /// Whether to allow repeated (resonant) flybys of the same body.
    #[serde(default)]
    pub allow_resonant: bool,
}

fn default_true() -> bool {
    true
}

fn default_short_way() -> TransferPathDto {
    TransferPathDto::ShortWay
}

fn default_right_branch() -> MultiRevBranchDto {
    MultiRevBranchDto::Right
}
