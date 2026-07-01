//! Serde mirror DTOs for the CR3BP (`cr3bp-*`) operations.
//!
//! These mirror the public request types on
//! [`native_core::dynamics::cr3bp::Cr3bpService`] and the shared
//! [`native_core::dynamics::cr3bp::Cr3bpDynamicSystem`]. As with every DTO in
//! this crate, only string-enum parsing happens here; all structural validation
//! is delegated to the core validated constructors (see
//! [`crate::operations::cr3bp`]).
//!
//! The shared [`Cr3bpSystemDto`] lowers to a [`Cr3bpDynamicSystem`] either from
//! a registered `named` system (e.g. `"earth_moon"`) or from an explicit typed
//! definition through `Cr3bpDynamicSystem::new`. It is reused by every CR3BP
//! operation.

use serde::Deserialize;

use native_core::dynamics::center_manifold::{
    CenterManifoldSeedingStrategy, CenterSectionCoord,
};
use native_core::dynamics::cr3bp::{
    Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpManifoldDirection, Cr3bpPeriodicOrbitFamily,
    Cr3bpZenith,
};
use native_core::dynamics::cr3bp::service::{Cr3bpInitialConditionFamily, Cr3bpOrbitFamilyTarget};

use crate::error::CliError;

// ── Shared system DTO ────────────────────────────────────────────────────────

/// Mirror of [`Cr3bpDynamicSystem`].
///
/// Two mutually exclusive ways to specify a system:
///   * `{ "name": "earth_moon" }` — a registered named system, or
///   * `{ "primary": ..., "secondary": ..., "mu_primary": ..., "mu_secondary": ...,
///        "distance_scale_km": ... }` — an explicit typed system lowered through
///     `Cr3bpDynamicSystem::new` (which validates distinct bodies, positive
///     gravitational parameters, and a mass ratio in the open interval (0, 1)).
///
/// When `name` is present the typed fields are ignored; the named registry
/// descriptor is authoritative.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpSystemDto {
    /// Registered named system id (e.g. `"earth_moon"`, `"sun_earth"`).
    #[serde(default)]
    pub name: Option<String>,
    /// Primary body name (typed system only).
    #[serde(default)]
    pub primary: Option<String>,
    /// Secondary body name (typed system only).
    #[serde(default)]
    pub secondary: Option<String>,
    /// Primary gravitational parameter, km^3/s^2 (typed system only).
    #[serde(default)]
    pub mu_primary: Option<f64>,
    /// Secondary gravitational parameter, km^3/s^2 (typed system only).
    #[serde(default)]
    pub mu_secondary: Option<f64>,
    /// Primary-secondary distance scale, km (typed system only).
    #[serde(default)]
    pub distance_scale_km: Option<f64>,
}

impl Cr3bpSystemDto {
    /// Lower into a validated [`Cr3bpDynamicSystem`].
    ///
    /// Named systems resolve through the registry; typed systems move their
    /// owned body-name `String`s directly into `Cr3bpDynamicSystem::new` (no
    /// clone). It is an error to mix `name` with typed fields, or to supply
    /// neither.
    pub fn into_core(self) -> Result<Cr3bpDynamicSystem, CliError> {
        let has_typed = self.primary.is_some()
            || self.secondary.is_some()
            || self.mu_primary.is_some()
            || self.mu_secondary.is_some()
            || self.distance_scale_km.is_some();

        match (self.name, has_typed) {
            (Some(_), true) => Err(CliError::validation(
                "cr3bp system must specify either `name` or an explicit typed system, not both",
            )
            .at("/spec/system")),
            (Some(name), false) => {
                Cr3bpDynamicSystem::named(&name).map_err(|e| CliError::from(e).at("/spec/system"))
            }
            (None, true) => {
                let primary = self.primary.ok_or_else(|| {
                    CliError::validation("typed cr3bp system requires `primary`")
                        .at("/spec/system/primary")
                })?;
                let secondary = self.secondary.ok_or_else(|| {
                    CliError::validation("typed cr3bp system requires `secondary`")
                        .at("/spec/system/secondary")
                })?;
                let mu_primary = self.mu_primary.ok_or_else(|| {
                    CliError::validation("typed cr3bp system requires `mu_primary`")
                        .at("/spec/system/mu_primary")
                })?;
                let mu_secondary = self.mu_secondary.ok_or_else(|| {
                    CliError::validation("typed cr3bp system requires `mu_secondary`")
                        .at("/spec/system/mu_secondary")
                })?;
                let distance_scale_km = self.distance_scale_km.ok_or_else(|| {
                    CliError::validation("typed cr3bp system requires `distance_scale_km`")
                        .at("/spec/system/distance_scale_km")
                })?;
                Cr3bpDynamicSystem::new(
                    primary,
                    secondary,
                    mu_primary,
                    mu_secondary,
                    distance_scale_km,
                )
                .map_err(|e| CliError::from(e).at("/spec/system"))
            }
            (None, false) => Err(CliError::validation(
                "cr3bp system must specify either a `name` or an explicit typed system \
                 (`primary`, `secondary`, `mu_primary`, `mu_secondary`, `distance_scale_km`)",
            )
            .at("/spec/system")),
        }
    }
}

/// Lower a libration-point index (1..=5) into a [`Cr3bpLibrationPointId`].
///
/// Delegates to the core `Cr3bpLibrationPointId::parse` validated constructor so
/// out-of-range indices are rejected there.
pub(crate) fn libration_point_from_index(index: usize) -> Result<Cr3bpLibrationPointId, CliError> {
    Cr3bpLibrationPointId::parse(index)
        .map_err(|e| CliError::from(e).at("/spec/libration_point"))
}

// ── Enum DTOs ────────────────────────────────────────────────────────────────

/// Northern / southern branch selector for periodic-orbit seeds.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpZenithDto {
    /// Northern (z >= 0) branch.
    Northern,
    /// Southern (z <= 0) branch.
    Southern,
}

impl Cr3bpZenithDto {
    pub(crate) fn into_core(self) -> Cr3bpZenith {
        match self {
            Cr3bpZenithDto::Northern => Cr3bpZenith::Northern,
            Cr3bpZenithDto::Southern => Cr3bpZenith::Southern,
        }
    }
}

fn default_northern() -> Cr3bpZenithDto {
    Cr3bpZenithDto::Northern
}

/// Periodic-orbit family selector (`halo` | `lyapunov` | `vertical`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpPeriodicOrbitFamilyDto {
    /// Halo family.
    Halo,
    /// Lyapunov (planar) family.
    Lyapunov,
    /// Vertical family.
    Vertical,
}

impl Cr3bpPeriodicOrbitFamilyDto {
    pub(crate) fn into_core(self) -> Cr3bpPeriodicOrbitFamily {
        match self {
            Cr3bpPeriodicOrbitFamilyDto::Halo => Cr3bpPeriodicOrbitFamily::Halo,
            Cr3bpPeriodicOrbitFamilyDto::Lyapunov => Cr3bpPeriodicOrbitFamily::Lyapunov,
            Cr3bpPeriodicOrbitFamilyDto::Vertical => Cr3bpPeriodicOrbitFamily::Vertical,
        }
    }
}

// ── cr3bp-libration-points ───────────────────────────────────────────────────

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpLibrationPointsRequest`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpLibrationPointsDto {
    /// The CR3BP system whose five libration points to compute.
    pub system: Cr3bpSystemDto,
}

// ── cr3bp-initial-condition ──────────────────────────────────────────────────

/// Family selector for a CR3BP initial condition.
///
/// `lissajous` produces a quasi-periodic Lissajous seed; the periodic families
/// (`halo` | `lyapunov` | `vertical`) produce a differentially-corrected
/// periodic-orbit initial condition.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpInitialConditionFamilyDto {
    /// Quasi-periodic Lissajous seed.
    Lissajous,
    /// Halo periodic orbit.
    Halo,
    /// Lyapunov periodic orbit.
    Lyapunov,
    /// Vertical periodic orbit.
    Vertical,
}

impl Cr3bpInitialConditionFamilyDto {
    pub(crate) fn into_core(self) -> Cr3bpInitialConditionFamily {
        match self {
            Cr3bpInitialConditionFamilyDto::Lissajous => Cr3bpInitialConditionFamily::Lissajous,
            Cr3bpInitialConditionFamilyDto::Halo => {
                Cr3bpInitialConditionFamily::Periodic(Cr3bpPeriodicOrbitFamily::Halo)
            }
            Cr3bpInitialConditionFamilyDto::Lyapunov => {
                Cr3bpInitialConditionFamily::Periodic(Cr3bpPeriodicOrbitFamily::Lyapunov)
            }
            Cr3bpInitialConditionFamilyDto::Vertical => {
                Cr3bpInitialConditionFamily::Periodic(Cr3bpPeriodicOrbitFamily::Vertical)
            }
        }
    }
}

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpInitialConditionRequest`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpInitialConditionDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Seed family (`lissajous` | `halo` | `lyapunov` | `vertical`).
    pub family: Cr3bpInitialConditionFamilyDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Nondimensional x-amplitude (periodic seeds; family-dependent).
    #[serde(default)]
    pub amplitude_x: Option<f64>,
    /// Nondimensional y-amplitude (lissajous seeds).
    #[serde(default)]
    pub amplitude_y: Option<f64>,
    /// Nondimensional z-amplitude (halo / vertical / lissajous seeds).
    #[serde(default)]
    pub amplitude_z: Option<f64>,
    /// Northern / southern branch.
    #[serde(default = "default_northern")]
    pub zenith: Cr3bpZenithDto,
    /// Target Jacobi constant (periodic seeds; not supported for lissajous).
    #[serde(default)]
    pub target_jacobi: Option<f64>,
    /// Lissajous in-plane phase angle (rad).
    #[serde(default)]
    pub phi: f64,
    /// Lissajous out-of-plane phase angle (rad).
    #[serde(default)]
    pub psi: f64,
}

// ── cr3bp-orbit-family ───────────────────────────────────────────────────────

/// Continuation-parameter target for an orbit-family sweep.
///
/// `auto` lets the family pick its natural continuation axis; `x`/`y`/`z`
/// continue along a state-vector component; `jacobi` continues in the Jacobi
/// constant.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpOrbitFamilyTargetDto {
    /// Family-default continuation axis.
    Auto,
    /// Continue along x.
    X,
    /// Continue along y.
    Y,
    /// Continue along z.
    Z,
    /// Continue in the Jacobi constant.
    Jacobi,
}

impl Cr3bpOrbitFamilyTargetDto {
    pub(crate) fn into_core(self) -> Cr3bpOrbitFamilyTarget {
        match self {
            Cr3bpOrbitFamilyTargetDto::Auto => Cr3bpOrbitFamilyTarget::Auto,
            Cr3bpOrbitFamilyTargetDto::X => Cr3bpOrbitFamilyTarget::X,
            Cr3bpOrbitFamilyTargetDto::Y => Cr3bpOrbitFamilyTarget::Y,
            Cr3bpOrbitFamilyTargetDto::Z => Cr3bpOrbitFamilyTarget::Z,
            Cr3bpOrbitFamilyTargetDto::Jacobi => Cr3bpOrbitFamilyTarget::Jacobi,
        }
    }
}

fn default_family_target() -> Cr3bpOrbitFamilyTargetDto {
    Cr3bpOrbitFamilyTargetDto::Auto
}

fn default_step_size() -> f64 {
    0.02
}

fn default_max_members() -> usize {
    8
}

fn default_propagation_steps() -> usize {
    64
}

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpOrbitFamilyRequest`]
/// (with the seed request fields flattened alongside the system).
///
/// The seed is a periodic-orbit family (`halo` | `lyapunov` | `vertical`);
/// Lissajous seeds are not continuable and are rejected by the family enum here.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpOrbitFamilyDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Periodic-orbit family to continue.
    pub family: Cr3bpPeriodicOrbitFamilyDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Nondimensional x-amplitude for the seed (family-dependent).
    #[serde(default)]
    pub amplitude_x: Option<f64>,
    /// Nondimensional z-amplitude for the seed (family-dependent).
    #[serde(default)]
    pub amplitude_z: Option<f64>,
    /// Northern / southern branch for the seed.
    #[serde(default = "default_northern")]
    pub zenith: Cr3bpZenithDto,
    /// Target Jacobi constant for the seed correction.
    #[serde(default)]
    pub target_jacobi: Option<f64>,
    /// Continuation-parameter target.
    #[serde(default = "default_family_target")]
    pub target: Cr3bpOrbitFamilyTargetDto,
    /// Explicit continuation-parameter end value (defaults are derived from the
    /// seed when omitted).
    #[serde(default)]
    pub target_parameter: Option<f64>,
    /// Continuation step size.
    #[serde(default = "default_step_size")]
    pub step_size: f64,
    /// Maximum number of family members to continue.
    #[serde(default = "default_max_members")]
    pub max_members: usize,
    /// Number of propagation grid steps per member trajectory.
    #[serde(default = "default_propagation_steps")]
    pub propagation_steps: usize,
}

// ── cr3bp-manifold (chunk B) ─────────────────────────────────────────────────

/// Branch-displacement sign for a manifold seed.
///
/// Mirror of [`Cr3bpManifoldDirection`]: `positive` displaces the seed along
/// `+eigenvector`, `negative` along `-eigenvector`.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpManifoldDirectionDto {
    /// Displace along `+eigenvector`.
    Positive,
    /// Displace along `-eigenvector`.
    Negative,
}

impl Cr3bpManifoldDirectionDto {
    pub(crate) fn into_core(self) -> Cr3bpManifoldDirection {
        match self {
            Cr3bpManifoldDirectionDto::Positive => Cr3bpManifoldDirection::Positive,
            Cr3bpManifoldDirectionDto::Negative => Cr3bpManifoldDirection::Negative,
        }
    }
}

/// Integrator family for manifold-branch propagation.
///
/// The core manifold routine keys off a `&'static str` method tag: `fixed`
/// selects a fixed-step Runge-Kutta of the requested `order` (4/6/8), while
/// `adaptive` and `symplectic` both resolve to DOP853. This enum enumerates the
/// exact vocabulary the core matcher understands (the core helper is not
/// public, so the vocabulary is mirrored here) and lowers to that static tag.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Cr3bpManifoldMethodDto {
    /// Fixed-step Runge-Kutta (order taken from `order`).
    Fixed,
    /// Adaptive DOP853.
    Adaptive,
    /// Symplectic (resolves to DOP853 in the current core build).
    Symplectic,
}

impl Cr3bpManifoldMethodDto {
    pub(crate) fn into_core(self) -> &'static str {
        match self {
            Cr3bpManifoldMethodDto::Fixed => "fixed",
            Cr3bpManifoldMethodDto::Adaptive => "adaptive",
            Cr3bpManifoldMethodDto::Symplectic => "symplectic",
        }
    }
}

fn default_manifold_direction() -> Cr3bpManifoldDirectionDto {
    Cr3bpManifoldDirectionDto::Positive
}

fn default_manifold_method() -> Cr3bpManifoldMethodDto {
    Cr3bpManifoldMethodDto::Adaptive
}

fn default_manifold_step() -> f64 {
    0.1
}

fn default_manifold_integration_fraction() -> f64 {
    1.0
}

fn default_manifold_eigenvector_index() -> usize {
    1
}

fn default_manifold_displacement() -> f64 {
    1.0e-6
}

fn default_manifold_dt() -> f64 {
    1.0e-2
}

fn default_manifold_order() -> u8 {
    8
}

fn default_manifold_propagation_steps() -> usize {
    200
}

/// Mirror of [`native_core::dynamics::cr3bp::Cr3bpManifoldRequest`].
///
/// Reused verbatim as the source / target branch spec for
/// [`Cr3bpHeteroclinicDto`]. All structural bounds (`step` in `(0, 1]`,
/// positive `integration_fraction` / `displacement` / `dt`, `eigenvector_index
/// >= 1`, non-zero `propagation_steps`) are validated inside `run_manifold`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpManifoldDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Periodic-orbit family whose manifold to compute.
    pub family: Cr3bpPeriodicOrbitFamilyDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Nondimensional x-amplitude for the seed orbit (family-dependent).
    #[serde(default)]
    pub amplitude_x: Option<f64>,
    /// Nondimensional z-amplitude for the seed orbit (family-dependent).
    #[serde(default)]
    pub amplitude_z: Option<f64>,
    /// Northern / southern branch for the seed orbit.
    #[serde(default = "default_northern")]
    pub zenith: Cr3bpZenithDto,
    /// Target Jacobi constant for the seed correction.
    #[serde(default)]
    pub target_jacobi: Option<f64>,
    /// `true` selects the stable manifold (integrated backward); `false` the
    /// unstable manifold (integrated forward).
    #[serde(default)]
    pub stable: bool,
    /// Displacement sign along the manifold eigenvector.
    #[serde(default = "default_manifold_direction")]
    pub direction: Cr3bpManifoldDirectionDto,
    /// Fraction of the orbit period between successive seed samples, in `(0, 1]`.
    #[serde(default = "default_manifold_step")]
    pub step: f64,
    /// Branch integration length as a fraction of `2*pi` (nondimensional time).
    #[serde(default = "default_manifold_integration_fraction")]
    pub integration_fraction: f64,
    /// 1-based index into the real manifold eigenvectors (>= 1).
    #[serde(default = "default_manifold_eigenvector_index")]
    pub eigenvector_index: usize,
    /// Perturbation magnitude along the (normalized) transported eigenvector.
    #[serde(default = "default_manifold_displacement")]
    pub displacement: f64,
    /// Nominal integration step for the branch grid.
    #[serde(default = "default_manifold_dt")]
    pub dt: f64,
    /// Integrator family.
    #[serde(default = "default_manifold_method")]
    pub method: Cr3bpManifoldMethodDto,
    /// Fixed-step Runge-Kutta order (4/6/8) when `method = fixed`.
    #[serde(default = "default_manifold_order")]
    pub order: u8,
    /// Maximum number of integrator steps per branch.
    #[serde(default = "default_manifold_propagation_steps")]
    pub propagation_steps: usize,
}

// ── cr3bp-state-geometry (chunk B) ───────────────────────────────────────────

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpStateGeometryRequest`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpStateGeometryDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Rotating-frame nondimensional state `[x, y, z, vx, vy, vz]`.
    pub state: [f64; 6],
}

// ── cr3bp-heteroclinic (chunk B) ─────────────────────────────────────────────

fn default_heteroclinic_labels() -> (String, String) {
    ("source".to_string(), "target".to_string())
}

fn default_heteroclinic_delta_v_tol() -> f64 {
    1.0e-3
}

fn default_heteroclinic_ballistic_tol() -> f64 {
    1.0e-6
}

fn default_heteroclinic_eps2d() -> f64 {
    1.0e-3
}

fn default_heteroclinic_projection() -> [usize; 2] {
    [0, 3]
}

/// Mirror of
/// [`native_core::dynamics::cr3bp::service::Cr3bpHeteroclinicConnectionsRequest`].
///
/// `source` and `target` reuse the shared [`Cr3bpManifoldDto`] (each is run
/// through `run_manifold` internally). The connection is detected on a synodic
/// hyperplane `state[section_component] = section_offset`, comparing the two
/// branches in the 2-D `projection` plane.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpHeteroclinicDto {
    /// Source-branch manifold spec.
    pub source: Cr3bpManifoldDto,
    /// Target-branch manifold spec.
    pub target: Cr3bpManifoldDto,
    /// State-vector component defining the section hyperplane.
    pub section_component: usize,
    /// Two state-vector components spanning the 2-D matching plane.
    #[serde(default = "default_heteroclinic_projection")]
    pub projection: [usize; 2],
    /// Section hyperplane offset (`state[section_component] = section_offset`).
    #[serde(default)]
    pub section_offset: f64,
    /// Optional crossing-direction filter: `+1` rising, `-1` falling, absent =
    /// both.
    #[serde(default)]
    pub section_direction: Option<i8>,
    /// Branch labels `[source_label, target_label]`.
    #[serde(default = "default_heteroclinic_labels")]
    pub labels: (String, String),
    /// Delta-V magnitude tolerance below which a connection is impulsive.
    #[serde(default = "default_heteroclinic_delta_v_tol")]
    pub delta_v_tol: f64,
    /// Delta-V magnitude tolerance below which a connection is ballistic.
    #[serde(default = "default_heteroclinic_ballistic_tol")]
    pub ballistic_tol: f64,
    /// 2-D matching-radius tolerance in the projection plane.
    #[serde(default = "default_heteroclinic_eps2d")]
    pub eps2d: f64,
}

// ── cr3bp-center-manifold* (chunk C) ─────────────────────────────────────────

/// Poincare-section reduced coordinate held fixed on the center-manifold map.
///
/// Mirror of [`CenterSectionCoord`]. The core enum exposes no public string
/// parser (only `section_label`/`plane_labels`), so the four-symbol vocabulary
/// (`q2` | `p2` | `q3` | `p3`) is enumerated here and lowered into the core
/// enum directly. The section coordinate selects both the fixed coordinate and
/// the 2-D plane the map is drawn on.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum CenterSectionCoordDto {
    /// Reduced coordinate q2 (plane: q3, p3).
    Q2,
    /// Reduced coordinate p2 (plane: q3, p3).
    P2,
    /// Reduced coordinate q3 (plane: q2, p2).
    Q3,
    /// Reduced coordinate p3 (plane: q2, p2).
    P3,
}

impl CenterSectionCoordDto {
    pub(crate) fn into_core(self) -> CenterSectionCoord {
        match self {
            CenterSectionCoordDto::Q2 => CenterSectionCoord::Q2,
            CenterSectionCoordDto::P2 => CenterSectionCoord::P2,
            CenterSectionCoordDto::Q3 => CenterSectionCoord::Q3,
            CenterSectionCoordDto::P3 => CenterSectionCoord::P3,
        }
    }
}

fn default_section_coord() -> CenterSectionCoordDto {
    CenterSectionCoordDto::Q3
}

/// Seeding strategy for the center-manifold Poincare map plane.
///
/// Mirror of [`CenterManifoldSeedingStrategy`]. The `single_axis` variant
/// carries the plane axis it lays seeds along (a [`CenterSectionCoordDto`]);
/// `random` carries an optional deterministic seed. The remaining variants are
/// niladic. The strategy is optional on the request — omitting it uses the core
/// default (`axis_aligned`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", tag = "kind")]
pub enum CenterManifoldSeedingStrategyDto {
    /// Seeds along a single plane axis.
    SingleAxis {
        /// Plane axis to seed along.
        axis: CenterSectionCoordDto,
    },
    /// Seeds along both plane axes.
    AxisAligned,
    /// Seeds on energy level sets.
    LevelSets,
    /// Seeds on a radial fan.
    Radial,
    /// Randomly distributed seeds.
    Random {
        /// Optional deterministic RNG seed.
        #[serde(default)]
        seed: Option<u64>,
    },
}

impl CenterManifoldSeedingStrategyDto {
    pub(crate) fn into_core(self) -> CenterManifoldSeedingStrategy {
        match self {
            CenterManifoldSeedingStrategyDto::SingleAxis { axis } => {
                CenterManifoldSeedingStrategy::SingleAxis {
                    axis: axis.into_core(),
                }
            }
            CenterManifoldSeedingStrategyDto::AxisAligned => {
                CenterManifoldSeedingStrategy::AxisAligned
            }
            CenterManifoldSeedingStrategyDto::LevelSets => CenterManifoldSeedingStrategy::LevelSets,
            CenterManifoldSeedingStrategyDto::Radial => CenterManifoldSeedingStrategy::Radial,
            CenterManifoldSeedingStrategyDto::Random { seed } => {
                CenterManifoldSeedingStrategy::Random { seed }
            }
        }
    }
}

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpCenterManifoldRequest`].
///
/// Builds the reduced center-manifold normal form to the requested polynomial
/// `degree` at a libration point, then lifts the plane origin at the target
/// `energy` to produce a single synodic seed state. All structural bounds
/// (energy solvability, degree feasibility) are enforced inside the core
/// service.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpCenterManifoldDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Normal-form polynomial truncation degree.
    pub degree: usize,
    /// Target reduced energy (h0) at which to lift the seed.
    pub energy: f64,
    /// Poincare-section reduced coordinate.
    #[serde(default = "default_section_coord")]
    pub section_coord: CenterSectionCoordDto,
}

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpCenterManifoldMapRequest`].
///
/// Runs the center-manifold Poincare return map from a seeded plane at the
/// target `energy`. `seeding_strategy`, `n_seeds`, and `iterations` are optional
/// overrides; omitting them uses the core defaults.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpCenterManifoldMapDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Normal-form polynomial truncation degree.
    pub degree: usize,
    /// Target reduced energy (h0) for the map.
    pub energy: f64,
    /// Poincare-section reduced coordinate.
    #[serde(default = "default_section_coord")]
    pub section_coord: CenterSectionCoordDto,
    /// Optional seeding-strategy override.
    #[serde(default)]
    pub seeding_strategy: Option<CenterManifoldSeedingStrategyDto>,
    /// Optional seed count override.
    #[serde(default)]
    pub n_seeds: Option<usize>,
    /// Optional map-iteration count override.
    #[serde(default)]
    pub iterations: Option<usize>,
}

/// Mirror of [`native_core::dynamics::cr3bp::service::Cr3bpCenterManifoldLiftRequest`].
///
/// Lifts a single 2-D plane `point` on the Poincare section to a full synodic
/// state at the target `energy`, solving the energy constraint for the missing
/// reduced coordinate.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cr3bpCenterManifoldLiftDto {
    /// The CR3BP system.
    pub system: Cr3bpSystemDto,
    /// Libration point index (1..=5).
    pub libration_point: usize,
    /// Normal-form polynomial truncation degree.
    pub degree: usize,
    /// Target reduced energy (h0) at which to lift the point.
    pub energy: f64,
    /// Poincare-section reduced coordinate.
    #[serde(default = "default_section_coord")]
    pub section_coord: CenterSectionCoordDto,
    /// 2-D plane point `[a0, a1]` on the section to lift.
    pub point: [f64; 2],
}
