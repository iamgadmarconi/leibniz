//! [`AccessConstraint`] trait and built-in constraint implementations.
//!
//! Each constraint defines a continuous switching function `g()` following
//! Orekit's `EventDetector.g()` convention:
//!
//! - `g < 0` : constraint satisfied (access)
//! - `g > 0` : constraint violated (no access)
//! - `g = 0` : access boundary (refined by root-finding)
//!
//! The continuity requirement ensures reliable root detection via Brent's method.

use crate::{
    analysis::{
        access::StateProvider,
        coverage::{
            scan,
            sensor::{FovGeometry, IlluminationRequirement, PointingMode, SensorSpec},
            station::{GroundStationSpec, StationGeometry, compute_elevation},
        },
    },
    environment::frames::{
        Frame, FrameTransformService, frame::FrameAxes, orientation::j2000_to_axes_rotation,
        rsw_basis_from_rv,
    },
    math::numerics::math::{dot3, mul_mat3_vec3, norm3, sub3, transpose3},
    mission::scenario::BodyId,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Trait
// ---------------------------------------------------------------------------

/// A switching function for access detection.
///
/// `g < 0`: constraint satisfied (access).
/// `g > 0`: constraint violated (no access).
/// `g = 0`: access boundary (refined by Brent's method).
///
/// Follows Orekit's `EventDetector.g()` pattern.
///
/// Implementations must never panic. If a backing data source fails,
/// return `f64::INFINITY` (fail-safe: constraint maximally violated, no access).
pub trait AccessConstraint: Send + Sync {
    /// Evaluate the switching function.
    ///
    /// `observer` and `target` are `[x, y, z, vx, vy, vz]` state vectors
    /// in J2000 equatorial coordinates (km, km/s).
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64;

    /// Human-readable name for reporting.
    fn name(&self) -> &str;
}

// ---------------------------------------------------------------------------
// CompositeConstraint
// ---------------------------------------------------------------------------

/// Boolean composition mode for [`CompositeConstraint`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompositeMode {
    /// All children must be satisfied: `g = max(g_i)`.
    And,
    /// Any child may be satisfied: `g = min(g_i)`.
    Or,
    /// Negate a single child: `g = -g_child`.
    Not,
}

/// Composes child constraints using boolean logic on continuous switching functions.
///
/// Follows Orekit's `BooleanDetector` pattern: using `min`/`max` of continuous
/// switching functions preserves root-finding convergence (constructive solid
/// geometry on implicit functions).
///
/// - **AND**: `max(g_i)` — positive only when ALL children are positive (violated).
/// - **OR**: `min(g_i)` — negative when ANY child is negative (satisfied).
/// - **NOT**: `-g` of single child.
pub struct CompositeConstraint {
    children: Vec<Box<dyn AccessConstraint>>,
    mode: CompositeMode,
}

impl CompositeConstraint {
    /// Create an AND composite: all children must be satisfied.
    ///
    /// Requires at least 2 children.
    pub fn and(children: Vec<Box<dyn AccessConstraint>>) -> LeibnizResult<Self> {
        if children.len() < 2 {
            return Err(LeibnizError::validation(
                "CompositeConstraint::and requires at least 2 children",
            ));
        }
        Ok(Self {
            children,
            mode: CompositeMode::And,
        })
    }

    /// Create an OR composite: any child may be satisfied.
    ///
    /// Requires at least 2 children.
    pub fn or(children: Vec<Box<dyn AccessConstraint>>) -> LeibnizResult<Self> {
        if children.len() < 2 {
            return Err(LeibnizError::validation(
                "CompositeConstraint::or requires at least 2 children",
            ));
        }
        Ok(Self {
            children,
            mode: CompositeMode::Or,
        })
    }

    /// Create a NOT composite: negate a single child.
    pub fn not(child: Box<dyn AccessConstraint>) -> Self {
        Self {
            children: vec![child],
            mode: CompositeMode::Not,
        }
    }
}

impl AccessConstraint for CompositeConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        match self.mode {
            CompositeMode::And => {
                // max(g_i): positive (violated) when ANY child is positive
                self.children
                    .iter()
                    .map(|c| c.g(epoch_et, observer, target, ctx))
                    .fold(f64::NEG_INFINITY, f64::max)
            }
            CompositeMode::Or => {
                // min(g_i): negative (satisfied) when ANY child is negative
                self.children
                    .iter()
                    .map(|c| c.g(epoch_et, observer, target, ctx))
                    .fold(f64::INFINITY, f64::min)
            }
            CompositeMode::Not => {
                // Negate the single child
                -self.children[0].g(epoch_et, observer, target, ctx)
            }
        }
    }

    fn name(&self) -> &str {
        match self.mode {
            CompositeMode::And => "composite(AND)",
            CompositeMode::Or => "composite(OR)",
            CompositeMode::Not => "composite(NOT)",
        }
    }
}

// ---------------------------------------------------------------------------
// ElevationConstraint
// ---------------------------------------------------------------------------

/// Elevation above local horizon at a ground station.
///
/// Frame strategy (Orekit/GMAT/nyx pattern): transform spacecraft J2000 position
/// to body-fixed (ECEF), compute relative to precomputed station constants.
///
/// Precomputed at construction (constant, independent of epoch):
///   - [`StationGeometry`]: station ECEF plus the lat/lon trig constants that
///     define the ENU rotation
///   - `body_axes`: `FrameAxes::BodyFixed` — resolved once, not per-call
///
/// Per-epoch (uses frame infrastructure, not raw SPICE):
///   - J2000 to body-fixed via [`j2000_to_axes_rotation`]
///   - Transform spacecraft (observer) position to ECEF
///   - Feed the spacecraft ECEF into the shared [`compute_elevation`] helper,
///     which subtracts the station ECEF, rotates the range into `[E, N, U]`,
///     and returns `elevation = atan2(U, sqrt(E^2 + N^2))`
///
/// The `observer` parameter is the spacecraft; the station position is baked
/// into the precomputed [`StationGeometry`] at construction.
///
/// The ENU rotation and elevation formula are shared with
/// [`compute_elevation`] in `coverage::station`, so the elevation-series output
/// and this switching function cannot drift apart.
///
/// `g = min_elevation - elevation` (negative = above threshold = access).
pub struct ElevationConstraint {
    min_elevation_rad: f64,
    body_axes: FrameAxes,
    geometry: StationGeometry,
}

impl ElevationConstraint {
    /// Create an elevation constraint from a ground station specification.
    ///
    /// Precomputes the station ECEF position, ENU trig constants, and
    /// body-fixed frame axes from the geodetic coordinates in `station`.
    pub fn new(station: &GroundStationSpec) -> Self {
        Self {
            min_elevation_rad: station.min_elevation_rad,
            body_axes: FrameAxes::BodyFixed(station.body_name.clone()),
            geometry: StationGeometry::from_spec(station, station.body_radius_km),
        }
    }
}

impl AccessConstraint for ElevationConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], _target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        let transform = match j2000_to_axes_rotation(&self.body_axes, epoch_et, ctx, None) {
            Ok(t) => t,
            Err(_) => return f64::INFINITY,
        };

        let sc_j2000 = [observer[0], observer[1], observer[2]];
        let sc_ecef = mul_mat3_vec3(transform.rotation, sc_j2000);

        // Reuse the shared ENU/elevation geometry so this switching function and
        // the elevation-series output stay byte-for-byte consistent.
        let elevation = compute_elevation(sc_ecef, &self.geometry);

        self.min_elevation_rad - elevation
    }

    fn name(&self) -> &str {
        "elevation"
    }
}

// ---------------------------------------------------------------------------
// LineOfSightConstraint
// ---------------------------------------------------------------------------

/// Line of sight not blocked by an occulting body.
///
/// Uses [`FrameTransformService`] to compute the full transform (origin shift +
/// rotation) from the input frame to body-fixed. In body-fixed coordinates the
/// body center is at the origin, so the minimum distance from the origin to the
/// observer–target line segment determines occultation.
///
/// This handles heliocentric and multi-body scenarios where the body center is
/// not at the coordinate origin of the input states.
///
/// `g = (body_radius + skimming_altitude) - min_distance_along_LOS`
/// (negative = clear line of sight = access).
pub struct LineOfSightConstraint {
    source_frame: Frame,
    body_frame: Frame,
    body_radius_km: f64,
    skimming_altitude_km: f64,
}

impl LineOfSightConstraint {
    /// Create a line-of-sight constraint for the given occulting body.
    ///
    /// Assumes input states are in body-centered J2000 (the common case for
    /// LEO/GEO scenarios). Use [`with_source_frame`](Self::with_source_frame)
    /// for heliocentric or multi-body setups.
    pub fn new(body_name: impl Into<String>, body_radius_km: f64) -> Self {
        let name = body_name.into();
        Self {
            source_frame: Frame::body_j2000(&name),
            body_frame: Frame::body_fixed(&name),
            body_radius_km,
            skimming_altitude_km: 0.0,
        }
    }

    /// Override the source frame for the input states.
    ///
    /// Use this when the observer/target states are not body-centered J2000
    /// (e.g., `Frame::sun_j2000()` for heliocentric trajectories).
    pub fn with_source_frame(mut self, frame: Frame) -> Self {
        self.source_frame = frame;
        self
    }

    /// Set a minimum skimming altitude above the body surface.
    ///
    /// The line of sight is considered blocked if it passes within
    /// `body_radius + skimming_altitude` of the body center.
    pub fn with_skimming_altitude(mut self, alt_km: f64) -> Self {
        self.skimming_altitude_km = alt_km;
        self
    }
}

impl AccessConstraint for LineOfSightConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        let svc = FrameTransformService::new(ctx);
        let xf = match svc.compute(&self.source_frame, &self.body_frame, epoch_et, None) {
            Ok(t) => t,
            Err(_) => return f64::INFINITY,
        };

        // Apply full transform (translation + rotation) to body-fixed.
        // In body-fixed, the body center is at the origin.
        let obs_bf = xf.apply(observer);
        let tgt_bf = xf.apply(target);

        let a = [obs_bf[0], obs_bf[1], obs_bf[2]];
        let b = [tgt_bf[0], tgt_bf[1], tgt_bf[2]];

        // Minimum distance from the origin (body center) to the line segment A → B.
        let ab = sub3(b, a);
        let ab_sq = dot3(ab, ab);

        let min_dist = if ab_sq < 1e-30 {
            norm3(a)
        } else {
            let t = (-dot3(a, ab) / ab_sq).clamp(0.0, 1.0);
            let closest = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
            norm3(closest)
        };

        (self.body_radius_km + self.skimming_altitude_km) - min_dist
    }

    fn name(&self) -> &str {
        "line_of_sight"
    }
}

// ---------------------------------------------------------------------------
// OcclusionConstraint
// ---------------------------------------------------------------------------

/// Line of sight not blocked by any of several occulting bodies.
///
/// Unlike [`LineOfSightConstraint`] (single body, built from explicit radius),
/// this constraint takes a list of body keys and resolves each body's radius
/// from the [`BodyRegistry`] in the context at evaluation time. This is the
/// typical entry point for inter-satellite access: pass every scenario body
/// and let each one be checked as a potential occluder.
///
/// The resulting switching function is `max(g_i)` across all configured
/// occluders — so it is satisfied (negative) only when *every* occluder is
/// clear, and violated (positive) as soon as *any* occluder blocks the line
/// of sight. This mirrors [`CompositeConstraint::and`] of per-body line-of-sight
/// checks but avoids per-body allocation and reuses a single transform service.
///
/// Each occluder's geometric test is identical to [`LineOfSightConstraint`]:
/// transform observer and target to that body's body-fixed frame (where the
/// body is at the origin) and compute the minimum distance from the origin to
/// the observer-target segment. If that distance is less than the body's
/// radius (plus an optional skimming altitude), the line of sight is blocked.
pub struct OcclusionConstraint {
    occluders: Vec<OcclusionBody>,
    /// Source frame for the input observer/target states. Defaults to
    /// `Frame::j2000_earth_centered()` — override via
    /// [`with_source_frame`](Self::with_source_frame) for multi-body scenarios.
    source_frame: Frame,
    skimming_altitude_km: f64,
}

struct OcclusionBody {
    body_key: String,
    body_frame: Frame,
    radius_km: f64,
}

impl OcclusionConstraint {
    /// Create an occlusion constraint from a list of body keys.
    ///
    /// Body radii are resolved from the registry's default solar system at
    /// construction time. Returns a validation error if any body key is
    /// unknown.
    pub fn new(bodies: &[BodyId]) -> LeibnizResult<Self> {
        let registry = crate::environment::bodies::global_body_registry();
        let occluders: Vec<OcclusionBody> = bodies
            .iter()
            .map(|body_id| {
                let body = registry.get(body_id.as_str()).ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "OcclusionConstraint: body '{}' not found in registry",
                        body_id.as_str()
                    ))
                })?;
                Ok::<_, LeibnizError>(OcclusionBody {
                    body_key: body.key.clone(),
                    body_frame: Frame::body_fixed(&body.key),
                    radius_km: body.radius_km,
                })
            })
            .collect::<LeibnizResult<Vec<_>>>()?;

        Ok(Self {
            occluders,
            source_frame: Frame::body_j2000("earth"),
            skimming_altitude_km: 0.0,
        })
    }

    /// Override the source frame for the input observer/target states.
    ///
    /// Use this when the states are not body-centered J2000 around Earth
    /// (e.g., heliocentric or centered on a different scenario body).
    pub fn with_source_frame(mut self, frame: Frame) -> Self {
        self.source_frame = frame;
        self
    }

    /// Set a minimum skimming altitude above the body surface for all occluders.
    ///
    /// A line of sight is considered blocked if it passes within
    /// `body_radius + skimming_altitude` of the body center.
    pub fn with_skimming_altitude(mut self, alt_km: f64) -> Self {
        self.skimming_altitude_km = alt_km;
        self
    }

    /// Number of configured occluders.
    pub fn len(&self) -> usize {
        self.occluders.len()
    }

    /// True when no occluders are configured.
    pub fn is_empty(&self) -> bool {
        self.occluders.is_empty()
    }

    /// Keys of the configured occluder bodies, in construction order.
    pub fn body_keys(&self) -> Vec<&str> {
        self.occluders.iter().map(|b| b.body_key.as_str()).collect()
    }
}

impl AccessConstraint for OcclusionConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        if self.occluders.is_empty() {
            // No occluders configured: geometry alone, never blocked.
            return f64::NEG_INFINITY;
        }

        let svc = FrameTransformService::new(ctx);
        let mut worst = f64::NEG_INFINITY;
        for body in &self.occluders {
            let xf = match svc.compute(&self.source_frame, &body.body_frame, epoch_et, None) {
                Ok(t) => t,
                Err(_) => return f64::INFINITY,
            };

            let obs_bf = xf.apply(observer);
            let tgt_bf = xf.apply(target);

            let a = [obs_bf[0], obs_bf[1], obs_bf[2]];
            let b = [tgt_bf[0], tgt_bf[1], tgt_bf[2]];

            let ab = sub3(b, a);
            let ab_sq = dot3(ab, ab);

            let min_dist = if ab_sq < 1e-30 {
                norm3(a)
            } else {
                let t = (-dot3(a, ab) / ab_sq).clamp(0.0, 1.0);
                let closest = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
                norm3(closest)
            };

            let g_body = (body.radius_km + self.skimming_altitude_km) - min_dist;
            // AND across occluders: max(g_i). Any g_body > 0 means blocked.
            if g_body > worst {
                worst = g_body;
            }
        }
        worst
    }

    fn name(&self) -> &str {
        "occlusion"
    }
}

// ---------------------------------------------------------------------------
// FovConstraint
// ---------------------------------------------------------------------------

/// Target must be inside observer's sensor field of view.
///
/// Computes LVLH basis from observer state, applies pointing mode rotation,
/// transforms target direction to sensor frame, checks FOV angular offset.
///
/// `g = angular_offset - fov_boundary` (negative = inside FOV = access).
pub struct FovConstraint {
    fov: FovGeometry,
    pointing: PointingMode,
}

impl FovConstraint {
    /// Create a FOV constraint with the given geometry and pointing mode.
    pub fn new(fov: FovGeometry, pointing: PointingMode) -> Self {
        Self { fov, pointing }
    }

    /// Create a FOV constraint from a sensor specification.
    pub fn from_sensor(sensor: &SensorSpec) -> Self {
        Self {
            fov: sensor.fov,
            pointing: sensor.pointing,
        }
    }
}

impl AccessConstraint for FovConstraint {
    fn g(&self, _epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], _ctx: &Context<'_>) -> f64 {
        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];
        let dir_j2000 = sub3(tgt_pos, obs_pos);

        let d = norm3(dir_j2000);
        if d < 1e-15 {
            return f64::INFINITY;
        }

        // RSW basis: rows are [r_hat, s_hat, w_hat] in J2000.
        // This matrix maps J2000 -> LVLH (R, S, W).
        let obs_r = [observer[0], observer[1], observer[2]];
        let obs_v = [observer[3], observer[4], observer[5]];
        let rsw_mat = rsw_basis_from_rv(obs_r, obs_v);

        // Transform target direction to LVLH
        let dir_lvlh = mul_mat3_vec3(rsw_mat, dir_j2000);

        // PointingMode::rotation_matrix maps sensor -> LVLH.
        // We need LVLH -> sensor, so use the transpose.
        let pointing_rot = self.pointing.rotation_matrix();
        let dir_sensor = mul_mat3_vec3(transpose3(pointing_rot), dir_lvlh);

        // Canonical FOV membership shared with the footprint-scan engine.
        scan::fov_boundary_offset(dir_sensor, self.fov)
    }

    fn name(&self) -> &str {
        "fov"
    }
}

// ---------------------------------------------------------------------------
// SurfaceHorizonConstraint
// ---------------------------------------------------------------------------

/// Target surface point must be above the local horizon from the observer.
///
/// This is the coverage-grid counterpart to a ground-station elevation mask.
/// The target provider supplies a body-centered surface point in the same
/// inertial axes as the observer.  A point is visible when the observer lies in
/// the outward half-space defined by the target's local surface normal.
///
/// `g = -sin(elevation)` (negative = observer above the target horizon).
#[derive(Debug, Clone, Copy, Default)]
pub struct SurfaceHorizonConstraint;

impl SurfaceHorizonConstraint {
    /// Create a surface-horizon constraint.
    ///
    /// The constraint is stateless: it derives visibility purely from the
    /// observer and target geometry supplied to [`AccessConstraint::g`], so no
    /// configuration is required.
    pub const fn new() -> Self {
        Self
    }
}

impl AccessConstraint for SurfaceHorizonConstraint {
    fn g(&self, _epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], _ctx: &Context<'_>) -> f64 {
        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];
        let tgt_norm = norm3(tgt_pos);
        let look_from_target = sub3(obs_pos, tgt_pos);
        let range = norm3(look_from_target);

        if tgt_norm < 1e-15 || range < 1e-15 {
            return f64::INFINITY;
        }

        let sin_elevation = dot3(tgt_pos, look_from_target) / (tgt_norm * range);
        -sin_elevation
    }

    fn name(&self) -> &str {
        "surface_horizon"
    }
}

// Compile-time Send + Sync assertions (always checked, not just during tests).
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<RangeConstraint>();
    assert_send_sync::<AngularSeparationConstraint>();
    assert_send_sync::<CompositeConstraint>();
    assert_send_sync::<ElevationConstraint>();
    assert_send_sync::<LineOfSightConstraint>();
    assert_send_sync::<OcclusionConstraint>();
    assert_send_sync::<FovConstraint>();
    assert_send_sync::<SurfaceHorizonConstraint>();
    assert_send_sync::<IlluminationConstraint>();
};

// ---------------------------------------------------------------------------
// RangeConstraint
// ---------------------------------------------------------------------------

/// Constraint on the Euclidean distance between observer and target.
///
/// Frame-independent: works on position vectors in any common frame.
///
/// `g = distance - max_km` (negative when within range = access).
pub struct RangeConstraint {
    max_km: f64,
}

impl RangeConstraint {
    /// Create a range constraint with the given maximum distance in kilometers.
    pub fn new(max_km: f64) -> Self {
        Self { max_km }
    }
}

impl AccessConstraint for RangeConstraint {
    fn g(&self, _epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], _ctx: &Context<'_>) -> f64 {
        let rel = sub3(
            [target[0], target[1], target[2]],
            [observer[0], observer[1], observer[2]],
        );
        norm3(rel) - self.max_km
    }

    fn name(&self) -> &str {
        "range"
    }
}

// ---------------------------------------------------------------------------
// AngularSeparationConstraint
// ---------------------------------------------------------------------------

/// Constraint on the angular separation between the target and a third body
/// as seen from the observer.
///
/// Typically used for solar exclusion zones: e.g. "target must be at least 15
/// degrees away from the Sun as seen from the observer."
///
/// Frame-independent: angular separation is invariant under rotation.
///
/// `g = min_separation - angle` (negative when separation exceeds minimum = access).
pub struct AngularSeparationConstraint {
    body_provider: Box<dyn StateProvider>,
    min_separation_rad: f64,
}

impl AngularSeparationConstraint {
    /// Create an angular separation constraint.
    ///
    /// - `body_provider`: provides the J2000 position of the exclusion body (e.g. the Sun).
    /// - `min_separation_rad`: minimum required angular separation in radians.
    pub fn new(body_provider: Box<dyn StateProvider>, min_separation_rad: f64) -> Self {
        Self {
            body_provider,
            min_separation_rad,
        }
    }
}

impl AccessConstraint for AngularSeparationConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        // Get the third body's position; on failure, return INFINITY (fail-safe: no access).
        let body_pos = match self.body_provider.position_at(epoch_et, ctx) {
            Ok(p) => p,
            Err(_) => return f64::INFINITY,
        };

        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];

        // Direction vectors from observer to target and from observer to body
        let to_target = sub3(tgt_pos, obs_pos);
        let to_body = sub3(body_pos, obs_pos);

        let norm_target = norm3(to_target);
        let norm_body = norm3(to_body);

        // Guard against zero-length direction vectors
        if norm_target < 1e-15 || norm_body < 1e-15 {
            return f64::INFINITY;
        }

        // cos(angle) = (to_target . to_body) / (|to_target| * |to_body|)
        let cos_angle = (dot3(to_target, to_body) / (norm_target * norm_body)).clamp(-1.0, 1.0);
        let angle = cos_angle.acos();

        // g < 0 when angle > min_separation (sufficient separation = access)
        self.min_separation_rad - angle
    }

    fn name(&self) -> &str {
        "angular_separation"
    }
}

// ---------------------------------------------------------------------------
// IlluminationConstraint
// ---------------------------------------------------------------------------

/// Solar illumination requirement at a surface target.
///
/// The target is assumed to be a point on the central body's surface with the
/// body center at the coordinate origin (the coverage-grid convention). The
/// target is sunlit when the Sun is above its local horizon, i.e. when the
/// solar elevation `asin(t̂ · ŝ)` is positive, where `t̂` is the outward
/// surface normal and `ŝ` the unit direction from the target to the Sun.
///
/// - [`IlluminationRequirement::Sunlit`]: `g = -sin(solar_elevation)`
/// - [`IlluminationRequirement::Dark`]: `g = sin(solar_elevation)`
/// - [`IlluminationRequirement::Any`]: `g = -∞` (never constrains)
///
/// `g = 0` on the terminator, so the switching function stays continuous for
/// Brent refinement. On Sun-provider failure the constraint fails safe to
/// `+∞` (no access), matching the other ephemeris-backed constraints.
pub struct IlluminationConstraint {
    requirement: IlluminationRequirement,
    sun_provider: Box<dyn StateProvider>,
}

impl IlluminationConstraint {
    /// Create an illumination constraint.
    ///
    /// - `requirement`: sunlit/dark requirement to enforce.
    /// - `sun_provider`: J2000 position of the Sun relative to the same origin
    ///   as the observer/target states (the central body's center).
    pub fn new(requirement: IlluminationRequirement, sun_provider: Box<dyn StateProvider>) -> Self {
        Self {
            requirement,
            sun_provider,
        }
    }
}

impl AccessConstraint for IlluminationConstraint {
    fn g(&self, epoch_et: f64, _observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        if self.requirement == IlluminationRequirement::Any {
            return f64::NEG_INFINITY;
        }

        let sun_pos = match self.sun_provider.position_at(epoch_et, ctx) {
            Ok(p) => p,
            Err(_) => return f64::INFINITY,
        };

        let tgt_pos = [target[0], target[1], target[2]];
        let tgt_norm = norm3(tgt_pos);
        let to_sun = sub3(sun_pos, tgt_pos);
        let sun_range = norm3(to_sun);

        if tgt_norm < 1e-15 || sun_range < 1e-15 {
            return f64::INFINITY;
        }

        let sin_solar_elevation = dot3(tgt_pos, to_sun) / (tgt_norm * sun_range);
        match self.requirement {
            IlluminationRequirement::Sunlit => -sin_solar_elevation,
            IlluminationRequirement::Dark => sin_solar_elevation,
            IlluminationRequirement::Any => f64::NEG_INFINITY,
        }
    }

    fn name(&self) -> &str {
        "illumination"
    }
}

// ---------------------------------------------------------------------------
// Sensor observation constraints
// ---------------------------------------------------------------------------

/// J2000 state of the Sun relative to a named registry body.
///
/// Feeds the Sun's position into solar-exclusion and illumination constraints
/// when observer/target states are centered on `observer_body` (the coverage
/// reference body). Fails with a validation error when either body is missing
/// from the registry; callers ([`AngularSeparationConstraint`],
/// [`IlluminationConstraint`]) treat that as "no access" (fail-safe).
struct SunStateProvider {
    observer_body: String,
}

impl StateProvider for SunStateProvider {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let bodies = ctx.bodies();
        let sun = bodies
            .get("sun")
            .ok_or_else(|| LeibnizError::validation("sun not found in body registry"))?;
        let observer = bodies.get(&self.observer_body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "body '{}' not found in body registry",
                self.observer_body
            ))
        })?;
        sun.state_at(epoch_et, observer, "J2000", ctx)
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

/// Build the access constraints implied by a sensor's
/// [`ObservationConstraints`](crate::analysis::coverage::sensor::ObservationConstraints).
///
/// This is the coverage/access boundary where the sensor's observation
/// filters become part of the constraint chain:
///
/// - `max_range_km` → [`RangeConstraint`]
/// - `min_solar_exclusion_rad` → [`AngularSeparationConstraint`] against the
///   Sun (as seen from the observer, relative to `body_name`)
/// - `illumination` (non-`Any`) → [`IlluminationConstraint`]
///
/// `body_name` is the central body the observer/target states are centered
/// on (the coverage reference body); it anchors the Sun ephemeris lookups.
/// Returns an empty vector when the sensor carries no observation constraints.
pub fn sensor_observation_constraints(
    sensor: &SensorSpec,
    body_name: &str,
) -> Vec<Box<dyn AccessConstraint>> {
    let mut chain: Vec<Box<dyn AccessConstraint>> = Vec::new();
    if let Some(max_range_km) = sensor.constraints.max_range_km {
        chain.push(Box::new(RangeConstraint::new(max_range_km)));
    }
    if let Some(min_solar_exclusion_rad) = sensor.constraints.min_solar_exclusion_rad {
        chain.push(Box::new(AngularSeparationConstraint::new(
            Box::new(SunStateProvider {
                observer_body: body_name.to_string(),
            }),
            min_solar_exclusion_rad,
        )));
    }
    if sensor.constraints.illumination != IlluminationRequirement::Any {
        chain.push(Box::new(IlluminationConstraint::new(
            sensor.constraints.illumination,
            Box::new(SunStateProvider {
                observer_body: body_name.to_string(),
            }),
        )));
    }
    chain
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::context::Context,
    };

    /// Stub SPICE backend for tests that don't exercise ephemeris queries.
    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            unimplemented!()
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            unimplemented!()
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    fn test_ctx() -> (NullSpice, BodyRegistry) {
        (NullSpice, BodyRegistry::new())
    }

    // -----------------------------------------------------------------------
    // Mock StateProvider for testing
    // -----------------------------------------------------------------------

    /// A test-only [`StateProvider`] that returns a fixed state at any epoch.
    struct FixedStateProvider {
        state: [f64; 6],
    }

    impl FixedStateProvider {
        fn new(pos: [f64; 3]) -> Self {
            Self {
                state: [pos[0], pos[1], pos[2], 0.0, 0.0, 0.0],
            }
        }
    }

    impl StateProvider for FixedStateProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A test-only [`StateProvider`] that always returns an error.
    struct FailingStateProvider;

    impl StateProvider for FailingStateProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime("provider failed"))
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A simple test constraint that returns a fixed g value.
    struct FixedConstraint {
        value: f64,
        label: &'static str,
    }

    impl FixedConstraint {
        fn new(value: f64, label: &'static str) -> Self {
            Self { value, label }
        }
    }

    impl AccessConstraint for FixedConstraint {
        fn g(
            &self,
            _epoch_et: f64,
            _observer: &[f64; 6],
            _target: &[f64; 6],
            _ctx: &Context<'_>,
        ) -> f64 {
            self.value
        }

        fn name(&self) -> &str {
            self.label
        }
    }

    // -----------------------------------------------------------------------
    // RangeConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn range_negative_when_within() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0);
        // Observer at origin, target at 500 km along x
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(g < 0.0, "g should be negative when within range, got {g}");
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_positive_when_beyond() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0);
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(g > 0.0, "g should be positive when beyond range, got {g}");
        assert!((g - 500.0).abs() < 1e-10);
    }

    #[test]
    fn range_zero_at_boundary() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0);
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(g.abs() < 1e-10, "g should be zero at boundary, got {g}");
    }

    #[test]
    fn range_3d_distance() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0);
        let obs = [100.0, 200.0, 300.0, 0.0, 0.0, 0.0];
        let tgt = [400.0, 600.0, 300.0, 0.0, 0.0, 0.0];
        // distance = sqrt(300^2 + 400^2) = 500
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_name() {
        let c = RangeConstraint::new(1000.0);
        assert_eq!(c.name(), "range");
    }

    // -----------------------------------------------------------------------
    // AngularSeparationConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn angular_separation_negative_when_sufficient() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target along +x, body along +y => 90 deg separation
        let body = FixedStateProvider::new([0.0, 1e6, 0.0]);
        let c = AngularSeparationConstraint::new(
            Box::new(body),
            30.0_f64.to_radians(), // require 30 deg
        );
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // angle = 90 deg, min = 30 deg => g = 30 - 90 = -60 deg (in radians)
        assert!(
            g < 0.0,
            "g should be negative when separation exceeds minimum, got {g}"
        );
        let expected = 30.0_f64.to_radians() - std::f64::consts::FRAC_PI_2;
        assert!((g - expected).abs() < 1e-10);
    }

    #[test]
    fn angular_separation_positive_when_insufficient() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target along +x, body along +x => 0 deg separation
        let body = FixedStateProvider::new([1e6, 0.0, 0.0]);
        let c = AngularSeparationConstraint::new(
            Box::new(body),
            30.0_f64.to_radians(), // require 30 deg
        );
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // angle = 0 deg, min = 30 deg => g = 30 - 0 > 0
        assert!(
            g > 0.0,
            "g should be positive when separation is insufficient, got {g}"
        );
        let expected = 30.0_f64.to_radians();
        assert!((g - expected).abs() < 1e-10);
    }

    #[test]
    fn angular_separation_fail_safe_on_provider_error() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c =
            AngularSeparationConstraint::new(Box::new(FailingStateProvider), 30.0_f64.to_radians());
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g == f64::INFINITY,
            "g should be INFINITY on provider failure, got {g}"
        );
    }

    #[test]
    fn angular_separation_name() {
        let body = FixedStateProvider::new([0.0, 0.0, 0.0]);
        let c = AngularSeparationConstraint::new(Box::new(body), 0.0);
        assert_eq!(c.name(), "angular_separation");
    }

    // -----------------------------------------------------------------------
    // CompositeConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn composite_and_both_satisfied() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Both children return negative g => AND is satisfied
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(-3.0, "b")),
        ];
        let c = CompositeConstraint::and(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // max(-5, -3) = -3
        assert!(
            (g - (-3.0)).abs() < 1e-10,
            "AND both satisfied: g = max(-5, -3) = -3, got {g}"
        );
        assert!(g < 0.0);
    }

    #[test]
    fn composite_and_one_violated() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // One child positive => AND is violated
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(2.0, "b")),
        ];
        let c = CompositeConstraint::and(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // max(-5, 2) = 2
        assert!(
            (g - 2.0).abs() < 1e-10,
            "AND one violated: g = max(-5, 2) = 2, got {g}"
        );
        assert!(g > 0.0);
    }

    #[test]
    fn composite_or_one_satisfied() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // One child negative => OR is satisfied
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(2.0, "b")),
        ];
        let c = CompositeConstraint::or(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // min(-5, 2) = -5
        assert!(
            (g - (-5.0)).abs() < 1e-10,
            "OR one satisfied: g = min(-5, 2) = -5, got {g}"
        );
        assert!(g < 0.0);
    }

    #[test]
    fn composite_or_none_satisfied() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Both children positive => OR is violated
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(3.0, "a")),
            Box::new(FixedConstraint::new(7.0, "b")),
        ];
        let c = CompositeConstraint::or(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        // min(3, 7) = 3
        assert!(
            (g - 3.0).abs() < 1e-10,
            "OR none satisfied: g = min(3, 7) = 3, got {g}"
        );
        assert!(g > 0.0);
    }

    #[test]
    fn composite_not_negates() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = CompositeConstraint::not(Box::new(FixedConstraint::new(-5.0, "a")));
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            (g - 5.0).abs() < 1e-10,
            "NOT should negate: -(-5) = 5, got {g}"
        );
    }

    #[test]
    fn composite_not_negates_positive() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = CompositeConstraint::not(Box::new(FixedConstraint::new(3.0, "a")));
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            (g - (-3.0)).abs() < 1e-10,
            "NOT should negate: -(3) = -3, got {g}"
        );
    }

    #[test]
    fn composite_and_rejects_fewer_than_two() {
        let children: Vec<Box<dyn AccessConstraint>> =
            vec![Box::new(FixedConstraint::new(-1.0, "a"))];
        let result = CompositeConstraint::and(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_and_rejects_empty() {
        let children: Vec<Box<dyn AccessConstraint>> = vec![];
        let result = CompositeConstraint::and(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_or_rejects_fewer_than_two() {
        let children: Vec<Box<dyn AccessConstraint>> =
            vec![Box::new(FixedConstraint::new(-1.0, "a"))];
        let result = CompositeConstraint::or(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_names() {
        let and = CompositeConstraint::and(vec![
            Box::new(FixedConstraint::new(0.0, "a")),
            Box::new(FixedConstraint::new(0.0, "b")),
        ])
        .unwrap();
        assert_eq!(and.name(), "composite(AND)");

        let or = CompositeConstraint::or(vec![
            Box::new(FixedConstraint::new(0.0, "a")),
            Box::new(FixedConstraint::new(0.0, "b")),
        ])
        .unwrap();
        assert_eq!(or.name(), "composite(OR)");

        let not = CompositeConstraint::not(Box::new(FixedConstraint::new(0.0, "a")));
        assert_eq!(not.name(), "composite(NOT)");
    }

    // -----------------------------------------------------------------------
    // Trait object safety
    // -----------------------------------------------------------------------

    #[test]
    fn trait_is_object_safe() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c: Box<dyn AccessConstraint> = Box::new(RangeConstraint::new(1000.0));
        let obs = [0.0; 6];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(g < 0.0);
    }

    // -----------------------------------------------------------------------
    // ElevationConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn elevation_precomputes_ecef_at_equator_zero_lon() {
        use crate::analysis::coverage::station::GroundStationSpec;
        let station = GroundStationSpec::new("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station);
        // Station at equator, lon=0 => ECEF should be [R, 0, 0]
        let r = station.body_radius_km;
        assert!((c.geometry.ecef[0] - r).abs() < 1e-10);
        assert!(c.geometry.ecef[1].abs() < 1e-10);
        assert!(c.geometry.ecef[2].abs() < 1e-10);
    }

    #[test]
    fn elevation_precomputes_enu_dcm_at_equator_zero_lon() {
        use crate::analysis::coverage::station::{GroundStationSpec, ecef_to_enu};
        let station = GroundStationSpec::new("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station);
        // At lat=0, lon=0 the ENU rotation maps ECEF axes as:
        //   East  = +Y, North = +Z, Up = +X
        // so applying it to the ECEF basis vectors verifies the shared DCM.
        let tol = 1e-12;
        let enu_from_x = ecef_to_enu([1.0, 0.0, 0.0], &c.geometry);
        let enu_from_y = ecef_to_enu([0.0, 1.0, 0.0], &c.geometry);
        let enu_from_z = ecef_to_enu([0.0, 0.0, 1.0], &c.geometry);
        // ECEF +X -> Up (U component)
        assert!(
            enu_from_x[0].abs() < tol
                && enu_from_x[1].abs() < tol
                && (enu_from_x[2] - 1.0).abs() < tol
        );
        // ECEF +Y -> East (E component)
        assert!(
            (enu_from_y[0] - 1.0).abs() < tol
                && enu_from_y[1].abs() < tol
                && enu_from_y[2].abs() < tol
        );
        // ECEF +Z -> North (N component)
        assert!(
            enu_from_z[0].abs() < tol
                && (enu_from_z[1] - 1.0).abs() < tol
                && enu_from_z[2].abs() < tol
        );
    }

    #[test]
    fn elevation_stores_body_fixed_axes() {
        use crate::{
            analysis::coverage::station::GroundStationSpec, environment::frames::frame::FrameAxes,
        };
        let station = GroundStationSpec::new("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station);
        assert_eq!(c.body_axes, FrameAxes::BodyFixed("earth".to_string()));
    }

    #[test]
    fn elevation_returns_infinity_with_stub_spice() {
        // NullSpice panics on pxform — ElevationConstraint should fail-safe to INFINITY.
        // We use a SPICE stub that returns an error instead of panicking.
        use crate::analysis::coverage::station::GroundStationSpec;
        struct FailSpice;
        impl SpiceBackend for FailSpice {
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn spkezr(
                &self,
                _: &str,
                _: f64,
                _: &str,
                _: &str,
                _: &str,
            ) -> LeibnizResult<[f64; 6]> {
                Err(LeibnizError::runtime("no spice"))
            }
        }
        let spice = FailSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let station = GroundStationSpec::new("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station);
        let obs = [7000.0, 0.0, 0.0, 0.0, 0.0, 0.0]; // spacecraft
        let tgt = [0.0; 6]; // station (unused)
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g == f64::INFINITY,
            "g should be INFINITY without SPICE, got {g}"
        );
    }

    #[test]
    fn elevation_name() {
        use crate::analysis::coverage::station::GroundStationSpec;
        let station = GroundStationSpec::new("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station);
        assert_eq!(c.name(), "elevation");
    }

    // -----------------------------------------------------------------------
    // LineOfSightConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn los_stores_frame_pair() {
        let c = LineOfSightConstraint::new("earth", 6378.0);
        assert_eq!(c.source_frame, Frame::body_j2000("earth"));
        assert_eq!(c.body_frame, Frame::body_fixed("earth"));
    }

    #[test]
    fn los_returns_infinity_with_stub_spice() {
        // Stub SPICE that returns errors — LOS should fail-safe to INFINITY.
        struct FailSpice;
        impl SpiceBackend for FailSpice {
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                Err(LeibnizError::runtime("no spice"))
            }
            fn spkezr(
                &self,
                _: &str,
                _: f64,
                _: &str,
                _: &str,
                _: &str,
            ) -> LeibnizResult<[f64; 6]> {
                Err(LeibnizError::runtime("no spice"))
            }
        }
        let spice = FailSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let c = LineOfSightConstraint::new("earth", 6378.0);
        let obs = [7000.0, 7000.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [-7000.0, 7000.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g == f64::INFINITY,
            "g should be INFINITY without SPICE, got {g}"
        );
    }

    #[test]
    fn los_with_skimming_altitude() {
        let c = LineOfSightConstraint::new("earth", 6378.0).with_skimming_altitude(100.0);
        assert!((c.skimming_altitude_km - 100.0).abs() < 1e-10);
    }

    #[test]
    fn los_with_source_frame_override() {
        let c = LineOfSightConstraint::new("earth", 6378.0).with_source_frame(Frame::sun_j2000());
        assert_eq!(c.source_frame, Frame::sun_j2000());
        assert_eq!(c.body_frame, Frame::body_fixed("earth"));
    }

    #[test]
    fn los_name() {
        let c = LineOfSightConstraint::new("earth", 6378.0);
        assert_eq!(c.name(), "line_of_sight");
    }

    // -----------------------------------------------------------------------
    // FovConstraint tests
    // -----------------------------------------------------------------------

    /// Helper: observer in LEO along +X with velocity along +Y.
    /// LVLH: R-hat=[1,0,0], S-hat=[0,1,0], W-hat=[0,0,1].
    /// Nadir boresight = [-1,0,0] in both LVLH and J2000.
    fn leo_observer() -> [f64; 6] {
        [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]
    }

    #[test]
    fn fov_circular_target_along_boresight_is_inside() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Circular {
            half_angle_rad: 10.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target directly below (along -R = nadir boresight direction)
        let tgt = [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g < 0.0,
            "target along boresight should be inside circular FOV, got g={g}"
        );
    }

    #[test]
    fn fov_circular_target_off_axis_is_outside() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Circular {
            half_angle_rad: 5.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target far off to the side (along +Y from observer, perpendicular to boresight)
        let tgt = [7000.0, 5000.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g > 0.0,
            "target 90 deg off boresight should be outside 5-deg FOV, got g={g}"
        );
    }

    #[test]
    fn fov_circular_target_just_inside_boundary() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let half = 30.0_f64.to_radians();
        let fov = FovGeometry::Circular {
            half_angle_rad: half,
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target at angle slightly less than 30 degrees from nadir.
        // Direction in LVLH: boresight is -R = [-1,0,0].
        // An angle of 25 deg off boresight in the R-S plane means
        // direction ~ [-cos(25deg), sin(25deg), 0] in LVLH.
        // Since LVLH = J2000 for this geometry:
        let angle = 25.0_f64.to_radians();
        let dx = -angle.cos(); // along -R
        let dy = angle.sin(); // along S
        let tgt = [
            obs[0] + dx * 1000.0,
            obs[1] + dy * 1000.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g < 0.0,
            "25-deg offset should be inside 30-deg FOV, got g={g}"
        );
    }

    #[test]
    fn fov_circular_target_just_outside_boundary() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let half = 10.0_f64.to_radians();
        let fov = FovGeometry::Circular {
            half_angle_rad: half,
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // 15 degrees off boresight should be outside 10-deg FOV
        let angle = 15.0_f64.to_radians();
        let dx = -angle.cos();
        let dy = angle.sin();
        let tgt = [
            obs[0] + dx * 1000.0,
            obs[1] + dy * 1000.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g > 0.0,
            "15-deg offset should be outside 10-deg FOV, got g={g}"
        );
    }

    #[test]
    fn fov_rectangular_target_inside_both_axes() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 20.0_f64.to_radians(),
            along_track_rad: 30.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target directly below => both angles are 0 => inside
        let tgt = [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(g < 0.0, "nadir target should be inside rect FOV, got g={g}");
    }

    #[test]
    fn fov_rectangular_inside_cross_outside_along() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 30.0_f64.to_radians(),
            along_track_rad: 5.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target offset along along-track axis (W-hat = +Z in J2000 for this geometry).
        // 10 degrees off nadir in the W direction:
        // dir in LVLH ~ [-cos(10), 0, sin(10)] (but W maps to index 1 in sensor frame)
        // Actually, dir in LVLH: offset in S direction maps to sensor[1] (along-track)
        let angle = 10.0_f64.to_radians();
        let dx = -angle.cos();
        let dy = angle.sin(); // S-axis offset -> sensor index 1 -> along-track
        let tgt = [
            obs[0] + dx * 1000.0,
            obs[1] + dy * 1000.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g > 0.0,
            "10-deg along-track offset should exceed 5-deg along-track FOV, got g={g}"
        );
    }

    #[test]
    fn fov_rectangular_target_behind_sensor() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 30.0_f64.to_radians(),
            along_track_rad: 30.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target above the observer (opposite to nadir boresight = +R direction)
        let tgt = [14000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g == f64::INFINITY,
            "target behind sensor should return INFINITY, got g={g}"
        );
    }

    #[test]
    fn fov_off_nadir_shifts_fov_center() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Nadir pointing: target at 15 deg off nadir should be outside a 10-deg FOV.
        let half = 10.0_f64.to_radians();
        let fov = FovGeometry::Circular {
            half_angle_rad: half,
        };

        let obs = leo_observer();
        // Target 15 degrees off nadir in S direction
        let angle = 15.0_f64.to_radians();
        let dx = -angle.cos();
        let dy = angle.sin();
        let tgt = [
            obs[0] + dx * 1000.0,
            obs[1] + dy * 1000.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];

        // With nadir pointing, should be outside
        let c_nadir = FovConstraint::new(fov, PointingMode::Nadir);
        let g_nadir = c_nadir.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g_nadir > 0.0,
            "should be outside nadir 10-deg FOV, got g={g_nadir}"
        );

        // With negative pitch, boresight shifts toward +S (where the target is).
        // boresight_lvlh = R * [-1,0,0] = [-cos(p), -sin(p), 0].
        // Negative pitch -> -sin(p) > 0 -> boresight gains +S component.
        let c_tilted = FovConstraint::new(
            fov,
            PointingMode::OffNadir {
                roll_rad: 0.0,
                pitch_rad: -15.0_f64.to_radians(),
            },
        );
        let g_tilted = c_tilted.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g_tilted < 0.0,
            "15-deg pitch should bring target into 10-deg FOV, got g={g_tilted}"
        );
    }

    #[test]
    fn fov_from_sensor_extracts_fields() {
        let sensor = SensorSpec::circular("test", 0.3);
        let c = FovConstraint::from_sensor(&sensor);
        assert_eq!(c.name(), "fov");
        match c.fov {
            FovGeometry::Circular { half_angle_rad } => {
                assert!((half_angle_rad - 0.3).abs() < 1e-15);
            }
            _ => panic!("expected circular FOV"),
        }
        assert!(matches!(c.pointing, PointingMode::Nadir));
    }

    #[test]
    fn fov_coincident_positions_returns_infinity() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Circular {
            half_angle_rad: 10.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        let obs = leo_observer();
        // Target at same position as observer
        let tgt = obs;
        let g = c.g(0.0, &obs, &tgt, &ctx);
        assert!(
            g == f64::INFINITY,
            "coincident positions should return INFINITY, got g={g}"
        );
    }

    #[test]
    fn fov_name() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.1,
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir);
        assert_eq!(c.name(), "fov");
    }

    // -----------------------------------------------------------------------
    // IlluminationConstraint tests
    // -----------------------------------------------------------------------

    /// Surface target on the +X axis of a body centered at the origin.
    fn surface_target() -> [f64; 6] {
        [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    }

    #[test]
    fn illumination_sunlit_satisfied_when_sun_overhead() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Sun along +X: directly above the target's local horizon.
        let sun = FixedStateProvider::new([1.5e8, 0.0, 0.0]);
        let c = IlluminationConstraint::new(IlluminationRequirement::Sunlit, Box::new(sun));
        let g = c.g(0.0, &[0.0; 6], &surface_target(), &ctx);
        assert!(g < 0.0, "sunlit target should satisfy Sunlit, got g={g}");
    }

    #[test]
    fn illumination_sunlit_violated_on_night_side() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Sun along -X: target on the far side of the body.
        let sun = FixedStateProvider::new([-1.5e8, 0.0, 0.0]);
        let c = IlluminationConstraint::new(IlluminationRequirement::Sunlit, Box::new(sun));
        let g = c.g(0.0, &[0.0; 6], &surface_target(), &ctx);
        assert!(
            g > 0.0,
            "night-side target should violate Sunlit, got g={g}"
        );
    }

    #[test]
    fn illumination_dark_satisfied_on_night_side() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let sun = FixedStateProvider::new([-1.5e8, 0.0, 0.0]);
        let c = IlluminationConstraint::new(IlluminationRequirement::Dark, Box::new(sun));
        let g = c.g(0.0, &[0.0; 6], &surface_target(), &ctx);
        assert!(g < 0.0, "night-side target should satisfy Dark, got g={g}");
    }

    #[test]
    fn illumination_any_never_constrains() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = IlluminationConstraint::new(
            IlluminationRequirement::Any,
            Box::new(FailingStateProvider),
        );
        let g = c.g(0.0, &[0.0; 6], &surface_target(), &ctx);
        assert_eq!(g, f64::NEG_INFINITY);
    }

    #[test]
    fn illumination_fails_safe_on_provider_error() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = IlluminationConstraint::new(
            IlluminationRequirement::Sunlit,
            Box::new(FailingStateProvider),
        );
        let g = c.g(0.0, &[0.0; 6], &surface_target(), &ctx);
        assert_eq!(g, f64::INFINITY);
    }

    #[test]
    fn illumination_name() {
        let c = IlluminationConstraint::new(
            IlluminationRequirement::Sunlit,
            Box::new(FailingStateProvider),
        );
        assert_eq!(c.name(), "illumination");
    }

    // -----------------------------------------------------------------------
    // sensor_observation_constraints builder
    // -----------------------------------------------------------------------

    #[test]
    fn sensor_observation_constraints_empty_for_default_sensor() {
        let sensor = SensorSpec::circular("cam", 0.3);
        assert!(sensor_observation_constraints(&sensor, "earth").is_empty());
    }

    #[test]
    fn sensor_observation_constraints_maps_all_fields() {
        use crate::analysis::coverage::sensor::ObservationConstraints;
        let sensor = SensorSpec::circular("cam", 0.3).with_constraints(ObservationConstraints {
            illumination: IlluminationRequirement::Sunlit,
            max_range_km: Some(1200.0),
            min_solar_exclusion_rad: Some(0.3),
        });
        let chain = sensor_observation_constraints(&sensor, "earth");
        let names: Vec<&str> = chain.iter().map(|c| c.name()).collect();
        assert_eq!(names, vec!["range", "angular_separation", "illumination"]);
    }
}
