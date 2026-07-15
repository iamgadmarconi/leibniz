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

use std::f64::consts::PI;

use crate::{
    analysis::{
        access::{StateProvider, provider::aligned_provider_state_at},
        budget::{MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE, validate_occluder_count},
        coverage::{
            sensor::{
                ExactFovEvaluator, FovGeometry, IlluminationRequirement, PointingMode,
                ValidatedSensorSpec, validate_fov_and_pointing,
            },
            station::{GroundStationSpec, StationGeometry, compute_elevation},
        },
    },
    environment::{
        bodies::{BodyRegistryKey, IntoBodyRegistryKey},
        frames::{
            Frame, FrameOrigin, FrameTransform, FrameTransformService, LocalOrbitalBasis,
            frame::FrameAxes,
        },
    },
    math::numerics::math::{dot3, norm3, sub3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::{require_non_negative_finite, require_positive_finite},
    },
};

/// Finite switching-function identities used for intentional no-op/cull cases.
///
/// Constraint composition requires finite child values. These extrema retain
/// the sign semantics of the historical infinities without allowing a NaN or
/// infinity to disappear inside `f64::min`/`f64::max`.
const ALWAYS_SATISFIED_G: f64 = -f64::MAX;
const ALWAYS_VIOLATED_G: f64 = f64::MAX;

fn validate_constraint_source_frame(label: &str, frame: &Frame) -> LeibnizResult<()> {
    if matches!(&frame.origin, FrameOrigin::Opaque(_))
        || matches!(&frame.axes, FrameAxes::Unknown | FrameAxes::LocalOrbital(_))
    {
        return Err(LeibnizError::validation(format!(
            "{label}: source frame '{frame}' cannot be transformed without explicit ephemeris and axes authority"
        )));
    }
    Ok(())
}

fn validate_clearance(
    label: &str,
    body_radius_km: f64,
    skimming_altitude_km: f64,
) -> LeibnizResult<()> {
    validate_occultation_clearance(body_radius_km, skimming_altitude_km)
        .map_err(|error| LeibnizError::validation(format!("{label}: {error}")))
}

/// Validate a radius consumed by an access occultation constraint.
pub fn validate_occulting_body_radius_km(body_radius_km: f64) -> LeibnizResult<()> {
    require_positive_finite(body_radius_km, "body_radius_km")
}

/// Validate a line-of-sight or occlusion skimming altitude.
pub fn validate_skimming_altitude_km(skimming_altitude_km: f64) -> LeibnizResult<()> {
    require_non_negative_finite(skimming_altitude_km, "skimming_altitude_km")
}

/// Validate the complete radius-plus-skimming domain used by line of sight.
pub fn validate_occultation_clearance(
    body_radius_km: f64,
    skimming_altitude_km: f64,
) -> LeibnizResult<()> {
    validate_occulting_body_radius_km(body_radius_km)?;
    validate_skimming_altitude_km(skimming_altitude_km)?;
    if !(body_radius_km + skimming_altitude_km).is_finite() {
        return Err(LeibnizError::validation(
            "body_radius_km + skimming_altitude_km must be finite",
        ));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Trait
// ---------------------------------------------------------------------------

/// Checked count of leaf switching-function evaluations.
///
/// A top-level constraint object is not necessarily one unit of work:
/// composites recursively sum their children and an occlusion constraint
/// evaluates one geometric leaf per selected body. Zero is used only while
/// summing an empty supplied-constraint set; every executable constraint
/// reports at least one unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConstraintWork {
    leaf_evaluations: usize,
}

impl ConstraintWork {
    const fn zero() -> Self {
        Self {
            leaf_evaluations: 0,
        }
    }

    /// One ordinary leaf constraint evaluation.
    pub const fn leaf() -> Self {
        Self {
            leaf_evaluations: 1,
        }
    }

    /// Construct a checked work count from a pre-counted transport shape.
    ///
    /// Adapters that can count leaves without first materializing domain
    /// constraints use this constructor to share the canonical limit.
    pub fn from_leaf_evaluations(leaf_evaluations: usize) -> LeibnizResult<Self> {
        Self::validate_limit(leaf_evaluations)?;
        Ok(Self { leaf_evaluations })
    }

    /// Work for one occlusion constraint over the selected bodies.
    ///
    /// An empty selection still invokes the constraint once to produce the
    /// explicit always-satisfied sentinel.
    pub fn for_selected_occluders(selected_body_count: usize) -> LeibnizResult<Self> {
        Self::from_leaf_evaluations(selected_body_count.max(1))
    }

    /// Sum recursively reported work for a supplied constraint chain.
    pub fn sum<'a>(
        constraints: impl IntoIterator<Item = &'a dyn AccessConstraint>,
    ) -> LeibnizResult<Self> {
        constraints
            .into_iter()
            .try_fold(Self::zero(), |total, constraint| {
                total.checked_add(constraint.constraint_work()?)
            })
    }

    /// Exact maximum constraint work performed for one coverage cell across
    /// all assets.
    ///
    /// Every asset evaluates FOV and surface horizon, zero to three validated
    /// sensor observation filters, and the complete supplied constraint chain.
    pub fn for_coverage<'a>(
        sensors: impl IntoIterator<Item = &'a ValidatedSensorSpec>,
        supplied: Self,
    ) -> LeibnizResult<Self> {
        sensors.into_iter().try_fold(Self::zero(), |total, sensor| {
            let observation_units = usize::from(sensor.constraints.max_range_km.is_some())
                + usize::from(sensor.constraints.min_solar_exclusion_rad.is_some())
                + usize::from(sensor.constraints.illumination != IlluminationRequirement::Any);
            let built_in = Self {
                // FOV + surface horizon + observation filters.
                leaf_evaluations: 2 + observation_units,
            };
            total.checked_add(built_in.checked_add(supplied)?)
        })
    }

    /// Number of leaf evaluations represented by this checked value.
    pub const fn leaf_evaluations(self) -> usize {
        self.leaf_evaluations
    }

    fn checked_add(self, other: Self) -> LeibnizResult<Self> {
        let leaf_evaluations = self
            .leaf_evaluations
            .checked_add(other.leaf_evaluations)
            .ok_or_else(|| {
                LeibnizError::validation("access constraint-work arithmetic overflow")
            })?;
        Self::from_leaf_evaluations(leaf_evaluations)
    }

    fn validate_limit(leaf_evaluations: usize) -> LeibnizResult<()> {
        if leaf_evaluations > MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE {
            return Err(LeibnizError::validation(format!(
                "access constraint leaf count {leaf_evaluations} exceeds the supported limit of \
                 {MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE}"
            )));
        }
        Ok(())
    }
}

/// A switching function for access detection.
///
/// `g < 0`: constraint satisfied (access).
/// `g > 0`: constraint violated (no access).
/// `g = 0`: access boundary (refined by Brent's method).
///
/// Follows Orekit's `EventDetector.g()` pattern.
///
/// Implementations must never panic and must return a finite switching value.
/// Backing data, frame, and attitude failures are returned as errors; they are
/// not switching-function values. Intentional no-op or conservative cull cases
/// use finite extrema rather than infinities.
pub trait AccessConstraint: Send + Sync {
    /// Evaluate the switching function.
    ///
    /// `observer` and `target` are `[x, y, z, vx, vy, vz]` state vectors
    /// in one common coordinate system (km, km/s).
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64>;

    /// Evaluate the switching function when endpoint states have been aligned
    /// to `input_frame`.
    ///
    /// Constraints backed only by the supplied endpoint states are frame
    /// agnostic and use [`Self::g`]. Constraints with additional state
    /// providers override this method so every position participates in the
    /// same coordinate system.
    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        _input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.g(epoch_et, observer, target, ctx)
    }

    /// Human-readable name for reporting.
    fn name(&self) -> &str;

    /// Recursive leaf-evaluation work for one call to [`Self::g`].
    fn constraint_work(&self) -> LeibnizResult<ConstraintWork> {
        Ok(ConstraintWork::leaf())
    }
}

/// Evaluate one constraint while enforcing the finite switching-value
/// contract before a caller composes it with sibling values.
pub(crate) fn checked_constraint_value(
    constraint: &dyn AccessConstraint,
    index: usize,
    context: &str,
    epoch_et: f64,
    observer: &[f64; 6],
    target: &[f64; 6],
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let value = constraint.g(epoch_et, observer, target, ctx)?;
    if !value.is_finite() {
        return Err(LeibnizError::runtime(format!(
            "{context} {index} ('{}') returned non-finite switching value {value} at epoch {epoch_et}",
            constraint.name()
        )));
    }
    Ok(value)
}

/// Observer and target states expressed in one explicit frame.
pub(crate) struct FramedEndpointStates<'a> {
    observer: &'a [f64; 6],
    target: &'a [f64; 6],
    input_frame: &'a Frame,
}

impl<'a> FramedEndpointStates<'a> {
    pub(crate) const fn new(
        observer: &'a [f64; 6],
        target: &'a [f64; 6],
        input_frame: &'a Frame,
    ) -> Self {
        Self {
            observer,
            target,
            input_frame,
        }
    }
}

/// Evaluate one constraint in an explicit endpoint frame while enforcing the
/// finite switching-value contract.
pub(crate) fn checked_constraint_value_in_frame(
    constraint: &dyn AccessConstraint,
    index: usize,
    context: &str,
    epoch_et: f64,
    endpoints: FramedEndpointStates<'_>,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let value = constraint.g_in_frame(
        epoch_et,
        endpoints.observer,
        endpoints.target,
        endpoints.input_frame,
        ctx,
    )?;
    if !value.is_finite() {
        return Err(LeibnizError::runtime(format!(
            "{context} {index} ('{}') returned non-finite switching value {value} at epoch {epoch_et}",
            constraint.name()
        )));
    }
    Ok(value)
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

    fn evaluate(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: Option<&Frame>,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let checked_child = |child: &dyn AccessConstraint, index, context| match input_frame {
            Some(frame) => checked_constraint_value_in_frame(
                child,
                index,
                context,
                epoch_et,
                FramedEndpointStates::new(observer, target, frame),
                ctx,
            ),
            None => {
                checked_constraint_value(child, index, context, epoch_et, observer, target, ctx)
            }
        };
        match self.mode {
            CompositeMode::And => self.children.iter().enumerate().try_fold(
                ALWAYS_SATISFIED_G,
                |g, (index, child)| {
                    checked_child(child.as_ref(), index, "composite(AND) child")
                        .map(|child_g| g.max(child_g))
                },
            ),
            CompositeMode::Or => {
                self.children
                    .iter()
                    .enumerate()
                    .try_fold(ALWAYS_VIOLATED_G, |g, (index, child)| {
                        checked_child(child.as_ref(), index, "composite(OR) child")
                            .map(|child_g| g.min(child_g))
                    })
            }
            CompositeMode::Not => {
                checked_child(self.children[0].as_ref(), 0, "composite(NOT) child").map(|g| -g)
            }
        }
    }
}

impl AccessConstraint for CompositeConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.evaluate(epoch_et, observer, target, None, ctx)
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.evaluate(epoch_et, observer, target, Some(input_frame), ctx)
    }

    fn name(&self) -> &str {
        match self.mode {
            CompositeMode::And => "composite(AND)",
            CompositeMode::Or => "composite(OR)",
            CompositeMode::Not => "composite(NOT)",
        }
    }

    fn constraint_work(&self) -> LeibnizResult<ConstraintWork> {
        ConstraintWork::sum(self.children.iter().map(|child| child.as_ref()))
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
    source_frame: Frame,
    body_frame: Frame,
    min_elevation_rad: f64,
    geometry: StationGeometry,
}

impl ElevationConstraint {
    /// Create an elevation constraint from a ground station specification.
    ///
    /// Precomputes station geometry and records the exact coordinate system of
    /// the observer states supplied to [`AccessConstraint::g`].
    pub fn new(station: &GroundStationSpec, source_frame: Frame) -> LeibnizResult<Self> {
        validate_constraint_source_frame("ElevationConstraint", &source_frame)?;
        Ok(Self {
            source_frame,
            body_frame: Frame::body_fixed(station.body_name()),
            min_elevation_rad: station.min_elevation_rad(),
            geometry: StationGeometry::from_spec(station),
        })
    }

    fn g_with_source_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        source_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let transform = FrameTransformService::new(ctx).compute(
            source_frame,
            &self.body_frame,
            epoch_et,
            None,
        )?;
        let observer_body_fixed = transform.apply(observer);
        let sc_ecef = [
            observer_body_fixed[0],
            observer_body_fixed[1],
            observer_body_fixed[2],
        ];

        // Reuse the shared ENU/elevation geometry so this switching function and
        // the elevation-series output stay byte-for-byte consistent.
        let elevation = compute_elevation(sc_ecef, &self.geometry);

        Ok(self.min_elevation_rad - elevation)
    }
}

impl AccessConstraint for ElevationConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        _target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.g_with_source_frame(epoch_et, observer, &self.source_frame, ctx)
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        _target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        // Endpoint states have already been aligned to `input_frame` by the
        // access engine; prefer that over the construction-time source frame
        // so a stale factory default cannot silently mis-transform geometry.
        self.g_with_source_frame(epoch_et, observer, input_frame, ctx)
    }

    fn name(&self) -> &str {
        "elevation"
    }
}

// ---------------------------------------------------------------------------
// LineOfSightConstraint
// ---------------------------------------------------------------------------

/// Signed occultation margin for the open observer-target segment.
///
/// The three margins are positive exactly when the infinite line penetrates
/// the clearance sphere and its closest point lies strictly between the two
/// endpoints. Taking their minimum therefore preserves a continuous switching
/// function while allowing a legitimate endpoint to lie on the body surface.
/// Both endpoints must lie on or outside the configured clearance sphere;
/// grounded config requests enforce that domain before propagation.
fn segment_occlusion_g(
    observer: [f64; 3],
    target: [f64; 3],
    clearance_radius_km: f64,
    observer_position_error_km: f64,
    target_position_error_km: f64,
) -> LeibnizResult<f64> {
    let clearance_radius_sq = clearance_radius_km * clearance_radius_km;
    let observer_radius_sq = dot3(observer, observer);
    let target_radius_sq = dot3(target, target);
    // A frame rotation and the following three-term dot product can move an
    // exact surface point a handful of ulps across the spherical boundary.
    // Scale the allowance to the squared-radius arithmetic rather than using
    // a fixed geometric epsilon.
    let observer_roundoff = 64.0 * f64::EPSILON * clearance_radius_sq.max(observer_radius_sq)
        + 2.0 * observer_radius_sq.sqrt() * observer_position_error_km
        + observer_position_error_km * observer_position_error_km;
    let target_roundoff = 64.0 * f64::EPSILON * clearance_radius_sq.max(target_radius_sq)
        + 2.0 * target_radius_sq.sqrt() * target_position_error_km
        + target_position_error_km * target_position_error_km;
    let observer_radial_delta = clearance_radius_sq - observer_radius_sq;
    let target_radial_delta = clearance_radius_sq - target_radius_sq;
    if observer_radial_delta > observer_roundoff || target_radial_delta > target_roundoff {
        return Err(LeibnizError::validation(format!(
            "occultation endpoint lies strictly inside the {clearance_radius_km} km clearance sphere"
        )));
    }

    let segment = sub3(target, observer);
    let segment_length = norm3(segment);
    if segment_length == 0.0 {
        // A zero-length open segment has no interior that can be occulted.
        return Ok(-clearance_radius_km);
    }

    let direction = [
        segment[0] / segment_length,
        segment[1] / segment_length,
        segment[2] / segment_length,
    ];
    let observer_projection_km = dot3(observer, direction);
    let target_projection_km = dot3(target, direction);
    let closest_after_observer_km = -observer_projection_km;
    let closest_before_target_km = target_projection_km;

    // The signed square root of the line/sphere discriminant is a continuous
    // penetration margin. Evaluate it from the endpoint nearest the clearance
    // sphere: for a surface endpoint, R^2 - |p|^2 cancels exactly and the
    // margin reduces to |p·u| instead of subtracting nearly equal radii at the
    // limb.
    let (endpoint_radial_delta, endpoint_roundoff, endpoint_projection_km) =
        if observer_radial_delta.abs() <= target_radial_delta.abs() {
            (
                observer_radial_delta,
                observer_roundoff,
                observer_projection_km,
            )
        } else {
            (target_radial_delta, target_roundoff, target_projection_km)
        };
    let resolved_radial_delta = if endpoint_radial_delta.abs() <= endpoint_roundoff {
        0.0
    } else {
        endpoint_radial_delta
    };
    let line_penetration_sq =
        endpoint_projection_km.mul_add(endpoint_projection_km, resolved_radial_delta);
    let line_penetration_km = line_penetration_sq
        .abs()
        .sqrt()
        .copysign(line_penetration_sq);

    Ok(closest_after_observer_km
        .min(closest_before_target_km)
        .min(line_penetration_km))
}

/// Conservative absolute error bound for a position after a frame transform.
///
/// Access endpoints may already contain the rounding from a prior large-origin
/// translation (for example, an Earth surface point aligned into a heliocentric
/// frame). The bound covers one ulp of input/translation uncertainty plus the
/// subtraction and three-term rotation arithmetic, without introducing a
/// fixed geometric tolerance that would hide a materially interior endpoint.
fn transformed_position_error_km(transform: &FrameTransform, state: &[f64; 6]) -> f64 {
    let translation = transform.translation.unwrap_or([0.0; 6]);
    let mut component_bounds = [0.0; 3];
    for (row_index, row) in transform.rotation.iter().enumerate() {
        let operation_scale = row
            .iter()
            .enumerate()
            .map(|(column, coefficient)| {
                coefficient.abs() * (state[column].abs() + translation[column].abs())
            })
            .sum::<f64>();
        component_bounds[row_index] = 8.0 * f64::EPSILON * operation_scale;
    }
    norm3(component_bounds)
}

/// Line of sight not blocked by an occulting body.
///
/// Uses [`FrameTransformService`] to compute the full transform (origin shift +
/// rotation) from the input frame to body-fixed. In body-fixed coordinates the
/// body center is at the origin. The body blocks only the open interior of the
/// observer-target segment, so a ground endpoint may legitimately lie on the
/// body surface without pinning the switching function at zero.
///
/// This handles heliocentric and multi-body scenarios where the body center is
/// not at the coordinate origin of the input states.
///
/// The switching function is the minimum of three signed margins: the closest
/// point on the infinite line must lie after the observer, before the target,
/// and inside the clearance radius. It is positive only when all three are
/// positive (blocked), negative when any condition is false (clear), and zero
/// at a limb or endpoint tangent.
///
/// Observer and target states must lie on or outside the configured clearance
/// sphere. A body-interior state is not a valid access endpoint; config-backed
/// grounded endpoints are validated before propagation.
pub struct LineOfSightConstraint {
    source_frame: Frame,
    body_frame: Frame,
    body_radius_km: f64,
    skimming_altitude_km: f64,
}

impl LineOfSightConstraint {
    /// Create a line-of-sight constraint for the given occulting body.
    ///
    /// The source frame and skimming altitude are explicit domain inputs;
    /// transport adapters may supply their own documented defaults.
    pub fn new(
        body_name: impl IntoBodyRegistryKey,
        body_radius_km: f64,
        source_frame: Frame,
        skimming_altitude_km: f64,
    ) -> LeibnizResult<Self> {
        validate_constraint_source_frame("LineOfSightConstraint", &source_frame)?;
        validate_clearance(
            "LineOfSightConstraint",
            body_radius_km,
            skimming_altitude_km,
        )?;
        let name = body_name.into_body_registry_key();
        Ok(Self {
            source_frame,
            body_frame: Frame::body_fixed(&name),
            body_radius_km,
            skimming_altitude_km,
        })
    }

    fn g_with_source_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        source_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let svc = FrameTransformService::new(ctx);
        let xf = svc.compute(source_frame, &self.body_frame, epoch_et, None)?;

        // Apply full transform (translation + rotation) to body-fixed.
        // In body-fixed, the body center is at the origin.
        let obs_bf = xf.apply(observer);
        let tgt_bf = xf.apply(target);

        let a = [obs_bf[0], obs_bf[1], obs_bf[2]];
        let b = [tgt_bf[0], tgt_bf[1], tgt_bf[2]];

        segment_occlusion_g(
            a,
            b,
            self.body_radius_km + self.skimming_altitude_km,
            transformed_position_error_km(&xf, observer),
            transformed_position_error_km(&xf, target),
        )
    }
}

impl AccessConstraint for LineOfSightConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.g_with_source_frame(epoch_et, observer, target, &self.source_frame, ctx)
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        // Endpoint states have already been aligned to `input_frame` by the
        // access engine; prefer that over the construction-time source frame
        // so a stale factory default cannot silently mis-transform geometry.
        self.g_with_source_frame(epoch_et, observer, target, input_frame, ctx)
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
/// body is at the origin) and test whether the open observer-target segment
/// penetrates the body's radius plus an optional skimming altitude.
/// Endpoint states must lie on or outside every selected clearance sphere.
pub struct OcclusionConstraint {
    occluders: Vec<OcclusionBody>,
    /// Exact source frame for the input observer/target states.
    source_frame: Frame,
    skimming_altitude_km: f64,
}

struct OcclusionBody {
    body_key: BodyRegistryKey,
}

impl OcclusionConstraint {
    /// Create an occlusion constraint from a list of body keys and the exact
    /// coordinate system of the input states.
    ///
    /// Construction records normalized identities only. Body metadata is
    /// resolved from the caller's [`Context`] by [`validate_in`](Self::validate_in)
    /// and at evaluation time.
    pub fn new(
        bodies: &[BodyRegistryKey],
        source_frame: Frame,
        skimming_altitude_km: f64,
    ) -> LeibnizResult<Self> {
        validate_occluder_count(bodies.len())?;
        validate_skimming_altitude_km(skimming_altitude_km)?;
        if !bodies.is_empty() {
            validate_constraint_source_frame("OcclusionConstraint", &source_frame)?;
        }
        let occluders = bodies
            .iter()
            .cloned()
            .map(|body_key| OcclusionBody { body_key })
            .collect();
        Ok(Self {
            occluders,
            source_frame,
            skimming_altitude_km,
        })
    }

    /// Construct and resolve every configured body in the supplied context.
    pub fn new_in(
        bodies: &[BodyRegistryKey],
        source_frame: Frame,
        skimming_altitude_km: f64,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Self> {
        let constraint = Self::new(bodies, source_frame, skimming_altitude_km)?;
        constraint.validate_in(ctx)?;
        Ok(constraint)
    }

    /// Resolve body identities without constructing a frame-dependent
    /// constraint. This supports callers that validate configured occluders
    /// even when no crosslink will evaluate them.
    pub fn validate_bodies_in(bodies: &[BodyRegistryKey], ctx: &Context<'_>) -> LeibnizResult<()> {
        validate_occluder_count(bodies.len())?;
        for body in bodies {
            Self::validate_body_in(body, ctx)?;
        }
        Ok(())
    }

    /// Validate that every configured body is visible in this context.
    pub fn validate_in(&self, ctx: &Context<'_>) -> LeibnizResult<()> {
        for occluder in &self.occluders {
            let body = Self::resolve_body_in(&occluder.body_key, ctx)?;
            validate_clearance(
                "OcclusionConstraint",
                body.radius_km,
                self.skimming_altitude_km,
            )?;
        }
        Ok(())
    }

    fn validate_body_in(body: &BodyRegistryKey, ctx: &Context<'_>) -> LeibnizResult<()> {
        Self::resolve_body_in(body, ctx).map(drop)
    }

    fn resolve_body_in<'a>(
        body: &BodyRegistryKey,
        ctx: &'a Context<'_>,
    ) -> LeibnizResult<&'a crate::environment::bodies::CelestialBody> {
        ctx.bodies().get(body.as_str()).ok_or_else(|| {
            LeibnizError::validation(format!(
                "OcclusionConstraint: body '{}' not found in context body registry",
                body.as_str()
            ))
        })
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

    fn g_with_source_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        source_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        if self.occluders.is_empty() {
            // No occluders configured: geometry alone, never blocked.
            return Ok(ALWAYS_SATISFIED_G);
        }

        let svc = FrameTransformService::new(ctx);
        let mut worst = ALWAYS_SATISFIED_G;
        for (index, occluder) in self.occluders.iter().enumerate() {
            let body = ctx
                .bodies()
                .get(occluder.body_key.as_str())
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "OcclusionConstraint: body '{}' not found in context body registry",
                        occluder.body_key.as_str()
                    ))
                })?;
            let body_frame = Frame::body_fixed(&body.key);
            let xf = svc.compute(source_frame, &body_frame, epoch_et, None)?;

            let obs_bf = xf.apply(observer);
            let tgt_bf = xf.apply(target);

            let a = [obs_bf[0], obs_bf[1], obs_bf[2]];
            let b = [tgt_bf[0], tgt_bf[1], tgt_bf[2]];

            let g_body = segment_occlusion_g(
                a,
                b,
                body.radius_km + self.skimming_altitude_km,
                transformed_position_error_km(&xf, observer),
                transformed_position_error_km(&xf, target),
            )?;
            if !g_body.is_finite() {
                return Err(LeibnizError::runtime(format!(
                    "occlusion child {index} ('{}') returned non-finite switching value {g_body} at epoch {epoch_et}",
                    occluder.body_key.as_str()
                )));
            }
            // AND across occluders: max(g_i). Any g_body > 0 means blocked.
            if g_body > worst {
                worst = g_body;
            }
        }
        Ok(worst)
    }
}

impl AccessConstraint for OcclusionConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.g_with_source_frame(epoch_et, observer, target, &self.source_frame, ctx)
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        // Endpoint states have already been aligned to `input_frame` by the
        // access engine; prefer that over the construction-time source frame
        // so a stale factory default cannot silently mis-transform geometry.
        self.g_with_source_frame(epoch_et, observer, target, input_frame, ctx)
    }

    fn name(&self) -> &str {
        "occlusion"
    }

    fn constraint_work(&self) -> LeibnizResult<ConstraintWork> {
        ConstraintWork::for_selected_occluders(self.occluders.len())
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
    pub fn new(fov: FovGeometry, pointing: PointingMode) -> LeibnizResult<Self> {
        validate_fov_and_pointing(fov, pointing)?;
        Ok(Self { fov, pointing })
    }

    /// Create a FOV constraint from a sensor specification.
    pub fn from_sensor(sensor: &ValidatedSensorSpec) -> Self {
        Self {
            fov: sensor.fov,
            pointing: sensor.pointing,
        }
    }
}

impl AccessConstraint for FovConstraint {
    fn g(
        &self,
        _epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        _ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];
        let dir_j2000 = sub3(tgt_pos, obs_pos);

        let d = norm3(dir_j2000);
        if d < 1e-15 {
            return Ok(ALWAYS_VIOLATED_G);
        }

        // RSW basis: rows are [r_hat, s_hat, w_hat] in J2000.
        // This matrix maps J2000 -> LVLH (R, S, W).
        let obs_r = [observer[0], observer[1], observer[2]];
        let obs_v = [observer[3], observer[4], observer[5]];
        let basis = LocalOrbitalBasis::rsw(obs_r, obs_v)?;
        let dir_lvlh = basis.source_to_local(dir_j2000);
        ExactFovEvaluator::new(self.fov, self.pointing).boundary_offset_lvlh(dir_lvlh)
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
    fn g(
        &self,
        _epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        _ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];
        let tgt_norm = norm3(tgt_pos);
        let look_from_target = sub3(obs_pos, tgt_pos);
        let range = norm3(look_from_target);

        if tgt_norm < 1e-15 || range < 1e-15 {
            return Ok(ALWAYS_VIOLATED_G);
        }

        let sin_elevation = dot3(tgt_pos, look_from_target) / (tgt_norm * range);
        Ok(-sin_elevation)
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
    pub fn new(max_km: f64) -> LeibnizResult<Self> {
        require_positive_finite(max_km, "RangeConstraint max_km")?;
        Ok(Self { max_km })
    }
}

impl AccessConstraint for RangeConstraint {
    fn g(
        &self,
        _epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        _ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let rel = sub3(
            [target[0], target[1], target[2]],
            [observer[0], observer[1], observer[2]],
        );
        Ok(norm3(rel) - self.max_km)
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
    body_frame: Frame,
    min_separation_rad: f64,
}

impl AngularSeparationConstraint {
    /// Create an angular separation constraint.
    ///
    /// - `body_provider`: provides the J2000 position of the exclusion body (e.g. the Sun).
    /// - `min_separation_rad`: minimum required angular separation in radians.
    pub fn new(
        body_provider: Box<dyn StateProvider>,
        min_separation_rad: f64,
    ) -> LeibnizResult<Self> {
        if !min_separation_rad.is_finite() || min_separation_rad <= 0.0 || min_separation_rad >= PI
        {
            return Err(LeibnizError::validation(
                "AngularSeparationConstraint min_separation_rad must be finite and in (0, PI)",
            ));
        }
        let body_frame = body_provider.frame();
        Ok(Self {
            body_provider,
            body_frame,
            min_separation_rad,
        })
    }

    fn g_with_body_position(
        &self,
        body_pos: [f64; 3],
        observer: &[f64; 6],
        target: &[f64; 6],
    ) -> f64 {
        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];

        let to_target = sub3(tgt_pos, obs_pos);
        let to_body = sub3(body_pos, obs_pos);

        let norm_target = norm3(to_target);
        let norm_body = norm3(to_body);
        if norm_target < 1e-15 || norm_body < 1e-15 {
            return ALWAYS_VIOLATED_G;
        }

        let cos_angle = (dot3(to_target, to_body) / (norm_target * norm_body)).clamp(-1.0, 1.0);
        let angle = cos_angle.acos();
        self.min_separation_rad - angle
    }
}

impl AccessConstraint for AngularSeparationConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let body_pos = self.body_provider.position_at(epoch_et, ctx)?;
        Ok(self.g_with_body_position(body_pos, observer, target))
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let body = aligned_provider_state_at(
            "angular-separation body",
            self.body_provider.as_ref(),
            &self.body_frame,
            input_frame,
            epoch_et,
            ctx,
        )?;
        Ok(self.g_with_body_position([body[0], body[1], body[2]], observer, target))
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
/// - [`IlluminationRequirement::Any`]: `g = -f64::MAX` (never constrains)
///
/// `g = 0` on the terminator, so the switching function stays continuous for
/// Brent refinement. Sun-provider failures are returned to the caller.
pub struct IlluminationConstraint {
    requirement: IlluminationRequirement,
    sun_provider: Box<dyn StateProvider>,
    sun_frame: Frame,
}

impl IlluminationConstraint {
    /// Create an illumination constraint.
    ///
    /// - `requirement`: sunlit/dark requirement to enforce.
    /// - `sun_provider`: J2000 position of the Sun relative to the same origin
    ///   as the observer/target states (the central body's center).
    pub fn new(requirement: IlluminationRequirement, sun_provider: Box<dyn StateProvider>) -> Self {
        let sun_frame = sun_provider.frame();
        Self {
            requirement,
            sun_provider,
            sun_frame,
        }
    }

    fn g_with_sun_position(&self, sun_pos: [f64; 3], target: &[f64; 6]) -> f64 {
        let tgt_pos = [target[0], target[1], target[2]];
        let tgt_norm = norm3(tgt_pos);
        let to_sun = sub3(sun_pos, tgt_pos);
        let sun_range = norm3(to_sun);

        if tgt_norm < 1e-15 || sun_range < 1e-15 {
            return ALWAYS_VIOLATED_G;
        }

        let sin_solar_elevation = dot3(tgt_pos, to_sun) / (tgt_norm * sun_range);
        match self.requirement {
            IlluminationRequirement::Sunlit => -sin_solar_elevation,
            IlluminationRequirement::Dark => sin_solar_elevation,
            IlluminationRequirement::Any => ALWAYS_SATISFIED_G,
        }
    }
}

impl AccessConstraint for IlluminationConstraint {
    fn g(
        &self,
        epoch_et: f64,
        _observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        if self.requirement == IlluminationRequirement::Any {
            return Ok(ALWAYS_SATISFIED_G);
        }

        let sun_pos = self.sun_provider.position_at(epoch_et, ctx)?;
        Ok(self.g_with_sun_position(sun_pos, target))
    }

    fn g_in_frame(
        &self,
        epoch_et: f64,
        _observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        if self.requirement == IlluminationRequirement::Any {
            return Ok(ALWAYS_SATISFIED_G);
        }

        let sun = aligned_provider_state_at(
            "illumination Sun",
            self.sun_provider.as_ref(),
            &self.sun_frame,
            input_frame,
            epoch_et,
            ctx,
        )?;
        Ok(self.g_with_sun_position([sun[0], sun[1], sun[2]], target))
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
/// [`IlluminationConstraint`]) propagate that failure.
struct SunStateProvider {
    observer_body: BodyRegistryKey,
}

impl StateProvider for SunStateProvider {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let bodies = ctx.bodies();
        let sun = bodies
            .get("sun")
            .ok_or_else(|| LeibnizError::validation("sun not found in body registry"))?;
        let observer = bodies.get_by_key(&self.observer_body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "body '{}' not found in body registry",
                self.observer_body
            ))
        })?;
        sun.state_at(epoch_et, observer, "J2000", ctx)
    }

    fn frame(&self) -> Frame {
        Frame::body_j2000(&self.observer_body)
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
    sensor: &ValidatedSensorSpec,
    body_name: &BodyRegistryKey,
) -> LeibnizResult<Vec<Box<dyn AccessConstraint>>> {
    let mut chain: Vec<Box<dyn AccessConstraint>> = Vec::new();
    if let Some(max_range_km) = sensor.constraints.max_range_km {
        chain.push(Box::new(RangeConstraint::new(max_range_km)?));
    }
    if let Some(min_solar_exclusion_rad) = sensor.constraints.min_solar_exclusion_rad {
        chain.push(Box::new(AngularSeparationConstraint::new(
            Box::new(SunStateProvider {
                observer_body: body_name.clone(),
            }),
            min_solar_exclusion_rad,
        )?));
    }
    if sensor.constraints.illumination != IlluminationRequirement::Any {
        chain.push(Box::new(IlluminationConstraint::new(
            sensor.constraints.illumination,
            Box::new(SunStateProvider {
                observer_body: body_name.clone(),
            }),
        )));
    }
    Ok(chain)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::coverage::SensorSpec,
        environment::{
            bodies::{BodyRegistry, CustomBody, EphemerisSource, RegistrationPolicy},
            spice::{SpiceBackend, SpiceCapabilities},
        },
        runtime::{context::Context, validation::Validatable},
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

    fn ground_station(id: &str, lat_deg: f64, lon_deg: f64) -> GroundStationSpec {
        GroundStationSpec::new(id, lat_deg, lon_deg, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station must be valid")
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

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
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

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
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
        ) -> LeibnizResult<f64> {
            Ok(self.value)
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
        let c = RangeConstraint::new(1000.0).unwrap();
        // Observer at origin, target at 500 km along x
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(g < 0.0, "g should be negative when within range, got {g}");
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_positive_when_beyond() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0).unwrap();
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(g > 0.0, "g should be positive when beyond range, got {g}");
        assert!((g - 500.0).abs() < 1e-10);
    }

    #[test]
    fn range_zero_at_boundary() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0).unwrap();
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(g.abs() < 1e-10, "g should be zero at boundary, got {g}");
    }

    #[test]
    fn range_3d_distance() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = RangeConstraint::new(1000.0).unwrap();
        let obs = [100.0, 200.0, 300.0, 0.0, 0.0, 0.0];
        let tgt = [400.0, 600.0, 300.0, 0.0, 0.0, 0.0];
        // distance = sqrt(300^2 + 400^2) = 500
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_name() {
        let c = RangeConstraint::new(1000.0).unwrap();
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
        )
        .unwrap();
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        )
        .unwrap();
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        // angle = 0 deg, min = 30 deg => g = 30 - 0 > 0
        assert!(
            g > 0.0,
            "g should be positive when separation is insufficient, got {g}"
        );
        let expected = 30.0_f64.to_radians();
        assert!((g - expected).abs() < 1e-10);
    }

    #[test]
    fn angular_separation_propagates_provider_error() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c =
            AngularSeparationConstraint::new(Box::new(FailingStateProvider), 30.0_f64.to_radians())
                .unwrap();
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let error = c.g(0.0, &obs, &tgt, &ctx).unwrap_err();
        assert!(error.to_string().contains("provider failed"));
    }

    #[test]
    fn angular_separation_name() {
        let body = FixedStateProvider::new([0.0, 0.0, 0.0]);
        let c = AngularSeparationConstraint::new(Box::new(body), 30.0_f64.to_radians()).unwrap();
        assert_eq!(c.name(), "angular_separation");
    }

    #[test]
    fn constraint_constructors_reject_nonfinite_negative_or_degenerate_physical_domains() {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(RangeConstraint::new(bad).is_err(), "range accepted {bad}");
        }
        for bad in [-1.0, 0.0, PI, PI + 1.0e-12, f64::NAN, f64::INFINITY] {
            assert!(
                AngularSeparationConstraint::new(
                    Box::new(FixedStateProvider::new([1.0, 0.0, 0.0])),
                    bad,
                )
                .is_err(),
                "angular separation accepted {bad}"
            );
        }
        for bad in [
            -1.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
            f64::NAN,
            f64::INFINITY,
        ] {
            assert!(
                FovConstraint::new(
                    FovGeometry::Circular {
                        half_angle_rad: bad,
                    },
                    PointingMode::Nadir,
                )
                .is_err(),
                "circular FOV accepted {bad}"
            );
            assert!(
                FovConstraint::new(
                    FovGeometry::Rectangular {
                        cross_track_rad: bad,
                        along_track_rad: 0.1,
                    },
                    PointingMode::Nadir,
                )
                .is_err(),
                "rectangular cross-track FOV accepted {bad}"
            );
            assert!(
                FovConstraint::new(
                    FovGeometry::Rectangular {
                        cross_track_rad: 0.1,
                        along_track_rad: bad,
                    },
                    PointingMode::Nadir,
                )
                .is_err(),
                "rectangular along-track FOV accepted {bad}"
            );
        }
        for pointing in [
            PointingMode::OffNadir {
                roll_rad: PI + 1.0e-12,
                pitch_rad: 0.0,
            },
            PointingMode::OffNadir {
                roll_rad: 0.0,
                pitch_rad: f64::NAN,
            },
        ] {
            assert!(
                FovConstraint::new(
                    FovGeometry::Circular {
                        half_angle_rad: 0.1,
                    },
                    pointing,
                )
                .is_err()
            );
        }

        let source_frame = Frame::body_j2000("earth");
        for bad_radius in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(
                LineOfSightConstraint::new("earth", bad_radius, source_frame.clone(), 0.0,)
                    .is_err(),
                "line of sight accepted radius {bad_radius}"
            );
        }
        for bad_altitude in [-1.0, f64::NAN, f64::INFINITY] {
            assert!(
                LineOfSightConstraint::new("earth", 6378.137, source_frame.clone(), bad_altitude,)
                    .is_err(),
                "line of sight accepted skimming altitude {bad_altitude}"
            );
            assert!(
                OcclusionConstraint::new(&[], source_frame.clone(), bad_altitude).is_err(),
                "occlusion accepted skimming altitude {bad_altitude}"
            );
        }
        assert!(
            LineOfSightConstraint::new("earth", f64::MAX, source_frame.clone(), f64::MAX,).is_err(),
            "line of sight accepted overflowing clearance"
        );

        let opaque = Frame::new(
            FrameOrigin::Opaque("unresolved".to_owned()),
            FrameAxes::Inertial(crate::environment::frames::InertialAxes::J2000),
        );
        assert!(LineOfSightConstraint::new("earth", 6378.137, opaque.clone(), 0.0).is_err());
        assert!(
            OcclusionConstraint::new(
                &[BodyRegistryKey::from_static("earth")],
                opaque.clone(),
                0.0,
            )
            .is_err()
        );
        let station = ground_station("station", 0.0, 0.0);
        assert!(ElevationConstraint::new(&station, opaque).is_err());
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        // max(-5, 2) = 2
        assert!(
            (g - 2.0).abs() < 1e-10,
            "AND one violated: g = max(-5, 2) = 2, got {g}"
        );
        assert!(g > 0.0);
    }

    #[test]
    fn composite_and_rejects_nan_child_before_composition() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-1.0, "valid")),
            Box::new(FixedConstraint::new(f64::NAN, "nan")),
        ];
        let constraint = CompositeConstraint::and(children).unwrap();

        let error = constraint.g(42.0, &[0.0; 6], &[0.0; 6], &ctx).unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        let message = error.to_string();
        assert!(message.contains("composite(AND) child 1 ('nan')"));
        assert!(message.contains("NaN"));
        assert!(message.contains("epoch 42"));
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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

    #[test]
    fn constraint_work_recurses_through_composites_and_selected_occluders() {
        let occluders = [
            BodyRegistryKey::from_static("earth"),
            BodyRegistryKey::from_static("moon"),
            BodyRegistryKey::from_static("sun"),
        ];
        let occlusion = OcclusionConstraint::new(&occluders, Frame::body_j2000("earth"), 0.0)
            .expect("test occlusion constraint must be structurally valid");
        let nested = CompositeConstraint::not(Box::new(
            CompositeConstraint::and(vec![
                Box::new(FixedConstraint::new(-1.0, "leaf")),
                Box::new(occlusion),
            ])
            .expect("nested composite must be valid"),
        ));

        assert_eq!(
            nested
                .constraint_work()
                .expect("constraint work must be representable")
                .leaf_evaluations(),
            4,
            "one ordinary leaf plus three selected occluders must all be budgeted",
        );
    }

    #[test]
    fn occluder_count_is_bounded_before_identity_clones() {
        let at_limit = vec![
            BodyRegistryKey::from_static("earth");
            crate::analysis::budget::MAX_OCCLUSION_BODIES
        ];
        OcclusionConstraint::new(&at_limit, Frame::body_j2000("earth"), 0.0)
            .expect("occluder limit should validate structurally");

        let above_limit = vec![
            BodyRegistryKey::from_static("earth");
            crate::analysis::budget::MAX_OCCLUSION_BODIES + 1
        ];
        let error = match OcclusionConstraint::new(&above_limit, Frame::body_j2000("earth"), 0.0) {
            Err(error) => error,
            Ok(_) => panic!("occluder limit + 1 must fail"),
        };
        assert!(error.to_string().contains("occluder count"));
    }

    #[test]
    fn empty_occlusion_still_reports_one_constraint_evaluation() {
        let constraint = OcclusionConstraint::new(&[], Frame::body_j2000("earth"), 0.0)
            .expect("empty occlusion constraint must be valid");

        assert_eq!(
            constraint
                .constraint_work()
                .expect("constraint work must be representable")
                .leaf_evaluations(),
            1,
        );
    }

    // -----------------------------------------------------------------------
    // Trait object safety
    // -----------------------------------------------------------------------

    #[test]
    fn trait_is_object_safe() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c: Box<dyn AccessConstraint> = Box::new(RangeConstraint::new(1000.0).unwrap());
        let obs = [0.0; 6];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(g < 0.0);
    }

    // -----------------------------------------------------------------------
    // ElevationConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn elevation_precomputes_ecef_at_equator_zero_lon() {
        let station = ground_station("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station, station.frame()).unwrap();
        // Station at equator, lon=0 => ECEF should be [R, 0, 0]
        let r = station.body_radius_km();
        assert!((c.geometry.ecef[0] - r).abs() < 1e-10);
        assert!(c.geometry.ecef[1].abs() < 1e-10);
        assert!(c.geometry.ecef[2].abs() < 1e-10);
    }

    #[test]
    fn elevation_precomputes_enu_dcm_at_equator_zero_lon() {
        use crate::analysis::coverage::station::ecef_to_enu;
        let station = ground_station("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station, station.frame()).unwrap();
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
    fn elevation_stores_body_fixed_frame() {
        let station = ground_station("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station, station.frame()).unwrap();
        assert_eq!(
            c.body_frame,
            Frame::body_fixed(BodyRegistryKey::from_static("earth"))
        );
    }

    #[test]
    fn elevation_propagates_frame_failure() {
        struct FailSpice;
        impl SpiceBackend for FailSpice {
            fn capabilities(&self) -> SpiceCapabilities {
                SpiceCapabilities::ALL
            }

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
        let station = ground_station("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station, station.frame()).unwrap();
        let obs = [7000.0, 0.0, 0.0, 0.0, 0.0, 0.0]; // spacecraft
        let tgt = [0.0; 6]; // station (unused)
        let error = c.g(0.0, &obs, &tgt, &ctx).unwrap_err();
        assert!(error.to_string().contains("no spice"));
    }

    #[test]
    fn elevation_name() {
        let station = ground_station("eq", 0.0, 0.0);
        let c = ElevationConstraint::new(&station, station.frame()).unwrap();
        assert_eq!(c.name(), "elevation");
    }

    // -----------------------------------------------------------------------
    // LineOfSightConstraint tests
    // -----------------------------------------------------------------------

    fn state_at_position(position: [f64; 3]) -> [f64; 6] {
        [position[0], position[1], position[2], 0.0, 0.0, 0.0]
    }

    fn earth_los_value(observer: [f64; 3], target: [f64; 3]) -> f64 {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let constraint =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_fixed("earth"), 0.0).unwrap();
        constraint
            .g(
                0.0,
                &state_at_position(observer),
                &state_at_position(target),
                &ctx,
            )
            .unwrap()
    }

    #[test]
    fn los_surface_endpoint_is_clear_when_segment_leaves_body() {
        let g = earth_los_value([7000.0, 0.0, 0.0], [6378.0, 0.0, 0.0]);

        assert!(g < 0.0, "outward surface contact must be clear, got {g}");
    }

    #[test]
    fn los_accepts_surface_endpoint_shifted_inside_by_rotation_roundoff() {
        let angle_rad: f64 = 0.37;
        let (sin_angle, cos_angle) = angle_rad.sin_cos();
        let roundoff_scale = 1.0 - 8.0 * f64::EPSILON;
        let target_radius = 6378.0 * roundoff_scale;
        let target = [target_radius * cos_angle, target_radius * sin_angle, 0.0];
        let observer = [7000.0 * cos_angle, 7000.0 * sin_angle, 0.0];

        let g = earth_los_value(observer, target);

        assert!(
            g < 0.0,
            "roundoff-shifted surface contact must be clear, got {g}"
        );
    }

    #[test]
    fn los_accepts_surface_roundoff_after_large_origin_translation() {
        let clearance_radius_km = 6378.137;
        let origin_km = 150_000_000.0;
        let transform = FrameTransform::from_translation([origin_km, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let observer = state_at_position([origin_km + 7000.0, 0.0, 0.0]);
        let surface = state_at_position([origin_km + clearance_radius_km, 0.0, 0.0]);
        let observer_bf = transform.apply(&observer);
        let surface_bf = transform.apply(&surface);
        let observer_position = [observer_bf[0], observer_bf[1], observer_bf[2]];
        let surface_position = [surface_bf[0], surface_bf[1], surface_bf[2]];

        assert!(
            norm3(surface_position) < clearance_radius_km,
            "fixture must reproduce large-origin cancellation inside the nominal surface"
        );
        let g = segment_occlusion_g(
            observer_position,
            surface_position,
            clearance_radius_km,
            transformed_position_error_km(&transform, &observer),
            transformed_position_error_km(&transform, &surface),
        )
        .expect("large-origin roundoff must not invalidate a surface endpoint");
        assert!(
            g < 0.0,
            "outward surface contact must remain clear, got {g}"
        );

        let interior = state_at_position([origin_km + clearance_radius_km - 0.001, 0.0, 0.0]);
        let interior_bf = transform.apply(&interior);
        let error = segment_occlusion_g(
            observer_position,
            [interior_bf[0], interior_bf[1], interior_bf[2]],
            clearance_radius_km,
            transformed_position_error_km(&transform, &observer),
            transformed_position_error_km(&transform, &interior),
        )
        .expect_err("a materially interior endpoint must still be rejected");
        assert!(error.to_string().contains("strictly inside"));
    }

    #[test]
    fn los_surface_endpoint_is_blocked_when_segment_crosses_body() {
        let g = earth_los_value([-7000.0, 0.0, 0.0], [6378.0, 0.0, 0.0]);

        assert!(g > 0.0, "a segment through Earth must be blocked, got {g}");
    }

    #[test]
    fn los_rejects_endpoint_strictly_inside_skimming_sphere() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let constraint =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_fixed("earth"), 100.0).unwrap();
        let observer = state_at_position([7000.0, 0.0, 0.0]);
        let target = state_at_position([6378.0, 0.0, 0.0]);

        let error = constraint.g(0.0, &observer, &target, &ctx).unwrap_err();

        assert!(error.to_string().contains("strictly inside"));
    }

    #[test]
    fn los_surface_endpoint_is_zero_at_limb_tangent() {
        let g = earth_los_value([6378.0, 1000.0, 0.0], [6378.0, 0.0, 0.0]);

        assert_eq!(g, 0.0);
    }

    #[test]
    fn los_satellite_pair_above_limb_is_clear() {
        let g = earth_los_value([12000.0, 0.0, 0.0], [0.0, 12000.0, 0.0]);

        assert!(g < 0.0, "high relay chord must clear Earth, got {g}");
    }

    #[test]
    fn los_opposing_satellite_pair_is_blocked() {
        let g = earth_los_value([7000.0, 0.0, 0.0], [-7000.0, 0.0, 0.0]);

        assert!(g > 0.0, "opposing LEO chord must cross Earth, got {g}");
    }

    #[test]
    fn los_stores_frame_pair() {
        let c =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_j2000("earth"), 0.0).unwrap();
        assert_eq!(c.source_frame, Frame::body_j2000("earth"));
        assert_eq!(c.body_frame, Frame::body_fixed("earth"));
    }

    #[test]
    fn los_propagates_frame_failure() {
        // Stub SPICE that returns errors.
        struct FailSpice;
        impl SpiceBackend for FailSpice {
            fn capabilities(&self) -> SpiceCapabilities {
                SpiceCapabilities::ALL
            }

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
        let c =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_j2000("earth"), 0.0).unwrap();
        let obs = [7000.0, 7000.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [-7000.0, 7000.0, 0.0, 0.0, 0.0, 0.0];
        let error = c.g(0.0, &obs, &tgt, &ctx).unwrap_err();
        assert!(error.to_string().contains("no spice"));
    }

    #[test]
    fn los_with_skimming_altitude() {
        let c =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_j2000("earth"), 100.0).unwrap();
        assert!((c.skimming_altitude_km - 100.0).abs() < 1e-10);
    }

    #[test]
    fn los_with_source_frame_override() {
        let c = LineOfSightConstraint::new("earth", 6378.0, Frame::sun_j2000(), 0.0).unwrap();
        assert_eq!(c.source_frame, Frame::sun_j2000());
        assert_eq!(c.body_frame, Frame::body_fixed("earth"));
    }

    #[test]
    fn los_g_in_frame_uses_aligned_input_frame_not_construction_source() {
        // Python AccessConstraint.line_of_sight hardcodes source_frame =
        // body_j2000(occulting body). When compute_access aligns heliocentric
        // endpoints to sun J2000 and calls g_in_frame, LOS must honor that
        // input frame — otherwise the Earth origin shift is skipped and a
        // chord that truly occults Earth is reported clear.
        struct HeliocentricSpice;
        impl SpiceBackend for HeliocentricSpice {
            fn capabilities(&self) -> SpiceCapabilities {
                SpiceCapabilities::ALL
            }
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
                Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
            }
            fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            }
            fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                let mut transform = [[0.0; 6]; 6];
                for (index, row) in transform.iter_mut().enumerate() {
                    row[index] = 1.0;
                }
                Ok(transform)
            }
            fn spkezr(
                &self,
                target: &str,
                _et: f64,
                _frame: &str,
                _abcorr: &str,
                observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                // Absolute heliocentric/SSB states — the frame tree walks
                // Sun and Earth as SSB children, so both (EARTH, SSB) and
                // (EARTH, SUN) must agree on Earth's offset.
                let state_of = |body: &str| -> [f64; 6] {
                    match body {
                        "EARTH" => [150_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "SUN" | "SSB" => [0.0; 6],
                        _ => [0.0; 6],
                    }
                };
                let t = state_of(target);
                let o = state_of(observer);
                Ok([
                    t[0] - o[0],
                    t[1] - o[1],
                    t[2] - o[2],
                    t[3] - o[3],
                    t[4] - o[4],
                    t[5] - o[5],
                ])
            }
        }

        let spice = HeliocentricSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        // Construction source matches the Python factory default (Earth J2000).
        let constraint =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_j2000("earth"), 0.0).unwrap();
        let earth_heliocentric = 150_000_000.0;
        let observer = state_at_position([earth_heliocentric + 7000.0, 0.0, 0.0]);
        let target = state_at_position([earth_heliocentric - 7000.0, 0.0, 0.0]);

        let wrong = constraint.g(0.0, &observer, &target, &ctx).unwrap();
        assert!(
            wrong < 0.0,
            "using the Earth-centered construction frame on heliocentric \
             states must falsely clear the chord, got {wrong}"
        );

        let correct = constraint
            .g_in_frame(0.0, &observer, &target, &Frame::sun_j2000(), &ctx)
            .unwrap();
        assert!(
            correct > 0.0,
            "g_in_frame must apply the Sun-centered origin shift and report \
             Earth occultation, got {correct}"
        );
    }

    #[test]
    fn los_name() {
        let c =
            LineOfSightConstraint::new("earth", 6378.0, Frame::body_j2000("earth"), 0.0).unwrap();
        assert_eq!(c.name(), "line_of_sight");
    }

    fn registry_with_probe(radius_km: f64) -> (BodyRegistry, BodyRegistryKey) {
        let mut registry = BodyRegistry::new();
        let key = registry
            .register_custom_body(
                CustomBody::new(
                    "Context Probe",
                    Some(9_234_567),
                    0.0,
                    radius_km,
                    EphemerisSource::Spice,
                )
                .expect("probe body should be valid"),
                RegistrationPolicy::RejectExisting,
            )
            .expect("probe body registration should succeed");
        (registry, key)
    }

    #[test]
    fn occlusion_resolves_identity_and_radius_from_evaluation_context() {
        let spice = NullSpice;
        let missing_registry = BodyRegistry::new();
        let missing_ctx = Context::new(&spice, &missing_registry);
        let (large_registry, key) = registry_with_probe(100.0);
        let large_ctx = Context::new(&spice, &large_registry);

        assert!(
            OcclusionConstraint::new_in(
                std::slice::from_ref(&key),
                Frame::body_fixed(&key),
                0.0,
                &missing_ctx,
            )
            .is_err()
        );
        let constraint = OcclusionConstraint::new_in(
            std::slice::from_ref(&key),
            Frame::body_fixed(&key),
            0.0,
            &large_ctx,
        )
        .expect("custom body must be visible through the caller context");

        let observer = [50.0, -200.0, 0.0, 0.0, 0.0, 0.0];
        let target = [50.0, 200.0, 0.0, 0.0, 0.0, 0.0];
        assert!(
            constraint
                .g(0.0, &observer, &target, &large_ctx)
                .expect("constraint evaluation should succeed")
                > 0.0,
            "the 100 km caller-context radius must block a segment passing at 50 km"
        );

        let (small_registry, _) = registry_with_probe(10.0);
        let small_ctx = Context::new(&spice, &small_registry);
        assert!(
            constraint
                .g(0.0, &observer, &target, &small_ctx)
                .expect("constraint evaluation should succeed")
                < 0.0,
            "evaluation must re-resolve the 10 km radius from its own context snapshot"
        );
        let error = constraint
            .g(0.0, &observer, &target, &missing_ctx)
            .unwrap_err();
        assert!(
            error
                .to_string()
                .contains("not found in context body registry")
        );
    }

    #[test]
    fn occlusion_allows_a_surface_endpoint_when_segment_leaves_body() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = bodies.get("earth").expect("default registry has Earth");
        let constraint = OcclusionConstraint::new_in(
            std::slice::from_ref(&earth.key),
            Frame::body_fixed("earth"),
            0.0,
            &ctx,
        )
        .unwrap();
        let observer = state_at_position([earth.radius_km + 500.0, 0.0, 0.0]);
        let target = state_at_position([earth.radius_km, 0.0, 0.0]);

        let g = constraint.g(0.0, &observer, &target, &ctx).unwrap();

        assert!(g < 0.0, "surface contact must not be occulted, got {g}");
    }

    #[test]
    fn occlusion_rejects_an_opaque_source_origin_instead_of_assuming_ssb_or_earth() {
        let source_frame = Frame::new(
            FrameOrigin::Opaque("undeclared_access_origin".to_string()),
            FrameAxes::Inertial(crate::environment::frames::InertialAxes::J2000),
        );
        assert!(
            OcclusionConstraint::new(&[], source_frame.clone(), 0.0).is_ok(),
            "an empty occluder list performs no frame transform"
        );
        let error = OcclusionConstraint::new(
            &[BodyRegistryKey::new("earth").expect("body key")],
            source_frame,
            0.0,
        )
        .err()
        .expect("opaque occlusion origins must not enter the ephemeris tree");

        assert!(error.to_string().contains("explicit ephemeris"), "{error}");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let obs = leo_observer();
        // Target directly below (along -R = nadir boresight direction)
        let tgt = [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let obs = leo_observer();
        // Target far off to the side (along +Y from observer, perpendicular to boresight)
        let tgt = [7000.0, 5000.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let obs = leo_observer();
        // Target directly below => both angles are 0 => inside
        let tgt = [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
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
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(
            g > 0.0,
            "10-deg along-track offset should exceed 5-deg along-track FOV, got g={g}"
        );
    }

    #[test]
    fn fov_rectangular_target_behind_sensor_returns_finite_cull() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 30.0_f64.to_radians(),
            along_track_rad: 30.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let obs = leo_observer();
        // Target above the observer (opposite to nadir boresight = +R direction)
        let tgt = [14000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert_eq!(g, f64::MAX, "target behind sensor must cull finitely");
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
        let c_nadir = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let g_nadir = c_nadir
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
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
        )
        .unwrap();
        let g_tilted = c_tilted
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert!(
            g_tilted < 0.0,
            "15-deg pitch should bring target into 10-deg FOV, got g={g_tilted}"
        );
    }

    #[test]
    fn fov_from_sensor_extracts_fields() {
        let sensor = SensorSpec::circular("test", 0.3).validate().unwrap();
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
    fn fov_coincident_positions_returns_finite_cull() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Circular {
            half_angle_rad: 10.0_f64.to_radians(),
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
        let obs = leo_observer();
        // Target at same position as observer
        let tgt = obs;
        let g = c
            .g(0.0, &obs, &tgt, &ctx)
            .expect("constraint evaluation should succeed");
        assert_eq!(g, f64::MAX, "coincident positions must cull finitely");
    }

    #[test]
    fn fov_name() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.1,
        };
        let c = FovConstraint::new(fov, PointingMode::Nadir).unwrap();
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
        let g = c
            .g(0.0, &[0.0; 6], &surface_target(), &ctx)
            .expect("constraint evaluation should succeed");
        assert!(g < 0.0, "sunlit target should satisfy Sunlit, got g={g}");
    }

    #[test]
    fn illumination_sunlit_violated_on_night_side() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Sun along -X: target on the far side of the body.
        let sun = FixedStateProvider::new([-1.5e8, 0.0, 0.0]);
        let c = IlluminationConstraint::new(IlluminationRequirement::Sunlit, Box::new(sun));
        let g = c
            .g(0.0, &[0.0; 6], &surface_target(), &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &[0.0; 6], &surface_target(), &ctx)
            .expect("constraint evaluation should succeed");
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
        let g = c
            .g(0.0, &[0.0; 6], &surface_target(), &ctx)
            .expect("constraint evaluation should succeed");
        assert_eq!(g, -f64::MAX);
    }

    #[test]
    fn illumination_propagates_provider_error() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let c = IlluminationConstraint::new(
            IlluminationRequirement::Sunlit,
            Box::new(FailingStateProvider),
        );
        let error = c.g(0.0, &[0.0; 6], &surface_target(), &ctx).unwrap_err();
        assert!(error.to_string().contains("provider failed"));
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
        let sensor = SensorSpec::circular("cam", 0.3).validate().unwrap();
        assert!(
            sensor_observation_constraints(&sensor, &BodyRegistryKey::from_static("earth"))
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn sensor_observation_constraints_maps_all_fields() {
        use crate::analysis::coverage::sensor::ObservationConstraints;
        let sensor = SensorSpec::circular("cam", 0.3)
            .with_constraints(ObservationConstraints {
                illumination: IlluminationRequirement::Sunlit,
                max_range_km: Some(1200.0),
                min_solar_exclusion_rad: Some(0.3),
            })
            .validate()
            .unwrap();
        let chain = sensor_observation_constraints(&sensor, &BodyRegistryKey::from_static("earth"))
            .unwrap();
        let names: Vec<&str> = chain.iter().map(|c| c.name()).collect();
        assert_eq!(names, vec!["range", "angular_separation", "illumination"]);
    }

    #[test]
    fn coverage_constraint_work_includes_every_asset_and_sensor_filter() {
        use crate::analysis::coverage::sensor::ObservationConstraints;

        let default_sensor = SensorSpec::circular("default", 0.3)
            .validate()
            .expect("default sensor must be valid");
        let filtered_sensor = SensorSpec::circular("filtered", 0.3)
            .with_constraints(ObservationConstraints {
                illumination: IlluminationRequirement::Sunlit,
                max_range_km: Some(1200.0),
                min_solar_exclusion_rad: Some(0.3),
            })
            .validate()
            .expect("filtered sensor must be valid");
        let supplied = CompositeConstraint::and(vec![
            Box::new(FixedConstraint::new(-1.0, "a")),
            Box::new(FixedConstraint::new(-1.0, "b")),
            Box::new(FixedConstraint::new(-1.0, "c")),
        ])
        .expect("supplied composite must be valid")
        .constraint_work()
        .expect("supplied work must be representable");

        let work = ConstraintWork::for_coverage([&default_sensor, &filtered_sensor], supplied)
            .expect("coverage work must be representable");

        assert_eq!(
            work.leaf_evaluations(),
            13,
            "default asset: FOV + horizon + 3 supplied; filtered asset: those plus 3 observation filters",
        );
    }

    #[test]
    fn constraint_work_enforces_the_canonical_leaf_limit() {
        let leaf = FixedConstraint::new(-1.0, "leaf");
        let exact = ConstraintWork::sum(std::iter::repeat_n(
            &leaf as &dyn AccessConstraint,
            crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE,
        ))
        .expect("the exact constraint leaf limit must be accepted");
        assert_eq!(
            exact.leaf_evaluations(),
            crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE
        );

        let error = ConstraintWork::sum(std::iter::repeat_n(
            &leaf as &dyn AccessConstraint,
            crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE + 1,
        ))
        .expect_err("limit plus one constraint leaf must be rejected");
        assert!(error.to_string().contains("constraint leaf count"));

        let sensor = SensorSpec::circular("coverage", 0.3).validate().unwrap();
        ConstraintWork::for_coverage(std::iter::repeat_n(&sensor, 2_000), ConstraintWork::zero())
            .expect("2,000 assets with two built-in leaves must be accepted");
        let error = ConstraintWork::for_coverage(
            std::iter::repeat_n(&sensor, 2_001),
            ConstraintWork::zero(),
        )
        .expect_err("coverage limit plus one must be rejected");
        assert!(error.to_string().contains("constraint leaf count"));
    }
}
