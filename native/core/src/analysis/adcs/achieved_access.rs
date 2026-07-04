//! Achieved-access assessment (M11): geometric access windows filtered by the
//! attitude the spacecraft actually flew (telemetry) instead of an assumed
//! nadir/LVLH pointing law.
//!
//! FROZEN conventions:
//! - Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`), single home `math/numerics/quaternion.rs`.
//! - Units: translational km, km/s; rotational SI (rad, rad/s).
//! - Epochs are ET seconds past J2000; telemetry times are seconds relative to
//!   `epoch0_et` (the named conversion point between the two time scales).
//! - Constraint switching function `g`: negative = access, positive = no
//!   access, zero = boundary; impls never panic and return `f64::INFINITY` on
//!   any backing failure (fail-safe: no access).
//!
//! FROZEN tier semantics (shared with [`compute_achieved_access`]):
//! - **geometric** = ideal pointing: the boresight flies the *commanded*
//!   attitude channel (`q_ref_bi`) exactly, with the declared FOV;
//! - **achieved** = the *true* attitude channel (`q_true_bi`) with the
//!   declared FOV;
//! - **within-budget** = the true attitude with the FOV shrunk by the
//!   declared pointing accuracy requirement (present only when the payload
//!   declares one).
//!
//! All tier window epochs share the telemetry epoch axis
//! (`epoch = epoch0_et + times_s`).

use std::sync::Arc;

use crate::{
    analysis::{
        access::{AccessConfig, AccessConstraint, AccessWindow, StateProvider, compute_access},
        adcs::telemetry::AdcsTelemetryView,
        coverage::scan::fov_boundary_offset,
    },
    dynamics::attitude::ReferenceOrbit,
    math::numerics::{
        math::{cross3, dot3, is_finite_vec3, norm3, normalize3, scale3, sub3},
        quaternion::{
            Quat, quat_error, quat_from_axis_angle, quat_mul, quat_normalize, quat_rotate_inv,
            quat_rotation_vector,
        },
    },
    mission::{fov::FovGeometry, spacecraft::PayloadSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Unit-vector norm tolerance for body axes (mirrors
/// `UNIT_VECTOR_TOLERANCE` in `mission/spacecraft.rs`).
const UNIT_VECTOR_TOLERANCE: f64 = 1.0e-9;

/// Maximum allowed |dot| between the boresight and reference body axes
/// (mirrors `AXIS_ORTHOGONALITY_TOLERANCE` in `mission/spacecraft.rs`).
const AXIS_ORTHOGONALITY_TOLERANCE: f64 = 1.0e-9;

/// Below this rotation-vector norm two attitude samples are treated as
/// identical and interpolation returns the left knot.
const INTERPOLATION_MIN_ANGLE_RAD: f64 = 1.0e-12;

/// Interval lengths at or below this are treated as zero and dropped by
/// [`interval_difference`].
const INTERVAL_ZERO_LENGTH_S: f64 = 1.0e-12;

// ---------------------------------------------------------------------------
// Attitude sources
// ---------------------------------------------------------------------------

/// A queryable body-to-inertial attitude history.
///
/// Returns the unit scalar-first Hamilton quaternion `q_BI` at the requested
/// epoch (`v_I = C_BI(q) v_B`), or `None` when the attitude is unavailable
/// (epoch outside the source's span, degenerate data).
///
/// Consumers are fail-safe: `None` maps to a switching-function value of
/// `f64::INFINITY` (no access), mirroring the never-panic rule of
/// [`AccessConstraint`] in `analysis/access/constraint.rs`.
pub trait AttitudeSource: Send + Sync {
    /// Body-to-inertial quaternion at `epoch_et`, or `None` when unavailable.
    fn q_bi_at(&self, epoch_et: f64) -> Option<Quat>;
}

/// Which telemetry attitude channel a [`TelemetryAttitudeSource`] samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttitudeChannel {
    /// The truth attitude channel (`q_true_bi`).
    True,
    /// The commanded/reference attitude channel (`q_ref_bi`).
    Commanded,
}

/// [`AttitudeSource`] backed by an [`AdcsTelemetryView`] channel.
///
/// Telemetry times are seconds relative to `epoch0_et`; queries are in ET
/// seconds past J2000 (the constructor is the named conversion point:
/// `epoch = epoch0_et + t_s`).
///
/// Between samples the attitude is interpolated **geodesically**: the
/// canonical (shortest-arc) relative rotation between the bracketing knots is
/// scaled by the fractional time and applied on the right of the left knot.
/// This is EXACT for constant-rate single-axis motion (e.g. an ideal nadir
/// pointing law over a circular orbit), which the closed-form milestone tests
/// rely on.
pub struct TelemetryAttitudeSource {
    times_et: Vec<f64>,
    quats: Vec<Quat>,
}

impl TelemetryAttitudeSource {
    /// Build from a telemetry view, selecting the attitude `channel` and
    /// anchoring relative telemetry times at `epoch0_et`.
    pub fn new(
        view: &AdcsTelemetryView,
        channel: AttitudeChannel,
        epoch0_et: f64,
    ) -> LeibnizResult<Self> {
        // Guarantees non-empty, finite, strictly increasing times_s and
        // unit-ish quaternion channels parallel to times_s.
        view.validate()?;
        if !epoch0_et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TelemetryAttitudeSource: epoch0_et must be finite, got {epoch0_et}",
            )));
        }
        let times_et: Vec<f64> = view.times_s.iter().map(|&t| epoch0_et + t).collect();
        let raw = match channel {
            AttitudeChannel::True => &view.q_true_bi,
            AttitudeChannel::Commanded => &view.q_ref_bi,
        };
        let mut quats = Vec::with_capacity(raw.len());
        for (i, &q) in raw.iter().enumerate() {
            let unit = quat_normalize(q).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "TelemetryAttitudeSource: attitude sample {i} has a degenerate \
                     (zero or non-finite) quaternion norm",
                ))
            })?;
            quats.push(unit);
        }
        Ok(Self { times_et, quats })
    }
}

impl AttitudeSource for TelemetryAttitudeSource {
    fn q_bi_at(&self, epoch_et: f64) -> Option<Quat> {
        if !epoch_et.is_finite() {
            return None;
        }
        let first = *self.times_et.first()?;
        let last = *self.times_et.last()?;
        // Inclusive bounds: both endpoints are valid query epochs.
        if epoch_et < first || epoch_et > last {
            return None;
        }
        // First index whose knot time is >= epoch_et (in [0, len - 1] given
        // the bounds check above).
        let idx = self.times_et.partition_point(|&t| t < epoch_et);
        if self.times_et[idx] == epoch_et {
            // Exact knot hit: return the stored sample bitwise.
            return Some(self.quats[idx]);
        }
        // Strictly inside the bracketing pair (idx >= 1 since epoch > first).
        let t0 = self.times_et[idx - 1];
        let t1 = self.times_et[idx];
        let q0 = self.quats[idx - 1];
        let q1 = self.quats[idx];
        let u = (epoch_et - t0) / (t1 - t0);
        // Shortest-arc relative rotation (quat_error canonicalizes).
        let dq = quat_error(q0, q1);
        let rv = quat_rotation_vector(dq);
        let angle = norm3(rv);
        if angle < INTERPOLATION_MIN_ANGLE_RAD {
            return Some(q0);
        }
        let axis = scale3(rv, 1.0 / angle);
        // Fail-safe: any construction failure or non-finite intermediate
        // yields None (consumers map it to "no access").
        let step = quat_from_axis_angle(axis, angle * u).ok()?;
        let q = quat_mul(q0, step);
        if !q.iter().all(|c| c.is_finite()) {
            return None;
        }
        quat_normalize(q)
    }
}

// ---------------------------------------------------------------------------
// State providers
// ---------------------------------------------------------------------------

/// [`StateProvider`] for a fixed inertial state `[x, y, z, vx, vy, vz]`
/// (km, km/s, J2000).
pub struct FixedTargetProvider {
    state: [f64; 6],
}

impl FixedTargetProvider {
    /// Build from a fixed J2000 state (km, km/s).
    pub fn new(state: [f64; 6]) -> LeibnizResult<Self> {
        if state.iter().any(|c| !c.is_finite()) {
            return Err(LeibnizError::validation(format!(
                "FixedTargetProvider: state components must be finite, got {state:?}",
            )));
        }
        Ok(Self { state })
    }
}

impl StateProvider for FixedTargetProvider {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(self.state)
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

/// [`StateProvider`] adapter over a [`ReferenceOrbit`] whose internal clock is
/// seconds relative to `epoch0_et` (km, km/s, J2000).
pub struct ReferenceOrbitProvider {
    orbit: ReferenceOrbit,
    epoch0_et: f64,
}

impl ReferenceOrbitProvider {
    /// Build from a validated reference orbit anchored at `epoch0_et`.
    pub fn new(orbit: ReferenceOrbit, epoch0_et: f64) -> LeibnizResult<Self> {
        if !epoch0_et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "ReferenceOrbitProvider: epoch0_et must be finite, got {epoch0_et}",
            )));
        }
        orbit.validate()?;
        Ok(Self { orbit, epoch0_et })
    }
}

impl StateProvider for ReferenceOrbitProvider {
    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let t = epoch_et - self.epoch0_et;
        let (r, v) = self.orbit.state_at(t)?;
        Ok([r[0], r[1], r[2], v[0], v[1], v[2]])
    }

    fn time_bounds(&self) -> (f64, f64) {
        match &self.orbit {
            ReferenceOrbit::Kepler { .. } => (f64::NEG_INFINITY, f64::INFINITY),
            ReferenceOrbit::Sampled(trajectory) => {
                let times = trajectory.times();
                match (times.first(), times.last()) {
                    (Some(&first), Some(&last)) => (self.epoch0_et + first, self.epoch0_et + last),
                    // Unreachable for a validated trajectory; fail-safe empty.
                    _ => (f64::NEG_INFINITY, f64::INFINITY),
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Body-frame FOV constraint
// ---------------------------------------------------------------------------

/// [`AccessConstraint`] that checks the target against a payload FOV fixed in
/// the BODY frame, using an [`AttitudeSource`] (flown or commanded attitude)
/// instead of an assumed pointing law.
///
/// The boresight and optional reference axis are unit vectors in the body
/// frame; the attitude source supplies `q_BI` (scalar-first Hamilton,
/// body-to-inertial) at each query epoch. Missing attitude coverage yields
/// `f64::INFINITY` (fail-safe: no access).
pub struct BodyFovConstraint {
    fov: FovGeometry,
    boresight_b: [f64; 3],
    reference_b: Option<[f64; 3]>,
    attitude: Arc<dyn AttitudeSource>,
}

impl BodyFovConstraint {
    /// Build from explicit FOV geometry and body-frame axes.
    ///
    /// `boresight_b` must be a finite unit vector; `reference_b` (when
    /// provided) must be a finite unit vector orthogonal to the boresight and
    /// is REQUIRED for rectangular FOVs (it fills the along-track slot of the
    /// sensor frame). Angle bounds mirror `PayloadSpec::validate` exactly:
    /// each half-angle must lie in the open interval (0, pi/2).
    pub fn new(
        fov: FovGeometry,
        boresight_b: [f64; 3],
        reference_b: Option<[f64; 3]>,
        attitude: Arc<dyn AttitudeSource>,
    ) -> LeibnizResult<Self> {
        validate_unit_axis(boresight_b, "BodyFovConstraint boresight_b")?;
        if let Some(reference_b) = reference_b {
            validate_unit_axis(reference_b, "BodyFovConstraint reference_b")?;
            let axis_dot = dot3(boresight_b, reference_b);
            if axis_dot.abs() > AXIS_ORTHOGONALITY_TOLERANCE {
                return Err(LeibnizError::validation(format!(
                    "BodyFovConstraint reference_b must be orthogonal to boresight_b, \
                     got dot product {axis_dot}",
                )));
            }
        }
        // Mirror the FOV angle bounds of PayloadSpec::validate
        // (native/core/src/mission/spacecraft.rs) exactly.
        match fov {
            FovGeometry::Circular { half_angle_rad } => {
                require_fov_angle(half_angle_rad, "half_angle_rad")?;
            }
            FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => {
                require_fov_angle(cross_track_rad, "cross_track_rad")?;
                require_fov_angle(along_track_rad, "along_track_rad")?;
                if reference_b.is_none() {
                    return Err(LeibnizError::validation(
                        "BodyFovConstraint: a Rectangular FOV requires reference_b \
                         (the along-track body axis) to be provided",
                    ));
                }
            }
        }
        Ok(Self {
            fov,
            boresight_b,
            reference_b,
            attitude,
        })
    }

    /// Build from a mission [`PayloadSpec`] (requires boresight and FOV to be
    /// declared on the payload).
    pub fn from_payload(
        payload: &PayloadSpec,
        attitude: Arc<dyn AttitudeSource>,
    ) -> LeibnizResult<Self> {
        let (fov, boresight_b, reference_b) = payload_axes(payload)?;
        Self::new(fov, boresight_b, reference_b, attitude)
    }

    /// Build from a mission [`PayloadSpec`] but with an explicit FOV override
    /// (e.g. the accuracy-shrunk within-budget FOV) in place of the declared
    /// one. The boresight/reference extraction and its canonical
    /// "payload '...' has no ... declared" errors live in [`payload_axes`], the
    /// single home shared with [`Self::from_payload`].
    pub fn from_payload_with_fov(
        payload: &PayloadSpec,
        fov: FovGeometry,
        attitude: Arc<dyn AttitudeSource>,
    ) -> LeibnizResult<Self> {
        let (_declared_fov, boresight_b, reference_b) = payload_axes(payload)?;
        Self::new(fov, boresight_b, reference_b, attitude)
    }
}

/// Extract the `(fov, boresight_b, reference_b)` axes a [`BodyFovConstraint`]
/// needs from a mission [`PayloadSpec`], with the canonical
/// "payload '...' has no boresight_b/fov declared" error messages. Single home
/// for payload axis extraction, shared by [`BodyFovConstraint::from_payload`],
/// [`BodyFovConstraint::from_payload_with_fov`] and the within-budget tier.
fn payload_axes(
    payload: &PayloadSpec,
) -> LeibnizResult<(FovGeometry, [f64; 3], Option<[f64; 3]>)> {
    let Some(boresight_b) = payload.boresight_b() else {
        return Err(LeibnizError::validation(format!(
            "payload '{}' has no boresight_b declared; BodyFovConstraint requires it",
            payload.name(),
        )));
    };
    let Some(fov) = payload.fov() else {
        return Err(LeibnizError::validation(format!(
            "payload '{}' has no fov declared; BodyFovConstraint requires it",
            payload.name(),
        )));
    };
    Ok((fov, boresight_b, payload.reference_b()))
}

impl AccessConstraint for BodyFovConstraint {
    /// NEVER panics: any degenerate geometry or missing attitude coverage
    /// returns `f64::INFINITY` (no access).
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], _ctx: &Context<'_>) -> f64 {
        let dir_j2000 = sub3(
            [target[0], target[1], target[2]],
            [observer[0], observer[1], observer[2]],
        );
        if !is_finite_vec3(dir_j2000) || norm3(dir_j2000) < 1e-15 {
            return f64::INFINITY;
        }
        let Some(q) = self.attitude.q_bi_at(epoch_et) else {
            return f64::INFINITY;
        };
        // Inertial into body frame.
        let dir_b = quat_rotate_inv(q, dir_j2000);
        // Canonical scan sensor frame: boresight is [-1, 0, 0]
        // (see `fov_boundary_offset` in analysis/coverage/scan.rs).
        let x_axis = scale3(self.boresight_b, -1.0);
        // Index 1 is the ALONG-track slot of the rectangular test: the
        // reference axis when declared, else a deterministic orthonormal
        // completion (circular result is completion-invariant).
        let y_axis = match self.reference_b {
            Some(reference_b) => reference_b,
            None => match orthonormal_completion(self.boresight_b) {
                Some(axis) => axis,
                None => return f64::INFINITY,
            },
        };
        let z_axis = cross3(x_axis, y_axis);
        let dir_sensor = [
            dot3(x_axis, dir_b),
            dot3(y_axis, dir_b),
            dot3(z_axis, dir_b),
        ];
        if !is_finite_vec3(dir_sensor) {
            return f64::INFINITY;
        }
        fov_boundary_offset(dir_sensor, self.fov)
    }

    fn name(&self) -> &str {
        "body_fov"
    }
}

/// Finite unit vector within [`UNIT_VECTOR_TOLERANCE`].
fn validate_unit_axis(vector: [f64; 3], what: &str) -> LeibnizResult<()> {
    if !is_finite_vec3(vector) {
        return Err(LeibnizError::validation(format!(
            "{what} components must be finite, got {vector:?}",
        )));
    }
    let norm = norm3(vector);
    if (norm - 1.0).abs() > UNIT_VECTOR_TOLERANCE {
        return Err(LeibnizError::validation(format!(
            "{what} must be a unit vector, got norm {norm}",
        )));
    }
    Ok(())
}

/// FOV half-angle bound mirroring `PayloadSpec::validate`: open (0, pi/2).
fn require_fov_angle(angle_rad: f64, what: &str) -> LeibnizResult<()> {
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad >= std::f64::consts::FRAC_PI_2 {
        return Err(LeibnizError::validation(format!(
            "BodyFovConstraint {what} must be in the open interval (0, pi/2), got {angle_rad}",
        )));
    }
    Ok(())
}

/// Deterministic unit vector orthogonal to `boresight_b`: pick the standard
/// basis vector with the smallest |dot| against the boresight, Gram-Schmidt,
/// normalize.
fn orthonormal_completion(boresight_b: [f64; 3]) -> Option<[f64; 3]> {
    const CANDIDATES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut best = CANDIDATES[0];
    let mut best_dot = f64::INFINITY;
    for candidate in CANDIDATES {
        let d = dot3(candidate, boresight_b).abs();
        if d < best_dot {
            best_dot = d;
            best = candidate;
        }
    }
    let projection = scale3(boresight_b, dot3(best, boresight_b));
    normalize3(sub3(best, projection))
}

// Compile-time Send + Sync enforcement, mirroring the const block in
// `analysis/access/constraint.rs` (the shared file is not edited by M11).
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<BodyFovConstraint>();
    assert_send_sync::<TelemetryAttitudeSource>();
    assert_send_sync::<FixedTargetProvider>();
    assert_send_sync::<ReferenceOrbitProvider>();
};

// ---------------------------------------------------------------------------
// FOV / interval helpers
// ---------------------------------------------------------------------------

/// Shrink a FOV geometry by an angular margin (rad), e.g. to model a pointing
/// accuracy budget eating into the usable field of view.
///
/// The margin is subtracted from the circular half-angle, or from BOTH
/// rectangular half-angles; every shrunk angle must stay strictly positive.
pub fn shrink_fov(fov: FovGeometry, margin_rad: f64) -> LeibnizResult<FovGeometry> {
    if !margin_rad.is_finite() || margin_rad < 0.0 {
        return Err(LeibnizError::validation(format!(
            "shrink_fov: margin_rad must be finite and non-negative, got {margin_rad}",
        )));
    }
    let shrunk = match fov {
        FovGeometry::Circular { half_angle_rad } => FovGeometry::Circular {
            half_angle_rad: half_angle_rad - margin_rad,
        },
        FovGeometry::Rectangular {
            cross_track_rad,
            along_track_rad,
        } => FovGeometry::Rectangular {
            cross_track_rad: cross_track_rad - margin_rad,
            along_track_rad: along_track_rad - margin_rad,
        },
    };
    let strictly_positive = match shrunk {
        FovGeometry::Circular { half_angle_rad } => half_angle_rad > 0.0,
        FovGeometry::Rectangular {
            cross_track_rad,
            along_track_rad,
        } => cross_track_rad > 0.0 && along_track_rad > 0.0,
    };
    if !strictly_positive {
        return Err(LeibnizError::validation(format!(
            "shrink_fov: margin {margin_rad} rad consumes the entire FOV {fov:?}; \
             the within-budget field of view must stay strictly positive",
        )));
    }
    Ok(shrunk)
}

/// Set difference `a \ b` over chronological, disjoint interval lists
/// `(start, end)` (as produced by `compute_access`); segments of length at
/// most [`INTERVAL_ZERO_LENGTH_S`] are treated as zero and dropped.
pub(crate) fn interval_difference(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(a_start, a_end) in a {
        let mut cursor = a_start;
        for &(b_start, b_end) in b {
            if b_end <= cursor {
                continue;
            }
            if b_start >= a_end {
                break;
            }
            if b_start > cursor {
                let segment_end = b_start.min(a_end);
                if segment_end - cursor > INTERVAL_ZERO_LENGTH_S {
                    out.push((cursor, segment_end));
                }
            }
            cursor = cursor.max(b_end);
            if cursor >= a_end {
                break;
            }
        }
        if a_end - cursor > INTERVAL_ZERO_LENGTH_S {
            out.push((cursor, a_end));
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Achieved-access report + computation
// ---------------------------------------------------------------------------

/// Result of an achieved-access assessment: geometric (ideal-pointing)
/// windows, achieved (flown-attitude) windows, optional budget-shrunk windows,
/// and the intervals/duration lost to pointing.
#[derive(Debug, Clone)]
pub struct AchievedAccessReport {
    /// Ideal-pointing (commanded attitude channel) access windows.
    pub geometric: Vec<AccessWindow>,
    /// Access windows achieved with the flown (true) attitude.
    pub achieved: Vec<AccessWindow>,
    /// Achieved windows re-evaluated with the FOV shrunk by the pointing
    /// accuracy budget, when a pointing requirement is declared.
    pub within_budget: Option<Vec<AccessWindow>>,
    /// Geometric-minus-achieved intervals `(start_et, end_et)`.
    pub lost_intervals_et: Vec<(f64, f64)>,
    /// Total duration lost to pointing, seconds.
    pub lost_duration_s: f64,
    /// Achieved / geometric duration ratio, when geometric duration is nonzero.
    pub efficiency: Option<f64>,
}

/// Compute the achieved-access report for a payload over a telemetry span.
///
/// FROZEN tier semantics (see the module header): **geometric** = ideal
/// pointing (the commanded channel flown exactly), **achieved** = the true
/// attitude, **within-budget** = the true attitude with the FOV shrunk by the
/// declared pointing accuracy requirement. All window epochs share the
/// telemetry epoch axis (`epoch = epoch0_et + times_s`).
///
/// `time_span` is `(start_et, end_et)` in ET seconds past J2000 and must lie
/// inside the telemetry epoch span; `epoch0_et` anchors the relative
/// telemetry clock; `extra_constraints` are ANDed into every tier.
#[allow(clippy::too_many_arguments)] // FROZEN M11 signature (mirrors compute_access + telemetry).
pub fn compute_achieved_access(
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    payload: &PayloadSpec,
    telemetry: &AdcsTelemetryView,
    epoch0_et: f64,
    time_span: (f64, f64),
    sample_step_s: f64,
    extra_constraints: &[&dyn AccessConstraint],
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> LeibnizResult<AchievedAccessReport> {
    telemetry.validate()?;
    payload.validate()?;
    if !time_span.0.is_finite() || !time_span.1.is_finite() || time_span.0 >= time_span.1 {
        return Err(LeibnizError::validation(format!(
            "compute_achieved_access: time_span must be finite with start < end, got {time_span:?}",
        )));
    }
    if !epoch0_et.is_finite() {
        return Err(LeibnizError::validation(format!(
            "compute_achieved_access: epoch0_et must be finite, got {epoch0_et}",
        )));
    }
    // telemetry.validate() guarantees non-empty times_s.
    let telemetry_start_et = epoch0_et + telemetry.times_s[0];
    let telemetry_end_et = epoch0_et + telemetry.times_s[telemetry.times_s.len() - 1];
    if time_span.0 < telemetry_start_et || time_span.1 > telemetry_end_et {
        return Err(LeibnizError::validation(format!(
            "compute_achieved_access: the telemetry attitude source covers epochs \
             [{telemetry_start_et}, {telemetry_end_et}] and cannot cover the requested \
             time_span {time_span:?}",
        )));
    }

    let commanded: Arc<dyn AttitudeSource> = Arc::new(TelemetryAttitudeSource::new(
        telemetry,
        AttitudeChannel::Commanded,
        epoch0_et,
    )?);
    let true_source: Arc<dyn AttitudeSource> = Arc::new(TelemetryAttitudeSource::new(
        telemetry,
        AttitudeChannel::True,
        epoch0_et,
    )?);

    // Geometric tier: ideal pointing (the boresight flies the commanded
    // attitude exactly) with the declared FOV. from_payload also enforces
    // that boresight and FOV are declared on the payload.
    let geometric_constraint = BodyFovConstraint::from_payload(payload, Arc::clone(&commanded))?;
    // Achieved tier: the true attitude with the declared FOV.
    let achieved_constraint = BodyFovConstraint::from_payload(payload, Arc::clone(&true_source))?;

    let run_tier = |tier: &BodyFovConstraint| -> LeibnizResult<Vec<AccessWindow>> {
        let mut constraints: Vec<&dyn AccessConstraint> =
            Vec::with_capacity(1 + extra_constraints.len());
        constraints.push(tier);
        constraints.extend_from_slice(extra_constraints);
        compute_access(
            observer,
            target,
            &constraints,
            time_span,
            sample_step_s,
            config,
            ctx,
        )
    };

    let geometric = run_tier(&geometric_constraint)?;
    let achieved = run_tier(&achieved_constraint)?;

    // Within-budget tier: true attitude, FOV shrunk by the declared pointing
    // accuracy requirement (only when the payload declares one).
    let within_budget = match payload.pointing() {
        Some(pointing) => {
            // Reuse the canonical payload extraction for the declared FOV, then
            // route the shrunk FOV through the same axis/error path as the
            // plain tiers (`from_payload_with_fov`).
            let (fov, _, _) = payload_axes(payload)?;
            let shrunk = shrink_fov(fov, pointing.accuracy_rad())?;
            let budget_constraint = BodyFovConstraint::from_payload_with_fov(
                payload,
                shrunk,
                Arc::clone(&true_source),
            )?;
            Some(run_tier(&budget_constraint)?)
        }
        None => None,
    };

    let geometric_intervals: Vec<(f64, f64)> = geometric
        .iter()
        .map(|w| (w.start_epoch_et, w.end_epoch_et))
        .collect();
    let achieved_intervals: Vec<(f64, f64)> = achieved
        .iter()
        .map(|w| (w.start_epoch_et, w.end_epoch_et))
        .collect();
    let lost_intervals_et = interval_difference(&geometric_intervals, &achieved_intervals);
    let lost_duration_s: f64 = lost_intervals_et.iter().map(|(s, e)| e - s).sum();

    let geometric_total_s: f64 = geometric_intervals.iter().map(|(s, e)| e - s).sum();
    let achieved_total_s: f64 = achieved_intervals.iter().map(|(s, e)| e - s).sum();
    let efficiency = if geometric_total_s > 0.0 {
        Some(achieved_total_s / geometric_total_s)
    } else {
        None
    };

    Ok(AchievedAccessReport {
        geometric,
        achieved,
        within_budget,
        lost_intervals_et,
        lost_duration_s,
        efficiency,
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        math::numerics::quaternion::{QUAT_IDENTITY, quat_canonicalize},
    };

    // -----------------------------------------------------------------------
    // Test context (mock SPICE; BodyFovConstraint never consults it).
    // -----------------------------------------------------------------------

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

    fn two_sample_view(q0: Quat, q1: Quat) -> AdcsTelemetryView {
        AdcsTelemetryView {
            times_s: vec![0.0, 1.0],
            q_true_bi: vec![q0, q1],
            q_ref_bi: vec![q0, q1],
            omega_true_b_rad_s: vec![[0.0; 3]; 2],
            ..Default::default()
        }
    }

    // -----------------------------------------------------------------------
    // (a) Geodesic midpoint interpolation
    // -----------------------------------------------------------------------

    #[test]
    fn midpoint_interpolation_between_90_degree_samples_gives_45_degrees() {
        let q0 = QUAT_IDENTITY;
        let q1 = quat_from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2).unwrap();
        let source = two_sample_view(q0, q1);
        let source = TelemetryAttitudeSource::new(&source, AttitudeChannel::True, 0.0).unwrap();

        let expected = quat_from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_4).unwrap();
        let q = source.q_bi_at(0.5).expect("midpoint must be covered");
        let q = quat_canonicalize(q);
        let expected = quat_canonicalize(expected);
        for i in 0..4 {
            assert!(
                (q[i] - expected[i]).abs() <= 1e-12,
                "component {i}: got {}, expected {}",
                q[i],
                expected[i],
            );
        }
    }

    // -----------------------------------------------------------------------
    // (b) Span bounds + exact-knot behavior
    // -----------------------------------------------------------------------

    #[test]
    fn q_bi_at_none_outside_span_some_at_endpoints_and_bitwise_at_knots() {
        let q0 = QUAT_IDENTITY;
        let q1 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.3).unwrap();
        let view = two_sample_view(q0, q1);
        let source = TelemetryAttitudeSource::new(&view, AttitudeChannel::True, 10.0).unwrap();

        // Strictly outside the [10, 11] epoch span.
        assert!(source.q_bi_at(10.0 - 1e-9).is_none());
        assert!(source.q_bi_at(11.0 + 1e-9).is_none());
        assert!(source.q_bi_at(f64::NAN).is_none());

        // Inclusive endpoints.
        assert!(source.q_bi_at(10.0).is_some());
        assert!(source.q_bi_at(11.0).is_some());

        // Exact-knot epochs return the stored (normalized) sample bitwise.
        let expected0 = quat_normalize(q0).unwrap();
        let expected1 = quat_normalize(q1).unwrap();
        let got0 = source.q_bi_at(10.0).unwrap();
        let got1 = source.q_bi_at(11.0).unwrap();
        for i in 0..4 {
            assert_eq!(
                got0[i].to_bits(),
                expected0[i].to_bits(),
                "knot 0, component {i}"
            );
            assert_eq!(
                got1[i].to_bits(),
                expected1[i].to_bits(),
                "knot 1, component {i}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // (c) Constructor rejections
    // -----------------------------------------------------------------------

    #[test]
    fn constructor_rejects_degenerate_quaternion_sample_and_non_finite_epoch0() {
        let mut view = two_sample_view(QUAT_IDENTITY, QUAT_IDENTITY);
        view.q_true_bi[1] = [0.0, 0.0, 0.0, 0.0];
        assert!(matches!(
            TelemetryAttitudeSource::new(&view, AttitudeChannel::True, 0.0),
            Err(LeibnizError::Validation(_)),
        ));

        let view = two_sample_view(QUAT_IDENTITY, QUAT_IDENTITY);
        assert!(matches!(
            TelemetryAttitudeSource::new(&view, AttitudeChannel::True, f64::NAN),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            TelemetryAttitudeSource::new(&view, AttitudeChannel::Commanded, f64::INFINITY),
            Err(LeibnizError::Validation(_)),
        ));
    }

    // -----------------------------------------------------------------------
    // (d) shrink_fov
    // -----------------------------------------------------------------------

    #[test]
    fn shrink_fov_circular_and_rectangular_and_rejections() {
        // Circular 0.3 - 0.1 = 0.2 within 1e-15.
        let shrunk = shrink_fov(
            FovGeometry::Circular {
                half_angle_rad: 0.3,
            },
            0.1,
        )
        .unwrap();
        match shrunk {
            FovGeometry::Circular { half_angle_rad } => {
                assert!((half_angle_rad - 0.2).abs() <= 1e-15);
            }
            other => panic!("expected circular, got {other:?}"),
        }

        // Margin equal to the half-angle errors.
        assert!(matches!(
            shrink_fov(
                FovGeometry::Circular {
                    half_angle_rad: 0.3,
                },
                0.3,
            ),
            Err(LeibnizError::Validation(_)),
        ));

        // Rectangular shrinks both axes.
        let shrunk = shrink_fov(
            FovGeometry::Rectangular {
                cross_track_rad: 0.4,
                along_track_rad: 0.25,
            },
            0.05,
        )
        .unwrap();
        match shrunk {
            FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => {
                assert!((cross_track_rad - 0.35).abs() <= 1e-15);
                assert!((along_track_rad - 0.2).abs() <= 1e-15);
            }
            other => panic!("expected rectangular, got {other:?}"),
        }

        // Non-finite / negative margins are rejected.
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.3,
        };
        assert!(matches!(
            shrink_fov(fov, f64::NAN),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            shrink_fov(fov, -0.1),
            Err(LeibnizError::Validation(_)),
        ));
    }

    // -----------------------------------------------------------------------
    // (e) BodyFovConstraint construction rejections
    // -----------------------------------------------------------------------

    fn identity_source() -> Arc<dyn AttitudeSource> {
        let view = two_sample_view(QUAT_IDENTITY, QUAT_IDENTITY);
        Arc::new(TelemetryAttitudeSource::new(&view, AttitudeChannel::True, 0.0).unwrap())
    }

    #[test]
    fn body_fov_constraint_new_rejects_bad_axes_and_missing_reference() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.3,
        };
        // Non-unit boresight.
        assert!(matches!(
            BodyFovConstraint::new(fov, [2.0, 0.0, 0.0], None, identity_source()),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-orthogonal reference.
        assert!(matches!(
            BodyFovConstraint::new(
                fov,
                [1.0, 0.0, 0.0],
                Some([1.0, 0.0, 0.0]),
                identity_source(),
            ),
            Err(LeibnizError::Validation(_)),
        ));
        // Rectangular without a reference axis.
        let rect = FovGeometry::Rectangular {
            cross_track_rad: 0.2,
            along_track_rad: 0.1,
        };
        let err = match BodyFovConstraint::new(rect, [1.0, 0.0, 0.0], None, identity_source()) {
            Err(err) => err,
            Ok(_) => panic!("rectangular FOV without reference must be rejected"),
        };
        assert!(
            err.to_string().contains("reference_b"),
            "error must name the missing reference_b: {err}",
        );
    }

    #[test]
    fn from_payload_errors_name_the_missing_field() {
        let attitude = identity_source();

        // Missing boresight.
        let payload = PayloadSpec::new("camera").unwrap();
        let err = match BodyFovConstraint::from_payload(&payload, Arc::clone(&attitude)) {
            Err(err) => err,
            Ok(_) => panic!("payload without boresight must be rejected"),
        };
        assert!(
            err.to_string().contains("boresight_b") && err.to_string().contains("camera"),
            "error must name the payload and the missing boresight: {err}",
        );

        // Missing FOV.
        let payload = PayloadSpec::new("camera")
            .unwrap()
            .with_boresight([1.0, 0.0, 0.0])
            .unwrap();
        let err = match BodyFovConstraint::from_payload(&payload, attitude) {
            Err(err) => err,
            Ok(_) => panic!("payload without fov must be rejected"),
        };
        assert!(
            err.to_string().contains("fov") && err.to_string().contains("camera"),
            "error must name the payload and the missing fov: {err}",
        );
    }

    // -----------------------------------------------------------------------
    // (f) g fail-safe + hand-built geometry
    // -----------------------------------------------------------------------

    #[test]
    fn g_returns_infinity_when_attitude_missing_and_when_observer_equals_target() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.3,
        };
        let constraint =
            BodyFovConstraint::new(fov, [1.0, 0.0, 0.0], None, identity_source()).unwrap();

        let observer = [0.0; 6];
        let target = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0];

        // Attitude source covers [0, 1]; epoch 50 is outside.
        assert_eq!(constraint.g(50.0, &observer, &target, &ctx), f64::INFINITY);

        // Observer == target: degenerate direction.
        assert_eq!(constraint.g(0.5, &observer, &observer, &ctx), f64::INFINITY);
    }

    #[test]
    fn g_along_boresight_equals_minus_half_angle() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let half_angle_rad = 0.3;
        let constraint = BodyFovConstraint::new(
            FovGeometry::Circular { half_angle_rad },
            [1.0, 0.0, 0.0],
            None,
            identity_source(),
        )
        .unwrap();

        // Identity attitude, boresight +x, target on the +x axis: angular
        // offset zero, so g = -half_angle.
        let observer = [0.0; 6];
        let target = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = constraint.g(0.5, &observer, &target, &ctx);
        assert!(
            (g - (-half_angle_rad)).abs() <= 1e-12,
            "expected g = -{half_angle_rad}, got {g}",
        );
    }

    // -----------------------------------------------------------------------
    // (g) interval_difference exact cases
    // -----------------------------------------------------------------------

    #[test]
    fn interval_difference_exact_cases() {
        // Disjoint: unchanged.
        let a = [(0.0, 10.0)];
        let b = [(20.0, 30.0)];
        assert_eq!(interval_difference(&a, &b), vec![(0.0, 10.0)]);

        // Fully covered: empty.
        let b = [(-5.0, 15.0)];
        assert_eq!(interval_difference(&a, &b), Vec::<(f64, f64)>::new());

        // Partial overlap on the left.
        let b = [(-5.0, 4.0)];
        assert_eq!(interval_difference(&a, &b), vec![(4.0, 10.0)]);

        // Partial overlap on the right.
        let b = [(6.0, 15.0)];
        assert_eq!(interval_difference(&a, &b), vec![(0.0, 6.0)]);

        // b window nested in a: splits in two.
        let b = [(3.0, 7.0)];
        assert_eq!(interval_difference(&a, &b), vec![(0.0, 3.0), (7.0, 10.0)]);
    }

    // -----------------------------------------------------------------------
    // (h) efficiency None when the geometric tier is empty
    // -----------------------------------------------------------------------

    #[test]
    fn efficiency_is_none_when_geometric_windows_are_empty() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);

        // Identity commanded/true attitude with the boresight on +x and the
        // target on -x: the commanded attitude points away, no geometric
        // window can exist.
        let n = 11usize;
        let view = AdcsTelemetryView {
            times_s: (0..n).map(|i| i as f64).collect(),
            q_true_bi: vec![QUAT_IDENTITY; n],
            q_ref_bi: vec![QUAT_IDENTITY; n],
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            ..Default::default()
        };
        let payload = PayloadSpec::new("camera")
            .unwrap()
            .with_boresight([1.0, 0.0, 0.0])
            .unwrap()
            .with_fov(FovGeometry::Circular {
                half_angle_rad: 0.3,
            })
            .unwrap();
        let observer = FixedTargetProvider::new([0.0; 6]).unwrap();
        let target = FixedTargetProvider::new([-1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();

        let report = compute_achieved_access(
            &observer,
            &target,
            &payload,
            &view,
            0.0,
            (0.0, 10.0),
            1.0,
            &[],
            &AccessConfig::default(),
            &ctx,
        )
        .expect("assessment must run");

        assert!(report.geometric.is_empty());
        assert!(report.achieved.is_empty());
        assert!(report.within_budget.is_none());
        assert!(report.lost_intervals_et.is_empty());
        assert_eq!(report.lost_duration_s, 0.0);
        assert!(report.efficiency.is_none());
    }
}
