//! RPO safety monitoring (M10): keep-out zones, approach-corridor
//! containment, closing-rate envelopes, range crossings, and passive-abort
//! screening (owned by the rpo-safety-events package).
//!
//! # FROZEN Conventions
//!
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`); single home
//!   [`crate::math::numerics::quaternion`].
//! - Units: translational km, km/s; rotational SI (rad, rad/s, N*m).
//! - Target LVLH frame from `rsw_basis_from_rv` (rows R, S, W); relative
//!   order `[x, y, z, vx, vy, vz]` in km and km/s.
//! - Seeded RNG substreams from `math/rng.rs` only.
//! - NEW (M10, frozen): safety margins are POSITIVE-SAFE — a margin above
//!   0 means SAFE, at or below 0 means VIOLATED, and 0 is exactly the
//!   boundary. Event closures return the margin, and violations are
//!   FALLING crossings (direction `-1`). This is deliberately the OPPOSITE
//!   sign of the analysis `AccessConstraint` `g` convention (where negative
//!   means satisfied).

use super::{
    cw::{CwModel, RelativeMotionModel},
    events::{SafetyEventKind, SafetyEventRecord},
    profiles::ApproachProfile,
    relative::RelativeState,
};
use crate::{
    dynamics::events::event_crossed,
    math::numerics::math::{dot3, is_finite_vec3, norm3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Unit-vector tolerance for corridor axes (mirrors `require_unit_vec3` in
/// `rpo/simulation/request.rs`).
const UNIT_VEC_TOL: f64 = 1e-9;

/// Minimum LVLH position norm (km) below which corridor containment is
/// degenerate (the chaser sits at the target).
const MIN_CORRIDOR_POSITION_KM: f64 = 1e-12;

/// Maximum passive-abort screen sample count.
const MAX_PASSIVE_ABORT_SAMPLES: usize = 10_000;

/// Validation helper: `v` must be finite and unit within [`UNIT_VEC_TOL`]
/// (mirrors `require_unit_vec3` in `rpo/simulation/request.rs`).
fn require_unit_vec3(v: [f64; 3], label: &str) -> LeibnizResult<()> {
    if !is_finite_vec3(v) || (norm3(v) - 1.0).abs() > UNIT_VEC_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit vector within {UNIT_VEC_TOL:e} \
             (got {v:?}, norm {})",
            norm3(v),
        )));
    }
    Ok(())
}

/// What the monitor does when a safety condition's margin crosses zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViolationPolicy {
    /// Record a safety event and keep running.
    Log,
    /// Force the sequencer into the declared abort routing
    /// (`RpoSequencer::force_abort`).
    Abort,
    /// Terminate the run with the `KozViolation` outcome naming the
    /// condition (frozen M10 decision: `KozViolation` is the outcome for
    /// ANY Terminate-policy safety stop).
    Terminate,
}

/// Keep-out zone geometry, centered on the target in target LVLH axes.
#[derive(Debug, Clone, PartialEq)]
pub enum KeepOutZoneShape {
    /// Sphere of radius `radius_km` around the target.
    Sphere {
        /// Keep-out radius, km (positive finite).
        radius_km: f64,
    },
    /// Axis-aligned ellipsoid in target LVLH axes.
    Ellipsoid {
        /// Semi-axes along LVLH `[x, y, z]`, km (each positive finite).
        semi_axes_km: [f64; 3],
    },
}

impl KeepOutZoneShape {
    /// Structural validation: every scalar positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            KeepOutZoneShape::Sphere { radius_km } => {
                if !radius_km.is_finite() || *radius_km <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "keep-out zone sphere requires a positive finite radius; \
                         got radius_km = {radius_km}"
                    )));
                }
                Ok(())
            }
            KeepOutZoneShape::Ellipsoid { semi_axes_km } => {
                for (index, axis) in semi_axes_km.iter().enumerate() {
                    if !axis.is_finite() || *axis <= 0.0 {
                        return Err(LeibnizError::validation(format!(
                            "keep-out zone ellipsoid requires positive finite semi-axes; \
                             got semi_axes_km[{index}] = {axis}"
                        )));
                    }
                }
                Ok(())
            }
        }
    }
}

/// One declarative safety condition (positive-safe margin function).
///
/// Condition ids (frozen format, `i` = the condition's index in the
/// `SafetyConfig::conditions` list): `koz[i]`, `corridor[i]`,
/// `closing_rate[i]`, `range_crossing[i]`.
#[derive(Debug, Clone, PartialEq)]
pub enum SafetyConditionSpec {
    /// Keep-out zone the chaser must stay OUTSIDE (id `koz[i]`); margin is
    /// the positive-safe distance surrogate to the zone boundary (see
    /// [`koz_margin`]).
    KeepOutZone {
        /// Zone geometry, target-centered in target LVLH.
        shape: KeepOutZoneShape,
        /// What a violation does.
        policy: ViolationPolicy,
    },
    /// Approach-corridor cone containment inside an activation range
    /// (id `corridor[i]`).
    ApproachCorridor {
        /// Corridor axis in target LVLH (unit, pointing away from the
        /// target along the approach direction).
        axis_lvlh: [f64; 3],
        /// Cone half angle, rad (in the open interval (0, pi/2)).
        half_angle_rad: f64,
        /// The corridor constrains only inside this range, km (positive
        /// finite).
        applies_within_range_km: f64,
        /// What a violation does.
        policy: ViolationPolicy,
    },
    /// Closing-rate envelope: maximum closing rate as a piecewise-linear
    /// function of range (id `closing_rate[i]`).
    ClosingRateEnvelope {
        /// Envelope knots `(range_km, max_closing_rate_km_s)`, strictly
        /// increasing in range, rates positive finite (km/s, positive
        /// closes — the envelope bound on `-range_rate`).
        knots: Vec<(f64, f64)>,
        /// What a violation does.
        policy: ViolationPolicy,
    },
    /// Informational range crossing (id `range_crossing[i]`): records an
    /// event when the range crosses `range_km` in `direction`. NEVER armed
    /// as an abort/terminate event — the policy must be
    /// [`ViolationPolicy::Log`] (validate rejects anything else).
    RangeCrossing {
        /// Crossing threshold range, km (positive finite).
        range_km: f64,
        /// Crossing direction for `event_crossed(g_prev, g_new, direction)`
        /// with `g = range - threshold`: `-1` inbound (falling), `+1`
        /// outbound (rising), `0` either.
        direction: i32,
        /// Must be [`ViolationPolicy::Log`] (informational only).
        policy: ViolationPolicy,
    },
}

/// Build the internal [`ApproachProfile`] for a closing-rate envelope.
///
/// Envelope knots are `(range_km, max_closing_rate_km_s)` with strictly
/// INCREASING ranges and POSITIVE finite rates; `ApproachProfile` freezes
/// the opposite glideslope convention (strictly decreasing ranges, strictly
/// negative rates, negative closes), so the knots are reversed and the
/// rates negated. `ApproachProfile::new` then enforces exactly the
/// envelope's structural rules (at least 2 knots, positive finite strictly
/// increasing ranges, positive finite rates).
fn envelope_profile(knots: &[(f64, f64)]) -> LeibnizResult<ApproachProfile> {
    let mapped: Vec<(f64, f64)> = knots
        .iter()
        .rev()
        .map(|&(range_km, max_rate_km_s)| (range_km, -max_rate_km_s))
        .collect();
    ApproachProfile::new(mapped).map_err(|err| {
        LeibnizError::validation(format!(
            "closing-rate envelope knots must have at least 2 entries, strictly \
             increasing positive finite ranges, and positive finite max closing \
             rates (internal glideslope-convention profile said: {err})"
        ))
    })
}

impl SafetyConditionSpec {
    /// Structural validation of the condition.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            SafetyConditionSpec::KeepOutZone { shape, .. } => shape.validate(),
            SafetyConditionSpec::ApproachCorridor {
                axis_lvlh,
                half_angle_rad,
                applies_within_range_km,
                ..
            } => {
                require_unit_vec3(*axis_lvlh, "approach corridor axis_lvlh")?;
                if !half_angle_rad.is_finite()
                    || *half_angle_rad <= 0.0
                    || *half_angle_rad >= std::f64::consts::FRAC_PI_2
                {
                    return Err(LeibnizError::validation(format!(
                        "approach corridor half_angle_rad must lie in the open \
                         interval (0, pi/2); got {half_angle_rad}"
                    )));
                }
                if !applies_within_range_km.is_finite() || *applies_within_range_km <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "approach corridor applies_within_range_km must be positive \
                         finite; got {applies_within_range_km}"
                    )));
                }
                Ok(())
            }
            SafetyConditionSpec::ClosingRateEnvelope { knots, .. } => {
                envelope_profile(knots).map(|_| ())
            }
            SafetyConditionSpec::RangeCrossing {
                range_km,
                direction,
                policy,
            } => {
                if !range_km.is_finite() || *range_km <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "range crossing range_km must be positive finite; got {range_km}"
                    )));
                }
                if !matches!(direction, -1..=1) {
                    return Err(LeibnizError::validation(format!(
                        "range crossing direction must be -1, 0, or 1; got {direction}"
                    )));
                }
                if *policy != ViolationPolicy::Log {
                    return Err(LeibnizError::validation(format!(
                        "range crossings are informational records and must use the \
                         Log policy (never armed as abort/terminate events); \
                         got {policy:?}"
                    )));
                }
                Ok(())
            }
        }
    }

    /// Frozen condition id: `koz[i]`, `corridor[i]`, `closing_rate[i]`, or
    /// `range_crossing[i]`, where `i` is the condition's index in the
    /// `SafetyConfig::conditions` list.
    pub fn condition_id(&self, index: usize) -> String {
        match self {
            SafetyConditionSpec::KeepOutZone { .. } => format!("koz[{index}]"),
            SafetyConditionSpec::ApproachCorridor { .. } => format!("corridor[{index}]"),
            SafetyConditionSpec::ClosingRateEnvelope { .. } => format!("closing_rate[{index}]"),
            SafetyConditionSpec::RangeCrossing { .. } => format!("range_crossing[{index}]"),
        }
    }

    /// The condition's violation policy.
    pub fn policy(&self) -> ViolationPolicy {
        match self {
            SafetyConditionSpec::KeepOutZone { policy, .. }
            | SafetyConditionSpec::ApproachCorridor { policy, .. }
            | SafetyConditionSpec::ClosingRateEnvelope { policy, .. }
            | SafetyConditionSpec::RangeCrossing { policy, .. } => *policy,
        }
    }
}

/// Passive-abort screening: per-tick CW coast vs the keep-out zones over a
/// horizon (margin telemetry plus an optional trigger).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassiveAbortConfig {
    /// Screening horizon, seconds (positive finite).
    pub horizon_s: f64,
    /// Number of CW coast samples over the horizon (at least 2, at most
    /// 10 000).
    pub sample_count: usize,
    /// What a predicted violation does.
    pub policy: ViolationPolicy,
}

impl PassiveAbortConfig {
    /// Structural validation of the passive-abort screen.
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.horizon_s.is_finite() || self.horizon_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "passive-abort horizon_s must be positive finite; got {}",
                self.horizon_s
            )));
        }
        if self.sample_count < 2 || self.sample_count > MAX_PASSIVE_ABORT_SAMPLES {
            return Err(LeibnizError::validation(format!(
                "passive-abort sample_count must be at least 2 and at most \
                 {MAX_PASSIVE_ABORT_SAMPLES}; got {}",
                self.sample_count
            )));
        }
        Ok(())
    }
}

/// Run-level safety configuration; the default is empty (no conditions, no
/// passive-abort screen) and reproduces the M9 behavior exactly.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SafetyConfig {
    /// Declarative safety conditions, in declaration order.
    pub conditions: Vec<SafetyConditionSpec>,
    /// Optional passive-abort CW screening.
    pub passive_abort: Option<PassiveAbortConfig>,
}

impl SafetyConfig {
    /// Structural validation of the safety configuration.
    ///
    /// A configured passive-abort screen additionally requires at least one
    /// [`SafetyConditionSpec::KeepOutZone`] condition (the screen only
    /// screens keep-out zones).
    pub fn validate(&self) -> LeibnizResult<()> {
        for condition in &self.conditions {
            condition.validate()?;
        }
        if let Some(passive_abort) = &self.passive_abort {
            passive_abort.validate()?;
            let has_koz = self
                .conditions
                .iter()
                .any(|c| matches!(c, SafetyConditionSpec::KeepOutZone { .. }));
            if !has_koz {
                return Err(LeibnizError::validation(
                    "passive-abort screening requires at least one KeepOutZone \
                     safety condition (the screen only screens keep-out zones)",
                ));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Pure margin functions (positive-safe; all inputs LVLH km / km/s)
// ---------------------------------------------------------------------------

/// Positive-safe keep-out-zone margin at LVLH position `p_lvlh_km`.
///
/// - `Sphere`: `norm3(p) - radius_km`, the exact signed distance to the
///   sphere surface (km).
/// - `Ellipsoid`: `rho - 1` where
///   `rho = sqrt(sum_i (p_i / a_i)^2)` — a DIMENSIONLESS, sign-consistent
///   surrogate that is zero exactly on the surface, positive outside, and
///   negative inside. It is NOT a metric distance; only its sign and zero
///   set are meaningful.
pub fn koz_margin(shape: &KeepOutZoneShape, p_lvlh_km: [f64; 3]) -> f64 {
    match shape {
        KeepOutZoneShape::Sphere { radius_km } => norm3(p_lvlh_km) - radius_km,
        KeepOutZoneShape::Ellipsoid { semi_axes_km } => {
            let mut sum = 0.0;
            for i in 0..3 {
                let scaled = p_lvlh_km[i] / semi_axes_km[i];
                sum += scaled * scaled;
            }
            sum.sqrt() - 1.0
        }
    }
}

/// Positive-safe approach-corridor margin at LVLH position `p_lvlh_km`.
///
/// `theta = acos(clamp(dot3(normalize3(p), axis), -1, 1))`;
/// `margin = max(half_angle_rad - theta, norm3(p) - applies_within_range_km)`.
///
/// The two `max` terms carry MIXED UNITS (rad vs km): the margin has
/// SIGN-ONLY semantics — it is positive exactly when the chaser is inside
/// the cone OR outside the corridor activation range, and its magnitude is
/// not a metric distance.
///
/// Degenerate `p` (`norm3(p)` below `1e-12` km): returns `half_angle_rad` —
/// sitting exactly at the target counts as inside the corridor.
pub fn corridor_margin(
    axis_lvlh: [f64; 3],
    half_angle_rad: f64,
    applies_within_range_km: f64,
    p_lvlh_km: [f64; 3],
) -> f64 {
    let norm = norm3(p_lvlh_km);
    if norm < MIN_CORRIDOR_POSITION_KM {
        return half_angle_rad;
    }
    let p_hat = [
        p_lvlh_km[0] / norm,
        p_lvlh_km[1] / norm,
        p_lvlh_km[2] / norm,
    ];
    let theta = dot3(p_hat, axis_lvlh).clamp(-1.0, 1.0).acos();
    (half_angle_rad - theta).max(norm - applies_within_range_km)
}

/// Positive-safe closing-rate envelope margin (km/s).
///
/// `profile` is the envelope expressed in the frozen `ApproachProfile`
/// glideslope convention (strictly decreasing ranges, strictly NEGATIVE
/// rates, negative closes), i.e. `profile.closing_rate_at(range)` equals
/// MINUS the envelope's maximum closing rate at that range. With
/// `closing = -range_rate_km_s` (positive closing):
///
/// `margin = max_closing_rate - closing
///         = -profile.closing_rate_at(range_km) - (-range_rate_km_s)
///         = range_rate_km_s - profile.closing_rate_at(range_km)`.
///
/// Positive when the chaser closes slower than the envelope allows (or
/// opens); zero exactly at the envelope; negative when closing too fast.
pub fn closing_rate_margin(
    profile: &ApproachProfile,
    range_km: f64,
    range_rate_km_s: f64,
) -> f64 {
    range_rate_km_s - profile.closing_rate_at(range_km)
}

/// Range-crossing event function `g = range_km - threshold_km` (km): used
/// to detect range crossings via
/// `event_crossed(g_prev, g_new, direction)`. NOT a positive-safe safety
/// margin — range crossings are informational.
pub fn range_crossing_g(threshold_km: f64, range_km: f64) -> f64 {
    range_km - threshold_km
}

/// Positive-safe margin of one condition at a relative state (dispatch over
/// [`SafetyConditionSpec`]); `RangeCrossing` conditions report
/// [`range_crossing_g`].
///
/// Expects a VALIDATED spec. A `ClosingRateEnvelope` builds its internal
/// [`ApproachProfile`] per call — hot paths should go through the
/// [`SafetyMonitor`]'s prepared conditions, which prebuild the profile at
/// construction. An unbuildable (invalid, unvalidated) envelope fails soft
/// to `f64::INFINITY` (always safe), mirroring the torque-model fail-soft
/// idiom.
pub fn condition_margin(condition: &SafetyConditionSpec, rel: &RelativeState) -> f64 {
    match condition {
        SafetyConditionSpec::KeepOutZone { shape, .. } => {
            koz_margin(shape, rel.position_lvlh_km)
        }
        SafetyConditionSpec::ApproachCorridor {
            axis_lvlh,
            half_angle_rad,
            applies_within_range_km,
            ..
        } => corridor_margin(
            *axis_lvlh,
            *half_angle_rad,
            *applies_within_range_km,
            rel.position_lvlh_km,
        ),
        SafetyConditionSpec::ClosingRateEnvelope { knots, .. } => match envelope_profile(knots)
        {
            Ok(profile) => closing_rate_margin(&profile, rel.range_km, rel.range_rate_km_s),
            Err(_) => f64::INFINITY,
        },
        SafetyConditionSpec::RangeCrossing { range_km, .. } => {
            range_crossing_g(*range_km, rel.range_km)
        }
    }
}

// ---------------------------------------------------------------------------
// Prepared conditions and the tick-boundary monitor
// ---------------------------------------------------------------------------

/// One prepared per-condition margin evaluator: the validated spec plus the
/// prebuilt [`ApproachProfile`] for closing-rate envelopes (frozen M10
/// decision: the [`SafetyMonitor`] precomputes built profiles at
/// construction so per-tick evaluation never re-parses knots).
///
/// Construction is crate-internal; external callers obtain clones via
/// [`SafetyMonitor::armed_snapshot`].
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedSafetyCondition {
    /// The validated condition spec.
    spec: SafetyConditionSpec,
    /// Prebuilt envelope profile (`Some` iff the spec is a
    /// `ClosingRateEnvelope`), in the frozen glideslope convention.
    profile: Option<ApproachProfile>,
}

impl PreparedSafetyCondition {
    /// Prepare (validate + prebuild) one condition.
    pub(crate) fn new(spec: SafetyConditionSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        let profile = match &spec {
            SafetyConditionSpec::ClosingRateEnvelope { knots, .. } => {
                Some(envelope_profile(knots)?)
            }
            _ => None,
        };
        Ok(Self { spec, profile })
    }

    /// Positive-safe margin at the given relative state (prebuilt-profile
    /// path for closing-rate envelopes; see [`condition_margin`]).
    pub fn margin(&self, rel: &RelativeState) -> f64 {
        match (&self.spec, &self.profile) {
            (SafetyConditionSpec::ClosingRateEnvelope { .. }, Some(profile)) => {
                closing_rate_margin(profile, rel.range_km, rel.range_rate_km_s)
            }
            _ => condition_margin(&self.spec, rel),
        }
    }

    /// Whether the condition arms in-segment abort/terminate events: policy
    /// `Abort` or `Terminate` AND not a `RangeCrossing` (range crossings
    /// are informational records regardless of policy, and validation
    /// forces their policy to `Log`).
    pub fn is_armed(&self) -> bool {
        !matches!(self.spec, SafetyConditionSpec::RangeCrossing { .. })
            && matches!(
                self.spec.policy(),
                ViolationPolicy::Abort | ViolationPolicy::Terminate
            )
    }
}

/// Result of one safety-monitor boundary step (evaluated on the TRUTH
/// relative state — frozen M10 decision).
#[derive(Debug, Clone, PartialEq)]
pub struct SafetyBoundaryStep {
    /// Positive-safe margin per condition, index-aligned with
    /// `SafetyConfig::conditions` (`RangeCrossing` entries carry
    /// [`range_crossing_g`]).
    pub margins: Vec<f64>,
    /// Boundary-crossing records this step: one `BoundaryCrossing` record
    /// per condition whose margin fell from positive to nonpositive since
    /// the previous boundary, plus one `RangeCrossing` record per range
    /// crossing in its configured direction.
    pub events: Vec<SafetyEventRecord>,
    /// Lowest-index UNLATCHED Terminate condition with margin at or below
    /// 0, if any.
    pub terminate: Option<usize>,
    /// Lowest-index UNLATCHED Abort condition with margin at or below 0
    /// (evaluated only when `terminate` is `None`); firing LATCHES the
    /// condition so the commanded retreat may exit back through the zone
    /// boundary without re-firing.
    pub abort: Option<usize>,
}

/// Tick-boundary safety monitor over the declared conditions.
///
/// Prepared per-condition evaluators are built once at construction
/// (frozen); per-condition latch flags start `false` and previous boundary
/// margins start `None` (the first boundary step never reports crossings).
#[derive(Debug, Clone)]
pub struct SafetyMonitor {
    /// Prepared (validated, profile-prebuilt) conditions in declaration
    /// order.
    prepared: Vec<PreparedSafetyCondition>,
    /// Latched (already-fired, no-longer-armed) conditions by index.
    latched: Vec<bool>,
    /// Previous boundary-step margins by index (`None` before the first
    /// step).
    prev_margins: Vec<Option<f64>>,
}

impl SafetyMonitor {
    /// New monitor over a safety configuration (re-validates and prepares
    /// every condition).
    pub fn new(config: &SafetyConfig) -> LeibnizResult<Self> {
        config.validate()?;
        let prepared = config
            .conditions
            .iter()
            .cloned()
            .map(PreparedSafetyCondition::new)
            .collect::<LeibnizResult<Vec<_>>>()?;
        let count = prepared.len();
        Ok(Self {
            prepared,
            latched: vec![false; count],
            prev_margins: vec![None; count],
        })
    }

    /// Evaluate every condition margin at a tick boundary on the TRUTH
    /// relative state (positive-safe margins; frozen).
    ///
    /// Produces the index-aligned margins, the boundary-crossing event
    /// records vs the previous boundary, the lowest-index unlatched
    /// Terminate violation, and (only when no Terminate fires) the
    /// lowest-index unlatched Abort violation — which is LATCHED here so it
    /// never re-fires. Stores the margins as the new previous values.
    pub fn boundary_step(&mut self, t_s: f64, rel_truth: &RelativeState) -> SafetyBoundaryStep {
        let margins: Vec<f64> = self
            .prepared
            .iter()
            .map(|prepared| prepared.margin(rel_truth))
            .collect();

        let mut events = Vec::new();
        for (index, prepared) in self.prepared.iter().enumerate() {
            let Some(prev) = self.prev_margins[index] else {
                continue;
            };
            let margin = margins[index];
            let crossed_kind = match &prepared.spec {
                SafetyConditionSpec::RangeCrossing { direction, .. } => {
                    event_crossed(prev, margin, *direction)
                        .then_some(SafetyEventKind::RangeCrossing)
                }
                _ => (prev > 0.0 && margin <= 0.0).then_some(SafetyEventKind::BoundaryCrossing),
            };
            if let Some(kind) = crossed_kind {
                events.push(SafetyEventRecord {
                    t_s,
                    condition_index: index,
                    condition_id: prepared.spec.condition_id(index),
                    margin,
                    policy: prepared.spec.policy(),
                    kind,
                });
            }
        }

        let violated = |policy: ViolationPolicy| {
            self.prepared.iter().enumerate().position(|(index, p)| {
                !self.latched[index]
                    && p.is_armed()
                    && p.spec.policy() == policy
                    && margins[index] <= 0.0
            })
        };
        let terminate = violated(ViolationPolicy::Terminate);
        let abort = if terminate.is_none() {
            violated(ViolationPolicy::Abort)
        } else {
            None
        };
        if let Some(index) = abort {
            self.latched[index] = true;
        }

        for (index, margin) in margins.iter().enumerate() {
            self.prev_margins[index] = Some(*margin);
        }

        SafetyBoundaryStep {
            margins,
            events,
            terminate,
            abort,
        }
    }

    /// Latch a condition by index: a latched condition is no longer armed
    /// (its event fired and was routed; the retreat may exit back through
    /// the boundary).
    pub fn latch(&mut self, index: usize) {
        if let Some(latched) = self.latched.get_mut(index) {
            *latched = true;
        }
    }

    /// Indices of the currently armed conditions: unlatched
    /// Abort/Terminate keep-out-zone, corridor, and closing-rate conditions
    /// (the set the in-segment event closure covers; range crossings are
    /// never armed).
    pub fn armed_indices(&self) -> Vec<usize> {
        self.prepared
            .iter()
            .enumerate()
            .filter(|(index, prepared)| !self.latched[*index] && prepared.is_armed())
            .map(|(index, _)| index)
            .collect()
    }

    /// Minimum positive-safe margin over the armed conditions at the given
    /// relative state; `None` when nothing is armed.
    pub fn min_armed_margin(&self, rel: &RelativeState) -> Option<f64> {
        self.armed_indices()
            .into_iter()
            .map(|index| self.prepared[index].margin(rel))
            .min_by(f64::total_cmp)
    }

    /// Snapshot of `(condition_index, prepared evaluator clone)` for every
    /// armed condition, so the in-segment event closure
    /// (`build_safety_event_fn`) is self-contained.
    pub fn armed_snapshot(&self) -> Vec<(usize, PreparedSafetyCondition)> {
        self.armed_indices()
            .into_iter()
            .map(|index| (index, self.prepared[index].clone()))
            .collect()
    }

    /// Frozen condition id for the condition at `index` (`koz[i]`,
    /// `corridor[i]`, `closing_rate[i]`, `range_crossing[i]`, with `i` the
    /// config-list index).
    pub fn condition_id(&self, index: usize) -> String {
        match self.prepared.get(index) {
            Some(prepared) => prepared.spec.condition_id(index),
            None => format!("unknown[{index}]"),
        }
    }

    /// Violation policy of the condition at `index`.
    ///
    /// # Panics
    ///
    /// Panics when `index` is out of range (indexing the condition list).
    pub fn policy(&self, index: usize) -> ViolationPolicy {
        self.prepared[index].spec.policy()
    }
}

/// Passive-abort screen: minimum positive-safe keep-out-zone margin over a
/// CW coast of the current relative state across the configured horizon.
///
/// Samples `t_j = j * horizon_s / (sample_count - 1)` for
/// `j in 0..sample_count`, propagates `rel.lvlh_state6()` through the CW
/// model to each `t_j`, and takes the minimum [`koz_margin`] over the
/// monitor's UNLATCHED [`SafetyConditionSpec::KeepOutZone`] conditions (any
/// policy) at every sample; returns the minimum over all samples.
///
/// The screen is a CW-MODEL PREDICTION only — truth is nonlinear full
/// propagation — so it is conservative margin telemetry plus an optional
/// trigger, not a guarantee. Returns `f64::INFINITY` when every keep-out
/// zone is latched.
pub fn passive_abort_min_margin(
    cw: &CwModel,
    rel: &RelativeState,
    monitor: &SafetyMonitor,
    config: &PassiveAbortConfig,
) -> LeibnizResult<f64> {
    config.validate()?;
    let shapes: Vec<&KeepOutZoneShape> = monitor
        .prepared
        .iter()
        .enumerate()
        .filter(|(index, _)| !monitor.latched[*index])
        .filter_map(|(_, prepared)| match &prepared.spec {
            SafetyConditionSpec::KeepOutZone { shape, .. } => Some(shape),
            _ => None,
        })
        .collect();

    let state0 = rel.lvlh_state6();
    let mut min_margin = f64::INFINITY;
    for j in 0..config.sample_count {
        let t_j = j as f64 * config.horizon_s / (config.sample_count - 1) as f64;
        let state_j = cw.propagate(&state0, t_j)?;
        let p_j = [state_j[0], state_j[1], state_j[2]];
        for shape in &shapes {
            min_margin = min_margin.min(koz_margin(shape, p_j));
        }
    }
    Ok(min_margin)
}
