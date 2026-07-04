//! RPO safety event records, the in-segment armed-margin event closure,
//! and the tick-boundary bisection fallback (M10, owned by the
//! rpo-safety-events package).
//!
//! # FROZEN Conventions
//!
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`); single home
//!   [`crate::math::numerics::quaternion`].
//! - Units: translational km, km/s; rotational SI.
//! - Target LVLH frame from `rsw_basis_from_rv` (rows R, S, W); relative
//!   order `[x, y, z, vx, vy, vz]` in km and km/s.
//! - Seeded RNG substreams from `math/rng.rs` only.
//! - Safety margins are POSITIVE-SAFE (above 0 safe, at or below 0
//!   violated, 0 exactly the boundary) — the OPPOSITE of the analysis
//!   `AccessConstraint` `g` sign convention. Event closures return the
//!   margin; violations are FALLING crossings (direction `-1`).
//! - Event arming (frozen M10 decision): `EventFn::Custom`, direction `-1`
//!   (falling margin), terminal `true`, `xtol` [`SAFETY_EVENT_XTOL_S`],
//!   `gtol` [`SAFETY_EVENT_GTOL`], with the tick-boundary bisection
//!   fallback [`bisect_margin_crossing`].
//! - Coupled canonical flat-state layout puts the translational block
//!   FIRST: chaser `r = y[0..3]`, `v = y[3..6]` (mirrors
//!   `COUPLED_VELOCITY_INDICES` in `rpo/burns.rs`).

use super::{
    relative::RelativeState,
    safety::{PreparedSafetyCondition, ViolationPolicy},
    target_ephemeris::TargetEphemeris,
};
use crate::runtime::{
    errors::{LeibnizError, LeibnizResult},
    rigid_body_layout::RigidBodyLayout,
};

/// Frozen event-refinement time tolerance, seconds (also the bisection
/// default `xtol_s` used by the service).
pub const SAFETY_EVENT_XTOL_S: f64 = 1e-9;

/// Frozen event-function value tolerance (positive-safe margin units).
pub const SAFETY_EVENT_GTOL: f64 = 1e-12;

/// Default bisection iteration budget used by the service.
pub const SAFETY_BISECTION_MAX_ITER: usize = 80;

/// How a safety event was produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyEventKind {
    /// A condition's positive-safe margin fell from positive to nonpositive
    /// between two tick boundaries (tick-boundary detection).
    BoundaryCrossing,
    /// An ARMED in-segment terminal event (the minimum armed margin
    /// closure) fired and was refined inside the segment.
    ArmedEventHit,
    /// The passive-abort CW screen predicted a keep-out-zone violation
    /// within its horizon.
    PassiveAbortPredicted,
    /// An informational range crossing (`range_crossing[i]`) in its
    /// configured direction.
    RangeCrossing,
}

/// One recorded safety event (margin zero crossing, armed event hit, or
/// passive-abort screen trigger).
#[derive(Debug, Clone, PartialEq)]
pub struct SafetyEventRecord {
    /// Event time, seconds (refined inside the tick segment, or bisected /
    /// detected at the tick boundary on the fallback path).
    pub t_s: f64,
    /// Index of the condition in the `SafetyConfig::conditions` list.
    pub condition_index: usize,
    /// Frozen condition id (`koz[i]` / `corridor[i]` / `closing_rate[i]` /
    /// `range_crossing[i]`).
    pub condition_id: String,
    /// Positive-safe margin at the event time (at or below 0 on a
    /// violation; [`super::safety::range_crossing_g`] for range crossings).
    pub margin: f64,
    /// The condition's violation policy at the time it fired.
    pub policy: ViolationPolicy,
    /// How the event was produced.
    pub kind: SafetyEventKind,
}

/// Build the fallible in-segment event function: the minimum positive-safe
/// margin over an armed-condition snapshot
/// ([`super::safety::SafetyMonitor::armed_snapshot`]), evaluated on the
/// TRUTH relative state reconstructed from the chaser flat state and the
/// target ephemeris.
///
/// The closure is self-contained (owns the prepared snapshot) and plugs
/// into `EventFn::Custom` (frozen arming: direction `-1`, terminal `true`,
/// [`SAFETY_EVENT_XTOL_S`], [`SAFETY_EVENT_GTOL`]).
///
/// FROZEN: the coupled canonical layout puts the translational block first —
/// chaser `r = y[0..3]`, `v = y[3..6]` (mirroring `COUPLED_VELOCITY_INDICES`
/// in `rpo/burns.rs`); `y.len()` must equal `layout.dim()`
/// (debug-asserted).
///
/// Ephemeris sampling errors (e.g. a query past the ephemeris span)
/// PROPAGATE out of the closure — the run must not silently continue past
/// the ephemeris span. An empty snapshot yields `f64::INFINITY` (always
/// safe, never crosses).
pub fn build_safety_event_fn<'a>(
    prepared: Vec<(usize, PreparedSafetyCondition)>,
    ephemeris: &'a dyn TargetEphemeris,
    layout: RigidBodyLayout,
) -> impl Fn(f64, &[f64]) -> LeibnizResult<f64> + 'a {
    move |t: f64, y: &[f64]| -> LeibnizResult<f64> {
        debug_assert_eq!(
            y.len(),
            layout.dim(),
            "safety event closure: flat state length must equal layout.dim()"
        );
        // FROZEN coupled canonical layout: translational block first.
        let chaser_r_km = [y[0], y[1], y[2]];
        let chaser_v_km_s = [y[3], y[4], y[5]];
        let (target_r_km, target_v_km_s) = ephemeris.state_at(t)?;
        let rel = RelativeState::compute_translational(
            target_r_km,
            target_v_km_s,
            chaser_r_km,
            chaser_v_km_s,
        )?;
        Ok(prepared
            .iter()
            .map(|(_, condition)| condition.margin(&rel))
            .fold(f64::INFINITY, f64::min))
    }
}

/// Tick-boundary bisection fallback: locate the zero crossing of a
/// positive-safe margin function between `t_lo` (safe, `g_lo` above 0) and
/// `t_hi` (violated, `g_hi` at or below 0).
///
/// Frozen algorithm: plain bisection — `mid = 0.5 * (t_lo + t_hi)`; if
/// `g(mid)` is above 0 the safe end moves up, otherwise the violated end
/// moves down; stops when `t_hi - t_lo` is at or below `xtol_s` or after
/// `max_iter` iterations, returning `0.5 * (t_lo + t_hi)`. Service
/// defaults: `xtol_s` [`SAFETY_EVENT_XTOL_S`] (1e-9 s), `max_iter`
/// [`SAFETY_BISECTION_MAX_ITER`] (80).
pub fn bisect_margin_crossing(
    mut g: impl FnMut(f64) -> LeibnizResult<f64>,
    mut t_lo: f64,
    mut t_hi: f64,
    g_lo: f64,
    g_hi: f64,
    xtol_s: f64,
    max_iter: usize,
) -> LeibnizResult<f64> {
    if !t_lo.is_finite() || !t_hi.is_finite() || t_lo >= t_hi {
        return Err(LeibnizError::validation(format!(
            "margin bisection requires finite t_lo < t_hi; got t_lo = {t_lo}, \
             t_hi = {t_hi}"
        )));
    }
    if g_lo.is_nan() || g_lo <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "margin bisection requires a safe lower bracket (g_lo above 0); \
             got g_lo = {g_lo}"
        )));
    }
    if g_hi.is_nan() || g_hi > 0.0 {
        return Err(LeibnizError::validation(format!(
            "margin bisection requires a violated upper bracket (g_hi at or \
             below 0); got g_hi = {g_hi}"
        )));
    }
    if !xtol_s.is_finite() || xtol_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "margin bisection requires a positive finite xtol_s; got {xtol_s}"
        )));
    }

    let mut iter = 0;
    while t_hi - t_lo > xtol_s && iter < max_iter {
        let mid = 0.5 * (t_lo + t_hi);
        let g_mid = g(mid)?;
        if g_mid > 0.0 {
            t_lo = mid;
        } else {
            t_hi = mid;
        }
        iter += 1;
    }
    Ok(0.5 * (t_lo + t_hi))
}
