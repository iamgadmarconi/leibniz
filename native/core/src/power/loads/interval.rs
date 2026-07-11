//! P5 grid/interval single home: the explicit ZOH march grid and the
//! half-open time-interval primitives every load source shares.
//!
//! FROZEN convention 4 (march semantics): ZOH on an explicit grid with
//! semantics identical to the comms march — the grid-snap idioms
//! (`sample_count` / `zoh_source_index` / `SAMPLE_GRID_SNAP_REL_TOL`)
//! live in `math/numerics/grid.rs` (single home, relocated in P5) and
//! must never be re-derived. Grid times are computed with the frozen
//! PRODUCT rule `start + i as f64 * step`, never repeated addition.
//!
//! Intervals are HALF-OPEN: start-inclusive, end-exclusive (frozen
//! convention — gate and shed decisions evaluate at step START, events
//! are grid-quantized).
//!
//! Units: time is TDB `et` seconds past J2000 everywhere. Layering:
//! `power/` never imports `comms/` or `dynamics/`. Fully deterministic
//! — no RNG, bit-identical replay is a test invariant.

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    math::numerics::grid::SAMPLE_GRID_SNAP_REL_TOL,
};

/// Relative tolerance (on the step) for the UNIFORM-grid requirement in
/// [`uniform_grid_step`]: every consecutive time difference must match
/// the first difference within this factor relative to the step, PLUS
/// the epoch-ulp slack below. Single home — never re-declare this
/// value in a load source.
pub const UNIFORM_GRID_REL_TOL: f64 = 1.0e-9;

/// Epoch-ulp slack factor for [`uniform_grid_step`]: telemetry times
/// are produced by the frozen product rule `fl(start + i * step)` at
/// ABSOLUTE et epochs, so consecutive differences of a genuinely
/// uniform grid jitter at the epoch's ulp (~1.19e-7 s near et = 8e8 s,
/// doubling once past et = 2^30 s) — the documented ulp lesson in
/// `math/numerics/grid.rs::zoh_source_index`. The uniformity tolerance
/// therefore carries an absolute term of this many `f64::EPSILON *
/// max|t|` (a couple of ulps with margin) on top of the relative term.
const UNIFORM_GRID_EPOCH_ULP_FACTOR: f64 = 4.0;

/// Validates that `times_s` forms a UNIFORM grid and returns its
/// canonical step (s). Single home for the uniformity check shared by
/// the telemetry-driven load sources (`comms_transmit.rs`, `adcs.rs`)
/// — never re-implement it.
///
/// Rules:
///
/// - at least 2 samples are required (a single sample cannot define a
///   ZOH step width);
/// - the reference step is `times_s[1] - times_s[0]`, which must be
///   finite and strictly positive;
/// - every consecutive difference must match the reference step within
///   `UNIFORM_GRID_REL_TOL * step + UNIFORM_GRID_EPOCH_ULP_FACTOR *
///   f64::EPSILON * max|t|` — the epoch-magnitude term absorbs the
///   product-rule rounding jitter of genuinely uniform grids at
///   realistic et epochs (the ulp lesson in `math/numerics/grid.rs`);
///   the first offending index is named in the error;
/// - the RETURNED step is the span average `(times_s[n-1] -
///   times_s[0]) / (n - 1)`, NOT the ulp-polluted first difference:
///   the endpoint span carries at most one epoch ulp of error, so the
///   averaged step is orders of magnitude closer to the true step and
///   is safe to feed into `zoh_resample_index`.
///
/// `what` names the caller/field in error messages.
pub fn uniform_grid_step(times_s: &[f64], what: &str) -> LeibnizResult<f64> {
    let n = times_s.len();
    if n < 2 {
        return Err(LeibnizError::validation(format!(
            "{what} must hold at least 2 samples to define a uniform ZOH step width, got {n}"
        )));
    }
    let first_step = times_s[1] - times_s[0];
    if !first_step.is_finite() || first_step <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{what} step (times_s[1] - times_s[0]) must be finite and strictly positive, \
             got {first_step}"
        )));
    }
    let max_abs_time = times_s[0].abs().max(times_s[n - 1].abs());
    let tolerance = UNIFORM_GRID_REL_TOL * first_step
        + UNIFORM_GRID_EPOCH_ULP_FACTOR * f64::EPSILON * max_abs_time;
    for i in 2..n {
        let diff = times_s[i] - times_s[i - 1];
        if (diff - first_step).abs() > tolerance {
            return Err(LeibnizError::validation(format!(
                "{what} must be uniform for ZOH semantics: the step at index {i} \
                 (times_s[{i}] - times_s[{}] = {diff}) does not match the first step \
                 {first_step} within {tolerance} ({UNIFORM_GRID_REL_TOL} relative to the \
                 step plus epoch-ulp slack)",
                i - 1
            )));
        }
    }
    Ok((times_s[n - 1] - times_s[0]) / (n - 1) as f64)
}

/// Snaps a relative grid ratio to its nearest integer when within
/// [`SAMPLE_GRID_SNAP_REL_TOL`] (relative) of it, otherwise returns
/// the ratio unchanged.
///
/// Same single-home snap rule as `zoh_source_index` in
/// `math/numerics/grid.rs`, with `abs()` on `nearest` because the
/// relative offsets here can be NEGATIVE (an interval edge or source
/// epoch before the grid start), unlike the always-non-negative comms
/// sample ratios. The tolerance itself is imported from the single
/// home and never re-declared.
fn snap_ratio_to_integer(ratio: f64) -> f64 {
    let nearest = ratio.round();
    if (ratio - nearest).abs() <= SAMPLE_GRID_SNAP_REL_TOL * nearest.abs().max(1.0) {
        nearest
    } else {
        ratio
    }
}

/// Explicit deterministic march grid: `sample_count` instants starting
/// at `start_et_s` (TDB et seconds past J2000), spaced `step_s` apart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarchGrid {
    start_et_s: f64,
    step_s: f64,
    sample_count: usize,
}

impl MarchGrid {
    /// Builds a march grid, validating that `start_et_s` is finite,
    /// `step_s` is finite and strictly positive, and `sample_count` is
    /// at least 1.
    pub fn new(start_et_s: f64, step_s: f64, sample_count: usize) -> LeibnizResult<Self> {
        if !start_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "MarchGrid start_et_s must be finite, got {start_et_s}"
            )));
        }
        if !step_s.is_finite() || step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "MarchGrid step_s must be finite and strictly positive, got {step_s}"
            )));
        }
        if sample_count == 0 {
            return Err(LeibnizError::validation(
                "MarchGrid sample_count must be at least 1, got 0",
            ));
        }
        Ok(Self {
            start_et_s,
            step_s,
            sample_count,
        })
    }

    /// Grid start instant, TDB et seconds past J2000.
    pub fn start_et_s(&self) -> f64 {
        self.start_et_s
    }

    /// Grid step, seconds.
    pub fn step_s(&self) -> f64 {
        self.step_s
    }

    /// Number of samples on the grid.
    pub fn sample_count(&self) -> usize {
        self.sample_count
    }

    /// Time of sample `i`, TDB et seconds past J2000.
    ///
    /// FROZEN product rule: `start + i as f64 * step` — never repeated
    /// addition (bit-exact replay invariant shared with the comms
    /// march).
    pub fn time_at(&self, i: usize) -> f64 {
        self.start_et_s + i as f64 * self.step_s
    }

    /// All grid times, TDB et seconds past J2000 (via [`Self::time_at`]).
    pub fn times(&self) -> Vec<f64> {
        (0..self.sample_count).map(|i| self.time_at(i)).collect()
    }
}

/// Half-open time interval `[start_et_s, end_et_s)` in TDB et seconds
/// past J2000 (start-inclusive, end-exclusive — frozen convention).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeInterval {
    start_et_s: f64,
    end_et_s: f64,
}

impl TimeInterval {
    /// Builds a half-open interval, validating that both epochs are
    /// finite and `start_et_s` is strictly below `end_et_s` (empty and
    /// reversed intervals are rejected).
    pub fn new(start_et_s: f64, end_et_s: f64) -> LeibnizResult<Self> {
        if !start_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TimeInterval start_et_s must be finite, got {start_et_s}"
            )));
        }
        if !end_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TimeInterval end_et_s must be finite, got {end_et_s}"
            )));
        }
        if start_et_s >= end_et_s {
            return Err(LeibnizError::validation(format!(
                "TimeInterval start_et_s ({start_et_s}) must be strictly below end_et_s ({end_et_s})"
            )));
        }
        Ok(Self {
            start_et_s,
            end_et_s,
        })
    }

    /// Interval start (inclusive), TDB et seconds past J2000.
    pub fn start_et_s(&self) -> f64 {
        self.start_et_s
    }

    /// Interval end (exclusive), TDB et seconds past J2000.
    pub fn end_et_s(&self) -> f64 {
        self.end_et_s
    }
}

/// Validates that `intervals` are sorted ascending and pairwise
/// disjoint; `what` names the offending field in error messages.
///
/// Sorted means STRICTLY increasing starts; disjoint means each
/// interval's start is at least the previous interval's end. Because
/// intervals are half-open (end-exclusive), TOUCHING intervals — one
/// ending exactly where the next starts — are allowed. Mirrors the
/// `transmit_gate_events` disjoint-and-ordered rule in
/// `analysis/comms/telemetry.rs`.
pub fn validate_disjoint_sorted(intervals: &[TimeInterval], what: &str) -> LeibnizResult<()> {
    for idx in 1..intervals.len() {
        let prev = &intervals[idx - 1];
        let next = &intervals[idx];
        if next.start_et_s <= prev.start_et_s {
            return Err(LeibnizError::validation(format!(
                "{what} must be sorted by strictly increasing start: interval {idx} starts at \
                 {} which is not after interval {} start {}",
                next.start_et_s,
                idx - 1,
                prev.start_et_s
            )));
        }
        if next.start_et_s < prev.end_et_s {
            return Err(LeibnizError::validation(format!(
                "{what} must be disjoint: interval {idx} starts at {} before interval {} ends \
                 at {} (touching is allowed because ends are exclusive)",
                next.start_et_s,
                idx - 1,
                prev.end_et_s
            )));
        }
    }
    Ok(())
}

/// Quantizes a half-open interval onto the grid, returning the
/// `(first_index, end_index_exclusive)` sample-index pair, or `None`
/// when the interval covers no grid sample.
///
/// FROZEN rule (floor-index edge quantization, decisions at step
/// START): sample `i` is active iff the half-open interval
/// `[start, end)` covers grid node `t_i`. The computation runs on
/// RELATIVE offsets — `rel = (edge - grid.start) / step`, the
/// epoch-magnitude subtraction happening exactly ONCE per edge, never
/// on absolute per-sample times (the documented ulp lesson in
/// `math/numerics/grid.rs::zoh_source_index`). Each ratio is snapped
/// to its nearest integer with the single-home snap rule
/// ([`SAMPLE_GRID_SNAP_REL_TOL`], relative, `abs()` on the nearest
/// because offsets can be negative), then:
///
/// - `first = ceil(snapped rel_start)`: a start exactly on node `k`
///   yields `k` — the node at the start epoch IS active (start
///   inclusive);
/// - `end_exclusive = ceil(snapped rel_end)`: an end exactly on node
///   `m` yields `m` — the node at the end epoch is NOT active (end
///   exclusive).
///
/// Both are clamped to the grid (`first` up to 0, `end_exclusive`
/// down to `sample_count`) in f64 BEFORE casting. Returns `None` when
/// `end_exclusive <= first`: this is how a window narrower than the
/// step that contains no grid node quantizes to NOTHING, and how
/// intervals entirely off-grid quantize to `None`. Non-finite ratios
/// also yield `None`.
///
/// Degenerate node-straddle case: when BOTH edges snap to the SAME
/// node `k` (a window narrower than the snap tolerance centred near a
/// node), the snapped pair alone would quantize to the empty range
/// `(k, k)` and silently drop the node. The RAW ratios decide instead:
/// the half-open window genuinely covers node `k` iff
/// `rel_start <= k < rel_end`, in which case the quantization is
/// `(k, k + 1)`; a sub-tolerance window sitting entirely on one side
/// of the node still yields `None`.
pub fn quantize_interval(grid: &MarchGrid, interval: &TimeInterval) -> Option<(usize, usize)> {
    let rel_start = (interval.start_et_s - grid.start_et_s) / grid.step_s;
    let rel_end = (interval.end_et_s - grid.start_et_s) / grid.step_s;
    if !rel_start.is_finite() || !rel_end.is_finite() {
        return None;
    }
    let snapped_start = snap_ratio_to_integer(rel_start);
    let snapped_end = snap_ratio_to_integer(rel_end);
    let first = snapped_start.ceil().max(0.0);
    let mut end_exclusive = snapped_end.ceil().min(grid.sample_count as f64);
    // Node-straddle rescue (see doc): both edges snapped to the same
    // grid node and the raw half-open window contains it.
    if end_exclusive <= first
        && snapped_start == snapped_end
        && snapped_start >= 0.0
        && rel_start <= snapped_start
        && rel_end > snapped_end
    {
        end_exclusive = (first + 1.0).min(grid.sample_count as f64);
    }
    if end_exclusive <= first {
        return None;
    }
    Some((first as usize, end_exclusive as usize))
}

/// Per-sample membership flags: `flags[i]` is true iff grid sample `i`
/// falls inside any of `intervals` (half-open convention, quantized
/// via [`quantize_interval`]).
///
/// The result is the OR (union) of all per-interval quantized ranges;
/// no sortedness or disjointness is required here — callers validate
/// separately via [`validate_disjoint_sorted`] where they need it.
pub fn interval_flags(grid: &MarchGrid, intervals: &[TimeInterval]) -> Vec<bool> {
    let mut flags = vec![false; grid.sample_count];
    for interval in intervals {
        if let Some((first, end_exclusive)) = quantize_interval(grid, interval) {
            for flag in &mut flags[first..end_exclusive] {
                *flag = true;
            }
        }
    }
    flags
}

/// ZOH resample index: maps grid sample `i` onto an external uniform
/// source series (`source_start_et_s`, `source_step_s`, `source_len`)
/// that may start at a different epoch, returning `None` when the grid
/// sample lies outside the source span.
///
/// Frozen ZOH semantics (single home `math/numerics/grid.rs`): source
/// sample `j` covers the half-open span `[t_j, t_j + source_step_s)`.
/// The ratio is computed as
/// `((grid.start - source_start) + i as f64 * grid.step) / source_step`
/// — the epoch-magnitude subtraction happens exactly ONCE on the two
/// start epochs and the per-sample offset uses the frozen PRODUCT rule,
/// never a per-sample subtraction on absolute `t_i` (the documented
/// ulp lesson in `zoh_source_index`'s doc). The ratio is then snapped
/// with the single-home snap rule ([`SAMPLE_GRID_SNAP_REL_TOL`],
/// relative, `abs()` on the nearest because the offset can be
/// negative) and floored.
///
/// Out-of-span contract (deliberately DIFFERENT from
/// `zoh_source_index`, which clamps to the series end because comms
/// grids are co-extensive by construction): a snapped ratio strictly
/// below `0.0` (before the source span) returns `None`, and a floored
/// index at or past `source_len` (at or beyond the end of the last
/// covered step) returns `None` — beyond the last covered step there
/// is NO data, which downstream load composition treats as 0 W.
/// Guards: `source_step_s` must be finite and strictly positive and
/// `source_len` at least 1, else `None`; non-finite ratios yield
/// `None`.
pub fn zoh_resample_index(
    grid: &MarchGrid,
    i: usize,
    source_start_et_s: f64,
    source_step_s: f64,
    source_len: usize,
) -> Option<usize> {
    if !source_step_s.is_finite() || source_step_s <= 0.0 || source_len == 0 {
        return None;
    }
    let ratio = ((grid.start_et_s - source_start_et_s) + i as f64 * grid.step_s) / source_step_s;
    if !ratio.is_finite() {
        return None;
    }
    let snapped = snap_ratio_to_integer(ratio);
    if snapped < 0.0 {
        return None;
    }
    let index = snapped.floor() as usize;
    if index >= source_len {
        return None;
    }
    Some(index)
}
