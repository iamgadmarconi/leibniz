//! Directed channels (N1 + N2, plan DOMAIN layer): one contact (C2) or
//! crosslink (C5) window family lowered into a per-sample
//! capacity/closure series on the shared sim grid through ONE private
//! series-lowering core, plus the [`Duplex`] flag and the single
//! integer-bit rounding helper [`bits_per_step`].
//!
//! FROZEN N1 conventions restated:
//! - Capacity single home: `rate_bps` comes ONLY from the existing
//!   C1–C4 link-budget / modem throughput chain — the C4 achieved
//!   information rate (`rate * (1 - FER)`) when the modem layer is
//!   present, the raw information bit rate (FER `0.0` — ideal coding)
//!   otherwise (the FROZEN fallback) — scaled by the request's
//!   `overhead_efficiency` (the FROZEN throughput convention's
//!   framing/protocol overhead as a single efficiency factor). Never
//!   reimplemented here.
//! - [`bits_per_step`] is THE SINGLE ROUNDING POINT of the whole N1
//!   integer-bit accounting (capacity AND generation per step):
//!   `floor(rate_bps * dt_s)` whole bits.
//! - Closure gate: `closed[i]` = grid time `t_i` inside ANY gate window
//!   with BOTH endpoints inclusive, `t_i = start + i * step_s` computed
//!   as the PRODUCT (identical to the C6 step 5c rule); window edges
//!   between grid samples quantize to the grid (the documented v1 ZOH
//!   approximation).
//! - Grid math single home: the ZOH floor-index lookup into a
//!   coarser source series is `zoh_source_index` in
//!   `comms/link/service.rs` (next to `sample_count` and
//!   `SAMPLE_GRID_SNAP_REL_TOL`) — never re-derived.
//! - Directions (unchanged): uplink = ground to space, downlink = space
//!   to ground, crosslink = space to space; `margin_db = achieved -
//!   required`; closure iff `margin_db >= closure_threshold_db`.
//! - Fully deterministic — no RNG; errors via
//!   `LeibnizError::validation` naming the field, never silent clamps.

use crate::{
    analysis::access::AccessWindow,
    comms::{
        contacts::ContactResult,
        crosslink::CrosslinkContactResult,
        link::{budget::LinkDirection, service::zoh_source_index},
        network::node::NodeId,
        simulation::profile::DataGenerationProfile,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The f64 exact-integer bound `2^53`, bits: the largest per-step /
/// per-buffer bit count the N1 accounting accepts from the float world
/// (every whole number up to it is exactly representable in f64, so the
/// integer engine and the frozen f64 telemetry channels round-trip
/// bit-exactly).
pub(crate) const MAX_EXACT_F64_BITS: f64 = 9_007_199_254_740_992.0;

/// Per-link duplex scheme: how one shared contact window allocates
/// transmit time between the two directions (the FROZEN N1 half-duplex
/// allocation rule lives in `comms/network/flow.rs`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Duplex {
    /// Frequency-division duplex: both directions get the FULL step time
    /// independently.
    Fdd,
    /// Half-duplex (TDD): window time is shared between the directions.
    HalfDuplex {
        /// Fraction of each step allocated to the downlink direction
        /// when BOTH directions are closed, in `[0.0, 1.0]` (the uplink
        /// gets `1.0 - downlink_share`); when exactly one direction is
        /// closed it gets the full step.
        downlink_share: f64,
    },
}

impl Duplex {
    /// Validate the duplex flag: a `HalfDuplex` `downlink_share` must be
    /// finite and within `[0.0, 1.0]` (both endpoints allowed: `0.0` /
    /// `1.0` dedicate every shared step to one direction).
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Fdd => Ok(()),
            Self::HalfDuplex { downlink_share } => {
                if !downlink_share.is_finite() || !(0.0..=1.0).contains(downlink_share) {
                    return Err(LeibnizError::validation(format!(
                        "network duplex HalfDuplex downlink_share must be finite and \
                         within [0.0, 1.0], got {downlink_share}"
                    )));
                }
                Ok(())
            }
        }
    }

    /// Whether this scheme time-shares ONE physical window between the
    /// two directions and therefore requires BOTH directions present
    /// (`HalfDuplex`; time-sharing a single direction is meaningless),
    /// versus granting each direction the full step independently
    /// (`Fdd`). EXHAUSTIVE match — a new duplex variant breaks
    /// compilation here instead of silently falling through a
    /// `matches!` at every request-validation site.
    pub fn requires_both_directions(&self) -> bool {
        match self {
            Self::Fdd => false,
            Self::HalfDuplex { .. } => true,
        }
    }
}

/// Whole bits movable at `rate_bps` over `dt_s` seconds:
/// `floor(rate_bps * dt_s)`.
///
/// THE SINGLE ROUNDING POINT of the whole N1 integer-bit accounting —
/// per-step channel CAPACITY and per-step GENERATION both floor to
/// whole bits here and nowhere else, so the exact `==` conservation
/// identity (generated = delivered + buffered + dropped, per direction)
/// holds in pure `u64` arithmetic downstream.
///
/// # Errors
///
/// Rejects (`LeibnizError::validation` naming the field) a non-finite or
/// negative `rate_bps` or `dt_s`, and a product STRICTLY above `2^53`
/// ([`MAX_EXACT_F64_BITS`], the f64 exact-integer bound) — never
/// silently saturates. A product of exactly `2^53` is accepted (still
/// exactly representable, so the `u64` conversion below is exact).
/// `0.0` inputs are valid and yield `0` bits; `-0.0` compares equal to
/// `0.0` and behaves identically (IEEE 754 total order is NOT used
/// anywhere in the N1 accounting).
///
/// # Exactness
///
/// Whole-number products round-trip exactly: any `rate_bps * dt_s` that
/// is an integer at most `2^53` (e.g. an integer rate times an integer
/// step) yields precisely that many bits — the flooring only ever
/// discards a genuine fractional part, so closed-form test oracles can
/// assert the returned count with `==`.
pub fn bits_per_step(rate_bps: f64, dt_s: f64) -> LeibnizResult<u64> {
    if !rate_bps.is_finite() || rate_bps < 0.0 {
        return Err(LeibnizError::validation(format!(
            "network bits_per_step rate_bps must be finite and >= 0, got {rate_bps}"
        )));
    }
    if !dt_s.is_finite() || dt_s < 0.0 {
        return Err(LeibnizError::validation(format!(
            "network bits_per_step dt_s must be finite and >= 0, got {dt_s}"
        )));
    }
    // Finite * finite of same sign: never NaN; a huge product saturates
    // toward +inf and is caught by the exact-integer bound below.
    let product_bits = rate_bps * dt_s;
    if product_bits > MAX_EXACT_F64_BITS {
        return Err(LeibnizError::validation(format!(
            "network bits_per_step rate_bps * dt_s = {product_bits} exceeds 2^53 \
             ({MAX_EXACT_F64_BITS} bits), the f64 exact-integer bound of the \
             integer-bit accounting"
        )));
    }
    Ok(product_bits.floor() as u64)
}

/// Whole bits one [`DataGenerationProfile`] produces during step
/// `step` of the shared sim grid:
/// `bits_per_step(profile.rate_bps(step as f64 * step_s), step_s)`
/// with grid time computed as the PRODUCT (the frozen grid rule —
/// never repeated addition; profile times are relative to the sim
/// start, the C6 convention).
///
/// THE ONE per-step generation formula, kept beside the single
/// rounding point: `graph::generated_bits_for_step` (the demand-level
/// home the netflow march and the max-flow source arcs share) and the
/// N1/N2 pair-flow march both delegate here — the formula is never
/// re-inlined.
///
/// # Errors
///
/// `LeibnizError::validation` propagated from [`bits_per_step`]: a
/// non-finite or negative profile rate, a non-finite or negative
/// `step_s`, or a `rate * step_s` product beyond `2^53` (the f64
/// exact-integer bound) — junk never floors silently.
pub fn generation_bits_per_step(
    profile: &DataGenerationProfile,
    step: usize,
    step_s: f64,
) -> LeibnizResult<u64> {
    bits_per_step(profile.rate_bps(step as f64 * step_s), step_s)
}

/// One directed edge of the 2-node network: per-sample capacity and
/// closure series on the shared sim grid, `from` node to `to` node.
///
/// The parallel `rate_bps` / `closed` series carry the FROZEN
/// throughput convention already applied: `rate_bps[i]` =
/// `achieved rate * (1 - FER) * overhead_efficiency` (see the module
/// header — capacity is derived, never reimplemented), and `closed[i]`
/// is the drain-eligibility gate (window membership, both endpoints
/// inclusive, schedule already intersected by the caller).
#[derive(Debug, Clone, PartialEq)]
pub struct DirectedChannel {
    /// Transmitting node.
    pub from: NodeId,
    /// Receiving node.
    pub to: NodeId,
    /// Link direction (FROZEN: uplink = ground to space, downlink =
    /// space to ground, crosslink = space to space).
    pub direction: LinkDirection,
    /// Per-sample throughput-convention rate, bit/s (parallel to the
    /// shared sim grid).
    pub rate_bps: Vec<f64>,
    /// Per-sample closure gate (parallel to the shared sim grid).
    pub closed: Vec<bool>,
}

impl DirectedChannel {
    /// Validate the series shape: `rate_bps` and `closed` of equal,
    /// non-zero length; every rate finite and non-negative
    /// (`LeibnizError::validation` naming the field and index).
    pub fn validate_shape(&self) -> LeibnizResult<()> {
        if self.rate_bps.is_empty() || self.rate_bps.len() != self.closed.len() {
            return Err(LeibnizError::validation(format!(
                "network directed channel rate_bps and closed series must have equal \
                 non-zero lengths, got rate_bps length {} and closed length {}",
                self.rate_bps.len(),
                self.closed.len()
            )));
        }
        for (i, rate) in self.rate_bps.iter().enumerate() {
            if !rate.is_finite() || *rate < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "network directed channel rate_bps[{i}] must be finite and >= 0, got {rate}"
                )));
            }
        }
        Ok(())
    }
}

/// The shared sim grid one channel is lowered onto: absolute start,
/// march step, single-home sample count, and the source contact-series
/// step feeding the ZOH lookup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChannelGrid {
    /// Grid start, absolute TDB `et` seconds.
    pub start_et_s: f64,
    /// Sim march step, seconds (grid time is `start + i * step_s`
    /// computed as the PRODUCT — the frozen grid rule).
    pub step_s: f64,
    /// Number of sim samples (the single-home grid-snap `sample_count`
    /// over the span — never re-derived).
    pub sample_count: usize,
    /// Contact-source sample step, seconds: `step_s == source_step_s`
    /// selects the default grid (index-identical lookup, `j = i`); any
    /// other value selects the ZOH floor-index lookup through the
    /// single-home `zoh_source_index` (`comms/link/service.rs`).
    pub source_step_s: f64,
}

impl ChannelGrid {
    /// THE single default-grid definition: EXACT step equality
    /// (`step_s == source_step_s`) selects the index-identical lookup
    /// (`j = i`); any other step selects the single-home ZOH
    /// floor-index lookup. Every consumer (the series lowerings, the
    /// report columns, and the sim services' defensive grid checks)
    /// derives the flag from HERE — never from `sim_step_s.is_none()`,
    /// which diverges when a caller passes the source step explicitly.
    pub fn is_default_grid(&self) -> bool {
        self.step_s == self.source_step_s
    }
}

/// Defensive grid-scalar re-checks shared by every series lowering (the
/// sim services validate their requests at their own boundaries first;
/// this seam still rejects loudly, never trusts — the C6
/// defense-in-depth precedent). `LeibnizError::validation` naming the
/// field.
fn validate_grid(grid: ChannelGrid) -> LeibnizResult<()> {
    if !grid.start_et_s.is_finite() {
        return Err(LeibnizError::validation(format!(
            "network channel grid start_et_s must be finite, got {}",
            grid.start_et_s
        )));
    }
    if !grid.step_s.is_finite() || grid.step_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "network channel grid step_s must be finite and > 0, got {}",
            grid.step_s
        )));
    }
    if !grid.source_step_s.is_finite() || grid.source_step_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "network channel grid source_step_s must be finite and > 0, got {}",
            grid.source_step_s
        )));
    }
    if grid.sample_count == 0 {
        return Err(LeibnizError::validation(
            "network channel grid sample_count must be >= 1, got 0",
        ));
    }
    Ok(())
}

/// FROZEN grid-selection rule shared by every series lowering: exact
/// step equality (`grid.step_s == grid.source_step_s`) selects the
/// default grid — index-identical lookup, series length checked equal
/// to `grid.sample_count`; any other step selects the single-home ZOH
/// floor-index lookup (which clamps to the series end, so no length
/// constraint beyond non-emptiness — the C6 explicit-grid behavior).
/// `series_label` names the source series family (`contact` /
/// `crosslink`) in the rejections.
fn checked_default_grid(
    series_len: usize,
    grid: ChannelGrid,
    series_label: &str,
) -> LeibnizResult<bool> {
    if series_len == 0 {
        return Err(LeibnizError::validation(format!(
            "network channel {series_label} series must be non-empty"
        )));
    }
    let default_grid = grid.is_default_grid();
    if default_grid && series_len != grid.sample_count {
        return Err(LeibnizError::validation(format!(
            "network channel {series_label} series length {series_len} must equal the \
             default-grid sample_count {} (step_s == source_step_s selects the \
             index-identical lookup)",
            grid.sample_count
        )));
    }
    Ok(default_grid)
}

/// (C6 step 5a) FROZEN source-series index shared by every lowering:
/// the default grid uses `j = i` DIRECTLY (no float math; lengths agree
/// by construction, checked by [`checked_default_grid`]); an explicit
/// grid does the ZOH floor-index lookup on the RELATIVE offset `i * dt`
/// through the single-home `zoh_source_index` (`comms/link/service.rs`
/// — never re-derived), clamped to the series end.
fn source_index(i: usize, default_grid: bool, grid: ChannelGrid, series_len: usize) -> usize {
    if default_grid {
        i
    } else {
        zoh_source_index(i, grid.step_s, grid.source_step_s, series_len)
    }
}

/// The ONE private series-lowering core shared by the contact (N1) and
/// crosslink (N2) channel paths: validate the grid and throughput
/// scalars, then march the shared sim grid deriving the parallel
/// `(rate_bps, closed)` columns from one source series
/// (`achieved_info_rate_bps` reads the C4 column of a source sample;
/// `None` means the modem layer is absent and the FROZEN fallback
/// applies).
///
/// FROZEN rules (the C6 steps 5a/5c/5d, restated on the public
/// wrappers):
/// - (5a) source index via [`source_index`] — `j = i` on the default
///   grid, else the single-home ZOH floor index;
/// - (5c) `closed[i]` = `t_i` inside ANY `gate_windows` entry with BOTH
///   endpoints inclusive, `t_i = grid.start_et_s + i * grid.step_s`
///   computed as the PRODUCT (never repeated addition) — the exact
///   formula the contact engines march, so the default grid reproduces
///   the source times bit-for-bit; window edges between grid samples
///   quantize to the grid (the documented v1 ZOH approximation);
/// - (5d) `rate_bps[i]` =
///   `achieved_info_rate_bps(series[j]).unwrap_or(fallback_rate_bps) *
///   overhead_efficiency` — capacity from the EXISTING C1–C4 chain (the
///   C4 modem achieved rate when present, the raw information rate with
///   FER `0.0` otherwise — the FROZEN fallback), never reimplemented;
///   the closure gate itself is applied downstream by the flow march
///   via `closed`.
fn lower_series<S>(
    series: &[S],
    achieved_info_rate_bps: impl Fn(&S) -> Option<f64>,
    series_label: &str,
    gate_windows: &[AccessWindow],
    grid: ChannelGrid,
    overhead_efficiency: f64,
    fallback_rate_bps: f64,
) -> LeibnizResult<(Vec<f64>, Vec<bool>)> {
    // Defensive re-checks (the sim service validates the request at its
    // own boundary first; this seam still rejects loudly, never trusts
    // — the C6 defense-in-depth precedent).
    validate_grid(grid)?;
    if !overhead_efficiency.is_finite() || overhead_efficiency <= 0.0 || overhead_efficiency > 1.0 {
        return Err(LeibnizError::validation(format!(
            "network channel overhead_efficiency must be finite, > 0, and <= 1, \
             got {overhead_efficiency}"
        )));
    }
    if !fallback_rate_bps.is_finite() || fallback_rate_bps < 0.0 {
        return Err(LeibnizError::validation(format!(
            "network channel fallback_rate_bps must be finite and >= 0, got {fallback_rate_bps}"
        )));
    }
    let default_grid = checked_default_grid(series.len(), grid, series_label)?;

    let mut rate_bps = Vec::with_capacity(grid.sample_count);
    let mut closed = Vec::with_capacity(grid.sample_count);
    for i in 0..grid.sample_count {
        // (5c) Grid time as the PRODUCT; (5a) the shared source-index
        // rule.
        let t_i = grid.start_et_s + i as f64 * grid.step_s;
        let j = source_index(i, default_grid, grid, series.len());
        // (5c) FROZEN closure gate: t_i inside ANY gate window, BOTH
        // endpoints inclusive.
        closed.push(
            gate_windows
                .iter()
                .any(|w| t_i >= w.start_epoch_et && t_i <= w.end_epoch_et),
        );
        // (5d) FROZEN capacity rule: the modem achieved rate or the
        // fallback, scaled by the overhead efficiency.
        rate_bps.push(
            achieved_info_rate_bps(&series[j]).unwrap_or(fallback_rate_bps) * overhead_efficiency,
        );
    }
    Ok((rate_bps, closed))
}

/// Lower one C2 [`ContactResult`] into a [`DirectedChannel`] on the
/// shared sim grid (the N1 capacity derivation — REUSES the C1–C4
/// chain's series, never reimplements it).
///
/// FROZEN rules (mirroring the C6 steps 5a/5c/5d exactly):
/// - source index: `j = i` on the default grid (`step_s ==
///   source_step_s`; series length checked equal to
///   `grid.sample_count`), else the ZOH floor index via the single-home
///   `zoh_source_index` (`comms/link/service.rs` — never re-derived);
/// - `closed[i]` = `t_i` inside ANY `gate_windows` entry with BOTH
///   endpoints inclusive, `t_i = grid.start_et_s + i * grid.step_s`
///   computed as the PRODUCT (identical to C6 step 5c; the caller
///   passes the RAW response windows, or their single-home
///   `intersect_windows` intersection with a C8 schedule);
/// - `rate_bps[i]` =
///   `series[j].achieved_info_rate_bps.unwrap_or(fallback_rate_bps) *
///   overhead_efficiency` — the C4 modem achieved rate when present,
///   the raw information rate (FER `0.0`) otherwise (the FROZEN
///   fallback).
///
/// # Errors
///
/// `LeibnizError::validation` naming the field: empty source series,
/// a default-grid series length differing from `grid.sample_count`,
/// non-finite grid scalars, or an out-of-range `overhead_efficiency` /
/// `fallback_rate_bps` (defensive re-checks — the sim service validates
/// them at its own boundary first).
#[expect(
    clippy::too_many_arguments,
    reason = "the frozen N1 scaffold seam: one flat lowering call carrying the \
              grid, the throughput scalars, and the edge identity; bundling \
              them would just move the field list into another struct"
)]
pub fn channel_from_contact(
    result: &ContactResult,
    gate_windows: &[AccessWindow],
    grid: ChannelGrid,
    overhead_efficiency: f64,
    fallback_rate_bps: f64,
    from: NodeId,
    to: NodeId,
    direction: LinkDirection,
) -> LeibnizResult<DirectedChannel> {
    let (rate_bps, closed) = lower_series(
        &result.series,
        |sample| sample.achieved_info_rate_bps,
        "contact",
        gate_windows,
        grid,
        overhead_efficiency,
        fallback_rate_bps,
    )?;
    let channel = DirectedChannel {
        from,
        to,
        direction,
        rate_bps,
        closed,
    };
    // Defensive shape re-validation before handing the edge to the flow
    // march: a non-finite achieved rate in a (hand-built or corrupted)
    // source series rejects loudly here, never propagates silently.
    channel.validate_shape()?;
    Ok(channel)
}

/// Lower one C5 [`CrosslinkContactResult`] into a [`DirectedChannel`]
/// on the shared sim grid (the N2 crosslink capacity derivation —
/// REUSES the C5/C4 chain's series, never reimplements it).
///
/// The lowering rules are IDENTICAL to [`channel_from_contact`] —
/// both paths run the ONE private series-lowering core — with the
/// direction hard-set to [`LinkDirection::Crosslink`]:
/// - source index: `j = i` on the default grid (`grid.step_s ==
///   grid.source_step_s`; series length checked equal to
///   `grid.sample_count`), else the ZOH floor index via the single-home
///   `zoh_source_index` (`comms/link/service.rs` — never re-derived);
/// - `closed[i]` = `t_i` inside ANY `gate_windows` entry with BOTH
///   endpoints inclusive, `t_i = grid.start_et_s + i * grid.step_s`
///   computed as the PRODUCT (the C5 windows already encode Earth-limb
///   occlusion AND link closure; the caller intersects a C8 schedule
///   upstream when present — capacity, closure, and occlusion are NEVER
///   recomputed here);
/// - `rate_bps[i]` =
///   `series[j].achieved_info_rate_bps.unwrap_or(fallback_rate_bps) *
///   overhead_efficiency` — the C4 modem achieved rate when present,
///   the raw information rate (FER `0.0`) otherwise (the FROZEN
///   fallback).
///
/// # Errors
///
/// `LeibnizError::validation` naming the field — the IDENTICAL
/// defensive rejections to [`channel_from_contact`]: non-finite grid
/// scalars, out-of-range throughput scalars, an empty source series, a
/// default-grid series length differing from `grid.sample_count`, and a
/// non-finite series rate (via [`DirectedChannel::validate_shape`]).
pub fn channel_from_crosslink(
    result: &CrosslinkContactResult,
    gate_windows: &[AccessWindow],
    grid: ChannelGrid,
    overhead_efficiency: f64,
    fallback_rate_bps: f64,
    from: NodeId,
    to: NodeId,
) -> LeibnizResult<DirectedChannel> {
    let (rate_bps, closed) = lower_series(
        &result.series,
        |sample| sample.achieved_info_rate_bps,
        "crosslink",
        gate_windows,
        grid,
        overhead_efficiency,
        fallback_rate_bps,
    )?;
    let channel = DirectedChannel {
        from,
        to,
        // FROZEN N2 rule: an ISL edge is always a crosslink (space to
        // space) — the direction is hard-set, never caller-chosen.
        direction: LinkDirection::Crosslink,
        rate_bps,
        closed,
    };
    // Defensive shape re-validation before handing the edge to the flow
    // march (identical to the contact path): a non-finite achieved rate
    // in a (hand-built or corrupted) source series rejects loudly here,
    // never propagates silently.
    channel.validate_shape()?;
    Ok(channel)
}

/// Per-sim-sample `(margin_db, occluded)` report columns of one C5
/// [`CrosslinkContactResult`] on the shared sim grid — consumed by the
/// N2 `IslSimulationService` for its per-direction report.
///
/// Uses the SAME source-index mapping as the channel lowerings (the C6
/// steps 5a/5b rule): `j = i` on the default grid (`grid.step_s ==
/// grid.source_step_s`; series length checked equal to
/// `grid.sample_count`), else the single-home ZOH floor index via
/// `zoh_source_index` (`comms/link/service.rs` — never re-derived) —
/// so the report columns stay sample-aligned with the capacity series.
/// The columns are pass-through: occluded rows carry physically
/// meaningless margins (the C5 self-describing-row convention), so no
/// finiteness check applies here.
///
/// # Errors
///
/// `LeibnizError::validation` naming the field: the same grid-scalar
/// and source-series rejections as [`channel_from_crosslink`] (no
/// throughput scalars here — these are report columns, not capacity).
pub fn crosslink_columns(
    result: &CrosslinkContactResult,
    grid: ChannelGrid,
) -> LeibnizResult<(Vec<f64>, Vec<bool>)> {
    validate_grid(grid)?;
    let series_len = result.series.len();
    let default_grid = checked_default_grid(series_len, grid, "crosslink")?;

    let mut margin_db = Vec::with_capacity(grid.sample_count);
    let mut occluded = Vec::with_capacity(grid.sample_count);
    for i in 0..grid.sample_count {
        // The SAME source-index mapping as the channel lowerings (C6
        // step 5a) — report and capacity columns never drift apart.
        let j = source_index(i, default_grid, grid, series_len);
        margin_db.push(result.series[j].margin_db);
        occluded.push(result.series[j].occluded);
    }
    Ok((margin_db, occluded))
}

/// Per-sim-sample margin report column of one C2 [`ContactResult`] on
/// the shared sim grid — the contact counterpart of
/// [`crosslink_columns`], consumed by the N1
/// `NetworkSimulationService` per-direction report.
///
/// Uses the SAME source-index mapping as the channel lowerings (the C6
/// steps 5a/5b rule): `j = i` on the default grid
/// ([`ChannelGrid::is_default_grid`] — exact step equality; series
/// length checked equal to `grid.sample_count`), else the single-home
/// ZOH floor index via `zoh_source_index` (`comms/link/service.rs` —
/// never re-derived) — so the report column stays sample-aligned with
/// the capacity series.
///
/// # Errors
///
/// `LeibnizError::validation` naming the field: the same grid-scalar
/// and source-series rejections as [`channel_from_contact`] (no
/// throughput scalars here — this is a report column, not capacity).
pub fn contact_columns(result: &ContactResult, grid: ChannelGrid) -> LeibnizResult<Vec<f64>> {
    validate_grid(grid)?;
    let series_len = result.series.len();
    let default_grid = checked_default_grid(series_len, grid, "contact")?;

    Ok((0..grid.sample_count)
        .map(|i| {
            // The SAME source-index mapping as the channel lowerings
            // (C6 step 5a) — report and capacity columns never drift.
            let j = source_index(i, default_grid, grid, series_len);
            result.series[j].margin_db
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{contacts::ContactSamplePoint, crosslink::CrosslinkSamplePoint};

    /// A realistic TDB epoch (of order 8e8 s past J2000) so grid-time
    /// arithmetic is exercised at flight-like float magnitudes.
    const EPOCH_ET_S: f64 = 8.0e8;

    /// Hand-built contact sample: only `t_et_s` and
    /// `achieved_info_rate_bps` matter to the channel lowering (the
    /// geometry/Doppler/margin columns are inert here).
    fn sample(t_et_s: f64, achieved_info_rate_bps: Option<f64>) -> ContactSamplePoint {
        ContactSamplePoint {
            t_et_s,
            azimuth_rad: 0.0,
            elevation_rad: 0.5,
            range_km: 1000.0,
            range_rate_km_s: 0.0,
            doppler_hz: 0.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps,
            margin_db: 3.0,
            atmospheric_db: 0.0,
            off_boresight_rad: None,
            pointing_loss_db: None,
            above_min_elevation: true,
        }
    }

    /// Hand-built gate window (absolute `et` endpoints; the tca fields
    /// are inert to the membership gate).
    fn window(start_epoch_et: f64, end_epoch_et: f64) -> AccessWindow {
        AccessWindow {
            start_epoch_et,
            end_epoch_et,
            duration_s: end_epoch_et - start_epoch_et,
            tca_epoch_et: 0.5 * (start_epoch_et + end_epoch_et),
            tca_range_km: 1000.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }
    }

    /// Contact result on the default grid: `n` samples at `step_s`
    /// starting at [`EPOCH_ET_S`], rates from the provided column.
    fn contact(step_s: f64, rates: &[Option<f64>]) -> ContactResult {
        ContactResult {
            windows: Vec::new(),
            series: rates
                .iter()
                .enumerate()
                .map(|(i, &rate)| sample(EPOCH_ET_S + i as f64 * step_s, rate))
                .collect(),
        }
    }

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("test node id is non-empty")
    }

    fn expect_validation_error<T: std::fmt::Debug>(result: LeibnizResult<T>, needles: &[&str]) {
        let err = result.expect_err("input should be rejected").to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    // -----------------------------------------------------------------
    // bits_per_step — THE SINGLE ROUNDING POINT
    // -----------------------------------------------------------------

    /// Integer products round-trip exactly through the single rounding
    /// point (the closed-form-oracle guarantee), zero inputs yield zero
    /// bits, and `-0.0` behaves as `0.0`.
    #[test]
    fn bits_per_step_integer_products_round_trip_exactly() {
        for (rate_bps, dt_s, expected) in [
            (2.0e6, 64.0, 128_000_000_u64),
            (1.0, 1.0, 1),
            (9600.0, 10.0, 96_000),
            (0.0, 512.0, 0),
            (1.0e9, 0.0, 0),
            (-0.0, 1.0, 0),
            (1.0, -0.0, 0),
        ] {
            assert_eq!(
                bits_per_step(rate_bps, dt_s).expect("valid inputs should pass"),
                expected,
                "rate {rate_bps} bit/s over {dt_s} s"
            );
        }
    }

    /// Fractional products floor DOWN to whole bits — never round to
    /// nearest, never up.
    #[test]
    fn bits_per_step_fractional_products_floor_down() {
        for (rate_bps, dt_s, expected) in [
            (1.5, 1.0, 1_u64),
            (0.999_999, 1.0, 0),
            (1.0e6, 0.5000004, 500_000),
            (10.0 / 3.0, 1.0, 3),
        ] {
            assert_eq!(
                bits_per_step(rate_bps, dt_s).expect("valid inputs should pass"),
                expected,
                "rate {rate_bps} bit/s over {dt_s} s"
            );
        }
    }

    /// The exact-integer bound: a product of exactly `2^53` is accepted
    /// (and converts exactly); anything strictly above rejects loudly.
    #[test]
    fn bits_per_step_boundary_at_two_pow_53() {
        assert_eq!(
            bits_per_step(MAX_EXACT_F64_BITS, 1.0).expect("2^53 exactly should pass"),
            9_007_199_254_740_992
        );
        expect_validation_error(
            bits_per_step(MAX_EXACT_F64_BITS, 2.0),
            &["bits_per_step", "2^53"],
        );
        expect_validation_error(
            bits_per_step(f64::MAX, f64::MAX),
            &["bits_per_step", "2^53"],
        );
    }

    /// Non-finite / negative inputs reject with the field named — never
    /// silently clamp.
    #[test]
    fn bits_per_step_rejects_invalid_inputs() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0] {
            expect_validation_error(bits_per_step(bad, 1.0), &["bits_per_step", "rate_bps"]);
            expect_validation_error(bits_per_step(1.0, bad), &["bits_per_step", "dt_s"]);
        }
    }

    // -----------------------------------------------------------------
    // Duplex::validate
    // -----------------------------------------------------------------

    /// Accept/reject sweep: FDD is always valid; a half-duplex share is
    /// valid on the CLOSED interval [0, 1] and rejected outside it or
    /// non-finite.
    #[test]
    fn duplex_validation_sweep() {
        Duplex::Fdd.validate().expect("FDD is always valid");
        for share in [0.0, 0.25, 0.5, 1.0] {
            Duplex::HalfDuplex {
                downlink_share: share,
            }
            .validate()
            .unwrap_or_else(|err| panic!("share {share} should validate: {err}"));
        }
        for share in [-0.1, 1.5, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            expect_validation_error(
                Duplex::HalfDuplex {
                    downlink_share: share,
                }
                .validate(),
                &["downlink_share", "[0.0, 1.0]"],
            );
        }
    }

    // -----------------------------------------------------------------
    // DirectedChannel::validate_shape
    // -----------------------------------------------------------------

    /// Shape validation: equal non-zero lengths pass; empty, mismatched,
    /// non-finite, and negative rate series reject naming the field (and
    /// index).
    #[test]
    fn validate_shape_accepts_and_rejects() {
        let valid = DirectedChannel {
            from: node("sc"),
            to: node("gs"),
            direction: LinkDirection::Downlink,
            rate_bps: vec![0.0, 1.0e6],
            closed: vec![false, true],
        };
        valid.validate_shape().expect("valid shape should pass");

        let mut empty = valid.clone();
        empty.rate_bps.clear();
        empty.closed.clear();
        expect_validation_error(empty.validate_shape(), &["rate_bps", "non-zero"]);

        let mut mismatched = valid.clone();
        mismatched.closed.push(true);
        expect_validation_error(mismatched.validate_shape(), &["rate_bps", "closed"]);

        for bad in [f64::NAN, f64::INFINITY, -1.0] {
            let mut invalid_rate = valid.clone();
            invalid_rate.rate_bps[1] = bad;
            expect_validation_error(invalid_rate.validate_shape(), &["rate_bps[1]"]);
        }
    }

    // -----------------------------------------------------------------
    // channel_from_contact
    // -----------------------------------------------------------------

    /// Default grid (`step_s == source_step_s`): closed flags match gate
    /// window membership with BOTH endpoints inclusive (including a
    /// degenerate single-instant window); the identity fields carry
    /// through.
    #[test]
    fn default_grid_closure_gate_membership_inclusive_endpoints() {
        let step_s = 10.0;
        let n = 13;
        let rates = vec![Some(2.0e6); n];
        let result = contact(step_s, &rates);
        // Window endpoints ON grid samples (as the PRODUCT — the same
        // formula the lowering marches) plus a degenerate one-sample
        // window: i = 2..=5 and i = 10 must be closed.
        let gate_windows = [
            window(EPOCH_ET_S + 2.0 * step_s, EPOCH_ET_S + 5.0 * step_s),
            window(EPOCH_ET_S + 10.0 * step_s, EPOCH_ET_S + 10.0 * step_s),
        ];
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s: step_s,
        };
        let channel = channel_from_contact(
            &result,
            &gate_windows,
            grid,
            1.0,
            1.0e6,
            node("sc"),
            node("gs"),
            LinkDirection::Downlink,
        )
        .expect("default-grid lowering should succeed");

        assert_eq!(channel.from, node("sc"));
        assert_eq!(channel.to, node("gs"));
        assert_eq!(channel.direction, LinkDirection::Downlink);
        assert_eq!(channel.rate_bps.len(), n);
        assert_eq!(channel.closed.len(), n);
        for (i, &closed) in channel.closed.iter().enumerate() {
            let t_i = EPOCH_ET_S + i as f64 * step_s;
            let inside = gate_windows
                .iter()
                .any(|w| t_i >= w.start_epoch_et && t_i <= w.end_epoch_et);
            assert_eq!(closed, inside, "closed[{i}] at t = {t_i}");
            assert_eq!(closed, (2..=5).contains(&i) || i == 10, "closed[{i}]");
        }
    }

    /// The rate column: the C4 modem achieved rate when present, the raw
    /// information-rate fallback otherwise, BOTH scaled by the overhead
    /// efficiency — asserted with exact `==` (products of exactly
    /// representable factors).
    #[test]
    fn rate_column_modem_present_vs_fallback_with_overhead_scaling() {
        let step_s = 10.0;
        let overhead_efficiency = 0.75;
        let fallback_rate_bps = 1.0e6;
        // Modem present on the first half of the pass, absent after.
        let rates: Vec<Option<f64>> = (0..8).map(|i| (i < 4).then_some(2.0e6)).collect();
        let result = contact(step_s, &rates);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 8,
            source_step_s: step_s,
        };
        let channel = channel_from_contact(
            &result,
            &[window(EPOCH_ET_S, EPOCH_ET_S + 7.0 * step_s)],
            grid,
            overhead_efficiency,
            fallback_rate_bps,
            node("sc"),
            node("gs"),
            LinkDirection::Downlink,
        )
        .expect("lowering should succeed");

        for (i, &rate) in channel.rate_bps.iter().enumerate() {
            let expected = if i < 4 {
                2.0e6 * overhead_efficiency
            } else {
                fallback_rate_bps * overhead_efficiency
            };
            assert_eq!(rate, expected, "rate_bps[{i}]");
        }
    }

    /// Explicit finer grid: the source index is the single-home ZOH
    /// floor index — each source sample's rate is held across its
    /// sub-steps and the lookup clamps at the series end. Cross-checked
    /// BOTH against the hand-computed hold pattern and against
    /// `zoh_source_index` itself (the never-re-derived contract).
    #[test]
    fn explicit_grid_zoh_holds_source_samples_and_clamps() {
        let source_step_s = 8.0;
        let step_s = 2.0;
        // 4 source samples (offsets 0, 8, 16, 24 s) with distinct rates;
        // 17 sim samples (offsets 0..=32 s) run one source step PAST the
        // series end to exercise the clamp.
        let rates = [Some(1.0e6), Some(2.0e6), Some(3.0e6), Some(4.0e6)];
        let result = contact(source_step_s, &rates);
        let n = 17;
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s,
        };
        let channel = channel_from_contact(
            &result,
            &[window(EPOCH_ET_S, EPOCH_ET_S + 32.0)],
            grid,
            1.0,
            0.5e6,
            node("sc"),
            node("gs"),
            LinkDirection::Downlink,
        )
        .expect("explicit-grid lowering should succeed");

        assert_eq!(channel.rate_bps.len(), n);
        for i in 0..n {
            // Hand-computed hold pattern: j = floor(i / 4), clamped to 3.
            let j_expected = (i / 4).min(3);
            assert_eq!(
                channel.rate_bps[i],
                rates[j_expected].expect("fixture rates are all Some"),
                "rate_bps[{i}] should hold source sample {j_expected}"
            );
            // And the single-home helper agrees (never re-derived).
            let j_home = zoh_source_index(i, step_s, source_step_s, rates.len());
            assert_eq!(j_expected, j_home, "zoh index at sim sample {i}");
        }
    }

    /// Explicit grid with a decimal (binary-inexact) step pair: the rate
    /// column must match the single-home `zoh_source_index` column
    /// sample-for-sample (the snap rule lives THERE, not here).
    #[test]
    fn explicit_grid_decimal_steps_match_single_home_index() {
        let source_step_s = 0.1;
        let step_s = 0.05;
        let rates: Vec<Option<f64>> = (0..7).map(|j| Some(1.0e6 + j as f64)).collect();
        let result = contact(source_step_s, &rates);
        let n = 25;
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s,
        };
        let channel = channel_from_contact(
            &result,
            &[],
            grid,
            1.0,
            0.0,
            node("sc"),
            node("gs"),
            LinkDirection::Downlink,
        )
        .expect("explicit-grid lowering should succeed");

        for i in 0..n {
            let j = zoh_source_index(i, step_s, source_step_s, rates.len());
            assert_eq!(
                channel.rate_bps[i],
                rates[j].expect("fixture rates are all Some"),
                "rate_bps[{i}] should follow the single-home index {j}"
            );
        }
        // No gate windows: the closure gate is never open.
        assert!(channel.closed.iter().all(|&closed| !closed));
    }

    /// Every lowering rejection names the offending field: grid scalars,
    /// throughput scalars, empty series, default-grid length mismatch,
    /// and a non-finite series rate (caught by the defensive shape
    /// re-validation, naming the index).
    #[test]
    fn channel_from_contact_rejections() {
        let step_s = 10.0;
        let result = contact(step_s, &[Some(1.0e6), Some(1.0e6)]);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 2,
            source_step_s: step_s,
        };
        let lower = |result: &ContactResult, grid: ChannelGrid, overhead: f64, fallback: f64| {
            channel_from_contact(
                result,
                &[],
                grid,
                overhead,
                fallback,
                node("sc"),
                node("gs"),
                LinkDirection::Downlink,
            )
        };

        // Grid scalar rules.
        for bad_start in [f64::NAN, f64::INFINITY] {
            let mut bad = grid;
            bad.start_et_s = bad_start;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["start_et_s", "finite"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.step_s = bad_step;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["step_s", "> 0"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.source_step_s = bad_step;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["source_step_s", "> 0"]);
        }
        let mut bad = grid;
        bad.sample_count = 0;
        expect_validation_error(lower(&result, bad, 1.0, 0.0), &["sample_count", ">= 1"]);

        // Throughput scalar rules (the C6 rule-e bounds).
        for bad_overhead in [0.0, -0.25, 1.5, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                lower(&result, grid, bad_overhead, 0.0),
                &["overhead_efficiency", "<= 1"],
            );
        }
        for bad_fallback in [-1.0, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                lower(&result, grid, 1.0, bad_fallback),
                &["fallback_rate_bps", ">= 0"],
            );
        }

        // Empty source series.
        let empty = ContactResult {
            windows: Vec::new(),
            series: Vec::new(),
        };
        expect_validation_error(lower(&empty, grid, 1.0, 0.0), &["series", "non-empty"]);

        // Default-grid length mismatch (step_s == source_step_s but the
        // series is shorter than the grid).
        let mut mismatched_grid = grid;
        mismatched_grid.sample_count = 3;
        expect_validation_error(
            lower(&result, mismatched_grid, 1.0, 0.0),
            &["series length 2", "sample_count 3"],
        );

        // A non-finite achieved rate in the series is caught by the
        // defensive shape re-validation, naming the index.
        let corrupted = contact(step_s, &[Some(1.0e6), Some(f64::NAN)]);
        expect_validation_error(lower(&corrupted, grid, 1.0, 0.0), &["rate_bps[1]"]);
    }

    /// Bit-identical replay (the REQUIRED N1 determinism invariant): two
    /// independent lowerings of the same inputs compare equal with `==`.
    #[test]
    fn channel_from_contact_deterministic_replay() {
        let build = || {
            let step_s = 5.0;
            let rates: Vec<Option<f64>> = (0..9).map(|j| (j % 3 != 0).then_some(1.7e6)).collect();
            let result = contact(step_s, &rates);
            channel_from_contact(
                &result,
                &[window(EPOCH_ET_S + 10.0, EPOCH_ET_S + 30.0)],
                ChannelGrid {
                    start_et_s: EPOCH_ET_S,
                    step_s,
                    sample_count: 9,
                    source_step_s: step_s,
                },
                0.9,
                1.1e6,
                node("sc"),
                node("gs"),
                LinkDirection::Downlink,
            )
            .expect("lowering should succeed")
        };
        assert_eq!(build(), build(), "replay must be bit-identical");
    }

    // -----------------------------------------------------------------
    // channel_from_crosslink / crosslink_columns (N2)
    // -----------------------------------------------------------------

    /// Hand-built crosslink sample: only `t_et_s`,
    /// `achieved_info_rate_bps`, `margin_db`, and `occluded` matter to
    /// the N2 lowering / report columns (the geometry/Doppler columns
    /// are inert here).
    fn crosslink_sample(
        t_et_s: f64,
        achieved_info_rate_bps: Option<f64>,
        margin_db: f64,
        occluded: bool,
    ) -> CrosslinkSamplePoint {
        CrosslinkSamplePoint {
            t_et_s,
            range_km: 2000.0,
            range_rate_km_s: 0.0,
            doppler_hz: 0.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps,
            margin_db,
            occluded,
        }
    }

    /// Crosslink result on the default grid: one row per
    /// `(achieved_info_rate_bps, margin_db, occluded)` tuple at `step_s`
    /// starting at [`EPOCH_ET_S`].
    fn crosslink(step_s: f64, rows: &[(Option<f64>, f64, bool)]) -> CrosslinkContactResult {
        CrosslinkContactResult {
            windows: Vec::new(),
            series: rows
                .iter()
                .enumerate()
                .map(|(i, &(rate, margin_db, occluded))| {
                    crosslink_sample(EPOCH_ET_S + i as f64 * step_s, rate, margin_db, occluded)
                })
                .collect(),
        }
    }

    /// Default grid: closed flags match gate window membership with
    /// BOTH endpoints inclusive (including a degenerate single-instant
    /// window), the identity fields carry through, and the direction is
    /// HARD-SET to crosslink (never caller-chosen).
    #[test]
    fn crosslink_default_grid_gate_membership_and_hard_set_direction() {
        let step_s = 10.0;
        let n = 13;
        let rows: Vec<(Option<f64>, f64, bool)> =
            (0..n).map(|_| (Some(2.0e6), 3.0, false)).collect();
        let result = crosslink(step_s, &rows);
        // Window endpoints ON grid samples (as the PRODUCT — the same
        // formula the lowering marches) plus a degenerate one-sample
        // window: i = 2..=5 and i = 10 must be closed.
        let gate_windows = [
            window(EPOCH_ET_S + 2.0 * step_s, EPOCH_ET_S + 5.0 * step_s),
            window(EPOCH_ET_S + 10.0 * step_s, EPOCH_ET_S + 10.0 * step_s),
        ];
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s: step_s,
        };
        let channel = channel_from_crosslink(
            &result,
            &gate_windows,
            grid,
            1.0,
            1.0e6,
            node("sc-a"),
            node("sc-b"),
        )
        .expect("default-grid crosslink lowering should succeed");

        assert_eq!(channel.from, node("sc-a"));
        assert_eq!(channel.to, node("sc-b"));
        assert_eq!(channel.direction, LinkDirection::Crosslink);
        assert_eq!(channel.rate_bps.len(), n);
        assert_eq!(channel.closed.len(), n);
        for (i, &closed) in channel.closed.iter().enumerate() {
            assert_eq!(closed, (2..=5).contains(&i) || i == 10, "closed[{i}]");
        }
    }

    /// The crosslink rate column: the C4 modem achieved rate when
    /// present, the raw information-rate fallback otherwise, BOTH scaled
    /// by the overhead efficiency — asserted with exact `==` (products
    /// of exactly representable factors).
    #[test]
    fn crosslink_rate_column_modem_present_vs_fallback_with_overhead_scaling() {
        let step_s = 10.0;
        let overhead_efficiency = 0.75;
        let fallback_rate_bps = 1.0e6;
        // Modem present on the first half of the pass, absent after.
        let rows: Vec<(Option<f64>, f64, bool)> = (0..8)
            .map(|i| ((i < 4).then_some(2.0e6), 3.0, false))
            .collect();
        let result = crosslink(step_s, &rows);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 8,
            source_step_s: step_s,
        };
        let channel = channel_from_crosslink(
            &result,
            &[window(EPOCH_ET_S, EPOCH_ET_S + 7.0 * step_s)],
            grid,
            overhead_efficiency,
            fallback_rate_bps,
            node("sc-a"),
            node("sc-b"),
        )
        .expect("crosslink lowering should succeed");

        for (i, &rate) in channel.rate_bps.iter().enumerate() {
            let expected = if i < 4 {
                2.0e6 * overhead_efficiency
            } else {
                fallback_rate_bps * overhead_efficiency
            };
            assert_eq!(rate, expected, "rate_bps[{i}]");
        }
    }

    /// The contact and crosslink lowerings share ONE core: identical
    /// source rate columns on the identical grid produce a bit-identical
    /// channel (full struct `==`) once the contact path is given the
    /// same edge identity and direction.
    #[test]
    fn crosslink_and_contact_lowerings_share_one_core() {
        let step_s = 5.0;
        let rates: Vec<Option<f64>> = (0..9).map(|j| (j % 3 != 0).then_some(1.7e6)).collect();
        let contact_result = contact(step_s, &rates);
        let crosslink_rows: Vec<(Option<f64>, f64, bool)> =
            rates.iter().map(|&rate| (rate, -2.0, false)).collect();
        let crosslink_result = crosslink(step_s, &crosslink_rows);
        let gate_windows = [window(EPOCH_ET_S + 10.0, EPOCH_ET_S + 30.0)];
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 9,
            source_step_s: step_s,
        };
        let via_contact = channel_from_contact(
            &contact_result,
            &gate_windows,
            grid,
            0.9,
            1.1e6,
            node("sc-a"),
            node("sc-b"),
            LinkDirection::Crosslink,
        )
        .expect("contact lowering should succeed");
        let via_crosslink = channel_from_crosslink(
            &crosslink_result,
            &gate_windows,
            grid,
            0.9,
            1.1e6,
            node("sc-a"),
            node("sc-b"),
        )
        .expect("crosslink lowering should succeed");
        assert_eq!(via_contact, via_crosslink, "one shared lowering core");
    }

    /// Explicit finer grid: the crosslink source index is the
    /// single-home ZOH floor index — each source sample's rate is held
    /// across its sub-steps and the lookup clamps at the series end.
    /// Cross-checked BOTH against the hand-computed hold pattern and
    /// against `zoh_source_index` itself (the never-re-derived
    /// contract).
    #[test]
    fn crosslink_explicit_grid_zoh_holds_source_samples_and_clamps() {
        let source_step_s = 8.0;
        let step_s = 2.0;
        // 4 source samples (offsets 0, 8, 16, 24 s) with distinct rates;
        // 17 sim samples (offsets 0..=32 s) run one source step PAST the
        // series end to exercise the clamp.
        let rows = [
            (Some(1.0e6), 1.0, false),
            (Some(2.0e6), 2.0, false),
            (Some(3.0e6), 3.0, true),
            (Some(4.0e6), 4.0, false),
        ];
        let result = crosslink(source_step_s, &rows);
        let n = 17;
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s,
        };
        let channel = channel_from_crosslink(
            &result,
            &[window(EPOCH_ET_S, EPOCH_ET_S + 32.0)],
            grid,
            1.0,
            0.5e6,
            node("sc-a"),
            node("sc-b"),
        )
        .expect("explicit-grid crosslink lowering should succeed");

        assert_eq!(channel.rate_bps.len(), n);
        for i in 0..n {
            // Hand-computed hold pattern: j = floor(i / 4), clamped to 3.
            let j_expected = (i / 4).min(3);
            assert_eq!(
                channel.rate_bps[i],
                rows[j_expected].0.expect("fixture rates are all Some"),
                "rate_bps[{i}] should hold source sample {j_expected}"
            );
            // And the single-home helper agrees (never re-derived).
            let j_home = zoh_source_index(i, step_s, source_step_s, rows.len());
            assert_eq!(j_expected, j_home, "zoh index at sim sample {i}");
        }
    }

    /// `crosslink_columns` on the default grid: the report columns are
    /// the source columns row-for-row (index-identical lookup), margins
    /// compared with exact `==`.
    #[test]
    fn crosslink_columns_default_grid_maps_rows_index_identically() {
        let step_s = 10.0;
        let rows = [
            (Some(2.0e6), 3.5, false),
            (None, -1.25, true),
            (Some(1.0e6), 0.0, false),
            (None, 7.0, true),
        ];
        let result = crosslink(step_s, &rows);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: rows.len(),
            source_step_s: step_s,
        };
        let (margin_db, occluded) =
            crosslink_columns(&result, grid).expect("default-grid columns should succeed");

        assert_eq!(margin_db.len(), rows.len());
        assert_eq!(occluded.len(), rows.len());
        for (i, &(_, expected_margin, expected_occluded)) in rows.iter().enumerate() {
            assert_eq!(margin_db[i], expected_margin, "margin_db[{i}]");
            assert_eq!(occluded[i], expected_occluded, "occluded[{i}]");
        }
    }

    /// `crosslink_columns` on an explicit finer grid: both columns
    /// follow the single-home ZOH floor index sample-for-sample
    /// (including the end clamp) — the SAME mapping as the capacity
    /// lowering, so report and capacity never drift apart.
    #[test]
    fn crosslink_columns_explicit_grid_follows_single_home_index() {
        let source_step_s = 8.0;
        let step_s = 2.0;
        let rows = [
            (Some(1.0e6), 1.0, false),
            (Some(2.0e6), 2.0, true),
            (Some(3.0e6), 3.0, false),
            (Some(4.0e6), 4.0, true),
        ];
        let result = crosslink(source_step_s, &rows);
        let n = 17;
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s,
        };
        let (margin_db, occluded) =
            crosslink_columns(&result, grid).expect("explicit-grid columns should succeed");

        assert_eq!(margin_db.len(), n);
        assert_eq!(occluded.len(), n);
        for i in 0..n {
            let j = zoh_source_index(i, step_s, source_step_s, rows.len());
            assert_eq!(
                margin_db[i], rows[j].1,
                "margin_db[{i}] should follow index {j}"
            );
            assert_eq!(
                occluded[i], rows[j].2,
                "occluded[{i}] should follow index {j}"
            );
        }
    }

    /// Every crosslink-lowering rejection names the offending field:
    /// grid scalars, throughput scalars, empty series, default-grid
    /// length mismatch (naming the CROSSLINK series family), and a
    /// non-finite series rate (caught by the defensive shape
    /// re-validation, naming the index).
    #[test]
    fn channel_from_crosslink_rejections() {
        let step_s = 10.0;
        let rows = [(Some(1.0e6), 3.0, false), (Some(1.0e6), 3.0, false)];
        let result = crosslink(step_s, &rows);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 2,
            source_step_s: step_s,
        };
        let lower =
            |result: &CrosslinkContactResult, grid: ChannelGrid, overhead: f64, fallback: f64| {
                channel_from_crosslink(
                    result,
                    &[],
                    grid,
                    overhead,
                    fallback,
                    node("sc-a"),
                    node("sc-b"),
                )
            };

        // Grid scalar rules (shared with the contact path).
        for bad_start in [f64::NAN, f64::INFINITY] {
            let mut bad = grid;
            bad.start_et_s = bad_start;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["start_et_s", "finite"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.step_s = bad_step;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["step_s", "> 0"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.source_step_s = bad_step;
            expect_validation_error(lower(&result, bad, 1.0, 0.0), &["source_step_s", "> 0"]);
        }
        let mut bad = grid;
        bad.sample_count = 0;
        expect_validation_error(lower(&result, bad, 1.0, 0.0), &["sample_count", ">= 1"]);

        // Throughput scalar rules (the C6 rule-e bounds).
        for bad_overhead in [0.0, -0.25, 1.5, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                lower(&result, grid, bad_overhead, 0.0),
                &["overhead_efficiency", "<= 1"],
            );
        }
        for bad_fallback in [-1.0, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                lower(&result, grid, 1.0, bad_fallback),
                &["fallback_rate_bps", ">= 0"],
            );
        }

        // Empty source series (naming the crosslink family).
        let empty = CrosslinkContactResult {
            windows: Vec::new(),
            series: Vec::new(),
        };
        expect_validation_error(
            lower(&empty, grid, 1.0, 0.0),
            &["crosslink series", "non-empty"],
        );

        // Default-grid length mismatch (step_s == source_step_s but the
        // series is shorter than the grid).
        let mut mismatched_grid = grid;
        mismatched_grid.sample_count = 3;
        expect_validation_error(
            lower(&result, mismatched_grid, 1.0, 0.0),
            &["crosslink series length 2", "sample_count 3"],
        );

        // A non-finite achieved rate in the series is caught by the
        // defensive shape re-validation, naming the index.
        let corrupted = crosslink(
            step_s,
            &[(Some(1.0e6), 3.0, false), (Some(f64::NAN), 3.0, false)],
        );
        expect_validation_error(lower(&corrupted, grid, 1.0, 0.0), &["rate_bps[1]"]);
    }

    /// Every `crosslink_columns` rejection names the offending field:
    /// the same grid-scalar and source-series rules as the channel
    /// lowering (no throughput scalars — report columns only).
    #[test]
    fn crosslink_columns_rejections() {
        let step_s = 10.0;
        let rows = [(Some(1.0e6), 3.0, false), (Some(1.0e6), 3.0, false)];
        let result = crosslink(step_s, &rows);
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 2,
            source_step_s: step_s,
        };

        // Grid scalar rules.
        for bad_start in [f64::NAN, f64::INFINITY] {
            let mut bad = grid;
            bad.start_et_s = bad_start;
            expect_validation_error(crosslink_columns(&result, bad), &["start_et_s", "finite"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.step_s = bad_step;
            expect_validation_error(crosslink_columns(&result, bad), &["step_s", "> 0"]);
        }
        for bad_step in [f64::NAN, 0.0, -1.0] {
            let mut bad = grid;
            bad.source_step_s = bad_step;
            expect_validation_error(crosslink_columns(&result, bad), &["source_step_s", "> 0"]);
        }
        let mut bad = grid;
        bad.sample_count = 0;
        expect_validation_error(crosslink_columns(&result, bad), &["sample_count", ">= 1"]);

        // Empty source series.
        let empty = CrosslinkContactResult {
            windows: Vec::new(),
            series: Vec::new(),
        };
        expect_validation_error(
            crosslink_columns(&empty, grid),
            &["crosslink series", "non-empty"],
        );

        // Default-grid length mismatch.
        let mut mismatched_grid = grid;
        mismatched_grid.sample_count = 3;
        expect_validation_error(
            crosslink_columns(&result, mismatched_grid),
            &["crosslink series length 2", "sample_count 3"],
        );
    }

    /// Bit-identical replay (the REQUIRED N2 determinism invariant):
    /// two independent crosslink lowerings — channel AND report columns
    /// — of the same inputs compare equal with `==`.
    #[test]
    fn crosslink_lowering_deterministic_replay() {
        let step_s = 5.0;
        let build_result = || {
            let rows: Vec<(Option<f64>, f64, bool)> = (0..9)
                .map(|j| {
                    (
                        (j % 3 != 0).then_some(1.7e6),
                        0.5 * j as f64 - 2.0,
                        j % 4 == 0,
                    )
                })
                .collect();
            crosslink(step_s, &rows)
        };
        let grid = ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 9,
            source_step_s: step_s,
        };
        let build_channel = || {
            channel_from_crosslink(
                &build_result(),
                &[window(EPOCH_ET_S + 10.0, EPOCH_ET_S + 30.0)],
                grid,
                0.9,
                1.1e6,
                node("sc-a"),
                node("sc-b"),
            )
            .expect("crosslink lowering should succeed")
        };
        assert_eq!(
            build_channel(),
            build_channel(),
            "channel replay must be bit-identical"
        );

        let build_columns =
            || crosslink_columns(&build_result(), grid).expect("columns should succeed");
        assert_eq!(
            build_columns(),
            build_columns(),
            "column replay must be bit-identical"
        );
    }
}
