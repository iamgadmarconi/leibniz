//! `IslSimulationService` (N2, application layer): the 2-spacecraft ISL
//! point-to-point simulation — a directed crosslink channel between two
//! caller-named spacecraft nodes. Bridges the C5
//! `CrosslinkContactService` per present direction (whose windows
//! already encode Earth-limb occlusion AND link closure, and whose
//! rates come from the C4 achieved-information-rate column) into the
//! [`channel_from_crosslink`](super::channel::channel_from_crosslink)
//! lowering and ONE integer-bit
//! [`PairFlowSim`](super::flow::PairFlowSim) march, wrapped in
//! `run_observed("comms.network.isl.simulate")` — mirroring the N1
//! `sim.rs` step structure.
//!
//! FROZEN N2 semantic decisions (implementers MUST NOT diverge):
//! - Caller-named nodes: `node_a` / `node_b` build valid `NodeId`s
//!   (non-empty) and are DISTINCT; A-to-B lowers `from node_a to
//!   node_b`, B-to-A reversed; the channel direction is hard-set
//!   `LinkDirection::Crosslink`.
//! - Slot labels: the march's first slot is `a_to_b`, the second
//!   `b_to_a` — every flow-march error names them.
//! - ONE shared sim grid: `dt = sim_step_s.unwrap_or(crosslink
//!   sample_step_s)`, `n` from the single-home grid-snap `sample_count`
//!   (`comms/link/service.rs` — never re-derived), capped by the same
//!   `MAX_DATA_FLOW_SAMPLES` imported from `comms::simulation::flow`
//!   (no new const); grid time is always `start + i * dt` computed as
//!   the PRODUCT. Both directions present: identical `time_span` AND
//!   `sample_step_s` (exact f64 equality); same-geometry (A-to-B tx
//!   trajectory == B-to-A rx trajectory) is the CALLER'S responsibility
//!   — documented, not checked (the N1 precedent).
//! - Duplex: `HalfDuplex` requires BOTH directions present;
//!   `downlink_share` is READ as the A-to-B (first-slot) share — the
//!   field name is N1 public API and does not change.
//! - Capacity comes ONLY from the C5/C4 chain
//!   (`CrosslinkContactService::compute` per present direction —
//!   capacity, closure, and Earth-limb occlusion NEVER recomputed
//!   here); `fallback_rate_bps = crosslink.link.bit_rate_bps` (the raw
//!   information rate, FER `0.0` — the FROZEN modem-absent rule).
//! - Per-direction C8 schedule gating: gate windows = the RAW C5
//!   response windows, or `intersect_windows(windows, schedule-lifted
//!   AccessWindows)` when a schedule is present (single-home
//!   `comms/intervals.rs`, RAW windows on the a-side); report windows
//!   stay RAW and `pass_count` counts them.
//! - Integer-bit accounting: `bits_per_step`
//!   (`comms/network/channel.rs`) stays the SINGLE rounding point; the
//!   per-direction conservation identity holds EXACTLY (`==`, no
//!   tolerance); backpressure is inherited from the march — a full
//!   destination recorder stops the transfer exactly at the free space
//!   (v1: no onboard consumption, a full store backpressures
//!   permanently). Buffer KINDS are the caller's convention (finite
//!   recorders on both spacecraft per the frozen plan) — validated, not
//!   kind-restricted, matching N1.
//! - Fully deterministic — no RNG; the response is `PartialEq` so
//!   bit-identical replay is asserted with `==`.
//! - Errors only via `LeibnizError::validation` naming the field —
//!   never silent clamps; engine errors propagate loudly.
//! - No power gating (N4), no routing (N3), no transport DTOs (N4).

use crate::{
    analysis::access::AccessWindow,
    comms::{
        crosslink::{CrosslinkContactRequest, CrosslinkContactService},
        intervals::intersect_windows,
        link::service::sample_count,
        network::{
            channel::{
                ChannelGrid, DirectedChannel, Duplex, channel_from_crosslink, crosslink_columns,
            },
            flow::{
                DirectedFlowSeries, DirectedFlowSpec, LabeledFlowSpec, PairFlowInput,
                PairFlowOutput, PairFlowSim,
            },
            node::{BufferSpec, NodeId},
            sim::DirectedFlowTotals,
        },
        simulation::{flow::MAX_DATA_FLOW_SAMPLES, profile::DataGenerationProfile},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// One direction of the ISL simulation request: the C5 crosslink
/// contact search, the generation profile at the source node, the two
/// endpoint buffer specs, and an optional C8 drain-eligibility
/// schedule.
///
/// SCAFFOLD-FROZEN N2 shape (owner: P3-isl-sim-service).
#[derive(Debug, Clone)]
pub struct IslChannelRequest {
    /// The crosslink contact search supplying windows (Earth-limb
    /// occlusion AND link closure) and per-sample rates; it validates
    /// at its OWN boundary (crosslink direction, frame-origin equality,
    /// occlusion frame rules, span containment).
    pub crosslink: CrosslinkContactRequest,
    /// Data-generation profile at the SOURCE node (times relative to
    /// sim start — the C6 convention).
    pub generation: DataGenerationProfile,
    /// Source-node buffer for this direction's traffic (a finite
    /// spacecraft recorder per the frozen plan; validated, not
    /// kind-restricted).
    pub source_buffer: BufferSpec,
    /// Destination-node store (the FINAL destination in the 2-node
    /// case: delivered == stored; a full finite store backpressures
    /// permanently — v1 has no onboard consumption).
    pub destination_store: BufferSpec,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `(start, end)`: gate windows become the single-home
    /// `intersect_windows` intersection with the RAW response windows
    /// (report windows stay RAW). `None` means ungated by schedule; an
    /// EMPTY vec is valid and means the gate is never open.
    pub schedule: Option<Vec<(f64, f64)>>,
}

/// Validated-input request for one 2-spacecraft ISL simulation (at
/// least one direction present; the validation rules are FROZEN on
/// [`IslSimulationRequest::validate`]).
///
/// SCAFFOLD-FROZEN N2 shape (owner: P3-isl-sim-service).
#[derive(Debug, Clone)]
pub struct IslSimulationRequest {
    /// Caller-chosen id of spacecraft node A (non-empty; distinct from
    /// `node_b`).
    pub node_a: String,
    /// Caller-chosen id of spacecraft node B (non-empty; distinct from
    /// `node_a`).
    pub node_b: String,
    /// A-to-B direction (node A transmits to node B), when present.
    pub a_to_b: Option<IslChannelRequest>,
    /// B-to-A direction (node B transmits to node A), when present.
    pub b_to_a: Option<IslChannelRequest>,
    /// Duplex scheme shared by the two directions (`HalfDuplex`
    /// requires both present; its `downlink_share` is READ as the
    /// A-to-B share — the first slot).
    pub duplex: Duplex,
    /// Sim march step, seconds; `None` selects the FROZEN default: the
    /// crosslink contacts' own sample grid.
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` (the FROZEN throughput convention), applied to
    /// every direction's rate series.
    pub overhead_efficiency: f64,
}

impl Validatable for IslSimulationRequest {
    /// Validate the request (every rejection names the field,
    /// `LeibnizError::validation`).
    ///
    /// SCAFFOLD-FROZEN rules, in check order:
    /// - (a) at least one direction present (`a_to_b` or `b_to_a`);
    /// - (b) the [`Duplex`] flag validates, and `HalfDuplex` requires
    ///   BOTH directions present (`downlink_share` is documented as the
    ///   A-to-B share — the first slot);
    /// - (c) `node_a` / `node_b` build valid `NodeId`s (non-empty) and
    ///   are DISTINCT;
    /// - (d) per present slot: the embedded [`CrosslinkContactRequest`]
    ///   validates at its OWN boundary (it already enforces the
    ///   crosslink direction, frame-origin equality, occlusion frame
    ///   rules, and span containment); the generation profile and both
    ///   [`BufferSpec`]s re-validate defensively; the schedule
    ///   intervals follow the C6 rule (g) verbatim, rejections naming
    ///   `a_to_b.schedule[i]` / `b_to_a.schedule[i]` (an EMPTY vec is
    ///   VALID and means zero scheduled contact time);
    /// - (e) both present: identical `time_span` AND identical
    ///   `sample_step_s` (exact f64 equality — one shared grid);
    ///   same-geometry (A-to-B tx trajectory == B-to-A rx trajectory)
    ///   is DOCUMENTED as the caller's responsibility, not checked (the
    ///   N1 precedent);
    /// - (f) `overhead_efficiency` finite, strictly positive, and at
    ///   most `1.0`;
    /// - (g) `sim_step_s`, when `Some(dt)`: `dt` finite and strictly
    ///   positive, and the single-home `sample_count` over the shared
    ///   span at most `MAX_DATA_FLOW_SAMPLES`.
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            node_a,
            node_b,
            a_to_b,
            b_to_a,
            duplex,
            sim_step_s,
            overhead_efficiency,
        } = self;

        // (a) At least one direction present.
        if a_to_b.is_none() && b_to_a.is_none() {
            return Err(LeibnizError::validation(
                "isl simulation request must carry at least one direction \
                 (a_to_b and b_to_a are both None)",
            ));
        }

        // (b) The duplex flag validates; HalfDuplex time-shares the one
        //     ISL window family between the two directions, so it
        //     requires BOTH (its downlink_share is READ as the a_to_b
        //     share — the first slot; the field name is N1 public API
        //     and does not change).
        duplex.validate()?;
        if matches!(duplex, Duplex::HalfDuplex { .. }) && (a_to_b.is_none() || b_to_a.is_none()) {
            return Err(LeibnizError::validation(
                "isl simulation duplex HalfDuplex requires BOTH directions present \
                 (its downlink_share is the a_to_b share of the shared window \
                 time); use Fdd for a single-direction run",
            ));
        }

        // (c) Caller-named nodes: both build valid NodeIds (non-empty,
        //     the single-home node-id rule — never re-derived) and are
        //     DISTINCT (a 2-node ISL has no self-loop).
        for (field, value) in [("node_a", &node_a), ("node_b", &node_b)] {
            NodeId::new(value.as_str()).map_err(|err| {
                LeibnizError::validation(format!(
                    "isl simulation {field} must build a valid node id: {err}"
                ))
            })?;
        }
        if node_a == node_b {
            return Err(LeibnizError::validation(format!(
                "isl simulation node_a and node_b must be DISTINCT nodes, \
                 got '{node_a}' for both"
            )));
        }

        // (d) Per-slot checks (crosslink boundary, profile, buffer
        //     specs, schedule rule (g)).
        let a_to_b = a_to_b
            .map(|request| validate_channel_request(request, "a_to_b"))
            .transpose()?;
        let b_to_a = b_to_a
            .map(|request| validate_channel_request(request, "b_to_a"))
            .transpose()?;

        // (e) One shared grid when both directions are present:
        //     identical time_span AND sample_step_s (exact f64 equality
        //     — the two crosslink grids must be the SAME single-home
        //     construction; same-geometry stays the caller's
        //     responsibility, per the module header).
        if let (Some(a), Some(b)) = (&a_to_b, &b_to_a) {
            let a_span = a.crosslink.time_span;
            let b_span = b.crosslink.time_span;
            if a_span != b_span {
                return Err(LeibnizError::validation(format!(
                    "isl simulation a_to_b and b_to_a crosslink contacts must share an \
                     identical time_span (one shared sim grid), got a_to_b \
                     ({}, {}) vs b_to_a ({}, {})",
                    a_span.0, a_span.1, b_span.0, b_span.1
                )));
            }
            let a_step = a.crosslink.sample_step_s;
            let b_step = b.crosslink.sample_step_s;
            if a_step != b_step {
                return Err(LeibnizError::validation(format!(
                    "isl simulation a_to_b and b_to_a crosslink contacts must share an \
                     identical sample_step_s (one shared sim grid), got a_to_b \
                     {a_step} vs b_to_a {b_step}"
                )));
            }
        }

        // (f) Overhead efficiency: a single factor in (0.0, 1.0] (the
        //     FROZEN throughput convention's framing/protocol overhead
        //     — the C6 rule (e) verbatim).
        if !overhead_efficiency.is_finite()
            || overhead_efficiency <= 0.0
            || overhead_efficiency > 1.0
        {
            return Err(LeibnizError::validation(format!(
                "isl simulation overhead_efficiency must be finite, > 0, and <= 1, \
                 got {overhead_efficiency}"
            )));
        }

        // (g) Explicit march step (the C6 rule (d) verbatim): finite,
        //     strictly positive, and within the sample cap over the
        //     shared span. The `None` default needs no cap check here:
        //     the crosslink contacts' own grids are already capped by
        //     their request validation, and the flow march re-guards
        //     the cap defensively.
        if let Some(dt) = sim_step_s {
            if !dt.is_finite() || dt <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "isl simulation sim_step_s must be finite and > 0, got {dt}"
                )));
            }
            // Rule (a) guarantees a present direction; rule (e) makes
            // the spans identical when both are present.
            if let Some(reference) = a_to_b.as_ref().or(b_to_a.as_ref()) {
                let (start, end) = reference.crosslink.time_span;
                let count = sample_count(start, end, dt);
                if count > MAX_DATA_FLOW_SAMPLES as f64 {
                    return Err(LeibnizError::validation(format!(
                        "isl simulation sim_step_s = {dt} yields {count} samples over \
                         the shared time span ({start}, {end}), exceeding the supported \
                         limit MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                    )));
                }
            }
        }

        Ok(Validated::new(Self {
            node_a,
            node_b,
            a_to_b,
            b_to_a,
            duplex,
            sim_step_s,
            overhead_efficiency,
        }))
    }
}

/// Per-slot validation (rule (d) of
/// [`IslSimulationRequest::validate`]): the embedded crosslink request
/// at its own `Validatable` boundary, the generation profile, both
/// buffer specs (defense in depth — the fields are public), and the C6
/// schedule rule (g) verbatim, every rejection naming `<slot>.<field>`.
fn validate_channel_request(
    request: IslChannelRequest,
    slot: &str,
) -> LeibnizResult<IslChannelRequest> {
    let IslChannelRequest {
        crosslink,
        generation,
        source_buffer,
        destination_store,
        schedule,
    } = request;

    // (d1) The embedded crosslink request validates at its OWN boundary
    //      (it already enforces the crosslink direction, frame-origin
    //      equality, occlusion frame rules, and span containment); the
    //      validated inner is re-wrapped.
    let crosslink = crosslink.validate()?.into_inner();

    // (d2) The generation profile validates.
    generation.validate()?;

    // (d3) Both buffer specs validate (defense in depth: the fields are
    //      public, so an invalid spec is constructible by hand). Buffer
    //      KINDS stay the caller's convention (finite recorders on both
    //      spacecraft per the frozen plan) — validated, never
    //      kind-restricted.
    source_buffer.validate()?;
    destination_store.validate()?;

    // (d4) The optional C8 schedule (the C6 rule (g) verbatim): every
    //      interval well-formed; an EMPTY vec is valid (zero scheduled
    //      contact time — the drain gate is never open). Sorting /
    //      disjointness is NOT required here: the single-home interval
    //      math coalesces defensively downstream.
    if let Some(intervals) = &schedule {
        for (index, &(start_et, end_et)) in intervals.iter().enumerate() {
            if !start_et.is_finite() || !end_et.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "isl simulation {slot}.schedule[{index}] endpoints must be \
                     finite, got ({start_et}, {end_et})"
                )));
            }
            if start_et >= end_et {
                return Err(LeibnizError::validation(format!(
                    "isl simulation {slot}.schedule[{index}] start must be strictly \
                     before end, got ({start_et}, {end_et})"
                )));
            }
        }
    }

    Ok(IslChannelRequest {
        crosslink,
        generation,
        source_buffer,
        destination_store,
        schedule,
    })
}

/// Per-direction report of one ISL simulation: the RAW C5 crosslink
/// windows, the per-sample margin / occlusion / drain-eligibility /
/// rate channels, and the integer-bit flow series.
///
/// SCAFFOLD-FROZEN N2 shape (owner: P3-isl-sim-service).
#[derive(Debug, Clone, PartialEq)]
pub struct IslDirectionReport {
    /// RAW C5 crosslink windows — Earth-limb occlusion AND link closure
    /// already encoded (the schedule gate surfaces only through
    /// `closed`; `pass_count` counts these).
    pub windows: Vec<AccessWindow>,
    /// Per-sample link margin, dB (FROZEN sign: achieved - required),
    /// via the C6 steps 5a/5b index mapping
    /// ([`crosslink_columns`](super::channel::crosslink_columns)).
    pub margin_db: Vec<f64>,
    /// Per-sample Earth-limb occlusion flag, via the same index
    /// mapping (occluded rows carry physically meaningless margins —
    /// the C5 self-describing-row convention).
    pub occluded: Vec<bool>,
    /// Per-sample drain-eligibility gate (window membership, both
    /// endpoints inclusive, schedule intersected when present).
    pub closed: Vec<bool>,
    /// Per-sample throughput-convention rate, bit/s
    /// (`achieved * (1 - FER) * overhead_efficiency`).
    pub rate_bps: Vec<f64>,
    /// The integer-bit flow series of this direction.
    pub series: DirectedFlowSeries,
}

/// Scalar summary of one ISL simulation: per-direction integer-bit
/// totals ([`DirectedFlowTotals`] REUSED from `network::sim`) plus the
/// shared grid sample count.
///
/// SCAFFOLD-FROZEN N2 shape (owner: P3-isl-sim-service).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IslSimulationSummary {
    /// A-to-B totals, when that direction was present.
    pub a_to_b: Option<DirectedFlowTotals>,
    /// B-to-A totals, when that direction was present.
    pub b_to_a: Option<DirectedFlowTotals>,
    /// Number of samples on the shared sim grid.
    pub sample_count: usize,
}

/// Full response of one 2-spacecraft ISL simulation (`PartialEq` — the
/// bit-identical replay invariant is asserted with `==`).
///
/// SCAFFOLD-FROZEN N2 shape (owner: P3-isl-sim-service).
#[derive(Debug, Clone, PartialEq)]
pub struct IslSimulationResponse {
    /// Shared sim grid times, absolute TDB `et` seconds
    /// (`start + i * dt` as the PRODUCT).
    pub times_s: Vec<f64>,
    /// A-to-B report, when that direction was present.
    pub a_to_b: Option<IslDirectionReport>,
    /// B-to-A report, when that direction was present.
    pub b_to_a: Option<IslDirectionReport>,
    /// Scalar summary of the run.
    pub summary: IslSimulationSummary,
}

/// The shared sim grid + throughput scalars of one run (derived ONCE at
/// step 1 of [`IslSimulationService::simulate`] and handed to every
/// per-direction lowering).
#[derive(Clone, Copy)]
struct SharedScalars {
    /// The shared channel grid (start, march step, single-home sample
    /// count, crosslink-source step).
    grid: ChannelGrid,
    /// Whether the march runs on the FROZEN default grid
    /// (`sim_step_s = None`): index-identical series lookup `j = i`
    /// (the C6 step 5a rule), else the ZOH floor-index lookup — both
    /// applied inside the P1 lowering seams, never re-derived here.
    default_grid: bool,
    /// Framing/protocol overhead efficiency applied to every
    /// direction's rate series.
    overhead_efficiency: f64,
}

/// Per-direction data prepared BEFORE the flow march: the RAW C5
/// response windows, the sim-grid margin/occlusion columns, the lowered
/// channel, and the owned flow-spec ingredients (the march borrows
/// them).
struct PreparedDirection {
    /// RAW crosslink windows (report windows; `pass_count` counts them
    /// — the schedule gate never rewrites them).
    windows: Vec<AccessWindow>,
    /// Per-sample link margin on the sim grid.
    margin_db: Vec<f64>,
    /// Per-sample Earth-limb occlusion flag on the sim grid.
    occluded: Vec<bool>,
    /// The lowered directed channel (capacity + drain-eligibility
    /// gate; direction hard-set crosslink by the P1 lowering).
    channel: DirectedChannel,
    /// Generation profile at the source node.
    generation: DataGenerationProfile,
    /// Source-node buffer spec.
    source_buffer: BufferSpec,
    /// Destination-store buffer spec.
    destination_store: BufferSpec,
}

impl PreparedDirection {
    /// Borrowed flow spec of this direction for the march input.
    fn flow_spec(&self) -> DirectedFlowSpec<'_> {
        DirectedFlowSpec {
            channel: &self.channel,
            generation: &self.generation,
            source_buffer: self.source_buffer,
            destination_store: self.destination_store,
        }
    }
}

/// Lower one direction onto the shared grid (steps 2-5 of
/// [`IslSimulationService::simulate`]): run the C5 crosslink engine,
/// check the grid contract, compose the C8 schedule gate windows, build
/// the [`DirectedChannel`] via `channel_from_crosslink` (capacity from
/// the existing C5/C4 chain — never reimplemented), and take the
/// margin/occlusion report columns from `crosslink_columns` (the same
/// source-index mapping).
fn prepare_direction(
    request: IslChannelRequest,
    scalars: SharedScalars,
    from: NodeId,
    to: NodeId,
    slot: &'static str,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedDirection> {
    let IslChannelRequest {
        crosslink,
        generation,
        source_buffer,
        destination_store,
        schedule,
    } = request;

    // The FROZEN modem-absent fallback rate (the raw information bit
    // rate, FER 0.0 — ideal coding), read BEFORE the crosslink moves
    // into the engine.
    let fallback_rate_bps = crosslink.link.bit_rate_bps;

    // (2) The C5 crosslink engine — capacity, closure, and Earth-limb
    //     occlusion NEVER recomputed here; errors propagate loudly
    //     (service convention).
    let result = CrosslinkContactService::compute(crosslink, ctx)?;

    // (3) Defensive series-length grid check (the C6 step-4 contract):
    //     on the default grid the count equals the source series length
    //     by construction (identical single-home formula).
    let series_len = result.series.len();
    if series_len == 0 {
        return Err(LeibnizError::runtime(format!(
            "comms isl simulation: the {slot} crosslink engine returned an empty \
             series; the deterministic sample grid contract was violated"
        )));
    }
    if scalars.default_grid && series_len != scalars.grid.sample_count {
        return Err(LeibnizError::runtime(format!(
            "comms isl simulation: {slot} source series length {series_len} differs \
             from the derived grid count {}; the shared deterministic sample grid \
             contract was violated",
            scalars.grid.sample_count
        )));
    }

    // (4) FROZEN C8 schedule gate windows (the C6 step 5-pre verbatim).
    // `None` leaves the gate as the RAW response windows — the
    // schedule-free code path, bit-identical. `Some` lifts the
    // (validated, possibly unsorted/overlapping) schedule intervals
    // into `AccessWindow` values and intersects them with the raw
    // response windows through the single-home `intersect_windows`
    // (`comms/intervals.rs`, never re-derived): the response windows
    // are the a-side, so tca fields are inherited from the REAL
    // windows; zero-length (touching) overlaps are dropped there and
    // overlapping inputs are coalesced there. An empty schedule yields
    // no gate windows — the drain gate is never open. Report windows
    // stay RAW: the gate surfaces only through `closed`.
    let schedule_gate = schedule.as_ref().map(|intervals| {
        let schedule_windows: Vec<AccessWindow> = intervals
            .iter()
            .map(|&(start_et, end_et)| AccessWindow {
                start_epoch_et: start_et,
                end_epoch_et: end_et,
                duration_s: end_et - start_et,
                tca_epoch_et: start_et,
                tca_range_km: 0.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            })
            .collect();
        intersect_windows(&result.windows, &schedule_windows)
    });
    let gate_windows: &[AccessWindow] = schedule_gate.as_deref().unwrap_or(&result.windows);

    // (5) The directed channel: capacity from the existing C5/C4
    //     link-budget/modem chain (the FROZEN capacity single home —
    //     never reimplemented here; direction hard-set crosslink by the
    //     P1 lowering), and the margin/occlusion report columns via the
    //     SAME source-index mapping (the C6 steps 5a/5b rule — the P1
    //     seam, never re-derived here).
    let channel = channel_from_crosslink(
        &result,
        gate_windows,
        scalars.grid,
        scalars.overhead_efficiency,
        fallback_rate_bps,
        from,
        to,
    )?;
    let (margin_db, occluded) = crosslink_columns(&result, scalars.grid)?;

    Ok(PreparedDirection {
        windows: result.windows,
        margin_db,
        occluded,
        channel,
        generation,
        source_buffer,
        destination_store,
    })
}

/// Assemble one direction's report and totals from its prepared data
/// and marched series (step 7 of
/// [`IslSimulationService::simulate`]): totals read the LAST
/// state-at-sample entries (exact integer bits), `pass_count` counts
/// the RAW windows.
fn assemble_direction(
    prepared: PreparedDirection,
    series: DirectedFlowSeries,
    sample_count: usize,
    slot: &'static str,
) -> LeibnizResult<(IslDirectionReport, DirectedFlowTotals)> {
    // Defensive: every flow channel parallel to the shared grid (the
    // march guarantees it; the LAST-entry reads below must never
    // panic).
    for (name, len) in [
        ("source_fill_bits", series.source_fill_bits.len()),
        ("destination_fill_bits", series.destination_fill_bits.len()),
        ("transferred_bits_step", series.transferred_bits_step.len()),
        (
            "cumulative_generated_bits",
            series.cumulative_generated_bits.len(),
        ),
        (
            "cumulative_delivered_bits",
            series.cumulative_delivered_bits.len(),
        ),
        (
            "cumulative_dropped_bits",
            series.cumulative_dropped_bits.len(),
        ),
    ] {
        if len != sample_count {
            return Err(LeibnizError::runtime(format!(
                "comms isl simulation: {slot} flow series channel {name} length \
                 {len} differs from the shared grid sample count {sample_count}; the \
                 march grid contract was violated"
            )));
        }
    }

    let last = sample_count - 1;
    let totals = DirectedFlowTotals {
        generated_bits: series.cumulative_generated_bits[last],
        delivered_bits: series.cumulative_delivered_bits[last],
        dropped_bits: series.cumulative_dropped_bits[last],
        source_fill_end_bits: series.source_fill_bits[last],
        store_fill_end_bits: series.destination_fill_bits[last],
        pass_count: prepared.windows.len(),
    };
    let report = IslDirectionReport {
        windows: prepared.windows,
        margin_db: prepared.margin_db,
        occluded: prepared.occluded,
        closed: prepared.channel.closed,
        rate_bps: prepared.channel.rate_bps,
        series,
    };
    Ok((report, totals))
}

/// Application service: per-direction C5 crosslink contact search,
/// directed-channel lowering, then ONE integer-bit labeled pair flow
/// march.
pub struct IslSimulationService;

impl IslSimulationService {
    /// Run one 2-spacecraft ISL simulation over the requested crosslink
    /// contacts, wrapped in `run_observed("comms.network.isl.simulate")`.
    ///
    /// Steps (FROZEN — mirror the N1 `sim.rs` structure; the module
    /// header restates the semantics):
    /// 1. validate the request and derive the shared grid: `dt =
    ///    sim_step_s.unwrap_or(crosslink sample_step_s)`, `n =
    ///    sample_count(start, end, dt)` (single-home, never
    ///    re-derived), `ChannelGrid` with `source_step_s = crosslink
    ///    sample_step_s`, `default_grid = sim_step_s.is_none()`;
    /// 2. per present direction run `CrosslinkContactService::compute`
    ///    (C5 — capacity, closure, and Earth-limb occlusion NEVER
    ///    recomputed here); `fallback_rate_bps =
    ///    crosslink.link.bit_rate_bps` (the FROZEN modem-absent rule);
    /// 3. defensive series-length grid check (runtime error on
    ///    violation);
    /// 4. gate windows = the RAW crosslink windows, or
    ///    `intersect_windows(RAW windows, schedule-lifted
    ///    AccessWindows)` when a schedule is present (single-home
    ///    `comms/intervals.rs`; report windows stay RAW; `pass_count`
    ///    counts them);
    /// 5. lower via
    ///    [`channel_from_crosslink`](super::channel::channel_from_crosslink)
    ///    (A-to-B: `from node_a to node_b`; B-to-A: reversed) and take
    ///    the report columns from
    ///    [`crosslink_columns`](super::channel::crosslink_columns);
    /// 6. march [`PairFlowSim`](super::flow::PairFlowSim) ONCE — first
    ///    = A-to-B labeled `"a_to_b"`, second = B-to-A labeled
    ///    `"b_to_a"`;
    /// 7. assemble reports/totals reading the LAST state-at-sample
    ///    entries, `times_s = start + i * dt` as the PRODUCT.
    ///
    /// Backpressure and EXACT integer-bit conservation are inherited
    /// from the march — a full destination recorder stops the transfer
    /// exactly at the free space.
    ///
    /// # Errors
    ///
    /// Request validation errors, crosslink-engine errors,
    /// grid-contract violations, channel-lowering errors, and
    /// flow-march errors all propagate loudly.
    pub fn simulate(
        request: IslSimulationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<IslSimulationResponse> {
        run_observed("comms.network.isl.simulate", || {
            // (1) Validate and destructure; derive the shared sim grid
            //     scalars (the single-home grid-snap counter, never
            //     re-derived). Rule (a) guarantees a present direction
            //     and rule (e) makes the grid scalars identical when
            //     both are present, so either crosslink is the
            //     reference.
            let IslSimulationRequest {
                node_a,
                node_b,
                a_to_b,
                b_to_a,
                duplex,
                sim_step_s,
                overhead_efficiency,
            } = request.validate()?.into_inner();
            let reference = a_to_b.as_ref().or(b_to_a.as_ref()).ok_or_else(|| {
                LeibnizError::runtime(
                    "comms isl simulation: a request with no direction escaped \
                     validation",
                )
            })?;
            let (start, end) = reference.crosslink.time_span;
            let source_step_s = reference.crosslink.sample_step_s;
            let dt = sim_step_s.unwrap_or(source_step_s);
            let n = sample_count(start, end, dt) as usize;
            let scalars = SharedScalars {
                grid: ChannelGrid {
                    start_et_s: start,
                    step_s: dt,
                    sample_count: n,
                    source_step_s,
                },
                default_grid: sim_step_s.is_none(),
                overhead_efficiency,
            };

            // Caller-named nodes (validated non-empty and distinct):
            // A-to-B transmits node_a to node_b, B-to-A reversed.
            let node_a = NodeId::new(node_a)?;
            let node_b = NodeId::new(node_b)?;

            // (2)-(5) Per present direction: crosslink engine, grid
            //     check, schedule gate windows, channel lowering, and
            //     the margin/occlusion report columns.
            let a_to_b_prepared = a_to_b
                .map(|request| {
                    prepare_direction(
                        request,
                        scalars,
                        node_a.clone(),
                        node_b.clone(),
                        "a_to_b",
                        ctx,
                    )
                })
                .transpose()?;
            let b_to_a_prepared = b_to_a
                .map(|request| {
                    prepare_direction(
                        request,
                        scalars,
                        node_b.clone(),
                        node_a.clone(),
                        "b_to_a",
                        ctx,
                    )
                })
                .transpose()?;

            // (6) ONE integer-bit labeled pair flow march (the duplex
            //     allocation rule lives inside the march; the FROZEN
            //     slot labels name every march error).
            let PairFlowOutput {
                first: a_to_b_series,
                second: b_to_a_series,
            } = PairFlowSim::run(&PairFlowInput {
                step_s: dt,
                duplex,
                first: a_to_b_prepared.as_ref().map(|prepared| LabeledFlowSpec {
                    label: "a_to_b",
                    spec: prepared.flow_spec(),
                }),
                second: b_to_a_prepared.as_ref().map(|prepared| LabeledFlowSpec {
                    label: "b_to_a",
                    spec: prepared.flow_spec(),
                }),
            })?;

            // (7) Reports + summary. Defensive: the march must return a
            //     series exactly for each requested direction.
            let a_to_b_assembled = match (a_to_b_prepared, a_to_b_series) {
                (Some(prepared), Some(series)) => {
                    Some(assemble_direction(prepared, series, n, "a_to_b")?)
                }
                (None, None) => None,
                _ => {
                    return Err(LeibnizError::runtime(
                        "comms isl simulation: the flow march a_to_b output \
                         diverged from the requested directions",
                    ));
                }
            };
            let b_to_a_assembled = match (b_to_a_prepared, b_to_a_series) {
                (Some(prepared), Some(series)) => {
                    Some(assemble_direction(prepared, series, n, "b_to_a")?)
                }
                (None, None) => None,
                _ => {
                    return Err(LeibnizError::runtime(
                        "comms isl simulation: the flow march b_to_a output \
                         diverged from the requested directions",
                    ));
                }
            };
            let (a_to_b_report, a_to_b_totals) = a_to_b_assembled.unzip();
            let (b_to_a_report, b_to_a_totals) = b_to_a_assembled.unzip();

            // Shared grid times: start + i * dt as the PRODUCT (the
            // frozen grid rule — never repeated addition).
            let times_s = (0..n).map(|i| start + i as f64 * dt).collect();

            Ok(IslSimulationResponse {
                times_s,
                a_to_b: a_to_b_report,
                b_to_a: b_to_a_report,
                summary: IslSimulationSummary {
                    a_to_b: a_to_b_totals,
                    b_to_a: b_to_a_totals,
                    sample_count: n,
                },
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::access::AccessConfig,
        comms::{
            link::pattern::GainPattern,
            network::{
                link::{LinkEnd, LinkSpec},
                node::BufferCapacity,
            },
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RfPropagationConfig,
        },
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
    };

    // -----------------------------------------------------------------
    // Validation fixtures (no Context/SPICE — the engine never runs):
    // the crosslink.rs coplanar circular-pair idiom WITHOUT occluders,
    // with BOTH RF chains on each spacecraft so one fixture serves both
    // directions.
    // -----------------------------------------------------------------

    const SPAN: (f64, f64) = (0.0, 6000.0);
    const STEP_S: f64 = 30.0;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const R_ORBIT_KM: f64 = 7000.0;

    fn gaussian(peak_gain_dbi: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: 0.02,
        }
    }

    /// Spacecraft subsystem with BOTH a transmit and a receive chain
    /// (the crosslink fixture serves either link end).
    fn spacecraft_subsystem() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![
                AntennaSpec::new(
                    "hga",
                    [0.0, 0.0, 1.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(40.0),
                    Polarization::Rhcp,
                )
                .expect("spacecraft antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("sc-tx", 8.425e9, 20.0, 1.5, "hga")
                    .expect("spacecraft transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "sc-rx",
                    "hga",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("spacecraft receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Coplanar circular kinematic trajectory at [`R_ORBIT_KM`]
    /// (earth-centered J2000, km): validation only reads the time
    /// bounds, frame, and units, so coarse 60 s knots without
    /// derivatives suffice.
    fn circular_trajectory(n_rad_s: f64, delta0_rad: f64) -> Trajectory {
        let times: Vec<f64> = (0..=100).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            let theta = delta0_rad + n_rad_s * t;
            let (s, c) = theta.sin_cos();
            let v = R_ORBIT_KM * n_rad_s;
            states.extend_from_slice(&[R_ORBIT_KM * c, R_ORBIT_KM * s, 0.0, -v * s, v * c, 0.0]);
        }
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: times.len(),
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .expect("fixture trajectory should build")
    }

    /// One crosslink contact request over the fixture pair; `reversed`
    /// swaps the transmit/receive ends (the b_to_a geometry — the
    /// caller's same-geometry responsibility honored by the fixture).
    fn crosslink_request(reversed: bool, time_span: (f64, f64)) -> CrosslinkContactRequest {
        let sat_a = circular_trajectory(1.0e-3, 0.0);
        let sat_b = circular_trajectory(2.0e-3, 0.4);
        let (tx_trajectory, rx_trajectory) = if reversed {
            (sat_b, sat_a)
        } else {
            (sat_a, sat_b)
        };
        CrosslinkContactRequest {
            link: LinkSpec {
                tx: LinkEnd::SpacecraftAntenna {
                    trajectory: tx_trajectory,
                    comms: spacecraft_subsystem(),
                },
                transmitter: "sc-tx".to_string(),
                rx: LinkEnd::SpacecraftAntenna {
                    trajectory: rx_trajectory,
                    comms: spacecraft_subsystem(),
                },
                receiver: "sc-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: 4.4,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                modem: None,
            },
            occluders: Vec::new(),
            skimming_altitude_km: 0.0,
            closure_threshold_db: -1.0e6,
            time_span,
            sample_step_s: STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
        }
    }

    fn finite_buffer(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
            .expect("finite buffer spec should build")
    }

    /// One ISL channel request: finite recorders at BOTH ends (the
    /// frozen spacecraft convention; validated, not kind-restricted).
    fn channel(reversed: bool) -> IslChannelRequest {
        IslChannelRequest {
            crosslink: crosslink_request(reversed, SPAN),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            source_buffer: finite_buffer(1 << 30, 0),
            destination_store: finite_buffer(1 << 30, 0),
            schedule: None,
        }
    }

    fn a_to_b_channel() -> IslChannelRequest {
        channel(false)
    }

    fn b_to_a_channel() -> IslChannelRequest {
        channel(true)
    }

    fn both_request() -> IslSimulationRequest {
        IslSimulationRequest {
            node_a: "sat-a".to_string(),
            node_b: "sat-b".to_string(),
            a_to_b: Some(a_to_b_channel()),
            b_to_a: Some(b_to_a_channel()),
            duplex: Duplex::Fdd,
            sim_step_s: None,
            overhead_efficiency: 1.0,
        }
    }

    fn expect_rejects(request: IslSimulationRequest, needles: &[&str]) {
        let err = request
            .validate()
            .expect_err("request should be rejected")
            .to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    // -----------------------------------------------------------------
    // Validation acceptance
    // -----------------------------------------------------------------

    #[test]
    fn valid_requests_validate() {
        // Both directions under FDD.
        let validated = both_request().validate().expect("both-FDD should validate");
        assert!(validated.inner().a_to_b.is_some());
        assert!(validated.inner().b_to_a.is_some());

        // Both directions under half-duplex (share endpoints included;
        // downlink_share is read as the a_to_b share).
        for share in [0.0, 0.5, 1.0] {
            let request = IslSimulationRequest {
                duplex: Duplex::HalfDuplex {
                    downlink_share: share,
                },
                ..both_request()
            };
            request
                .validate()
                .unwrap_or_else(|e| panic!("HalfDuplex share {share} should validate: {e}"));
        }

        // Single-direction FDD runs, either slot.
        IslSimulationRequest {
            b_to_a: None,
            ..both_request()
        }
        .validate()
        .expect("a_to_b-only should validate");
        IslSimulationRequest {
            a_to_b: None,
            ..both_request()
        }
        .validate()
        .expect("b_to_a-only should validate");

        // An explicit sim step and an EMPTY schedule are both valid
        // (an empty schedule means the drain gate is never open).
        let mut b_to_a = b_to_a_channel();
        b_to_a.schedule = Some(Vec::new());
        IslSimulationRequest {
            b_to_a: Some(b_to_a),
            sim_step_s: Some(15.0),
            ..both_request()
        }
        .validate()
        .expect("explicit step + empty schedule should validate");
    }

    // -----------------------------------------------------------------
    // Validation rejections (each names the field)
    // -----------------------------------------------------------------

    #[test]
    fn at_least_one_direction_required() {
        expect_rejects(
            IslSimulationRequest {
                a_to_b: None,
                b_to_a: None,
                ..both_request()
            },
            &["at least one direction", "a_to_b", "b_to_a"],
        );
    }

    #[test]
    fn half_duplex_requires_both_directions() {
        for (a_to_b, b_to_a) in [
            (Some(a_to_b_channel()), None),
            (None, Some(b_to_a_channel())),
        ] {
            expect_rejects(
                IslSimulationRequest {
                    a_to_b,
                    b_to_a,
                    duplex: Duplex::HalfDuplex {
                        downlink_share: 0.5,
                    },
                    ..both_request()
                },
                &["HalfDuplex", "BOTH directions", "a_to_b share"],
            );
        }
    }

    #[test]
    fn duplex_share_rejections() {
        for share in [f64::NAN, -0.1, 1.1] {
            expect_rejects(
                IslSimulationRequest {
                    duplex: Duplex::HalfDuplex {
                        downlink_share: share,
                    },
                    ..both_request()
                },
                &["downlink_share"],
            );
        }
    }

    #[test]
    fn node_id_rejections() {
        // Empty ids reject naming the slot.
        expect_rejects(
            IslSimulationRequest {
                node_a: String::new(),
                ..both_request()
            },
            &["node_a", "non-empty"],
        );
        expect_rejects(
            IslSimulationRequest {
                node_b: String::new(),
                ..both_request()
            },
            &["node_b", "non-empty"],
        );

        // Identical ids reject naming BOTH fields and the value.
        expect_rejects(
            IslSimulationRequest {
                node_a: "relay".to_string(),
                node_b: "relay".to_string(),
                ..both_request()
            },
            &["node_a", "node_b", "DISTINCT", "relay"],
        );
    }

    #[test]
    fn mismatched_grids_rejected() {
        // Different spans (both contained in the fixture trajectories,
        // so only the shared-grid rule fires).
        let mut b_to_a = b_to_a_channel();
        b_to_a.crosslink.time_span = (0.0, 3000.0);
        expect_rejects(
            IslSimulationRequest {
                b_to_a: Some(b_to_a),
                ..both_request()
            },
            &["identical time_span", "a_to_b", "b_to_a"],
        );

        // Different sample steps.
        let mut b_to_a = b_to_a_channel();
        b_to_a.crosslink.sample_step_s = 60.0;
        expect_rejects(
            IslSimulationRequest {
                b_to_a: Some(b_to_a),
                ..both_request()
            },
            &["identical sample_step_s", "a_to_b", "b_to_a"],
        );
    }

    #[test]
    fn overhead_efficiency_rejections() {
        for value in [0.0, -0.5, 1.0 + 1e-9, f64::NAN, f64::INFINITY] {
            expect_rejects(
                IslSimulationRequest {
                    overhead_efficiency: value,
                    ..both_request()
                },
                &["overhead_efficiency"],
            );
        }
    }

    #[test]
    fn sim_step_rejections() {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            expect_rejects(
                IslSimulationRequest {
                    sim_step_s: Some(value),
                    ..both_request()
                },
                &["sim_step_s"],
            );
        }
        // The MAX_DATA_FLOW_SAMPLES cap over the shared span (6000 s at
        // 1 us is 6e9 samples).
        expect_rejects(
            IslSimulationRequest {
                sim_step_s: Some(1.0e-6),
                ..both_request()
            },
            &["sim_step_s", "MAX_DATA_FLOW_SAMPLES"],
        );
    }

    #[test]
    fn schedule_rejections_name_slot_and_index() {
        // Non-finite endpoint on the b_to_a slot.
        let mut b_to_a = b_to_a_channel();
        b_to_a.schedule = Some(vec![(0.0, 100.0), (f64::NAN, 200.0)]);
        expect_rejects(
            IslSimulationRequest {
                b_to_a: Some(b_to_a),
                ..both_request()
            },
            &["b_to_a.schedule[1]", "finite"],
        );

        // start >= end on the a_to_b slot.
        let mut a_to_b = a_to_b_channel();
        a_to_b.schedule = Some(vec![(300.0, 300.0)]);
        expect_rejects(
            IslSimulationRequest {
                a_to_b: Some(a_to_b),
                ..both_request()
            },
            &["a_to_b.schedule[0]", "strictly"],
        );
    }

    #[test]
    fn profile_and_buffer_rejections_propagate() {
        // An invalid generation profile.
        let mut a_to_b = a_to_b_channel();
        a_to_b.generation = DataGenerationProfile::ConstantRate { rate_bps: -1.0 };
        expect_rejects(
            IslSimulationRequest {
                a_to_b: Some(a_to_b),
                ..both_request()
            },
            &["ConstantRate", "rate_bps"],
        );

        // An invalid buffer spec (hand-built: the fields are public, so
        // the constructor's check must be re-run here).
        let mut b_to_a = b_to_a_channel();
        b_to_a.destination_store = BufferSpec {
            capacity: BufferCapacity::FiniteBits(10),
            initial_fill_bits: 20,
        };
        expect_rejects(
            IslSimulationRequest {
                b_to_a: Some(b_to_a),
                ..both_request()
            },
            &["initial_fill_bits"],
        );
    }

    #[test]
    fn embedded_crosslink_validates_at_its_own_boundary() {
        // A non-finite closure threshold is a CrosslinkContactRequest
        // rule: its rejection must propagate through the ISL validate.
        let mut a_to_b = a_to_b_channel();
        a_to_b.crosslink.closure_threshold_db = f64::NAN;
        expect_rejects(
            IslSimulationRequest {
                a_to_b: Some(a_to_b),
                b_to_a: None,
                ..both_request()
            },
            &["closure_threshold_db"],
        );

        // A span outside the trajectory bounds is likewise the embedded
        // boundary's containment rule.
        let mut b_to_a = b_to_a_channel();
        b_to_a.crosslink.time_span = (0.0, 7000.0);
        expect_rejects(
            IslSimulationRequest {
                a_to_b: None,
                b_to_a: Some(b_to_a),
                ..both_request()
            },
            &["time_span", "contained"],
        );
    }
}
