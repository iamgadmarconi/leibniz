//! `NetworkSimulationService` (N1, application layer): the 2-node
//! (1 spacecraft, 1 ground station) directed network simulation — the
//! abstraction N2 (ISL point-to-point) and N3 (store-and-forward
//! routing) extend. Bridges the C2 `ContactService` per present
//! direction into [`DirectedChannel`](super::channel::DirectedChannel)
//! lowering (`channel_from_contact`) and the integer-bit
//! [`TwoNodeFlowSim`](super::flow::TwoNodeFlowSim) march, wrapped in
//! `run_observed("comms.network.simulate")`.
//!
//! FROZEN N1 semantic decisions (implementers MUST NOT diverge):
//! - ONE shared sim grid: `dt = sim_step_s.unwrap_or(source_step)`, `n`
//!   from the single-home grid-snap `sample_count`
//!   (`comms/link/service.rs` — never re-derived), capped by the same
//!   `MAX_DATA_FLOW_SAMPLES` imported from `comms::simulation::flow`
//!   (no new const); grid time is always `start + i * dt` computed as
//!   the PRODUCT. When both directions are present their contacts must
//!   share an identical `time_span` AND `sample_step_s` (same-geometry
//!   is the CALLER'S responsibility in N1 — documented, not checked
//!   beyond the grid scalars).
//! - Directions read from the embedded contacts:
//!   `downlink.contact.link.direction` must be `Downlink`, the
//!   uplink's must be `Uplink`; `HalfDuplex` requires BOTH directions
//!   present; `overhead_efficiency` finite, `> 0`, `<= 1` (the C6 rule
//!   (e)); the C6 `sim_step_s` rule (d) and per-direction schedule rule
//!   (g) apply verbatim; embedded `ContactRequest`s validate at their
//!   own boundary.
//! - Per-direction C8 schedule gating: gate windows = the RAW response
//!   windows, or `intersect_windows(windows, schedule-lifted
//!   AccessWindows)` when a schedule is present (single-home
//!   `comms/intervals.rs`, RAW windows on the a-side — exactly the C6
//!   step 5-pre); `response`/report windows stay RAW and per-direction
//!   `pass_count` counts them.
//! - Node roles (FROZEN buffer convention): spacecraft node S
//!   ([`SPACECRAFT_NODE_ID`]), ground node G ([`GROUND_NODE_ID`]) —
//!   downlink = S to G with the spacecraft source buffer FINITE and the
//!   ground sink
//!   [`BufferCapacity::Infinite`](super::node::BufferCapacity::Infinite);
//!   uplink = G to S with the ground queue Infinite and the spacecraft
//!   store finite. The buffer KINDS are the caller's convention (the
//!   flow core supports any combination); the specs are validated, not
//!   kind-restricted. Both directions march in ONE
//!   [`TwoNodeFlowSim`](super::flow::TwoNodeFlowSim) run.
//! - Integer-bit accounting: `bits_per_step`
//!   (`comms/network/channel.rs`) is the single rounding point; the
//!   per-direction conservation identity holds EXACTLY (`==`, no
//!   tolerance) on the reported series.
//! - Fully deterministic — no RNG; the response is `PartialEq` so
//!   bit-identical replay is asserted with `==`.
//! - Errors only via `LeibnizError::validation` naming the field —
//!   never silent clamps; engine errors propagate loudly.

use crate::{
    analysis::access::AccessWindow,
    comms::{
        contacts::{ContactRequest, ContactService},
        intervals::intersect_windows,
        link::{
            budget::LinkDirection,
            service::{sample_count, zoh_source_index},
        },
        network::{
            channel::{ChannelGrid, DirectedChannel, Duplex, channel_from_contact},
            flow::{
                DirectedFlowSeries, DirectedFlowSpec, TwoNodeFlowInput, TwoNodeFlowOutput,
                TwoNodeFlowSim,
            },
            node::{BufferSpec, NodeId},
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

/// FROZEN N1 node id of the spacecraft endpoint (node S). The 2-node
/// roles are fixed by the service — downlink transmits S to G, uplink
/// G to S; N2/N3 generalize to caller-named nodes.
pub const SPACECRAFT_NODE_ID: &str = "spacecraft";

/// FROZEN N1 node id of the ground-station endpoint (node G).
pub const GROUND_NODE_ID: &str = "ground";

/// One direction of the network simulation request: the C2 contact
/// search (whose `link.direction` names the direction), the generation
/// profile at the source node, the two endpoint buffer specs, and an
/// optional C8 drain-eligibility schedule.
#[derive(Debug, Clone)]
pub struct NetworkChannelRequest {
    /// The contact search supplying windows and per-sample rates; its
    /// `link.direction` is READ as this request's direction.
    pub contact: ContactRequest,
    /// Data-generation profile at the SOURCE node (times relative to
    /// sim start — the C6 convention).
    pub generation: DataGenerationProfile,
    /// Source-node buffer for this direction
    /// ([`BufferCapacity::Infinite`](super::node::BufferCapacity::Infinite)
    /// for a ground queue).
    pub source_buffer: BufferSpec,
    /// Destination-node store (the final destination in the 2-node
    /// case).
    pub destination_store: BufferSpec,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `(start, end)`: gate windows become the single-home
    /// `intersect_windows` intersection with the RAW response windows
    /// (exactly the C6 step 5-pre; report windows stay RAW). `None`
    /// means ungated by schedule.
    pub schedule: Option<Vec<(f64, f64)>>,
}

/// Validated-input request for one 2-node network simulation (at least
/// one direction present; the validation rules are FROZEN in the module
/// header).
#[derive(Debug, Clone)]
pub struct NetworkSimulationRequest {
    /// Downlink direction (spacecraft to ground), when present.
    pub downlink: Option<NetworkChannelRequest>,
    /// Uplink direction (ground to spacecraft), when present.
    pub uplink: Option<NetworkChannelRequest>,
    /// Duplex scheme shared by the two directions (`HalfDuplex`
    /// requires both present).
    pub duplex: Duplex,
    /// Sim march step, seconds; `None` selects the FROZEN default: the
    /// contacts' own sample grid.
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` (the FROZEN throughput convention — the C6 rule
    /// (e)), applied to every direction's rate series.
    pub overhead_efficiency: f64,
}

impl Validatable for NetworkSimulationRequest {
    /// Validate the request (every rejection names the field,
    /// `LeibnizError::validation`).
    ///
    /// Rules, in check order (the FROZEN list lives in the module
    /// header):
    /// - (a) at least one direction present (`downlink` or `uplink`);
    /// - (b) the [`Duplex`] flag validates, and `HalfDuplex` requires
    ///   BOTH directions present (window time is shared between them —
    ///   time-sharing a single direction is meaningless);
    /// - (c) per present direction (see
    ///   [`validate_channel_request`]): the embedded [`ContactRequest`]
    ///   validates at its own boundary; the contact's `link.direction`
    ///   matches the slot (`Downlink` for `downlink`, `Uplink` for
    ///   `uplink`); the [`DataGenerationProfile`] validates; both
    ///   [`BufferSpec`]s validate (defense in depth — the fields are
    ///   public); the schedule intervals follow the C6 rule (g)
    ///   verbatim (finite endpoints, `start` strictly before `end`,
    ///   rejections naming `<slot>.schedule[i]`; an EMPTY vec is VALID
    ///   and means zero scheduled contact time);
    /// - (d) when both directions are present: identical `time_span`
    ///   AND identical `sample_step_s` (exact f64 equality — one shared
    ///   sim grid; same-geometry is the caller's responsibility in N1);
    /// - (e) `overhead_efficiency` finite, strictly positive, and at
    ///   most `1.0` (the C6 rule (e) verbatim);
    /// - (f) `sim_step_s`, when `Some(dt)` (the C6 rule (d) verbatim):
    ///   `dt` finite and strictly positive, and the derived sim sample
    ///   count over the shared span (single-home grid-snap
    ///   [`sample_count`]) at most [`MAX_DATA_FLOW_SAMPLES`].
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            downlink,
            uplink,
            duplex,
            sim_step_s,
            overhead_efficiency,
        } = self;

        // (a) At least one direction present.
        if downlink.is_none() && uplink.is_none() {
            return Err(LeibnizError::validation(
                "network simulation request must carry at least one direction \
                 (downlink and uplink are both None)",
            ));
        }

        // (b) The duplex flag validates; HalfDuplex time-shares one
        //     window between the two directions, so it requires BOTH.
        duplex.validate()?;
        if matches!(duplex, Duplex::HalfDuplex { .. }) && (downlink.is_none() || uplink.is_none()) {
            return Err(LeibnizError::validation(
                "network simulation duplex HalfDuplex requires BOTH directions \
                 present (window time is shared between them); use Fdd for a \
                 single-direction run",
            ));
        }

        // (c) Per-direction checks (contact boundary, slot direction,
        //     profile, buffer specs, schedule rule (g)).
        let downlink = downlink
            .map(|request| validate_channel_request(request, LinkDirection::Downlink, "downlink"))
            .transpose()?;
        let uplink = uplink
            .map(|request| validate_channel_request(request, LinkDirection::Uplink, "uplink"))
            .transpose()?;

        // (d) One shared grid when both directions are present:
        //     identical time_span AND sample_step_s (exact f64 equality
        //     — the two contact grids must be the SAME single-home
        //     construction; same-geometry stays the caller's
        //     responsibility in N1, per the module header).
        if let (Some(down), Some(up)) = (&downlink, &uplink) {
            let down_span = down.contact.link.time_span;
            let up_span = up.contact.link.time_span;
            if down_span != up_span {
                return Err(LeibnizError::validation(format!(
                    "network simulation downlink and uplink contacts must share an \
                     identical time_span (one shared sim grid), got downlink \
                     ({}, {}) vs uplink ({}, {})",
                    down_span.0, down_span.1, up_span.0, up_span.1
                )));
            }
            let down_step = down.contact.link.sample_step_s;
            let up_step = up.contact.link.sample_step_s;
            if down_step != up_step {
                return Err(LeibnizError::validation(format!(
                    "network simulation downlink and uplink contacts must share an \
                     identical sample_step_s (one shared sim grid), got downlink \
                     {down_step} vs uplink {up_step}"
                )));
            }
        }

        // (e) Overhead efficiency: a single factor in (0.0, 1.0] (the
        //     FROZEN throughput convention's framing/protocol overhead
        //     — the C6 rule (e) verbatim).
        if !overhead_efficiency.is_finite()
            || overhead_efficiency <= 0.0
            || overhead_efficiency > 1.0
        {
            return Err(LeibnizError::validation(format!(
                "network simulation overhead_efficiency must be finite, > 0, and <= 1, \
                 got {overhead_efficiency}"
            )));
        }

        // (f) Explicit march step (the C6 rule (d) verbatim): finite,
        //     strictly positive, and within the sample cap over the
        //     shared span. The `None` default needs no cap check here:
        //     the contacts' own grids are already capped by their
        //     request validation, and the flow march re-guards the cap
        //     defensively.
        if let Some(dt) = sim_step_s {
            if !dt.is_finite() || dt <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "network simulation sim_step_s must be finite and > 0, got {dt}"
                )));
            }
            // Rule (a) guarantees a present direction; rule (d) makes
            // the spans identical when both are present.
            if let Some(reference) = downlink.as_ref().or(uplink.as_ref()) {
                let (start, end) = reference.contact.link.time_span;
                let count = sample_count(start, end, dt);
                if count > MAX_DATA_FLOW_SAMPLES as f64 {
                    return Err(LeibnizError::validation(format!(
                        "network simulation sim_step_s = {dt} yields {count} samples over \
                         the shared time span ({start}, {end}), exceeding the supported \
                         limit MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                    )));
                }
            }
        }

        Ok(Validated::new(Self {
            downlink,
            uplink,
            duplex,
            sim_step_s,
            overhead_efficiency,
        }))
    }
}

/// Per-direction validation (rule (c) of
/// [`NetworkSimulationRequest::validate`]): the embedded contact at its
/// own `Validatable` boundary, the slot's link direction, the
/// generation profile, both buffer specs (defense in depth — the fields
/// are public), and the C6 schedule rule (g) verbatim, every rejection
/// naming `<slot>.<field>`.
fn validate_channel_request(
    request: NetworkChannelRequest,
    expected: LinkDirection,
    slot: &str,
) -> LeibnizResult<NetworkChannelRequest> {
    let NetworkChannelRequest {
        contact,
        generation,
        source_buffer,
        destination_store,
        schedule,
    } = request;

    // (c1) The embedded contact request validates at its own boundary
    //      (the validated inner is re-wrapped).
    let contact = contact.validate()?.into_inner();

    // (c2) The direction is READ from the embedded contact and must
    //      match the slot it occupies.
    if contact.link.direction != expected {
        return Err(LeibnizError::validation(format!(
            "network simulation {slot}.contact.link.direction must be {} \
             (the direction is read from the embedded contact), got {}",
            expected.as_str(),
            contact.link.direction.as_str(),
        )));
    }

    // (c3) The generation profile validates.
    generation.validate()?;

    // (c4) Both buffer specs validate (defense in depth: the fields are
    //      public, so an invalid spec is constructible by hand).
    source_buffer.validate()?;
    destination_store.validate()?;

    // (c5) The optional C8 schedule (the C6 rule (g) verbatim): every
    //      interval well-formed; an EMPTY vec is valid (zero scheduled
    //      contact time — the drain gate is never open). Sorting /
    //      disjointness is NOT required here: the single-home interval
    //      math coalesces defensively downstream.
    if let Some(intervals) = &schedule {
        for (index, &(start_et, end_et)) in intervals.iter().enumerate() {
            if !start_et.is_finite() || !end_et.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "network simulation {slot}.schedule[{index}] endpoints must be \
                     finite, got ({start_et}, {end_et})"
                )));
            }
            if start_et >= end_et {
                return Err(LeibnizError::validation(format!(
                    "network simulation {slot}.schedule[{index}] start must be strictly \
                     before end, got ({start_et}, {end_et})"
                )));
            }
        }
    }

    Ok(NetworkChannelRequest {
        contact,
        generation,
        source_buffer,
        destination_store,
        schedule,
    })
}

/// Per-direction report of one network simulation: the RAW RF-feasible
/// windows, the per-sample margin / drain-eligibility / rate channels,
/// and the integer-bit flow series.
#[derive(Debug, Clone, PartialEq)]
pub struct DirectedChannelReport {
    /// RAW RF-feasible contact windows (the schedule gate surfaces only
    /// through `closed` — the C6/C8 convention).
    pub windows: Vec<AccessWindow>,
    /// Per-sample link margin, dB (FROZEN sign: achieved - required).
    pub margin_db: Vec<f64>,
    /// Per-sample drain-eligibility gate (window membership, both
    /// endpoints inclusive, schedule intersected when present).
    pub closed: Vec<bool>,
    /// Per-sample throughput-convention rate, bit/s
    /// (`achieved * (1 - FER) * overhead_efficiency`).
    pub rate_bps: Vec<f64>,
    /// The integer-bit flow series of this direction.
    pub series: DirectedFlowSeries,
}

/// Scalar integer-bit totals of one direction (the N1 summary seam —
/// scaffold-frozen shape).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DirectedFlowTotals {
    /// Total generated volume, bits.
    pub generated_bits: u64,
    /// Total delivered (transferred-to-destination) volume, bits.
    pub delivered_bits: u64,
    /// Total dropped (drop-new overflow) volume, bits.
    pub dropped_bits: u64,
    /// Source-buffer fill at the final sample, bits.
    pub source_fill_end_bits: u64,
    /// Destination-store fill at the final sample, bits.
    pub store_fill_end_bits: u64,
    /// Number of RAW RF-feasible contact windows (schedule-independent
    /// — the C6/C8 convention).
    pub pass_count: usize,
}

/// Scalar summary of one 2-node network simulation: per-direction
/// integer-bit totals plus the shared grid sample count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkSimulationSummary {
    /// Downlink totals, when that direction was present.
    pub downlink: Option<DirectedFlowTotals>,
    /// Uplink totals, when that direction was present.
    pub uplink: Option<DirectedFlowTotals>,
    /// Number of samples on the shared sim grid.
    pub sample_count: usize,
}

/// Full response of one 2-node network simulation (`PartialEq` — the
/// bit-identical replay invariant is asserted with `==`).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkSimulationResponse {
    /// Shared sim grid times, absolute TDB `et` seconds
    /// (`start + i * dt` as the PRODUCT).
    pub times_s: Vec<f64>,
    /// Downlink report, when that direction was present.
    pub downlink: Option<DirectedChannelReport>,
    /// Uplink report, when that direction was present.
    pub uplink: Option<DirectedChannelReport>,
    /// Scalar summary of the run.
    pub summary: NetworkSimulationSummary,
}

/// The shared sim grid + throughput scalars of one run (derived ONCE at
/// step 1 of [`NetworkSimulationService::simulate`] and handed to every
/// per-direction lowering).
#[derive(Clone, Copy)]
struct SharedScalars {
    /// The shared channel grid (start, march step, single-home sample
    /// count, contact-source step).
    grid: ChannelGrid,
    /// Whether the march runs on the FROZEN default grid
    /// (`sim_step_s = None`): index-identical series lookup `j = i`
    /// (the C6 step 5a rule), else the ZOH floor-index lookup.
    default_grid: bool,
    /// Framing/protocol overhead efficiency applied to every
    /// direction's rate series.
    overhead_efficiency: f64,
}

/// Per-direction data prepared BEFORE the flow march: the RAW response
/// windows, the sim-grid margin column, the lowered channel, and the
/// owned flow-spec ingredients (the march borrows them).
struct PreparedDirection {
    /// RAW RF-feasible windows (report windows; `pass_count` counts
    /// them — the schedule gate never rewrites them).
    windows: Vec<AccessWindow>,
    /// Per-sample link margin on the sim grid.
    margin_db: Vec<f64>,
    /// The lowered directed channel (capacity + drain-eligibility
    /// gate).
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

/// Lower one direction onto the shared grid (steps 2-4 of
/// [`NetworkSimulationService::simulate`]): run the C2 contact engine,
/// check the grid contract, compose the C8 schedule gate windows, build
/// the [`DirectedChannel`] via `channel_from_contact` (capacity from
/// the existing C1-C4 chain — never reimplemented), and evaluate the
/// margin column with the same source-index mapping.
fn prepare_direction(
    request: NetworkChannelRequest,
    scalars: SharedScalars,
    from: NodeId,
    to: NodeId,
    slot: &'static str,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedDirection> {
    let NetworkChannelRequest {
        contact,
        generation,
        source_buffer,
        destination_store,
        schedule,
    } = request;

    // Scalars read BEFORE the contact moves into the engine: the link
    // direction (validated to match the slot) and the FROZEN
    // modem-absent fallback rate (the raw information bit rate, FER
    // 0.0 — ideal coding).
    let direction = contact.link.direction;
    let fallback_rate_bps = contact.link.bit_rate_bps;

    // (2) The contact engine; errors propagate loudly (service
    //     convention).
    let result = ContactService::compute(contact, &[], ctx)?;

    // (3) Defensive series-length grid check (the C6 step-4 contract):
    //     on the default grid the count equals the source series length
    //     by construction (identical single-home formula).
    let series_len = result.series.len();
    if series_len == 0 {
        return Err(LeibnizError::runtime(format!(
            "comms network simulation: the {slot} contact engine returned an empty \
             series; the deterministic sample grid contract was violated"
        )));
    }
    if scalars.default_grid && series_len != scalars.grid.sample_count {
        return Err(LeibnizError::runtime(format!(
            "comms network simulation: {slot} source series length {series_len} differs \
             from the derived grid count {}; the shared deterministic sample grid \
             contract was violated",
            scalars.grid.sample_count
        )));
    }

    // (4a) FROZEN C8 schedule gate windows (the C6 step 5-pre
    // verbatim). `None` leaves the gate as the RAW response windows —
    // the schedule-free code path, bit-identical. `Some` lifts the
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

    // (4b) The directed channel: capacity from the existing C1-C4
    //      link-budget/modem chain (the FROZEN capacity single home —
    //      never reimplemented here).
    let channel = channel_from_contact(
        &result,
        gate_windows,
        scalars.grid,
        scalars.overhead_efficiency,
        fallback_rate_bps,
        from,
        to,
        direction,
    )?;

    // (4c) The margin column on the sim grid (the C6 steps 5a/5b index
    //      mapping: j = i DIRECTLY on the default grid — no float math,
    //      lengths checked above — else the single-home ZOH floor index
    //      on the RELATIVE offset i * dt).
    let margin_db = (0..scalars.grid.sample_count)
        .map(|i| {
            let j = if scalars.default_grid {
                i
            } else {
                zoh_source_index(
                    i,
                    scalars.grid.step_s,
                    scalars.grid.source_step_s,
                    series_len,
                )
            };
            result.series[j].margin_db
        })
        .collect();

    Ok(PreparedDirection {
        windows: result.windows,
        margin_db,
        channel,
        generation,
        source_buffer,
        destination_store,
    })
}

/// Assemble one direction's report and totals from its prepared data
/// and marched series (step 6 of
/// [`NetworkSimulationService::simulate`]): totals read the LAST
/// state-at-sample entries (exact integer bits), `pass_count` counts
/// the RAW windows.
fn assemble_direction(
    prepared: PreparedDirection,
    series: DirectedFlowSeries,
    sample_count: usize,
    slot: &'static str,
) -> LeibnizResult<(DirectedChannelReport, DirectedFlowTotals)> {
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
                "comms network simulation: {slot} flow series channel {name} length \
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
    let report = DirectedChannelReport {
        windows: prepared.windows,
        margin_db: prepared.margin_db,
        closed: prepared.channel.closed,
        rate_bps: prepared.channel.rate_bps,
        series,
    };
    Ok((report, totals))
}

/// Application service: per-direction contact search, directed-channel
/// lowering, then ONE integer-bit 2-node flow march.
pub struct NetworkSimulationService;

impl NetworkSimulationService {
    /// Run one 2-node network simulation over the requested contacts,
    /// wrapped in `run_observed("comms.network.simulate")`.
    ///
    /// Steps (FROZEN — the module header restates the semantics):
    /// 1. validate the request and derive the shared grid
    ///    (`dt = sim_step_s.unwrap_or(source_step)`, `n` from the
    ///    single-home `sample_count` — never re-derived);
    /// 2. run `ContactService::compute` per present direction (errors
    ///    propagate loudly);
    /// 3. defensive series-length grid check (the C6 step-4 contract);
    /// 4. per direction: gate windows = RAW windows, or their
    ///    single-home `intersect_windows` intersection with the
    ///    schedule-lifted `AccessWindow`s (RAW windows on the a-side);
    ///    build the [`DirectedChannel`](super::channel::DirectedChannel)
    ///    via `channel_from_contact`;
    /// 5. march [`TwoNodeFlowSim`](super::flow::TwoNodeFlowSim) ONCE
    ///    with both directions (spacecraft S / ground G roles per the
    ///    module header);
    /// 6. assemble the per-direction [`DirectedChannelReport`]s and the
    ///    [`NetworkSimulationSummary`] (`pass_count` = RAW window count
    ///    per direction).
    ///
    /// # Errors
    ///
    /// Request validation errors, contact-engine errors, grid-contract
    /// violations, channel-lowering errors, and flow-march errors all
    /// propagate loudly.
    pub fn simulate(
        request: NetworkSimulationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<NetworkSimulationResponse> {
        run_observed("comms.network.simulate", || {
            // (1) Validate and destructure; derive the shared sim grid
            //     scalars (the single-home grid-snap counter, never
            //     re-derived). Rule (a) guarantees a present direction
            //     and rule (d) makes the grid scalars identical when
            //     both are present, so either contact is the reference.
            let NetworkSimulationRequest {
                downlink,
                uplink,
                duplex,
                sim_step_s,
                overhead_efficiency,
            } = request.validate()?.into_inner();
            let reference = downlink.as_ref().or(uplink.as_ref()).ok_or_else(|| {
                LeibnizError::runtime(
                    "comms network simulation: a request with no direction escaped \
                     validation",
                )
            })?;
            let (start, end) = reference.contact.link.time_span;
            let source_step_s = reference.contact.link.sample_step_s;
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

            // FROZEN 2-node roles: spacecraft node S transmits the
            // downlink and stores the uplink; ground node G is the
            // downlink sink and the uplink queue.
            let spacecraft = NodeId::new(SPACECRAFT_NODE_ID)?;
            let ground = NodeId::new(GROUND_NODE_ID)?;

            // (2)-(4) Per present direction: contact engine, grid
            //     check, schedule gate windows, channel lowering, and
            //     the margin column.
            let downlink_prepared = downlink
                .map(|request| {
                    prepare_direction(
                        request,
                        scalars,
                        spacecraft.clone(),
                        ground.clone(),
                        "downlink",
                        ctx,
                    )
                })
                .transpose()?;
            let uplink_prepared = uplink
                .map(|request| {
                    prepare_direction(
                        request,
                        scalars,
                        ground.clone(),
                        spacecraft.clone(),
                        "uplink",
                        ctx,
                    )
                })
                .transpose()?;

            // (5) ONE integer-bit flow march with both directions (the
            //     duplex allocation rule lives inside the march).
            let TwoNodeFlowOutput {
                downlink: downlink_series,
                uplink: uplink_series,
            } = TwoNodeFlowSim::run(&TwoNodeFlowInput {
                step_s: dt,
                duplex,
                downlink: downlink_prepared.as_ref().map(PreparedDirection::flow_spec),
                uplink: uplink_prepared.as_ref().map(PreparedDirection::flow_spec),
            })?;

            // (6) Reports + summary. Defensive: the march must return a
            //     series exactly for each requested direction.
            let downlink_assembled = match (downlink_prepared, downlink_series) {
                (Some(prepared), Some(series)) => {
                    Some(assemble_direction(prepared, series, n, "downlink")?)
                }
                (None, None) => None,
                _ => {
                    return Err(LeibnizError::runtime(
                        "comms network simulation: the flow march downlink output \
                         diverged from the requested directions",
                    ));
                }
            };
            let uplink_assembled = match (uplink_prepared, uplink_series) {
                (Some(prepared), Some(series)) => {
                    Some(assemble_direction(prepared, series, n, "uplink")?)
                }
                (None, None) => None,
                _ => {
                    return Err(LeibnizError::runtime(
                        "comms network simulation: the flow march uplink output \
                         diverged from the requested directions",
                    ));
                }
            };
            let (downlink_report, downlink_totals) = downlink_assembled.unzip();
            let (uplink_report, uplink_totals) = uplink_assembled.unzip();

            // Shared grid times: start + i * dt as the PRODUCT (the
            // frozen grid rule — never repeated addition).
            let times_s = (0..n).map(|i| start + i as f64 * dt).collect();

            Ok(NetworkSimulationResponse {
                times_s,
                downlink: downlink_report,
                uplink: uplink_report,
                summary: NetworkSimulationSummary {
                    downlink: downlink_totals,
                    uplink: uplink_totals,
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
        analysis::{access::AccessConfig, coverage::station::GroundStationSpec},
        comms::{
            link::{pattern::GainPattern, service::LinkBudgetRequest},
            network::{node::BufferCapacity, terminal::GroundTerminalSpec},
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
    // the service.rs flyby idiom with BOTH RF chains at BOTH ends so a
    // single fixture serves downlink and uplink contacts.
    // -----------------------------------------------------------------

    const SPAN: (f64, f64) = (0.0, 1200.0);
    const STEP_S: f64 = 60.0;
    const BIT_RATE_BPS: f64 = 2.0e6;

    fn gaussian(peak_gain_dbi: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: 0.02,
        }
    }

    /// Earth-centered J2000 straight-line flyby covering the span.
    fn flyby_trajectory() -> Trajectory {
        let times: Vec<f64> = (0..=21).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&[7378.137, -3000.0 + 5.0 * t, 0.0, 0.0, 5.0, 0.0]);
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

    /// Ground terminal with BOTH a transmit and a receive chain.
    fn ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0);
        GroundTerminalSpec::new(station)
            .with_antennas(vec![
                AntennaSpec::new(
                    "dish",
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(60.0),
                    Polarization::Rhcp,
                )
                .expect("ground antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("gs-tx", 7.15e9, 100.0, 0.0, "dish")
                    .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                    0.0,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Spacecraft subsystem with BOTH a transmit and a receive chain.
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

    /// One contact request in the given direction over the shared
    /// fixture span/step (direction-resolved chain names).
    fn contact(direction: LinkDirection) -> ContactRequest {
        let (transmitter, receiver) = match direction {
            LinkDirection::Downlink => ("sc-tx", "gs-rx"),
            LinkDirection::Uplink => ("gs-tx", "sc-rx"),
            LinkDirection::Crosslink => unreachable!("2-node fixture has no crosslink"),
        };
        ContactRequest {
            link: LinkBudgetRequest {
                trajectory: flyby_trajectory(),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction,
                transmitter: transmitter.to_string(),
                receiver: receiver.to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: 4.4,
                time_span: SPAN,
                sample_step_s: STEP_S,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: -1.0e6,
            access_config: AccessConfig::default(),
            attitude: None,
        }
    }

    fn finite_buffer(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
            .expect("finite buffer spec should build")
    }

    fn infinite_buffer(initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits)
            .expect("infinite buffer spec should build")
    }

    /// Downlink channel request: finite spacecraft source, infinite
    /// ground sink (the FROZEN convention).
    fn downlink_channel() -> NetworkChannelRequest {
        NetworkChannelRequest {
            contact: contact(LinkDirection::Downlink),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            source_buffer: finite_buffer(1 << 30, 0),
            destination_store: infinite_buffer(0),
            schedule: None,
        }
    }

    /// Uplink channel request: infinite ground queue, finite spacecraft
    /// store (the FROZEN convention).
    fn uplink_channel() -> NetworkChannelRequest {
        NetworkChannelRequest {
            contact: contact(LinkDirection::Uplink),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            source_buffer: infinite_buffer(0),
            destination_store: finite_buffer(1 << 30, 0),
            schedule: None,
        }
    }

    fn both_request() -> NetworkSimulationRequest {
        NetworkSimulationRequest {
            downlink: Some(downlink_channel()),
            uplink: Some(uplink_channel()),
            duplex: Duplex::Fdd,
            sim_step_s: None,
            overhead_efficiency: 1.0,
        }
    }

    fn expect_rejects(request: NetworkSimulationRequest, needles: &[&str]) {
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
        assert!(validated.inner().downlink.is_some());
        assert!(validated.inner().uplink.is_some());

        // Both directions under half-duplex (share endpoints included).
        for share in [0.0, 0.5, 1.0] {
            let request = NetworkSimulationRequest {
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
        NetworkSimulationRequest {
            uplink: None,
            ..both_request()
        }
        .validate()
        .expect("downlink-only should validate");
        NetworkSimulationRequest {
            downlink: None,
            ..both_request()
        }
        .validate()
        .expect("uplink-only should validate");

        // An explicit sim step and an EMPTY schedule are both valid.
        let mut uplink = uplink_channel();
        uplink.schedule = Some(Vec::new());
        NetworkSimulationRequest {
            uplink: Some(uplink),
            sim_step_s: Some(30.0),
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
            NetworkSimulationRequest {
                downlink: None,
                uplink: None,
                ..both_request()
            },
            &["at least one direction"],
        );
    }

    #[test]
    fn half_duplex_requires_both_directions() {
        for (downlink, uplink) in [
            (Some(downlink_channel()), None),
            (None, Some(uplink_channel())),
        ] {
            expect_rejects(
                NetworkSimulationRequest {
                    downlink,
                    uplink,
                    duplex: Duplex::HalfDuplex {
                        downlink_share: 0.5,
                    },
                    ..both_request()
                },
                &["HalfDuplex", "BOTH directions"],
            );
        }
    }

    #[test]
    fn duplex_share_rejections() {
        for share in [f64::NAN, -0.1, 1.1] {
            expect_rejects(
                NetworkSimulationRequest {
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
    fn slot_direction_mismatch_rejected() {
        // An uplink contact in the downlink slot.
        let mut wrong_down = downlink_channel();
        wrong_down.contact = contact(LinkDirection::Uplink);
        expect_rejects(
            NetworkSimulationRequest {
                downlink: Some(wrong_down),
                uplink: None,
                ..both_request()
            },
            &["downlink.contact.link.direction", "downlink", "uplink"],
        );

        // A downlink contact in the uplink slot.
        let mut wrong_up = uplink_channel();
        wrong_up.contact = contact(LinkDirection::Downlink);
        expect_rejects(
            NetworkSimulationRequest {
                downlink: None,
                uplink: Some(wrong_up),
                ..both_request()
            },
            &["uplink.contact.link.direction", "uplink", "downlink"],
        );
    }

    #[test]
    fn mismatched_grids_rejected() {
        // Different spans (the uplink trajectory covers both spans, so
        // only the span rule fires).
        let mut uplink = uplink_channel();
        uplink.contact.link.time_span = (0.0, 600.0);
        expect_rejects(
            NetworkSimulationRequest {
                uplink: Some(uplink),
                ..both_request()
            },
            &["identical time_span"],
        );

        // Different sample steps.
        let mut uplink = uplink_channel();
        uplink.contact.link.sample_step_s = 30.0;
        expect_rejects(
            NetworkSimulationRequest {
                uplink: Some(uplink),
                ..both_request()
            },
            &["identical sample_step_s"],
        );
    }

    #[test]
    fn overhead_efficiency_rejections() {
        for value in [0.0, -0.5, 1.0 + 1e-9, f64::NAN, f64::INFINITY] {
            expect_rejects(
                NetworkSimulationRequest {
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
                NetworkSimulationRequest {
                    sim_step_s: Some(value),
                    ..both_request()
                },
                &["sim_step_s"],
            );
        }
        // The MAX_DATA_FLOW_SAMPLES cap over the shared span (1200 s at
        // 1 us is 1.2e9 samples).
        expect_rejects(
            NetworkSimulationRequest {
                sim_step_s: Some(1.0e-6),
                ..both_request()
            },
            &["sim_step_s", "MAX_DATA_FLOW_SAMPLES"],
        );
    }

    #[test]
    fn schedule_rejections_name_slot_and_index() {
        // Non-finite endpoint on the uplink slot.
        let mut uplink = uplink_channel();
        uplink.schedule = Some(vec![(0.0, 100.0), (f64::NAN, 200.0)]);
        expect_rejects(
            NetworkSimulationRequest {
                uplink: Some(uplink),
                ..both_request()
            },
            &["uplink.schedule[1]", "finite"],
        );

        // start >= end on the downlink slot.
        let mut downlink = downlink_channel();
        downlink.schedule = Some(vec![(300.0, 300.0)]);
        expect_rejects(
            NetworkSimulationRequest {
                downlink: Some(downlink),
                ..both_request()
            },
            &["downlink.schedule[0]", "strictly"],
        );
    }

    #[test]
    fn profile_and_buffer_rejections_propagate() {
        // An invalid generation profile.
        let mut downlink = downlink_channel();
        downlink.generation = DataGenerationProfile::ConstantRate { rate_bps: -1.0 };
        expect_rejects(
            NetworkSimulationRequest {
                downlink: Some(downlink),
                ..both_request()
            },
            &["ConstantRate", "rate_bps"],
        );

        // An invalid buffer spec (hand-built: the fields are public, so
        // the constructor's check must be re-run here).
        let mut uplink = uplink_channel();
        uplink.destination_store = BufferSpec {
            capacity: BufferCapacity::FiniteBits(10),
            initial_fill_bits: 20,
        };
        expect_rejects(
            NetworkSimulationRequest {
                uplink: Some(uplink),
                ..both_request()
            },
            &["initial_fill_bits"],
        );
    }

    #[test]
    fn embedded_contact_validates_at_its_own_boundary() {
        // A non-finite closure threshold is a ContactRequest-level rule:
        // its rejection must propagate through the network validate.
        let mut downlink = downlink_channel();
        downlink.contact.closure_threshold_db = f64::NAN;
        expect_rejects(
            NetworkSimulationRequest {
                downlink: Some(downlink),
                uplink: None,
                ..both_request()
            },
            &["closure_threshold_db"],
        );
    }
}
