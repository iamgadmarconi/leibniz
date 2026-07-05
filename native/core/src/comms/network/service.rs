//! `CommsNetworkSimulationService` (N3, APPLICATION layer, core-only —
//! the transport DTO/CLI/PyO3 surface is N4: no serde, no PyO3 here):
//! the multi-hop `simulate-comms-network` operation composing the
//! C2/C5 contact engines + C8 schedule gating + the P1 topology
//! lowering + the P2 netflow march behind one
//! `run_observed("comms.network.multihop.simulate")` seam.
//!
//! FROZEN N3 semantic decisions (implementers MUST NOT diverge):
//! - Capacity ONLY from the C1-C5 chain: per edge run
//!   `ContactService::compute` / `CrosslinkContactService::compute`,
//!   lower via `channel_from_contact` / `channel_from_crosslink` onto
//!   the ONE shared `ChannelGrid` — never reimplemented.
//! - C8 schedule gating via the single-home `intersect_windows`
//!   (`comms/intervals.rs`): gate windows = the RAW windows
//!   intersected with the schedule (RAW windows on the a-side); the
//!   report windows stay RAW and `pass_count` counts them.
//! - ONE shared sim grid: ALL embedded contact/crosslink requests
//!   share an identical `time_span` AND `sample_step_s` (exact f64
//!   equality); `dt = sim_step_s.unwrap_or(source step)`; `n` from the
//!   single-home grid-snap `sample_count` (`comms/link/service.rs`)
//!   capped by `MAX_DATA_FLOW_SAMPLES` imported from
//!   `comms::simulation::flow` (never a new const); grid time is
//!   always `start + i * dt` computed as the PRODUCT.
//! - Per-edge direction is READ from the embedded request (Ground
//!   edge: `link.direction` `Uplink` or `Downlink` — the C1 boundary
//!   rejects a ground crosslink direction; `Crosslink` hard-set) and
//!   checked against the node kinds at topology build (the FROZEN
//!   direction-vs-kind rule in `graph::NetworkTopology`).
//! - INTEGER BITS: `bits_per_step` (`comms/network/channel.rs`) is the
//!   single rounding point; the EXACT `==` conservation identity
//!   (`initial_in_transit + generated == delivered + in_transit_end +
//!   dropped`) holds on the reported series — no tolerance.
//! - No `Duplex`, no power, no antenna contention in the N-node layer
//!   (N4): each directed edge is independent — FDD semantics.
//! - Relay reconciliation (FROZEN): a C5 bent-pipe `RelayPath` = ONE
//!   composed zero-buffer instant-forward edge lowered from the C5
//!   relay budget (source to ground, rate series = the relay-path
//!   end-to-end achieved rate) — never a second relay model.
//! - Errors via `LeibnizError::validation` naming the field, never
//!   silent clamps; fully deterministic — the response is `PartialEq`
//!   so bit-identical replay is asserted with `==`.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    analysis::access::AccessWindow,
    comms::{
        contacts::{ContactRequest, ContactService},
        crosslink::{CrosslinkContactRequest, CrosslinkContactService},
        intervals::intersect_windows,
        link::{budget::LinkDirection, service::sample_count},
        network::{
            channel::{ChannelGrid, DirectedChannel, channel_from_contact, channel_from_crosslink},
            graph::{
                NetworkNodeSpec, NetworkTopology, TrafficDemand, contact_plan, lower_capacities,
            },
            netflow::{
                DeliveryLatency, NetworkFlowInput, NetworkFlowOutput, NetworkFlowSim,
                NodeDestinationSeries,
            },
            node::{BufferSpec, NodeId, NodeKind},
            routing::{
                ContactGraphRoutingPolicy, GreedyPolicy, MinCostMaxFlowPolicy, RoutingPolicy,
            },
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

/// Which routing policy the march runs (closed enum — every match site
/// carries an explicit arm, never a wildcard, matching the registry
/// idiom).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoutingPolicyKind {
    /// Greedy monotone-progress forwarding
    /// (`routing::greedy::GreedyPolicy`).
    Greedy,
    /// Per-destination min-cost/max-flow over the time-expanded graph
    /// (`routing::maxflow::MinCostMaxFlowPolicy`).
    MinCostMaxFlow,
    /// Contact Graph Routing over the scheduled contact plan
    /// (`routing::cgr::ContactGraphRoutingPolicy`).
    ContactGraphRouting,
}

/// The contact engine one edge runs (closed enum): a ground link (C2)
/// or a crosslink (C5). Capacity comes ONLY from these engines' C1-C5
/// chains.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub enum NetworkEdgeContactRequest {
    /// Ground link: the C2 contact search; its `link.direction`
    /// (`Uplink` or `Downlink`) is READ as the edge's direction.
    Ground(ContactRequest),
    /// Inter-satellite link: the C5 crosslink search; the direction is
    /// hard-set to `Crosslink`.
    Crosslink(CrosslinkContactRequest),
}

/// One directed edge of the network request: endpoint node ids, the
/// embedded contact/crosslink search, and an optional C8
/// drain-eligibility schedule.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub struct NetworkEdgeRequest {
    /// Transmitting node id (must name a registered node).
    pub from: String,
    /// Receiving node id (must name a registered node).
    pub to: String,
    /// The embedded contact engine request (validates at its OWN
    /// boundary; supplies windows, rates, and the edge direction).
    pub contact: NetworkEdgeContactRequest,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `(start, end)`: gate windows become the single-home
    /// `intersect_windows` intersection with the RAW windows (report
    /// windows stay RAW). `None` means ungated by schedule.
    pub schedule: Option<Vec<(f64, f64)>>,
}

/// One node of the network request: caller-chosen id, kind, and its
/// per-destination buffer specs.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub struct NetworkNodeRequest {
    /// Caller-chosen node id (non-empty).
    pub id: String,
    /// Node kind (drives the FROZEN direction-vs-kind edge checks;
    /// ground = `BufferCapacity::Infinite` buffers by CALLER
    /// convention, validated not kind-restricted).
    pub kind: NodeKind,
    /// Per-destination buffer specs, keyed by final-destination node
    /// id.
    pub buffers: Vec<(String, BufferSpec)>,
}

/// One traffic demand of the network request: origin, final
/// destination, and the C6 generation profile (times relative to sim
/// start).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub struct NetworkDemandRequest {
    /// Node generating the bits (must register a buffer for the
    /// destination).
    pub origin: String,
    /// FINAL destination (must register its own self-store).
    pub destination: String,
    /// Generation profile at the origin.
    pub generation: DataGenerationProfile,
}

/// Validated-input request for one multi-hop comms network simulation.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub struct CommsNetworkSimulationRequest {
    /// Network nodes (2..=`MAX_NETWORK_NODES`, distinct ids).
    pub nodes: Vec<NetworkNodeRequest>,
    /// Directed edges (1..=`MAX_NETWORK_EDGES`).
    pub edges: Vec<NetworkEdgeRequest>,
    /// Traffic demands (at least one).
    pub demands: Vec<NetworkDemandRequest>,
    /// Routing policy the march runs.
    pub policy: RoutingPolicyKind,
    /// Sim march step, seconds; `None` selects the FROZEN default: the
    /// contacts' own shared sample grid.
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` (the FROZEN throughput convention — the C6 rule
    /// (e)), applied to every edge's rate series.
    pub overhead_efficiency: f64,
}

/// The shared grid scalars of one embedded engine request: `(time_span,
/// sample_step_s)` — the ONE-shared-sim-grid rule compares these across
/// every edge with exact f64 equality, and `simulate` reads its grid
/// reference from `edges[0]` through the same accessor.
fn edge_grid_scalars(contact: &NetworkEdgeContactRequest) -> ((f64, f64), f64) {
    match contact {
        NetworkEdgeContactRequest::Ground(request) => {
            (request.link.time_span, request.link.sample_step_s)
        }
        NetworkEdgeContactRequest::Crosslink(request) => (request.time_span, request.sample_step_s),
    }
}

/// Per-edge validation (rule (d) of
/// [`CommsNetworkSimulationRequest::validate`]): the endpoint ids build
/// valid `NodeId`s (registration and the FROZEN direction-vs-kind rule
/// live at topology build), the embedded contact/crosslink request at
/// its OWN `Validatable` boundary (a Ground edge's `link.direction` is
/// inherently `Uplink` or `Downlink` afterwards — the C1 boundary
/// rejects the ground crosslink direction), and the C6 schedule rule
/// (g) verbatim, every rejection naming `edges[{index}].<field>`.
fn validate_edge_request(
    request: NetworkEdgeRequest,
    index: usize,
) -> LeibnizResult<NetworkEdgeRequest> {
    let NetworkEdgeRequest {
        from,
        to,
        contact,
        schedule,
    } = request;

    // (d1) Endpoint ids build valid NodeIds (non-empty — the
    //      single-home node-id rule, never re-derived); whether they
    //      name registered nodes of consistent kinds is the FROZEN
    //      topology-build rule (`graph::NetworkTopology::new`).
    for (field, value) in [("from", &from), ("to", &to)] {
        NodeId::new(value.as_str()).map_err(|err| {
            LeibnizError::validation(format!(
                "network multihop simulation edges[{index}].{field} must build a \
                 valid node id: {err}"
            ))
        })?;
    }

    // (d2) The embedded engine request validates at its OWN boundary
    //      (the validated inner is re-wrapped); its rejections are
    //      re-labeled with the edge index so a many-edge request stays
    //      diagnosable.
    let contact = match contact {
        NetworkEdgeContactRequest::Ground(request) => NetworkEdgeContactRequest::Ground(
            request
                .validate()
                .map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation edges[{index}].contact: {err}"
                    ))
                })?
                .into_inner(),
        ),
        NetworkEdgeContactRequest::Crosslink(request) => NetworkEdgeContactRequest::Crosslink(
            request
                .validate()
                .map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation edges[{index}].contact: {err}"
                    ))
                })?
                .into_inner(),
        ),
    };

    // (d3) The optional C8 schedule (the C6 rule (g) verbatim): every
    //      interval well-formed; an EMPTY vec is valid (zero scheduled
    //      contact time — the drain gate is never open). Sorting /
    //      disjointness is NOT required here: the single-home interval
    //      math coalesces defensively downstream.
    if let Some(intervals) = &schedule {
        for (j, &(start_et, end_et)) in intervals.iter().enumerate() {
            if !start_et.is_finite() || !end_et.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation edges[{index}].schedule[{j}] endpoints \
                     must be finite, got ({start_et}, {end_et})"
                )));
            }
            if start_et >= end_et {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation edges[{index}].schedule[{j}] start must \
                     be strictly before end, got ({start_et}, {end_et})"
                )));
            }
        }
    }

    Ok(NetworkEdgeRequest {
        from,
        to,
        contact,
        schedule,
    })
}

impl Validatable for CommsNetworkSimulationRequest {
    /// Validate the request (every rejection names the field,
    /// `LeibnizError::validation`).
    ///
    /// Rules, in check order (generalizing N1's verbatim; the
    /// SCAFFOLD-FROZEN list lives in the module header):
    /// - (a) at least one demand (the request marches traffic, not
    ///   bare geometry);
    /// - (b) at least one edge (the shared sim grid is READ from the
    ///   embedded engine requests, and an edgeless network moves
    ///   nothing);
    /// - (c) per node: `nodes[i].id` builds a valid `NodeId`; every
    ///   `nodes[i].buffers[j]` destination builds a valid `NodeId`, is
    ///   NOT a duplicate key, and its [`BufferSpec`] re-validates
    ///   (defense in depth — the fields are public; node counts,
    ///   distinctness, and the direction-vs-kind rules live at
    ///   topology build);
    /// - (d) per edge (see [`validate_edge_request`]): the endpoint
    ///   ids build valid `NodeId`s; the embedded
    ///   [`ContactRequest`] / [`CrosslinkContactRequest`] validates at
    ///   its OWN boundary (per-edge direction is READ from it — a
    ///   Ground edge is inherently `Uplink` or `Downlink`, a
    ///   `Crosslink` edge hard-set — and checked against node kinds at
    ///   topology build); the schedule intervals follow the C6 rule
    ///   (g) verbatim, rejections naming `edges[i].schedule[j]`;
    /// - (e) ONE shared sim grid: ALL embedded requests share an
    ///   identical `time_span` AND `sample_step_s` (exact f64 equality
    ///   against `edges[0]`);
    /// - (f) per demand: `demands[i].origin` / `demands[i].destination`
    ///   build valid `NodeId`s and the [`DataGenerationProfile`]
    ///   validates (registration and the self-store rule live in
    ///   `graph::NetworkTopology::validate_demands` at build time);
    /// - (g) `overhead_efficiency` finite, strictly positive, and at
    ///   most `1.0` (the C6 rule (e) verbatim);
    /// - (h) `sim_step_s`, when `Some(dt)` (the C6 rule (d) verbatim):
    ///   `dt` finite and strictly positive, and the derived sim sample
    ///   count over the shared span (single-home grid-snap
    ///   [`sample_count`]) at most [`MAX_DATA_FLOW_SAMPLES`].
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            nodes,
            edges,
            demands,
            policy,
            sim_step_s,
            overhead_efficiency,
        } = self;

        // (a) At least one demand.
        if demands.is_empty() {
            return Err(LeibnizError::validation(
                "network multihop simulation request must carry at least one demand \
                 (demands is empty)",
            ));
        }

        // (b) At least one edge (the shared grid reference).
        if edges.is_empty() {
            return Err(LeibnizError::validation(
                "network multihop simulation request must carry at least one edge \
                 (edges is empty)",
            ));
        }

        // (c) Per-node checks: valid ids, valid distinct buffer keys,
        //     re-validated buffer specs (the topology re-validates
        //     again at build — defense in depth on a public-field
        //     type).
        for (i, node) in nodes.iter().enumerate() {
            NodeId::new(node.id.as_str()).map_err(|err| {
                LeibnizError::validation(format!(
                    "network multihop simulation nodes[{i}].id must build a valid \
                     node id: {err}"
                ))
            })?;
            let mut seen_destinations: BTreeSet<&str> = BTreeSet::new();
            for (j, (destination, spec)) in node.buffers.iter().enumerate() {
                NodeId::new(destination.as_str()).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].buffers[{j}] destination \
                         must build a valid node id: {err}"
                    ))
                })?;
                if !seen_destinations.insert(destination.as_str()) {
                    return Err(LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].buffers[{j}] destination \
                         '{destination}' is a duplicate buffer key (per-destination \
                         buffers are keyed uniquely; merging them silently would hide \
                         a capacity error)"
                    )));
                }
                spec.validate().map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].buffers[{j}]: {err}"
                    ))
                })?;
            }
        }

        // (d) Per-edge checks (endpoint ids, embedded boundary,
        //     schedule rule (g)).
        let edges = edges
            .into_iter()
            .enumerate()
            .map(|(index, edge)| validate_edge_request(edge, index))
            .collect::<LeibnizResult<Vec<_>>>()?;

        // (e) ONE shared sim grid: identical time_span AND
        //     sample_step_s across every embedded request (exact f64
        //     equality against edges[0] — the grids must be the SAME
        //     single-home construction).
        let (reference_span, reference_step) = edge_grid_scalars(&edges[0].contact);
        for (i, edge) in edges.iter().enumerate().skip(1) {
            let (span, step) = edge_grid_scalars(&edge.contact);
            if span != reference_span {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation edges[{i}] must share an identical \
                     time_span with edges[0] (one shared sim grid), got edges[{i}] \
                     ({}, {}) vs edges[0] ({}, {})",
                    span.0, span.1, reference_span.0, reference_span.1
                )));
            }
            if step != reference_step {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation edges[{i}] must share an identical \
                     sample_step_s with edges[0] (one shared sim grid), got edges[{i}] \
                     {step} vs edges[0] {reference_step}"
                )));
            }
        }

        // (f) Per-demand checks: valid endpoint ids and a valid
        //     generation profile (origin != destination, registration,
        //     and the self-store rule are the FROZEN
        //     `validate_demands` rules at topology build).
        for (i, demand) in demands.iter().enumerate() {
            for (field, value) in [
                ("origin", &demand.origin),
                ("destination", &demand.destination),
            ] {
                NodeId::new(value.as_str()).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation demands[{i}].{field} must build a \
                         valid node id: {err}"
                    ))
                })?;
            }
            demand.generation.validate().map_err(|err| {
                LeibnizError::validation(format!(
                    "network multihop simulation demands[{i}].generation: {err}"
                ))
            })?;
        }

        // (g) Overhead efficiency: a single factor in (0.0, 1.0] (the
        //     FROZEN throughput convention's framing/protocol overhead
        //     — the C6 rule (e) verbatim).
        if !overhead_efficiency.is_finite()
            || overhead_efficiency <= 0.0
            || overhead_efficiency > 1.0
        {
            return Err(LeibnizError::validation(format!(
                "network multihop simulation overhead_efficiency must be finite, > 0, \
                 and <= 1, got {overhead_efficiency}"
            )));
        }

        // (h) Explicit march step (the C6 rule (d) verbatim): finite,
        //     strictly positive, and within the sample cap over the
        //     shared span. The `None` default needs no cap check here:
        //     the contacts' own grids are already capped by their
        //     request validation, and the topology/march re-guard the
        //     cap defensively.
        if let Some(dt) = sim_step_s {
            if !dt.is_finite() || dt <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation sim_step_s must be finite and > 0, \
                     got {dt}"
                )));
            }
            let (start, end) = reference_span;
            let count = sample_count(start, end, dt);
            if count > MAX_DATA_FLOW_SAMPLES as f64 {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation sim_step_s = {dt} yields {count} samples \
                     over the shared time span ({start}, {end}), exceeding the supported \
                     limit MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                )));
            }
        }

        Ok(Validated::new(Self {
            nodes,
            edges,
            demands,
            policy,
            sim_step_s,
            overhead_efficiency,
        }))
    }
}

/// Per-edge report of one network simulation: identity, RAW windows,
/// lowered capacity columns, and the march's transfer series.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkEdgeReport {
    /// Transmitting node.
    pub from: NodeId,
    /// Receiving node.
    pub to: NodeId,
    /// Edge direction (READ from the embedded request; `Crosslink`
    /// hard-set for ISL edges).
    pub direction: LinkDirection,
    /// RAW contact windows (schedule-independent — the C6/C8
    /// convention; the schedule gate surfaces only through `closed`).
    pub windows: Vec<AccessWindow>,
    /// Per-sample throughput-convention rate, bit/s
    /// (`achieved * (1 - FER) * overhead_efficiency`).
    pub rate_bps: Vec<f64>,
    /// Per-sample drain-eligibility gate (window membership, both
    /// endpoints inclusive, schedule intersected when present).
    pub closed: Vec<bool>,
    /// Bits the edge moved during each step (the P2 march series).
    pub transferred_bits_step: Vec<u64>,
    /// Number of RAW contact windows.
    pub pass_count: usize,
}

/// Scalar summary of one network simulation: per-destination dropped
/// bits plus the EXACT conservation totals (the per-destination
/// delivered/latency totals are the response's `latency` rows — the
/// P2 [`DeliveryLatency`] type re-used, never duplicated here).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CommsNetworkSimulationSummary {
    /// Per-destination dropped bits (drop-new overflow), deterministic
    /// destination order.
    pub dropped_bits_by_destination: Vec<(NodeId, u64)>,
    /// Total generated volume, bits.
    pub generated_bits: u64,
    /// Total delivered-to-final-destination volume, bits.
    pub delivered_bits: u64,
    /// Total dropped (drop-new overflow) volume, bits.
    pub dropped_bits: u64,
    /// Bits still in transit (buffered short of their destination) at
    /// the final sample.
    pub in_transit_end_bits: u64,
    /// Number of samples on the shared sim grid.
    pub sample_count: usize,
}

/// Full response of one multi-hop network simulation (`PartialEq` —
/// the bit-identical replay invariant is asserted with `==`).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, PartialEq)]
pub struct CommsNetworkSimulationResponse {
    /// Shared sim grid times, absolute TDB `et` seconds
    /// (`start + i * dt` as the PRODUCT).
    pub times_s: Vec<f64>,
    /// Per-edge reports, parallel to the request's edges.
    pub edges: Vec<NetworkEdgeReport>,
    /// Per-`(node, destination)` fill series (the P2 types re-used,
    /// deterministic `BTree` order).
    pub buffer_series: Vec<NodeDestinationSeries>,
    /// Per-destination delivery-latency totals (the P2 types re-used,
    /// deterministic destination order).
    pub latency: Vec<DeliveryLatency>,
    /// Scalar summary (per-destination drops + the EXACT conservation
    /// totals).
    pub summary: CommsNetworkSimulationSummary,
}

/// The shared sim grid + throughput scalars of one run (derived ONCE at
/// step 1 of [`CommsNetworkSimulationService::simulate`] and handed to
/// every per-edge lowering).
#[derive(Clone, Copy)]
struct SharedScalars {
    /// The shared channel grid (start, march step, single-home sample
    /// count, contact-source step).
    grid: ChannelGrid,
    /// Whether the march runs on the FROZEN default grid
    /// (`sim_step_s = None`): index-identical series lookup `j = i`
    /// (the C6 step 5a rule), else the ZOH floor-index lookup — both
    /// applied inside the P1/N1 lowering seams, never re-derived here.
    default_grid: bool,
    /// Framing/protocol overhead efficiency applied to every edge's
    /// rate series.
    overhead_efficiency: f64,
}

/// Per-edge data prepared BEFORE the topology build: the RAW response
/// windows (report windows; `pass_count` counts them) and the lowered
/// directed channel (moved into the topology; the reports read it back
/// from `topology.edges`).
struct PreparedEdge {
    /// RAW contact/crosslink windows (the schedule gate never rewrites
    /// them).
    windows: Vec<AccessWindow>,
    /// The lowered directed channel (capacity + drain-eligibility
    /// gate).
    channel: DirectedChannel,
}

/// FROZEN C8 schedule gate windows (the C6 step 5-pre verbatim —
/// identical to the N1/N2 services). `None` schedule means the gate is
/// the RAW response windows — the schedule-free code path,
/// bit-identical. `Some` lifts the (validated, possibly
/// unsorted/overlapping) schedule intervals into `AccessWindow` values
/// and intersects them with the RAW response windows through the
/// single-home `intersect_windows` (`comms/intervals.rs`, never
/// re-derived): the response windows are the a-side, so tca fields are
/// inherited from the REAL windows; zero-length (touching) overlaps are
/// dropped there and overlapping inputs are coalesced there. An empty
/// schedule yields no gate windows — the drain gate is never open.
/// Report windows stay RAW: the gate surfaces only through `closed`.
fn schedule_gate_windows(
    raw_windows: &[AccessWindow],
    schedule: Option<&[(f64, f64)]>,
) -> Option<Vec<AccessWindow>> {
    schedule.map(|intervals| {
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
        intersect_windows(raw_windows, &schedule_windows)
    })
}

/// Defensive series-length grid check (the C6 step-4 contract, shared
/// by both engine paths): on the default grid the count equals the
/// source series length by construction (identical single-home
/// formula); an empty series is always a violation.
fn check_series_grid(series_len: usize, scalars: SharedScalars, index: usize) -> LeibnizResult<()> {
    if series_len == 0 {
        return Err(LeibnizError::runtime(format!(
            "comms network multihop simulation: the edges[{index}] contact engine \
             returned an empty series; the deterministic sample grid contract was \
             violated"
        )));
    }
    if scalars.default_grid && series_len != scalars.grid.sample_count {
        return Err(LeibnizError::runtime(format!(
            "comms network multihop simulation: edges[{index}] source series length \
             {series_len} differs from the derived grid count {}; the shared \
             deterministic sample grid contract was violated",
            scalars.grid.sample_count
        )));
    }
    Ok(())
}

/// Lower one edge onto the shared grid (steps 2-4 of
/// [`CommsNetworkSimulationService::simulate`]): run the C2 contact /
/// C5 crosslink engine (capacity ONLY from the C1-C5 chain — never
/// reimplemented), check the grid contract, compose the C8 schedule
/// gate windows, and build the [`DirectedChannel`] via
/// `channel_from_contact` / `channel_from_crosslink`. The Ground path
/// READS the edge direction from `link.direction`; the crosslink path
/// hard-sets `Crosslink` inside the P1 lowering. `fallback_rate_bps =
/// link.bit_rate_bps` (the raw information bit rate, FER `0.0` — the
/// FROZEN modem-absent rule).
fn prepare_edge(
    request: NetworkEdgeRequest,
    scalars: SharedScalars,
    index: usize,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedEdge> {
    let NetworkEdgeRequest {
        from,
        to,
        contact,
        schedule,
    } = request;

    // Endpoint ids re-built defensively (validated non-empty at the
    // request boundary; any failure here names the edge loudly).
    let from = NodeId::new(from).map_err(|err| {
        LeibnizError::validation(format!(
            "network multihop simulation edges[{index}].from must build a valid \
             node id: {err}"
        ))
    })?;
    let to = NodeId::new(to).map_err(|err| {
        LeibnizError::validation(format!(
            "network multihop simulation edges[{index}].to must build a valid \
             node id: {err}"
        ))
    })?;

    match contact {
        NetworkEdgeContactRequest::Ground(contact) => {
            // Scalars read BEFORE the contact moves into the engine:
            // the link direction (READ as the edge direction) and the
            // FROZEN modem-absent fallback rate.
            let direction = contact.link.direction;
            let fallback_rate_bps = contact.link.bit_rate_bps;

            // (2) The C2 contact engine; errors propagate loudly
            //     (service convention).
            let result = ContactService::compute(contact, &[], ctx)?;

            // (3) Defensive grid check.
            check_series_grid(result.series.len(), scalars, index)?;

            // (4) C8 schedule gate windows + the directed-channel
            //     lowering (capacity from the existing C1-C4 chain —
            //     the FROZEN capacity single home).
            let schedule_gate = schedule_gate_windows(&result.windows, schedule.as_deref());
            let gate_windows: &[AccessWindow] = schedule_gate.as_deref().unwrap_or(&result.windows);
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
            Ok(PreparedEdge {
                windows: result.windows,
                channel,
            })
        }
        NetworkEdgeContactRequest::Crosslink(crosslink) => {
            // The FROZEN modem-absent fallback rate, read BEFORE the
            // crosslink moves into the engine.
            let fallback_rate_bps = crosslink.link.bit_rate_bps;

            // (2) The C5 crosslink engine — capacity, closure, and
            //     Earth-limb occlusion NEVER recomputed here.
            let result = CrosslinkContactService::compute(crosslink, ctx)?;

            // (3) Defensive grid check.
            check_series_grid(result.series.len(), scalars, index)?;

            // (4) C8 schedule gate windows + the crosslink lowering
            //     (direction hard-set `Crosslink` by the P1 seam).
            let schedule_gate = schedule_gate_windows(&result.windows, schedule.as_deref());
            let gate_windows: &[AccessWindow] = schedule_gate.as_deref().unwrap_or(&result.windows);
            let channel = channel_from_crosslink(
                &result,
                gate_windows,
                scalars.grid,
                scalars.overhead_efficiency,
                fallback_rate_bps,
                from,
                to,
            )?;
            Ok(PreparedEdge {
                windows: result.windows,
                channel,
            })
        }
    }
}

/// Application service: per-edge C2/C5 contact search + C8 schedule
/// gating, directed-channel lowering onto the shared grid, P1 topology
/// build, then ONE P2 netflow march under the requested routing
/// policy.
pub struct CommsNetworkSimulationService;

impl CommsNetworkSimulationService {
    /// Run one multi-hop comms network simulation, wrapped in
    /// `run_observed("comms.network.multihop.simulate")`
    /// (SCAFFOLD-FROZEN signature, owner:
    /// P6-network-service-and-cross-policy-tests).
    ///
    /// Steps (FROZEN — mirror the N1/N2 service structure; the module
    /// header restates the semantics):
    /// 1. derive the ONE shared sim grid (`dt =
    ///    sim_step_s.unwrap_or(source step)`, single-home grid-snap
    ///    `sample_count`, capped by `MAX_DATA_FLOW_SAMPLES`) — rule
    ///    (b) guarantees an edge and rule (e) makes the grid scalars
    ///    identical across edges, so `edges[0]` is the reference;
    /// 2. per edge run `ContactService::compute` /
    ///    `CrosslinkContactService::compute` (capacity ONLY from the
    ///    C1-C5 chain);
    /// 3. compose C8 schedule gate windows via the single-home
    ///    `intersect_windows` (RAW windows on the a-side; report
    ///    windows stay RAW);
    /// 4. lower via `channel_from_contact` / `channel_from_crosslink`
    ///    onto the shared `ChannelGrid`;
    /// 5. build `NetworkTopology` + `lower_capacities` +
    ///    `contact_plan` + demands (P1 — the FROZEN
    ///    direction-vs-kind, registration, and self-store rules fire
    ///    here);
    /// 6. instantiate the policy from [`RoutingPolicyKind`]
    ///    (closed-enum match, no wildcard) and march
    ///    `NetworkFlowSim::run` (P2);
    /// 7. assemble the response (`times_s = start + i * dt` as the
    ///    PRODUCT; `pass_count` = RAW window count per edge).
    ///
    /// # Errors
    ///
    /// Contact/crosslink-engine errors, grid-contract violations,
    /// channel-lowering errors, topology/demand validation errors, and
    /// march/policy errors all propagate loudly.
    pub fn simulate(
        request: Validated<CommsNetworkSimulationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<CommsNetworkSimulationResponse> {
        run_observed("comms.network.multihop.simulate", || {
            // (1) Destructure the validated request; derive the shared
            //     sim grid scalars (the single-home grid-snap counter,
            //     never re-derived).
            let CommsNetworkSimulationRequest {
                nodes,
                edges,
                demands,
                policy,
                sim_step_s,
                overhead_efficiency,
            } = request.into_inner();
            let reference = edges.first().ok_or_else(|| {
                LeibnizError::runtime(
                    "comms network multihop simulation: a request with no edge escaped \
                     validation",
                )
            })?;
            let ((start, end), source_step_s) = edge_grid_scalars(&reference.contact);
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

            // (2)-(4) Per edge: contact/crosslink engine, grid check,
            //     schedule gate windows, and the channel lowering.
            let mut channels = Vec::with_capacity(edges.len());
            let mut edge_windows = Vec::with_capacity(edges.len());
            for (index, edge) in edges.into_iter().enumerate() {
                let prepared = prepare_edge(edge, scalars, index, ctx)?;
                channels.push(prepared.channel);
                edge_windows.push(prepared.windows);
            }

            // (5) The P1 build: validated topology (direction-vs-kind,
            //     registration, series shapes), the lowered per-step
            //     capacity grid, the scheduled contact plan, and the
            //     validated demands.
            let mut node_specs = Vec::with_capacity(nodes.len());
            for (i, node) in nodes.into_iter().enumerate() {
                let id = NodeId::new(node.id).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].id must build a valid \
                         node id: {err}"
                    ))
                })?;
                let mut buffers = BTreeMap::new();
                for (j, (destination, spec)) in node.buffers.into_iter().enumerate() {
                    let destination = NodeId::new(destination).map_err(|err| {
                        LeibnizError::validation(format!(
                            "network multihop simulation nodes[{i}].buffers[{j}] \
                             destination must build a valid node id: {err}"
                        ))
                    })?;
                    buffers.insert(destination, spec);
                }
                node_specs.push(NetworkNodeSpec {
                    id,
                    kind: node.kind,
                    buffers,
                });
            }
            let topology = NetworkTopology::new(node_specs, channels)?;
            let capacities = lower_capacities(&topology, dt)?;
            let contacts = contact_plan(&topology, &capacities)?;
            let mut traffic = Vec::with_capacity(demands.len());
            for (i, demand) in demands.into_iter().enumerate() {
                let origin = NodeId::new(demand.origin).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation demands[{i}].origin must build a \
                         valid node id: {err}"
                    ))
                })?;
                let destination = NodeId::new(demand.destination).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation demands[{i}].destination must build \
                         a valid node id: {err}"
                    ))
                })?;
                traffic.push(TrafficDemand {
                    origin,
                    destination,
                    generation: demand.generation,
                });
            }
            topology.validate_demands(&traffic)?;

            // (6) The routing policy (closed-enum match — no wildcard,
            //     the registry idiom) and ONE netflow march.
            let mut routing: Box<dyn RoutingPolicy> = match policy {
                RoutingPolicyKind::Greedy => Box::new(GreedyPolicy::new()),
                RoutingPolicyKind::MinCostMaxFlow => Box::new(MinCostMaxFlowPolicy::new()),
                RoutingPolicyKind::ContactGraphRouting => {
                    Box::new(ContactGraphRoutingPolicy::new())
                }
            };
            let output = NetworkFlowSim::run(
                &NetworkFlowInput {
                    topology: &topology,
                    capacities: &capacities,
                    contacts: &contacts,
                    demands: &traffic,
                    step_s: dt,
                },
                routing.as_mut(),
            )?;

            // (7) Response assembly. Defensive: the march output must
            //     stay parallel to the topology's edges and the shared
            //     grid (the march guarantees it; the zips below must
            //     never truncate silently).
            let NetworkFlowOutput {
                buffer_series,
                edge_series,
                latency,
                dropped_bits_by_destination,
                totals,
            } = output;
            if edge_series.len() != topology.edges.len() {
                return Err(LeibnizError::runtime(format!(
                    "comms network multihop simulation: the march returned {} edge \
                     series for {} topology edges; the march edge contract was violated",
                    edge_series.len(),
                    topology.edges.len()
                )));
            }
            for (e, series) in edge_series.iter().enumerate() {
                if series.transferred_bits_step.len() != n {
                    return Err(LeibnizError::runtime(format!(
                        "comms network multihop simulation: edge {e} transferred series \
                         length {} differs from the shared grid sample count {n}; the \
                         march grid contract was violated",
                        series.transferred_bits_step.len()
                    )));
                }
            }
            for series in &buffer_series {
                if series.fill_bits.len() != n {
                    return Err(LeibnizError::runtime(format!(
                        "comms network multihop simulation: buffer series ({}, {}) \
                         length {} differs from the shared grid sample count {n}; the \
                         march grid contract was violated",
                        series.node,
                        series.destination,
                        series.fill_bits.len()
                    )));
                }
            }

            // The channels come back OUT of the topology for the
            // reports (identity, capacity, and gate columns), zipped
            // with the RAW windows and the marched transfer series.
            let NetworkTopology {
                edges: channels, ..
            } = topology;
            let reports = channels
                .into_iter()
                .zip(edge_windows)
                .zip(edge_series)
                .map(|((channel, windows), series)| {
                    let pass_count = windows.len();
                    NetworkEdgeReport {
                        from: channel.from,
                        to: channel.to,
                        direction: channel.direction,
                        windows,
                        rate_bps: channel.rate_bps,
                        closed: channel.closed,
                        transferred_bits_step: series.transferred_bits_step,
                        pass_count,
                    }
                })
                .collect();

            // Shared grid times: start + i * dt as the PRODUCT (the
            // frozen grid rule — never repeated addition).
            let times_s = (0..n).map(|i| start + i as f64 * dt).collect();

            Ok(CommsNetworkSimulationResponse {
                times_s,
                edges: reports,
                buffer_series,
                latency,
                summary: CommsNetworkSimulationSummary {
                    dropped_bits_by_destination,
                    generated_bits: totals.generated_bits,
                    delivered_bits: totals.delivered_bits,
                    dropped_bits: totals.dropped_bits,
                    in_transit_end_bits: totals.in_transit_end_bits,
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
            network::{
                link::{LinkEnd, LinkSpec},
                node::BufferCapacity,
                terminal::GroundTerminalSpec,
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
    // Validation fixtures (no Context/SPICE — the engines never run):
    // the sim.rs flyby idiom for the ground edge and the isl.rs
    // circular-pair idiom for the crosslink edge, BOTH on the one
    // shared (0, 1200) s / 60 s grid.
    // -----------------------------------------------------------------

    const SPAN: (f64, f64) = (0.0, 1200.0);
    const STEP_S: f64 = 60.0;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const R_ORBIT_KM: f64 = 7000.0;

    fn gaussian(peak_gain_dbi: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: 0.02,
        }
    }

    fn earth_frame() -> Frame {
        Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        }
    }

    fn metadata(n_knots: usize) -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: n_knots,
            rejected_steps: 0,
        }
    }

    /// Earth-centered J2000 straight-line flyby covering the span (the
    /// N1 sim.rs fixture idiom).
    fn flyby_trajectory() -> Trajectory {
        let times: Vec<f64> = (0..=21).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&[7378.137, -3000.0 + 5.0 * t, 0.0, 0.0, 5.0, 0.0]);
        }
        let meta = metadata(times.len());
        Trajectory::new(
            times,
            states,
            6,
            earth_frame(),
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .expect("fixture trajectory should build")
    }

    /// Coplanar circular kinematic trajectory at [`R_ORBIT_KM`]
    /// (validation only reads the time bounds, frame, and units).
    fn circular_trajectory(n_rad_s: f64, delta0_rad: f64) -> Trajectory {
        let times: Vec<f64> = (0..=21).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            let theta = delta0_rad + n_rad_s * t;
            let (s, c) = theta.sin_cos();
            let v = R_ORBIT_KM * n_rad_s;
            states.extend_from_slice(&[R_ORBIT_KM * c, R_ORBIT_KM * s, 0.0, -v * s, v * c, 0.0]);
        }
        let meta = metadata(times.len());
        Trajectory::new(
            times,
            states,
            6,
            earth_frame(),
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

    /// One ground contact request in the given direction over the
    /// shared fixture span/step (direction-resolved chain names).
    fn ground_contact(direction: LinkDirection) -> ContactRequest {
        let (transmitter, receiver) = match direction {
            LinkDirection::Downlink => ("sc-tx", "gs-rx"),
            LinkDirection::Uplink => ("gs-tx", "sc-rx"),
            LinkDirection::Crosslink => unreachable!("ground fixture has no crosslink"),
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

    /// One crosslink contact request between the circular fixture pair
    /// over the shared span/step.
    fn crosslink_contact() -> CrosslinkContactRequest {
        CrosslinkContactRequest {
            link: LinkSpec {
                tx: LinkEnd::SpacecraftAntenna {
                    trajectory: circular_trajectory(1.0e-3, 0.0),
                    comms: spacecraft_subsystem(),
                },
                transmitter: "sc-tx".to_string(),
                rx: LinkEnd::SpacecraftAntenna {
                    trajectory: circular_trajectory(2.0e-3, 0.4),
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
            time_span: SPAN,
            sample_step_s: STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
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

    fn node(id: &str, kind: NodeKind, buffers: Vec<(&str, BufferSpec)>) -> NetworkNodeRequest {
        NetworkNodeRequest {
            id: id.to_string(),
            kind,
            buffers: buffers
                .into_iter()
                .map(|(destination, spec)| (destination.to_string(), spec))
                .collect(),
        }
    }

    /// ISL edge sc-a to sc-b (crosslink hard-set).
    fn isl_edge() -> NetworkEdgeRequest {
        NetworkEdgeRequest {
            from: "sc-a".to_string(),
            to: "sc-b".to_string(),
            contact: NetworkEdgeContactRequest::Crosslink(crosslink_contact()),
            schedule: None,
        }
    }

    /// Ground downlink edge sc-b to gs (direction READ from the
    /// embedded contact).
    fn downlink_edge() -> NetworkEdgeRequest {
        NetworkEdgeRequest {
            from: "sc-b".to_string(),
            to: "gs".to_string(),
            contact: NetworkEdgeContactRequest::Ground(ground_contact(LinkDirection::Downlink)),
            schedule: None,
        }
    }

    /// Ground uplink edge gs to sc-b.
    fn uplink_edge() -> NetworkEdgeRequest {
        NetworkEdgeRequest {
            from: "gs".to_string(),
            to: "sc-b".to_string(),
            contact: NetworkEdgeContactRequest::Ground(ground_contact(LinkDirection::Uplink)),
            schedule: None,
        }
    }

    fn demand(origin: &str, destination: &str) -> NetworkDemandRequest {
        NetworkDemandRequest {
            origin: origin.to_string(),
            destination: destination.to_string(),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        }
    }

    /// The 3-node line fixture: sc-a -ISL-> sc-b -downlink-> gs with a
    /// single sc-a to gs demand.
    fn base_request() -> CommsNetworkSimulationRequest {
        CommsNetworkSimulationRequest {
            nodes: vec![
                node(
                    "sc-a",
                    NodeKind::Spacecraft,
                    vec![("gs", finite_buffer(1 << 30, 0))],
                ),
                node(
                    "sc-b",
                    NodeKind::Spacecraft,
                    vec![("gs", finite_buffer(1 << 30, 0))],
                ),
                node(
                    "gs",
                    NodeKind::GroundStation,
                    vec![("gs", infinite_buffer(0))],
                ),
            ],
            edges: vec![isl_edge(), downlink_edge()],
            demands: vec![demand("sc-a", "gs")],
            policy: RoutingPolicyKind::Greedy,
            sim_step_s: None,
            overhead_efficiency: 1.0,
        }
    }

    fn expect_rejects(request: CommsNetworkSimulationRequest, needles: &[&str]) {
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
        // The mixed crosslink + ground line under every policy kind
        // (the policy never affects request validity).
        for policy in [
            RoutingPolicyKind::Greedy,
            RoutingPolicyKind::MinCostMaxFlow,
            RoutingPolicyKind::ContactGraphRouting,
        ] {
            let validated = CommsNetworkSimulationRequest {
                policy,
                ..base_request()
            }
            .validate()
            .expect("line request should validate");
            assert_eq!(validated.inner().edges.len(), 2);
            assert_eq!(validated.inner().policy, policy);
        }

        // An added uplink edge (direction READ from the embedded
        // contact) on the same shared grid.
        let mut request = base_request();
        request.edges.push(uplink_edge());
        request
            .validate()
            .expect("uplink edge on the shared grid should validate");

        // An explicit sim step and an EMPTY schedule are both valid
        // (an empty schedule means the drain gate is never open).
        let mut request = base_request();
        request.edges[0].schedule = Some(Vec::new());
        request.sim_step_s = Some(30.0);
        request
            .validate()
            .expect("explicit step + empty schedule should validate");
    }

    // -----------------------------------------------------------------
    // Validation rejections (each names the field)
    // -----------------------------------------------------------------

    #[test]
    fn at_least_one_demand_required() {
        expect_rejects(
            CommsNetworkSimulationRequest {
                demands: Vec::new(),
                ..base_request()
            },
            &["at least one demand", "demands"],
        );
    }

    #[test]
    fn at_least_one_edge_required() {
        expect_rejects(
            CommsNetworkSimulationRequest {
                edges: Vec::new(),
                ..base_request()
            },
            &["at least one edge", "edges"],
        );
    }

    #[test]
    fn node_rejections_name_index_and_field() {
        // An empty node id.
        let mut request = base_request();
        request.nodes[0].id = String::new();
        expect_rejects(request, &["nodes[0].id", "non-empty"]);

        // An empty buffer destination key.
        let mut request = base_request();
        request.nodes[1].buffers[0].0 = String::new();
        expect_rejects(request, &["nodes[1].buffers[0]", "non-empty"]);

        // A duplicate buffer destination key.
        let mut request = base_request();
        request.nodes[0]
            .buffers
            .push(("gs".to_string(), finite_buffer(1 << 20, 0)));
        expect_rejects(request, &["nodes[0].buffers[1]", "duplicate"]);

        // An invalid hand-built buffer spec (the fields are public, so
        // the constructor's check must be re-run here).
        let mut request = base_request();
        request.nodes[0].buffers[0].1 = BufferSpec {
            capacity: BufferCapacity::FiniteBits(10),
            initial_fill_bits: 20,
        };
        expect_rejects(request, &["nodes[0].buffers[0]", "initial_fill_bits"]);
    }

    #[test]
    fn edge_endpoint_rejections_name_index_and_field() {
        let mut request = base_request();
        request.edges[0].from = String::new();
        expect_rejects(request, &["edges[0].from", "non-empty"]);

        let mut request = base_request();
        request.edges[1].to = String::new();
        expect_rejects(request, &["edges[1].to", "non-empty"]);
    }

    #[test]
    fn embedded_requests_validate_at_their_own_boundaries() {
        // A non-finite closure threshold is a ContactRequest-level
        // rule: its rejection must propagate naming the edge.
        let mut request = base_request();
        if let NetworkEdgeContactRequest::Ground(contact) = &mut request.edges[1].contact {
            contact.closure_threshold_db = f64::NAN;
        } else {
            unreachable!("edges[1] is the ground edge");
        }
        expect_rejects(request, &["edges[1].contact", "closure_threshold_db"]);

        // The same rule at the crosslink boundary.
        let mut request = base_request();
        if let NetworkEdgeContactRequest::Crosslink(crosslink) = &mut request.edges[0].contact {
            crosslink.closure_threshold_db = f64::NAN;
        } else {
            unreachable!("edges[0] is the crosslink edge");
        }
        expect_rejects(request, &["edges[0].contact", "closure_threshold_db"]);
    }

    #[test]
    fn mismatched_grids_rejected() {
        // A different span on the ground edge (still contained in the
        // fixture trajectory, so only the shared-grid rule fires).
        let mut request = base_request();
        if let NetworkEdgeContactRequest::Ground(contact) = &mut request.edges[1].contact {
            contact.link.time_span = (0.0, 600.0);
        } else {
            unreachable!("edges[1] is the ground edge");
        }
        expect_rejects(request, &["edges[1]", "identical time_span", "edges[0]"]);

        // A different sample step.
        let mut request = base_request();
        if let NetworkEdgeContactRequest::Ground(contact) = &mut request.edges[1].contact {
            contact.link.sample_step_s = 30.0;
        } else {
            unreachable!("edges[1] is the ground edge");
        }
        expect_rejects(
            request,
            &["edges[1]", "identical sample_step_s", "edges[0]"],
        );
    }

    #[test]
    fn schedule_rejections_name_edge_and_index() {
        // Non-finite endpoint on the crosslink edge.
        let mut request = base_request();
        request.edges[0].schedule = Some(vec![(0.0, 100.0), (f64::NAN, 200.0)]);
        expect_rejects(request, &["edges[0].schedule[1]", "finite"]);

        // start >= end on the ground edge.
        let mut request = base_request();
        request.edges[1].schedule = Some(vec![(300.0, 300.0)]);
        expect_rejects(request, &["edges[1].schedule[0]", "strictly"]);
    }

    #[test]
    fn demand_rejections_name_index_and_field() {
        let mut request = base_request();
        request.demands[0].origin = String::new();
        expect_rejects(request, &["demands[0].origin", "non-empty"]);

        let mut request = base_request();
        request.demands[0].destination = String::new();
        expect_rejects(request, &["demands[0].destination", "non-empty"]);

        // An invalid generation profile propagates naming the demand.
        let mut request = base_request();
        request.demands[0].generation = DataGenerationProfile::ConstantRate { rate_bps: -1.0 };
        expect_rejects(
            request,
            &["demands[0].generation", "ConstantRate", "rate_bps"],
        );
    }

    #[test]
    fn overhead_efficiency_rejections() {
        for value in [0.0, -0.5, 1.0 + 1e-9, f64::NAN, f64::INFINITY] {
            expect_rejects(
                CommsNetworkSimulationRequest {
                    overhead_efficiency: value,
                    ..base_request()
                },
                &["overhead_efficiency"],
            );
        }
    }

    #[test]
    fn sim_step_rejections() {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            expect_rejects(
                CommsNetworkSimulationRequest {
                    sim_step_s: Some(value),
                    ..base_request()
                },
                &["sim_step_s"],
            );
        }
        // The MAX_DATA_FLOW_SAMPLES cap over the shared span (1200 s at
        // 1 us is 1.2e9 samples).
        expect_rejects(
            CommsNetworkSimulationRequest {
                sim_step_s: Some(1.0e-6),
                ..base_request()
            },
            &["sim_step_s", "MAX_DATA_FLOW_SAMPLES"],
        );
    }
}
