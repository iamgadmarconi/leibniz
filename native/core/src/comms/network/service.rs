//! `CommsNetworkDataFlowService` (N3, APPLICATION layer, core-only —
//! the transport DTO/CLI/PyO3 surface is N4: no serde, no PyO3 here):
//! the multi-hop network data-flow service composing the C2/C5 contact
//! engines + C8 schedule gating + the P1 topology lowering + the P2
//! netflow march behind one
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
//! - FROZEN N4 semantics (this service composes the P1/P2/P3 seams):
//!   per-edge `Duplex` is applied STATICALLY at capacity-lowering time
//!   (`graph::lower_capacities`, with the reverse-pair rule
//!   `graph::validate_duplexes` fired at topology build; the
//!   allocation flows through the single-home
//!   `allocated_transmit_time_s` BEFORE the `bits_per_step` floor —
//!   never a new rounding point). Per-node C7 power gates every
//!   SPACECRAFT transmit edge DYNAMICALLY inside the march
//!   (`power::NetworkPowerInput` into `NetworkFlowSim`; ground Tx is
//!   UNGATED by the frozen convention, the battery starts at the
//!   configured `PowerSubsystem::initial_battery_wh()` (default FULL),
//!   and the solar series is precomputed HERE on the shared grid — the C6
//!   rule (f) generalized: the node trajectory is read from the
//!   LOWEST-INDEX incident edge's node-side embedded request, must be
//!   central-body-centered (`FrameOrigin::CentralBody`), and the
//!   central body is the occulting body). (Tx node x Rx antenna)
//!   contention runs at THIS seam: one `TxRxOpportunity` per (edge,
//!   COMPOSED gate window — the manual `schedule` intersection when
//!   present, else the RAW RF-feasible windows) for every edge whose
//!   Rx node is declared in `contention.receivers` (the FROZEN opt-in
//!   v1 pool — edges toward undeclared receivers bypass the scheduler
//!   unchanged), rates from the C4 contact series (the single-home C8
//!   `window_mean_peak_rates` derivation), priority = the edge's
//!   `priority`, `source_index` = the edge index; the P3
//!   `GreedyTxRxScheduler` places them, then each contended edge's
//!   gate windows are intersected with the contacts placed FOR THAT
//!   EDGE (attributed via `source_index` — parallel same-endpoint
//!   edges never alias) through the single-home `intersect_windows`
//!   (both gates compose; report windows stay RAW).
//! - Relay reconciliation: see the canonical FROZEN statement in the
//!   `graph` module header (ONE composed edge — never a second relay
//!   model).
//! - Errors via `LeibnizError::validation` naming the field, never
//!   silent clamps; fully deterministic — the response is `PartialEq`
//!   so bit-identical replay is asserted with `==`.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    analysis::{
        access::{AccessPass, StateProvider},
        interval::EphemerisInterval,
    },
    comms::{
        contacts::{ContactRequest, ContactResult, ContactService},
        crosslink::{CrosslinkContactRequest, CrosslinkContactResult, CrosslinkContactService},
        intervals::{intersect_windows, schedule_gate_windows},
        link::{budget::LinkDirection, service::sample_count},
        network::{
            channel::{
                ChannelGrid, DirectedChannel, Duplex, channel_from_contact, channel_from_crosslink,
            },
            graph::{
                NetworkNodeSpec, NetworkTopology, TrafficDemand, contact_plan, lower_capacities,
                validate_duplexes,
            },
            link::LinkEnd,
            netflow::{
                DeliveryLatency, NetworkFlowInput, NetworkFlowOutput, NetworkFlowSim,
                NodeDestinationSeries,
            },
            node::{BufferSpec, NodeId, NodeKind},
            power::{NetworkPowerInput, NodePowerModel, NodePowerSeries},
            routing::{
                ContactGraphRoutingPolicy, GreedyPolicy, MinCostMaxFlowPolicy, RoutingPolicy,
            },
            service_common::{
                SharedScalars, check_series_grid, validate_overhead_efficiency,
                validate_schedule_intervals, validate_shared_grid_scalars, validate_sim_step,
            },
        },
        scheduling::{
            batch::window_mean_peak_rates,
            txrx::{
                GreedyTxRxScheduler, RxAntennaCapacity, TxRxOpportunity, TxRxRejectedOpportunity,
                TxRxSchedule, TxRxScheduledContact,
            },
        },
        simulation::profile::DataGenerationProfile,
    },
    dynamics::trajectory::Trajectory,
    environment::frames::FrameOrigin,
    mission::power::{PowerModelFidelity, PowerSubsystem},
    power::energy::validated_solar_input_w,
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
    /// Duplex scheme of this directed edge (SCAFFOLD-FROZEN N4 shape,
    /// owner: P4-network-service-integration; default `Duplex::Fdd` —
    /// the N3-neutral value). `HalfDuplex` follows the FROZEN N4
    /// reading: `downlink_share` is THIS edge's own transmit-time
    /// fraction of the shared step when BOTH directions are closed
    /// (the reverse edge must also declare `HalfDuplex`; the shares'
    /// sum at most 1.0 — `graph::validate_duplexes`).
    pub duplex: Duplex,
    /// Contention processing priority of this edge (SCAFFOLD-FROZEN N4
    /// shape, owner: P4-network-service-integration; higher schedules
    /// first). IGNORED without a request-level `contention` block;
    /// default `0.0`.
    pub priority: f64,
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
    /// Optional C7 power subsystem gating this node's transmit edges
    /// (SCAFFOLD-FROZEN N4 shape, owner:
    /// P4-network-service-integration; the `mission/power.rs` type —
    /// never a new power model). `Spacecraft` nodes ONLY: validation
    /// rejects it on `GroundStation` nodes (ground Tx is UNGATED by the
    /// FROZEN convention). Every Tx edge of a powered node must
    /// resolve a transmit-load entry in `subsystem.loads()` by the
    /// edge's Tx-side transmitter name; the solar series is
    /// precomputed from the node's trajectory read off its
    /// LOWEST-INDEX incident edge (central-body-centered — the C6
    /// rule (f) precedent). `None` means ungated. The configured
    /// `initial_soc` lowers to the march start state (the P7 per-node
    /// initial-SoC upgrade, via the mission single home
    /// `PowerSubsystem::initial_battery_wh()`); the fidelity tier must
    /// be `EnergyBalance` (rule (i1'), loud — never silently ignored):
    /// electrical-tier network power is a DOCUMENTED P7 deferral, the
    /// network march runs the bit-frozen EnergyBalance tier only.
    pub power: Option<PowerSubsystem>,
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

/// One receiving node's antenna capacity in the contention block: the
/// P3 `RxAntennaCapacity` request mirror.
///
/// SCAFFOLD-FROZEN N4 shape (owner: P4-network-service-integration).
#[derive(Debug, Clone)]
pub struct NetworkReceiverRequest {
    /// Receiving node id (must name a registered node).
    pub node: String,
    /// Number of independently steerable antennas
    /// (simultaneous-contact capacity; 1..=`MAX_ANTENNA_COUNT`).
    pub antenna_count: usize,
    /// Pre-contact setup gap, seconds (finite, >= 0).
    pub setup_s: f64,
    /// Post-contact teardown gap, seconds (finite, >= 0).
    pub teardown_s: f64,
}

/// Optional (Tx node x Rx antenna) contention block: when present, one
/// `TxRxOpportunity` per (edge, composed gate window — the manual
/// `schedule` intersection when present, else the RAW RF-feasible
/// windows) is built for every edge whose RECEIVING node is declared
/// below (the FROZEN opt-in v1 pool — edges toward undeclared
/// receivers bypass the scheduler with their gates unchanged, and the
/// Tx-node exclusivity rule applies among contended edges only), the
/// P3 `GreedyTxRxScheduler` places them, and each contended edge's
/// gate windows are intersected with the contacts placed for THAT edge
/// (attributed by edge index — parallel same-endpoint edges never
/// share contacts; both gates compose; report windows stay RAW; a
/// contended edge whose every opportunity is rejected never opens).
///
/// SCAFFOLD-FROZEN N4 shape (owner: P4-network-service-integration).
#[derive(Debug, Clone)]
pub struct NetworkContentionRequest {
    /// Receiving nodes under antenna contention (registered node ids,
    /// at most one entry per node).
    pub receivers: Vec<NetworkReceiverRequest>,
    /// Optional trimming floor, seconds (finite, > 0): blocked
    /// opportunities may be shortened to the free capacity, but never
    /// below this floor. `None` disables trimming.
    pub min_contact_s: Option<f64>,
}

/// Validated-input request for one multi-hop comms network data-flow.
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone)]
pub struct CommsNetworkDataFlowRequest {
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
    /// Optional (Tx node x Rx antenna) contention block
    /// (SCAFFOLD-FROZEN N4 shape, owner:
    /// P4-network-service-integration). `None` means no antenna
    /// contention — the N3-neutral value.
    pub contention: Option<NetworkContentionRequest>,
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
/// [`CommsNetworkDataFlowRequest::validate`]): the endpoint ids build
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
        duplex,
        priority,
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

    // (d3) The optional C8 schedule: the single-home C6 rule (g) (an
    //      EMPTY vec is valid — zero scheduled contact time).
    validate_schedule_intervals(
        schedule.as_deref(),
        &format!("network multihop simulation edges[{index}]"),
    )?;

    // (d4) The N4 per-edge fields: the duplex flag validates its own
    //      share bounds here (`Duplex::validate` — the reverse-pair
    //      rule needs the built topology and fires in
    //      `graph::validate_duplexes` at topology build); the
    //      contention priority must be finite (it feeds the FROZEN
    //      total processing order, where a NaN would poison the
    //      comparator chain).
    duplex.validate().map_err(|err| {
        LeibnizError::validation(format!(
            "network multihop simulation edges[{index}].duplex: {err}"
        ))
    })?;
    if !priority.is_finite() {
        return Err(LeibnizError::validation(format!(
            "network multihop simulation edges[{index}].priority must be finite, \
             got {priority}"
        )));
    }
    Ok(NetworkEdgeRequest {
        from,
        to,
        contact,
        schedule,
        duplex,
        priority,
    })
}

impl Validatable for CommsNetworkDataFlowRequest {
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
    ///   [`sample_count`]) at most [`MAX_DATA_FLOW_SAMPLES`];
    /// - (i) per powered node (the N4 rule, mirroring the C6 rule
    ///   (f)): the [`PowerSubsystem`] re-validates (defense in depth);
    ///   the fidelity tier is [`PowerModelFidelity::EnergyBalance`] —
    ///   electrical-tier network power is a DOCUMENTED P7 deferral
    ///   (the network march runs the bit-frozen EnergyBalance tier
    ///   only), so an `Electrical`-tier subsystem is rejected loudly
    ///   instead of silently ignored (rule (i1')); a configured
    ///   `initial_soc` is ACCEPTED and lowers to the march start state
    ///   through the mission single home
    ///   `PowerSubsystem::initial_battery_wh()` (the P7 per-node
    ///   initial-SoC upgrade — the former until-P7 rejection is
    ///   closed);
    ///   the node kind is `Spacecraft` (ground Tx is UNGATED by the
    ///   FROZEN convention — a power block on a ground node is
    ///   rejected loudly); every Tx edge from the node resolves a
    ///   transmit-load entry in `subsystem.loads()` by the edge's
    ///   Tx-side transmitter name (the error names the transmitter);
    ///   the node has at least one incident edge and the node-side
    ///   trajectory of the LOWEST-INDEX incident edge (ground edge:
    ///   the spacecraft trajectory; crosslink: the tx/rx end by
    ///   endpoint id) is central-body-centered
    ///   (`FrameOrigin::CentralBody` — the solar precompute reads it);
    /// - (j) the optional contention block: at least one receiver;
    ///   every receiver names a registered node, at most once;
    ///   `min_contact_s`, when present, validates through the
    ///   single-home `GreedyTxRxScheduler::with_trimming` rule (finite
    ///   and strictly positive); each receiver validates through the
    ///   P3 [`RxAntennaCapacity`] rules.
    ///
    /// The N4 duplex fields validate per edge inside rule (d) (see
    /// [`validate_edge_request`] rule (d4)); the reverse-pair rule is
    /// `graph::validate_duplexes` at topology build.
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            nodes,
            edges,
            demands,
            policy,
            sim_step_s,
            overhead_efficiency,
            contention,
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
        //     sample_step_s across every embedded request (the
        //     single-home exact-equality rule, checked against
        //     edges[0]).
        let (reference_span, reference_step) = edge_grid_scalars(&edges[0].contact);
        for (i, edge) in edges.iter().enumerate().skip(1) {
            validate_shared_grid_scalars(
                "network multihop simulation",
                "edges[0]",
                &format!("edges[{i}]"),
                (reference_span, reference_step),
                edge_grid_scalars(&edge.contact),
            )?;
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

        // (g) Overhead efficiency: the single-home C6 rule (e).
        validate_overhead_efficiency("network multihop simulation", overhead_efficiency)?;

        // (h) Explicit march step: the single-home C6 rule (d) with
        //     the MAX_DATA_FLOW_SAMPLES cap over the shared span.
        validate_sim_step(
            "network multihop simulation",
            sim_step_s,
            Some(reference_span),
        )?;

        // (i) Per-node power rules (the N4 rule, mirroring the C6 rule
        //     (f)): subsystem re-validation, Spacecraft-only, Tx-edge
        //     transmit-load resolution, and the central-body-centered
        //     node trajectory read off the lowest-index incident edge.
        for (i, node) in nodes.iter().enumerate() {
            let Some(subsystem) = &node.power else {
                continue;
            };
            // (i1) The subsystem re-validates (defense in depth — the
            //      request fields are public).
            subsystem.validate().map_err(|err| {
                LeibnizError::validation(format!(
                    "network multihop simulation nodes[{i}].power: {err}"
                ))
            })?;
            // (i1') Electrical-tier network power is a DOCUMENTED P7
            //       deferral (a planner decision, not a pending
            //       upgrade), policed loudly at this boundary — never
            //       silently ignored (exhaustive match on the closed
            //       convention-5 enum — no wildcard arm). A configured
            //       `initial_soc` is ACCEPTED since P7: it lowers to
            //       the march start state via the mission single home
            //       `PowerSubsystem::initial_battery_wh()` (see
            //       `build_power_input`).
            match subsystem.fidelity() {
                PowerModelFidelity::EnergyBalance => {}
                PowerModelFidelity::Electrical => {
                    return Err(LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].power carries fidelity \
                         PowerModelFidelity::Electrical, but the network march runs \
                         the bit-frozen EnergyBalance tier only — electrical-tier \
                         network power is a documented P7 deferral, and running the \
                         energy-balance math would silently discard the configured \
                         ElectricalPowerSpec; select PowerModelFidelity::EnergyBalance \
                         explicitly (with_fidelity) for node '{}'",
                        node.id
                    )));
                }
            }
            // (i2) Spacecraft nodes ONLY: ground Tx is UNGATED by the
            //      FROZEN convention, so a ground power block would be
            //      silently meaningless — reject it loudly instead.
            if node.kind != NodeKind::Spacecraft {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation nodes[{i}].power is supported on \
                     Spacecraft nodes only (ground Tx is ungated by the frozen \
                     convention), got kind {:?} for node '{}'",
                    node.kind, node.id
                )));
            }
            // (i3)+(i4) The ONE power-binding resolver: every Tx edge
            //      resolves a transmit-load entry by its Tx-side
            //      transmitter name (the C6 rule (f4) generalized per
            //      edge), and the node trajectory feeding the solar
            //      precompute is read from the LOWEST-INDEX incident
            //      edge's node-side embedded request (the C6 rule (f)
            //      precedent — the central body is the occulting body).
            let binding = resolve_power_binding(
                node.id.as_str(),
                subsystem,
                &edges,
                &|e, transmitter| {
                    LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].power loads carry no \
                         transmit load entry for transmitter '{transmitter}' \
                         (edges[{e}] transmits from node '{}'): the mission/power.rs \
                         LoadSpec must key it",
                        node.id
                    ))
                },
                &|| {
                    LeibnizError::validation(format!(
                        "network multihop simulation nodes[{i}].power needs at least one \
                         incident edge on node '{}' (the node trajectory for the solar \
                         precompute is read from the lowest-index incident edge's \
                         embedded request)",
                        node.id
                    ))
                },
            )?;
            let (e, edge) = binding.trajectory_edge;
            let trajectory = node_side_trajectory(edge, node.id.as_str(), e)?;
            let origin = &trajectory.frame().origin;
            if !matches!(origin, FrameOrigin::CentralBody(_)) {
                return Err(LeibnizError::validation(format!(
                    "network multihop simulation nodes[{i}].power needs a \
                     central-body-centered node trajectory \
                     (FrameOrigin::CentralBody) on edges[{e}], got frame origin \
                     {origin:?}"
                )));
            }
        }

        // (j) The optional contention block, in check order: (j1) at
        //     least one receiver; (j2) registration + uniqueness per
        //     receiver; (j3) the trimming floor (through the
        //     single-home with_trimming rule); (j4) the P3 capacity
        //     rules per receiver.
        if let Some(contention) = &contention {
            // (j1) An empty contention block gates nothing.
            if contention.receivers.is_empty() {
                return Err(LeibnizError::validation(
                    "network multihop simulation contention.receivers must carry at \
                     least one receiver (an empty contention block gates nothing — \
                     omit the block instead)",
                ));
            }
            // (j2) Every receiver names a registered node, at most
            //      once.
            let registered: BTreeSet<&str> = nodes.iter().map(|node| node.id.as_str()).collect();
            let mut seen: BTreeSet<&str> = BTreeSet::new();
            for (r, receiver) in contention.receivers.iter().enumerate() {
                if !registered.contains(receiver.node.as_str()) {
                    return Err(LeibnizError::validation(format!(
                        "network multihop simulation contention.receivers[{r}].node \
                         '{}' must name a registered node",
                        receiver.node
                    )));
                }
                if !seen.insert(receiver.node.as_str()) {
                    return Err(LeibnizError::validation(format!(
                        "network multihop simulation contention.receivers[{r}].node \
                         '{}' is a duplicate receiver entry (at most one per node)",
                        receiver.node
                    )));
                }
            }
            // (j3) The trimming floor: finite and strictly positive —
            //      THE with_trimming rule, never re-derived.
            if let Some(min_contact_s) = contention.min_contact_s {
                GreedyTxRxScheduler::with_trimming(min_contact_s).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation contention.min_contact_s: {err}"
                    ))
                })?;
            }
            // (j4) The P3 capacity rules (antenna count within the
            //      single-home resource cap, finite non-negative
            //      setup/teardown gaps).
            for (r, receiver) in contention.receivers.iter().enumerate() {
                rx_antenna_capacity(receiver).validate().map_err(|err| {
                    LeibnizError::validation(format!(
                        "network multihop simulation contention.receivers[{r}]: {err}"
                    ))
                })?;
            }
        }

        Ok(Validated::new(Self {
            nodes,
            edges,
            demands,
            policy,
            sim_step_s,
            overhead_efficiency,
            contention,
        }))
    }
}

/// Per-edge report of one network data-flow run: identity, RAW windows,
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
    pub windows: Vec<AccessPass>,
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
    /// Duplex scheme echo of the request edge (SCAFFOLD-FROZEN N4
    /// shape, owner: P4-network-service-integration).
    pub duplex: Duplex,
}

/// Per-powered-node power report: the P2 `NodePowerSeries` telemetry
/// plus the summary scalars.
///
/// SCAFFOLD-FROZEN N4 shape (owner: P4-network-service-integration).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkNodePowerReport {
    /// The powered node (id echo).
    pub node: NodeId,
    /// Battery energy at each sim sample, Wh (state-at-sample; starts
    /// at the spec-driven `PowerSubsystem::initial_battery_wh()`,
    /// default FULL).
    pub battery_wh: Vec<f64>,
    /// Actual total load drawn during each step, W.
    pub total_load_w: Vec<f64>,
    /// Per-step transmit-suppression flag (gate OFF with a non-zero
    /// would-be transmit load and forwardable bits).
    pub transmit_suppressed: Vec<bool>,
    /// Minimum battery energy over the series, Wh.
    pub min_battery_wh: f64,
    /// Number of steps with `transmit_suppressed[i] == true`.
    pub transmit_suppressed_steps: usize,
}

/// The contention schedule report: the P3 txrx schedule (scheduled and
/// rejected contacts) plus the strategy id.
///
/// SCAFFOLD-FROZEN N4 shape (owner: P4-network-service-integration).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkScheduleReport {
    /// Scheduled Tx-to-Rx contacts, in the frozen processing order.
    pub contacts: Vec<TxRxScheduledContact>,
    /// Rejected opportunities with reasons, same order.
    pub rejected: Vec<TxRxRejectedOpportunity>,
    /// Stable scheduler strategy id (`"greedy-txrx-v1"` —
    /// deterministic-replay provenance).
    pub strategy_id: String,
}

/// Scalar summary of one network data-flow run: per-destination dropped
/// bits plus the EXACT conservation totals (the per-destination
/// delivered/latency totals are the response's `latency` rows — the
/// P2 [`DeliveryLatency`] type re-used, never duplicated here).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CommsNetworkDataFlowSummary {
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

/// Full response of one multi-hop network data-flow run (`PartialEq` —
/// the bit-identical replay invariant is asserted with `==`).
///
/// SCAFFOLD-FROZEN N3 shape (owner:
/// P6-network-service-and-cross-policy-tests).
#[derive(Debug, Clone, PartialEq)]
pub struct CommsNetworkDataFlowResponse {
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
    /// Per-powered-node power reports (SCAFFOLD-FROZEN N4 shape,
    /// owner: P4-network-service-integration); EMPTY when no node
    /// carries a power block.
    pub power: Vec<NetworkNodePowerReport>,
    /// The contention schedule report (SCAFFOLD-FROZEN N4 shape,
    /// owner: P4-network-service-integration); `None` when the request
    /// carries no contention block.
    pub schedule: Option<NetworkScheduleReport>,
    /// Scalar summary (per-destination drops + the EXACT conservation
    /// totals).
    pub summary: CommsNetworkDataFlowSummary,
}

/// Per-edge data prepared BEFORE the contention pass and the topology
/// build: the RAW response windows (report windows; `pass_count` counts
/// them), the composed gate windows so far (manual C8 schedule only —
/// the N4 contention pass intersects further), the generic
/// `(t_et_s, rate_bps)` sample view the contention pass reduces
/// opportunity rates from, and the live engine result (the channel
/// lowering is DEFERRED until the final gate is known — with no
/// contention the lowering inputs are identical to N3, bit-for-bit).
struct PreparedEdge {
    /// Transmitting node.
    from: NodeId,
    /// Receiving node.
    to: NodeId,
    /// RAW contact/crosslink windows (no gate ever rewrites them).
    windows: Vec<AccessPass>,
    /// Gate windows composed so far: `None` = the RAW windows (the
    /// schedule-free path, bit-identical), `Some` = the manual C8
    /// schedule intersection (and, after the contention pass, the
    /// scheduled-contact intersection on top).
    gate_windows: Option<Vec<AccessPass>>,
    /// The generic `(t_et_s, rate_bps)` sample view of the engine
    /// series (the FROZEN C8 per-sample rule: the C4 modem achieved
    /// rate when present, else the fallback) — the contention pass
    /// reduces per-gate-window opportunity rates from it through the
    /// single-home `window_mean_peak_rates`.
    samples: Vec<(f64, f64)>,
    /// The FROZEN modem-absent fallback rate (`link.bit_rate_bps`) —
    /// the reduction's defensive empty-series fallback.
    fallback_rate_bps: f64,
    /// The live engine result + lowering scalars (consumed by
    /// [`lower_prepared`] once the final gate is composed).
    engine: PreparedEngine,
}

/// The engine result one prepared edge lowers from (kept alive past the
/// contention pass; capacity comes ONLY from these engines' C1-C5
/// chains — the FROZEN modem-absent fallback rate lives ONCE on
/// [`PreparedEdge::fallback_rate_bps`], never duplicated here).
enum PreparedEngine {
    /// C2 ground contact result (direction READ from the request).
    Ground {
        result: ContactResult,
        direction: LinkDirection,
    },
    /// C5 crosslink result (direction hard-set `Crosslink` by the
    /// lowering).
    Crosslink { result: CrosslinkContactResult },
}

/// The Tx-side transmitter name of one edge (the N4 power rule (i3)
/// lookup key): a Ground edge transmits through `link.transmitter`
/// (spacecraft transmitter on a downlink, ground transmitter on an
/// uplink — a powered node is a spacecraft, so a resolved lookup is
/// always the spacecraft chain), a Crosslink edge through the C5
/// `link.transmitter` tx-end chain.
fn edge_transmitter_name(contact: &NetworkEdgeContactRequest) -> &str {
    match contact {
        NetworkEdgeContactRequest::Ground(request) => &request.link.transmitter,
        NetworkEdgeContactRequest::Crosslink(request) => &request.link.transmitter,
    }
}

/// One powered node's resolved bindings (the output of
/// [`resolve_power_binding`]): the per-Tx-edge transmit loads plus the
/// LOWEST-INDEX incident edge the node trajectory is read from.
struct PowerBinding<'a> {
    /// Per-Tx-edge transmit loads `(edge_index, load_w)`, resolved by
    /// the edges' Tx-side transmitter names (rule (i3)).
    edge_transmit_loads_w: Vec<(usize, f64)>,
    /// The lowest-index incident `(edge_index, edge)` pair — the
    /// node-side trajectory source (rule (i4)).
    trajectory_edge: (usize, &'a NetworkEdgeRequest),
}

/// THE power-binding resolver (the ONE rule shared by validation rule
/// (i) and the powered-node plan capture — formerly two copies): per
/// powered node, every Tx edge (`edge.from == node_id`) resolves its
/// transmit load in `subsystem.loads()` by the edge's Tx-side
/// transmitter name (rule (i3)), and the node trajectory source is the
/// LOWEST-INDEX incident edge (rule (i4) — [`node_side_trajectory`]
/// reads the node-side end off it). The two callers supply their own
/// error builders: loud `validation` text at the request boundary,
/// defensive `runtime` text at capture time (after validation already
/// proved the lookups resolve).
fn resolve_power_binding<'a>(
    node_id: &str,
    subsystem: &PowerSubsystem,
    edges: &'a [NetworkEdgeRequest],
    missing_load: &dyn Fn(usize, &str) -> LeibnizError,
    no_incident_edge: &dyn Fn() -> LeibnizError,
) -> LeibnizResult<PowerBinding<'a>> {
    // Rule (i3): every Tx edge's transmit load by the Tx-side
    // transmitter name.
    let mut edge_transmit_loads_w = Vec::new();
    for (e, edge) in edges.iter().enumerate() {
        if edge.from != node_id {
            continue;
        }
        let transmitter = edge_transmitter_name(&edge.contact);
        let load_w = subsystem
            .loads()
            .transmit_load_w(transmitter)
            .ok_or_else(|| missing_load(e, transmitter))?;
        edge_transmit_loads_w.push((e, load_w));
    }
    // Rule (i4): the LOWEST-INDEX incident edge carries the node-side
    // trajectory the solar precompute reads.
    let trajectory_edge = edges
        .iter()
        .enumerate()
        .find(|(_, edge)| edge.from == node_id || edge.to == node_id)
        .ok_or_else(no_incident_edge)?;
    Ok(PowerBinding {
        edge_transmit_loads_w,
        trajectory_edge,
    })
}

/// The node-side trajectory of one edge incident to `node_id` (the N4
/// power rule (i4) / solar-precompute read; `index` names the edge in
/// rejections): a Ground edge carries exactly one trajectory — the
/// spacecraft side, which IS the powered node's side (power attaches to
/// Spacecraft nodes only); a Crosslink edge resolves the tx/rx end by
/// the endpoint id, and a ground-terminal end there is rejected loudly
/// (no trajectory to read states from).
fn node_side_trajectory<'a>(
    edge: &'a NetworkEdgeRequest,
    node_id: &str,
    index: usize,
) -> LeibnizResult<&'a Trajectory> {
    match &edge.contact {
        NetworkEdgeContactRequest::Ground(request) => Ok(&request.link.trajectory),
        NetworkEdgeContactRequest::Crosslink(request) => {
            let (end, side) = if edge.from == node_id {
                (&request.link.tx, "tx")
            } else {
                (&request.link.rx, "rx")
            };
            match end {
                LinkEnd::SpacecraftAntenna { trajectory, .. } => Ok(trajectory),
                LinkEnd::GroundTerminal { .. } => Err(LeibnizError::validation(format!(
                    "network multihop simulation edges[{index}] crosslink {side} end \
                     incident to powered node '{node_id}' must be a spacecraft end \
                     (a trajectory to read power states from), got a ground terminal"
                ))),
            }
        }
    }
}

/// The P3 [`RxAntennaCapacity`] of one contention receiver request
/// (the request mirror mapped 1:1; `node` becomes the scheduler's
/// `rx_id`).
fn rx_antenna_capacity(receiver: &NetworkReceiverRequest) -> RxAntennaCapacity {
    RxAntennaCapacity {
        rx_id: receiver.node.clone(),
        antenna_count: receiver.antenna_count,
        setup_s: receiver.setup_s,
        teardown_s: receiver.teardown_s,
    }
}

/// The generic `(t_et_s, rate_bps)` sample view shared by both engine
/// paths (the FROZEN C8 per-sample rule: the C4 modem achieved rate
/// when present, else the fallback) — the contention pass reduces its
/// per-gate-window opportunity rates from this view.
fn rate_sample_view<S>(
    series: &[S],
    sample: impl Fn(&S) -> (f64, Option<f64>),
    fallback_rate_bps: f64,
) -> Vec<(f64, f64)> {
    series
        .iter()
        .map(|entry| {
            let (t_et_s, achieved_info_rate_bps) = sample(entry);
            (t_et_s, achieved_info_rate_bps.unwrap_or(fallback_rate_bps))
        })
        .collect()
}

/// Prepare one edge (steps 2-4a of
/// [`CommsNetworkDataFlowService::simulate`]): run the C2 contact /
/// C5 crosslink engine (capacity ONLY from the C1-C5 chain — never
/// reimplemented), check the grid contract, compose the manual C8
/// schedule gate windows, and extract the generic `(t_et_s, rate_bps)`
/// sample view (the contention pass reduces its per-gate-window
/// opportunity rates from it). The Ground path READS the edge direction from
/// `link.direction`; the crosslink path hard-sets `Crosslink` inside
/// the deferred lowering. `fallback_rate_bps = link.bit_rate_bps` (the
/// raw information bit rate, FER `0.0` — the FROZEN modem-absent
/// rule). The channel lowering itself is [`lower_prepared`], run AFTER
/// the contention gates compose.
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
        // N4 fields read by `simulate` BEFORE the request moves here
        // (duplex threads into the capacity lowering and the report
        // echo; priority feeds the contention pass).
        duplex: _,
        priority: _,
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

    // The FROZEN modem-absent fallback rate, read BEFORE the request
    // moves into its engine (both engine families carry it on
    // `link.bit_rate_bps`).
    let fallback_rate_bps = match &contact {
        NetworkEdgeContactRequest::Ground(request) => request.link.bit_rate_bps,
        NetworkEdgeContactRequest::Crosslink(request) => request.link.bit_rate_bps,
    };

    // (2) The engine (errors propagate loudly — service convention)
    //     plus the per-family pieces: the RAW windows, the generic
    //     sample view, and the live result the deferred lowering
    //     consumes.
    let (windows, samples, engine) = match contact {
        NetworkEdgeContactRequest::Ground(contact) => {
            // The link direction is READ as the edge direction BEFORE
            // the contact moves into the engine.
            let direction = contact.link.direction;
            let result = ContactService::compute(contact, &[], ctx)?;
            let samples = rate_sample_view(
                &result.series,
                |sample| (sample.t_et_s, sample.achieved_info_rate_bps),
                fallback_rate_bps,
            );
            (
                result.windows.clone(),
                samples,
                PreparedEngine::Ground { result, direction },
            )
        }
        NetworkEdgeContactRequest::Crosslink(crosslink) => {
            // The C5 crosslink engine — capacity, closure, and
            // Earth-limb occlusion NEVER recomputed here.
            let result = CrosslinkContactService::compute(crosslink, ctx)?;
            let samples = rate_sample_view(
                &result.series,
                |sample| (sample.t_et_s, sample.achieved_info_rate_bps),
                fallback_rate_bps,
            );
            (
                result.windows.clone(),
                samples,
                PreparedEngine::Crosslink { result },
            )
        }
    };

    // (3) Defensive grid check (the single-home C6 step-4 contract;
    //     the sample view is 1:1 with the engine series).
    check_series_grid(
        "comms network multihop simulation",
        &format!("edges[{index}]"),
        "contact",
        samples.len(),
        scalars.grid,
    )?;

    // (4a) Manual C8 schedule gate windows: the single-home
    //      `intervals::schedule_gate_windows` (report windows stay
    //      RAW; the N4 contention pass intersects further).
    let gate_windows = schedule_gate_windows(&windows, schedule.as_deref())?;
    Ok(PreparedEdge {
        from,
        to,
        windows,
        gate_windows,
        samples,
        fallback_rate_bps,
        engine,
    })
}

/// Lower one prepared edge into its [`DirectedChannel`] with the FINAL
/// composed gate windows (step 4c of
/// [`CommsNetworkDataFlowService::simulate`]): `None` gate = the RAW
/// windows (the schedule-free path — bit-identical to N3), `Some` = the
/// manual-schedule / contention intersection. Returns the channel plus
/// the RAW report windows.
fn lower_prepared(
    prepared: PreparedEdge,
    scalars: SharedScalars,
) -> LeibnizResult<(DirectedChannel, Vec<AccessPass>)> {
    let PreparedEdge {
        from,
        to,
        windows,
        gate_windows,
        samples: _,
        fallback_rate_bps,
        engine,
    } = prepared;
    let gate: &[AccessPass] = gate_windows.as_deref().unwrap_or(&windows);
    let channel = match &engine {
        PreparedEngine::Ground { result, direction } => channel_from_contact(
            result,
            gate,
            scalars.grid,
            scalars.overhead_efficiency,
            fallback_rate_bps,
            from,
            to,
            *direction,
        )?,
        PreparedEngine::Crosslink { result } => channel_from_crosslink(
            result,
            gate,
            scalars.grid,
            scalars.overhead_efficiency,
            fallback_rate_bps,
            from,
            to,
        )?,
    };
    Ok((channel, windows))
}

/// The precomputed plan of one POWERED node, captured from the request
/// BEFORE the edge requests move into the contact engines (the
/// request-validation rules (i1)-(i4) guarantee every lookup below
/// resolves; failures at capture time are defensive `runtime` errors).
struct PoweredNodePlan {
    /// The powered node.
    node: NodeId,
    /// The node's C7 power subsystem (solar array, battery, loads).
    subsystem: PowerSubsystem,
    /// The node-side trajectory of the LOWEST-INDEX incident edge
    /// (central-body-centered by rule (i4)) — the solar-precompute
    /// state source.
    trajectory: Trajectory,
    /// Per-Tx-edge transmit loads `(edge_index, load_w)` resolved by
    /// the edges' Tx-side transmitter names (rule (i3)).
    edge_transmit_loads_w: Vec<(usize, f64)>,
}

/// Capture the powered-node plans from the validated request (step 1b
/// of [`CommsNetworkDataFlowService::simulate`]) — trajectory and
/// subsystem clones taken BEFORE the edge requests move into the
/// engines.
fn powered_node_plans(
    nodes: &[NetworkNodeRequest],
    edges: &[NetworkEdgeRequest],
) -> LeibnizResult<Vec<PoweredNodePlan>> {
    let mut plans = Vec::new();
    for (i, node) in nodes.iter().enumerate() {
        let Some(subsystem) = &node.power else {
            continue;
        };
        let node_id = NodeId::new(node.id.as_str()).map_err(|err| {
            LeibnizError::validation(format!(
                "network multihop simulation nodes[{i}].id must build a valid \
                 node id: {err}"
            ))
        })?;
        // Rules (i3)+(i4) re-resolution through the ONE power-binding
        // resolver (validated already — a miss here is a defensive
        // runtime error, never silent).
        let binding = resolve_power_binding(
            node.id.as_str(),
            subsystem,
            edges,
            &|e, transmitter| {
                LeibnizError::runtime(format!(
                    "comms network multihop simulation: transmitter '{transmitter}' \
                     (edges[{e}], powered node '{}') lost its transmit load entry \
                     after request validation",
                    node.id
                ))
            },
            &|| {
                LeibnizError::runtime(format!(
                    "comms network multihop simulation: powered node '{}' lost its \
                     incident edge after request validation",
                    node.id
                ))
            },
        )?;
        let (e, edge) = binding.trajectory_edge;
        let trajectory = node_side_trajectory(edge, node.id.as_str(), e)?.clone();
        plans.push(PoweredNodePlan {
            node: node_id,
            subsystem: subsystem.clone(),
            trajectory,
            edge_transmit_loads_w: binding.edge_transmit_loads_w,
        });
    }
    Ok(plans)
}

/// Assemble the P2 power input from the powered-node plans (step 5b of
/// [`CommsNetworkDataFlowService::simulate`]) — the C6 step (2c)
/// precedent generalized per node: per plan, hoist the central-body and
/// sun registry lookups ONCE, then walk the shared grid (`t_i = start +
/// i * dt` as the PRODUCT) sampling the spacecraft state through
/// [`StateProvider::state_at`], the sun state through the SPICE-backed
/// `CelestialBody::state_at` relative to the central body, and the shared
/// fallible [`validated_solar_input_w`] boundary with the central body — at
/// the origin of the trajectory frame — as the occulting body (CYLINDRICAL
/// shadow, the frozen v1 eclipse model). Invalid geometry aborts before a
/// series is published or the network battery march begins. `None` when no
/// node is powered (the bit-identical N3 path).
fn build_power_input(
    plans: Vec<PoweredNodePlan>,
    grid: ChannelGrid,
    ctx: Context<'_>,
) -> LeibnizResult<Option<NetworkPowerInput>> {
    if plans.is_empty() {
        return Ok(None);
    }
    let mut models = Vec::with_capacity(plans.len());
    for plan in plans {
        // The occulting body is the central body at the origin of the
        // node trajectory frame (rule (i4) validated CentralBody; a
        // mismatch here is a defensive runtime error).
        let origin = &plan.trajectory.frame().origin;
        let FrameOrigin::CentralBody(central_name) = origin else {
            return Err(LeibnizError::runtime(format!(
                "comms network multihop simulation: powered node '{}' lost its \
                 central-body-centered trajectory after request validation (frame \
                 origin {origin:?})",
                plan.node
            )));
        };
        // Both body lookups hoisted out of the sample loop (the C6
        // step 2c rule).
        let central = ctx.bodies().get_by_key(central_name).ok_or_else(|| {
            LeibnizError::validation(format!(
                "network multihop simulation power evaluation: central body \
                 '{central_name}' of powered node '{}' is not in the body registry",
                plan.node
            ))
        })?;
        let sun = ctx.bodies().get("sun").ok_or_else(|| {
            LeibnizError::validation(format!(
                "network multihop simulation power evaluation needs 'sun' in the \
                 body registry (powered node '{}')",
                plan.node
            ))
        })?;
        let mut solar_series = Vec::with_capacity(grid.sample_count);
        for i in 0..grid.sample_count {
            // Grid time as the PRODUCT (the frozen grid rule).
            let t_i = grid.start_et_s + i as f64 * grid.step_s;
            // Spacecraft state: the Trajectory StateProvider (offsets
            // by the metadata epoch, normalizes axes to J2000); errors
            // propagate loudly.
            let state = StateProvider::state_at(&plan.trajectory, t_i, &ctx)?;
            // Sun state relative to the central body via the SPICE
            // path (spkezr, NAIF ids, abcorr NONE); errors propagate
            // loudly.
            let sun_state = sun.state_at(t_i, central, "J2000", &ctx)?;
            let solar_input_w = validated_solar_input_w(
                plan.subsystem.solar_array(),
                [state[0], state[1], state[2]],
                [state[3], state[4], state[5]],
                [sun_state[0], sun_state[1], sun_state[2]],
                [0.0; 3],
                central.radius_km,
            )
            .map_err(|error| {
                LeibnizError::validation(format!(
                    "comms network powered node '{}' solar-input sample {i} at epoch \
                     {t_i} is invalid: {error}",
                    plan.node
                ))
            })?;
            solar_series.push(solar_input_w);
        }
        models.push(NodePowerModel {
            node: plan.node,
            battery: plan.subsystem.battery().clone(),
            // The P7 per-node initial-SoC upgrade: the march start
            // state comes from the mission single home (`initial_soc *
            // capacity_wh`; the default 1.0 is bit-identical to the
            // frozen pre-P7 start-FULL behavior).
            initial_battery_wh: plan.subsystem.initial_battery_wh(),
            base_load_w: plan.subsystem.loads().base_load_w(),
            edge_transmit_loads_w: plan.edge_transmit_loads_w,
            solar_input_w: solar_series,
        });
    }
    Ok(Some(NetworkPowerInput { nodes: models }))
}

/// Run the (Tx node x Rx antenna) contention pass (step 4b of
/// [`CommsNetworkDataFlowService::simulate`]): build one
/// [`TxRxOpportunity`] per (contended edge, COMPOSED gate window — the
/// manual C8 schedule intersection when present, else the RAW
/// RF-feasible windows; an opportunity must never cover time the
/// edge's own gate excludes, or a blacked-out edge books antenna time
/// it can never use and starves competing edges) — rates reduced over
/// those windows through the single-home
/// `scheduling::batch::window_mean_peak_rates` (the FROZEN C8/C4
/// derivation), tx/rx ids = the edge endpoints, priority = the edge's
/// request priority, `source_index` = the edge index (contact
/// provenance) — schedule them through the P3 [`GreedyTxRxScheduler`],
/// then intersect each contended edge's gate windows with the contacts
/// PLACED FOR THAT EDGE (attributed via `source_index`: parallel edges
/// sharing both endpoints never alias — a rejected opportunity's edge
/// must NOT open under its sibling's contact) through the single-home
/// [`intersect_windows`] (both gates compose; a contended edge with no
/// scheduled contact gets an EMPTY gate — it never opens; report
/// windows stay RAW). Edges whose Rx node is not declared in
/// `contention.receivers` bypass the pass unchanged (the FROZEN opt-in
/// v1 pool).
fn apply_contention(
    contention: &NetworkContentionRequest,
    prepared: &mut [PreparedEdge],
    priorities: &[f64],
) -> LeibnizResult<NetworkScheduleReport> {
    // Receivers into the P3 capacities (validated at the request
    // boundary — rule (j); the scheduler re-validates defensively).
    let receivers: Vec<RxAntennaCapacity> = contention
        .receivers
        .iter()
        .map(rx_antenna_capacity)
        .collect();
    let contended: BTreeSet<&str> = contention
        .receivers
        .iter()
        .map(|receiver| receiver.node.as_str())
        .collect();

    // One opportunity per (contended edge, COMPOSED gate window — the
    // manual C8 schedule already intersected; the scheduler must never
    // book antenna or Tx-chain time over an interval the edge's own
    // gate excludes), in edge order; rates reduced over the SAME
    // windows through the single-home C8/C4 derivation. `source_index`
    // = the edge index, so every placed contact is attributable to the
    // exact edge that submitted the opportunity.
    let mut opportunities = Vec::new();
    for (e, edge) in prepared.iter().enumerate() {
        if !contended.contains(edge.to.as_str()) {
            continue;
        }
        let base: &[AccessPass] = edge.gate_windows.as_deref().unwrap_or(&edge.windows);
        let rates = window_mean_peak_rates(base, &edge.samples, edge.fallback_rate_bps);
        for (window, &(mean_rate_bps, peak_rate_bps)) in base.iter().zip(&rates) {
            // A zero-duration (or inverted) gate window carries no
            // schedulable time: the access engine can emit degenerate
            // `[t, t]` windows, and the P3 scheduler loudly rejects
            // `start >= end` — skip it HERE so one degenerate window
            // never aborts the whole multihop run (it contributes
            // nothing to the schedule or the gate either way).
            opportunities.push(TxRxOpportunity {
                tx_id: edge.from.as_str().to_string(),
                rx_id: edge.to.as_str().to_string(),
                start_et_s: window.start_epoch_et(),
                end_et_s: window.end_epoch_et(),
                mean_rate_bps,
                peak_rate_bps,
                priority: priorities[e],
                source_index: e,
            });
        }
    }

    let scheduler = match contention.min_contact_s {
        Some(min_contact_s) => GreedyTxRxScheduler::with_trimming(min_contact_s)?,
        None => GreedyTxRxScheduler::new(),
    };
    let TxRxSchedule { contacts, rejected } = scheduler.schedule(&opportunities, &receivers)?;

    // Scheduled contact intervals keyed by the ORIGINATING EDGE
    // (`source_index`, echoed by the scheduler): parallel edges sharing
    // both endpoints are distinct contenders — a rejected edge's gate
    // stays SHUT over its sibling's placed contact, so the marched
    // flows respect the scheduler's Tx-chain/antenna no-overlap
    // invariants exactly.
    let mut scheduled: BTreeMap<usize, Vec<AccessPass>> = BTreeMap::new();
    for contact in &contacts {
        scheduled
            .entry(contact.source_index)
            .or_default()
            .push(AccessPass::interval_only(EphemerisInterval::new(
                contact.start_et_s,
                contact.end_et_s,
            )?));
    }
    for (e, edge) in prepared.iter_mut().enumerate() {
        if !contended.contains(edge.to.as_str()) {
            continue;
        }
        let scheduled_windows = scheduled.get(&e).map(Vec::as_slice).unwrap_or(&[]);
        // Both gates compose: the manual C8 schedule intersection (or
        // the RAW windows) intersected again with THIS edge's scheduled
        // contacts — the single-home interval math, never re-derived.
        let base: &[AccessPass] = edge.gate_windows.as_deref().unwrap_or(&edge.windows);
        let composed = intersect_windows(base, scheduled_windows);
        edge.gate_windows = Some(composed);
    }

    Ok(NetworkScheduleReport {
        contacts,
        rejected,
        strategy_id: scheduler.strategy_id().to_string(),
    })
}

/// Application service: per-edge C2/C5 contact search + C8 schedule
/// gating + the N4 contention pass, directed-channel lowering onto the
/// shared grid, P1 topology build with duplex-aware capacities, the
/// per-node solar precompute feeding the P2 power gate, then ONE P2
/// netflow march under the requested routing policy.
pub struct CommsNetworkDataFlowService;

impl CommsNetworkDataFlowService {
    /// Run one multi-hop comms network data-flow, wrapped in
    /// `run_observed("comms.network.multihop.simulate")`
    /// (SCAFFOLD-FROZEN signature, owner:
    /// P6-network-service-and-cross-policy-tests).
    ///
    /// Steps (FROZEN N4 pipeline order — mirror the N1/N2 service
    /// structure; the module header restates the semantics):
    /// 1. derive the ONE shared sim grid (`dt =
    ///    sim_step_s.unwrap_or(source step)`, single-home grid-snap
    ///    `sample_count`, capped by `MAX_DATA_FLOW_SAMPLES`) — rule
    ///    (b) guarantees an edge and rule (e) makes the grid scalars
    ///    identical across edges, so `edges[0]` is the reference;
    ///    read the per-edge duplex/priority flags and capture the
    ///    powered-node plans (subsystem + node-side trajectory clones)
    ///    BEFORE the requests move into the engines;
    /// 2. per edge run `ContactService::compute` /
    ///    `CrosslinkContactService::compute` (capacity ONLY from the
    ///    C1-C5 chain);
    /// 3. compose the manual C8 schedule gate windows via the
    ///    single-home `intersect_windows` (RAW windows on the a-side;
    ///    report windows stay RAW) and extract the generic sample view
    ///    the opportunity rates reduce from;
    /// 4. when `contention` is present, run the P3 txrx pass
    ///    ([`apply_contention`]): opportunities per (contended edge,
    ///    composed gate window) with the edge index as provenance;
    ///    each edge's OWN scheduled contact intervals intersect its
    ///    gate windows (both gates
    ///    compose); THEN lower every edge via `channel_from_contact` /
    ///    `channel_from_crosslink` onto the shared `ChannelGrid` with
    ///    its FINAL gate;
    /// 5. build `NetworkTopology` (the FROZEN direction-vs-kind,
    ///    registration, and self-store rules fire here), run the P1
    ///    duplex checks (`validate_duplexes` — the reverse-pair rule),
    ///    the duplex-aware `lower_capacities`, `contact_plan`, and the
    ///    demand validation; assemble the P2 power input
    ///    ([`build_power_input`]: per powered node the solar series on
    ///    the shared grid — the C6 step 2c precedent) and validate it
    ///    against the topology;
    /// 6. instantiate the policy from [`RoutingPolicyKind`]
    ///    (closed-enum match, no wildcard) and march
    ///    `NetworkFlowSim::run` (P2) with the power input;
    /// 7. assemble the response (`times_s = start + i * dt` as the
    ///    PRODUCT; `pass_count` = RAW window count per edge; per-edge
    ///    duplex echo; the per-powered-node power reports; the
    ///    contention schedule report).
    ///
    /// # Errors
    ///
    /// Contact/crosslink-engine errors, grid-contract violations,
    /// contention-scheduler errors, channel-lowering errors,
    /// topology/demand/duplex/power validation errors, solar-precompute
    /// resolution errors (a central body or sun missing from the body
    /// registry, provider/SPICE state failures), and march/policy
    /// errors all propagate loudly.
    pub fn simulate(
        request: Validated<CommsNetworkDataFlowRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<CommsNetworkDataFlowResponse> {
        run_observed("comms.network.multihop.simulate", || {
            // (1) Destructure the validated request; derive the shared
            //     sim grid scalars (the single-home grid-snap counter,
            //     never re-derived).
            let CommsNetworkDataFlowRequest {
                nodes,
                edges,
                demands,
                policy,
                sim_step_s,
                overhead_efficiency,
                contention,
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
                overhead_efficiency,
            };

            // (1b) N4 pre-reads, taken BEFORE the requests move into
            //      the engines: the per-edge duplex flags (thread into
            //      the duplex-aware capacity lowering and echo into
            //      the reports), the per-edge contention priorities,
            //      and the powered-node plans (subsystem + node-side
            //      trajectory clones + Tx-edge transmit loads).
            let duplexes: Vec<Duplex> = edges.iter().map(|edge| edge.duplex).collect();
            let priorities: Vec<f64> = edges.iter().map(|edge| edge.priority).collect();
            let power_plans = powered_node_plans(&nodes, &edges)?;

            // (2)-(4a) Per edge: contact/crosslink engine, grid check,
            //     manual schedule gate windows, opportunity rates —
            //     the channel lowering is deferred until the
            //     contention gates compose.
            let mut prepared = Vec::with_capacity(edges.len());
            for (index, edge) in edges.into_iter().enumerate() {
                prepared.push(prepare_edge(edge, scalars, index, ctx.clone())?);
            }

            // (4b) The P3 contention pass: txrx opportunities per
            //      (contended edge, composed gate window) -> greedy
            //      schedule -> per-edge gate-window intersection (both
            //      gates compose; contacts attributed by edge index).
            let schedule = match &contention {
                None => None,
                Some(block) => Some(apply_contention(block, &mut prepared, &priorities)?),
            };

            // (4c) Lower every edge with its FINAL composed gate (with
            //      no contention this is the N3 lowering verbatim —
            //      bit-identical inputs).
            let mut channels = Vec::with_capacity(prepared.len());
            let mut edge_windows = Vec::with_capacity(prepared.len());
            for edge in prepared {
                let (channel, windows) = lower_prepared(edge, scalars)?;
                channels.push(channel);
                edge_windows.push(windows);
            }

            // (5) The P1 build: validated topology (direction-vs-kind,
            //     registration, series shapes), the FROZEN N4
            //     reverse-pair duplex rule, the duplex-aware lowered
            //     per-step capacity grid, the scheduled contact plan,
            //     and the validated demands.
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
            // The FROZEN N4 reverse-pair duplex rule (P1): every
            // HalfDuplex edge pairs with a HalfDuplex reverse edge and
            // the shares sum to at most 1.0 — fired at topology build,
            // BEFORE the duplex-aware capacity lowering reads the
            // reverse closure gates.
            validate_duplexes(&topology, &duplexes)?;
            let capacities = lower_capacities(&topology, dt, &duplexes)?;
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

            // (5b) The P2 power input: per powered node the solar
            //      series on the shared grid (the C6 step 2c
            //      precedent) + the model assembly, validated against
            //      the topology (`None` when no node is powered — the
            //      bit-identical N3 path).
            let power_input = build_power_input(power_plans, scalars.grid, ctx)?;
            if let Some(input) = &power_input {
                input.validate(&topology, n)?;
            }

            // (6) The routing policy (closed-enum match — no wildcard,
            //     the registry idiom) and ONE netflow march under the
            //     power gate.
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
                    power: power_input.as_ref(),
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
                power_series,
                totals,
            } = output;
            let expected_power_nodes = power_input
                .as_ref()
                .map(|input| input.nodes.len())
                .unwrap_or(0);
            if power_series.len() != expected_power_nodes {
                return Err(LeibnizError::runtime(format!(
                    "comms network multihop simulation: the march returned {} power \
                     series for {expected_power_nodes} powered nodes; the march power \
                     contract was violated",
                    power_series.len()
                )));
            }
            for series in &power_series {
                if series.battery_wh.len() != n
                    || series.total_load_w.len() != n
                    || series.transmit_suppressed.len() != n
                {
                    return Err(LeibnizError::runtime(format!(
                        "comms network multihop simulation: power series for node '{}' \
                         ({}, {}, {}) differs from the shared grid sample count {n}; \
                         the march grid contract was violated",
                        series.node,
                        series.battery_wh.len(),
                        series.total_load_w.len(),
                        series.transmit_suppressed.len()
                    )));
                }
            }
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
                .zip(duplexes)
                .map(|(((channel, windows), series), duplex)| {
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
                        duplex,
                    }
                })
                .collect();

            // Per-powered-node power reports: the P2 telemetry series
            // plus the summary scalars (min over a non-empty series —
            // the grid has at least one sample; the suppressed-step
            // count over the flags).
            let power = power_series
                .into_iter()
                .map(|series| {
                    let NodePowerSeries {
                        node,
                        battery_wh,
                        total_load_w,
                        transmit_suppressed,
                    } = series;
                    let min_battery_wh = battery_wh.iter().copied().fold(f64::INFINITY, f64::min);
                    let transmit_suppressed_steps =
                        transmit_suppressed.iter().filter(|&&flag| flag).count();
                    NetworkNodePowerReport {
                        node,
                        battery_wh,
                        total_load_w,
                        transmit_suppressed,
                        min_battery_wh,
                        transmit_suppressed_steps,
                    }
                })
                .collect();

            // Shared grid times: start + i * dt as the PRODUCT (the
            // frozen grid rule — never repeated addition).
            let times_s = (0..n).map(|i| start + i as f64 * dt).collect();

            Ok(CommsNetworkDataFlowResponse {
                times_s,
                edges: reports,
                buffer_series,
                latency,
                power,
                schedule,
                summary: CommsNetworkDataFlowSummary {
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
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid");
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
            power: None,
        }
    }

    /// ISL edge sc-a to sc-b (crosslink hard-set).
    fn isl_edge() -> NetworkEdgeRequest {
        NetworkEdgeRequest {
            from: "sc-a".to_string(),
            to: "sc-b".to_string(),
            contact: NetworkEdgeContactRequest::Crosslink(crosslink_contact()),
            schedule: None,
            duplex: Duplex::Fdd,
            priority: 0.0,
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
            duplex: Duplex::Fdd,
            priority: 0.0,
        }
    }

    /// Ground uplink edge gs to sc-b.
    fn uplink_edge() -> NetworkEdgeRequest {
        NetworkEdgeRequest {
            from: "gs".to_string(),
            to: "sc-b".to_string(),
            contact: NetworkEdgeContactRequest::Ground(ground_contact(LinkDirection::Uplink)),
            schedule: None,
            duplex: Duplex::Fdd,
            priority: 0.0,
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
    fn base_request() -> CommsNetworkDataFlowRequest {
        CommsNetworkDataFlowRequest {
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
            contention: None,
        }
    }

    fn expect_rejects(request: CommsNetworkDataFlowRequest, needles: &[&str]) {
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
            let validated = CommsNetworkDataFlowRequest {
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
            CommsNetworkDataFlowRequest {
                demands: Vec::new(),
                ..base_request()
            },
            &["at least one demand", "demands"],
        );
    }

    #[test]
    fn at_least_one_edge_required() {
        expect_rejects(
            CommsNetworkDataFlowRequest {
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
                CommsNetworkDataFlowRequest {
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
                CommsNetworkDataFlowRequest {
                    sim_step_s: Some(value),
                    ..base_request()
                },
                &["sim_step_s"],
            );
        }
        // The MAX_DATA_FLOW_SAMPLES cap over the shared span (1200 s at
        // 1 us is 1.2e9 samples).
        expect_rejects(
            CommsNetworkDataFlowRequest {
                sim_step_s: Some(1.0e-6),
                ..base_request()
            },
            &["sim_step_s", "MAX_DATA_FLOW_SAMPLES"],
        );
    }

    // -----------------------------------------------------------------
    // N4 validation: duplex/priority (rule d4), power (rule i), and
    // contention (rule j)
    // -----------------------------------------------------------------

    use crate::mission::power::{BatterySpec, LoadSpec, SolarArrayPointing, SolarArraySpec};

    /// Sun-tracking power subsystem with unit efficiencies and the
    /// given transmit-load table (base load 1.0 W).
    fn power_subsystem(transmit_loads_w: Vec<(&str, f64)>) -> PowerSubsystem {
        PowerSubsystem::new(
            SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
                .expect("solar array should build"),
            BatterySpec::new(64.0, 0.5, 1.0, 1.0).expect("battery should build"),
            LoadSpec::new(
                1.0,
                transmit_loads_w
                    .into_iter()
                    .map(|(name, load_w)| (name.to_string(), load_w))
                    .collect(),
            )
            .expect("loads should build"),
        )
        .expect("power subsystem should build")
    }

    fn receiver(node: &str, antenna_count: usize) -> NetworkReceiverRequest {
        NetworkReceiverRequest {
            node: node.to_string(),
            antenna_count,
            setup_s: 0.0,
            teardown_s: 0.0,
        }
    }

    #[test]
    fn duplex_rejections_name_edge_and_field() {
        // An out-of-range HalfDuplex share is a Duplex::validate rule
        // surfaced with the edge index (rule d4).
        for share in [-0.25, 1.0 + 1e-9, f64::NAN, f64::INFINITY] {
            let mut request = base_request();
            request.edges[0].duplex = Duplex::HalfDuplex {
                downlink_share: share,
            };
            expect_rejects(request, &["edges[0].duplex", "downlink_share"]);
        }

        // A well-formed HalfDuplex share passes the request boundary:
        // the reverse-pair rule needs the built topology and fires at
        // simulate time (graph::validate_duplexes).
        let mut request = base_request();
        request.edges[0].duplex = Duplex::HalfDuplex {
            downlink_share: 0.5,
        };
        request
            .validate()
            .expect("a valid HalfDuplex share should pass the request boundary");
    }

    #[test]
    fn priority_rejections_name_edge_and_field() {
        for priority in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut request = base_request();
            request.edges[1].priority = priority;
            expect_rejects(request, &["edges[1].priority", "finite"]);
        }

        // Any finite priority is valid (higher schedules first; the
        // value is inert without a contention block).
        let mut request = base_request();
        request.edges[1].priority = -3.5;
        request
            .validate()
            .expect("a finite priority should validate");
    }

    #[test]
    fn power_on_ground_node_rejected() {
        // Ground Tx is UNGATED by the frozen convention: a power block
        // on a GroundStation node is rejected loudly (rule i2), never
        // silently ignored.
        let mut request = base_request();
        request.nodes[2].power = Some(power_subsystem(vec![("gs-tx", 10.0)]));
        expect_rejects(
            request,
            &["nodes[2].power", "Spacecraft nodes only", "ungated"],
        );
    }

    #[test]
    fn power_missing_transmit_load_rejected() {
        // sc-b transmits on edges[1] (the downlink) through 'sc-tx';
        // a loads table keying only another name is rejected naming
        // the transmitter and the edge (rule i3).
        let mut request = base_request();
        request.nodes[1].power = Some(power_subsystem(vec![("other-tx", 10.0)]));
        expect_rejects(
            request,
            &["nodes[1].power", "transmitter 'sc-tx'", "edges[1]"],
        );
    }

    #[test]
    fn power_requires_an_incident_edge() {
        // A powered node with no incident edge has no trajectory to
        // read the solar series from (rule i4).
        let mut request = base_request();
        let mut isolated = node("sc-c", NodeKind::Spacecraft, vec![]);
        isolated.power = Some(power_subsystem(vec![("sc-tx", 10.0)]));
        request.nodes.push(isolated);
        expect_rejects(request, &["nodes[3].power", "incident edge"]);
    }

    #[test]
    fn power_requires_central_body_trajectory() {
        // A sun-origin (non-CentralBody) trajectory pair passes the
        // crosslink boundary (same origin, no occluders) but the
        // powered node's solar precompute needs FrameOrigin::CentralBody
        // (rule i4) — rejected naming the node and the edge.
        fn sun_circular_trajectory(n_rad_s: f64, delta0_rad: f64) -> Trajectory {
            let times: Vec<f64> = (0..=21).map(|i| 60.0 * i as f64).collect();
            let mut states = Vec::with_capacity(times.len() * 6);
            for &t in &times {
                let theta = delta0_rad + n_rad_s * t;
                let (s, c) = theta.sin_cos();
                let v = R_ORBIT_KM * n_rad_s;
                states.extend_from_slice(&[
                    R_ORBIT_KM * c,
                    R_ORBIT_KM * s,
                    0.0,
                    -v * s,
                    v * c,
                    0.0,
                ]);
            }
            let meta = metadata(times.len());
            let frame = Frame {
                origin: FrameOrigin::Sun,
                axes: FrameAxes::Inertial(InertialAxes::J2000),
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

        let mut request = base_request();
        if let NetworkEdgeContactRequest::Crosslink(crosslink) = &mut request.edges[0].contact {
            crosslink.link.tx = LinkEnd::SpacecraftAntenna {
                trajectory: sun_circular_trajectory(1.0e-3, 0.0),
                comms: spacecraft_subsystem(),
            };
            crosslink.link.rx = LinkEnd::SpacecraftAntenna {
                trajectory: sun_circular_trajectory(2.0e-3, 0.4),
                comms: spacecraft_subsystem(),
            };
        } else {
            unreachable!("edges[0] is the crosslink edge");
        }
        request.nodes[0].power = Some(power_subsystem(vec![("sc-tx", 10.0)]));
        expect_rejects(
            request,
            &["nodes[0].power", "central-body-centered", "edges[0]"],
        );
    }

    #[test]
    fn power_on_spacecraft_node_validates() {
        // A well-formed power block on a spacecraft node passes the
        // request boundary: subsystem valid, kind Spacecraft, every Tx
        // edge's transmitter keyed, and the lowest-index incident
        // edge's node-side trajectory central-body-centered.
        let mut request = base_request();
        request.nodes[0].power = Some(power_subsystem(vec![("sc-tx", 10.0)]));
        request
            .validate()
            .expect("a powered spacecraft node should validate");
    }

    #[test]
    fn contention_rejections_name_field() {
        // (j1) An empty receivers list gates nothing — rejected.
        let mut request = base_request();
        request.contention = Some(NetworkContentionRequest {
            receivers: Vec::new(),
            min_contact_s: None,
        });
        expect_rejects(request, &["contention.receivers", "at least one"]);

        // (j2) An unregistered receiver node.
        let mut request = base_request();
        request.contention = Some(NetworkContentionRequest {
            receivers: vec![receiver("nowhere", 1)],
            min_contact_s: None,
        });
        expect_rejects(
            request,
            &["contention.receivers[0].node 'nowhere'", "registered"],
        );

        // (j2) A duplicate receiver entry.
        let mut request = base_request();
        request.contention = Some(NetworkContentionRequest {
            receivers: vec![receiver("gs", 1), receiver("gs", 2)],
            min_contact_s: None,
        });
        expect_rejects(request, &["contention.receivers[1].node 'gs'", "duplicate"]);

        // (j3) The trimming floor (the single-home with_trimming rule).
        for min_contact_s in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut request = base_request();
            request.contention = Some(NetworkContentionRequest {
                receivers: vec![receiver("gs", 1)],
                min_contact_s: Some(min_contact_s),
            });
            expect_rejects(request, &["contention.min_contact_s", "min_contact_s"]);
        }
    }

    #[test]
    fn contention_receiver_capacity_rules_reject_naming_receiver() {
        // (j4) The P3 RxAntennaCapacity rules surface naming the
        // receiver index (an antenna count of zero violates the
        // 1..=MAX_ANTENNA_COUNT resource cap).
        let mut request = base_request();
        request.contention = Some(NetworkContentionRequest {
            receivers: vec![receiver("gs", 0)],
            min_contact_s: None,
        });
        expect_rejects(request, &["contention.receivers[0]", "antenna_count"]);
    }

    #[test]
    fn contention_block_validates() {
        // A well-formed contention block (registered receivers, valid
        // capacities, valid trimming floor) passes the request
        // boundary.
        let mut request = base_request();
        request.edges[0].priority = 2.0;
        request.edges[1].priority = 1.0;
        request.contention = Some(NetworkContentionRequest {
            receivers: vec![receiver("sc-b", 1), receiver("gs", 2)],
            min_contact_s: Some(30.0),
        });
        request
            .validate()
            .expect("a well-formed contention block should validate");
    }

    /// Zero-duration gates are rejected before contention scheduling.
    #[test]
    fn apply_contention_receives_only_validated_gate_intervals() {
        assert!(EphemerisInterval::new(150.0, 150.0).is_err());
        let prepared_edge = PreparedEdge {
            from: NodeId::new("sc-a").expect("node id"),
            to: NodeId::new("gs").expect("node id"),
            windows: vec![AccessPass::interval_only(
                EphemerisInterval::new(0.0, 100.0).unwrap(),
            )],
            gate_windows: None,
            samples: vec![(0.0, 1.0e6), (60.0, 1.0e6)],
            fallback_rate_bps: 1.0e6,
            engine: PreparedEngine::Ground {
                result: ContactResult {
                    windows: Vec::new(),
                    series: Vec::new(),
                },
                direction: LinkDirection::Downlink,
            },
        };
        let contention = NetworkContentionRequest {
            receivers: vec![receiver("gs", 1)],
            min_contact_s: None,
        };
        let mut prepared = vec![prepared_edge];

        let report = apply_contention(&contention, &mut prepared, &[0.0])
            .expect("a validated window should schedule");
        assert_eq!(report.contacts.len(), 1, "only the real window schedules");
        assert_eq!(report.contacts[0].start_et_s, 0.0);
        assert_eq!(report.contacts[0].end_et_s, 100.0);
        assert!(report.rejected.is_empty(), "nothing was rejected");

        // The composed gate covers exactly the scheduled interval.
        let gate = prepared[0]
            .gate_windows
            .as_deref()
            .expect("a contended edge always composes a gate");
        assert_eq!(gate.len(), 1);
        assert_eq!(gate[0].start_epoch_et(), 0.0);
        assert_eq!(gate[0].end_epoch_et(), 100.0);
    }
}
