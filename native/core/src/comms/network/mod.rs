//! Network topology and directed data flow: ground terminals (station +
//! RF chain composition), end-agnostic link ends/specs, bent-pipe relay
//! paths (C5), and the N1 directed-flow layer — nodes with
//! per-destination integer-bit buffers (`node`), directed channels
//! derived from the C1–C4 throughput chain (`channel`), the
//! deterministic 2-node integer-bit flow march (`flow`), and the 2-node
//! network data-flow application service (`sim`).
//!
//! Layering: `node`/`channel`/`flow` are the pure DOMAIN core (no
//! `Context`, no RNG); `sim` is the APPLICATION service composing them
//! with the C2 `ContactService` per present direction — the N1 seam
//! N2 (ISL point-to-point) and N3 (store-and-forward routing over the
//! time-expanded contact graph) extend. The 2-node roles are fixed
//! (`sim::SPACECRAFT_NODE_ID` / `sim::GROUND_NODE_ID`); N2/N3
//! generalize to caller-named nodes.
//!
//! The N2 layer (ISL point-to-point) adds: crosslink channel lowering
//! (`channel::channel_from_crosslink` / `channel::crosslink_columns` —
//! the C5 `CrosslinkContactResult`, whose windows already encode
//! Earth-limb occlusion AND link closure, lowered onto the shared sim
//! grid), the caller-labeled pair flow march (`flow::PairFlowSim` —
//! the N1 march semantics with labeled slots; `flow::TwoNodeFlowSim`
//! becomes a thin bit-identical wrapper), and the 2-spacecraft ISL
//! application service (`isl::IslDataFlowService`, caller-named
//! nodes, slot labels `"a_to_b"` / `"b_to_a"`).
//!
//! The N3 layer (store-and-forward network + routing) generalizes the
//! pair seams to N nodes / M directed edges: the validated
//! [`NetworkTopology`](graph::NetworkTopology) with per-destination
//! integer-bit buffers, its time-expanded lowering
//! ([`EdgeCapacityGrid`](graph::EdgeCapacityGrid) + the scheduled
//! [`Contact`](graph::Contact) plan) through the SAME C1-C5 capacity
//! chain (`graph`), the deterministic one-hop-per-step cohort march
//! with generation-to-delivery latency (`netflow`), the
//! [`RoutingPolicy`](routing::RoutingPolicy) strategy seam with the
//! three v1 policies — greedy monotone-progress forwarding,
//! per-destination min-cost/max-flow over the time-expanded graph, and
//! Contact Graph Routing over the scheduled contact plan (`routing`) —
//! and the multi-hop application service
//! (`service::CommsNetworkDataFlowService`,
//! `"comms.network.multihop.simulate"`). ONE-HOP-PER-STEP rule: bits
//! received during step `i` are forwardable at `i + 1` (matching the
//! max-flow time-expanded arcs `(u, i) -> (v, i + 1)`); bits generated
//! during step `i` ARE forwardable at the origin the same step (the N1
//! pass-through rule). Relay reconciliation: see the canonical FROZEN
//! statement in the `graph` module header.
//!
//! The N4 layer brings `Duplex`, power, and contention to the N-node
//! layer — three seams at three pipeline stages:
//!
//! - DUPLEX is applied STATICALLY at capacity-lowering time
//!   (`graph::lower_capacities` with a `Duplex` slice parallel to the
//!   edges; the reverse-pair rule `graph::validate_duplexes` /
//!   `graph::reverse_edge_index` fires at topology build): the
//!   allocation depends only on the two directions' closure gates,
//!   never on march state, and flows through THE single-home
//!   [`allocated_transmit_time_s`] BEFORE the `bits_per_step` floor —
//!   `bits_per_step` stays the single rounding point. A `HalfDuplex`
//!   edge's `downlink_share` is the DECLARING edge's own transmit-time
//!   fraction of the shared step when BOTH directions are closed;
//!   exactly-one-closed gets the full step; the paired shares sum to
//!   at most `1.0` (slack models guard time).
//! - POWER gates every SPACECRAFT transmit edge DYNAMICALLY inside the
//!   march (`power::NetworkPowerInput` into `netflow::NetworkFlowSim`
//!   — battery state depends on the actual transfers, so the gate
//!   lives in the march, NOT in capacity lowering): ground Tx is
//!   UNGATED by the frozen convention, the battery starts FULL, and
//!   the C7 homes (`power/energy.rs` — the P0 energy-math home — /
//!   `mission/power.rs`) are reused verbatim — power only zeroes
//!   whole-step transfers, so conservation stays EXACT. The solar
//!   series is precomputed by the application service from each
//!   powered node's lowest-index incident edge's node-side trajectory
//!   (central-body-centered; the central body is the occulting body).
//! - (Tx node x Rx antenna) CONTENTION runs at the service seam: the
//!   generalized C8 scheduler (`comms/scheduling/txrx.rs`) places one
//!   opportunity per (edge, RAW RF-feasible window) for edges whose
//!   Rx node is declared under contention, and the scheduled contact
//!   intervals intersect the edges' gate windows through the
//!   single-home `intersect_windows` (an edge-level manual schedule
//!   additionally intersects — both gates compose; report windows
//!   stay RAW).
//!
//! The C5 bent-pipe `RelayPath` reconciliation is unchanged (the
//! canonical FROZEN statement lives in the `graph` module header).
//!
//! FROZEN N1 conventions (restated in each submodule): INTEGER-BIT
//! accounting with EXACT `==` per-direction conservation
//! (`initial_source_fill + generated == delivered + source_fill_end +
//! dropped`); [`bits_per_step`] is the single rounding point; ground
//! buffers [`BufferCapacity::Infinite`] (source/sink), spacecraft
//! buffers finite; drop-new overflow AFTER the step's transfer (the C6
//! order); capacity comes ONLY from the existing link-budget/modem
//! chain (`rate * (1 - FER) * overhead_efficiency`); one shared
//! single-home sim grid capped by `MAX_DATA_FLOW_SAMPLES`; fully
//! deterministic — bit-identical replay is a REQUIRED test invariant.

pub mod channel;
pub mod flow;
pub mod graph;
pub mod isl;
pub mod link;
pub mod netflow;
pub mod node;
pub mod power;
pub mod relay;
pub mod routing;
pub mod service;
pub(crate) mod service_common;
pub mod sim;
pub mod terminal;

pub use channel::{
    ChannelGrid, DirectedChannel, Duplex, bits_per_step, channel_from_contact,
    channel_from_crosslink, contact_columns, crosslink_columns, generation_bits_per_step,
};
pub use flow::{
    DirectedFlowSeries, DirectedFlowSpec, LabeledFlowSpec, PairFlowInput, PairFlowOutput,
    PairFlowSim, TwoNodeFlowInput, TwoNodeFlowOutput, TwoNodeFlowSim, allocated_transmit_time_s,
};
pub use graph::{
    Contact, EdgeCapacityGrid, MAX_NETWORK_EDGES, MAX_NETWORK_NODES, NetworkNodeSpec,
    NetworkTopology, TrafficDemand, contact_plan, generated_bits_for_step, lower_capacities,
    reverse_edge_index, validate_duplexes,
};
pub use isl::{
    IslChannelRequest, IslDataFlowRequest, IslDataFlowResponse, IslDataFlowService,
    IslDataFlowSummary, IslDirectionReport,
};
pub use link::{LinkEnd, LinkHardwareEnd, LinkHardwareSpec, LinkSpec};
pub use netflow::{
    DeliveryLatency, EdgeFlowSeries, NetworkFlowInput, NetworkFlowOutput, NetworkFlowSim,
    NetworkFlowTotals, NodeDestinationSeries,
};
pub use node::{BufferCapacity, BufferSpec, NodeId, NodeKind, buffer_spec_from_recorder};
pub use power::{NetworkPowerInput, NodePowerModel, NodePowerSeries};
pub use relay::{RelayPath, RelayPathDefinition};
pub use routing::{
    BufferSnapshot, CgrRouteSummary, ContactGraphRoutingPolicy, EdgeAssignment, GreedyPolicy,
    MinCostMaxFlowPolicy, RoutingPolicy, RoutingProblem,
};
pub use service::{
    CommsNetworkDataFlowRequest, CommsNetworkDataFlowResponse, CommsNetworkDataFlowService,
    CommsNetworkDataFlowSummary, NetworkContentionRequest, NetworkDemandRequest,
    NetworkEdgeContactRequest, NetworkEdgeReport, NetworkEdgeRequest, NetworkNodePowerReport,
    NetworkNodeRequest, NetworkReceiverRequest, NetworkScheduleReport, RoutingPolicyKind,
};
pub use sim::{
    DirectedChannelReport, DirectedFlowTotals, GROUND_NODE_ID, NetworkChannelRequest,
    NetworkDataFlowRequest, NetworkDataFlowResponse, NetworkDataFlowService,
    NetworkDataFlowSummary, SPACECRAFT_NODE_ID,
};
pub use terminal::{GroundTerminalSpec, MAX_ANTENNA_COUNT};
