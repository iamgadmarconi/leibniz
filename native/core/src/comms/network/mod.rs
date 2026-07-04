//! Network topology and directed data flow: ground terminals (station +
//! RF chain composition), end-agnostic link ends/specs, bent-pipe relay
//! paths (C5), and the N1 directed-flow layer — nodes with
//! per-destination integer-bit buffers (`node`), directed channels
//! derived from the C1–C4 throughput chain (`channel`), the
//! deterministic 2-node integer-bit flow march (`flow`), and the 2-node
//! network simulation application service (`sim`).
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
//! application service (`isl::IslSimulationService`, caller-named
//! nodes, slot labels `"a_to_b"` / `"b_to_a"`).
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
pub mod isl;
pub mod link;
pub mod node;
pub mod relay;
pub mod sim;
pub mod terminal;

pub use channel::{
    ChannelGrid, DirectedChannel, Duplex, bits_per_step, channel_from_contact,
    channel_from_crosslink, crosslink_columns,
};
pub use flow::{
    DirectedFlowSeries, DirectedFlowSpec, LabeledFlowSpec, PairFlowInput, PairFlowOutput,
    PairFlowSim, TwoNodeFlowInput, TwoNodeFlowOutput, TwoNodeFlowSim,
};
pub use isl::{
    IslChannelRequest, IslDirectionReport, IslSimulationRequest, IslSimulationResponse,
    IslSimulationService, IslSimulationSummary,
};
pub use link::{LinkEnd, LinkSpec};
pub use node::{
    BufferCapacity, BufferSpec, DepositOutcome, NodeBuffers, NodeId, NodeKind,
    buffer_spec_from_recorder,
};
pub use relay::RelayPath;
pub use sim::{
    DirectedChannelReport, DirectedFlowTotals, GROUND_NODE_ID, NetworkChannelRequest,
    NetworkSimulationRequest, NetworkSimulationResponse, NetworkSimulationService,
    NetworkSimulationSummary, SPACECRAFT_NODE_ID,
};
pub use terminal::{GroundTerminalSpec, MAX_ANTENNA_COUNT};
