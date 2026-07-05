//! N-node/M-edge network topology and time-expanded lowering (N3, plan
//! DOMAIN layer — no `Context`, no RNG): validated [`NetworkTopology`]
//! over caller-named nodes with per-destination buffers, the
//! per-edge/per-step integer-bit [`EdgeCapacityGrid`], the scheduled
//! [`Contact`] plan (the CGR route table's input), and the ONE shared
//! generation-volume home [`generated_bits_for_step`].
//!
//! FROZEN N3 conventions restated (the shared contract every package
//! implements against):
//! - INTEGER BITS: buffers and per-step transfers are whole bits;
//!   `bits_per_step` (`comms/network/channel.rs`) is the SINGLE
//!   rounding point — per-step edge capacity via [`lower_capacities`]
//!   AND per-step generation via [`generated_bits_for_step`], nowhere
//!   else.
//! - EXACT `==` conservation downstream: `initial_in_transit +
//!   sum(generated) == delivered + in_transit_end + dropped` (see
//!   `comms/network/netflow.rs`).
//! - Grid time is always `start + i * dt` computed as the PRODUCT;
//!   the sample cap is `MAX_DATA_FLOW_SAMPLES` imported from
//!   `comms::simulation::flow` — NEVER a new const.
//! - Directions (FROZEN): uplink = ground to space, downlink = space
//!   to ground, crosslink = space to space; every edge's direction is
//!   checked against its endpoint node kinds.
//! - N4 duplex enters the N-node layer HERE, statically at
//!   capacity-lowering time ([`lower_capacities`] takes a `duplexes`
//!   slice parallel to the edges; [`validate_duplexes`] enforces the
//!   FROZEN reverse-pair rule; [`reverse_edge_index`] is the
//!   deterministic pairing home). Power gating is DYNAMIC and lives in
//!   the march (`comms/network/netflow.rs` + `comms/network/power.rs`);
//!   antenna contention lives at the service seam
//!   (`comms/scheduling/txrx.rs`).
//! - Errors via `LeibnizError::validation` naming the field, never
//!   silent clamps; fully deterministic (`BTreeMap` everywhere, no
//!   RNG, no `HashMap`) — bit-identical replay is a REQUIRED test
//!   invariant.
//!
//! Relay reconciliation (FROZEN): a C5 bent-pipe `RelayPath` maps onto
//! ONE composed [`DirectedChannel`] (source to ground) whose rate
//! series is the C5 relay-path end-to-end achieved rate — the
//! zero-buffer instant-forward edge. NEVER a second relay model.

use std::collections::{BTreeMap, VecDeque};

use crate::{
    comms::{
        link::budget::LinkDirection,
        network::{
            channel::{DirectedChannel, Duplex, bits_per_step, generation_bits_per_step},
            flow::allocated_transmit_time_s,
            node::{BufferSpec, NodeId, NodeKind},
        },
        simulation::{flow::MAX_DATA_FLOW_SAMPLES, profile::DataGenerationProfile},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum number of network nodes one topology accepts (SCAFFOLD-FROZEN
/// N3 const, owner: P1-network-graph).
pub const MAX_NETWORK_NODES: usize = 32;

/// Maximum number of directed edges one topology accepts
/// (SCAFFOLD-FROZEN N3 const, owner: P1-network-graph).
pub const MAX_NETWORK_EDGES: usize = 128;

/// One network node: caller-named id, kind, and its per-destination
/// buffer specs (keyed by FINAL destination — the FROZEN granularity;
/// ground = `BufferCapacity::Infinite` by CALLER convention, validated
/// not kind-restricted).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P1-network-graph).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetworkNodeSpec {
    /// Stable caller-chosen node id (non-empty by construction).
    pub id: NodeId,
    /// Node kind (drives the FROZEN direction-vs-kind edge checks).
    pub kind: NodeKind,
    /// Per-destination buffer specs, keyed by final destination
    /// (`BTreeMap` — deterministic iteration order).
    pub buffers: BTreeMap<NodeId, BufferSpec>,
}

/// One traffic demand: bits generated at `origin` addressed to
/// `destination` under the C6 [`DataGenerationProfile`] (times relative
/// to sim start — the C6 convention).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P1-network-graph).
#[derive(Debug, Clone, PartialEq)]
pub struct TrafficDemand {
    /// Node generating the bits.
    pub origin: NodeId,
    /// FINAL destination the bits are addressed to.
    pub destination: NodeId,
    /// Generation profile at the origin (times relative to sim start).
    pub generation: DataGenerationProfile,
}

/// Validated N-node/M-edge topology: caller-named nodes with
/// per-destination buffers plus directed [`DirectedChannel`] edges on
/// ONE shared sim grid ([`Self::sample_count`] samples).
///
/// Built ONLY through [`NetworkTopology::new`]; the fields stay public
/// for downstream reads (the repo convention — downstream layers still
/// re-validate defensively, never trust silently).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P1-network-graph).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkTopology {
    /// Network nodes (2..=[`MAX_NETWORK_NODES`], distinct ids).
    pub nodes: Vec<NetworkNodeSpec>,
    /// Directed edges (1..=[`MAX_NETWORK_EDGES`]; every edge's
    /// `from`/`to` registered, no self-loops, direction consistent
    /// with the endpoint kinds; all series equal non-zero length
    /// `<= MAX_DATA_FLOW_SAMPLES`). A bent-pipe relay is ONE composed
    /// edge (see the module header) — never a second relay model.
    pub edges: Vec<DirectedChannel>,
    /// Shared sim-grid sample count (the common length of every edge
    /// series, derived at construction).
    pub sample_count: usize,
}

impl NetworkTopology {
    /// Build a validated topology (SCAFFOLD-FROZEN signature, owner:
    /// P1-network-graph).
    ///
    /// FROZEN validation rules (each rejection via
    /// `LeibnizError::validation` naming the field):
    /// - 2..=[`MAX_NETWORK_NODES`] nodes with distinct, non-empty ids;
    /// - 1..=[`MAX_NETWORK_EDGES`] edges;
    /// - every edge `from`/`to` registered and distinct (no
    ///   self-loops);
    /// - FROZEN direction-vs-kind consistency: `Uplink` =
    ///   GroundStation to Spacecraft, `Downlink` = Spacecraft to
    ///   GroundStation, `Crosslink` = Spacecraft to Spacecraft;
    /// - every channel `validate_shape()` passes and ALL series share
    ///   one equal non-zero length `<= MAX_DATA_FLOW_SAMPLES`
    ///   (imported from `comms::simulation::flow` — never a new
    ///   const), which becomes [`Self::sample_count`];
    /// - every [`BufferSpec`] re-validated (defense in depth — the
    ///   fields are public).
    pub fn new(nodes: Vec<NetworkNodeSpec>, edges: Vec<DirectedChannel>) -> LeibnizResult<Self> {
        // Node count: 2..=MAX_NETWORK_NODES (a network needs at least
        // one edge, hence two distinct endpoints).
        if nodes.len() < 2 || nodes.len() > MAX_NETWORK_NODES {
            return Err(LeibnizError::validation(format!(
                "network topology nodes must have 2..={MAX_NETWORK_NODES} entries, got {}",
                nodes.len()
            )));
        }
        for (i, node) in nodes.iter().enumerate() {
            // Non-empty ids are guaranteed by `NodeId::new` (the
            // single-home node-id rule); the defensive re-check keeps
            // the FROZEN rule explicit at this boundary.
            if node.id.as_str().is_empty() {
                return Err(LeibnizError::validation(format!(
                    "network topology nodes[{i}].id must be non-empty"
                )));
            }
            // Distinct ids: name BOTH colliding indices.
            if let Some(j) = nodes[..i].iter().position(|prev| prev.id == node.id) {
                return Err(LeibnizError::validation(format!(
                    "network topology nodes[{i}].id \"{}\" duplicates nodes[{j}].id — \
                     node ids must be distinct",
                    node.id
                )));
            }
            // Every buffer spec re-validated (defense in depth — the
            // fields are public and downstream never trusts silently).
            for (destination, spec) in &node.buffers {
                spec.validate().map_err(|err| {
                    LeibnizError::validation(format!(
                        "network topology nodes[{i}] (\"{}\") buffer for destination \
                         \"{destination}\" is invalid: {err}",
                        node.id
                    ))
                })?;
            }
        }

        // Edge count: 1..=MAX_NETWORK_EDGES.
        if edges.is_empty() || edges.len() > MAX_NETWORK_EDGES {
            return Err(LeibnizError::validation(format!(
                "network topology edges must have 1..={MAX_NETWORK_EDGES} entries, got {}",
                edges.len()
            )));
        }
        let mut sample_count: Option<usize> = None;
        for (e, edge) in edges.iter().enumerate() {
            // Endpoints registered and distinct (no self-loops).
            let Some(from_index) = nodes.iter().position(|node| node.id == edge.from) else {
                return Err(LeibnizError::validation(format!(
                    "network topology edges[{e}].from \"{}\" is not a registered node id",
                    edge.from
                )));
            };
            let Some(to_index) = nodes.iter().position(|node| node.id == edge.to) else {
                return Err(LeibnizError::validation(format!(
                    "network topology edges[{e}].to \"{}\" is not a registered node id",
                    edge.to
                )));
            };
            if from_index == to_index {
                return Err(LeibnizError::validation(format!(
                    "network topology edges[{e}] from and to are both \"{}\" — \
                     self-loops are not allowed",
                    edge.from
                )));
            }
            // FROZEN direction-vs-kind consistency (closed enum — a new
            // direction variant breaks compilation here, never a
            // wildcard).
            let (expected_from, expected_to, rule) = match edge.direction {
                LinkDirection::Uplink => (
                    NodeKind::GroundStation,
                    NodeKind::Spacecraft,
                    "uplink = ground to space",
                ),
                LinkDirection::Downlink => (
                    NodeKind::Spacecraft,
                    NodeKind::GroundStation,
                    "downlink = space to ground",
                ),
                LinkDirection::Crosslink => (
                    NodeKind::Spacecraft,
                    NodeKind::Spacecraft,
                    "crosslink = space to space",
                ),
            };
            let from_kind = nodes[from_index].kind;
            let to_kind = nodes[to_index].kind;
            if from_kind != expected_from || to_kind != expected_to {
                return Err(LeibnizError::validation(format!(
                    "network topology edges[{e}] direction {} requires \
                     {expected_from:?} -> {expected_to:?} endpoints ({rule}), got \
                     {from_kind:?} (\"{}\") -> {to_kind:?} (\"{}\")",
                    edge.direction.as_str(),
                    edge.from,
                    edge.to
                )));
            }
            // Series shape: validate_shape (equal non-zero lengths,
            // finite non-negative rates), the shared MAX_DATA_FLOW_SAMPLES
            // cap, and ONE common length across ALL edges (the shared
            // sim grid).
            edge.validate_shape().map_err(|err| {
                LeibnizError::validation(format!("network topology edges[{e}]: {err}"))
            })?;
            let n = edge.rate_bps.len();
            if n > MAX_DATA_FLOW_SAMPLES {
                return Err(LeibnizError::validation(format!(
                    "network topology edges[{e}] series length {n} exceeds \
                     MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                )));
            }
            match sample_count {
                None => sample_count = Some(n),
                Some(shared) if shared != n => {
                    return Err(LeibnizError::validation(format!(
                        "network topology edges[{e}] series length {n} must equal the \
                         shared series length {shared} — every edge lives on ONE sim grid"
                    )));
                }
                Some(_) => {}
            }
        }
        // At least one edge by the count rule above, so the shared
        // length is always set.
        let sample_count =
            sample_count.expect("edges are non-empty by the count rule; length is set");
        Ok(Self {
            nodes,
            edges,
            sample_count,
        })
    }

    /// Index of `id` in [`Self::nodes`] (`None` when unregistered) —
    /// the positional key every per-node table uses.
    pub fn node_index(&self, id: &NodeId) -> Option<usize> {
        self.nodes.iter().position(|node| &node.id == id)
    }

    /// Static hop-distance table over the EVER-CLOSED edge set
    /// (`[from_index][to_index]`, BFS, `None` = unreachable,
    /// deterministic).
    ///
    /// An edge participates iff ANY sample of its `closed` series is
    /// `true` (the ever-closed set — time-independent by design; the
    /// time dimension belongs to the capacity grid and the contact
    /// plan). Adjacency is built in edge-index order and BFS visits in
    /// FIFO order, so the table is fully deterministic. Edges whose
    /// endpoints are unregistered (impossible through
    /// [`NetworkTopology::new`]; reachable only by mutating the public
    /// fields) are ignored here — downstream consumers re-validate at
    /// their own boundaries.
    ///
    /// NOTE: forwarding wants
    /// [`NetworkTopology::active_hop_distances`] — an edge can be
    /// closed at every sample yet carry ZERO whole-bit capacity at
    /// every sample (a half-duplex share-0 direction, a rate flooring
    /// to zero bits per step), and such an edge must never shorten a
    /// forwarding distance it cannot serve. No production path consumes
    /// the ever-closed table, so it is TEST-ONLY (kept as the
    /// closure-only baseline the graph unit tests contrast the active
    /// table against).
    #[cfg(test)]
    pub(crate) fn hop_distances(&self) -> Vec<Vec<Option<usize>>> {
        self.hop_distances_where(|edge, _| edge.closed.iter().any(|&closed| closed))
    }

    /// Static hop-distance table over the EVER-ACTIVE edge set
    /// (`[from_index][to_index]`, BFS, `None` = unreachable,
    /// deterministic) — the greedy policy's static distance table.
    ///
    /// An edge participates iff ANY sample is ACTIVE — non-zero
    /// whole-bit capacity on a closed sample, exactly the
    /// [`contact_plan`] run-membership rule (`bits[e][i] > 0 &&
    /// closed[i]`; a grid lowered by [`lower_capacities`] already
    /// implies the closure — non-zero capacity only exists on closed
    /// samples — the explicit AND keeps hand-built grids honest). An
    /// ever-closed edge whose every closed sample lowers to ZERO bits
    /// (the N4 half-duplex share-0 direction, a rate flooring below
    /// one bit per step) is EXCLUDED: it can never move a bit, so it
    /// must not shorten any hop distance — a strict-progress policy
    /// would otherwise starve routable bits behind it forever.
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the field: a grid whose edge
    /// count or per-edge lengths disagree with the topology (defensive
    /// re-checks — the fields are public).
    pub fn active_hop_distances(
        &self,
        capacities: &EdgeCapacityGrid,
    ) -> LeibnizResult<Vec<Vec<Option<usize>>>> {
        if capacities.bits.len() != self.edges.len() {
            return Err(LeibnizError::validation(format!(
                "network active_hop_distances capacities cover {} edges but the \
                 topology has {} — the grid must be lowered from THIS topology",
                capacities.bits.len(),
                self.edges.len()
            )));
        }
        for (e, edge_bits) in capacities.bits.iter().enumerate() {
            if edge_bits.len() != self.sample_count {
                return Err(LeibnizError::validation(format!(
                    "network active_hop_distances capacities.bits[{e}] length {} must \
                     equal the topology sample_count {}",
                    edge_bits.len(),
                    self.sample_count
                )));
            }
        }
        // The closure series the activity predicate zips against must
        // be grid-shaped too (the fields are public — a drifted series
        // would silently TRUNCATE the zip below and misclassify late
        // samples; the contact_plan re-check precedent).
        for (e, edge) in self.edges.iter().enumerate() {
            if edge.closed.len() != self.sample_count {
                return Err(LeibnizError::validation(format!(
                    "network active_hop_distances edges[{e}] closed series length {} \
                     must equal the topology sample_count {}",
                    edge.closed.len(),
                    self.sample_count
                )));
            }
        }
        Ok(self.hop_distances_where(|edge, e| {
            capacities.bits[e]
                .iter()
                .zip(&edge.closed)
                .any(|(&step_bits, &closed)| step_bits > 0 && closed)
        }))
    }

    /// The shared BFS core of [`NetworkTopology::hop_distances`] and
    /// [`NetworkTopology::active_hop_distances`]: the participation
    /// predicate (over the edge and its index) selects the edge set,
    /// everything else is identical.
    fn hop_distances_where(
        &self,
        participates: impl Fn(&DirectedChannel, usize) -> bool,
    ) -> Vec<Vec<Option<usize>>> {
        let n = self.nodes.len();
        // Adjacency over the participating edge set, edge-index order
        // (deterministic; duplicates are harmless to BFS).
        let mut adjacency: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (e, edge) in self.edges.iter().enumerate() {
            if !participates(edge, e) {
                continue;
            }
            if let (Some(from_index), Some(to_index)) =
                (self.node_index(&edge.from), self.node_index(&edge.to))
            {
                adjacency[from_index].push(to_index);
            }
        }
        // BFS from every source (unweighted directed graph: FIFO order
        // yields shortest hop counts).
        let mut distances = Vec::with_capacity(n);
        for source in 0..n {
            let mut dist: Vec<Option<usize>> = vec![None; n];
            dist[source] = Some(0);
            let mut queue = VecDeque::from([source]);
            while let Some(u) = queue.pop_front() {
                let du = dist[u].expect("queued nodes always carry a distance");
                for &v in &adjacency[u] {
                    if dist[v].is_none() {
                        dist[v] = Some(du + 1);
                        queue.push_back(v);
                    }
                }
            }
            distances.push(dist);
        }
        distances
    }

    /// Validate demands against this topology (SCAFFOLD-FROZEN
    /// signature, owner: P1-network-graph): per demand, `origin !=
    /// destination`, both registered, the origin registers a buffer
    /// for the destination, and the destination registers its own
    /// self-store (the delivery target). `LeibnizError::validation`
    /// naming the demand index and field.
    ///
    /// The generation profile's scalars are NOT re-validated here: the
    /// service boundary validates them (the C6 convention), and any
    /// junk value still rejects loudly at the single rounding point
    /// when [`generated_bits_for_step`] runs — never silently.
    pub fn validate_demands(&self, demands: &[TrafficDemand]) -> LeibnizResult<()> {
        for (d, demand) in demands.iter().enumerate() {
            if demand.origin == demand.destination {
                return Err(LeibnizError::validation(format!(
                    "network demands[{d}] origin and destination are both \"{}\" — \
                     a demand must cross the network",
                    demand.origin
                )));
            }
            let Some(origin_index) = self.node_index(&demand.origin) else {
                return Err(LeibnizError::validation(format!(
                    "network demands[{d}].origin \"{}\" is not a registered node id",
                    demand.origin
                )));
            };
            let Some(destination_index) = self.node_index(&demand.destination) else {
                return Err(LeibnizError::validation(format!(
                    "network demands[{d}].destination \"{}\" is not a registered node id",
                    demand.destination
                )));
            };
            if !self.nodes[origin_index]
                .buffers
                .contains_key(&demand.destination)
            {
                return Err(LeibnizError::validation(format!(
                    "network demands[{d}].origin \"{}\" registers no buffer for \
                     destination \"{}\" — per-destination buffers are declared up front",
                    demand.origin, demand.destination
                )));
            }
            if !self.nodes[destination_index]
                .buffers
                .contains_key(&demand.destination)
            {
                return Err(LeibnizError::validation(format!(
                    "network demands[{d}].destination \"{}\" registers no self-store \
                     buffer — the delivery target must exist",
                    demand.destination
                )));
            }
        }
        Ok(())
    }
}

/// Per-edge/per-step whole-bit capacities on the shared sim grid:
/// `bits[edge_index][step]`.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P1-network-graph).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdgeCapacityGrid {
    /// `bits[e][i]` = whole bits edge `e` can move during step `i`
    /// (`bits_per_step(rate_bps[i], step_s)` when `closed[i]`, else 0;
    /// index `n - 1` forced 0 — no step follows the final sample).
    pub bits: Vec<Vec<u64>>,
}

/// Lower a topology's edge series into the per-step integer-bit
/// [`EdgeCapacityGrid`] (SCAFFOLD-FROZEN N4 signature, owner:
/// P1-duplex-capacity).
///
/// `duplexes` is a parallel slice to `topology.edges` (one flag per
/// directed edge — a PARALLEL slice, never a `DirectedChannel` field).
///
/// FROZEN N3 rule (unchanged, the `Fdd` path — asserted bit-identical
/// to the N3 all-`Fdd` output by the P1 regression): `bits[e][i] =
/// bits_per_step(rate_bps[i], step_s)` when `closed[i]`, else 0; index
/// `n - 1` is FORCED 0 (no step follows the final sample — the march
/// records state there and stops).
///
/// FROZEN N4 duplex rule (owner: P1-duplex-capacity): duplex is applied
/// STATICALLY here at capacity-lowering time (the allocation depends
/// only on the two directions' closed flags, never on march state). For
/// an edge `e` with `Duplex::HalfDuplex { downlink_share: s }`:
/// `bits[e][i] = bits_per_step(rate_bps[i],
/// allocated_transmit_time_s(duplex, step_s, this_closed, reverse_closed).0)`
/// where `this_closed = edges[e].closed[i]` and `reverse_closed` is the
/// closure gate of the reverse edge ([`reverse_edge_index`]; `false`
/// when no reverse edge exists — unreachable past
/// [`validate_duplexes`], so a directly driven unpaired edge keeps the
/// full step while its own gate holds). The FROZEN N4 reading:
/// `downlink_share` on an N-node edge is THE DECLARING EDGE'S OWN
/// transmit-time fraction of the shared step when BOTH directions are
/// closed; exactly-one-closed gets the FULL step; `Fdd` edges keep the
/// full step (bit-identical to the N3 output). The allocation modifies
/// the SECONDS argument BEFORE the floor — `bits_per_step`
/// (`comms/network/channel.rs`) stays THE single rounding point; never
/// post-floor.
///
/// The FROZEN pairing rule ([`validate_duplexes`]) is NOT re-run here
/// (the service seam validates at topology build); only the per-flag
/// scalar rule is re-checked defensively so a junk share can never
/// inflate the allocated seconds silently.
///
/// # Errors
///
/// `LeibnizError::validation` naming the field: a non-finite or
/// non-positive `step_s`; a `duplexes` slice whose length differs from
/// `topology.edges`; an out-of-range `HalfDuplex` share (defensive
/// `Duplex::validate` re-check naming the edge); a topology whose edge
/// series no longer match its `sample_count` or fail `validate_shape()`
/// (defensive re-checks — the fields are public, this seam never trusts
/// silently); a `rate_bps[i] * allocated_s` product beyond `2^53` (the
/// f64 exact-integer bound, propagated from the single rounding point
/// naming the edge and sample).
pub fn lower_capacities(
    topology: &NetworkTopology,
    step_s: f64,
    duplexes: &[Duplex],
) -> LeibnizResult<EdgeCapacityGrid> {
    if !step_s.is_finite() || step_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "network lower_capacities step_s must be finite and > 0, got {step_s}"
        )));
    }
    if duplexes.len() != topology.edges.len() {
        return Err(LeibnizError::validation(format!(
            "network lower_capacities duplexes length {} must equal the topology edge \
             count {} — one duplex flag per directed edge",
            duplexes.len(),
            topology.edges.len()
        )));
    }
    let n = topology.sample_count;
    if n == 0 {
        return Err(LeibnizError::validation(
            "network lower_capacities topology sample_count must be >= 1, got 0",
        ));
    }
    let mut bits = Vec::with_capacity(topology.edges.len());
    for (e, edge) in topology.edges.iter().enumerate() {
        // Defensive re-checks (public fields; the C6 defense-in-depth
        // precedent): the shape rules of NetworkTopology::new must
        // still hold.
        edge.validate_shape().map_err(|err| {
            LeibnizError::validation(format!("network lower_capacities edges[{e}]: {err}"))
        })?;
        if edge.rate_bps.len() != n {
            return Err(LeibnizError::validation(format!(
                "network lower_capacities edges[{e}] series length {} must equal the \
                 topology sample_count {n}",
                edge.rate_bps.len()
            )));
        }
        // FROZEN N4 duplex lowering (module rustdoc above): resolve the
        // reverse edge's closure gate ONCE per HalfDuplex edge. The
        // share is re-validated defensively (a parallel public slice —
        // a junk share must never inflate the allocated seconds
        // silently), and the reverse series is length-checked BEFORE
        // indexing (its own loop iteration may not have run yet).
        let reverse_closed: Option<&[bool]> = match duplexes[e] {
            Duplex::Fdd => None,
            Duplex::HalfDuplex { .. } => {
                duplexes[e].validate().map_err(|err| {
                    LeibnizError::validation(format!("network lower_capacities edges[{e}]: {err}"))
                })?;
                match reverse_edge_index(topology, e) {
                    Some(r) => {
                        let closed = topology.edges[r].closed.as_slice();
                        if closed.len() != n {
                            return Err(LeibnizError::validation(format!(
                                "network lower_capacities edges[{r}] (the reverse edge \
                                 of edges[{e}]) closed series length {} must equal the \
                                 topology sample_count {n}",
                                closed.len()
                            )));
                        }
                        Some(closed)
                    }
                    // No reverse edge: unreachable past
                    // validate_duplexes (the FROZEN pairing rule);
                    // driven directly the reverse direction is NEVER
                    // closed, so the declaring edge keeps the full
                    // step while its own gate holds.
                    None => None,
                }
            }
        };
        let mut edge_bits = Vec::with_capacity(n);
        for i in 0..n {
            // Index n - 1 is FORCED 0: no step follows the final
            // sample (the march records state there and stops). A shut
            // own-gate is 0 through EITHER duplex path (Fdd: the N3
            // rule; HalfDuplex: the allocation grants an unclosed
            // first slot 0.0 s and `floor(rate * 0.0) == 0`) — the
            // shared early 0 keeps the Fdd float ops bit-identical to
            // the N3 output.
            let step_capacity_bits = if i + 1 == n || !edge.closed[i] {
                0
            } else {
                // FROZEN N4 rule: the allocation modifies the SECONDS
                // argument BEFORE the floor through THE single-home
                // allocation rule (`flow::allocated_transmit_time_s`);
                // slot `.0` is the DECLARING edge's own transmit time.
                // `bits_per_step` stays THE single rounding point —
                // never post-floor.
                let allocated_s = match duplexes[e] {
                    Duplex::Fdd => step_s,
                    Duplex::HalfDuplex { .. } => {
                        let other_closed = reverse_closed.is_some_and(|closed| closed[i]);
                        allocated_transmit_time_s(duplexes[e], step_s, edge.closed[i], other_closed)
                            .0
                    }
                };
                bits_per_step(edge.rate_bps[i], allocated_s).map_err(|err| {
                    LeibnizError::validation(format!(
                        "network lower_capacities edges[{e}] at sample {i}: {err}"
                    ))
                })?
            };
            edge_bits.push(step_capacity_bits);
        }
        bits.push(edge_bits);
    }
    Ok(EdgeCapacityGrid { bits })
}

/// Index of the REVERSE edge of `edges[edge_index]` — the
/// lowest-index edge running `(to, from)` against the given edge's
/// `(from, to)` — or `None` when no reverse edge exists (or
/// `edge_index` is out of range).
///
/// SCAFFOLD-FROZEN N4 seam (owner: P1-duplex-capacity — the
/// deterministic lowest-index rule is FROZEN): the half-duplex
/// lowering reads the reverse direction's closure gate through this
/// single home, and [`validate_duplexes`] pairs `HalfDuplex` shares
/// through it. Parallel duplicate reverse edges are a
/// [`validate_duplexes`] rejection, never resolved silently here.
pub fn reverse_edge_index(topology: &NetworkTopology, edge_index: usize) -> Option<usize> {
    let edge = topology.edges.get(edge_index)?;
    topology
        .edges
        .iter()
        .position(|candidate| candidate.from == edge.to && candidate.to == edge.from)
}

/// Validate a duplex slice against the topology (SCAFFOLD-FROZEN N4
/// signature, owner: P1-duplex-capacity).
///
/// FROZEN N4 pairing rule (implementers MUST NOT diverge; every
/// rejection `LeibnizError::validation` naming `edges[index]`):
/// - `duplexes` parallels `topology.edges` (equal lengths);
/// - every `HalfDuplex` edge must have a reverse edge
///   ([`reverse_edge_index`]);
/// - the reverse edge must ALSO declare `HalfDuplex` (the two
///   directions share ONE physical window — a mixed Fdd/HalfDuplex
///   pair is rejected);
/// - each share validates via `Duplex::validate`;
/// - the two shares' sum must be finite and AT MOST `1.0` — a sum
///   strictly below `1.0` models guard time; there is NO
///   exact-equality requirement (never an exact-equality trap);
/// - a `HalfDuplex` edge with parallel duplicate reverse edges is
///   rejected loudly (the reverse pairing must be unambiguous).
///
/// `Fdd` edges carry no pairing constraints (a reverse edge may be
/// absent — the FDD directions are independent); a mixed pair is still
/// caught from its `HalfDuplex` side, and duplicate parallels of the
/// DECLARING edge are caught when the reverse edge (itself
/// `HalfDuplex` by the mixed-pair rule) fails its own ambiguity check
/// — so a fully validated slice always pairs symmetrically.
///
/// Delegates to [`validate_duplex_pairs`] — the PURE transport-shared
/// home of the pairing rules — over the topology's edge endpoints.
///
/// # Errors
///
/// `LeibnizError::validation` naming `edges[index]` (and the paired
/// index where one exists) for every rule above.
pub fn validate_duplexes(topology: &NetworkTopology, duplexes: &[Duplex]) -> LeibnizResult<()> {
    let endpoints: Vec<(&str, &str)> = topology
        .edges
        .iter()
        .map(|edge| (edge.from.as_str(), edge.to.as_str()))
        .collect();
    validate_duplex_pairs(&endpoints, duplexes)
}

/// The PURE, `Context`-free home of the FROZEN N4 duplex pairing rules
/// — the TRANSPORT-SHARED seam: it operates on nothing but the
/// pre-trajectory edge shape data (per-edge `(from, to)` id pair plus
/// the parallel [`Duplex`] slice), so the config layer's request
/// mirror validates the SAME rule bodies against declared edges before
/// any trajectory or engine exists ([`validate_duplexes`] is the
/// topology-level delegate). Rules, restated from
/// [`validate_duplexes`] (every rejection `LeibnizError::validation`
/// naming `edges[index]`):
///
/// - `duplexes` parallels `endpoints` (equal lengths);
/// - each flag validates via `Duplex::validate`;
/// - every `HalfDuplex` edge has exactly ONE reverse edge (an edge
///   running `(to, from)` against its `(from, to)`): a missing reverse
///   and ambiguous parallel duplicates both reject loudly;
/// - the reverse edge ALSO declares `HalfDuplex` (a mixed
///   Fdd/HalfDuplex pair is rejected);
/// - the two shares' sum is finite and AT MOST `1.0` (slack strictly
///   below `1.0` models guard time — never an exact-equality trap).
///
/// # Errors
///
/// `LeibnizError::validation` naming `edges[index]` (and the paired
/// index where one exists) for every rule above.
pub fn validate_duplex_pairs(endpoints: &[(&str, &str)], duplexes: &[Duplex]) -> LeibnizResult<()> {
    if duplexes.len() != endpoints.len() {
        return Err(LeibnizError::validation(format!(
            "network validate_duplexes duplexes length {} must equal the topology edge \
             count {} — one duplex flag per directed edge",
            duplexes.len(),
            endpoints.len()
        )));
    }
    for (e, duplex) in duplexes.iter().enumerate() {
        // Per-flag scalar rule (Fdd is vacuously valid).
        duplex.validate().map_err(|err| {
            LeibnizError::validation(format!("network validate_duplexes edges[{e}]: {err}"))
        })?;
        let Duplex::HalfDuplex {
            downlink_share: own_share,
        } = *duplex
        else {
            continue;
        };
        let (from, to) = endpoints[e];
        // FROZEN rule: the reverse pairing must be unambiguous —
        // parallel duplicate reverse edges reject loudly, never
        // resolved silently to the lowest index.
        let reverse_indices: Vec<usize> = endpoints
            .iter()
            .enumerate()
            .filter(|(_, candidate)| candidate.0 == to && candidate.1 == from)
            .map(|(r, _)| r)
            .collect();
        if reverse_indices.len() > 1 {
            return Err(LeibnizError::validation(format!(
                "network validate_duplexes edges[{e}] (\"{from}\" -> \"{to}\") declares \
                 HalfDuplex but has {} parallel reverse edges (edges[{}] and edges[{}]) \
                 — the reverse pairing must be unambiguous",
                reverse_indices.len(),
                reverse_indices[0],
                reverse_indices[1]
            )));
        }
        // FROZEN rule: every HalfDuplex edge must have a reverse edge
        // (the two directions share ONE physical window).
        let Some(&r) = reverse_indices.first() else {
            return Err(LeibnizError::validation(format!(
                "network validate_duplexes edges[{e}] (\"{from}\" -> \"{to}\") declares \
                 HalfDuplex but has no reverse edge (\"{to}\" -> \"{from}\") — half-duplex \
                 time is shared between the two directions of one window"
            )));
        };
        // FROZEN rule: the reverse must ALSO declare HalfDuplex — a
        // mixed Fdd/HalfDuplex pair is rejected.
        let Duplex::HalfDuplex {
            downlink_share: reverse_share,
        } = duplexes[r]
        else {
            return Err(LeibnizError::validation(format!(
                "network validate_duplexes edges[{e}] (\"{from}\" -> \"{to}\") declares \
                 HalfDuplex but its reverse edges[{r}] declares Fdd — both directions \
                 of one shared window must declare HalfDuplex"
            )));
        };
        // FROZEN rule: the two shares' sum must be finite and AT MOST
        // 1.0 — slack strictly below 1.0 models guard time (NO
        // exact-equality requirement). Both shares are finite in
        // [0, 1] past Duplex::validate; the finiteness re-check keeps
        // the frozen rule explicit.
        let share_sum = own_share + reverse_share;
        if !share_sum.is_finite() || share_sum > 1.0 {
            return Err(LeibnizError::validation(format!(
                "network validate_duplexes edges[{e}] and edges[{r}] HalfDuplex shares \
                 sum to {share_sum} ({own_share} + {reverse_share}) — the sum must be \
                 finite and at most 1.0 (slack below 1.0 models guard time)"
            )));
        }
    }
    Ok(())
}

/// One scheduled contact: a maximal run of non-zero-capacity closed
/// samples on one edge, with its total volume — the CGR route table's
/// input.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P1-network-graph).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Contact {
    /// Edge this contact runs over (index into the topology's edges).
    pub edge_index: usize,
    /// First sample of the run (inclusive).
    pub start_sample: usize,
    /// Last sample of the run (inclusive).
    pub end_sample: usize,
    /// Total volume of the run: checked `u64` sum of the per-step
    /// capacity bits over `start_sample..=end_sample`.
    pub volume_bits: u64,
}

/// Derive the scheduled contact plan from a lowered capacity grid
/// (SCAFFOLD-FROZEN signature, owner: P1-network-graph): per edge, the
/// maximal runs of non-zero-capacity closed samples, each with its
/// checked `u64` volume; sorted by `(start_sample, edge_index)` —
/// deterministic.
///
/// A sample belongs to a run iff `capacities.bits[e][i] > 0` AND the
/// edge is `closed[i]` (a grid lowered by [`lower_capacities`] already
/// implies the latter — non-zero capacity only exists on closed
/// samples; the explicit AND keeps hand-built grids honest). A closed
/// sample with ZERO capacity splits a run — a contact always carries
/// volume.
///
/// # Errors
///
/// `LeibnizError::validation` naming the field: a grid whose edge count
/// or per-edge lengths disagree with the topology (defensive re-checks
/// — the fields are public), or a contact volume overflowing `u64`
/// (checked sum, never wraps).
pub fn contact_plan(
    topology: &NetworkTopology,
    capacities: &EdgeCapacityGrid,
) -> LeibnizResult<Vec<Contact>> {
    if capacities.bits.len() != topology.edges.len() {
        return Err(LeibnizError::validation(format!(
            "network contact_plan capacities cover {} edges but the topology has {} — \
             the grid must be lowered from THIS topology",
            capacities.bits.len(),
            topology.edges.len()
        )));
    }
    let n = topology.sample_count;
    let mut contacts = Vec::new();
    for (e, edge_bits) in capacities.bits.iter().enumerate() {
        if edge_bits.len() != n {
            return Err(LeibnizError::validation(format!(
                "network contact_plan capacities.bits[{e}] length {} must equal the \
                 topology sample_count {n}",
                edge_bits.len()
            )));
        }
        if topology.edges[e].closed.len() != n {
            return Err(LeibnizError::validation(format!(
                "network contact_plan edges[{e}] closed series length {} must equal \
                 the topology sample_count {n}",
                topology.edges[e].closed.len()
            )));
        }
        // Maximal runs of non-zero-capacity closed samples.
        let mut run_start: Option<usize> = None;
        let mut volume_bits: u64 = 0;
        for (i, &step_bits) in edge_bits.iter().enumerate() {
            let active = step_bits > 0 && topology.edges[e].closed[i];
            if active {
                if run_start.is_none() {
                    run_start = Some(i);
                    volume_bits = 0;
                }
                volume_bits = volume_bits.checked_add(step_bits).ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "network contact_plan edges[{e}] contact volume overflows u64 \
                         at sample {i} ({volume_bits} + {step_bits} bits)"
                    ))
                })?;
            } else if let Some(start_sample) = run_start.take() {
                contacts.push(Contact {
                    edge_index: e,
                    start_sample,
                    end_sample: i - 1,
                    volume_bits,
                });
            }
        }
        // A trailing run flushes at the series end (unreachable through
        // lower_capacities — index n - 1 is forced 0 — but hand-built
        // grids stay covered).
        if let Some(start_sample) = run_start {
            contacts.push(Contact {
                edge_index: e,
                start_sample,
                end_sample: n - 1,
                volume_bits,
            });
        }
    }
    // FROZEN order: (start_sample, edge_index) — the pair is unique
    // (one edge has at most one run per start), so the order is total
    // and deterministic.
    contacts.sort_by_key(|contact| (contact.start_sample, contact.edge_index));
    Ok(contacts)
}

/// Whole bits one demand generates during step `step` (SCAFFOLD-FROZEN
/// signature, owner: P1-network-graph):
/// `bits_per_step(profile.rate_bps(step as f64 * step_s), step_s)` with
/// grid time as the PRODUCT.
///
/// THE ONE generation-volume home: the netflow march AND the max-flow
/// source arcs both call this — so both see IDENTICAL integers
/// (`bits_per_step` stays the single rounding point). Delegates to the
/// ONE per-step generation formula
/// (`channel::generation_bits_per_step`, kept beside the single
/// rounding point) — the N1/N2 pair-flow march shares it.
///
/// # Errors
///
/// `LeibnizError::validation` propagated from the single rounding
/// point: a non-finite or negative profile rate, a non-finite or
/// negative `step_s`, or a `rate * step_s` product beyond `2^53` (the
/// f64 exact-integer bound) — junk never floors silently.
pub fn generated_bits_for_step(
    demand: &TrafficDemand,
    step: usize,
    step_s: f64,
) -> LeibnizResult<u64> {
    generation_bits_per_step(&demand.generation, step, step_s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::network::node::BufferCapacity;

    // -----------------------------------------------------------------
    // Fixtures
    // -----------------------------------------------------------------

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("test node id is non-empty")
    }

    fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
            .expect("buffer spec should build")
    }

    fn infinite() -> BufferSpec {
        BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec should build")
    }

    /// Node spec with per-destination buffers from `(dest, spec)` pairs.
    fn node_spec(id: &str, kind: NodeKind, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
        NetworkNodeSpec {
            id: node(id),
            kind,
            buffers: buffers
                .iter()
                .map(|(dest, spec)| (node(dest), *spec))
                .collect(),
        }
    }

    fn spacecraft(id: &str, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
        node_spec(id, NodeKind::Spacecraft, buffers)
    }

    fn ground(id: &str, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
        node_spec(id, NodeKind::GroundStation, buffers)
    }

    /// Hand-built directed channel: constant rate, explicit closure.
    fn edge(
        from: &str,
        to: &str,
        direction: LinkDirection,
        rate_bps: f64,
        closed: &[bool],
    ) -> DirectedChannel {
        DirectedChannel {
            from: node(from),
            to: node(to),
            direction,
            rate_bps: vec![rate_bps; closed.len()],
            closed: closed.to_vec(),
        }
    }

    /// The line fixture: sc-a -crosslink-> sc-b -downlink-> gs-1 on a
    /// 6-sample grid, everything ever-closed.
    fn line_topology() -> NetworkTopology {
        let closed = [true; 6];
        NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[("gs-1", finite(1_000_000, 0))]),
                spacecraft("sc-b", &[("gs-1", finite(500_000, 0))]),
                ground("gs-1", &[("gs-1", infinite())]),
            ],
            vec![
                edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-b", "gs-1", LinkDirection::Downlink, 2.0e6, &closed),
            ],
        )
        .expect("line topology should build")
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
    // NetworkTopology::new — the validation matrix
    // -----------------------------------------------------------------

    /// Happy path: the shared series length becomes `sample_count` and
    /// the inputs carry through untouched.
    #[test]
    fn topology_happy_path_sets_shared_sample_count() {
        let topology = line_topology();
        assert_eq!(topology.nodes.len(), 3);
        assert_eq!(topology.edges.len(), 2);
        assert_eq!(topology.sample_count, 6);
    }

    /// Node-count rule: fewer than 2 or more than MAX_NETWORK_NODES
    /// rejects naming the field and bounds.
    #[test]
    fn topology_rejects_bad_node_counts() {
        let closed = [true; 2];
        // Too few (1 node).
        expect_validation_error(
            NetworkTopology::new(
                vec![spacecraft("sc-a", &[])],
                vec![edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &["nodes", "2..=32", "got 1"],
        );
        // Too many (33 nodes).
        let mut nodes = vec![ground("gs-1", &[])];
        for i in 0..32 {
            nodes.push(spacecraft(&format!("sc-{i}"), &[]));
        }
        expect_validation_error(
            NetworkTopology::new(
                nodes,
                vec![edge(
                    "sc-0",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &["nodes", "2..=32", "got 33"],
        );
    }

    /// Distinct-id rule: a duplicate id rejects naming BOTH indices.
    #[test]
    fn topology_rejects_duplicate_node_ids() {
        let closed = [true; 2];
        expect_validation_error(
            NetworkTopology::new(
                vec![
                    spacecraft("sc-a", &[]),
                    ground("gs-1", &[]),
                    spacecraft("sc-a", &[]),
                ],
                vec![edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &["nodes[2].id", "sc-a", "duplicates nodes[0].id", "distinct"],
        );
    }

    /// Buffer re-validation (defense in depth): a hand-built spec with
    /// fill above its finite capacity rejects naming the node and the
    /// destination.
    #[test]
    fn topology_revalidates_buffer_specs() {
        let closed = [true; 2];
        let bad = BufferSpec {
            capacity: BufferCapacity::FiniteBits(5),
            initial_fill_bits: 6,
        };
        expect_validation_error(
            NetworkTopology::new(
                vec![
                    NetworkNodeSpec {
                        id: node("sc-a"),
                        kind: NodeKind::Spacecraft,
                        buffers: BTreeMap::from([(node("gs-1"), bad)]),
                    },
                    ground("gs-1", &[]),
                ],
                vec![edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &[
                "nodes[0]",
                "sc-a",
                "destination \"gs-1\"",
                "initial_fill_bits",
            ],
        );
    }

    /// Edge-count rule: zero edges or more than MAX_NETWORK_EDGES
    /// rejects naming the field and bounds.
    #[test]
    fn topology_rejects_bad_edge_counts() {
        let closed = [true; 2];
        // Zero edges.
        expect_validation_error(
            NetworkTopology::new(vec![spacecraft("sc-a", &[]), ground("gs-1", &[])], vec![]),
            &["edges", "1..=128", "got 0"],
        );
        // Too many (129 parallel edges).
        let edges: Vec<DirectedChannel> = (0..129)
            .map(|_| edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed))
            .collect();
        expect_validation_error(
            NetworkTopology::new(vec![spacecraft("sc-a", &[]), ground("gs-1", &[])], edges),
            &["edges", "1..=128", "got 129"],
        );
    }

    /// Endpoint rules: unregistered `from`, unregistered `to`, and a
    /// self-loop each reject naming the edge index and field.
    #[test]
    fn topology_rejects_bad_endpoints() {
        let closed = [true; 2];
        let nodes = || vec![spacecraft("sc-a", &[]), ground("gs-1", &[])];
        expect_validation_error(
            NetworkTopology::new(
                nodes(),
                vec![edge(
                    "sc-x",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &["edges[0].from", "sc-x", "not a registered node id"],
        );
        expect_validation_error(
            NetworkTopology::new(
                nodes(),
                vec![edge(
                    "sc-a",
                    "gs-x",
                    LinkDirection::Downlink,
                    1.0e6,
                    &closed,
                )],
            ),
            &["edges[0].to", "gs-x", "not a registered node id"],
        );
        expect_validation_error(
            NetworkTopology::new(
                nodes(),
                vec![
                    edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                    edge("sc-a", "sc-a", LinkDirection::Crosslink, 1.0e6, &closed),
                ],
            ),
            &["edges[1]", "sc-a", "self-loops are not allowed"],
        );
    }

    /// FROZEN direction-vs-kind consistency: every wrong endpoint-kind
    /// pairing rejects naming the edge, direction, and both kinds.
    #[test]
    fn topology_rejects_direction_kind_mismatches() {
        let closed = [true; 2];
        let nodes = || {
            vec![
                spacecraft("sc-a", &[]),
                spacecraft("sc-b", &[]),
                ground("gs-1", &[]),
                ground("gs-2", &[]),
            ]
        };
        // Uplink must be GroundStation -> Spacecraft.
        for (from, to) in [("sc-a", "gs-1"), ("sc-a", "sc-b"), ("gs-1", "gs-2")] {
            expect_validation_error(
                NetworkTopology::new(
                    nodes(),
                    vec![edge(from, to, LinkDirection::Uplink, 1.0e6, &closed)],
                ),
                &["edges[0]", "uplink", "GroundStation -> Spacecraft"],
            );
        }
        // Downlink must be Spacecraft -> GroundStation.
        for (from, to) in [("gs-1", "sc-a"), ("sc-a", "sc-b"), ("gs-1", "gs-2")] {
            expect_validation_error(
                NetworkTopology::new(
                    nodes(),
                    vec![edge(from, to, LinkDirection::Downlink, 1.0e6, &closed)],
                ),
                &["edges[0]", "downlink", "Spacecraft -> GroundStation"],
            );
        }
        // Crosslink must be Spacecraft -> Spacecraft.
        for (from, to) in [("gs-1", "sc-a"), ("sc-a", "gs-1"), ("gs-1", "gs-2")] {
            expect_validation_error(
                NetworkTopology::new(
                    nodes(),
                    vec![edge(from, to, LinkDirection::Crosslink, 1.0e6, &closed)],
                ),
                &["edges[0]", "crosslink", "Spacecraft -> Spacecraft"],
            );
        }
        // And every correct pairing passes.
        NetworkTopology::new(
            nodes(),
            vec![
                edge("gs-1", "sc-a", LinkDirection::Uplink, 1.0e6, &closed),
                edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
            ],
        )
        .expect("consistent directions should pass");
    }

    /// Series-shape rules: a `validate_shape` failure propagates naming
    /// the edge; the shared MAX_DATA_FLOW_SAMPLES cap and the ONE-grid
    /// equal-length rule reject naming the edge and lengths.
    #[test]
    fn topology_rejects_bad_series() {
        let nodes = || vec![spacecraft("sc-a", &[]), ground("gs-1", &[])];
        // validate_shape: mismatched series lengths within one edge.
        let mut lopsided = edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &[true; 3]);
        lopsided.closed.push(true);
        expect_validation_error(
            NetworkTopology::new(nodes(), vec![lopsided]),
            &["edges[0]", "rate_bps", "closed"],
        );
        // validate_shape: a negative rate names the sample.
        let mut negative = edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &[true; 3]);
        negative.rate_bps[2] = -1.0;
        expect_validation_error(
            NetworkTopology::new(nodes(), vec![negative]),
            &["edges[0]", "rate_bps[2]"],
        );
        // The shared sample cap (imported, never a new const).
        let over_cap = edge(
            "sc-a",
            "gs-1",
            LinkDirection::Downlink,
            1.0e6,
            &vec![true; MAX_DATA_FLOW_SAMPLES + 1],
        );
        expect_validation_error(
            NetworkTopology::new(nodes(), vec![over_cap]),
            &["edges[0]", "MAX_DATA_FLOW_SAMPLES"],
        );
        // ONE sim grid: differing lengths across edges reject.
        expect_validation_error(
            NetworkTopology::new(
                nodes(),
                vec![
                    edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &[true; 4]),
                    edge("gs-1", "sc-a", LinkDirection::Uplink, 1.0e6, &[true; 5]),
                ],
            ),
            &[
                "edges[1]",
                "length 5",
                "shared series length 4",
                "ONE sim grid",
            ],
        );
    }

    // -----------------------------------------------------------------
    // node_index / hop_distances
    // -----------------------------------------------------------------

    /// `node_index` is the position in `nodes`; unregistered ids map to
    /// `None`.
    #[test]
    fn node_index_positions_and_unregistered() {
        let topology = line_topology();
        assert_eq!(topology.node_index(&node("sc-a")), Some(0));
        assert_eq!(topology.node_index(&node("sc-b")), Some(1));
        assert_eq!(topology.node_index(&node("gs-1")), Some(2));
        assert_eq!(topology.node_index(&node("sc-x")), None);
    }

    /// The line sc-a -> sc-b -> gs-1: hop distances follow the directed
    /// reachability (0 on the diagonal, None against the arrows).
    #[test]
    fn hop_distances_on_a_line() {
        let topology = line_topology();
        let distances = topology.hop_distances();
        assert_eq!(
            distances,
            vec![
                vec![Some(0), Some(1), Some(2)], // sc-a
                vec![None, Some(0), Some(1)],    // sc-b
                vec![None, None, Some(0)],       // gs-1
            ]
        );
    }

    /// The diamond sc-a -> {sc-b, sc-c} -> gs-1: both middle hops are
    /// distance 1 and the ground is distance 2 from the source.
    #[test]
    fn hop_distances_on_a_diamond() {
        let closed = [true; 4];
        let topology = NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[]),
                spacecraft("sc-b", &[]),
                spacecraft("sc-c", &[]),
                ground("gs-1", &[]),
            ],
            vec![
                edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-a", "sc-c", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-b", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                edge("sc-c", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
            ],
        )
        .expect("diamond should build");
        let distances = topology.hop_distances();
        assert_eq!(
            distances,
            vec![
                vec![Some(0), Some(1), Some(1), Some(2)], // sc-a
                vec![None, Some(0), None, Some(1)],       // sc-b
                vec![None, None, Some(0), Some(1)],       // sc-c
                vec![None, None, None, Some(0)],          // gs-1
            ]
        );
    }

    /// The EVER-CLOSED rule: an edge whose closure gate never opens does
    /// not participate — the destination becomes unreachable through it.
    #[test]
    fn hop_distances_exclude_never_closed_edges() {
        let topology = NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[]),
                spacecraft("sc-b", &[]),
                ground("gs-1", &[]),
            ],
            vec![
                // Ever-closed (one sample suffices).
                edge(
                    "sc-a",
                    "sc-b",
                    LinkDirection::Crosslink,
                    1.0e6,
                    &[false, true, false],
                ),
                // NEVER closed: excluded from the ever-closed edge set.
                edge("sc-b", "gs-1", LinkDirection::Downlink, 1.0e6, &[false; 3]),
            ],
        )
        .expect("topology should build");
        let distances = topology.hop_distances();
        assert_eq!(distances[0], vec![Some(0), Some(1), None]);
        assert_eq!(distances[1], vec![None, Some(0), None]);
    }

    /// `active_hop_distances` re-checks EVERY series it zips: a closure
    /// series drifted off the shared grid (public fields) rejects
    /// loudly naming the edge — never a silently truncated zip that
    /// misclassifies late samples.
    #[test]
    fn active_hop_distances_rejects_drifted_closed_series() {
        let mut topology = line_topology();
        let grid = lower_capacities(&topology, 10.0, &[Duplex::Fdd, Duplex::Fdd])
            .expect("lowering should succeed");
        topology.edges[1].closed.pop();
        expect_validation_error(
            topology.active_hop_distances(&grid),
            &[
                "active_hop_distances",
                "edges[1]",
                "closed series length 5",
                "sample_count 6",
            ],
        );
    }

    // -----------------------------------------------------------------
    // validate_demands
    // -----------------------------------------------------------------

    /// The demand validation matrix: each rule rejects naming the demand
    /// index and field; the well-formed demand passes.
    #[test]
    fn validate_demands_matrix() {
        let topology = line_topology();
        let demand = |origin: &str, destination: &str| TrafficDemand {
            origin: node(origin),
            destination: node(destination),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 100.0 },
        };
        // Happy path: origin buffers the destination, destination
        // self-stores.
        topology
            .validate_demands(&[demand("sc-a", "gs-1"), demand("sc-b", "gs-1")])
            .expect("well-formed demands should pass");
        topology
            .validate_demands(&[])
            .expect("no demands is vacuously valid at this seam");
        // origin == destination.
        expect_validation_error(
            topology.validate_demands(&[demand("sc-a", "sc-a")]),
            &["demands[0]", "origin and destination", "sc-a"],
        );
        // Unregistered origin / destination (index 1 to prove the
        // demand index is named).
        expect_validation_error(
            topology.validate_demands(&[demand("sc-a", "gs-1"), demand("sc-x", "gs-1")]),
            &["demands[1].origin", "sc-x", "not a registered node id"],
        );
        expect_validation_error(
            topology.validate_demands(&[demand("sc-a", "gs-x")]),
            &["demands[0].destination", "gs-x", "not a registered node id"],
        );
        // Origin missing the per-destination buffer (sc-a only buffers
        // gs-1, not sc-b).
        expect_validation_error(
            topology.validate_demands(&[demand("gs-1", "sc-b")]),
            &["demands[0].origin", "gs-1", "no buffer for", "sc-b"],
        );
        // Destination missing its self-store: rebuild the line without
        // the ground self-store.
        let closed = [true; 6];
        let no_self_store = NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[("gs-1", finite(1_000_000, 0))]),
                spacecraft("sc-b", &[("gs-1", finite(500_000, 0))]),
                ground("gs-1", &[]),
            ],
            vec![
                edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-b", "gs-1", LinkDirection::Downlink, 2.0e6, &closed),
            ],
        )
        .expect("topology should build");
        expect_validation_error(
            no_self_store.validate_demands(&[demand("sc-a", "gs-1")]),
            &["demands[0].destination", "gs-1", "self-store"],
        );
    }

    // -----------------------------------------------------------------
    // lower_capacities
    // -----------------------------------------------------------------

    /// One `Duplex::Fdd` flag per edge — the N3-neutral duplex slice
    /// (the N4 signature with bit-identical N3 behavior).
    fn all_fdd(topology: &NetworkTopology) -> Vec<Duplex> {
        vec![Duplex::Fdd; topology.edges.len()]
    }

    /// The capacity grid equals hand-computed `bits_per_step` values
    /// with exact `==`: closed samples floor `rate * dt`, open samples
    /// are 0, and index n - 1 is FORCED 0 even when closed.
    #[test]
    fn lower_capacities_matches_bits_per_step_exactly() {
        let step_s = 10.0;
        let closed = [true, false, true, true, false, true];
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![
                edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                // Fractional per-step product: 12.34 * 10 = 123.4 -> 123.
                edge("gs-1", "sc-a", LinkDirection::Uplink, 12.34, &[true; 6]),
            ],
        )
        .expect("topology should build");
        let grid = lower_capacities(&topology, step_s, &all_fdd(&topology))
            .expect("lowering should succeed");

        assert_eq!(grid.bits.len(), 2);
        // Edge 0: 1e6 * 10 = 10_000_000 bits on closed steps; open
        // samples 0; the final sample forced 0 despite closed[5].
        assert_eq!(
            grid.bits[0],
            vec![10_000_000, 0, 10_000_000, 10_000_000, 0, 0]
        );
        // Edge 1: floor(123.4) = 123 everywhere but the forced final 0.
        assert_eq!(grid.bits[1], vec![123, 123, 123, 123, 123, 0]);
        // Cross-check against THE single rounding point itself (the
        // final sample stays forced 0, so only the steps are swept).
        for (i, &was_closed) in closed.iter().enumerate().take(5) {
            if was_closed {
                assert_eq!(
                    grid.bits[0][i],
                    bits_per_step(1.0e6, step_s).expect("valid inputs"),
                    "bits[0][{i}]"
                );
            }
            assert_eq!(
                grid.bits[1][i],
                bits_per_step(12.34, step_s).expect("valid inputs"),
                "bits[1][{i}]"
            );
        }
    }

    /// A single-sample grid is all forced zeros (no step follows the
    /// only sample).
    #[test]
    fn lower_capacities_single_sample_is_all_zero() {
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &[true],
            )],
        )
        .expect("topology should build");
        let grid = lower_capacities(&topology, 10.0, &all_fdd(&topology))
            .expect("lowering should succeed");
        assert_eq!(grid.bits, vec![vec![0]]);
    }

    /// Rejections name the field: bad `step_s`, a hand-mutated topology
    /// whose series drifted from `sample_count`, and a rate * step
    /// product beyond 2^53 (naming the edge and sample).
    #[test]
    fn lower_capacities_rejections() {
        let topology = line_topology();
        for bad_step in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                lower_capacities(&topology, bad_step, &all_fdd(&topology)),
                &["lower_capacities", "step_s", "> 0"],
            );
        }
        // Defensive re-check: public fields allow drift after
        // construction.
        let mut drifted = line_topology();
        drifted.edges[1].rate_bps.pop();
        drifted.edges[1].closed.pop();
        expect_validation_error(
            lower_capacities(&drifted, 10.0, &all_fdd(&drifted)),
            &["lower_capacities", "edges[1]", "length 5", "sample_count 6"],
        );
        // Beyond the exact-integer bound: 2^53 * 2 propagates from the
        // single rounding point naming the edge and sample.
        let huge = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                9_007_199_254_740_992.0,
                &[true; 3],
            )],
        )
        .expect("topology should build");
        expect_validation_error(
            lower_capacities(&huge, 2.0, &all_fdd(&huge)),
            &["lower_capacities", "edges[0]", "sample 0", "2^53"],
        );
        // Duplex slice length mismatch (one flag per directed edge).
        expect_validation_error(
            lower_capacities(&topology, 10.0, &[Duplex::Fdd]),
            &["lower_capacities", "duplexes length 1", "edge count 2"],
        );
    }

    // -----------------------------------------------------------------
    // reverse_edge_index — the deterministic pairing home
    // -----------------------------------------------------------------

    /// A spacecraft <-> ground pair on one shared grid: edge 0 the
    /// downlink, edge 1 the uplink, explicit closure gates.
    fn pair_topology(
        down_bps: f64,
        up_bps: f64,
        down_closed: &[bool],
        up_closed: &[bool],
    ) -> NetworkTopology {
        NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![
                edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    down_bps,
                    down_closed,
                ),
                edge("gs-1", "sc-a", LinkDirection::Uplink, up_bps, up_closed),
            ],
        )
        .expect("pair topology should build")
    }

    /// The FROZEN lowest-index rule: the reverse of an edge is the
    /// LOWEST-index `(to, from)` edge; unpaired edges and out-of-range
    /// indices map to `None`.
    #[test]
    fn reverse_edge_index_lowest_index_rule() {
        let closed = [true; 4];
        // Edge 1 and edge 2 are parallel duplicates (gs-1 -> sc-a):
        // edge 0's reverse resolves to the LOWEST index, 1.
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![
                edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                edge("gs-1", "sc-a", LinkDirection::Uplink, 1.0e6, &closed),
                edge("gs-1", "sc-a", LinkDirection::Uplink, 2.0e6, &closed),
            ],
        )
        .expect("topology should build");
        assert_eq!(reverse_edge_index(&topology, 0), Some(1));
        assert_eq!(reverse_edge_index(&topology, 1), Some(0));
        assert_eq!(reverse_edge_index(&topology, 2), Some(0));
        assert_eq!(reverse_edge_index(&topology, 3), None, "out of range");

        // No reverse edge registered: None.
        let one_way = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        )
        .expect("topology should build");
        assert_eq!(reverse_edge_index(&one_way, 0), None);
    }

    // -----------------------------------------------------------------
    // validate_duplexes — the FROZEN pairing rule
    // -----------------------------------------------------------------

    /// Accepted pairings: all-`Fdd` (reverse edges optional), a
    /// half-duplex pair summing EXACTLY to 1.0 (allowed — no
    /// exact-equality trap), and one summing strictly below 1.0
    /// (guard time).
    #[test]
    fn validate_duplexes_accepts_valid_pairings() {
        let closed = [true; 4];
        let topology = pair_topology(1.0e6, 2.0e6, &closed, &closed);
        // All-Fdd always validates, paired or not.
        validate_duplexes(&topology, &[Duplex::Fdd, Duplex::Fdd]).expect("all-Fdd should validate");
        let one_way = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        )
        .expect("topology should build");
        validate_duplexes(&one_way, &[Duplex::Fdd]).expect("unpaired Fdd should validate");
        // Shares summing exactly to 1.0.
        validate_duplexes(
            &topology,
            &[
                Duplex::HalfDuplex {
                    downlink_share: 0.75,
                },
                Duplex::HalfDuplex {
                    downlink_share: 0.25,
                },
            ],
        )
        .expect("shares summing to exactly 1.0 should validate");
        // Shares summing strictly below 1.0 (guard time).
        validate_duplexes(
            &topology,
            &[
                Duplex::HalfDuplex {
                    downlink_share: 0.5,
                },
                Duplex::HalfDuplex {
                    downlink_share: 0.25,
                },
            ],
        )
        .expect("shares summing below 1.0 model guard time");
    }

    /// Every pairing-rule rejection names `edges[index]`: length
    /// mismatch, a junk share, a missing reverse edge, a mixed
    /// Fdd/HalfDuplex pair, an over-1.0 share sum, and ambiguous
    /// parallel duplicate reverse edges.
    #[test]
    fn validate_duplexes_rejections() {
        let closed = [true; 4];
        let topology = pair_topology(1.0e6, 2.0e6, &closed, &closed);
        let half = |share: f64| Duplex::HalfDuplex {
            downlink_share: share,
        };
        // Length mismatch.
        expect_validation_error(
            validate_duplexes(&topology, &[Duplex::Fdd]),
            &["validate_duplexes", "duplexes length 1", "edge count 2"],
        );
        // Junk share (via Duplex::validate), naming the edge.
        for bad_share in [f64::NAN, -0.1, 1.5] {
            expect_validation_error(
                validate_duplexes(&topology, &[half(bad_share), half(0.25)]),
                &["validate_duplexes", "edges[0]", "downlink_share"],
            );
        }
        // Missing reverse edge.
        let one_way = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        )
        .expect("topology should build");
        expect_validation_error(
            validate_duplexes(&one_way, &[half(0.5)]),
            &["validate_duplexes", "edges[0]", "no reverse edge"],
        );
        // Mixed pair: the reverse must also declare HalfDuplex.
        expect_validation_error(
            validate_duplexes(&topology, &[half(0.5), Duplex::Fdd]),
            &["validate_duplexes", "edges[0]", "edges[1]", "Fdd"],
        );
        // Share sum above 1.0 names both edges and the shares.
        expect_validation_error(
            validate_duplexes(&topology, &[half(0.75), half(0.5)]),
            &[
                "validate_duplexes",
                "edges[0]",
                "edges[1]",
                "1.25",
                "at most 1.0",
            ],
        );
        // Ambiguous parallel duplicate reverse edges reject loudly,
        // never resolved silently to the lowest index.
        let duplicated = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![
                edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
                edge("gs-1", "sc-a", LinkDirection::Uplink, 1.0e6, &closed),
                edge("gs-1", "sc-a", LinkDirection::Uplink, 2.0e6, &closed),
            ],
        )
        .expect("topology should build");
        expect_validation_error(
            validate_duplexes(&duplicated, &[half(0.5), half(0.25), half(0.25)]),
            &[
                "validate_duplexes",
                "edges[0]",
                "parallel reverse edges",
                "edges[1]",
                "edges[2]",
                "unambiguous",
            ],
        );
    }

    /// The PURE transport-shared home ([`validate_duplex_pairs`])
    /// enforces the same rules on bare `(from, to)` id pairs — no
    /// topology, no trajectories (the config mirror's calling shape).
    #[test]
    fn validate_duplex_pairs_pure_home_matches_the_topology_delegate() {
        let half = |share: f64| Duplex::HalfDuplex {
            downlink_share: share,
        };
        let endpoints = [("sc-a", "gs-1"), ("gs-1", "sc-a")];
        validate_duplex_pairs(&endpoints, &[half(0.75), half(0.25)])
            .expect("a valid pair validates through the pure home");
        expect_validation_error(
            validate_duplex_pairs(&endpoints, &[half(0.75), Duplex::Fdd]),
            &["validate_duplexes", "edges[0]", "edges[1]", "Fdd"],
        );
        expect_validation_error(
            validate_duplex_pairs(&[("sc-a", "gs-1")], &[half(0.5)]),
            &["validate_duplexes", "edges[0]", "no reverse edge"],
        );
        expect_validation_error(
            validate_duplex_pairs(&endpoints, &[half(0.75)]),
            &["validate_duplexes", "duplexes length 1", "edge count 2"],
        );
    }

    // -----------------------------------------------------------------
    // lower_capacities — the FROZEN N4 half-duplex lowering
    // -----------------------------------------------------------------

    /// Both directions closed: each edge gets ITS OWN share of the
    /// shared step — `floor(rate * step * share)` per direction, exact
    /// `==`, cross-checked against the single rounding point fed the
    /// allocated SECONDS.
    #[test]
    fn lower_capacities_half_duplex_both_closed_share_split() {
        let step_s = 10.0;
        let closed = [true; 6];
        let topology = pair_topology(1.0e6, 2.0e6, &closed, &closed);
        let duplexes = [
            Duplex::HalfDuplex {
                downlink_share: 0.75,
            },
            Duplex::HalfDuplex {
                downlink_share: 0.25,
            },
        ];
        let grid = lower_capacities(&topology, step_s, &duplexes).expect("lowering should succeed");
        // Downlink: 1e6 * (10 * 0.75) = 7_500_000; uplink: 2e6 *
        // (10 * 0.25) = 5_000_000; index n - 1 forced 0.
        assert_eq!(
            grid.bits[0],
            vec![7_500_000, 7_500_000, 7_500_000, 7_500_000, 7_500_000, 0]
        );
        assert_eq!(
            grid.bits[1],
            vec![5_000_000, 5_000_000, 5_000_000, 5_000_000, 5_000_000, 0]
        );
        // Cross-check against the single rounding point fed the
        // allocated seconds (never post-floored).
        for i in 0..5 {
            assert_eq!(
                grid.bits[0][i],
                bits_per_step(1.0e6, step_s * 0.75).expect("valid inputs"),
                "downlink bits[{i}]"
            );
            assert_eq!(
                grid.bits[1][i],
                bits_per_step(2.0e6, step_s * 0.25).expect("valid inputs"),
                "uplink bits[{i}]"
            );
        }
    }

    /// Exactly one direction closed gets the FULL step; a shut own
    /// gate is always 0.
    #[test]
    fn lower_capacities_half_duplex_one_closed_gets_full_step() {
        let step_s = 10.0;
        let down_closed = [true; 6];
        let up_closed = [true, true, true, false, false, false];
        let topology = pair_topology(1.0e6, 2.0e6, &down_closed, &up_closed);
        let duplexes = [
            Duplex::HalfDuplex {
                downlink_share: 0.5,
            },
            Duplex::HalfDuplex {
                downlink_share: 0.5,
            },
        ];
        let grid = lower_capacities(&topology, step_s, &duplexes).expect("lowering should succeed");
        // Downlink: both closed on 0..=2 (half the step: 5_000_000),
        // alone on 3..=4 (the FULL step: 10_000_000), final forced 0.
        assert_eq!(
            grid.bits[0],
            vec![5_000_000, 5_000_000, 5_000_000, 10_000_000, 10_000_000, 0]
        );
        // Uplink: both closed on 0..=2 (half the step: 10_000_000),
        // own gate shut after (0).
        assert_eq!(
            grid.bits[1],
            vec![10_000_000, 10_000_000, 10_000_000, 0, 0, 0]
        );
    }

    /// The allocation modifies the SECONDS argument BEFORE the floor:
    /// `floor(3.5 * (1.0 * 0.875)) = 3` — post-flooring the full-step
    /// capacity first (`floor(3.5) * 0.875 = 2.625 -> 2`) would lose a
    /// bit. All factors dyadic, so the oracle is exact.
    #[test]
    fn lower_capacities_half_duplex_seconds_allocated_before_floor() {
        let step_s = 1.0;
        let closed = [true; 3];
        let topology = pair_topology(3.5, 3.5, &closed, &closed);
        let duplexes = [
            Duplex::HalfDuplex {
                downlink_share: 0.875,
            },
            Duplex::HalfDuplex {
                downlink_share: 0.125,
            },
        ];
        let grid = lower_capacities(&topology, step_s, &duplexes).expect("lowering should succeed");
        // Downlink: floor(3.5 * 0.875) = floor(3.0625) = 3 (the
        // post-floor result would be 2). Uplink: floor(3.5 * 0.125) =
        // floor(0.4375) = 0.
        assert_eq!(grid.bits[0], vec![3, 3, 0]);
        assert_eq!(grid.bits[1], vec![0, 0, 0]);
    }

    /// An unpaired HalfDuplex edge driven directly (unreachable past
    /// `validate_duplexes`): the reverse direction is NEVER closed, so
    /// the edge keeps the FULL step while its own gate holds — the
    /// documented fallback, never a silent zero.
    #[test]
    fn lower_capacities_half_duplex_unpaired_edge_keeps_full_step() {
        let closed = [true, false, true, true];
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        )
        .expect("topology should build");
        let grid = lower_capacities(
            &topology,
            10.0,
            &[Duplex::HalfDuplex {
                downlink_share: 0.25,
            }],
        )
        .expect("lowering should succeed");
        assert_eq!(grid.bits[0], vec![10_000_000, 0, 10_000_000, 0]);
    }

    /// A junk HalfDuplex share rejects loudly at the lowering seam
    /// (defensive re-check — a parallel public slice must never
    /// inflate the allocated seconds silently), naming the edge.
    #[test]
    fn lower_capacities_half_duplex_junk_share_rejects() {
        let closed = [true; 4];
        let topology = pair_topology(1.0e6, 2.0e6, &closed, &closed);
        for bad_share in [f64::NAN, -0.1, 1.5, f64::INFINITY] {
            expect_validation_error(
                lower_capacities(
                    &topology,
                    10.0,
                    &[
                        Duplex::HalfDuplex {
                            downlink_share: bad_share,
                        },
                        Duplex::HalfDuplex {
                            downlink_share: 0.25,
                        },
                    ],
                ),
                &["lower_capacities", "edges[0]", "downlink_share"],
            );
        }
    }

    /// In a mixed net the `Fdd` edges keep the FULL step — their
    /// column is bit-identical to an all-`Fdd` lowering of the same
    /// topology (the N3 baseline).
    #[test]
    fn lower_capacities_mixed_net_fdd_edges_bit_identical_to_all_fdd() {
        let step_s = 10.0;
        let closed = [true; 5];
        let topology = NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[]),
                spacecraft("sc-b", &[]),
                ground("gs-1", &[]),
            ],
            vec![
                edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-b", "sc-a", LinkDirection::Crosslink, 1.0e6, &closed),
                edge("sc-b", "gs-1", LinkDirection::Downlink, 12.34, &closed),
            ],
        )
        .expect("topology should build");
        let mixed = lower_capacities(
            &topology,
            step_s,
            &[
                Duplex::HalfDuplex {
                    downlink_share: 0.5,
                },
                Duplex::HalfDuplex {
                    downlink_share: 0.5,
                },
                Duplex::Fdd,
            ],
        )
        .expect("mixed lowering should succeed");
        let all_fdd_grid = lower_capacities(&topology, step_s, &all_fdd(&topology))
            .expect("all-Fdd lowering should succeed");
        // The Fdd edge's column is untouched by its half-duplex
        // neighbors (bit-identical to the N3 all-Fdd baseline).
        assert_eq!(mixed.bits[2], all_fdd_grid.bits[2]);
        assert_eq!(mixed.bits[2], vec![123, 123, 123, 123, 0]);
        // And the ISL pair splits its shared step.
        assert_eq!(
            mixed.bits[0],
            vec![5_000_000, 5_000_000, 5_000_000, 5_000_000, 0]
        );
        assert_eq!(mixed.bits[1], mixed.bits[0]);
    }

    /// Bit-identical replay of a mixed-duplex lowering (the REQUIRED
    /// determinism invariant): two independent builds compare equal
    /// with `==`.
    #[test]
    fn lower_capacities_mixed_duplex_deterministic_replay() {
        let build = || {
            let down_closed = [true, true, false, true, true, true];
            let up_closed = [true, false, true, true, false, true];
            let topology = pair_topology(1.7e6, 0.9e6, &down_closed, &up_closed);
            let duplexes = [
                Duplex::HalfDuplex {
                    downlink_share: 0.625,
                },
                Duplex::HalfDuplex {
                    downlink_share: 0.25,
                },
            ];
            validate_duplexes(&topology, &duplexes).expect("pairing should validate");
            lower_capacities(&topology, 10.0, &duplexes).expect("lowering should succeed")
        };
        assert_eq!(build(), build(), "replay must be bit-identical");
    }

    // -----------------------------------------------------------------
    // contact_plan
    // -----------------------------------------------------------------

    /// Closed-form runs and volumes on one edge: gaps split runs, the
    /// forced final zero trims a trailing run, volumes are the exact
    /// per-step sums.
    #[test]
    fn contact_plan_closed_form_runs_and_volumes() {
        let step_s = 10.0;
        // closed: [F T T F T T T T] -> runs {1..=2} and {4..=7}, but the
        // forced final zero trims the second run to {4..=6}.
        let closed = [false, true, true, false, true, true, true, true];
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        )
        .expect("topology should build");
        let grid = lower_capacities(&topology, step_s, &all_fdd(&topology))
            .expect("lowering should succeed");
        let contacts = contact_plan(&topology, &grid).expect("plan should build");
        assert_eq!(
            contacts,
            vec![
                Contact {
                    edge_index: 0,
                    start_sample: 1,
                    end_sample: 2,
                    volume_bits: 20_000_000,
                },
                Contact {
                    edge_index: 0,
                    start_sample: 4,
                    end_sample: 6,
                    volume_bits: 30_000_000,
                },
            ]
        );
    }

    /// A zero-rate closed sample carries no volume and SPLITS a run — a
    /// contact always carries volume.
    #[test]
    fn contact_plan_zero_capacity_splits_runs() {
        let mut channel = edge(
            "sc-a",
            "gs-1",
            LinkDirection::Downlink,
            1.0e6,
            &[true, true, true, true, true],
        );
        channel.rate_bps[2] = 0.0;
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![channel],
        )
        .expect("topology should build");
        let grid = lower_capacities(&topology, 10.0, &all_fdd(&topology))
            .expect("lowering should succeed");
        let contacts = contact_plan(&topology, &grid).expect("plan should build");
        assert_eq!(
            contacts,
            vec![
                Contact {
                    edge_index: 0,
                    start_sample: 0,
                    end_sample: 1,
                    volume_bits: 20_000_000,
                },
                Contact {
                    edge_index: 0,
                    start_sample: 3,
                    end_sample: 3,
                    volume_bits: 10_000_000,
                },
            ]
        );
    }

    /// FROZEN order: contacts sort by `(start_sample, edge_index)` —
    /// a later edge whose contact starts earlier sorts FIRST.
    #[test]
    fn contact_plan_sorts_by_start_then_edge_index() {
        let topology = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![
                // Edge 0 opens late.
                edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    1.0e6,
                    &[false, false, true, true, false],
                ),
                // Edge 1 opens first.
                edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    2.0e6,
                    &[true, true, false, false, false],
                ),
                // Edge 2 ties edge 0 on start_sample: edge index breaks
                // the tie.
                edge(
                    "sc-a",
                    "gs-1",
                    LinkDirection::Downlink,
                    3.0e6,
                    &[false, false, true, false, false],
                ),
            ],
        )
        .expect("topology should build");
        let grid = lower_capacities(&topology, 10.0, &all_fdd(&topology))
            .expect("lowering should succeed");
        let contacts = contact_plan(&topology, &grid).expect("plan should build");
        let keys: Vec<(usize, usize)> = contacts
            .iter()
            .map(|c| (c.start_sample, c.edge_index))
            .collect();
        assert_eq!(keys, vec![(0, 1), (2, 0), (2, 2)]);
    }

    /// Rejections name the field: an edge-count mismatch, a per-edge
    /// length mismatch, and a hand-built grid whose volume sum
    /// overflows u64 (checked, never wraps).
    #[test]
    fn contact_plan_rejections() {
        let topology = line_topology();
        // Edge-count mismatch.
        expect_validation_error(
            contact_plan(
                &topology,
                &EdgeCapacityGrid {
                    bits: vec![vec![0; 6]],
                },
            ),
            &["contact_plan", "1 edges", "topology has 2"],
        );
        // Per-edge length mismatch.
        expect_validation_error(
            contact_plan(
                &topology,
                &EdgeCapacityGrid {
                    bits: vec![vec![0; 6], vec![0; 5]],
                },
            ),
            &["contact_plan", "bits[1]", "length 5", "sample_count 6"],
        );
        // Volume overflow: per-step bits are 2^53-bounded, but a
        // MAX_DATA_FLOW_SAMPLES-long run could sum to ~2^73 > u64::MAX,
        // so the checked sum is a real guard — the hand-built grid just
        // makes the overflow cheap to construct.
        let small = NetworkTopology::new(
            vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0,
                &[true; 3],
            )],
        )
        .expect("topology should build");
        expect_validation_error(
            contact_plan(
                &small,
                &EdgeCapacityGrid {
                    bits: vec![vec![u64::MAX, u64::MAX, 0]],
                },
            ),
            &["contact_plan", "edges[0]", "overflows u64", "sample 1"],
        );
    }

    // -----------------------------------------------------------------
    // generated_bits_for_step — THE ONE generation-volume home
    // -----------------------------------------------------------------

    /// Closed forms per profile variant, all through the single
    /// rounding point with grid time as the PRODUCT.
    #[test]
    fn generated_bits_for_step_closed_forms() {
        let step_s = 10.0;
        let demand = |generation: DataGenerationProfile| TrafficDemand {
            origin: node("sc-a"),
            destination: node("gs-1"),
            generation,
        };
        // ConstantRate: 2500 bit/s * 10 s = 25_000 bits at every step.
        let constant = demand(DataGenerationProfile::ConstantRate { rate_bps: 2500.0 });
        for step in [0, 1, 7, 1000] {
            assert_eq!(
                generated_bits_for_step(&constant, step, step_s).expect("valid inputs"),
                25_000,
                "constant at step {step}"
            );
        }
        // DutyCycled (period 100 s, duty 0.25, anchored at t = 0): grid
        // times 0/10/20 are ON (< 25), 30..90 OFF, 100 ON again.
        let cycled = demand(DataGenerationProfile::DutyCycled {
            rate_bps: 2048.0,
            period_s: 100.0,
            duty_fraction: 0.25,
        });
        for (step, expected) in [(0, 20_480), (2, 20_480), (3, 0), (9, 0), (10, 20_480)] {
            assert_eq!(
                generated_bits_for_step(&cycled, step, step_s).expect("valid inputs"),
                expected,
                "duty-cycled at step {step} (t = {})",
                step as f64 * step_s
            );
        }
        // PiecewiseTimeline ZOH: 0 before the first knot, the knot rate
        // exactly AT it, held after.
        let timeline = demand(DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(20.0, 100.0), (40.0, 0.0)],
        });
        for (step, expected) in [(0, 0), (1, 0), (2, 1000), (3, 1000), (4, 0), (100, 0)] {
            assert_eq!(
                generated_bits_for_step(&timeline, step, step_s).expect("valid inputs"),
                expected,
                "timeline at step {step}"
            );
        }
        // Fractional product floors DOWN: 0.15 bit/s * 10 s = 1.5 -> 1.
        let fractional = demand(DataGenerationProfile::ConstantRate { rate_bps: 0.15 });
        assert_eq!(
            generated_bits_for_step(&fractional, 0, step_s).expect("valid inputs"),
            1
        );
    }

    /// Junk rejects loudly at the single rounding point: a non-finite
    /// profile rate, a bad `step_s`, and a product beyond 2^53 — never
    /// floored silently.
    #[test]
    fn generated_bits_for_step_rejections() {
        let demand = |rate_bps: f64| TrafficDemand {
            origin: node("sc-a"),
            destination: node("gs-1"),
            generation: DataGenerationProfile::ConstantRate { rate_bps },
        };
        expect_validation_error(
            generated_bits_for_step(&demand(f64::NAN), 0, 10.0),
            &["bits_per_step", "rate_bps"],
        );
        for bad_step in [-1.0, f64::NAN, f64::INFINITY] {
            expect_validation_error(
                generated_bits_for_step(&demand(100.0), 0, bad_step),
                &["bits_per_step", "dt_s"],
            );
        }
        expect_validation_error(
            generated_bits_for_step(&demand(9_007_199_254_740_992.0), 0, 2.0),
            &["bits_per_step", "2^53"],
        );
    }

    // -----------------------------------------------------------------
    // Deterministic replay — the REQUIRED invariant
    // -----------------------------------------------------------------

    /// Bit-identical replay: two independent builds of the topology,
    /// grid, contact plan, hop distances, and generation volumes
    /// compare equal with `==`.
    #[test]
    fn deterministic_replay() {
        let build = || {
            let topology = line_topology();
            let grid = lower_capacities(&topology, 10.0, &all_fdd(&topology))
                .expect("lowering should succeed");
            let contacts = contact_plan(&topology, &grid).expect("plan should build");
            let distances = topology.hop_distances();
            let demand = TrafficDemand {
                origin: node("sc-a"),
                destination: node("gs-1"),
                generation: DataGenerationProfile::DutyCycled {
                    rate_bps: 4096.0,
                    period_s: 30.0,
                    duty_fraction: 0.5,
                },
            };
            let generated: Vec<u64> = (0..topology.sample_count)
                .map(|step| generated_bits_for_step(&demand, step, 10.0).expect("valid inputs"))
                .collect();
            (topology, grid, contacts, distances, generated)
        };
        assert_eq!(build(), build(), "replay must be bit-identical");
    }
}
