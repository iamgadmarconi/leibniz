//! Deterministic N-node integer-bit store-and-forward march (N3, plan
//! DOMAIN layer — no `Context`, no RNG): [`NetworkFlowSim`] drives one
//! `RoutingPolicy` over the validated P1 topology artifacts and
//! produces per-`(node, destination)` fill series, per-edge transfer
//! series, per-destination delivery latency, and the EXACT
//! conservation totals.
//!
//! FROZEN march per sample `i` (generalizes the N1 order — implementers
//! MUST NOT diverge):
//! 1. record state-at-sample for every `(node, dest)` buffer + the
//!    cumulative channels;
//! 2. FINAL sample: per-edge transferred = 0, generation volume never
//!    evaluated, stop;
//! 3. per-demand generation via `graph::generated_bits_for_step`
//!    deposited into the origin's (dest-keyed) FIFO cohort queue with
//!    `gen_step = i` — overflow NOT applied yet (the N1
//!    drop-AFTER-transfer order; pass-through allowed: generated bits
//!    are forwardable this step);
//! 4. build the `BufferSnapshot` = step-start fills + this step's
//!    generated bits (bits RECEIVED during step `i` are NOT
//!    forwardable until `i + 1` — the ONE-HOP-PER-STEP
//!    store-and-forward rule, matching the max-flow time-expanded arcs
//!    `(u, i) -> (v, i + 1)`);
//! 5. `policy.step_assignments(i, &snapshot, problem)`;
//! 6. execute assignments IN RETURNED ORDER with live clamping:
//!    transfer = `min(requested, remaining edge capacity bits[e][i],
//!    remaining forwardable at (from, dest), remaining free space at
//!    (to, dest))`; an out-of-range `edge_index` or unregistered
//!    destination `NodeId` is a LOUD validation error naming
//!    `policy.name()` and the step; `to == final destination` deposits
//!    into the destination's self-keyed store and counts DELIVERED
//!    with `latency_steps = (i + 1) - gen_step` (cohorts keep their
//!    original `gen_step` across hops);
//! 7. `policy.observe_step(i, &executed)` with the ACTUAL clamped
//!    transfers;
//! 8. drop-new overflow AFTER transfers: any `(node, dest)` fill above
//!    capacity (only origins can overflow — transfers are
//!    free-space-clamped) drops newest cohorts first, accumulated per
//!    destination.
//!
//! FROZEN N3 conventions restated: INTEGER BITS; `bits_per_step`
//! (`comms/network/channel.rs`) is the SINGLE rounding point (per-step
//! edge capacity via `graph::lower_capacities` AND per-step generation
//! via `graph::generated_bits_for_step` — nowhere else); EXACT `==`
//! conservation (`u64`, no tolerance): `initial_in_transit +
//! sum(generated) == delivered + in_transit_end + dropped`, with
//! delivered == the sum of destination self-store deltas; all `u64`
//! arithmetic checked, latency bit-step sums in `u128`, f64 seconds
//! ONLY at the reporting boundary; the sample cap is
//! `MAX_DATA_FLOW_SAMPLES` imported from `comms::simulation::flow`
//! (the re-guard — never a new const); the FIFO cohort queue (private)
//! implements per-destination buffers ON TOP of
//! `BufferSpec`/`BufferCapacity` — `NodeBuffers` stays the N1/N2
//! scalar home, cohorts add the gen-step dimension latency needs;
//! errors via `LeibnizError::validation` naming the field, never
//! silent clamps; fully deterministic (`BTreeMap` everywhere, no RNG,
//! no `HashMap`) — bit-identical replay is a REQUIRED test invariant.
//!
//! Additional march-level rules the implementation pins down (each
//! asserted by tests):
//! - Initial buffer fills enter the march as one cohort with
//!   `gen_step = 0` per `(node, dest)` pair — they ARE the
//!   `initial_in_transit` term of the conservation identity, and a
//!   delivery of them during step `i` reports `latency_steps = i + 1`.
//! - Destination SELF-STORES (`node == dest`) are TERMINAL: their bits
//!   never appear in a `BufferSnapshot` and the live forwardable clamp
//!   holds them at zero, so no policy can move delivered bits back out
//!   (the delivered-equals-self-store-delta identity depends on it).
//! - An assignment whose `(from, dest)` or `(to, dest)` pair is
//!   unregistered is NOT an error: its forwardable / free space is
//!   zero, so the live clamp yields a zero transfer (visible to the
//!   policy through `observe_step`) — bits never teleport into or out
//!   of unregistered buffers.
//! - Full topology/demand validation is `NetworkTopology::new` /
//!   `NetworkTopology::validate_demands` (the P1 homes, run by the P6
//!   service); the march re-guards ONLY what its own accounting relies
//!   on (shape/cap re-guards, edge endpoint registration, demand
//!   origin buffers) — loudly, never trusting silently.

use std::collections::{BTreeMap, VecDeque};

use crate::{
    comms::{
        network::{
            graph::{
                Contact, EdgeCapacityGrid, NetworkTopology, TrafficDemand, generated_bits_for_step,
            },
            node::{BufferCapacity, NodeId},
            routing::{BufferSnapshot, EdgeAssignment, RoutingPolicy, RoutingProblem},
        },
        simulation::flow::MAX_DATA_FLOW_SAMPLES,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Borrowed input of one network flow march: the validated P1 topology
/// artifacts plus the march step.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, Copy)]
pub struct NetworkFlowInput<'a> {
    /// The validated topology (nodes, edges, shared sample count).
    pub topology: &'a NetworkTopology,
    /// Per-edge/per-step whole-bit capacities
    /// (`graph::lower_capacities`).
    pub capacities: &'a EdgeCapacityGrid,
    /// The scheduled contact plan (`graph::contact_plan`) — passed
    /// through to the policy's `RoutingProblem` view.
    pub contacts: &'a [Contact],
    /// The validated traffic demands.
    pub demands: &'a [TrafficDemand],
    /// Sim march step, seconds (grid time is `start + i * step_s` as
    /// the PRODUCT).
    pub step_s: f64,
}

/// Per-`(node, destination)` buffer-fill series, one value per sim
/// sample (state-at-sample — the march step 1 record), deterministic
/// `BTree` order.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeDestinationSeries {
    /// Node holding the buffer.
    pub node: NodeId,
    /// FINAL destination keying the buffer.
    pub destination: NodeId,
    /// Fill at each sim sample, whole bits.
    pub fill_bits: Vec<u64>,
}

/// Per-edge transferred bits during each step (index `i` = the
/// transfer executed during step `i`; the final sample is always 0 —
/// no step follows it).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdgeFlowSeries {
    /// Bits the edge moved during each step, whole bits.
    pub transferred_bits_step: Vec<u64>,
}

/// Per-destination delivery-latency totals: `latency_steps` of a
/// delivery executed during step `i` = `(i + 1) - gen_step` (cohorts
/// keep their original `gen_step` across hops).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, PartialEq)]
pub struct DeliveryLatency {
    /// FINAL destination these totals cover.
    pub destination: NodeId,
    /// Total bits delivered to the destination's self-store.
    pub delivered_bits: u64,
    /// Minimum latency over delivered cohorts, steps (`None` when
    /// nothing was delivered).
    pub min_latency_steps: Option<u64>,
    /// Maximum latency over delivered cohorts, steps (`None` when
    /// nothing was delivered).
    pub max_latency_steps: Option<u64>,
    /// Exact sum of `bits * latency_steps` over delivered cohorts
    /// (`u128` — checked, never wraps).
    pub latency_bit_steps_sum: u128,
    /// Mean latency in SECONDS, f64 ONLY at this reporting boundary:
    /// `(latency_bit_steps_sum / delivered_bits) * step_s` (`None`
    /// when nothing was delivered).
    pub mean_latency_s: Option<f64>,
}

/// Scalar integer-bit totals of one march, satisfying the EXACT `==`
/// identity (`u64`, no tolerance): `initial_in_transit + generated ==
/// delivered + in_transit_end + dropped`, with delivered == the sum of
/// destination self-store deltas.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkFlowTotals {
    /// Total generated volume, bits.
    pub generated_bits: u64,
    /// Total delivered-to-final-destination volume, bits (destination
    /// self-store deltas).
    pub delivered_bits: u64,
    /// Total dropped (drop-new overflow) volume, bits.
    pub dropped_bits: u64,
    /// Bits still buffered at non-destination `(node, dest)` pairs at
    /// the final sample (in transit).
    pub in_transit_end_bits: u64,
}

/// Full output of one network flow march (everything `PartialEq` —
/// bit-identical replay is asserted with `==`).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P2-network-march).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkFlowOutput {
    /// Per-`(node, destination)` fill series, deterministic `BTree`
    /// order (node index, then destination id).
    pub buffer_series: Vec<NodeDestinationSeries>,
    /// Per-edge transfer series, parallel to the topology's edges.
    pub edge_series: Vec<EdgeFlowSeries>,
    /// Per-destination delivery-latency totals, deterministic
    /// destination order.
    pub latency: Vec<DeliveryLatency>,
    /// Per-destination dropped bits (drop-new overflow accumulated per
    /// destination — the march step 8), deterministic destination
    /// order; feeds the P6 per-destination summary.
    pub dropped_bits_by_destination: Vec<(NodeId, u64)>,
    /// Scalar conservation totals (the EXACT `==` identity).
    pub totals: NetworkFlowTotals,
}

/// Deterministic N-node integer-bit store-and-forward simulator (the
/// FROZEN march order and the EXACT conservation invariant in the
/// module header).
pub struct NetworkFlowSim;

impl NetworkFlowSim {
    /// March the network over the shared sim grid, driving `policy`
    /// (SCAFFOLD-FROZEN signature, owner: P2-network-march).
    ///
    /// Calls `policy.prepare` ONCE, then per sample the FROZEN steps
    /// 1-8 of the module header.
    ///
    /// # Errors
    ///
    /// Defensive input re-validation (shape/cap re-guards), policy
    /// errors (propagated loudly), and LOUD validation errors naming
    /// `policy.name()` and the step on an out-of-range `edge_index` or
    /// unregistered destination in an assignment.
    pub fn run(
        input: &NetworkFlowInput<'_>,
        policy: &mut dyn RoutingPolicy,
    ) -> LeibnizResult<NetworkFlowOutput> {
        let mut state = MarchState::new(input)?;
        let problem = RoutingProblem {
            topology: input.topology,
            capacities: input.capacities,
            contacts: input.contacts,
            demands: input.demands,
            step_s: input.step_s,
        };
        // prepare is called ONCE before the march (the frozen policy
        // lifecycle: max-flow/CGR precompute plans, greedy its table).
        policy.prepare(&problem)?;

        let n = input.topology.sample_count;
        let mut pair_fills: Vec<Vec<u64>> = vec![Vec::with_capacity(n); state.pairs.len()];
        let mut edge_transfers: Vec<Vec<u64>> =
            vec![Vec::with_capacity(n); input.topology.edges.len()];

        for i in 0..n {
            // (1) Record state-at-sample for every (node, dest) buffer
            // (the per-edge transfer channel is pushed by the step or
            // the final-sample rule below).
            for (fills, queue) in pair_fills.iter_mut().zip(state.pairs.values()) {
                fills.push(queue.fill_bits);
            }
            // (2) Final sample: per-edge transferred = 0, no step
            // follows and the generation volume is NEVER evaluated
            // (nothing accumulates it; its 2^53 bits_per_step bound
            // must not reject a run over a value the accounting never
            // uses — the N1/C6 rule).
            if i == n - 1 {
                for series in edge_transfers.iter_mut() {
                    series.push(0);
                }
                break;
            }
            // (3) Per-demand generation through the ONE shared
            // generation-volume home (identical integers to the
            // max-flow source arcs) — deposited unclamped; overflow is
            // applied AFTER the step's transfers (step 8).
            state.generate(i, input.demands, input.step_s)?;
            // (4) Snapshot = step-start fills + this step's generated
            // bits; bits received during THIS step never enter it (the
            // one-hop-per-step rule), and terminal self-stores are
            // excluded (delivered bits never move again).
            let forwardable = state.forwardable_map();
            let snapshot = BufferSnapshot::new(forwardable.clone());
            // (5) The policy's forwarding decision for this step.
            let assignments = policy.step_assignments(i, &snapshot, &problem)?;
            // (6) Execute IN RETURNED ORDER with live clamping.
            let (executed, edge_moved) =
                state.execute_assignments(i, &assignments, forwardable, policy.name())?;
            // (7) Feed back the ACTUAL clamped transfers (the CGR
            // volume-bookkeeping hook).
            policy.observe_step(i, &executed);
            // (8) Drop-new overflow AFTER the step's transfers.
            state.apply_drop_new_overflow(i)?;
            for (series, moved) in edge_transfers.iter_mut().zip(edge_moved) {
                series.push(moved);
            }
        }

        state.into_output(pair_fills, edge_transfers, input.step_s)
    }
}

/// One FIFO cohort: `bits` bits sharing one generation step. The
/// `gen_step` is preserved across hops (the latency dimension the
/// scalar N1 `NodeBuffers` home does not carry) — a delivery during
/// step `i` reports `latency_steps = (i + 1) - gen_step`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Cohort {
    /// Step the bits were generated during (0 for initial fills).
    gen_step: usize,
    /// Whole bits in the cohort (> 0 by construction).
    bits: u64,
}

/// Per-`(node, destination)` FIFO cohort queue: the private N3 layer ON
/// TOP of the N1 `BufferSpec`/`BufferCapacity` scalar home. Capacity
/// semantics stay the N1 ones (finite recorder / infinite ground
/// source-sink); the queue adds the gen-step dimension. The scalar
/// `fill_bits` always equals the sum of the queued cohort bits (the
/// internal invariant every mutation maintains).
#[derive(Debug, Clone)]
struct CohortQueue {
    /// Buffer capacity (the N1 semantics: `Infinite` = ground
    /// source/sink, `FiniteBits` = spacecraft recorder).
    capacity: BufferCapacity,
    /// Whether this pair is the destination's own self-keyed store
    /// (`node == dest`) — TERMINAL: never forwardable.
    is_self_store: bool,
    /// Current fill, whole bits (== sum of the cohort bits).
    fill_bits: u64,
    /// FIFO cohorts: front = oldest (withdrawn first), back = newest
    /// (dropped first by the drop-new overflow policy).
    cohorts: VecDeque<Cohort>,
}

impl CohortQueue {
    /// Seed a queue from a validated spec: any initial fill enters as
    /// ONE cohort with `gen_step = 0` (initial fills are the
    /// `initial_in_transit` conservation term; a delivery of them
    /// during step `i` reports `latency_steps = i + 1`).
    fn new(capacity: BufferCapacity, initial_fill_bits: u64, is_self_store: bool) -> Self {
        let mut cohorts = VecDeque::new();
        if initial_fill_bits > 0 {
            cohorts.push_back(Cohort {
                gen_step: 0,
                bits: initial_fill_bits,
            });
        }
        Self {
            capacity,
            is_self_store,
            fill_bits: initial_fill_bits,
            cohorts,
        }
    }

    /// Free space, whole bits: `capacity - fill` for a finite buffer
    /// (saturating — a generation-overfilled origin reports 0 free
    /// until the step-8 clamp), the `u64` representability headroom for
    /// an infinite one (the N1 `NodeBuffers` convention: deposits never
    /// wrap).
    fn free_bits(&self) -> u64 {
        match self.capacity {
            BufferCapacity::Infinite => u64::MAX - self.fill_bits,
            BufferCapacity::FiniteBits(capacity_bits) => {
                capacity_bits.saturating_sub(self.fill_bits)
            }
        }
    }

    /// Deposit `bits` tagged `gen_step` at the queue back (coalescing
    /// with a same-`gen_step` tail — amount- and latency-identical,
    /// keeps the queue compact). NEVER clamps: generation deposits
    /// intentionally overfill until the step-8 drop-new pass; transfer
    /// deposits are pre-clamped to the free space by the march.
    fn deposit(&mut self, gen_step: usize, bits: u64, step: usize) -> LeibnizResult<()> {
        if bits == 0 {
            return Ok(());
        }
        self.fill_bits = checked_add_bits(self.fill_bits, bits, step, "buffer fill")?;
        if let Some(tail) = self.cohorts.back_mut()
            && tail.gen_step == gen_step
        {
            tail.bits = checked_add_bits(tail.bits, bits, step, "cohort bits")?;
        } else {
            self.cohorts.push_back(Cohort { gen_step, bits });
        }
        Ok(())
    }

    /// Withdraw exactly `bits` from the FRONT (oldest cohorts first —
    /// FIFO), splitting the last partially-consumed cohort; returns the
    /// moved cohorts in age order with their `gen_step` preserved.
    ///
    /// The march clamps every transfer to the remaining forwardable
    /// amount first, so a shortfall here is an internal-invariant
    /// breach — rejected loudly, never clamped silently.
    fn withdraw_oldest(&mut self, bits: u64, step: usize) -> LeibnizResult<Vec<Cohort>> {
        self.fill_bits = self.fill_bits.checked_sub(bits).ok_or_else(|| {
            LeibnizError::validation(format!(
                "network march buffer withdraw of {bits} bits exceeds the buffered \
                 {} bits during the step starting at sample {step} — internal \
                 invariant breach, never clamped silently",
                self.fill_bits
            ))
        })?;
        let mut remaining = bits;
        let mut moved = Vec::new();
        while remaining > 0 {
            let Some(mut oldest) = self.cohorts.pop_front() else {
                return Err(LeibnizError::runtime(format!(
                    "network march cohort queue exhausted mid-withdrawal with \
                     {remaining} bits outstanding at step {step} — the fill/cohort \
                     invariant is broken"
                )));
            };
            if oldest.bits > remaining {
                moved.push(Cohort {
                    gen_step: oldest.gen_step,
                    bits: remaining,
                });
                // The split remainder stays at the front, still the
                // oldest cohort.
                oldest.bits -= remaining;
                self.cohorts.push_front(oldest);
                remaining = 0;
            } else {
                remaining -= oldest.bits;
                moved.push(oldest);
            }
        }
        Ok(moved)
    }

    /// The march step 8: drop-new overflow — any fill above a FINITE
    /// capacity drops the NEWEST cohorts first (queue back), splitting
    /// the last partially-dropped one; returns the dropped amount
    /// (only generation-overfilled origins can be above capacity —
    /// transfers are free-space-clamped).
    fn drop_new_overflow(&mut self, step: usize) -> LeibnizResult<u64> {
        let BufferCapacity::FiniteBits(capacity_bits) = self.capacity else {
            return Ok(0);
        };
        if self.fill_bits <= capacity_bits {
            return Ok(0);
        }
        // fill > capacity: the subtraction cannot underflow.
        let dropped = self.fill_bits - capacity_bits;
        self.fill_bits = capacity_bits;
        let mut excess = dropped;
        while excess > 0 {
            let Some(mut newest) = self.cohorts.pop_back() else {
                return Err(LeibnizError::runtime(format!(
                    "network march cohort queue exhausted mid-drop with {excess} \
                     bits outstanding at step {step} — the fill/cohort invariant \
                     is broken"
                )));
            };
            if newest.bits > excess {
                newest.bits -= excess;
                self.cohorts.push_back(newest);
                excess = 0;
            } else {
                excess -= newest.bits;
            }
        }
        Ok(dropped)
    }
}

/// Per-destination delivery/drop accumulator (latency bit-step sums in
/// `u128` — exact, never wraps; seconds only at the reporting
/// boundary).
#[derive(Debug, Clone, Copy, Default)]
struct DestinationStats {
    /// Bits delivered into the destination's self-store.
    delivered_bits: u64,
    /// Bits dropped by the drop-new overflow pass, addressed to this
    /// destination.
    dropped_bits: u64,
    /// Minimum delivered-cohort latency, steps.
    min_latency_steps: Option<u64>,
    /// Maximum delivered-cohort latency, steps.
    max_latency_steps: Option<u64>,
    /// Exact sum of `bits * latency_steps` over delivered cohorts.
    latency_bit_steps_sum: u128,
}

/// Live march state: the validated topology view (edge endpoints,
/// demand origins) plus the per-pair cohort queues and the running
/// conservation totals.
struct MarchState<'a> {
    topology: &'a NetworkTopology,
    capacities: &'a EdgeCapacityGrid,
    /// `(from_index, to_index)` per edge (registration re-guarded at
    /// construction).
    edge_endpoints: Vec<(usize, usize)>,
    /// Origin node index per demand (registration re-guarded at
    /// construction).
    demand_origins: Vec<usize>,
    /// Every registered `(node_index, destination)` buffer as a FIFO
    /// cohort queue (`BTreeMap` — the deterministic recording and
    /// snapshot order).
    pairs: BTreeMap<(usize, NodeId), CohortQueue>,
    /// Per-destination delivery/drop stats, pre-seeded with every
    /// destination any node registers a non-self buffer for (so the
    /// output lists zero-activity destinations deterministically).
    dest_stats: BTreeMap<NodeId, DestinationStats>,
    /// Running total of generated bits.
    generated_bits: u64,
    /// Running total of delivered bits.
    delivered_bits: u64,
    /// Running total of dropped bits.
    dropped_bits: u64,
}

impl<'a> MarchState<'a> {
    /// Validate the input (the march's defensive re-guards — full
    /// topology/demand validation is the P1 home) and seed the live
    /// state. Every rejection via `LeibnizError::validation` naming
    /// the field.
    fn new(input: &NetworkFlowInput<'a>) -> LeibnizResult<Self> {
        let topology = input.topology;
        if !input.step_s.is_finite() || input.step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "network march step_s must be finite and > 0, got {}",
                input.step_s
            )));
        }
        let n = topology.sample_count;
        if n == 0 {
            return Err(LeibnizError::validation(
                "network march topology sample_count must be >= 1, got 0",
            ));
        }
        // The shared sample cap, imported from comms::simulation::flow
        // (the re-guard — never a new const).
        if n > MAX_DATA_FLOW_SAMPLES {
            return Err(LeibnizError::validation(format!(
                "network march topology sample_count ({n}) exceeds the supported \
                 limit MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
            )));
        }
        // Capacity grid shape: one row per edge, one entry per sample.
        if input.capacities.bits.len() != topology.edges.len() {
            return Err(LeibnizError::validation(format!(
                "network march capacities.bits must carry one row per topology \
                 edge, got {} rows for {} edges",
                input.capacities.bits.len(),
                topology.edges.len()
            )));
        }
        for (e, row) in input.capacities.bits.iter().enumerate() {
            if row.len() != n {
                return Err(LeibnizError::validation(format!(
                    "network march capacities.bits[{e}] length ({}) must equal the \
                     topology sample_count ({n})",
                    row.len()
                )));
            }
        }
        // Edge endpoints: registered and distinct (the march moves bits
        // between their buffer tables).
        let mut edge_endpoints = Vec::with_capacity(topology.edges.len());
        for (e, edge) in topology.edges.iter().enumerate() {
            let Some(from_index) = topology.node_index(&edge.from) else {
                return Err(LeibnizError::validation(format!(
                    "network march edges[{e}].from \"{}\" is not a registered \
                     topology node",
                    edge.from
                )));
            };
            let Some(to_index) = topology.node_index(&edge.to) else {
                return Err(LeibnizError::validation(format!(
                    "network march edges[{e}].to \"{}\" is not a registered \
                     topology node",
                    edge.to
                )));
            };
            if from_index == to_index {
                return Err(LeibnizError::validation(format!(
                    "network march edges[{e}] must not be a self-loop, got \
                     \"{}\" -> \"{}\"",
                    edge.from, edge.to
                )));
            }
            edge_endpoints.push((from_index, to_index));
        }
        // Buffer specs re-validated defensively (the fields are public
        // — the P1 construction is the home, this seam never trusts
        // silently), then seeded as cohort queues.
        let mut pairs = BTreeMap::new();
        let mut dest_stats: BTreeMap<NodeId, DestinationStats> = BTreeMap::new();
        for (node_index, node) in topology.nodes.iter().enumerate() {
            for (dest, spec) in &node.buffers {
                spec.validate()?;
                let is_self_store = node.id == *dest;
                if !is_self_store {
                    dest_stats.entry(dest.clone()).or_default();
                }
                pairs.insert(
                    (node_index, dest.clone()),
                    CohortQueue::new(spec.capacity, spec.initial_fill_bits, is_self_store),
                );
            }
        }
        // Demand re-guards: exactly what the march's own accounting
        // relies on (the deposit target exists and the delivered ==
        // self-store-delta identity cannot be corrupted by a self
        // demand). The full matrix is `validate_demands` (P1).
        let mut demand_origins = Vec::with_capacity(input.demands.len());
        for (k, demand) in input.demands.iter().enumerate() {
            demand.generation.validate()?;
            let Some(origin_index) = topology.node_index(&demand.origin) else {
                return Err(LeibnizError::validation(format!(
                    "network march demands[{k}].origin \"{}\" is not a registered \
                     topology node",
                    demand.origin
                )));
            };
            if topology.node_index(&demand.destination).is_none() {
                return Err(LeibnizError::validation(format!(
                    "network march demands[{k}].destination \"{}\" is not a \
                     registered topology node",
                    demand.destination
                )));
            }
            if demand.origin == demand.destination {
                return Err(LeibnizError::validation(format!(
                    "network march demands[{k}] origin and destination must \
                     differ, got \"{}\" for both",
                    demand.origin
                )));
            }
            if !pairs.contains_key(&(origin_index, demand.destination.clone())) {
                return Err(LeibnizError::validation(format!(
                    "network march demands[{k}] origin \"{}\" must register a \
                     buffer keyed by destination \"{}\"",
                    demand.origin, demand.destination
                )));
            }
            demand_origins.push(origin_index);
        }
        Ok(Self {
            topology,
            capacities: input.capacities,
            edge_endpoints,
            demand_origins,
            pairs,
            dest_stats,
            generated_bits: 0,
            delivered_bits: 0,
            dropped_bits: 0,
        })
    }

    /// March step 3: per-demand generation through
    /// [`generated_bits_for_step`] — THE one shared generation-volume
    /// home (the max-flow source arcs see identical integers) —
    /// deposited unclamped into the origin's dest-keyed cohort queue
    /// with `gen_step = i` (pass-through: forwardable this same step).
    fn generate(&mut self, i: usize, demands: &[TrafficDemand], step_s: f64) -> LeibnizResult<()> {
        for (demand, &origin_index) in demands.iter().zip(&self.demand_origins) {
            let bits = generated_bits_for_step(demand, i, step_s)?;
            if bits > 0 {
                let key = (origin_index, demand.destination.clone());
                // Registered by the construction re-guard.
                let queue = self.pairs.get_mut(&key).ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "network march generation target buffer vanished for \
                         origin index {origin_index} destination \"{}\" at step {i}",
                        demand.destination
                    ))
                })?;
                queue.deposit(i, bits, i)?;
            }
            self.generated_bits =
                checked_add_bits(self.generated_bits, bits, i, "cumulative generated")?;
        }
        Ok(())
    }

    /// March step 4: the forwardable map — step-start fills + this
    /// step's generated bits per NON-SELF pair (self-stores are
    /// terminal, receipts of the current step have not happened yet).
    fn forwardable_map(&self) -> BTreeMap<(usize, NodeId), u64> {
        self.pairs
            .iter()
            .filter(|(_, queue)| !queue.is_self_store)
            .map(|((node_index, dest), queue)| ((*node_index, dest.clone()), queue.fill_bits))
            .collect()
    }

    /// March step 6: execute the policy's assignments IN RETURNED
    /// ORDER with live clamping; returns the ACTUAL executed transfers
    /// (parallel to the assignments, bits clamped) and the per-edge
    /// moved totals for this step.
    fn execute_assignments(
        &mut self,
        i: usize,
        assignments: &[EdgeAssignment],
        mut forwardable_remaining: BTreeMap<(usize, NodeId), u64>,
        policy_name: &str,
    ) -> LeibnizResult<(Vec<EdgeAssignment>, Vec<u64>)> {
        let edge_count = self.topology.edges.len();
        // Live per-edge remaining capacity for THIS step (bits[e][i]).
        let mut edge_remaining: Vec<u64> = self.capacities.bits.iter().map(|row| row[i]).collect();
        let mut edge_moved = vec![0_u64; edge_count];
        let mut executed = Vec::with_capacity(assignments.len());
        for assignment in assignments {
            let e = assignment.edge_index;
            // LOUD on a malformed assignment, naming the policy and
            // the step (the frozen march contract).
            if e >= edge_count {
                return Err(LeibnizError::validation(format!(
                    "network march policy '{policy_name}' returned an assignment \
                     with out-of-range edge_index {e} (topology has {edge_count} \
                     edges) at step {i}"
                )));
            }
            if self.topology.node_index(&assignment.destination).is_none() {
                return Err(LeibnizError::validation(format!(
                    "network march policy '{policy_name}' returned an assignment \
                     with unregistered destination NodeId \"{}\" at step {i}",
                    assignment.destination
                )));
            }
            let (from_index, to_index) = self.edge_endpoints[e];
            let from_key = (from_index, assignment.destination.clone());
            let to_key = (to_index, assignment.destination.clone());
            // Live clamping: requested, remaining edge capacity,
            // remaining forwardable at (from, dest) — 0 for an
            // unregistered or self-store pair — and remaining free
            // space at (to, dest) — 0 for an unregistered pair.
            let forwardable_bits = forwardable_remaining.get(&from_key).copied().unwrap_or(0);
            let free_bits = self.pairs.get(&to_key).map_or(0, CohortQueue::free_bits);
            let transfer = assignment
                .bits
                .min(edge_remaining[e])
                .min(forwardable_bits)
                .min(free_bits);
            if transfer > 0 {
                // Withdraw FIFO (oldest first) from the sender —
                // cohorts keep their original gen_step across hops.
                let moved = self
                    .pairs
                    .get_mut(&from_key)
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "network march sender buffer vanished for edge {e} \
                             destination \"{}\" at step {i}",
                            assignment.destination
                        ))
                    })?
                    .withdraw_oldest(transfer, i)?;
                // transfer <= each clamp bound above: the subtractions
                // cannot underflow; the additions are bounded by the
                // step capacity (<= 2^53) — checked anyway.
                edge_remaining[e] = edge_remaining[e].checked_sub(transfer).ok_or_else(|| {
                    underflow_error("remaining edge capacity", edge_remaining[e], transfer, i)
                })?;
                edge_moved[e] =
                    checked_add_bits(edge_moved[e], transfer, i, "edge transferred bits")?;
                if let Some(remaining) = forwardable_remaining.get_mut(&from_key) {
                    *remaining = remaining.checked_sub(transfer).ok_or_else(|| {
                        underflow_error("remaining forwardable bits", *remaining, transfer, i)
                    })?;
                }
                let delivering = self.topology.nodes[to_index].id == assignment.destination;
                let receiver = self.pairs.get_mut(&to_key).ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "network march receiver buffer vanished for edge {e} \
                         destination \"{}\" at step {i}",
                        assignment.destination
                    ))
                })?;
                for cohort in &moved {
                    receiver.deposit(cohort.gen_step, cohort.bits, i)?;
                }
                if delivering {
                    // to == final destination: the deposit above landed
                    // in the self-keyed store — count DELIVERED with
                    // latency_steps = (i + 1) - gen_step per cohort.
                    self.record_delivery(i, &assignment.destination, &moved)?;
                }
            }
            executed.push(EdgeAssignment {
                edge_index: e,
                destination: assignment.destination.clone(),
                bits: transfer,
            });
        }
        Ok((executed, edge_moved))
    }

    /// Delivery accounting for the cohorts landed in `destination`'s
    /// self-store during step `i`: per-cohort `latency_steps =
    /// (i + 1) - gen_step`, min/max, and the exact `u128` bit-step sum.
    fn record_delivery(
        &mut self,
        i: usize,
        destination: &NodeId,
        cohorts: &[Cohort],
    ) -> LeibnizResult<()> {
        let stats = self.dest_stats.entry(destination.clone()).or_default();
        for cohort in cohorts {
            // gen_step <= i by the one-hop rule (bits forwardable at
            // step i were generated at step <= i) — checked anyway.
            let latency_steps = (i as u64 + 1)
                .checked_sub(cohort.gen_step as u64)
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "network march delivered cohort gen_step {} is beyond the \
                         delivering step {i} — the one-hop invariant is broken",
                        cohort.gen_step
                    ))
                })?;
            stats.delivered_bits = checked_add_bits(
                stats.delivered_bits,
                cohort.bits,
                i,
                "destination delivered",
            )?;
            stats.min_latency_steps = Some(
                stats
                    .min_latency_steps
                    .map_or(latency_steps, |current| current.min(latency_steps)),
            );
            stats.max_latency_steps = Some(
                stats
                    .max_latency_steps
                    .map_or(latency_steps, |current| current.max(latency_steps)),
            );
            // u64 * u64 always fits in u128; the running sum is checked.
            let bit_steps = u128::from(cohort.bits) * u128::from(latency_steps);
            stats.latency_bit_steps_sum = stats
                .latency_bit_steps_sum
                .checked_add(bit_steps)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "network march latency bit-step sum overflows u128 during \
                         the step starting at sample {i}"
                    ))
                })?;
            self.delivered_bits =
                checked_add_bits(self.delivered_bits, cohort.bits, i, "cumulative delivered")?;
        }
        Ok(())
    }

    /// March step 8: drop-new overflow AFTER the step's transfers on
    /// every pair (only generation-overfilled origins can actually be
    /// above capacity — transfers are free-space-clamped), accumulated
    /// per destination.
    fn apply_drop_new_overflow(&mut self, i: usize) -> LeibnizResult<()> {
        let mut dropped_by_dest: Vec<(NodeId, u64)> = Vec::new();
        for ((_, dest), queue) in self.pairs.iter_mut() {
            let dropped = queue.drop_new_overflow(i)?;
            if dropped > 0 {
                dropped_by_dest.push((dest.clone(), dropped));
            }
        }
        for (dest, dropped) in dropped_by_dest {
            let stats = self.dest_stats.entry(dest).or_default();
            stats.dropped_bits =
                checked_add_bits(stats.dropped_bits, dropped, i, "destination dropped")?;
            self.dropped_bits =
                checked_add_bits(self.dropped_bits, dropped, i, "cumulative dropped")?;
        }
        Ok(())
    }

    /// Assemble the output: buffer/edge series, per-destination latency
    /// and drop lists (deterministic BTree destination order,
    /// zero-activity destinations included), and the EXACT conservation
    /// totals. Seconds appear ONLY here (the reporting boundary).
    fn into_output(
        self,
        pair_fills: Vec<Vec<u64>>,
        edge_transfers: Vec<Vec<u64>>,
        step_s: f64,
    ) -> LeibnizResult<NetworkFlowOutput> {
        let mut in_transit_end_bits = 0_u64;
        let final_sample = self.topology.sample_count - 1;
        let mut buffer_series = Vec::with_capacity(self.pairs.len());
        for (((node_index, dest), queue), fill_bits) in self.pairs.iter().zip(pair_fills) {
            if !queue.is_self_store {
                in_transit_end_bits = checked_add_bits(
                    in_transit_end_bits,
                    queue.fill_bits,
                    final_sample,
                    "in-transit end bits",
                )?;
            }
            buffer_series.push(NodeDestinationSeries {
                node: self.topology.nodes[*node_index].id.clone(),
                destination: dest.clone(),
                fill_bits,
            });
        }
        let edge_series = edge_transfers
            .into_iter()
            .map(|transferred_bits_step| EdgeFlowSeries {
                transferred_bits_step,
            })
            .collect();
        let mut latency = Vec::with_capacity(self.dest_stats.len());
        let mut dropped_bits_by_destination = Vec::with_capacity(self.dest_stats.len());
        for (dest, stats) in &self.dest_stats {
            // f64 ONLY at this reporting boundary (the frozen rule).
            let mean_latency_s = (stats.delivered_bits > 0).then(|| {
                (stats.latency_bit_steps_sum as f64 / stats.delivered_bits as f64) * step_s
            });
            latency.push(DeliveryLatency {
                destination: dest.clone(),
                delivered_bits: stats.delivered_bits,
                min_latency_steps: stats.min_latency_steps,
                max_latency_steps: stats.max_latency_steps,
                latency_bit_steps_sum: stats.latency_bit_steps_sum,
                mean_latency_s,
            });
            dropped_bits_by_destination.push((dest.clone(), stats.dropped_bits));
        }
        Ok(NetworkFlowOutput {
            buffer_series,
            edge_series,
            latency,
            dropped_bits_by_destination,
            totals: NetworkFlowTotals {
                generated_bits: self.generated_bits,
                delivered_bits: self.delivered_bits,
                dropped_bits: self.dropped_bits,
                in_transit_end_bits,
            },
        })
    }
}

/// Checked `u64` add naming the quantity and the step on overflow —
/// never wraps (the N1 convention).
fn checked_add_bits(a: u64, b: u64, step: usize, what: &str) -> LeibnizResult<u64> {
    a.checked_add(b).ok_or_else(|| {
        LeibnizError::validation(format!(
            "network march {what} overflows u64 during the step starting at \
             sample {step} ({a} + {b} bits)"
        ))
    })
}

/// Loud `u64` underflow error naming the quantity and the step (the
/// march's min-clamps make underflow unreachable; the checked form
/// keeps the convention explicit).
fn underflow_error(what: &str, a: u64, b: u64, step: usize) -> LeibnizError {
    LeibnizError::validation(format!(
        "network march {what} underflows u64 during the step starting at \
         sample {step} ({a} - {b} bits)"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{
        link::budget::LinkDirection,
        network::{
            channel::DirectedChannel,
            node::{BufferSpec, NodeKind},
        },
    };

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("node id should build")
    }

    fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
            .expect("buffer spec should build")
    }

    fn infinite(initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits)
            .expect("buffer spec should build")
    }

    /// Hand-built node spec (the P1 shapes; fields public).
    fn node_spec(
        name: &str,
        kind: NodeKind,
        buffers: &[(&str, BufferSpec)],
    ) -> crate::comms::network::graph::NetworkNodeSpec {
        crate::comms::network::graph::NetworkNodeSpec {
            id: node(name),
            kind,
            buffers: buffers
                .iter()
                .map(|(dest, spec)| (node(dest), *spec))
                .collect(),
        }
    }

    /// Hand-built directed edge (the march reads only the endpoints;
    /// capacity comes from the hand-built grid).
    fn edge(from: &str, to: &str, direction: LinkDirection, n: usize) -> DirectedChannel {
        DirectedChannel {
            from: node(from),
            to: node(to),
            direction,
            rate_bps: vec![0.0; n],
            closed: vec![true; n],
        }
    }

    /// The 3-node line fixture A -e0-> B -e1-> G with hand-built
    /// per-step capacities (`caps[e]` bits per step on every non-final
    /// step; the final entry is forced 0 — the P1 lowering rule).
    fn line_topology(
        n: usize,
        a_buffer: BufferSpec,
        b_buffer: BufferSpec,
        caps: [u64; 2],
    ) -> (NetworkTopology, EdgeCapacityGrid) {
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
                node_spec("sat-a", NodeKind::Spacecraft, &[("gs", a_buffer)]),
                node_spec("sat-b", NodeKind::Spacecraft, &[("gs", b_buffer)]),
            ],
            edges: vec![
                edge("sat-a", "sat-b", LinkDirection::Crosslink, n),
                edge("sat-b", "gs", LinkDirection::Downlink, n),
            ],
            sample_count: n,
        };
        let grid = EdgeCapacityGrid {
            bits: caps
                .iter()
                .map(|&cap| (0..n).map(|i| if i + 1 < n { cap } else { 0 }).collect())
                .collect(),
        };
        (topology, grid)
    }

    /// Static per-(node index, destination) forwarding table: forward
    /// the FULL forwardable amount of each routed pair every step
    /// (deterministic BTree iteration) — the minimal scripted
    /// store-and-forward driver (NO dependency on the P3-P5 policies).
    struct TablePolicy {
        routes: BTreeMap<(usize, NodeId), usize>,
        observed: Vec<(usize, Vec<EdgeAssignment>)>,
    }

    impl TablePolicy {
        fn new(routes: &[((usize, &str), usize)]) -> Self {
            Self {
                routes: routes
                    .iter()
                    .map(|&((node_index, dest), edge_index)| ((node_index, node(dest)), edge_index))
                    .collect(),
                observed: Vec::new(),
            }
        }
    }

    impl RoutingPolicy for TablePolicy {
        fn name(&self) -> &'static str {
            "test-table"
        }

        fn prepare(&mut self, _problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
            Ok(())
        }

        fn step_assignments(
            &mut self,
            _step: usize,
            snapshot: &BufferSnapshot,
            _problem: &RoutingProblem<'_>,
        ) -> LeibnizResult<Vec<EdgeAssignment>> {
            let mut assignments = Vec::new();
            for ((node_index, dest), &edge_index) in &self.routes {
                let bits = snapshot.forwardable_bits(*node_index, dest);
                if bits > 0 {
                    assignments.push(EdgeAssignment {
                        edge_index,
                        destination: dest.clone(),
                        bits,
                    });
                }
            }
            Ok(assignments)
        }

        fn observe_step(&mut self, step: usize, executed: &[EdgeAssignment]) {
            self.observed.push((step, executed.to_vec()));
        }
    }

    /// Fixed per-step assignment script (empty for unscripted steps).
    struct ScriptedPolicy {
        script: BTreeMap<usize, Vec<EdgeAssignment>>,
        observed: Vec<(usize, Vec<EdgeAssignment>)>,
    }

    impl ScriptedPolicy {
        fn new(script: &[(usize, Vec<EdgeAssignment>)]) -> Self {
            Self {
                script: script.iter().cloned().collect(),
                observed: Vec::new(),
            }
        }
    }

    impl RoutingPolicy for ScriptedPolicy {
        fn name(&self) -> &'static str {
            "test-scripted"
        }

        fn prepare(&mut self, _problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
            Ok(())
        }

        fn step_assignments(
            &mut self,
            step: usize,
            _snapshot: &BufferSnapshot,
            _problem: &RoutingProblem<'_>,
        ) -> LeibnizResult<Vec<EdgeAssignment>> {
            Ok(self.script.get(&step).cloned().unwrap_or_default())
        }

        fn observe_step(&mut self, step: usize, executed: &[EdgeAssignment]) {
            self.observed.push((step, executed.to_vec()));
        }
    }

    fn assignment(edge_index: usize, dest: &str, bits: u64) -> EdgeAssignment {
        EdgeAssignment {
            edge_index,
            destination: node(dest),
            bits,
        }
    }

    fn run_line(
        topology: &NetworkTopology,
        grid: &EdgeCapacityGrid,
        policy: &mut dyn RoutingPolicy,
    ) -> LeibnizResult<NetworkFlowOutput> {
        NetworkFlowSim::run(
            &NetworkFlowInput {
                topology,
                capacities: grid,
                contacts: &[],
                demands: &[],
                step_s: 1.0,
            },
            policy,
        )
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
    // CohortQueue mechanics (private — unit-tested here)
    // -----------------------------------------------------------------

    /// Deposits coalesce with a same-gen-step tail and append
    /// otherwise; the scalar fill always tracks the cohort sum.
    #[test]
    fn cohort_queue_deposit_coalesces_and_tracks_fill() {
        let mut queue = CohortQueue::new(BufferCapacity::FiniteBits(10_000), 100, false);
        queue.deposit(0, 50, 0).expect("deposit should succeed");
        // Same gen_step as the initial-fill cohort (0): coalesced.
        assert_eq!(queue.cohorts.len(), 1);
        assert_eq!(
            queue.cohorts[0],
            Cohort {
                gen_step: 0,
                bits: 150
            }
        );
        queue.deposit(2, 30, 2).expect("deposit should succeed");
        assert_eq!(queue.cohorts.len(), 2);
        assert_eq!(
            queue.cohorts[1],
            Cohort {
                gen_step: 2,
                bits: 30
            }
        );
        assert_eq!(queue.fill_bits, 180);
        assert_eq!(queue.free_bits(), 10_000 - 180);
        // Zero deposits are a no-op.
        queue.deposit(3, 0, 3).expect("zero deposit is a no-op");
        assert_eq!(queue.cohorts.len(), 2);
    }

    /// Withdrawals move OLDEST cohorts first, splitting the last
    /// partially-consumed one and preserving gen_steps; a withdrawal
    /// beyond the fill is a loud internal-invariant error.
    #[test]
    fn cohort_queue_withdraw_oldest_splits_and_preserves_gen_steps() {
        let mut queue = CohortQueue::new(BufferCapacity::Infinite, 0, false);
        queue.deposit(0, 100, 0).expect("deposit");
        queue.deposit(1, 200, 1).expect("deposit");
        queue.deposit(4, 50, 4).expect("deposit");
        let moved = queue.withdraw_oldest(150, 5).expect("withdraw within fill");
        assert_eq!(
            moved,
            vec![
                Cohort {
                    gen_step: 0,
                    bits: 100
                },
                Cohort {
                    gen_step: 1,
                    bits: 50
                }
            ]
        );
        assert_eq!(queue.fill_bits, 200);
        assert_eq!(
            queue.cohorts,
            VecDeque::from(vec![
                Cohort {
                    gen_step: 1,
                    bits: 150
                },
                Cohort {
                    gen_step: 4,
                    bits: 50
                }
            ])
        );
        expect_validation_error(queue.withdraw_oldest(201, 6), &["withdraw", "201", "200"]);
    }

    /// Drop-new overflow removes NEWEST cohorts first (queue back),
    /// splitting the last partially-dropped one; infinite buffers and
    /// within-capacity fills drop nothing.
    #[test]
    fn cohort_queue_drop_new_overflow_drops_newest_first() {
        let mut queue = CohortQueue::new(BufferCapacity::FiniteBits(250), 100, false);
        queue.deposit(1, 100, 1).expect("deposit");
        queue.deposit(2, 100, 2).expect("deposit");
        // fill 300 > 250: drop 50 from the NEWEST (gen_step 2) cohort.
        assert_eq!(queue.drop_new_overflow(2).expect("drop"), 50);
        assert_eq!(queue.fill_bits, 250);
        assert_eq!(
            queue.cohorts,
            VecDeque::from(vec![
                Cohort {
                    gen_step: 0,
                    bits: 100
                },
                Cohort {
                    gen_step: 1,
                    bits: 100
                },
                Cohort {
                    gen_step: 2,
                    bits: 50
                }
            ])
        );
        // Within capacity: nothing drops.
        assert_eq!(queue.drop_new_overflow(3).expect("drop"), 0);
        // Overfill across whole cohorts: gen_step 2 and part of 1 go.
        queue.deposit(4, 100, 4).expect("deposit");
        queue.deposit(5, 25, 5).expect("deposit");
        // fill 375 > 250: drop 125 = 25 (gen 5) + 100 (gen 4).
        assert_eq!(queue.drop_new_overflow(5).expect("drop"), 125);
        assert_eq!(
            queue.cohorts,
            VecDeque::from(vec![
                Cohort {
                    gen_step: 0,
                    bits: 100
                },
                Cohort {
                    gen_step: 1,
                    bits: 100
                },
                Cohort {
                    gen_step: 2,
                    bits: 50
                }
            ])
        );
        // Infinite buffers never drop.
        let mut sink = CohortQueue::new(BufferCapacity::Infinite, 0, false);
        sink.deposit(0, u64::MAX / 2, 0).expect("deposit");
        assert_eq!(sink.drop_new_overflow(0).expect("drop"), 0);
    }

    // -----------------------------------------------------------------
    // March semantics
    // -----------------------------------------------------------------

    /// The snapshot a policy sees excludes terminal self-stores AND the
    /// current step's receipts (one-hop-per-step): B's receipt from
    /// step 0 appears only in the step-1 snapshot, and the ground
    /// self-store never appears at all.
    #[test]
    fn snapshot_excludes_self_stores_and_current_step_receipts() {
        /// Captures every snapshot as sorted entry tuples.
        struct SnapshotProbe {
            inner: TablePolicy,
            seen: Vec<Vec<(usize, NodeId, u64)>>,
        }
        impl RoutingPolicy for SnapshotProbe {
            fn name(&self) -> &'static str {
                "test-probe"
            }
            fn prepare(&mut self, problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
                self.inner.prepare(problem)
            }
            fn step_assignments(
                &mut self,
                step: usize,
                snapshot: &BufferSnapshot,
                problem: &RoutingProblem<'_>,
            ) -> LeibnizResult<Vec<EdgeAssignment>> {
                self.seen.push(
                    snapshot
                        .entries()
                        .map(|(node_index, dest, bits)| (node_index, dest.clone(), bits))
                        .collect(),
                );
                self.inner.step_assignments(step, snapshot, problem)
            }
        }

        let (topology, grid) =
            line_topology(3, finite(100_000, 5_000), finite(100_000, 0), [3_000, 0]);
        let mut policy = SnapshotProbe {
            inner: TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]),
            seen: Vec::new(),
        };
        run_line(&topology, &grid, &mut policy).expect("march should run");

        // Node indices: 0 = gs, 1 = sat-a, 2 = sat-b. The (gs, gs)
        // self-store never appears; the pair keys are stable across
        // steps (zero fills included).
        assert_eq!(
            policy.seen[0],
            vec![(1, node("gs"), 5_000), (2, node("gs"), 0)],
            "step 0: A holds its initial fill, B is empty"
        );
        assert_eq!(
            policy.seen[1],
            vec![(1, node("gs"), 2_000), (2, node("gs"), 3_000)],
            "step 1: B's step-0 receipt becomes forwardable only now"
        );
    }

    /// Live clamping reports the ACTUAL transfers to `observe_step`
    /// (zero-transfer entries preserved, in returned order), and a
    /// receipt is NOT forwardable within its own step.
    #[test]
    fn executed_clamps_reported_to_observe_step() {
        let (topology, grid) = line_topology(
            3,
            finite(100_000, 5_000),
            finite(100_000, 0),
            [3_000, 2_000],
        );
        // Step 0 script: A forwards (clamped by edge capacity), then B
        // tries to forward its SAME-STEP receipt (clamped to 0).
        let mut policy = ScriptedPolicy::new(&[(
            0,
            vec![assignment(0, "gs", 10_000), assignment(1, "gs", 10_000)],
        )]);
        let output = run_line(&topology, &grid, &mut policy).expect("march should run");
        assert_eq!(
            policy.observed[0],
            (0, vec![assignment(0, "gs", 3_000), assignment(1, "gs", 0)]),
            "step 0: A clamped to the edge capacity, B's receipt not forwardable"
        );
        assert_eq!(
            output.edge_series[0].transferred_bits_step,
            vec![3_000, 0, 0]
        );
        assert_eq!(output.edge_series[1].transferred_bits_step, vec![0, 0, 0]);
        // The unscripted step 1 still reports (empty) feedback.
        assert_eq!(policy.observed[1], (1, vec![]));
    }

    /// A malformed assignment is a LOUD validation error naming the
    /// policy and the step — out-of-range edge index and unregistered
    /// destination.
    #[test]
    fn bad_assignment_errors_name_policy_and_step() {
        let (topology, grid) = line_topology(
            4,
            finite(100_000, 5_000),
            finite(100_000, 0),
            [3_000, 2_000],
        );
        let mut out_of_range = ScriptedPolicy::new(&[(1, vec![assignment(7, "gs", 100)])]);
        expect_validation_error(
            run_line(&topology, &grid, &mut out_of_range),
            &["test-scripted", "edge_index 7", "2 edges", "step 1"],
        );
        let mut stranger = ScriptedPolicy::new(&[(2, vec![assignment(0, "nowhere", 100)])]);
        expect_validation_error(
            run_line(&topology, &grid, &mut stranger),
            &[
                "test-scripted",
                "unregistered destination",
                "nowhere",
                "step 2",
            ],
        );
    }

    /// Policy errors propagate loudly from both lifecycle hooks.
    #[test]
    fn policy_errors_propagate() {
        struct FailingPrepare;
        impl RoutingPolicy for FailingPrepare {
            fn name(&self) -> &'static str {
                "test-failing-prepare"
            }
            fn prepare(&mut self, _problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
                Err(LeibnizError::validation("prepare exploded"))
            }
            fn step_assignments(
                &mut self,
                _step: usize,
                _snapshot: &BufferSnapshot,
                _problem: &RoutingProblem<'_>,
            ) -> LeibnizResult<Vec<EdgeAssignment>> {
                Ok(Vec::new())
            }
        }
        struct FailingStep;
        impl RoutingPolicy for FailingStep {
            fn name(&self) -> &'static str {
                "test-failing-step"
            }
            fn prepare(&mut self, _problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
                Ok(())
            }
            fn step_assignments(
                &mut self,
                step: usize,
                _snapshot: &BufferSnapshot,
                _problem: &RoutingProblem<'_>,
            ) -> LeibnizResult<Vec<EdgeAssignment>> {
                Err(LeibnizError::validation(format!("step {step} exploded")))
            }
        }

        let (topology, grid) = line_topology(
            3,
            finite(100_000, 5_000),
            finite(100_000, 0),
            [3_000, 2_000],
        );
        expect_validation_error(
            run_line(&topology, &grid, &mut FailingPrepare),
            &["prepare exploded"],
        );
        expect_validation_error(
            run_line(&topology, &grid, &mut FailingStep),
            &["step 0 exploded"],
        );
    }

    /// An assignment toward an unregistered receiving pair clamps to a
    /// zero transfer (free space 0) — the bits wait VISIBLY at the
    /// sender, conservation intact, never silently teleported.
    #[test]
    fn unregistered_receiver_pair_clamps_to_zero() {
        // B registers NO buffer for "gs": the A -> B hop has nowhere
        // to store the bits.
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
                node_spec(
                    "sat-a",
                    NodeKind::Spacecraft,
                    &[("gs", finite(100_000, 5_000))],
                ),
                node_spec("sat-b", NodeKind::Spacecraft, &[]),
            ],
            edges: vec![
                edge("sat-a", "sat-b", LinkDirection::Crosslink, 3),
                edge("sat-b", "gs", LinkDirection::Downlink, 3),
            ],
            sample_count: 3,
        };
        let grid = EdgeCapacityGrid {
            bits: vec![vec![3_000, 3_000, 0], vec![2_000, 2_000, 0]],
        };
        let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
        let output = run_line(&topology, &grid, &mut policy).expect("march should run");
        assert_eq!(output.edge_series[0].transferred_bits_step, vec![0, 0, 0]);
        assert_eq!(
            output.totals.in_transit_end_bits, 5_000,
            "bits wait visibly"
        );
        assert_eq!(output.totals.delivered_bits, 0);
        assert_eq!(output.totals.dropped_bits, 0);
    }

    /// A single-sample grid records state only: no step follows.
    #[test]
    fn single_sample_grid_records_state_only() {
        let (topology, grid) = line_topology(1, finite(1_000, 123), finite(1_000, 45), [0, 0]);
        let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
        let output = run_line(&topology, &grid, &mut policy).expect("march should run");
        for series in &output.buffer_series {
            assert_eq!(series.fill_bits.len(), 1);
        }
        assert_eq!(output.edge_series[0].transferred_bits_step, vec![0]);
        assert_eq!(output.edge_series[1].transferred_bits_step, vec![0]);
        assert_eq!(output.totals.generated_bits, 0);
        assert_eq!(output.totals.delivered_bits, 0);
        assert_eq!(output.totals.in_transit_end_bits, 123 + 45);
        assert!(policy.observed.is_empty(), "no step, no feedback");
    }

    /// Every march re-guard rejects with a message naming the field.
    #[test]
    fn validation_reguards_reject_naming_the_field() {
        let (topology, grid) =
            line_topology(3, finite(100_000, 0), finite(100_000, 0), [3_000, 2_000]);
        let run = |topology: &NetworkTopology, grid: &EdgeCapacityGrid, step_s: f64| {
            NetworkFlowSim::run(
                &NetworkFlowInput {
                    topology,
                    capacities: grid,
                    contacts: &[],
                    demands: &[],
                    step_s,
                },
                &mut TablePolicy::new(&[]),
            )
        };

        // step_s: zero / negative / NaN.
        for bad_step in [0.0, -1.0, f64::NAN] {
            expect_validation_error(run(&topology, &grid, bad_step), &["step_s"]);
        }

        // sample_count 0.
        let mut empty = topology.clone();
        empty.sample_count = 0;
        expect_validation_error(run(&empty, &grid, 1.0), &["sample_count", ">= 1"]);

        // Capacity grid shape: row count and row length.
        let short_rows = EdgeCapacityGrid {
            bits: vec![vec![0, 0, 0]],
        };
        expect_validation_error(
            run(&topology, &short_rows, 1.0),
            &["capacities.bits", "1 rows", "2 edges"],
        );
        let ragged = EdgeCapacityGrid {
            bits: vec![vec![0, 0, 0], vec![0, 0]],
        };
        expect_validation_error(
            run(&topology, &ragged, 1.0),
            &["capacities.bits[1]", "length (2)", "sample_count (3)"],
        );

        // Edge endpoint registration and self-loops.
        let mut stranger_edge = topology.clone();
        stranger_edge.edges[0].from = node("nowhere");
        expect_validation_error(
            run(&stranger_edge, &grid, 1.0),
            &["edges[0].from", "nowhere", "not a registered"],
        );
        let mut stranger_to = topology.clone();
        stranger_to.edges[1].to = node("nowhere");
        expect_validation_error(
            run(&stranger_to, &grid, 1.0),
            &["edges[1].to", "nowhere", "not a registered"],
        );
        let mut self_loop = topology.clone();
        self_loop.edges[0].to = node("sat-a");
        expect_validation_error(run(&self_loop, &grid, 1.0), &["edges[0]", "self-loop"]);

        // Hand-built invalid buffer spec (public fields) caught by the
        // defensive re-validation.
        let mut bad_buffer = topology.clone();
        bad_buffer.nodes[1].buffers.insert(
            node("gs"),
            BufferSpec {
                capacity: BufferCapacity::FiniteBits(5),
                initial_fill_bits: 6,
            },
        );
        expect_validation_error(
            run(&bad_buffer, &grid, 1.0),
            &["initial_fill_bits", "5 bits"],
        );

        // Above the shared MAX_DATA_FLOW_SAMPLES cap (the re-guard).
        let mut oversize = topology;
        oversize.sample_count = MAX_DATA_FLOW_SAMPLES + 1;
        let oversize_grid = EdgeCapacityGrid {
            bits: vec![vec![0; MAX_DATA_FLOW_SAMPLES + 1]; 2],
        };
        expect_validation_error(
            run(&oversize, &oversize_grid, 1.0),
            &["MAX_DATA_FLOW_SAMPLES", "exceeds"],
        );
    }

    /// Demand re-guards: the checks the march's own accounting relies
    /// on, each naming the demand index and field.
    #[test]
    fn demand_reguards_reject_naming_the_field() {
        use crate::comms::simulation::profile::DataGenerationProfile;

        let (topology, grid) =
            line_topology(3, finite(100_000, 0), finite(100_000, 0), [3_000, 2_000]);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };
        let demand = |origin: &str, destination: &str| TrafficDemand {
            origin: node(origin),
            destination: node(destination),
            generation: generation.clone(),
        };
        let run = |demands: &[TrafficDemand]| {
            NetworkFlowSim::run(
                &NetworkFlowInput {
                    topology: &topology,
                    capacities: &grid,
                    contacts: &[],
                    demands,
                    step_s: 1.0,
                },
                &mut TablePolicy::new(&[]),
            )
        };

        expect_validation_error(
            run(&[demand("nowhere", "gs")]),
            &["demands[0].origin", "nowhere", "not a registered"],
        );
        expect_validation_error(
            run(&[demand("sat-a", "gs"), demand("sat-a", "nowhere")]),
            &["demands[1].destination", "nowhere", "not a registered"],
        );
        expect_validation_error(
            run(&[demand("sat-a", "sat-a")]),
            &["demands[0]", "origin and destination must differ", "sat-a"],
        );
        // sat-b registers no buffer keyed "sat-a".
        expect_validation_error(
            run(&[demand("sat-b", "sat-a")]),
            &[
                "demands[0]",
                "sat-b",
                "buffer keyed by destination",
                "sat-a",
            ],
        );
        // An invalid profile is caught by the defensive re-validation.
        let bad = TrafficDemand {
            origin: node("sat-a"),
            destination: node("gs"),
            generation: DataGenerationProfile::ConstantRate { rate_bps: -5.0 },
        };
        expect_validation_error(run(&[bad]), &["ConstantRate", "rate_bps"]);
    }

    /// Bit-identical replay (the REQUIRED determinism invariant): two
    /// independent marches of the same inputs compare equal with `==`.
    #[test]
    fn deterministic_replay_bit_identical() {
        let build = || {
            let (topology, grid) =
                line_topology(10, finite(50_000, 12_345), finite(4_000, 0), [3_000, 2_000]);
            let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
            run_line(&topology, &grid, &mut policy).expect("march should run")
        };
        assert_eq!(build(), build(), "replay must be bit-identical");
    }
}
