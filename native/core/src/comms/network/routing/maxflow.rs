//! Min-cost/max-flow routing over the time-expanded graph (N3 v1
//! routing policy, plan DOMAIN layer — no `Context`, no RNG):
//! throughput-optimal plans computed in `prepare` and replayed by
//! `step_assignments`.
//!
//! FROZEN time-expanded model (implementers MUST NOT diverge):
//! - MAIN vertices `(node, i)` for `i in 0..n` — where bits reside and
//!   depart — plus, for every non-destination node registering a
//!   non-zero `(node, dest)` buffer, ENTRY vertices `(node, i)` gating
//!   what crosses the sample boundary INTO the node;
//! - transmission arcs `main(u, i) -> entry(v, i + 1)` (straight to
//!   `main(v, i + 1)` when `v` IS the destination — deliveries land in
//!   the terminal self-store) with capacity `capacities.bits[e][i]`,
//!   cost 1 — arrival at `i + 1` matches the march's ONE-HOP-PER-STEP
//!   rule BY CONSTRUCTION (bits received during step `i` are
//!   forwardable at `i + 1`). An edge whose head registers no (or a
//!   zero) `(head, dest)` buffer gets NO arc (the march's free-space
//!   clamp holds such transfers at zero), and the destination's
//!   terminal self-store never transmits;
//! - storage arcs `main(u, i) -> entry(u, i + 1)` per buffered node,
//!   uncapacitated, cost 1 — every time-advancing arc costs one step,
//!   so path cost equals delivery latency in steps EXACTLY;
//! - boundary arcs `entry(u, i) -> main(u, i)`, capacity = the
//!   `(u, dest)` buffer capacity (`u64::MAX` for `Infinite`), cost 0:
//!   bits HELD across a boundary plus bits ARRIVING over it together
//!   never exceed the buffer — exactly the march's fill-at-sample
//!   bound, so the plan is feasible bit for bit, with NO pass-through
//!   headroom assumption;
//! - per-demand source arcs `supersource -> main(origin, i)` with
//!   capacity `graph::generated_bits_for_step` (the ONE shared
//!   generation home — identical integers to the march), cost 0 —
//!   generated bits bypass the boundary arc exactly like the march's
//!   same-step pass-through deposit;
//! - per-buffer initial-fill source arcs `supersource -> main(u, 0)`
//!   with capacity `initial_fill_bits`, cost 0 — the march seeds fills
//!   as `gen_step = 0` cohorts, and the model routes them identically
//!   (fills in the destination's own self-store are terminal: no arc);
//! - sink arcs `main(dest, i) -> supersink`, cost 0.
//!
//! FROZEN commodity rule (documented, not hidden): single-commodity
//! min-cost max-flow PER DESTINATION in ascending destination `NodeId`
//! order — the destinations are the demand destinations UNION every
//! registered node's buffer key carrying a non-zero initial fill —
//! each run consuming the residual transmission capacities of the
//! previous; jointly-optimal multi-commodity routing is NOT claimed in
//! v1 (single-destination networks, the milestone oracles, are exactly
//! optimal).
//!
//! Algorithm: successive shortest augmenting paths (Dijkstra, all
//! costs non-negative, `u64` capacities, exact `i128`/`u128` cost
//! accumulation), deterministic tie-breaks by vertex index. A problem
//! whose arc count exceeds [`MAX_TIME_EXPANDED_ARCS`] is rejected via
//! `LeibnizError::validation` naming `sim_step_s`/`sample_count` —
//! never silently degraded. Same-step directed transfer cycles are
//! CANCELLED cost-neutrally out of each destination run (storage arcs
//! cost 1 exactly like transmission arcs, so the SSP optimum may
//! legitimately carry crossed same-step flows; the cancelled plan is
//! an equal-cost optimum with identical net balances — see
//! `cancel_transfer_cycles`). Each step of the plan is ordered ascending
//! destination, then DOWNSTREAM-FIRST within the destination
//! (descending topological rank of the sending node over the step's
//! transfer DAG, ties by ascending edge index): a relay's departure
//! executes before its same-step arrival, so the march's live
//! free-space clamp sees exactly the model's boundary occupancy and
//! the plan replays with a NO-OP re-clamp even on zero-headroom relay
//! buffers (asserted in tests).
//!
//! Model boundary (documented, not hidden): sink arcs are
//! uncapacitated — a FINITE destination self-store is clamped by the
//! march, not the model (the milestone oracles use the Infinite sink
//! convention).
//!
//! FROZEN N3 conventions restated: INTEGER BITS (`bits_per_step` in
//! `comms/network/channel.rs` is the single rounding point — capacity
//! and generation are consumed pre-lowered, never re-rounded); errors
//! via `LeibnizError::validation` naming the field, never silent
//! clamps; fully deterministic (`BTreeMap` everywhere, no RNG, no
//! `HashMap`) — bit-identical replay is a REQUIRED test invariant.

use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::{
    comms::network::{
        graph,
        node::{BufferCapacity, NodeId},
        routing::{BufferSnapshot, EdgeAssignment, RoutingPolicy, RoutingProblem},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Guard on the time-expanded graph size: a problem whose arc count
/// exceeds this is rejected loudly (`LeibnizError::validation` naming
/// `sim_step_s`/`sample_count`) — never silently degraded.
///
/// SCAFFOLD-FROZEN N3 const (owner: P4-routing-maxflow).
pub const MAX_TIME_EXPANDED_ARCS: usize = 5_000_000;

/// Min-cost/max-flow routing policy over the time-expanded graph (the
/// FROZEN model and commodity rule in the module header).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P4-routing-maxflow — private
/// state/plan fields are the owner's to define).
#[derive(Debug, Default)]
pub struct MinCostMaxFlowPolicy {
    /// The precomputed per-step plan (`plan[i]` = the assignments for
    /// step `i`, ordered ascending destination then downstream-first
    /// within the destination — deterministic; the march executes in
    /// this order so a relay's departure precedes its same-step
    /// arrival). `None` until [`RoutingPolicy::prepare`] runs.
    plan: Option<Vec<Vec<EdgeAssignment>>>,
}

impl MinCostMaxFlowPolicy {
    /// Build a min-cost/max-flow policy (the plan is computed by
    /// [`RoutingPolicy::prepare`]).
    pub fn new() -> Self {
        Self::default()
    }
}

impl RoutingPolicy for MinCostMaxFlowPolicy {
    /// SCAFFOLD-FROZEN policy name (march errors and cross-package
    /// tests reference it).
    fn name(&self) -> &'static str {
        "min-cost-max-flow"
    }

    /// Compute the full per-step forwarding plan (the FROZEN model and
    /// commodity rule in the module header): per destination in
    /// ascending `NodeId` order, build the time-expanded graph over the
    /// residual transmission capacities, run successive-shortest-path
    /// min-cost max-flow, and decompose the transmission-arc flows into
    /// per-step `EdgeAssignment`s.
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the field: a non-finite or
    /// non-positive `step_s`, a capacity grid whose shape disagrees
    /// with the topology (defensive re-checks — the march validates the
    /// same inputs at its own boundary first), a demand whose origin or
    /// destination is unregistered or self-addressed, a time-expanded
    /// arc count above [`MAX_TIME_EXPANDED_ARCS`] (naming
    /// `sim_step_s`/`sample_count`), and any
    /// `graph::generated_bits_for_step` rejection (propagated loudly).
    fn prepare(&mut self, problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
        self.plan = Some(compute_plan(problem)?);
        Ok(())
    }

    /// Replay the prepared plan: the step's precomputed assignment
    /// slice (feasible by construction — the march's defensive re-clamp
    /// is a no-op).
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` when called before
    /// [`RoutingPolicy::prepare`] or with a step at/after the plan's
    /// sample count — never a silent empty answer.
    fn step_assignments(
        &mut self,
        step: usize,
        _snapshot: &BufferSnapshot,
        _problem: &RoutingProblem<'_>,
    ) -> LeibnizResult<Vec<EdgeAssignment>> {
        let Some(plan) = &self.plan else {
            return Err(LeibnizError::validation(
                "min-cost-max-flow step_assignments called before prepare — the march \
                 calls prepare exactly once before the first step",
            ));
        };
        let Some(assignments) = plan.get(step) else {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow step_assignments step {step} is out of range for the \
                 prepared plan's sample_count {}",
                plan.len()
            )));
        };
        Ok(assignments.clone())
    }
}

// ---------------------------------------------------------------------
// Plan construction (prepare)
// ---------------------------------------------------------------------

/// Defensive problem re-checks + the FROZEN per-destination runs, then
/// the per-step plan decomposition (ascending destination, then
/// downstream-first within the destination — deterministic; the
/// ordering keeps the march's live free-space clamp a no-op even on
/// zero-headroom relay buffers).
fn compute_plan(problem: &RoutingProblem<'_>) -> LeibnizResult<Vec<Vec<EdgeAssignment>>> {
    let topology = problem.topology;
    let n = topology.sample_count;

    // Defensive re-checks (the march validates the same inputs at its
    // own boundary first; this seam still rejects loudly, never trusts
    // — the repo's defense-in-depth precedent).
    if !problem.step_s.is_finite() || problem.step_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "min-cost-max-flow step_s must be finite and > 0, got {}",
            problem.step_s
        )));
    }
    if n == 0 {
        return Err(LeibnizError::validation(
            "min-cost-max-flow topology sample_count must be >= 1, got 0",
        ));
    }
    if problem.capacities.bits.len() != topology.edges.len() {
        return Err(LeibnizError::validation(format!(
            "min-cost-max-flow capacities.bits must carry one row per topology edge \
             ({} edges), got {} rows",
            topology.edges.len(),
            problem.capacities.bits.len()
        )));
    }
    for (e, row) in problem.capacities.bits.iter().enumerate() {
        if row.len() != n {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow capacities.bits[{e}] length {} must equal the \
                 topology sample_count {n}",
                row.len()
            )));
        }
    }
    // Edge endpoint indices (registered by topology construction; a
    // hand-built topology that skipped `NetworkTopology::new` rejects
    // loudly here rather than panicking downstream).
    let mut edge_ends = Vec::with_capacity(topology.edges.len());
    for (e, edge) in topology.edges.iter().enumerate() {
        let (Some(from), Some(to)) = (
            topology.node_index(&edge.from),
            topology.node_index(&edge.to),
        ) else {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow edges[{e}] from \"{}\" / to \"{}\" must both be \
                 registered topology nodes",
                edge.from, edge.to
            )));
        };
        edge_ends.push((from, to));
    }
    // Demand endpoint indices (the P1 `validate_demands` rules the plan
    // depends on for safe indexing, re-checked loudly).
    let mut demand_origins = Vec::with_capacity(problem.demands.len());
    for (k, demand) in problem.demands.iter().enumerate() {
        let Some(origin) = topology.node_index(&demand.origin) else {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow demands[{k}] origin \"{}\" must be a registered \
                 topology node",
                demand.origin
            )));
        };
        if topology.node_index(&demand.destination).is_none() {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow demands[{k}] destination \"{}\" must be a \
                 registered topology node",
                demand.destination
            )));
        }
        if demand.origin == demand.destination {
            return Err(LeibnizError::validation(format!(
                "min-cost-max-flow demands[{k}] origin must differ from destination, \
                 both are \"{}\"",
                demand.origin
            )));
        }
        demand_origins.push(origin);
    }

    // FROZEN commodity order: distinct destinations ascending NodeId —
    // the demand destinations UNION every registered node's buffer key
    // carrying a non-zero initial fill (the march seeds fills as
    // gen_step-0 cohorts; the model routes them identically). A fill
    // keyed by an unregistered id or sitting in the destination's own
    // self-store is inert here — those bits wait/stay visibly, exactly
    // like the march.
    let mut destinations: BTreeSet<&NodeId> = problem
        .demands
        .iter()
        .map(|demand| &demand.destination)
        .collect();
    for node in &topology.nodes {
        for (dest, spec) in &node.buffers {
            if spec.initial_fill_bits > 0 && node.id != *dest && topology.node_index(dest).is_some()
            {
                destinations.insert(dest);
            }
        }
    }

    guard_arc_count(problem, &destinations)?;

    // Residual transmission capacities: each destination run consumes
    // what the previous runs routed (the FROZEN sequencing rule).
    let mut residual_tx = problem.capacities.bits.clone();
    // Accumulated flows keyed `(step, edge_index, destination)` —
    // BTreeMap so the per-step plan comes out already sorted ascending
    // `(edge_index, destination)`.
    let mut flows: BTreeMap<(usize, usize, NodeId), u64> = BTreeMap::new();

    for destination in destinations {
        let run_flows = run_destination(
            problem,
            &edge_ends,
            &demand_origins,
            destination,
            &residual_tx,
        )?;
        // Group the run's transfers per step and CANCEL same-step
        // directed transfer cycles ([`cancel_transfer_cycles`]): the
        // SSP optimum legitimately contains crossed/cyclic same-step
        // flows (storage arcs also cost 1, so exchanging a cycle for
        // storage is cost-NEUTRAL — both are members of the min-cost
        // optimum set), and the march needs the cycle-free
        // representative. Cancelling BEFORE the residual subtraction
        // returns the circulation's capacity to later destination runs.
        let mut step_transfers: BTreeMap<usize, Vec<(usize, u64)>> = BTreeMap::new();
        for ((step, edge_index), bits) in run_flows {
            step_transfers
                .entry(step)
                .or_default()
                .push((edge_index, bits));
        }
        for (step, transfers) in step_transfers {
            for (edge_index, bits) in
                cancel_transfer_cycles(transfers, &edge_ends, topology.nodes.len())
            {
                // The solver never exceeds the residual capacity it was
                // built from (and cancellation only shrinks transfers);
                // the subtraction cannot underflow.
                residual_tx[edge_index][step] -= bits;
                flows.insert((step, edge_index, destination.clone()), bits);
            }
        }
    }

    // Per-step decomposition, ordered for the march's SEQUENTIAL
    // execution: ascending destination, then downstream-first within
    // the destination — a relay's departure executes before its
    // same-step arrival, so the live free-space clamp sees exactly the
    // model's boundary occupancy (feasible even on zero-headroom
    // buffers).
    let mut per_step: Vec<BTreeMap<NodeId, Vec<(usize, u64)>>> = vec![BTreeMap::new(); n];
    for ((step, edge_index, destination), bits) in flows {
        per_step[step]
            .entry(destination)
            .or_default()
            .push((edge_index, bits));
    }
    let mut plan = Vec::with_capacity(n);
    for step_flows in per_step {
        let mut assignments = Vec::new();
        for (destination, edge_bits) in step_flows {
            let ordered = order_downstream_first(edge_bits, &edge_ends, topology.nodes.len())?;
            for (edge_index, bits) in ordered {
                assignments.push(EdgeAssignment {
                    edge_index,
                    destination: destination.clone(),
                    bits,
                });
            }
        }
        plan.push(assignments);
    }
    Ok(plan)
}

/// Order one step's single-destination transfers DOWNSTREAM-FIRST:
/// topologically rank the nodes of the step's transfer DAG (Kahn's
/// algorithm, smallest node index first — deterministic) and emit the
/// transfers by DESCENDING rank of their sending node (ties by
/// ascending edge index), so every relay's departure executes before
/// its same-step arrival deposits.
///
/// Same-step directed transfer cycles were already removed by
/// [`cancel_transfer_cycles`] when the destination run's flows were
/// accepted (a min-cost optimum MAY contain them — storage arcs cost 1
/// exactly like transmission arcs, so a cycle exchanges cost-neutrally
/// for storage and the SSP tie-breaks can pick either representative),
/// which makes the ranking total; a remaining cycle is an internal
/// invariant breach, rejected loudly (never reordered silently into an
/// infeasible plan).
fn order_downstream_first(
    edge_bits: Vec<(usize, u64)>,
    edge_ends: &[(usize, usize)],
    node_count: usize,
) -> LeibnizResult<Vec<(usize, u64)>> {
    let mut in_degree = vec![0_usize; node_count];
    let mut adjacency: Vec<Vec<usize>> = vec![Vec::new(); node_count];
    let mut touched = vec![false; node_count];
    for &(edge_index, _) in &edge_bits {
        let (from, to) = edge_ends[edge_index];
        adjacency[from].push(to);
        in_degree[to] += 1;
        touched[from] = true;
        touched[to] = true;
    }
    // Kahn with a BTreeSet ready set: smallest node index settles
    // first — fully deterministic ranks.
    let mut ready: BTreeSet<usize> = (0..node_count)
        .filter(|&u| touched[u] && in_degree[u] == 0)
        .collect();
    let mut rank = vec![usize::MAX; node_count];
    let mut next_rank = 0_usize;
    while let Some(&u) = ready.iter().next() {
        ready.remove(&u);
        rank[u] = next_rank;
        next_rank += 1;
        for &v in &adjacency[u] {
            in_degree[v] -= 1;
            if in_degree[v] == 0 {
                ready.insert(v);
            }
        }
    }
    if touched
        .iter()
        .enumerate()
        .any(|(u, &was_touched)| was_touched && rank[u] == usize::MAX)
    {
        return Err(LeibnizError::runtime(
            "min-cost-max-flow step plan contains a directed transfer cycle — \
             impossible for a min-cost flow over cost-1 transmission arcs; internal \
             solver invariant breach",
        ));
    }
    let mut ordered = edge_bits;
    ordered.sort_by_key(|&(edge_index, _)| {
        (std::cmp::Reverse(rank[edge_ends[edge_index].0]), edge_index)
    });
    Ok(ordered)
}

/// Cancel same-step directed transfer cycles out of one (step,
/// destination) flow set, keeping every node's NET transfer balance —
/// and therefore every boundary buffer occupancy, the delivered
/// volume, and the conservation identity — EXACTLY unchanged: for each
/// directed cycle in the node-space transfer multigraph, subtract the
/// cycle's minimum bits from every edge on it (the bits then simply
/// stay put for the step — feasible always: storage arcs are
/// uncapacitated, and reducing a transfer never violates capacity).
///
/// WHY cycles are legitimate solver output (not an invariant breach):
/// storage arcs cost 1 exactly like transmission arcs, so exchanging a
/// crossed pair (`a -> b` and `b -> a` in one step) for two storage
/// steps is cost-NEUTRAL — both representatives are min-cost optima,
/// and the SSP solver's deterministic tie-breaks can produce the
/// cyclic one. The march, however, needs the cycle-free representative
/// (its sequential per-step execution ranks senders downstream-first,
/// which requires a DAG). Cost neutrality also means the cancelled
/// plan is still a min-cost optimum.
///
/// Fully deterministic: cycles are located by an iterative ascending
/// three-color DFS over adjacency lists built in flow order (ascending
/// edge index — the `BTreeMap` accumulation order), and each
/// cancellation zeroes at least one transfer, so the loop terminates
/// after at most `edge_bits.len()` rounds. Zeroed transfers are
/// dropped from the returned set.
fn cancel_transfer_cycles(
    mut edge_bits: Vec<(usize, u64)>,
    edge_ends: &[(usize, usize)],
    node_count: usize,
) -> Vec<(usize, u64)> {
    loop {
        // Adjacency of the POSITIVE transfers, slot-indexed into
        // `edge_bits` (parallel edges stay distinct), built in
        // ascending slot order — deterministic DFS visitation.
        let mut adjacency: Vec<Vec<usize>> = vec![Vec::new(); node_count];
        for (slot, &(edge_index, bits)) in edge_bits.iter().enumerate() {
            if bits > 0 {
                adjacency[edge_ends[edge_index].0].push(slot);
            }
        }
        let Some(cycle_slots) = find_transfer_cycle(&adjacency, edge_ends, &edge_bits, node_count)
        else {
            break;
        };
        // The cycle's bottleneck; subtracting it zeroes at least one
        // transfer and leaves every cycle node's net balance unchanged
        // (one incoming and one outgoing cycle edge each shrink by the
        // same amount).
        let bottleneck = cycle_slots
            .iter()
            .map(|&slot| edge_bits[slot].1)
            .min()
            .unwrap_or(0);
        for &slot in &cycle_slots {
            edge_bits[slot].1 -= bottleneck;
        }
    }
    edge_bits.retain(|&(_, bits)| bits > 0);
    edge_bits
}

/// One directed cycle of the positive-transfer multigraph as the slots
/// (into `edge_bits`) of its edges, or `None` when the graph is
/// acyclic. Iterative three-color DFS, start nodes ascending, children
/// in adjacency order (ascending slot) — fully deterministic; the
/// first back edge found closes the reported cycle.
fn find_transfer_cycle(
    adjacency: &[Vec<usize>],
    edge_ends: &[(usize, usize)],
    edge_bits: &[(usize, u64)],
    node_count: usize,
) -> Option<Vec<usize>> {
    // 0 = unvisited, 1 = on the current DFS path, 2 = fully explored.
    let mut color = vec![0_u8; node_count];
    for start in 0..node_count {
        if color[start] != 0 {
            continue;
        }
        // The explicit DFS stack: (node, next child cursor); the slot
        // taken to reach stack[k + 1] from stack[k] sits in
        // path_slots[k] (always exactly one shorter than the stack).
        let mut stack: Vec<(usize, usize)> = vec![(start, 0)];
        let mut path_slots: Vec<usize> = Vec::new();
        color[start] = 1;
        while let Some(&(node, cursor)) = stack.last() {
            if let Some(&slot) = adjacency[node].get(cursor) {
                stack.last_mut().expect("stack is non-empty").1 += 1;
                let next = edge_ends[edge_bits[slot].0].1;
                match color[next] {
                    0 => {
                        color[next] = 1;
                        stack.push((next, 0));
                        path_slots.push(slot);
                    }
                    1 => {
                        // Back edge: the path from `next`'s stack
                        // position plus this slot closes the cycle.
                        let position = stack
                            .iter()
                            .position(|&(on_path, _)| on_path == next)
                            .expect("a gray node is always on the DFS path");
                        let mut cycle = path_slots[position..].to_vec();
                        cycle.push(slot);
                        return Some(cycle);
                    }
                    _ => {}
                }
            } else {
                color[node] = 2;
                stack.pop();
                path_slots.pop();
            }
        }
    }
    None
}

/// The FROZEN arc-count guard, computed STRUCTURALLY (before any graph
/// or generation volume is built): per destination run the model
/// defines `edges * (n - 1)` transmission arcs, `buffered_nodes *
/// (n - 1)` storage arcs plus the same count of boundary arcs,
/// `demands_to_destination * (n - 1)` source arcs, at most
/// `buffered_nodes` initial-fill source arcs, and `n` sink arcs —
/// summed over every run with checked arithmetic and rejected loudly
/// above [`MAX_TIME_EXPANDED_ARCS`].
fn guard_arc_count(
    problem: &RoutingProblem<'_>,
    destinations: &BTreeSet<&NodeId>,
) -> LeibnizResult<()> {
    let topology = problem.topology;
    let n = topology.sample_count;
    let steps = n - 1; // n >= 1 checked by the caller.

    let overflow = || {
        LeibnizError::validation(format!(
            "min-cost-max-flow time-expanded arc count overflows usize — reduce \
             sample_count (sample_count {n}, coarser sim_step_s) or the topology size"
        ))
    };
    let mut total_arcs: usize = 0;
    for destination in destinations {
        let buffered_nodes = topology
            .nodes
            .iter()
            .filter(|node| node.buffers.contains_key(*destination))
            .count();
        let sources = problem
            .demands
            .iter()
            .filter(|demand| &demand.destination == *destination)
            .count();
        // Storage + boundary arcs: two per buffered node per step.
        let per_step = topology
            .edges
            .len()
            .checked_add(buffered_nodes.checked_mul(2).ok_or_else(overflow)?)
            .and_then(|arcs| arcs.checked_add(sources))
            .ok_or_else(overflow)?;
        let run_arcs = per_step
            .checked_mul(steps)
            .and_then(|arcs| arcs.checked_add(n))
            .and_then(|arcs| arcs.checked_add(buffered_nodes))
            .ok_or_else(overflow)?;
        total_arcs = total_arcs.checked_add(run_arcs).ok_or_else(overflow)?;
    }
    if total_arcs > MAX_TIME_EXPANDED_ARCS {
        return Err(LeibnizError::validation(format!(
            "min-cost-max-flow time-expanded arc count {total_arcs} exceeds \
             MAX_TIME_EXPANDED_ARCS ({MAX_TIME_EXPANDED_ARCS}) — reduce sample_count \
             (sample_count {n}; a coarser sim_step_s), the edge count, or the demand \
             count; never silently degraded"
        )));
    }
    Ok(())
}

/// One FROZEN single-commodity run: build the time-expanded graph for
/// `destination` over the residual transmission capacities, solve
/// min-cost max-flow, and read the transmission-arc flows back as
/// `(step, edge_index) -> bits`.
fn run_destination(
    problem: &RoutingProblem<'_>,
    edge_ends: &[(usize, usize)],
    demand_origins: &[usize],
    destination: &NodeId,
    residual_tx: &[Vec<u64>],
) -> LeibnizResult<BTreeMap<(usize, usize), u64>> {
    let topology = problem.topology;
    let n = topology.sample_count;
    let node_count = topology.nodes.len();
    let dest_index = topology
        .node_index(destination)
        .expect("run destinations are registered (checked by the caller)");
    // Per-node buffer capacity for THIS destination (None = no
    // `(u, dest)` buffer: the march can neither hold nor receive bits
    // there, so the model gives the node no entry).
    let buffer_caps: Vec<Option<u64>> = topology
        .nodes
        .iter()
        .map(|node| {
            node.buffers
                .get(destination)
                .map(|spec| match spec.capacity {
                    BufferCapacity::Infinite => u64::MAX,
                    BufferCapacity::FiniteBits(bits) => bits,
                })
        })
        .collect();
    // ENTRY vertex slots: one per non-destination node with a non-zero
    // buffer — the boundary gate charging held + arriving bits against
    // the buffer capacity (a zero-capacity buffer receives nothing:
    // treated exactly like an unregistered one).
    let mut entry_slot: Vec<Option<usize>> = vec![None; node_count];
    let mut entry_count = 0_usize;
    for (u, cap) in buffer_caps.iter().enumerate() {
        if u != dest_index && matches!(cap, Some(bits) if *bits > 0) {
            entry_slot[u] = Some(entry_count);
            entry_count += 1;
        }
    }
    // Vertex layout: main (node u, sample i) = u * n + i, then the
    // entry vertices slot * n + i, then supersource, then supersink.
    let main = |u: usize, i: usize| u * n + i;
    let entry = |slot: usize, i: usize| (node_count + slot) * n + i;
    let source = (node_count + entry_count) * n;
    let sink = source + 1;
    let mut graph_builder = MinCostFlowGraph::new(source + 2);

    // Transmission arcs main(u, i) -> entry(v, i + 1) (main(v, i + 1)
    // when v IS the destination), capacity = the RESIDUAL per-step
    // edge bits, cost 1. Zero-capacity arcs, arcs into a node that can
    // never receive for this destination, and arcs out of the terminal
    // self-store carry nothing — skipped (the arc-count guard already
    // counted them structurally).
    let mut tx_handles: Vec<(usize, usize, usize)> = Vec::new();
    for (e, &(from, to)) in edge_ends.iter().enumerate() {
        if from == dest_index {
            continue; // The destination self-store is terminal.
        }
        if to != dest_index && entry_slot[to].is_none() {
            continue; // No (to, dest) buffer: nothing can ever arrive.
        }
        for (i, &cap) in residual_tx[e].iter().enumerate().take(n - 1) {
            if cap > 0 {
                let head_vertex = if to == dest_index {
                    main(to, i + 1)
                } else {
                    entry(entry_slot[to].expect("checked above"), i + 1)
                };
                let handle = graph_builder.add_arc(main(from, i), head_vertex, cap, 1);
                tx_handles.push((e, i, handle));
            }
        }
    }
    // Storage arcs main(u, i) -> entry(u, i + 1) (uncapacitated, cost
    // 1) and boundary arcs entry(u, i) -> main(u, i) (capacity = the
    // buffer capacity, cost 0): bits held across a boundary and bits
    // arriving over it share the ONE capacity gate — the march's
    // fill-at-sample bound, bit for bit.
    for (u, slot) in entry_slot.iter().enumerate() {
        let Some(slot) = *slot else { continue };
        let cap = buffer_caps[u].expect("entry slots exist only for buffered nodes");
        for i in 0..n - 1 {
            graph_builder.add_arc(main(u, i), entry(slot, i + 1), u64::MAX, 1);
            graph_builder.add_arc(entry(slot, i + 1), main(u, i + 1), cap, 0);
        }
    }
    // Per-demand source arcs supersource -> main(origin, i), capacity
    // = graph::generated_bits_for_step (the ONE shared generation home
    // — identical integers to the march; the march never evaluates the
    // final sample, so neither does the model), cost 0 — generation
    // bypasses the boundary arc exactly like the march's same-step
    // pass-through deposit.
    for (k, demand) in problem.demands.iter().enumerate() {
        if &demand.destination != destination {
            continue;
        }
        let origin = demand_origins[k];
        for i in 0..n - 1 {
            let generated = graph::generated_bits_for_step(demand, i, problem.step_s)?;
            if generated > 0 {
                graph_builder.add_arc(source, main(origin, i), generated, 0);
            }
        }
    }
    // Initial-fill source arcs supersource -> main(u, 0), capacity =
    // initial_fill_bits, cost 0: the march seeds fills as gen_step-0
    // cohorts already inside the buffer at sample 0 (fill <= capacity
    // is P1-validated), so they bypass the boundary arc; a fill in the
    // destination's own self-store is terminal — no arc.
    for (u, node) in topology.nodes.iter().enumerate() {
        if u == dest_index {
            continue;
        }
        if let Some(spec) = node.buffers.get(destination)
            && spec.initial_fill_bits > 0
        {
            graph_builder.add_arc(source, main(u, 0), spec.initial_fill_bits, 0);
        }
    }
    // Sink arcs main(dest, i) -> supersink, cost 0, uncapacitated (the
    // destination self-store accepts deliveries; the march clamps a
    // finite self-store — the oracles use the Infinite sink convention).
    for i in 0..n {
        graph_builder.add_arc(main(dest_index, i), sink, u64::MAX, 0);
    }

    graph_builder.solve(source, sink)?;

    // Read the transmission flows back: flow = built capacity minus the
    // remaining residual capacity on the forward arc.
    let mut run_flows = BTreeMap::new();
    for (e, i, handle) in tx_handles {
        let flow = graph_builder.flow(handle);
        if flow > 0 {
            run_flows.insert((i, e), flow);
        }
    }
    Ok(run_flows)
}

// ---------------------------------------------------------------------
// Min-cost max-flow core (successive shortest augmenting paths)
// ---------------------------------------------------------------------

/// One residual arc of the flow graph (forward arcs carry the model
/// capacity; reverse arcs start at 0 and grow as flow augments).
#[derive(Debug, Clone, Copy)]
struct FlowArc {
    /// Head vertex.
    to: usize,
    /// Remaining residual capacity, whole bits.
    cap: u64,
    /// Arc cost (+1/0 forward, -1/0 reverse) — `i64` so reverse arcs
    /// negate exactly; reduced costs stay non-negative via potentials.
    cost: i64,
    /// Index of the paired reverse arc in `arcs`.
    rev: usize,
}

/// Deterministic min-cost max-flow over an explicit residual graph:
/// successive shortest augmenting paths with Dijkstra + Johnson
/// potentials (all model costs non-negative), `u64` capacities, `u128`
/// distance accumulation and exact `i128` path-cost accumulation
/// (reverse arcs carry negative costs), ties broken by ascending
/// vertex index — no RNG, no `HashMap`; identical inputs replay
/// bit-identically.
#[derive(Debug)]
struct MinCostFlowGraph {
    /// Arc storage; paired forward/reverse arcs at adjacent indices.
    arcs: Vec<FlowArc>,
    /// Per-vertex arc indices, in deterministic insertion order.
    adjacency: Vec<Vec<usize>>,
    /// Original forward capacities, indexed like `arcs` (flow readback:
    /// `original - residual`).
    original_caps: Vec<u64>,
}

impl MinCostFlowGraph {
    fn new(vertex_count: usize) -> Self {
        Self {
            arcs: Vec::new(),
            adjacency: vec![Vec::new(); vertex_count],
            original_caps: Vec::new(),
        }
    }

    /// Add a forward arc (and its zero-capacity reverse pair),
    /// returning the forward arc's handle for flow readback.
    fn add_arc(&mut self, from: usize, to: usize, cap: u64, cost: i64) -> usize {
        let forward = self.arcs.len();
        self.arcs.push(FlowArc {
            to,
            cap,
            cost,
            rev: forward + 1,
        });
        self.arcs.push(FlowArc {
            to: from,
            cap: 0,
            cost: -cost,
            rev: forward,
        });
        self.adjacency[from].push(forward);
        self.adjacency[to].push(forward + 1);
        self.original_caps.push(cap);
        self.original_caps.push(0);
        forward
    }

    /// Flow routed through the forward arc `handle`.
    fn flow(&self, handle: usize) -> u64 {
        // Residual never exceeds the original capacity; cannot
        // underflow.
        self.original_caps[handle] - self.arcs[handle].cap
    }

    /// Successive shortest augmenting paths from `source` to `sink`:
    /// repeat Dijkstra over reduced costs (non-negative by the
    /// potential invariant), saturate the bottleneck, update
    /// potentials. Returns `(total_flow, total_cost)` — the cost is the
    /// exact `u128` sum of `bits * path_cost` (path cost == delivery
    /// latency in steps, every arc advancing one step).
    fn solve(&mut self, source: usize, sink: usize) -> LeibnizResult<(u64, u128)> {
        let vertex_count = self.adjacency.len();
        let mut potential: Vec<u128> = vec![0; vertex_count];
        let mut total_flow: u64 = 0;
        let mut total_cost: u128 = 0;

        loop {
            // Dijkstra over reduced costs; deterministic: the heap
            // orders by (distance, vertex index) and predecessors only
            // update on STRICT improvement over a fixed arc order.
            let mut dist: Vec<Option<u128>> = vec![None; vertex_count];
            let mut prev_arc: Vec<Option<usize>> = vec![None; vertex_count];
            let mut heap: BinaryHeap<std::cmp::Reverse<(u128, usize)>> = BinaryHeap::new();
            dist[source] = Some(0);
            heap.push(std::cmp::Reverse((0, source)));
            while let Some(std::cmp::Reverse((d, u))) = heap.pop() {
                if dist[u] != Some(d) {
                    continue; // Stale heap entry.
                }
                for &arc_index in &self.adjacency[u] {
                    let arc = self.arcs[arc_index];
                    if arc.cap == 0 {
                        continue;
                    }
                    // Reduced cost = cost + pot[u] - pot[to]: >= 0 for
                    // every residual arc (the Johnson invariant, kept
                    // by the potential update below), so the i128 ->
                    // u128 conversion is exact and Dijkstra applies.
                    let reduced =
                        arc.cost as i128 + potential[u] as i128 - potential[arc.to] as i128;
                    debug_assert!(reduced >= 0, "reduced cost must stay non-negative");
                    let candidate = d + reduced as u128;
                    if dist[arc.to].is_none_or(|best| candidate < best) {
                        dist[arc.to] = Some(candidate);
                        prev_arc[arc.to] = Some(arc_index);
                        heap.push(std::cmp::Reverse((candidate, arc.to)));
                    }
                }
            }
            if dist[sink].is_none() {
                return Ok((total_flow, total_cost)); // No augmenting path left.
            }
            // Potentials absorb the found distances (reached vertices
            // only — unreached vertices stay unreachable: no residual
            // arc from the reached set points at them, and
            // augmentations only touch path arcs inside the reached
            // set).
            for (u, d) in dist.iter().enumerate() {
                if let Some(d) = d {
                    potential[u] += d;
                }
            }
            // Bottleneck along the predecessor chain.
            let mut bottleneck = u64::MAX;
            let mut v = sink;
            while v != source {
                let arc_index = prev_arc[v].expect("path vertices carry a predecessor");
                bottleneck = bottleneck.min(self.arcs[arc_index].cap);
                v = self.arcs[self.arcs[arc_index].rev].to;
            }
            // Augment: subtract on forward arcs, add on reverses.
            let mut v = sink;
            // Real (unreduced) path cost, accumulated in i128: a
            // residual REVERSE arc on the path carries a NEGATIVE cost
            // (flow cancellation), so partial sums may dip below zero
            // — only the TOTAL is guaranteed non-negative (every model
            // cost is >= 0). Never accumulated unsigned.
            let mut path_cost: i128 = 0;
            while v != source {
                let arc_index = prev_arc[v].expect("path vertices carry a predecessor");
                self.arcs[arc_index].cap -= bottleneck;
                let rev = self.arcs[arc_index].rev;
                self.arcs[rev].cap += bottleneck;
                path_cost += i128::from(self.arcs[arc_index].cost);
                v = self.arcs[rev].to;
            }
            let path_cost = u128::try_from(path_cost).map_err(|_| {
                LeibnizError::runtime(format!(
                    "min-cost-max-flow augmenting path cost {path_cost} is negative — \
                     impossible with non-negative model arc costs; internal solver \
                     invariant breach"
                ))
            })?;
            total_flow = total_flow.checked_add(bottleneck).ok_or_else(|| {
                LeibnizError::validation(
                    "min-cost-max-flow total flow overflows u64 — the generation \
                     volumes exceed the integer-bit accounting range",
                )
            })?;
            // bits <= u64::MAX and path cost <= arc count: the u128
            // product/sum cannot wrap.
            total_cost += bottleneck as u128 * path_cost;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::comms::{
        link::budget::LinkDirection,
        network::{
            channel::DirectedChannel,
            graph::{EdgeCapacityGrid, NetworkNodeSpec, NetworkTopology, TrafficDemand},
            node::{BufferSpec, NodeKind},
        },
        simulation::profile::DataGenerationProfile,
    };

    fn node_id(name: &str) -> NodeId {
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
    // MinCostFlowGraph — the deterministic SSP core
    // -----------------------------------------------------------------

    /// Hand-computed optimum on a tiny series-parallel graph: max flow
    /// saturates both paths, min cost routes as much as possible over
    /// the cheap one — exact `==` on flow, cost, and per-arc flows.
    #[test]
    fn solver_max_flow_and_min_cost_exact() {
        // 0 = S, 3 = T; cheap path S->1->T (cap 10), expensive path
        // S->2->T (cap 10, cost 3 on the middle arc).
        let mut g = MinCostFlowGraph::new(4);
        let s1 = g.add_arc(0, 1, 10, 0);
        let s2 = g.add_arc(0, 2, 10, 0);
        let a1 = g.add_arc(1, 3, 10, 1);
        let a2 = g.add_arc(2, 3, 10, 3);
        let (flow, cost) = g.solve(0, 3).expect("solve should succeed");
        assert_eq!(flow, 20, "max flow saturates both paths");
        assert_eq!(cost, 40, "min cost is exact: 10 * 1 + 10 * 3");
        assert_eq!(g.flow(s1), 10);
        assert_eq!(g.flow(s2), 10);
        assert_eq!(g.flow(a1), 10);
        assert_eq!(g.flow(a2), 10);
    }

    /// The cheap path is preferred while capacity lasts; only the
    /// overflow rides the expensive path (successive SHORTEST paths).
    #[test]
    fn solver_prefers_cheap_path_first() {
        // S=0 -> 1 -> T=3 cost 1 cap 5; S -> 2 -> T cost 2 cap 10;
        // supply 8 (source arcs capped at 8 total).
        let mut g = MinCostFlowGraph::new(4);
        let cheap_in = g.add_arc(0, 1, 8, 0);
        let cheap = g.add_arc(1, 3, 5, 1);
        let dear_in = g.add_arc(0, 2, 8, 0);
        let dear = g.add_arc(2, 3, 10, 2);
        let (flow, cost) = g.solve(0, 3).expect("solve should succeed");
        assert_eq!(flow, 13, "5 cheap + 8 expensive");
        assert_eq!(cost, 21, "5 * 1 + 8 * 2");
        assert_eq!(g.flow(cheap), 5, "cheap path saturated first");
        assert_eq!(g.flow(cheap_in), 5);
        assert_eq!(g.flow(dear), 8);
        assert_eq!(g.flow(dear_in), 8);
    }

    /// A graph needing a residual (reverse-arc) rerouting step: the
    /// first shortest path takes the diagonal; the second augmentation
    /// must push flow BACK over it — the classic max-flow certificate.
    #[test]
    fn solver_reroutes_over_reverse_arcs() {
        // The 4-vertex diamond with a diagonal: S=0, A=1, B=2, T=3.
        // S->A (1), S->B (1), A->T (1), B->T (1), A->B (1); all cost 1
        // except the diagonal cost 0 — the first path S->A->B->T (cost
        // 2 via the cheap diagonal) blocks both A->B endpoints, so the
        // solver must cancel the diagonal to reach flow 2.
        let mut g = MinCostFlowGraph::new(4);
        let sa = g.add_arc(0, 1, 1, 1);
        let sb = g.add_arc(0, 2, 1, 1);
        let at = g.add_arc(1, 3, 1, 1);
        let bt = g.add_arc(2, 3, 1, 1);
        let ab = g.add_arc(1, 2, 1, 0);
        let (flow, cost) = g.solve(0, 3).expect("solve should succeed");
        assert_eq!(flow, 2, "max flow needs the rerouting step");
        assert_eq!(cost, 4, "2 disjoint cost-2 paths after cancellation");
        assert_eq!(g.flow(sa), 1);
        assert_eq!(g.flow(sb), 1);
        assert_eq!(g.flow(at), 1);
        assert_eq!(g.flow(bt), 1);
        assert_eq!(g.flow(ab), 0, "the diagonal cancels to zero");
    }

    /// Cancellation over a NEGATIVE-cost reverse arc: the cheapest
    /// first path rides a cost-1 diagonal, so the second augmentation
    /// traverses its cost-(-1) reverse — the partial path-cost sum
    /// dips below zero mid-walk (the regression that overflowed the
    /// old unsigned accumulation and panicked under overflow checks).
    #[test]
    fn solver_cancels_over_negative_cost_reverse_arcs() {
        // S=0, A=1, B=2, T=3. First shortest path S->A->B->T costs
        // 0 + 1 + 0 = 1 and saturates the diagonal; the only second
        // path is S->B (2), reverse A->B (-1), A->T (2) — cost 3.
        let mut g = MinCostFlowGraph::new(4);
        let sa = g.add_arc(0, 1, 1, 0);
        let ab = g.add_arc(1, 2, 1, 1);
        let bt = g.add_arc(2, 3, 1, 0);
        let sb = g.add_arc(0, 2, 1, 2);
        let at = g.add_arc(1, 3, 1, 2);
        let (flow, cost) = g.solve(0, 3).expect("solve should succeed");
        assert_eq!(flow, 2, "max flow needs the cancellation step");
        assert_eq!(cost, 4, "1 (first path) + 3 (cancelling path)");
        assert_eq!(g.flow(sa), 1);
        assert_eq!(g.flow(sb), 1);
        assert_eq!(g.flow(at), 1);
        assert_eq!(g.flow(bt), 1);
        assert_eq!(g.flow(ab), 0, "the cost-1 diagonal cancels to zero");
    }

    /// Deterministic replay: two identical solver runs produce
    /// identical flows and cost (bit-identical — the REQUIRED
    /// invariant), including through equal-cost ties.
    #[test]
    fn solver_deterministic_replay_through_ties() {
        let build_and_solve = || {
            // Two equal-cost equal-capacity parallel paths: a genuine
            // tie the vertex-index tie-break must settle identically
            // every run.
            let mut g = MinCostFlowGraph::new(4);
            let p1 = g.add_arc(0, 1, 7, 1);
            let p2 = g.add_arc(0, 2, 7, 1);
            let q1 = g.add_arc(1, 3, 7, 1);
            let q2 = g.add_arc(2, 3, 7, 1);
            let outcome = g.solve(0, 3).expect("solve should succeed");
            (outcome, g.flow(p1), g.flow(p2), g.flow(q1), g.flow(q2))
        };
        assert_eq!(
            build_and_solve(),
            build_and_solve(),
            "replay must be bit-identical"
        );
    }

    // -----------------------------------------------------------------
    // prepare — guards and error paths that precede any P1 seam call
    // -----------------------------------------------------------------

    /// Hand-built literal topology (unit tests exercise the policy's
    /// DEFENSIVE re-checks, so they bypass `NetworkTopology::new` on
    /// purpose — the integration file builds through the validated
    /// constructor).
    fn line_topology(n: usize, edge_caps: &[(usize, usize, f64)]) -> NetworkTopology {
        // 3 nodes a (sc) -> b (sc) -> g (gs); buffers for destination g
        // everywhere plus g's self-store.
        let buffer = |bits: u64| {
            BufferSpec::new(BufferCapacity::FiniteBits(bits), 0).expect("buffer spec builds")
        };
        let mut a_buffers = BTreeMap::new();
        a_buffers.insert(node_id("g"), buffer(1_000_000));
        let mut b_buffers = BTreeMap::new();
        b_buffers.insert(node_id("g"), buffer(1_000_000));
        let mut g_buffers = BTreeMap::new();
        g_buffers.insert(
            node_id("g"),
            BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec builds"),
        );
        let names = ["a", "b", "g"];
        let edges = edge_caps
            .iter()
            .map(|&(from, to, rate_bps)| DirectedChannel {
                from: node_id(names[from]),
                to: node_id(names[to]),
                direction: if to == 2 {
                    LinkDirection::Downlink
                } else {
                    LinkDirection::Crosslink
                },
                rate_bps: vec![rate_bps; n],
                closed: vec![true; n],
            })
            .collect();
        NetworkTopology {
            nodes: vec![
                NetworkNodeSpec {
                    id: node_id("a"),
                    kind: NodeKind::Spacecraft,
                    buffers: a_buffers,
                },
                NetworkNodeSpec {
                    id: node_id("b"),
                    kind: NodeKind::Spacecraft,
                    buffers: b_buffers,
                },
                NetworkNodeSpec {
                    id: node_id("g"),
                    kind: NodeKind::GroundStation,
                    buffers: g_buffers,
                },
            ],
            edges,
            sample_count: n,
        }
    }

    fn burst_demand(bits_at_step0: f64, step_s: f64) -> TrafficDemand {
        TrafficDemand {
            origin: node_id("a"),
            destination: node_id("g"),
            generation: DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(0.0, bits_at_step0 / step_s), (step_s, 0.0)],
            },
        }
    }

    fn zero_grid(edges: usize, n: usize) -> EdgeCapacityGrid {
        EdgeCapacityGrid {
            bits: vec![vec![0; n]; edges],
        }
    }

    /// The arc-count guard rejects loudly naming `sample_count` and
    /// `sim_step_s` BEFORE any graph is built — never silently
    /// degraded. 6 destinations x 10 edges x (100_000 - 1) transmission
    /// arcs alone exceed the cap.
    #[test]
    fn prepare_rejects_arc_count_above_guard() {
        let n = 100_000;
        let names = ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"];
        let infinite = BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec builds");
        let nodes: Vec<NetworkNodeSpec> = names
            .iter()
            .map(|name| {
                // Every node buffers every destination (self-store
                // included) — registration only, capacities inert here.
                let buffers: BTreeMap<NodeId, BufferSpec> =
                    names.iter().map(|dest| (node_id(dest), infinite)).collect();
                NetworkNodeSpec {
                    id: node_id(name),
                    kind: NodeKind::Spacecraft,
                    buffers,
                }
            })
            .collect();
        let edges: Vec<DirectedChannel> = (0..10)
            .map(|e| DirectedChannel {
                from: node_id(names[e]),
                to: node_id(names[(e + 1) % 10]),
                direction: LinkDirection::Crosslink,
                rate_bps: vec![0.0; n],
                closed: vec![false; n],
            })
            .collect();
        let topology = NetworkTopology {
            nodes,
            edges,
            sample_count: n,
        };
        let capacities = zero_grid(10, n);
        let demands: Vec<TrafficDemand> = names[..6]
            .iter()
            .map(|dest| TrafficDemand {
                origin: node_id(names[9]),
                destination: node_id(dest),
                generation: DataGenerationProfile::ConstantRate { rate_bps: 1.0 },
            })
            .collect();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = MinCostMaxFlowPolicy::new();
        expect_validation_error(
            policy.prepare(&problem),
            &[
                "min-cost-max-flow",
                "MAX_TIME_EXPANDED_ARCS",
                "sample_count 100000",
                "sim_step_s",
                "never silently degraded",
            ],
        );
    }

    /// Defensive shape re-checks reject loudly naming the field: bad
    /// step_s, a capacity grid with the wrong row count or row length,
    /// and demands with unregistered or self-addressed endpoints.
    #[test]
    fn prepare_rejects_malformed_problems() {
        fn problem<'a>(
            topology: &'a NetworkTopology,
            capacities: &'a EdgeCapacityGrid,
            demands: &'a [TrafficDemand],
            step_s: f64,
        ) -> RoutingProblem<'a> {
            RoutingProblem {
                topology,
                capacities,
                contacts: &[],
                demands,
                step_s,
            }
        }
        fn demand_between(origin: &str, destination: &str) -> TrafficDemand {
            TrafficDemand {
                origin: node_id(origin),
                destination: node_id(destination),
                generation: DataGenerationProfile::ConstantRate { rate_bps: 1.0 },
            }
        }

        let n = 4;
        let topology = line_topology(n, &[(0, 1, 100.0), (1, 2, 100.0)]);
        let capacities = zero_grid(2, n);
        let demands = [burst_demand(100.0, 1.0)];

        for bad_step in [f64::NAN, 0.0, -1.0] {
            expect_validation_error(
                MinCostMaxFlowPolicy::new().prepare(&problem(
                    &topology,
                    &capacities,
                    &demands,
                    bad_step,
                )),
                &["min-cost-max-flow", "step_s", "> 0"],
            );
        }
        let wrong_rows = zero_grid(1, n);
        expect_validation_error(
            MinCostMaxFlowPolicy::new().prepare(&problem(&topology, &wrong_rows, &demands, 1.0)),
            &["capacities.bits", "2 edges", "1 rows"],
        );
        let wrong_len = EdgeCapacityGrid {
            bits: vec![vec![0; n], vec![0; n - 1]],
        };
        expect_validation_error(
            MinCostMaxFlowPolicy::new().prepare(&problem(&topology, &wrong_len, &demands, 1.0)),
            &["capacities.bits[1]", "sample_count 4"],
        );
        let unregistered_origin = [demand_between("zz", "g")];
        expect_validation_error(
            MinCostMaxFlowPolicy::new().prepare(&problem(
                &topology,
                &capacities,
                &unregistered_origin,
                1.0,
            )),
            &["demands[0]", "origin", "zz", "registered"],
        );
        let unregistered_dest = [demand_between("a", "zz")];
        expect_validation_error(
            MinCostMaxFlowPolicy::new().prepare(&problem(
                &topology,
                &capacities,
                &unregistered_dest,
                1.0,
            )),
            &["demands[0]", "destination", "zz", "registered"],
        );
        let self_addressed = [demand_between("a", "a")];
        expect_validation_error(
            MinCostMaxFlowPolicy::new().prepare(&problem(
                &topology,
                &capacities,
                &self_addressed,
                1.0,
            )),
            &["demands[0]", "origin must differ from destination"],
        );
    }

    /// `step_assignments` before `prepare` and beyond the plan's sample
    /// count reject loudly naming the policy — never a silent empty
    /// answer.
    #[test]
    fn step_assignments_rejects_unprepared_and_out_of_range() {
        let n = 3;
        let topology = line_topology(n, &[(0, 1, 100.0), (1, 2, 100.0)]);
        let capacities = zero_grid(2, n);
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 1.0,
        };
        let snapshot = BufferSnapshot::new(BTreeMap::new());

        let mut unprepared = MinCostMaxFlowPolicy::new();
        expect_validation_error(
            unprepared.step_assignments(0, &snapshot, &problem),
            &["min-cost-max-flow", "before prepare"],
        );

        let mut prepared = MinCostMaxFlowPolicy::new();
        prepared
            .prepare(&problem)
            .expect("empty-demand prepare should succeed");
        for step in 0..n {
            assert_eq!(
                prepared
                    .step_assignments(step, &snapshot, &problem)
                    .expect("in-range step should succeed"),
                Vec::new(),
                "no demands => empty plan at step {step}"
            );
        }
        expect_validation_error(
            prepared.step_assignments(n, &snapshot, &problem),
            &["min-cost-max-flow", "out of range", "sample_count 3"],
        );
    }

    /// `name` is the SCAFFOLD-FROZEN policy identifier.
    #[test]
    fn policy_name_is_frozen() {
        assert_eq!(MinCostMaxFlowPolicy::new().name(), "min-cost-max-flow");
    }
}
