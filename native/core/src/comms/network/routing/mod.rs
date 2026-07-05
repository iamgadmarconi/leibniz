//! Routing seam (N3, plan DOMAIN layer — no `Context`, no RNG): the
//! [`RoutingPolicy`] strategy trait every v1 policy implements
//! ([`GreedyPolicy`], [`MinCostMaxFlowPolicy`],
//! [`ContactGraphRoutingPolicy`]) plus the borrowed problem/snapshot/
//! assignment types the netflow march exchanges with a policy.
//!
//! THIS TRAIT IS THE MILESTONE'S CENTRAL FROZEN SEAM — the shapes here
//! are SCAFFOLD-FROZEN (owner: P3-routing-seam-and-greedy finishes docs
//! and unit tests) and MUST NOT change during parallel implementation.
//!
//! FROZEN N3 conventions restated (the shared contract; the march
//! semantics live in `comms/network/netflow.rs`):
//! - INTEGER BITS everywhere; `bits_per_step`
//!   (`comms/network/channel.rs`) is the SINGLE rounding point (edge
//!   capacity via `graph::lower_capacities`, generation via
//!   `graph::generated_bits_for_step` — nowhere else).
//! - ONE-HOP-PER-STEP: bits received during step `i` become
//!   forwardable at `i + 1` (matching the max-flow time-expanded arcs
//!   `(u, i) -> (v, i + 1)`); bits GENERATED during step `i` ARE
//!   forwardable at the origin the same step (the N1 pass-through
//!   rule). The [`BufferSnapshot`] a policy sees already encodes this.
//! - Assignments are executed by the march IN RETURNED ORDER with live
//!   clamping (remaining edge capacity, remaining forwardable bits,
//!   remaining destination free space); `observe_step` feeds back the
//!   ACTUAL clamped transfers (the CGR volume bookkeeping hook).
//! - `prepare` is called ONCE before the march (max-flow/CGR
//!   precompute their plans; greedy builds its distance table).
//! - Errors via `LeibnizError::validation` naming the field (the march
//!   names `policy.name()` and the step on a bad assignment), never
//!   silent clamps of INVALID input; fully deterministic (`BTreeMap`
//!   everywhere, no RNG, no `HashMap`) — bit-identical replay is a
//!   REQUIRED test invariant.

use std::collections::BTreeMap;

use crate::{
    comms::network::{
        graph::{Contact, EdgeCapacityGrid, NetworkTopology, TrafficDemand},
        node::NodeId,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub mod cgr;
pub mod greedy;
pub mod maxflow;

pub use cgr::{CgrRouteSummary, ContactGraphRoutingPolicy};
pub use greedy::GreedyPolicy;
pub use maxflow::MinCostMaxFlowPolicy;

/// Borrowed view of one routing problem: the validated P1 topology
/// artifacts plus the march step (everything a policy may consult —
/// policies consume ONLY these scheduled/lowered inputs, never
/// recompute geometry or closure).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P3-routing-seam-and-greedy).
#[derive(Debug, Clone, Copy)]
pub struct RoutingProblem<'a> {
    /// The validated topology (nodes, edges, shared sample count).
    pub topology: &'a NetworkTopology,
    /// Per-edge/per-step whole-bit capacities
    /// (`graph::lower_capacities`).
    pub capacities: &'a EdgeCapacityGrid,
    /// The scheduled contact plan (`graph::contact_plan`) — the CGR
    /// route table's input.
    pub contacts: &'a [Contact],
    /// The validated traffic demands.
    pub demands: &'a [TrafficDemand],
    /// Sim march step, seconds (grid time is `start + i * step_s` as
    /// the PRODUCT).
    pub step_s: f64,
}

/// The resolved endpoint indices [`validate_problem_shape`] hands back
/// alongside its validation: everything a caller needs to index the
/// topology infallibly afterwards.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ProblemShape {
    /// `(from_index, to_index)` per topology edge, parallel to
    /// `topology.edges` — resolved ONCE here (the single endpoint
    /// resolution home; callers never re-run per-edge `node_index`
    /// loops).
    pub edge_endpoints: Vec<(usize, usize)>,
    /// Origin node index per demand, parallel to `problem.demands`.
    pub demand_origins: Vec<usize>,
}

/// The ONE defensive problem-shape validation shared by every routing
/// policy's `prepare` AND the netflow march boundary (the C6
/// defense-in-depth precedent — upstream constructors validate first,
/// these seams still reject loudly, never trust): the capacity grid
/// carries one row per topology edge and one entry per sample, every
/// edge endpoint resolves to a registered node, and every demand's
/// endpoints resolve and differ. Every rejection is
/// `LeibnizError::validation` prefixed with the caller's `actor` so a
/// multi-policy run stays diagnosable.
pub(crate) fn validate_problem_shape(
    problem: &RoutingProblem<'_>,
    actor: &str,
) -> LeibnizResult<ProblemShape> {
    let topology = problem.topology;
    if problem.capacities.bits.len() != topology.edges.len() {
        return Err(LeibnizError::validation(format!(
            "{actor} capacities.bits must carry one row per topology edge ({} edges), \
             got {} rows",
            topology.edges.len(),
            problem.capacities.bits.len()
        )));
    }
    for (e, row) in problem.capacities.bits.iter().enumerate() {
        if row.len() != topology.sample_count {
            return Err(LeibnizError::validation(format!(
                "{actor} capacities.bits[{e}] length {} must equal the topology \
                 sample_count {}",
                row.len(),
                topology.sample_count
            )));
        }
    }
    let mut edge_endpoints = Vec::with_capacity(topology.edges.len());
    for (e, edge) in topology.edges.iter().enumerate() {
        let Some(from_index) = topology.node_index(&edge.from) else {
            return Err(LeibnizError::validation(format!(
                "{actor} edges[{e}].from \"{}\" is not a registered topology node",
                edge.from
            )));
        };
        let Some(to_index) = topology.node_index(&edge.to) else {
            return Err(LeibnizError::validation(format!(
                "{actor} edges[{e}].to \"{}\" is not a registered topology node",
                edge.to
            )));
        };
        edge_endpoints.push((from_index, to_index));
    }
    let mut demand_origins = Vec::with_capacity(problem.demands.len());
    for (k, demand) in problem.demands.iter().enumerate() {
        let Some(origin_index) = topology.node_index(&demand.origin) else {
            return Err(LeibnizError::validation(format!(
                "{actor} demands[{k}].origin \"{}\" is not a registered topology node",
                demand.origin
            )));
        };
        if topology.node_index(&demand.destination).is_none() {
            return Err(LeibnizError::validation(format!(
                "{actor} demands[{k}].destination \"{}\" is not a registered topology \
                 node",
                demand.destination
            )));
        }
        if demand.origin == demand.destination {
            return Err(LeibnizError::validation(format!(
                "{actor} demands[{k}] origin and destination must differ, got \"{}\" \
                 for both",
                demand.origin
            )));
        }
        demand_origins.push(origin_index);
    }
    Ok(ProblemShape {
        edge_endpoints,
        demand_origins,
    })
}

/// The ONE `step_assignments`-before-`prepare` lifecycle rejection
/// every policy shares — never a silent empty answer.
pub(crate) fn before_prepare_error(actor: &str) -> LeibnizError {
    LeibnizError::validation(format!(
        "{actor} step_assignments called before prepare — the march calls prepare \
         exactly once before the first step"
    ))
}

/// The ONE out-of-range-step lifecycle rejection every policy shares.
pub(crate) fn step_out_of_range_error(
    actor: &str,
    step: usize,
    sample_count: usize,
) -> LeibnizError {
    LeibnizError::validation(format!(
        "{actor} step_assignments step {step} is out of range for the prepared \
         sample_count {sample_count}"
    ))
}

/// THE ONE routable-destination rule (FROZEN, shared by the max-flow
/// and CGR policies — formerly two divergent "frozen" copies): the
/// destination set is the demand destinations UNION every registered
/// node's NON-SELF buffer key carrying a NON-ZERO initial fill, keyed
/// by ascending `NodeId` with the resolved node index.
///
/// The tighter fill-and-non-self filter is safe for BOTH policies: a
/// buffer key with zero initial fill and no demand can never hold a
/// bit addressed to that destination (bits exist only from demands or
/// initial fills), and a fill in the destination's own self-store is
/// terminal — routes toward such destinations are provably
/// undeliverable work, pruned identically by both. A fill keyed by an
/// UNREGISTERED id is inert here — those bits wait/stay visibly,
/// exactly like the march.
///
/// # Errors
///
/// `LeibnizError::validation` naming the demand when its destination
/// is not a registered node (the callers validate demands first — the
/// defensive re-check never trusts silently).
pub(crate) fn routable_destinations<'a>(
    problem: &RoutingProblem<'a>,
) -> LeibnizResult<BTreeMap<&'a NodeId, usize>> {
    let topology = problem.topology;
    let mut destinations: BTreeMap<&'a NodeId, usize> = BTreeMap::new();
    for (k, demand) in problem.demands.iter().enumerate() {
        let Some(dest_index) = topology.node_index(&demand.destination) else {
            return Err(LeibnizError::validation(format!(
                "network routable destinations demands[{k}].destination \"{}\" is not \
                 a registered topology node",
                demand.destination
            )));
        };
        destinations.insert(&demand.destination, dest_index);
    }
    for node in &topology.nodes {
        for (dest, spec) in &node.buffers {
            if spec.initial_fill_bits > 0
                && node.id != *dest
                && let Some(dest_index) = topology.node_index(dest)
            {
                destinations.entry(dest).or_insert(dest_index);
            }
        }
    }
    Ok(destinations)
}

/// Step-start forwardable bits per `(node_index, destination)` handed
/// to [`RoutingPolicy::step_assignments`]: step-start fills PLUS this
/// step's generated bits at the origin (the N1 pass-through rule);
/// bits received during the CURRENT step are NOT included (the
/// one-hop-per-step store-and-forward rule).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P3-routing-seam-and-greedy).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BufferSnapshot {
    /// Forwardable whole bits keyed by `(node_index, destination)`
    /// (`BTreeMap` — deterministic ascending iteration: node index,
    /// then destination id).
    forwardable: BTreeMap<(usize, NodeId), u64>,
}

impl BufferSnapshot {
    /// Wrap the per-`(node_index, destination)` forwardable-bit map
    /// (built by the netflow march each step).
    pub fn new(forwardable: BTreeMap<(usize, NodeId), u64>) -> Self {
        Self { forwardable }
    }

    /// Forwardable whole bits at `node_index` addressed to `dest`
    /// (0 when the pair carries nothing this step).
    pub fn forwardable_bits(&self, node_index: usize, dest: &NodeId) -> u64 {
        self.forwardable
            .get(&(node_index, dest.clone()))
            .copied()
            .unwrap_or(0)
    }

    /// Deterministic iteration over every `(node_index, destination,
    /// forwardable_bits)` entry, ascending `(node index, destination
    /// id)` — exactly the FROZEN greedy visitation order.
    pub fn entries(&self) -> impl Iterator<Item = (usize, &NodeId, u64)> {
        self.forwardable
            .iter()
            .map(|((node_index, dest), &bits)| (*node_index, dest, bits))
    }
}

/// One forwarding assignment a policy returns: move `bits` of traffic
/// addressed to `destination` over edge `edge_index` this step. The
/// march executes assignments IN RETURNED ORDER with live clamping;
/// an out-of-range `edge_index` or unregistered `destination` is a
/// LOUD validation error naming the policy and step.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P3-routing-seam-and-greedy).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdgeAssignment {
    /// Edge to move the bits over (index into the topology's edges).
    pub edge_index: usize,
    /// FINAL destination of the moved bits (the per-destination buffer
    /// key at both edge ends).
    pub destination: NodeId,
    /// Requested whole bits (the march clamps live: remaining edge
    /// capacity, remaining forwardable bits, remaining free space).
    pub bits: u64,
}

/// The routing strategy seam (SCAFFOLD-FROZEN N3 trait, owner:
/// P3-routing-seam-and-greedy — THE central frozen seam of the
/// milestone; signatures MUST NOT change during parallel
/// implementation).
///
/// Lifecycle, driven by `netflow::NetworkFlowSim::run`:
/// 1. [`Self::prepare`] ONCE before the march (max-flow/CGR precompute
///    their plans; greedy builds its distance table);
/// 2. per sample `i`: [`Self::step_assignments`] with the step's
///    [`BufferSnapshot`]; the march executes the returned assignments
///    in order with live clamping;
/// 3. [`Self::observe_step`] with the ACTUAL clamped transfers (the
///    CGR volume-bookkeeping feedback hook; default no-op).
pub trait RoutingPolicy {
    /// Stable policy name, used in LOUD march errors and reports.
    fn name(&self) -> &'static str;

    /// Called ONCE before the march with the full problem view —
    /// precompute plans/tables here.
    fn prepare(&mut self, problem: &RoutingProblem<'_>) -> LeibnizResult<()>;

    /// Forwarding assignments for step `step` given the step's
    /// forwardable snapshot; executed by the march IN RETURNED ORDER
    /// with live clamping.
    fn step_assignments(
        &mut self,
        step: usize,
        snapshot: &BufferSnapshot,
        problem: &RoutingProblem<'_>,
    ) -> LeibnizResult<Vec<EdgeAssignment>>;

    /// Feedback with the ACTUAL clamped transfers executed for step
    /// `step` (default no-op; CGR decrements contact residual volumes
    /// here).
    fn observe_step(&mut self, _step: usize, _executed: &[EdgeAssignment]) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{
        link::budget::LinkDirection,
        network::{
            channel::DirectedChannel,
            graph::{EdgeCapacityGrid, NetworkNodeSpec, NetworkTopology},
            node::NodeKind,
        },
    };

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("test node id is non-empty")
    }

    fn snapshot(entries: &[(usize, &str, u64)]) -> BufferSnapshot {
        BufferSnapshot::new(
            entries
                .iter()
                .map(|&(node_index, dest, bits)| ((node_index, node(dest)), bits))
                .collect(),
        )
    }

    /// Minimal hand-built 2-node problem (struct literals — the seam
    /// tests stay independent of the P1 constructor; the fields are
    /// public by design). Only the borrow shapes matter here.
    fn two_node_fixture() -> (NetworkTopology, EdgeCapacityGrid) {
        let topology = NetworkTopology {
            nodes: vec![
                NetworkNodeSpec {
                    id: node("sc-1"),
                    kind: NodeKind::Spacecraft,
                    buffers: BTreeMap::new(),
                },
                NetworkNodeSpec {
                    id: node("gs-1"),
                    kind: NodeKind::GroundStation,
                    buffers: BTreeMap::new(),
                },
            ],
            edges: vec![DirectedChannel {
                from: node("sc-1"),
                to: node("gs-1"),
                direction: LinkDirection::Downlink,
                rate_bps: vec![1.0e6, 1.0e6],
                closed: vec![true, false],
            }],
            sample_count: 2,
        };
        let capacities = EdgeCapacityGrid {
            bits: vec![vec![100, 0]],
        };
        (topology, capacities)
    }

    /// `forwardable_bits` reads the map entry exactly and defaults to
    /// 0 for a pair that carries nothing this step.
    #[test]
    fn forwardable_bits_reads_the_map_and_defaults_to_zero() {
        let snap = snapshot(&[(0, "gs-1", 42), (1, "gs-1", 0)]);
        assert_eq!(snap.forwardable_bits(0, &node("gs-1")), 42);
        assert_eq!(snap.forwardable_bits(1, &node("gs-1")), 0);
        // Absent pairs — unknown node index or destination — are 0.
        assert_eq!(snap.forwardable_bits(2, &node("gs-1")), 0);
        assert_eq!(snap.forwardable_bits(0, &node("sc-9")), 0);
    }

    /// `entries` iterates ascending `(node index, destination id)` —
    /// the FROZEN greedy visitation order — regardless of insertion
    /// order (the BTreeMap determinism guarantee).
    #[test]
    fn entries_iterate_ascending_node_index_then_destination() {
        let snap = snapshot(&[
            (1, "gs-2", 4),
            (0, "gs-2", 2),
            (1, "gs-1", 3),
            (0, "gs-1", 1),
        ]);
        let order: Vec<(usize, String, u64)> = snap
            .entries()
            .map(|(node_index, dest, bits)| (node_index, dest.to_string(), bits))
            .collect();
        assert_eq!(
            order,
            vec![
                (0, "gs-1".to_string(), 1),
                (0, "gs-2".to_string(), 2),
                (1, "gs-1".to_string(), 3),
                (1, "gs-2".to_string(), 4),
            ]
        );
    }

    /// Bit-identical replay of the seam types themselves: snapshots
    /// and assignments built twice from the same inputs compare equal
    /// with `==`.
    #[test]
    fn snapshot_and_assignment_replay_is_bit_identical() {
        let build_snapshot = || snapshot(&[(0, "gs-1", 7), (1, "gs-1", 9)]);
        assert_eq!(build_snapshot(), build_snapshot());

        let build_assignment = || EdgeAssignment {
            edge_index: 3,
            destination: node("gs-1"),
            bits: 128,
        };
        assert_eq!(build_assignment(), build_assignment());
    }

    /// A scripted policy driven through `&mut dyn RoutingPolicy` (the
    /// march's view): the lifecycle order holds, the returned
    /// assignments pass through untouched, and the DEFAULT
    /// `observe_step` is a no-op that disturbs no policy state.
    #[test]
    fn scripted_policy_drives_through_the_trait_object() {
        struct ScriptedPolicy {
            prepare_calls: usize,
            seen_steps: Vec<usize>,
            script: Vec<EdgeAssignment>,
        }

        impl RoutingPolicy for ScriptedPolicy {
            fn name(&self) -> &'static str {
                "scripted-test"
            }

            fn prepare(&mut self, _problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
                self.prepare_calls += 1;
                Ok(())
            }

            fn step_assignments(
                &mut self,
                step: usize,
                snapshot: &BufferSnapshot,
                _problem: &RoutingProblem<'_>,
            ) -> LeibnizResult<Vec<EdgeAssignment>> {
                self.seen_steps.push(step);
                // Scripted: forward exactly the snapshot's sc-1 fill.
                assert_eq!(snapshot.forwardable_bits(0, &node("gs-1")), 64);
                Ok(self.script.clone())
            }

            // observe_step deliberately NOT overridden: this test
            // exercises the trait's default no-op body.
        }

        let (topology, capacities) = two_node_fixture();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let script = vec![EdgeAssignment {
            edge_index: 0,
            destination: node("gs-1"),
            bits: 64,
        }];
        let mut scripted = ScriptedPolicy {
            prepare_calls: 0,
            seen_steps: Vec::new(),
            script: script.clone(),
        };
        let policy: &mut dyn RoutingPolicy = &mut scripted;

        policy.prepare(&problem).expect("scripted prepare succeeds");
        let executed = policy
            .step_assignments(0, &snapshot(&[(0, "gs-1", 64)]), &problem)
            .expect("scripted step succeeds");
        assert_eq!(executed, script, "assignments pass through untouched");
        policy.observe_step(0, &executed);

        assert_eq!(scripted.prepare_calls, 1, "prepare is called once");
        assert_eq!(scripted.seen_steps, vec![0]);
        assert_eq!(
            scripted.script, script,
            "the default observe_step touches no policy state"
        );
    }
}
