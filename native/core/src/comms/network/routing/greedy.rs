//! Greedy monotone-progress forwarding (N3 v1 routing policy, plan
//! DOMAIN layer — no `Context`, no RNG).
//!
//! FROZEN v1 forwarding rule (fully deterministic — implementers MUST
//! NOT diverge):
//! - `prepare` caches `topology.active_hop_distances()` (BFS over the
//!   ever-ACTIVE edge set — non-zero whole-bit capacity on a closed
//!   sample, the `contact_plan` run-membership rule — the static
//!   distance table; an ever-closed edge with zero capacity at every
//!   sample never shortens a distance it cannot serve);
//! - at each step, iterate nodes ascending node index, destinations
//!   ascending `NodeId`; forward the FULL forwardable amount over
//!   CLOSED outgoing edges taken in ascending
//!   `(hop_distance(edge.to, dest), edge_index)` order, ONLY over
//!   edges with `hop_distance(edge.to, dest)` STRICTLY less than
//!   `hop_distance(node, dest)` (monotone progress — no routing
//!   loops), splitting across edges up to each edge's remaining step
//!   capacity (tracked locally so requested bits are already
//!   capacity-feasible);
//! - unreachable destinations (`None` distance) get NO assignments —
//!   bits wait (visible as in-transit, never silent). A destination
//!   that is not a registered topology node has no distance row at all
//!   and is treated exactly the same way: its bits wait.
//!
//! FROZEN N3 conventions restated: INTEGER BITS (`bits_per_step` in
//! `comms/network/channel.rs` is the single rounding point — this
//! policy only consumes the lowered `EdgeCapacityGrid`);
//! ONE-HOP-PER-STEP (the snapshot already encodes it); errors via
//! `LeibnizError::validation` naming the field, never silent clamps;
//! fully deterministic — bit-identical replay is a REQUIRED test
//! invariant.

use crate::{
    comms::network::routing::{BufferSnapshot, EdgeAssignment, RoutingPolicy, RoutingProblem},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The static per-march tables [`RoutingPolicy::prepare`] caches: the
/// FROZEN hop-distance table (`topology.active_hop_distances()` — BFS
/// over the ever-ACTIVE edge set, the P1 single home, never
/// re-derived) and the resolved `(from, to)` node indices of every
/// edge.
#[derive(Debug)]
struct GreedyTables {
    /// `distances[from_index][to_index]`, `None` = unreachable
    /// (validated square: one row and column per topology node).
    distances: Vec<Vec<Option<usize>>>,
    /// `(from_index, to_index)` per edge, parallel to the topology's
    /// edges.
    edge_endpoints: Vec<(usize, usize)>,
}

/// Greedy monotone-progress forwarding policy (the FROZEN v1 rule in
/// the module header).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P3-routing-seam-and-greedy —
/// private state fields are the owner's to define).
#[derive(Debug, Default)]
pub struct GreedyPolicy {
    /// Tables cached by [`RoutingPolicy::prepare`] (`None` until the
    /// march calls `prepare`; a `step_assignments` call before it
    /// rejects loudly — never a silent empty answer).
    tables: Option<GreedyTables>,
}

impl GreedyPolicy {
    /// Build a greedy policy (state is populated by
    /// [`RoutingPolicy::prepare`]).
    pub fn new() -> Self {
        Self::default()
    }
}

impl RoutingPolicy for GreedyPolicy {
    /// SCAFFOLD-FROZEN policy name (march errors and cross-package
    /// tests reference it).
    fn name(&self) -> &'static str {
        "greedy"
    }

    /// Cache the FROZEN static tables: the hop-distance table
    /// (`topology.hop_distances()`) and the per-edge endpoint indices.
    ///
    /// # Errors
    ///
    /// Defensive shape re-checks (`LeibnizError::validation` naming
    /// the field — the P1 constructor validates at its own boundary;
    /// this seam still rejects loudly, never trusts): a capacity grid
    /// without exactly one row per edge or one entry per sample, an
    /// edge `closed` series shorter than the shared grid, an edge
    /// endpoint that is not a registered node, or a non-square
    /// hop-distance table.
    fn prepare(&mut self, problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
        let topology = problem.topology;
        let node_count = topology.nodes.len();
        let edge_count = topology.edges.len();

        // Defensive shape re-checks of the lowered capacity grid the
        // step splits will index (the C6 defense-in-depth precedent).
        if problem.capacities.bits.len() != edge_count {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" capacities.bits must carry one row per \
                 topology edge ({edge_count}), got {}",
                self.name(),
                problem.capacities.bits.len()
            )));
        }
        for (edge_index, row) in problem.capacities.bits.iter().enumerate() {
            if row.len() != topology.sample_count {
                return Err(LeibnizError::validation(format!(
                    "network routing policy \"{}\" capacities.bits[{edge_index}] must carry \
                     one entry per sim sample ({}), got {}",
                    self.name(),
                    topology.sample_count,
                    row.len()
                )));
            }
        }

        // Resolve every edge's endpoint indices once (and re-check the
        // closure series the per-step gate reads is grid-shaped).
        let mut edge_endpoints = Vec::with_capacity(edge_count);
        for (edge_index, edge) in topology.edges.iter().enumerate() {
            if edge.closed.len() != topology.sample_count {
                return Err(LeibnizError::validation(format!(
                    "network routing policy \"{}\" edges[{edge_index}].closed must carry \
                     one entry per sim sample ({}), got {}",
                    self.name(),
                    topology.sample_count,
                    edge.closed.len()
                )));
            }
            let from_index = topology.node_index(&edge.from).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "network routing policy \"{}\" edges[{edge_index}].from \"{}\" is not \
                     a registered topology node",
                    self.name(),
                    edge.from
                ))
            })?;
            let to_index = topology.node_index(&edge.to).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "network routing policy \"{}\" edges[{edge_index}].to \"{}\" is not \
                     a registered topology node",
                    self.name(),
                    edge.to
                ))
            })?;
            edge_endpoints.push((from_index, to_index));
        }

        // The FROZEN greedy distance table: BFS hop distances over the
        // ever-ACTIVE edge set (non-zero whole-bit capacity on a
        // closed sample — the P1 single home, never re-derived here).
        // NOT the ever-closed set: an edge closed at every sample yet
        // lowering to ZERO bits at every sample (a half-duplex share-0
        // direction, a rate flooring below one bit per step) would
        // shorten distances it can never serve, and the strict-progress
        // rule would starve routable bits behind it forever. Validated
        // square before any step indexes it.
        let distances = topology.active_hop_distances(problem.capacities)?;
        if distances.len() != node_count || distances.iter().any(|row| row.len() != node_count) {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" hop-distance table must be square with one \
                 row and column per topology node ({node_count})",
                self.name()
            )));
        }

        self.tables = Some(GreedyTables {
            distances,
            edge_endpoints,
        });
        Ok(())
    }

    /// The FROZEN greedy step (module header): ascending
    /// `(node index, destination)` visitation, strict-progress CLOSED
    /// candidate edges ordered by `(next-hop distance, edge index)`,
    /// splits up to each edge's REMAINING step capacity — the returned
    /// requests are already capacity-feasible, so the march's live
    /// clamp is a no-op on greedy output.
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the policy and step: a call
    /// before [`RoutingPolicy::prepare`], a problem whose node/edge
    /// counts differ from the prepared one, a `step` at or beyond the
    /// shared `sample_count`, a capacity grid without the step's
    /// entry, or a snapshot node index outside the topology.
    fn step_assignments(
        &mut self,
        step: usize,
        snapshot: &BufferSnapshot,
        problem: &RoutingProblem<'_>,
    ) -> LeibnizResult<Vec<EdgeAssignment>> {
        let Some(tables) = self.tables.as_ref() else {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" step_assignments(step {step}) called \
                 before prepare — the march calls prepare ONCE before the first step",
                self.name()
            )));
        };
        let topology = problem.topology;
        let node_count = topology.nodes.len();
        let edge_count = topology.edges.len();
        if tables.distances.len() != node_count || tables.edge_endpoints.len() != edge_count {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" step_assignments(step {step}) received a \
                 problem with {node_count} nodes and {edge_count} edges but was prepared \
                 against {} nodes and {} edges — prepare and the march must share ONE \
                 problem",
                self.name(),
                tables.distances.len(),
                tables.edge_endpoints.len()
            )));
        }
        if step >= topology.sample_count {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" step {step} is out of range for the shared \
                 sim grid of {} samples",
                self.name(),
                topology.sample_count
            )));
        }
        if problem.capacities.bits.len() != edge_count {
            return Err(LeibnizError::validation(format!(
                "network routing policy \"{}\" step_assignments(step {step}) \
                 capacities.bits must carry one row per topology edge ({edge_count}), \
                 got {}",
                self.name(),
                problem.capacities.bits.len()
            )));
        }

        // Remaining per-edge capacity for THIS step, tracked locally
        // across every (node, destination) split so each requested
        // amount is already capacity-feasible.
        let mut remaining_capacity_bits: Vec<u64> = Vec::with_capacity(edge_count);
        for (edge_index, row) in problem.capacities.bits.iter().enumerate() {
            let Some(&step_bits) = row.get(step) else {
                return Err(LeibnizError::validation(format!(
                    "network routing policy \"{}\" capacities.bits[{edge_index}] carries \
                     {} samples — step {step} is out of range",
                    self.name(),
                    row.len()
                )));
            };
            remaining_capacity_bits.push(step_bits);
        }

        let mut assignments = Vec::new();
        // FROZEN visitation order: ascending (node index, destination
        // id) — exactly the snapshot's deterministic BTree order.
        for (node_index, dest, forwardable_bits) in snapshot.entries() {
            if forwardable_bits == 0 {
                continue;
            }
            let Some(distance_row) = tables.distances.get(node_index) else {
                return Err(LeibnizError::validation(format!(
                    "network routing policy \"{}\" snapshot node index {node_index} at \
                     step {step} is out of range for the {node_count}-node topology",
                    self.name()
                )));
            };
            // A destination that is not a registered topology node has
            // no distance column: the unreachable case — NO
            // assignments, the bits wait (visible as in-transit, never
            // silent).
            let Some(dest_index) = topology.node_index(dest) else {
                continue;
            };
            // Unreachable destination (None distance): bits wait.
            let Some(current_distance) = distance_row[dest_index] else {
                continue;
            };
            // Bits already in the destination's self-store (distance
            // 0): no strictly-closer next hop can exist — nothing to
            // forward.
            if current_distance == 0 {
                continue;
            }

            // Candidate edges: CLOSED outgoing edges making STRICT
            // progress toward the destination, ordered ascending
            // (next-hop distance, edge index) — the FROZEN tie-break.
            let mut candidates: Vec<(usize, usize)> = Vec::new();
            for (edge_index, &(from_index, to_index)) in tables.edge_endpoints.iter().enumerate() {
                if from_index != node_index {
                    continue;
                }
                // The closure gate of THIS step (the ever-active set
                // only shaped the static distance table).
                let Some(&closed) = topology
                    .edges
                    .get(edge_index)
                    .and_then(|edge| edge.closed.get(step))
                else {
                    return Err(LeibnizError::validation(format!(
                        "network routing policy \"{}\" edges[{edge_index}].closed has no \
                         sample {step} — the topology must stay grid-shaped across the \
                         march",
                        self.name()
                    )));
                };
                if !closed {
                    continue;
                }
                let Some(next_distance) = tables.distances[to_index][dest_index] else {
                    continue;
                };
                // Monotone progress ONLY: a strictly closer next hop
                // (no routing loops by construction).
                if next_distance >= current_distance {
                    continue;
                }
                candidates.push((next_distance, edge_index));
            }
            candidates.sort_unstable();

            // Split the FULL forwardable amount across the ordered
            // candidates up to each edge's remaining step capacity;
            // whatever does not fit waits for the next step.
            let mut remaining_forwardable_bits = forwardable_bits;
            for (_, edge_index) in candidates {
                if remaining_forwardable_bits == 0 {
                    break;
                }
                let take_bits = u64::min(
                    remaining_forwardable_bits,
                    remaining_capacity_bits[edge_index],
                );
                if take_bits == 0 {
                    continue;
                }
                // take <= remaining on both sides by the min above —
                // the subtractions cannot underflow.
                remaining_capacity_bits[edge_index] -= take_bits;
                remaining_forwardable_bits -= take_bits;
                assignments.push(EdgeAssignment {
                    edge_index,
                    destination: dest.clone(),
                    bits: take_bits,
                });
            }
        }
        Ok(assignments)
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
            graph::{EdgeCapacityGrid, NetworkNodeSpec, NetworkTopology},
            node::{BufferCapacity, BufferSpec, NodeId, NodeKind},
        },
    };

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("test node id is non-empty")
    }

    /// Node spec with inert finite buffers (greedy never reads buffer
    /// specs — capacity feasibility is the march's live clamp).
    fn node_spec(name: &str, kind: NodeKind, destinations: &[&str]) -> NetworkNodeSpec {
        let buffers: BTreeMap<NodeId, BufferSpec> = destinations
            .iter()
            .map(|dest| {
                (
                    node(dest),
                    BufferSpec::new(BufferCapacity::FiniteBits(1_000_000), 0)
                        .expect("test buffer spec is valid"),
                )
            })
            .collect();
        NetworkNodeSpec {
            id: node(name),
            kind,
            buffers,
        }
    }

    /// Hand-built directed channel: the rate series is inert to greedy
    /// (capacity comes from the lowered grid); `closed` drives the
    /// per-step gate and the ever-closed distance table.
    fn channel(
        from: &str,
        to: &str,
        direction: LinkDirection,
        closed: Vec<bool>,
    ) -> DirectedChannel {
        DirectedChannel {
            from: node(from),
            to: node(to),
            direction,
            rate_bps: vec![1.0e6; closed.len()],
            closed,
        }
    }

    /// Hand-built topology (struct literal): the P3 unit tests stay
    /// independent of the P1 constructor — the fields are public by
    /// design and the fixtures below keep every P1 shape invariant.
    fn topology(nodes: Vec<NetworkNodeSpec>, edges: Vec<DirectedChannel>) -> NetworkTopology {
        let sample_count = edges.first().map_or(0, |edge| edge.closed.len());
        NetworkTopology {
            nodes,
            edges,
            sample_count,
        }
    }

    fn snapshot(entries: &[(usize, &str, u64)]) -> BufferSnapshot {
        BufferSnapshot::new(
            entries
                .iter()
                .map(|&(node_index, dest, bits)| ((node_index, node(dest)), bits))
                .collect(),
        )
    }

    /// The 3-node line sc-a -> sc-b -> gs-1 over 3 samples, every gate
    /// open except the final sample; the grid mimics the
    /// `lower_capacities` forced-zero final entry.
    fn line() -> (NetworkTopology, EdgeCapacityGrid) {
        let topology = topology(
            vec![
                node_spec("sc-a", NodeKind::Spacecraft, &["gs-1"]),
                node_spec("sc-b", NodeKind::Spacecraft, &["gs-1"]),
                node_spec("gs-1", NodeKind::GroundStation, &["gs-1"]),
            ],
            vec![
                channel(
                    "sc-a",
                    "sc-b",
                    LinkDirection::Crosslink,
                    vec![true, true, false],
                ),
                channel(
                    "sc-b",
                    "gs-1",
                    LinkDirection::Downlink,
                    vec![true, true, false],
                ),
            ],
        );
        let capacities = EdgeCapacityGrid {
            bits: vec![vec![100, 100, 0], vec![40, 40, 0]],
        };
        (topology, capacities)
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

    #[test]
    fn policy_name_is_the_scaffold_frozen_string() {
        assert_eq!(GreedyPolicy::new().name(), "greedy");
    }

    /// A step_assignments call before prepare rejects loudly naming
    /// the policy — never a silent empty answer.
    #[test]
    fn step_assignments_before_prepare_rejects_loudly() {
        let (topology, capacities) = line();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let mut policy = GreedyPolicy::new();
        expect_validation_error(
            policy.step_assignments(0, &snapshot(&[]), &problem),
            &["greedy", "before prepare"],
        );
    }

    /// prepare re-checks the lowered grid defensively: a row count or
    /// row length mismatch rejects naming the field.
    #[test]
    fn prepare_rejects_capacity_grid_shape_mismatches() {
        let (topology, _) = line();
        // One row too few.
        let short_rows = EdgeCapacityGrid {
            bits: vec![vec![100, 100, 0]],
        };
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &short_rows,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        expect_validation_error(
            GreedyPolicy::new().prepare(&problem),
            &["greedy", "capacities.bits", "one row per topology edge (2)"],
        );

        // A row shorter than the shared grid.
        let short_row = EdgeCapacityGrid {
            bits: vec![vec![100, 100, 0], vec![40, 40]],
        };
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &short_row,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        expect_validation_error(
            GreedyPolicy::new().prepare(&problem),
            &[
                "greedy",
                "capacities.bits[1]",
                "one entry per sim sample (3)",
            ],
        );
    }

    /// prepare re-checks the closure series the per-step gate reads:
    /// an edge series shorter than the shared grid rejects naming the
    /// edge.
    #[test]
    fn prepare_rejects_closed_series_length_mismatch() {
        let (mut topology, capacities) = line();
        topology.edges[1].closed.pop();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        expect_validation_error(
            GreedyPolicy::new().prepare(&problem),
            &["greedy", "edges[1].closed", "one entry per sim sample (3)"],
        );
    }

    /// prepare rejects an edge endpoint that is not a registered node,
    /// naming the edge and endpoint.
    #[test]
    fn prepare_rejects_unregistered_edge_endpoint() {
        let (mut topology, capacities) = line();
        topology.edges[0].from = node("ghost");
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        expect_validation_error(
            GreedyPolicy::new().prepare(&problem),
            &["greedy", "edges[0].from", "ghost", "not a registered"],
        );
    }

    /// A step at or beyond the shared grid rejects loudly naming the
    /// policy and step.
    #[test]
    fn step_out_of_range_rejects_loudly() {
        let (topology, capacities) = line();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let mut policy = GreedyPolicy::new();
        policy.prepare(&problem).expect("line fixture prepares");
        expect_validation_error(
            policy.step_assignments(3, &snapshot(&[]), &problem),
            &["greedy", "step 3", "3 samples"],
        );
    }

    /// A snapshot node index outside the topology is a structural
    /// march bug and rejects loudly — unlike an unreachable
    /// destination, which just waits.
    #[test]
    fn snapshot_node_index_out_of_range_rejects_loudly() {
        let (topology, capacities) = line();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let mut policy = GreedyPolicy::new();
        policy.prepare(&problem).expect("line fixture prepares");
        expect_validation_error(
            policy.step_assignments(0, &snapshot(&[(7, "gs-1", 10)]), &problem),
            &["greedy", "node index 7", "3-node"],
        );
    }

    /// Zero-bit entries and bits already sitting in the destination's
    /// self-store (hop distance 0) produce NO assignments.
    #[test]
    fn zero_bits_and_self_store_entries_yield_no_assignments() {
        let (topology, capacities) = line();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let mut policy = GreedyPolicy::new();
        policy.prepare(&problem).expect("line fixture prepares");
        let assignments = policy
            .step_assignments(0, &snapshot(&[(0, "gs-1", 0), (2, "gs-1", 500)]), &problem)
            .expect("step should succeed");
        assert_eq!(assignments, Vec::new(), "nothing forwardable");
    }

    /// A destination that is not a registered topology node is the
    /// unreachable case: its bits wait, other entries still forward —
    /// never an error, never silent loss (the bits stay in-transit).
    #[test]
    fn unregistered_destination_waits_while_others_forward() {
        let (topology, capacities) = line();
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &[],
            demands: &[],
            step_s: 10.0,
        };
        let mut policy = GreedyPolicy::new();
        policy.prepare(&problem).expect("line fixture prepares");
        let assignments = policy
            .step_assignments(
                0,
                &snapshot(&[(0, "ghost", 250), (1, "gs-1", 30)]),
                &problem,
            )
            .expect("step should succeed");
        assert_eq!(
            assignments,
            vec![EdgeAssignment {
                edge_index: 1,
                destination: node("gs-1"),
                bits: 30,
            }],
            "only the registered destination forwards"
        );
    }
}
