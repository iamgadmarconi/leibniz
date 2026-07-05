//! N3 greedy routing-policy public-API integration tests.
//!
//! OWNER: P3-routing-seam-and-greedy. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards
//! the re-export wiring of the routing seam (`RoutingPolicy` /
//! `RoutingProblem` / `BufferSnapshot` / `EdgeAssignment` /
//! `GreedyPolicy`) alongside the greedy behavior itself.
//!
//! ORACLES (the P3 contract; the FROZEN v1 forwarding rule lives in
//! `comms/network/routing/greedy.rs`):
//! - line topology forwards toward ground, hop by hop;
//! - a diamond splits deterministically by the FROZEN ascending
//!   `(next-hop distance, edge index)` tie-break;
//! - NO assignment ever targets a non-decreasing-distance edge
//!   (monotone progress — no routing loops);
//! - steps whose closure gates are shut yield EMPTY assignments (the
//!   gate is the channel's `closed` series, not merely the grid);
//! - unreachable destinations get no assignments — bits wait (visible
//!   as in-transit, never silent);
//! - requested bits are already capacity-feasible (edge step capacity
//!   tracked locally across every split);
//! - bit-identical replay: two fresh policies over the same inputs
//!   return `==` assignment sequences.
//!
//! Topologies are hand-built struct literals (the fields are public by
//! design) so these tests stay independent of the P1 constructor; the
//! FROZEN distance table itself comes from the P1 single home
//! `NetworkTopology::active_hop_distances` — never re-derived here.

use std::collections::BTreeMap;

use native_core::comms::{
    LinkDirection,
    network::{
        BufferCapacity, BufferSnapshot, BufferSpec, DirectedChannel, EdgeAssignment,
        EdgeCapacityGrid, GreedyPolicy, NetworkNodeSpec, NetworkTopology, NodeId, NodeKind,
        RoutingPolicy, RoutingProblem,
    },
};

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("test node id is non-empty")
}

/// Node spec with inert finite buffers (greedy never reads buffer
/// specs — free-space clamping is the march's job, not the policy's).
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
/// (per-step capacity comes from the lowered grid); `closed` drives
/// BOTH the per-step gate and the ever-closed distance table.
fn channel(from: &str, to: &str, direction: LinkDirection, closed: Vec<bool>) -> DirectedChannel {
    DirectedChannel {
        from: node(from),
        to: node(to),
        direction,
        rate_bps: vec![1.0e6; closed.len()],
        closed,
    }
}

/// Hand-built topology (struct literal, P1 shape invariants kept:
/// equal series lengths defining the shared `sample_count`).
fn topology(nodes: Vec<NetworkNodeSpec>, edges: Vec<DirectedChannel>) -> NetworkTopology {
    let sample_count = edges.first().map_or(0, |edge| edge.closed.len());
    NetworkTopology {
        nodes,
        edges,
        sample_count,
    }
}

fn problem<'a>(
    topology: &'a NetworkTopology,
    capacities: &'a EdgeCapacityGrid,
) -> RoutingProblem<'a> {
    RoutingProblem {
        topology,
        capacities,
        contacts: &[],
        demands: &[],
        step_s: 10.0,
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

fn assignment(edge_index: usize, dest: &str, bits: u64) -> EdgeAssignment {
    EdgeAssignment {
        edge_index,
        destination: node(dest),
        bits,
    }
}

/// The 3-node line sc-a -> sc-b -> gs-1: both hops open for two steps,
/// final sample forced idle (mimicking the `lower_capacities`
/// forced-zero final entry).
fn line_fixture() -> (NetworkTopology, EdgeCapacityGrid) {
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

/// The 3-node bidirectional net over 4 samples used by the monotone
/// and replay tests: sc-a <-> sc-b <-> gs-1 with per-edge gates that
/// open and shut across the march.
///
/// Edges: e0 sc-a->sc-b, e1 sc-b->sc-a, e2 sc-b->gs-1, e3 gs-1->sc-b.
/// Ever-closed distances: sc-a->gs-1 = 2, sc-b->gs-1 = 1,
/// gs-1->sc-a = 2 (via the uplink and the reverse crosslink).
fn bidirectional_fixture() -> (NetworkTopology, EdgeCapacityGrid) {
    let topology = topology(
        vec![
            node_spec("sc-a", NodeKind::Spacecraft, &["gs-1", "sc-a"]),
            node_spec("sc-b", NodeKind::Spacecraft, &["gs-1", "sc-a"]),
            node_spec("gs-1", NodeKind::GroundStation, &["gs-1", "sc-a"]),
        ],
        vec![
            channel(
                "sc-a",
                "sc-b",
                LinkDirection::Crosslink,
                vec![true, true, false, false],
            ),
            channel(
                "sc-b",
                "sc-a",
                LinkDirection::Crosslink,
                vec![true, true, true, false],
            ),
            channel(
                "sc-b",
                "gs-1",
                LinkDirection::Downlink,
                vec![false, true, true, false],
            ),
            channel(
                "gs-1",
                "sc-b",
                LinkDirection::Uplink,
                vec![true, true, true, false],
            ),
        ],
    );
    let capacities = EdgeCapacityGrid {
        bits: vec![
            vec![100, 100, 0, 0],
            vec![100, 100, 100, 0],
            vec![0, 200, 200, 0],
            vec![50, 50, 50, 0],
        ],
    };
    (topology, capacities)
}

/// Per-step snapshots of the bidirectional scenario (hand-scripted
/// fills; the march is P2's seam — these tests drive the policy
/// directly).
fn bidirectional_snapshots() -> Vec<BufferSnapshot> {
    vec![
        snapshot(&[(0, "gs-1", 500), (1, "gs-1", 300), (1, "sc-a", 70)]),
        snapshot(&[
            (0, "gs-1", 400),
            (1, "gs-1", 400),
            (1, "sc-a", 10),
            (2, "sc-a", 30),
        ]),
        snapshot(&[(0, "gs-1", 250), (1, "gs-1", 50)]),
        snapshot(&[(0, "gs-1", 150)]),
    ]
}

/// Run a prepared greedy policy over every step of a scenario,
/// collecting the per-step assignment vectors.
fn run_greedy(
    problem: &RoutingProblem<'_>,
    snapshots: &[BufferSnapshot],
) -> Vec<Vec<EdgeAssignment>> {
    let mut policy = GreedyPolicy::new();
    policy.prepare(problem).expect("greedy prepare succeeds");
    snapshots
        .iter()
        .enumerate()
        .map(|(step, snap)| {
            policy
                .step_assignments(step, snap, problem)
                .unwrap_or_else(|err| panic!("greedy step {step} succeeds: {err}"))
        })
        .collect()
}

/// MILESTONE KEY TEST: the line topology forwards toward ground —
/// sc-a's bits take the crosslink toward sc-b, sc-b's bits take the
/// downlink, and the downlink request is already clamped to the edge's
/// step capacity (capacity-feasible by construction).
#[test]
fn line_topology_forwards_toward_ground() {
    let (topology, capacities) = line_fixture();
    let problem = problem(&topology, &capacities);
    let assignments = run_greedy(&problem, &[snapshot(&[(0, "gs-1", 70), (1, "gs-1", 50)])]);
    assert_eq!(
        assignments,
        vec![vec![
            // sc-a -> sc-b: hop distance 1 < 2, full amount fits.
            assignment(0, "gs-1", 70),
            // sc-b -> gs-1: hop distance 0 < 1, clamped to the edge's
            // 40-bit step capacity — the leftover 10 bits wait.
            assignment(1, "gs-1", 40),
        ]],
    );
}

/// MILESTONE KEY TEST: the diamond splits deterministically by the
/// FROZEN tie-break — equal next-hop distances resolve by ascending
/// edge index, and the overflow spills onto the next candidate.
#[test]
fn diamond_splits_deterministically_by_the_tie_break() {
    let nodes = vec![
        node_spec("sc-a", NodeKind::Spacecraft, &["gs-1"]),
        node_spec("sc-b1", NodeKind::Spacecraft, &["gs-1"]),
        node_spec("sc-b2", NodeKind::Spacecraft, &["gs-1"]),
        node_spec("gs-1", NodeKind::GroundStation, &["gs-1"]),
    ];
    let edges = vec![
        channel("sc-a", "sc-b1", LinkDirection::Crosslink, vec![true, false]),
        channel("sc-a", "sc-b2", LinkDirection::Crosslink, vec![true, false]),
        channel("sc-b1", "gs-1", LinkDirection::Downlink, vec![true, false]),
        channel("sc-b2", "gs-1", LinkDirection::Downlink, vec![true, false]),
    ];
    let topology = topology(nodes, edges);

    // Both diamond arms one hop from ground: the tie resolves by
    // ascending edge index — e0 fills to its 100-bit capacity first,
    // the remaining 30 bits spill onto e1.
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![100, 0], vec![100, 0], vec![500, 0], vec![500, 0]],
    };
    let assignments = run_greedy(
        &problem(&topology, &capacities),
        &[snapshot(&[(0, "gs-1", 130)])],
    );
    assert_eq!(
        assignments,
        vec![vec![assignment(0, "gs-1", 100), assignment(1, "gs-1", 30)]],
    );

    // Shrinking e0's step capacity moves the split, never the order:
    // e0 still goes first (tie-break), e1 absorbs the rest.
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![30, 0], vec![100, 0], vec![500, 0], vec![500, 0]],
    };
    let assignments = run_greedy(
        &problem(&topology, &capacities),
        &[snapshot(&[(0, "gs-1", 130)])],
    );
    assert_eq!(
        assignments,
        vec![vec![assignment(0, "gs-1", 30), assignment(1, "gs-1", 100)]],
    );
}

/// MILESTONE KEY TEST: monotone progress — across a bidirectional
/// multi-step scenario, NO assignment ever targets an edge whose next
/// hop is not STRICTLY closer to the destination (checked against the
/// P1 single-home distance table), the reverse crosslink and the
/// uplink never carry ground-bound traffic, and every per-step
/// assignment vector matches its hand-computed closed form exactly.
#[test]
fn monotone_progress_never_targets_a_non_decreasing_distance_edge() {
    let (topology, capacities) = bidirectional_fixture();
    let problem = problem(&topology, &capacities);
    let snapshots = bidirectional_snapshots();
    let per_step = run_greedy(&problem, &snapshots);

    // Hand-computed closed forms (ascending (node index, destination)
    // visitation; "gs-1" sorts before "sc-a").
    assert_eq!(
        per_step,
        vec![
            vec![
                // sc-a's ground-bound bits take the crosslink (e2 is
                // gate-shut this step, so sc-b's ground bits wait);
                // sc-b's sc-a-bound bits take the reverse crosslink.
                assignment(0, "gs-1", 100),
                assignment(1, "sc-a", 70),
            ],
            vec![
                assignment(0, "gs-1", 100),
                assignment(2, "gs-1", 200),
                assignment(1, "sc-a", 10),
                // gs-1's sc-a-bound bits take the uplink toward sc-b
                // (distance 1 < 2).
                assignment(3, "sc-a", 30),
            ],
            // e0 is gate-shut: sc-a's bits wait; only sc-b drains.
            vec![assignment(2, "gs-1", 50)],
            // Final sample: every gate shut, zero capacity everywhere.
            Vec::new(),
        ],
    );

    // The generic invariant, checked against the P1 single home: every
    // assignment strictly decreases the ever-ACTIVE hop distance to
    // its destination and stays within the edge's step capacity.
    let distances = topology
        .active_hop_distances(&capacities)
        .expect("grid-shaped inputs");
    for (step, assignments) in per_step.iter().enumerate() {
        let mut moved_per_edge = vec![0_u64; topology.edges.len()];
        for assignment in assignments {
            let edge = &topology.edges[assignment.edge_index];
            assert!(
                edge.closed[step],
                "step {step}: edge {} is gate-shut",
                assignment.edge_index
            );
            let from = topology
                .node_index(&edge.from)
                .expect("edge endpoints are registered");
            let to = topology
                .node_index(&edge.to)
                .expect("edge endpoints are registered");
            let dest = topology
                .node_index(&assignment.destination)
                .expect("assignment destinations are registered");
            let from_distance =
                distances[from][dest].expect("assigned traffic has a reachable destination");
            let to_distance =
                distances[to][dest].expect("assigned next hops reach the destination");
            assert!(
                to_distance < from_distance,
                "step {step}: edge {} does not make strict progress toward {} \
                 ({from_distance} -> {to_distance})",
                assignment.edge_index,
                assignment.destination
            );
            moved_per_edge[assignment.edge_index] += assignment.bits;
        }
        for (edge_index, &moved_bits) in moved_per_edge.iter().enumerate() {
            assert!(
                moved_bits <= capacities.bits[edge_index][step],
                "step {step}: edge {edge_index} requests exceed the step capacity"
            );
        }
    }

    // The reverse crosslink (e1) and the uplink (e3) NEVER carry
    // ground-bound traffic — that would be non-decreasing distance.
    for assignments in &per_step {
        for assignment in assignments {
            assert!(
                !((assignment.edge_index == 1 || assignment.edge_index == 3)
                    && assignment.destination == node("gs-1")),
                "ground-bound traffic must never ride an away-from-ground edge"
            );
        }
    }
}

/// Steps whose closure gates are shut yield EMPTY assignments even
/// against an adversarial hand-built grid carrying non-zero step
/// capacity — the gate is the channel's `closed` series.
#[test]
fn closed_gate_steps_yield_empty_assignments() {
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
                vec![false, true, false],
            ),
            channel(
                "sc-b",
                "gs-1",
                LinkDirection::Downlink,
                vec![false, true, false],
            ),
        ],
    );
    // Adversarial: non-zero capacity at the gate-shut step 0.
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![100, 100, 0], vec![40, 40, 0]],
    };
    let problem = problem(&topology, &capacities);
    let fills = snapshot(&[(0, "gs-1", 500), (1, "gs-1", 50)]);
    let per_step = run_greedy(&problem, &[fills.clone(), fills]);

    assert_eq!(per_step[0], Vec::new(), "gate-shut step forwards nothing");
    assert_eq!(
        per_step[1],
        vec![assignment(0, "gs-1", 100), assignment(1, "gs-1", 40)],
        "the same fills forward once the gates open"
    );
}

/// Unreachable destinations get NO assignments — a never-closed edge
/// is outside the ever-closed distance table, so its destination's
/// bits wait (visible as in-transit) while reachable traffic still
/// forwards.
#[test]
fn unreachable_destination_waits_visibly() {
    let topology = topology(
        vec![
            node_spec("sc-a", NodeKind::Spacecraft, &["gs-1", "sc-d"]),
            node_spec("sc-b", NodeKind::Spacecraft, &["gs-1"]),
            node_spec("gs-1", NodeKind::GroundStation, &["gs-1"]),
            node_spec("sc-d", NodeKind::Spacecraft, &["sc-d"]),
        ],
        vec![
            channel("sc-a", "sc-b", LinkDirection::Crosslink, vec![true, false]),
            channel("sc-b", "gs-1", LinkDirection::Downlink, vec![true, false]),
            // Never closed: outside the ever-closed edge set, so sc-d
            // stays unreachable (None distance) from every other node.
            channel("sc-a", "sc-d", LinkDirection::Crosslink, vec![false, false]),
        ],
    );
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![100, 0], vec![100, 0], vec![100, 0]],
    };
    let per_step = run_greedy(
        &problem(&topology, &capacities),
        &[snapshot(&[(0, "gs-1", 80), (0, "sc-d", 300)])],
    );
    assert_eq!(
        per_step,
        vec![vec![assignment(0, "gs-1", 80)]],
        "only the reachable destination forwards; sc-d's bits wait"
    );
}

/// REVIEW-FIX ORACLE: an EVER-CLOSED edge that lowers to ZERO whole
/// bits at every sample (exactly the N4 half-duplex
/// `downlink_share: 0.0` outcome for a reverse pair with identical
/// closure windows, or a rate flooring below one bit per step) is
/// OUTSIDE the distance table — it can never move a bit, so it must
/// not shadow the real route. Here the direct sc-a -> gs-1 edge is
/// closed at every sample with zero capacity while the
/// sc-a -> sc-b -> gs-1 relay carries 10 bits/step: the bits ride the
/// relay instead of starving forever behind the phantom one-hop
/// shortcut (which would make every real next hop non-decreasing under
/// the strict-progress rule).
#[test]
fn zero_capacity_closed_edge_never_shadows_the_real_route() {
    let topology = topology(
        vec![
            node_spec("sc-a", NodeKind::Spacecraft, &["gs-1"]),
            node_spec("sc-b", NodeKind::Spacecraft, &["gs-1"]),
            node_spec("gs-1", NodeKind::GroundStation, &["gs-1"]),
        ],
        vec![
            // Closed EVERY sample, zero bits EVERY sample (below).
            channel("sc-a", "gs-1", LinkDirection::Downlink, vec![true, true]),
            channel("sc-a", "sc-b", LinkDirection::Crosslink, vec![true, false]),
            channel("sc-b", "gs-1", LinkDirection::Downlink, vec![true, false]),
        ],
    );
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![0, 0], vec![10, 0], vec![10, 0]],
    };
    let per_step = run_greedy(
        &problem(&topology, &capacities),
        &[snapshot(&[(0, "gs-1", 5)])],
    );
    assert_eq!(
        per_step,
        vec![vec![assignment(1, "gs-1", 5)]],
        "the bits take the crosslink toward sc-b — never starved behind \
         the zero-capacity direct edge"
    );
}

/// One edge's step capacity is shared across destinations in the
/// FROZEN ascending-destination order: the earlier destination takes
/// what it needs, the later one gets the remainder — the requested
/// total never exceeds the edge capacity.
#[test]
fn shared_edge_capacity_splits_across_destinations_in_order() {
    let topology = topology(
        vec![
            node_spec("sc-a", NodeKind::Spacecraft, &["gs-1", "gs-2"]),
            node_spec("sc-b", NodeKind::Spacecraft, &["gs-1", "gs-2"]),
            node_spec("gs-1", NodeKind::GroundStation, &["gs-1"]),
            node_spec("gs-2", NodeKind::GroundStation, &["gs-2"]),
        ],
        vec![
            channel("sc-a", "sc-b", LinkDirection::Crosslink, vec![true, false]),
            channel("sc-b", "gs-1", LinkDirection::Downlink, vec![true, false]),
            channel("sc-b", "gs-2", LinkDirection::Downlink, vec![true, false]),
        ],
    );
    let capacities = EdgeCapacityGrid {
        bits: vec![vec![100, 0], vec![80, 0], vec![80, 0]],
    };
    let per_step = run_greedy(
        &problem(&topology, &capacities),
        &[snapshot(&[(0, "gs-1", 80), (0, "gs-2", 50)])],
    );
    assert_eq!(
        per_step,
        vec![vec![
            // "gs-1" visits first (ascending destination id) and takes
            // 80 of the crosslink's 100 bits; "gs-2" gets the
            // remaining 20 — 30 bits wait.
            assignment(0, "gs-1", 80),
            assignment(0, "gs-2", 20),
        ]],
    );
    let requested: u64 = per_step[0].iter().map(|a| a.bits).sum();
    assert_eq!(requested, 100, "the shared edge is exactly saturated");
}

/// MILESTONE KEY ORACLE: bit-identical replay — two fresh policies
/// over the same problem and snapshots return `==` per-step
/// assignment sequences.
#[test]
fn greedy_replay_is_bit_identical() {
    let (topology, capacities) = bidirectional_fixture();
    let problem = problem(&topology, &capacities);
    let run = || run_greedy(&problem, &bidirectional_snapshots());
    assert_eq!(run(), run(), "replay must be bit-identical");
}

/// The public seam rejects loudly: step_assignments before prepare is
/// a validation error naming the policy — never a silent empty answer.
#[test]
fn step_assignments_before_prepare_rejects_loudly() {
    let (topology, capacities) = line_fixture();
    let problem = problem(&topology, &capacities);
    let mut policy = GreedyPolicy::new();
    assert_eq!(policy.name(), "greedy");
    let err = policy
        .step_assignments(0, &snapshot(&[]), &problem)
        .expect_err("a step before prepare must be rejected")
        .to_string();
    for needle in ["greedy", "before prepare"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}
