//! N3 min-cost/max-flow routing-policy public-API integration tests.
//!
//! OWNER: P4-routing-maxflow. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it also guards the
//! re-export wiring of the N3 graph/netflow/routing seams
//! (`NetworkTopology` / `lower_capacities` / `contact_plan` /
//! `NetworkFlowSim` / `RoutingPolicy` / `MinCostMaxFlowPolicy` /
//! `GreedyPolicy`).
//!
//! ORACLES (the P4 contract; the FROZEN model lives in
//! `comms/network/routing/maxflow.rs`):
//! - hand-computed min-cost max-flow optimum equality on a small
//!   3-node line (exact `==` in bits, per edge per step);
//! - max-flow delivered >= greedy delivered on a diamond where greedy
//!   is provably suboptimal (myopic tie-break into a dead-end relay);
//! - min-cost selects the EARLIEST-DELIVERY solution among max flows
//!   (the latency oracle: a late direct window loses to an immediate
//!   relay);
//! - per-destination sequencing determinism (ascending destination
//!   `NodeId` order consumes residual capacity, independent of demand
//!   order);
//! - arc-cap rejection (`MAX_TIME_EXPANDED_ARCS`) naming
//!   `sim_step_s`/`sample_count` — never silently degraded;
//! - the march's defensive re-clamp is a NO-OP on the prepared plan
//!   (requested assignments == executed transfers, bit for bit) —
//!   including on a ZERO-HEADROOM relay buffer, where the per-step
//!   downstream-first ordering must drain the relay before refilling
//!   it, independent of the request's edge declaration order;
//! - initial fills are routed like generation (`gen_step = 0`
//!   cohorts): max-flow >= greedy on pre-loaded recorders, with or
//!   without demands addressed to the fill's destination;
//! - EXACT `==` integer-bit network conservation
//!   (`initial_in_transit + generated == delivered + in_transit_end +
//!   dropped`) on every run;
//! - bit-identical replay: run twice, full struct equality with `==`.
//!
//! Expected values are closed forms in whole bits: every per-step
//! quantity passes through `bits_per_step` (THE single rounding point,
//! via `lower_capacities` / `generated_bits_for_step`), so the
//! assertions are exact `==` — no float tolerance anywhere.

use std::collections::BTreeMap;

use native_core::{
    comms::{
        DataGenerationProfile, LinkDirection,
        network::{
            BufferCapacity, BufferSnapshot, BufferSpec, DeliveryLatency, DirectedChannel, Duplex,
            EdgeAssignment, GreedyPolicy, MinCostMaxFlowPolicy, NetworkFlowInput,
            NetworkFlowOutput, NetworkFlowSim, NetworkNodeSpec, NetworkTopology, NodeId, NodeKind,
            RoutingPolicy, RoutingProblem, TrafficDemand, contact_plan, lower_capacities,
        },
    },
    runtime::errors::LeibnizResult,
};

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("node id should build")
}

fn finite(capacity_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), 0).expect("buffer spec should build")
}

fn finite_filled(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
        .expect("buffer spec should build")
}

fn infinite() -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec should build")
}

/// Hand-built node spec: caller-named id/kind plus its per-destination
/// buffers (zero initial fills — the conservation oracle reduces to
/// `generated == delivered + in_transit_end + dropped`).
fn node_spec(name: &str, kind: NodeKind, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    let buffers: BTreeMap<NodeId, BufferSpec> = buffers
        .iter()
        .map(|&(dest, spec)| (node(dest), spec))
        .collect();
    NetworkNodeSpec {
        id: node(name),
        kind,
        buffers,
    }
}

/// Hand-built directed channel: constant rate, explicit closure gate
/// (the P2 fixture style — capacity-chain lowering is exercised by the
/// P6 service oracles; the routing oracles need exact whole-bit grids).
fn channel(
    from: &str,
    to: &str,
    direction: LinkDirection,
    rate_bps: f64,
    closed: Vec<bool>,
) -> DirectedChannel {
    DirectedChannel {
        from: node(from),
        to: node(to),
        direction,
        rate_bps: vec![rate_bps; closed.len()],
        closed,
    }
}

/// One-step generation burst: `bits` whole bits during step 0, nothing
/// afterwards (`generated_bits_for_step` sees rate `bits / step_s` at
/// `t = 0` and `0` from the second knot on — exact integer products).
fn burst(origin: &str, destination: &str, bits: f64, step_s: f64) -> TrafficDemand {
    TrafficDemand {
        origin: node(origin),
        destination: node(destination),
        generation: DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, bits / step_s), (step_s, 0.0)],
        },
    }
}

/// Build the validated P1 artifacts and march `policy` over them.
fn run_march(
    nodes: Vec<NetworkNodeSpec>,
    edges: Vec<DirectedChannel>,
    demands: &[TrafficDemand],
    step_s: f64,
    policy: &mut dyn RoutingPolicy,
) -> NetworkFlowOutput {
    let topology = NetworkTopology::new(nodes, edges).expect("topology should build");
    let capacities = lower_capacities(&topology, step_s, &vec![Duplex::Fdd; topology.edges.len()])
        .expect("capacity lowering should succeed");
    let contacts = contact_plan(&topology, &capacities).expect("contact plan should build");
    let input = NetworkFlowInput {
        topology: &topology,
        capacities: &capacities,
        contacts: &contacts,
        demands,
        step_s,
        power: None,
    };
    NetworkFlowSim::run(&input, policy).expect("march should succeed")
}

/// MILESTONE KEY ORACLE: the EXACT `==` network conservation identity
/// with zero initial fills — `generated == delivered + in_transit_end
/// + dropped`, pure `u64`, no tolerance.
fn assert_exact_conservation(output: &NetworkFlowOutput) {
    let totals = output.totals;
    assert_eq!(
        totals.generated_bits,
        totals.delivered_bits + totals.in_transit_end_bits + totals.dropped_bits,
        "exact conservation: generated == delivered + in_transit_end + dropped"
    );
}

fn edge_steps(output: &NetworkFlowOutput, edge_index: usize) -> &[u64] {
    &output.edge_series[edge_index].transferred_bits_step
}

fn latency_for<'a>(output: &'a NetworkFlowOutput, destination: &NodeId) -> &'a DeliveryLatency {
    output
        .latency
        .iter()
        .find(|entry| &entry.destination == destination)
        .unwrap_or_else(|| panic!("latency entry for destination \"{destination}\" should exist"))
}

/// Test-local wrapper recording every REQUESTED assignment slice, so
/// the no-op-clamp oracle can compare requests against the march's
/// executed transfers bit for bit.
struct RecordingPolicy {
    inner: MinCostMaxFlowPolicy,
    requested: Vec<Vec<EdgeAssignment>>,
}

impl RecordingPolicy {
    fn new() -> Self {
        Self {
            inner: MinCostMaxFlowPolicy::new(),
            requested: Vec::new(),
        }
    }
}

impl RoutingPolicy for RecordingPolicy {
    fn name(&self) -> &'static str {
        self.inner.name()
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
        let assignments = self.inner.step_assignments(step, snapshot, problem)?;
        if self.requested.len() <= step {
            self.requested.resize(step + 1, Vec::new());
        }
        self.requested[step] = assignments.clone();
        Ok(assignments)
    }
}

/// 3-node line a -crosslink-> b -downlink-> g, step 1 s, 6 samples:
/// 200 bits burst at a addressed to g; a->b moves 100 bits/step, b->g
/// 60 bits/step.
fn line_fixture() -> (
    Vec<NetworkNodeSpec>,
    Vec<DirectedChannel>,
    Vec<TrafficDemand>,
) {
    let nodes = vec![
        node_spec("a", NodeKind::Spacecraft, &[("g", finite(200))]),
        node_spec("b", NodeKind::Spacecraft, &[("g", finite(200))]),
        node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
    ];
    let edges = vec![
        channel("a", "b", LinkDirection::Crosslink, 100.0, vec![true; 6]),
        channel("b", "g", LinkDirection::Downlink, 60.0, vec![true; 6]),
    ];
    let demands = vec![burst("a", "g", 200.0, 1.0)];
    (nodes, edges, demands)
}

/// Hand-computed min-cost max-flow optimum on the 3-node line, exact
/// `==` in bits — AND the no-op-clamp oracle (requested == executed).
///
/// Optimum by hand: the b->g bottleneck (60 bits/step, earliest
/// availability at step 1) fixes the UNIQUE delivery schedule
/// [0, 60, 60, 60, 20, 0]; the a->b schedule follows the FROZEN
/// vertex-index tie-break — holding bits at a (lower node index) beats
/// holding them at b when both cost one storage step, so a->b carries
/// [60, 60, 60, 20, 0, 0] (never the front-loaded [100, 100, ...]).
#[test]
fn max_flow_matches_hand_computed_optimum_on_three_node_line() {
    let (nodes, edges, demands) = line_fixture();
    let mut policy = RecordingPolicy::new();
    let output = run_march(nodes, edges, &demands, 1.0, &mut policy);

    assert_exact_conservation(&output);
    assert_eq!(output.totals.generated_bits, 200);
    assert_eq!(
        output.totals.delivered_bits, 200,
        "the hand-computed optimum"
    );
    assert_eq!(output.totals.dropped_bits, 0);
    assert_eq!(output.totals.in_transit_end_bits, 0);

    // Per-edge per-step optimum, exact ==.
    assert_eq!(edge_steps(&output, 0), &[60, 60, 60, 20, 0, 0], "a->b");
    assert_eq!(edge_steps(&output, 1), &[0, 60, 60, 60, 20, 0], "b->g");

    // Generation-to-delivery latency closed form: 60 bits at latency
    // 2, 3, 4 steps and 20 bits at 5 steps.
    let latency = latency_for(&output, &node("g"));
    assert_eq!(latency.delivered_bits, 200);
    assert_eq!(latency.min_latency_steps, Some(2));
    assert_eq!(latency.max_latency_steps, Some(5));
    assert_eq!(
        latency.latency_bit_steps_sum,
        60 * 2 + 60 * 3 + 60 * 4 + 20 * 5,
        "exact bit-step sum"
    );
    assert_eq!(
        latency.mean_latency_s,
        Some((640.0 / 200.0) * 1.0),
        "f64 mean only at the reporting boundary"
    );

    // NO-OP CLAMP ORACLE: the plan is feasible by construction, so the
    // march's defensive re-clamp changed nothing — the REQUESTED bits
    // per (step, edge) equal the EXECUTED transfers bit for bit.
    for (edge_index, series) in output.edge_series.iter().enumerate() {
        for (step, &executed) in series.transferred_bits_step.iter().enumerate() {
            let requested: u64 = policy
                .requested
                .get(step)
                .map(|assignments| {
                    assignments
                        .iter()
                        .filter(|assignment| assignment.edge_index == edge_index)
                        .map(|assignment| assignment.bits)
                        .sum()
                })
                .unwrap_or(0);
            assert_eq!(
                requested, executed,
                "re-clamp must be a no-op at step {step}, edge {edge_index}"
            );
        }
    }
}

/// Diamond where greedy is provably suboptimal: both branch heads tie
/// on hop distance, so greedy's `(hop, edge_index)` tie-break sends
/// EVERYTHING into b — whose only onward contact is a 10-bit trickle —
/// while max-flow routes around it. Max-flow == the hand optimum AND
/// >= greedy (the milestone inequality).
#[test]
fn max_flow_delivers_at_least_greedy_on_a_diamond() {
    let fixture = || {
        let nodes = vec![
            node_spec("a", NodeKind::Spacecraft, &[("g", finite(100))]),
            node_spec("b", NodeKind::Spacecraft, &[("g", finite(100))]),
            node_spec("c", NodeKind::Spacecraft, &[("g", finite(100))]),
            node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
        ];
        let edges = vec![
            // e0/e1: the branch heads, open during step 0 only.
            channel(
                "a",
                "b",
                LinkDirection::Crosslink,
                100.0,
                vec![true, false, false, false],
            ),
            channel(
                "a",
                "c",
                LinkDirection::Crosslink,
                100.0,
                vec![true, false, false, false],
            ),
            // e2: b's dead-end trickle — one step, 10 bits.
            channel(
                "b",
                "g",
                LinkDirection::Downlink,
                10.0,
                vec![false, true, false, false],
            ),
            // e3: c's wide-open downlink.
            channel(
                "c",
                "g",
                LinkDirection::Downlink,
                100.0,
                vec![false, true, true, false],
            ),
        ];
        let demands = vec![burst("a", "g", 100.0, 1.0)];
        (nodes, edges, demands)
    };

    let (nodes, edges, demands) = fixture();
    let mut maxflow = MinCostMaxFlowPolicy::new();
    let via_maxflow = run_march(nodes, edges, &demands, 1.0, &mut maxflow);

    let (nodes, edges, demands) = fixture();
    let mut greedy = GreedyPolicy::new();
    let via_greedy = run_march(nodes, edges, &demands, 1.0, &mut greedy);

    assert_exact_conservation(&via_maxflow);
    assert_exact_conservation(&via_greedy);

    // Max-flow == the hand-computed optimum: everything delivered, 10
    // bits through the trickle (found first: cheapest augmenting path
    // ties resolve to the lower vertex index, b before c), 90 around
    // it — all at latency 2.
    assert_eq!(via_maxflow.totals.delivered_bits, 100);
    assert_eq!(via_maxflow.totals.in_transit_end_bits, 0);
    assert_eq!(edge_steps(&via_maxflow, 0), &[10, 0, 0, 0], "a->b");
    assert_eq!(edge_steps(&via_maxflow, 1), &[90, 0, 0, 0], "a->c");
    assert_eq!(edge_steps(&via_maxflow, 2), &[0, 10, 0, 0], "b->g");
    assert_eq!(edge_steps(&via_maxflow, 3), &[0, 90, 0, 0], "c->g");
    let latency = latency_for(&via_maxflow, &node("g"));
    assert_eq!(latency.min_latency_steps, Some(2));
    assert_eq!(latency.max_latency_steps, Some(2));
    assert_eq!(latency.latency_bit_steps_sum, 200);

    // Greedy's myopic tie-break: the FULL 100 bits ride e0 into b at
    // step 0; only the 10-bit trickle escapes, 90 bits strand.
    assert_eq!(via_greedy.totals.delivered_bits, 10);
    assert_eq!(via_greedy.totals.in_transit_end_bits, 90);

    // The milestone inequality.
    assert!(
        via_maxflow.totals.delivered_bits >= via_greedy.totals.delivered_bits,
        "max-flow ({}) must deliver at least greedy ({})",
        via_maxflow.totals.delivered_bits,
        via_greedy.totals.delivered_bits
    );
}

/// LATENCY ORACLE: min-cost selects the EARLIEST-DELIVERY solution
/// among max flows. The direct a->g window reopens at step 5, so a
/// pure max-flow could warehouse 50 bits and deliver them at latency
/// 6; the min-cost plan relays them through b instead (latency 2) and
/// leaves the late window UNUSED.
#[test]
fn min_cost_selects_earliest_delivery_among_max_flows() {
    let n = 8;
    let direct_closed: Vec<bool> = (0..n).map(|i| i == 0 || i == 5).collect();
    let nodes = vec![
        node_spec("a", NodeKind::Spacecraft, &[("g", finite(100))]),
        node_spec("b", NodeKind::Spacecraft, &[("g", finite(100))]),
        node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
    ];
    let edges = vec![
        channel("a", "g", LinkDirection::Downlink, 50.0, direct_closed),
        channel("a", "b", LinkDirection::Crosslink, 100.0, vec![true; n]),
        channel("b", "g", LinkDirection::Downlink, 100.0, vec![true; n]),
    ];
    let demands = vec![burst("a", "g", 100.0, 1.0)];

    let mut policy = MinCostMaxFlowPolicy::new();
    let output = run_march(nodes, edges, &demands, 1.0, &mut policy);

    assert_exact_conservation(&output);
    assert_eq!(output.totals.delivered_bits, 100, "still a MAX flow");

    // 50 bits direct at step 0 (latency 1), 50 bits relayed a->b->g
    // (latency 2); the step-5 direct window carries NOTHING.
    assert_eq!(
        edge_steps(&output, 0),
        &[50, 0, 0, 0, 0, 0, 0, 0],
        "a->g direct: the late window stays unused"
    );
    assert_eq!(edge_steps(&output, 1), &[50, 0, 0, 0, 0, 0, 0, 0], "a->b");
    assert_eq!(edge_steps(&output, 2), &[0, 50, 0, 0, 0, 0, 0, 0], "b->g");

    let latency = latency_for(&output, &node("g"));
    assert_eq!(latency.delivered_bits, 100);
    assert_eq!(latency.min_latency_steps, Some(1));
    assert_eq!(latency.max_latency_steps, Some(2));
    assert_eq!(latency.latency_bit_steps_sum, 50 + 50 * 2);
    assert_eq!(latency.mean_latency_s, Some((150.0 / 100.0) * 1.0));
}

/// Per-destination sequencing determinism: destinations run in
/// ascending `NodeId` order ("g-a" before "g-b"), each consuming the
/// residual capacity of the shared a->r contact — INDEPENDENT of the
/// demand order in the request.
#[test]
fn per_destination_ascending_node_id_sequencing_is_deterministic() {
    let run = |demand_order_swapped: bool| {
        let nodes = vec![
            node_spec(
                "a",
                NodeKind::Spacecraft,
                &[("g-a", finite(100)), ("g-b", finite(100))],
            ),
            node_spec(
                "r",
                NodeKind::Spacecraft,
                &[("g-a", finite(100)), ("g-b", finite(100))],
            ),
            node_spec("g-a", NodeKind::GroundStation, &[("g-a", infinite())]),
            node_spec("g-b", NodeKind::GroundStation, &[("g-b", infinite())]),
        ];
        let edges = vec![
            // The shared bottleneck: 100 bits/step during steps 0..=1.
            channel(
                "a",
                "r",
                LinkDirection::Crosslink,
                100.0,
                vec![true, true, false, false, false],
            ),
            channel("r", "g-a", LinkDirection::Downlink, 100.0, vec![true; 5]),
            channel("r", "g-b", LinkDirection::Downlink, 100.0, vec![true; 5]),
        ];
        let to_ga = burst("a", "g-a", 100.0, 1.0);
        let to_gb = burst("a", "g-b", 100.0, 1.0);
        let demands = if demand_order_swapped {
            vec![to_ga, to_gb]
        } else {
            vec![to_gb, to_ga]
        };
        let mut policy = MinCostMaxFlowPolicy::new();
        run_march(nodes, edges, &demands, 1.0, &mut policy)
    };

    let output = run(false);
    assert_exact_conservation(&output);
    assert_eq!(output.totals.delivered_bits, 200);

    // "g-a" (first in ascending NodeId order) takes the step-0 contact
    // and lands at latency 2; "g-b" waits one step at a and lands at
    // latency 3 — even though its demand was listed FIRST.
    assert_eq!(edge_steps(&output, 0), &[100, 100, 0, 0, 0], "a->r");
    assert_eq!(edge_steps(&output, 1), &[0, 100, 0, 0, 0], "r->g-a");
    assert_eq!(edge_steps(&output, 2), &[0, 0, 100, 0, 0], "r->g-b");
    let to_ga = latency_for(&output, &node("g-a"));
    assert_eq!(to_ga.delivered_bits, 100);
    assert_eq!(to_ga.min_latency_steps, Some(2));
    assert_eq!(to_ga.max_latency_steps, Some(2));
    assert_eq!(to_ga.latency_bit_steps_sum, 200);
    let to_gb = latency_for(&output, &node("g-b"));
    assert_eq!(to_gb.delivered_bits, 100);
    assert_eq!(to_gb.min_latency_steps, Some(3));
    assert_eq!(to_gb.max_latency_steps, Some(3));
    assert_eq!(to_gb.latency_bit_steps_sum, 300);

    // Sequencing is a property of the DESTINATION ORDER, not the
    // demand order: swapping the request order replays bit-identically.
    assert_eq!(output, run(true), "demand order must not matter");
}

/// Arc-cap rejection: a problem whose time-expanded arc count exceeds
/// `MAX_TIME_EXPANDED_ARCS` is rejected loudly naming
/// `sim_step_s`/`sample_count` — never silently degraded. 6
/// destination runs over 10 edges x 100_000 samples define ~13.2M
/// model arcs.
#[test]
fn prepare_rejects_time_expanded_graphs_above_the_arc_cap() {
    let n = 100_000;
    let names = ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"];
    let nodes: Vec<NetworkNodeSpec> = names
        .iter()
        .map(|name| {
            let buffers: Vec<(&str, BufferSpec)> =
                names.iter().map(|dest| (*dest, infinite())).collect();
            node_spec(name, NodeKind::Spacecraft, &buffers)
        })
        .collect();
    let edges: Vec<DirectedChannel> = (0..names.len())
        .map(|e| {
            channel(
                names[e],
                names[(e + 1) % names.len()],
                LinkDirection::Crosslink,
                0.0,
                vec![false; n],
            )
        })
        .collect();
    let demands: Vec<TrafficDemand> = names[..6]
        .iter()
        .map(|dest| TrafficDemand {
            origin: node("j"),
            destination: node(dest),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1.0 },
        })
        .collect();

    let topology = NetworkTopology::new(nodes, edges).expect("topology should build");
    let capacities = lower_capacities(&topology, 1.0, &vec![Duplex::Fdd; topology.edges.len()])
        .expect("capacity lowering should succeed");
    let problem = RoutingProblem {
        topology: &topology,
        capacities: &capacities,
        contacts: &[],
        demands: &demands,
        step_s: 1.0,
    };
    let err = MinCostMaxFlowPolicy::new()
        .prepare(&problem)
        .expect_err("an over-cap time-expanded graph must be rejected")
        .to_string();
    for needle in [
        "min-cost-max-flow",
        "MAX_TIME_EXPANDED_ARCS",
        "sample_count 100000",
        "sim_step_s",
        "never silently degraded",
    ] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

/// ZERO-HEADROOM RELAY ORACLE (regression): b's recorder equals ONE
/// step of link throughput, so a feasible schedule must drain b
/// before refilling it within the same step. The plan's per-step
/// DOWNSTREAM-FIRST ordering executes the relay's departure before
/// its same-step arrival, delivering the full hand optimum — under
/// BOTH edge declaration orders (executed throughput must never
/// depend on the request's edge order) — with the march's re-clamp a
/// no-op, and never below greedy (the milestone inequality).
#[test]
fn zero_headroom_relay_delivers_the_full_optimum_in_both_edge_orders() {
    // 100 bits generated during step 0 AND during step 1 (two cohorts
    // — the second must pass through b while the first drains).
    let two_step_demand = || TrafficDemand {
        origin: node("a"),
        destination: node("g"),
        generation: DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, 100.0), (2.0, 0.0)],
        },
    };
    let fixture = |downstream_edge_first: bool| {
        let nodes = vec![
            node_spec("a", NodeKind::Spacecraft, &[("g", finite(1_000))]),
            node_spec("b", NodeKind::Spacecraft, &[("g", finite(100))]),
            node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
        ];
        let upstream = channel("a", "b", LinkDirection::Crosslink, 100.0, vec![true; 6]);
        let downstream = channel("b", "g", LinkDirection::Downlink, 100.0, vec![true; 6]);
        let edges = if downstream_edge_first {
            vec![downstream, upstream]
        } else {
            vec![upstream, downstream]
        };
        (nodes, edges, vec![two_step_demand()])
    };

    for downstream_edge_first in [false, true] {
        let (nodes, edges, demands) = fixture(downstream_edge_first);
        let mut policy = RecordingPolicy::new();
        let via_maxflow = run_march(nodes, edges, &demands, 1.0, &mut policy);
        assert_exact_conservation(&via_maxflow);
        assert_eq!(via_maxflow.totals.generated_bits, 200);
        assert_eq!(
            via_maxflow.totals.delivered_bits, 200,
            "zero-headroom pass-through must deliver everything \
             (downstream_edge_first = {downstream_edge_first})"
        );
        assert_eq!(via_maxflow.totals.in_transit_end_bits, 0);
        assert_eq!(via_maxflow.totals.dropped_bits, 0);

        // NO-OP CLAMP ORACLE: even with zero headroom at b, the
        // downstream-first ordering keeps every requested transfer
        // executable bit for bit.
        for (edge_index, series) in via_maxflow.edge_series.iter().enumerate() {
            for (step, &executed) in series.transferred_bits_step.iter().enumerate() {
                let requested: u64 = policy
                    .requested
                    .get(step)
                    .map(|assignments| {
                        assignments
                            .iter()
                            .filter(|assignment| assignment.edge_index == edge_index)
                            .map(|assignment| assignment.bits)
                            .sum()
                    })
                    .unwrap_or(0);
                assert_eq!(
                    requested, executed,
                    "re-clamp must be a no-op at step {step}, edge {edge_index} \
                     (downstream_edge_first = {downstream_edge_first})"
                );
            }
        }

        // The milestone inequality against greedy on the identical net.
        let (nodes, edges, demands) = fixture(downstream_edge_first);
        let mut greedy = GreedyPolicy::new();
        let via_greedy = run_march(nodes, edges, &demands, 1.0, &mut greedy);
        assert!(
            via_maxflow.totals.delivered_bits >= via_greedy.totals.delivered_bits,
            "max-flow ({}) must deliver at least greedy ({})",
            via_maxflow.totals.delivered_bits,
            via_greedy.totals.delivered_bits
        );
    }
}

/// INITIAL-FILL ROUTING ORACLE (regression): bits pre-loaded through
/// `initial_fill_bits` are `gen_step = 0` cohorts to the march, and
/// the model gives them source arcs at `(node, 0)` — max-flow routes
/// them exactly like greedy does, so the milestone inequality holds on
/// pre-loaded recorders too. Conservation with fills:
/// `initial_in_transit + generated == delivered + in_transit_end +
/// dropped`.
#[test]
fn initial_fill_bits_are_routed_at_least_as_well_as_greedy() {
    let fixture = || {
        let nodes = vec![
            node_spec(
                "a",
                NodeKind::Spacecraft,
                &[("g", finite_filled(1_000, 500))],
            ),
            node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
        ];
        let edges = vec![channel(
            "a",
            "g",
            LinkDirection::Downlink,
            100.0,
            vec![true; 10],
        )];
        // A trickle demand alongside the pre-loaded recorder: 1 bit
        // per step over steps 0..=8.
        let demands = vec![TrafficDemand {
            origin: node("a"),
            destination: node("g"),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1.0 },
        }];
        (nodes, edges, demands)
    };

    let (nodes, edges, demands) = fixture();
    let mut maxflow = MinCostMaxFlowPolicy::new();
    let via_maxflow = run_march(nodes, edges, &demands, 1.0, &mut maxflow);

    let (nodes, edges, demands) = fixture();
    let mut greedy = GreedyPolicy::new();
    let via_greedy = run_march(nodes, edges, &demands, 1.0, &mut greedy);

    // Closed form: 500 pre-loaded + 9 generated bits all fit through
    // the 100 bit/step downlink — both policies deliver everything.
    for (output, label) in [(&via_maxflow, "max-flow"), (&via_greedy, "greedy")] {
        assert_eq!(
            500 + output.totals.generated_bits,
            output.totals.delivered_bits
                + output.totals.in_transit_end_bits
                + output.totals.dropped_bits,
            "exact conservation with the 500-bit initial fill ({label})"
        );
        assert_eq!(output.totals.generated_bits, 9, "{label}");
        assert_eq!(
            output.totals.delivered_bits, 509,
            "{label} must route the pre-loaded bits"
        );
        assert_eq!(output.totals.in_transit_end_bits, 0, "{label}");
    }
    assert!(
        via_maxflow.totals.delivered_bits >= via_greedy.totals.delivered_bits,
        "max-flow must deliver at least greedy on pre-loaded recorders"
    );
}

/// Initial fills are routable WITHOUT any demand addressed to their
/// destination: the fill's buffer key alone defines the commodity run
/// (the same rule CGR uses), so a pre-loaded recorder drains through
/// an otherwise idle net.
#[test]
fn initial_fill_bits_route_without_any_demand() {
    let nodes = vec![
        node_spec(
            "a",
            NodeKind::Spacecraft,
            &[("g", finite_filled(1_000, 500))],
        ),
        node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
    ];
    let edges = vec![channel(
        "a",
        "g",
        LinkDirection::Downlink,
        100.0,
        vec![true; 10],
    )];
    let mut policy = MinCostMaxFlowPolicy::new();
    let output = run_march(nodes, edges, &[], 1.0, &mut policy);

    assert_eq!(output.totals.generated_bits, 0);
    assert_eq!(
        output.totals.delivered_bits, 500,
        "the fill drains with no demand at all"
    );
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    // 100 bits per step over steps 0..=4, nothing afterwards.
    assert_eq!(
        edge_steps(&output, 0),
        &[100, 100, 100, 100, 100, 0, 0, 0, 0, 0]
    );
}

/// REVIEW-FIX ORACLE: crossed same-step flows are CANCELLED, never an
/// error. Two spacecraft each pre-loaded with 1 bit for the ground
/// station, a bidirectional crosslink open only at step 0, b's
/// downlink at step 1 and a's at step 2 (1 bit/step everywhere): the
/// SSP tie-breaks legitimately route a's bit `a -> b` at step 0 and
/// b's bit over the FORWARD `b -> a` arc at the same step — a crossed
/// pair, cost-NEUTRAL against two storage steps (storage arcs cost 1
/// exactly like transmission arcs), so it is a member of the min-cost
/// optimum set, NOT a solver invariant breach. The cancellation pass
/// must exchange the cycle for storage (identical net balances), and
/// the plan delivers both bits over the nodes' OWN downlinks instead
/// of failing with "directed transfer cycle".
#[test]
fn crossed_same_step_flows_cancel_instead_of_erroring() {
    let closed_at = |step: usize| -> Vec<bool> { (0..4).map(|i| i == step).collect() };
    let nodes = vec![
        node_spec("a", NodeKind::Spacecraft, &[("g", finite_filled(1_000, 1))]),
        node_spec("b", NodeKind::Spacecraft, &[("g", finite_filled(1_000, 1))]),
        node_spec("g", NodeKind::GroundStation, &[("g", infinite())]),
    ];
    let edges = vec![
        channel("a", "b", LinkDirection::Crosslink, 1.0, closed_at(0)),
        channel("b", "a", LinkDirection::Crosslink, 1.0, closed_at(0)),
        channel("b", "g", LinkDirection::Downlink, 1.0, closed_at(1)),
        channel("a", "g", LinkDirection::Downlink, 1.0, closed_at(2)),
    ];
    let mut policy = MinCostMaxFlowPolicy::new();
    let output = run_march(nodes, edges, &[], 1.0, &mut policy);

    // Conservation with initial fills: `initial_in_transit + generated
    // == delivered + in_transit_end + dropped` (exact, u64).
    assert_eq!(output.totals.generated_bits, 0, "fills only, no demand");
    assert_eq!(output.totals.delivered_bits, 2, "both fills deliver");
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    // The cancelled circulation never marches: the crosslink pair
    // moves NOTHING, each bit rides its own node's downlink.
    assert_eq!(edge_steps(&output, 0), &[0, 0, 0, 0], "a->b cancelled");
    assert_eq!(edge_steps(&output, 1), &[0, 0, 0, 0], "b->a cancelled");
    assert_eq!(edge_steps(&output, 2), &[0, 1, 0, 0], "b's own downlink");
    assert_eq!(edge_steps(&output, 3), &[0, 0, 1, 0], "a's own downlink");
}

/// Bit-identical replay (the REQUIRED N3 determinism invariant): two
/// independent full runs — fresh policy each — compare equal with `==`
/// on the whole `NetworkFlowOutput`.
#[test]
fn full_output_bit_identical_replay() {
    let run = || {
        let (nodes, edges, demands) = line_fixture();
        let mut policy = MinCostMaxFlowPolicy::new();
        run_march(nodes, edges, &demands, 1.0, &mut policy)
    };
    assert_eq!(run(), run(), "replay must be bit-identical");
}
