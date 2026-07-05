//! N3 Contact Graph Routing public-API integration tests.
//!
//! OWNER: P5-routing-cgr. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable, so it guards the re-export
//! wiring of the N3 routing layer (`ContactGraphRoutingPolicy`,
//! `CgrRouteSummary`, `RoutingPolicy`, `RoutingProblem` via
//! `native_core::comms::network`) and its composition with the P1
//! topology artifacts (`NetworkTopology::new`, `lower_capacities`,
//! `contact_plan`) and the P2 march (`NetworkFlowSim::run`).
//!
//! ORACLES (the P5 contract; all exact `==` — integer bits, no
//! tolerance):
//! 1. 3-node line: the computed route follows the scheduled contact
//!    sequence (route table asserted against the contact plan) and the
//!    delivery lands within the predicted arrival samples;
//! 2. disjoint sequential contacts force store-and-forward waiting —
//!    bits sit at the relay until the downlink contact opens, asserted
//!    sample-by-sample on the relay's buffer series;
//! 3. volume exhaustion falls over to the next contact (the
//!    `observe_step` bookkeeping visible in the per-edge transfer
//!    series);
//! 4. unroutable traffic waits with exact conservation (`generated ==
//!    delivered + in_transit_end + dropped`, delivered = dropped = 0);
//! 5. full-output bit-identical replay (`==` on `NetworkFlowOutput`
//!    and on the route table across two independent runs).
//!
//! Fixtures are hand-built `DirectedChannel` series (the P2 test idiom
//! — no `Context`, no kernels: CGR consumes ONLY the scheduled plan,
//! never geometry), with integer rates and a 1 s step so
//! `bits_per_step` round-trips exactly (the documented exactness
//! guarantee): 100 bit/s over 1 s = 100 whole bits per step. One-shot
//! demands use a `PiecewiseTimeline` that generates only during step 0
//! (100 bits), making arrival/latency oracles closed-form.

use std::collections::BTreeMap;

use native_core::comms::{
    LinkDirection,
    network::{
        BufferCapacity, BufferSpec, CgrRouteSummary, Contact, ContactGraphRoutingPolicy,
        DirectedChannel, Duplex, EdgeCapacityGrid, MinCostMaxFlowPolicy, NetworkFlowInput,
        NetworkFlowOutput, NetworkFlowSim, NetworkNodeSpec, NetworkTopology, NodeId, NodeKind,
        RoutingPolicy, RoutingProblem, TrafficDemand, contact_plan, lower_capacities,
    },
    simulation::profile::DataGenerationProfile,
};

/// The shared sim step, seconds: 1 s so integer rates lower to the
/// same integer bit counts (`bits_per_step` exactness).
const STEP_S: f64 = 1.0;

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("test node id is non-empty")
}

/// Node spec with per-destination buffers (`None` capacity = the
/// ground infinite source/sink convention).
fn spec(name: &str, kind: NodeKind, buffers: &[(&str, Option<u64>)]) -> NetworkNodeSpec {
    let buffers: BTreeMap<NodeId, BufferSpec> = buffers
        .iter()
        .map(|&(dest, capacity_bits)| {
            let capacity = match capacity_bits {
                None => BufferCapacity::Infinite,
                Some(bits) => BufferCapacity::FiniteBits(bits),
            };
            (
                node(dest),
                BufferSpec::new(capacity, 0).expect("test buffer spec is valid"),
            )
        })
        .collect();
    NetworkNodeSpec {
        id: node(name),
        kind,
        buffers,
    }
}

/// Directed edge with a constant rate, closed exactly on
/// `closed_samples` (inclusive endpoints).
fn edge(
    from: &str,
    to: &str,
    direction: LinkDirection,
    rate_bps: f64,
    closed_samples: (usize, usize),
    sample_count: usize,
) -> DirectedChannel {
    let (first, last) = closed_samples;
    DirectedChannel {
        from: node(from),
        to: node(to),
        direction,
        rate_bps: vec![rate_bps; sample_count],
        closed: (0..sample_count).map(|i| i >= first && i <= last).collect(),
    }
}

/// One-shot demand: 100 bits generated during step 0, nothing after
/// (the piecewise timeline drops to 0 bit/s at t = 1 s).
fn one_shot_demand(origin: &str, destination: &str) -> TrafficDemand {
    TrafficDemand {
        origin: node(origin),
        destination: node(destination),
        generation: DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, 100.0), (1.0, 0.0)],
        },
    }
}

/// Lower a topology through the P1 chain: capacity grid + scheduled
/// contact plan.
fn lower(topology: &NetworkTopology) -> (EdgeCapacityGrid, Vec<Contact>) {
    let capacities = lower_capacities(topology, STEP_S, &vec![Duplex::Fdd; topology.edges.len()])
        .expect("capacity lowering should succeed");
    let contacts = contact_plan(topology, &capacities).expect("contact plan should succeed");
    (capacities, contacts)
}

/// The route table a fresh policy computes for the problem (prepare
/// only — no march).
fn route_table(
    topology: &NetworkTopology,
    capacities: &EdgeCapacityGrid,
    contacts: &[Contact],
    demands: &[TrafficDemand],
) -> Vec<CgrRouteSummary> {
    let problem = RoutingProblem {
        topology,
        capacities,
        contacts,
        demands,
        step_s: STEP_S,
    };
    let mut policy = ContactGraphRoutingPolicy::new();
    policy.prepare(&problem).expect("prepare should succeed");
    policy.route_summary()
}

/// March the network under a fresh CGR policy.
fn march(
    topology: &NetworkTopology,
    capacities: &EdgeCapacityGrid,
    contacts: &[Contact],
    demands: &[TrafficDemand],
) -> NetworkFlowOutput {
    let input = NetworkFlowInput {
        topology,
        capacities,
        contacts,
        demands,
        step_s: STEP_S,
        power: None,
    };
    let mut policy = ContactGraphRoutingPolicy::new();
    NetworkFlowSim::run(&input, &mut policy).expect("CGR march should succeed")
}

/// The fill series of one `(node, destination)` buffer.
fn fills<'a>(output: &'a NetworkFlowOutput, node_name: &str, dest: &str) -> &'a [u64] {
    &output
        .buffer_series
        .iter()
        .find(|series| series.node == node(node_name) && series.destination == node(dest))
        .unwrap_or_else(|| panic!("buffer series ({node_name}, {dest}) should exist"))
        .fill_bits
}

/// Exact `==` conservation re-check (zero initial fills in every
/// fixture): `generated == delivered + in_transit_end + dropped`.
fn assert_conservation(output: &NetworkFlowOutput) {
    let totals = output.totals;
    assert_eq!(
        totals.generated_bits,
        totals.delivered_bits + totals.in_transit_end_bits + totals.dropped_bits,
        "exact integer-bit conservation"
    );
}

/// The 3-node line a -crosslink-> b -downlink-> g with generous
/// finite spacecraft recorders and the infinite ground sink; the two
/// edges are closed on the given sample runs.
fn line_topology(
    a_to_b_closed: (usize, usize),
    b_to_g_closed: (usize, usize),
    sample_count: usize,
) -> NetworkTopology {
    NetworkTopology::new(
        vec![
            spec("a", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("b", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("g", NodeKind::GroundStation, &[("g", None)]),
        ],
        vec![
            edge(
                "a",
                "b",
                LinkDirection::Crosslink,
                100.0,
                a_to_b_closed,
                sample_count,
            ),
            edge(
                "b",
                "g",
                LinkDirection::Downlink,
                100.0,
                b_to_g_closed,
                sample_count,
            ),
        ],
    )
    .expect("line topology should validate")
}

/// Oracle 1 — 3-node line, both contacts open together: the route
/// table sequences the scheduled contacts (a: e0 then e1, arrival 2;
/// b: e1, arrival 1) and the delivery lands exactly at the predicted
/// arrival sample.
#[test]
fn line_route_follows_the_contact_plan_and_delivers_within_predicted_arrival() {
    let n = 5;
    let topology = line_topology((0, n - 1), (0, n - 1), n);
    let (capacities, contacts) = lower(&topology);
    // The scheduled plan: one maximal run per edge (the final sample
    // carries no step, so runs end at n - 2), sorted by
    // (start_sample, edge_index).
    assert_eq!(
        contacts,
        vec![
            Contact {
                edge_index: 0,
                start_sample: 0,
                end_sample: n - 2,
                volume_bits: 400,
            },
            Contact {
                edge_index: 1,
                start_sample: 0,
                end_sample: n - 2,
                volume_bits: 400,
            },
        ]
    );

    let demands = [one_shot_demand("a", "g")];
    let table = route_table(&topology, &capacities, &contacts, &demands);
    assert_eq!(
        table,
        vec![
            CgrRouteSummary {
                node: node("a"),
                destination: node("g"),
                contact_edges: vec![0, 1],
                earliest_arrival_sample: 2,
            },
            CgrRouteSummary {
                node: node("b"),
                destination: node("g"),
                contact_edges: vec![1],
                earliest_arrival_sample: 1,
            },
        ],
        "the route table follows the scheduled contact sequence"
    );

    let output = march(&topology, &capacities, &contacts, &demands);
    assert_conservation(&output);
    assert_eq!(output.totals.generated_bits, 100);
    assert_eq!(output.totals.delivered_bits, 100);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_eq!(output.totals.in_transit_end_bits, 0);

    // Delivery lands EXACTLY at the predicted arrival sample 2: the
    // destination self-store fills there, one hop per step.
    assert_eq!(fills(&output, "g", "g"), &[0, 0, 100, 100, 100]);
    assert_eq!(
        fills(&output, "a", "g"),
        &[0, 0, 0, 0, 0],
        "generated bits pass through a the same step"
    );
    assert_eq!(
        fills(&output, "b", "g"),
        &[0, 100, 0, 0, 0],
        "one-hop-per-step: b holds the bits exactly one sample"
    );
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        [100, 0, 0, 0, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        [0, 100, 0, 0, 0]
    );

    // Generation-to-delivery latency: generated at step 0, delivered
    // during step 1 — exactly the predicted 2 steps.
    let latency = output
        .latency
        .iter()
        .find(|entry| entry.destination == node("g"))
        .expect("latency entry for g should exist");
    assert_eq!(latency.delivered_bits, 100);
    assert_eq!(latency.min_latency_steps, Some(2));
    assert_eq!(latency.max_latency_steps, Some(2));
    assert_eq!(latency.latency_bit_steps_sum, 200);
    assert_eq!(latency.mean_latency_s, Some(2.0));
}

/// Oracle 2 — disjoint sequential contacts: the crosslink runs during
/// samples 0..=1, the downlink only during 4..=5. The bits MUST sit at
/// b until the downlink contact opens (asserted sample-by-sample),
/// then deliver at the predicted arrival sample 5.
#[test]
fn disjoint_sequential_contacts_force_store_and_forward_waiting() {
    let n = 8;
    let topology = line_topology((0, 1), (4, 5), n);
    let (capacities, contacts) = lower(&topology);
    assert_eq!(
        contacts,
        vec![
            Contact {
                edge_index: 0,
                start_sample: 0,
                end_sample: 1,
                volume_bits: 200,
            },
            Contact {
                edge_index: 1,
                start_sample: 4,
                end_sample: 5,
                volume_bits: 200,
            },
        ]
    );

    let demands = [one_shot_demand("a", "g")];
    let table = route_table(&topology, &capacities, &contacts, &demands);
    assert_eq!(
        table,
        vec![
            CgrRouteSummary {
                node: node("a"),
                destination: node("g"),
                contact_edges: vec![0, 1],
                earliest_arrival_sample: 5,
            },
            CgrRouteSummary {
                node: node("b"),
                destination: node("g"),
                contact_edges: vec![1],
                earliest_arrival_sample: 5,
            },
        ],
        "the arrival rule waits for the downlink window: max(4, 1) + 1 = 5"
    );

    let output = march(&topology, &capacities, &contacts, &demands);
    assert_conservation(&output);
    assert_eq!(output.totals.delivered_bits, 100);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_eq!(output.totals.in_transit_end_bits, 0);

    // Sample-by-sample: the bits hop to b during step 0, SIT there
    // through the gap (samples 1..=4), move during step 4, and land at
    // g at the predicted arrival sample 5.
    assert_eq!(fills(&output, "a", "g"), &[0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(
        fills(&output, "b", "g"),
        &[0, 100, 100, 100, 100, 0, 0, 0],
        "store-and-forward: bits wait at b until the downlink opens"
    );
    assert_eq!(fills(&output, "g", "g"), &[0, 0, 0, 0, 0, 100, 100, 100]);
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        [100, 0, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        [0, 0, 0, 0, 100, 0, 0, 0],
        "the downlink moves the bits in its very first active step"
    );

    // Latency = the full store-and-forward wait: delivered during step
    // 4, generated at step 0 — 5 steps.
    let latency = output
        .latency
        .iter()
        .find(|entry| entry.destination == node("g"))
        .expect("latency entry for g should exist");
    assert_eq!(latency.min_latency_steps, Some(5));
    assert_eq!(latency.max_latency_steps, Some(5));
    assert_eq!(latency.latency_bit_steps_sum, 500);
    assert_eq!(latency.mean_latency_s, Some(5.0));
}

/// Two parallel a -> g downlinks: edge 0 short and small (one 60-bit
/// sample), edge 1 long and roomy — the exhaustion-fallover fixture.
fn parallel_downlinks_topology(sample_count: usize) -> NetworkTopology {
    NetworkTopology::new(
        vec![
            spec("a", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("g", NodeKind::GroundStation, &[("g", None)]),
        ],
        vec![
            edge(
                "a",
                "g",
                LinkDirection::Downlink,
                60.0,
                (0, 0),
                sample_count,
            ),
            edge(
                "a",
                "g",
                LinkDirection::Downlink,
                100.0,
                (0, sample_count - 1),
                sample_count,
            ),
        ],
    )
    .expect("parallel-downlink topology should validate")
}

/// Oracle 3 — volume exhaustion falls over to the next contact: the
/// tie-broken first choice (edge 0) carries its full 60-bit volume in
/// step 0 and exhausts; the remaining 40 bits re-route over edge 1 the
/// very next step (never a stale route).
#[test]
fn volume_exhaustion_falls_over_to_the_next_contact() {
    let n = 6;
    let topology = parallel_downlinks_topology(n);
    let (capacities, contacts) = lower(&topology);
    assert_eq!(
        contacts,
        vec![
            Contact {
                edge_index: 0,
                start_sample: 0,
                end_sample: 0,
                volume_bits: 60,
            },
            Contact {
                edge_index: 1,
                start_sample: 0,
                end_sample: n - 2,
                volume_bits: 500,
            },
        ]
    );

    let demands = [one_shot_demand("a", "g")];
    // The prepare-time table: both contacts arrive at sample 1 with
    // one hop — the lexicographic edge tie-break picks edge 0.
    let table = route_table(&topology, &capacities, &contacts, &demands);
    assert_eq!(
        table,
        vec![CgrRouteSummary {
            node: node("a"),
            destination: node("g"),
            contact_edges: vec![0],
            earliest_arrival_sample: 1,
        }]
    );

    let output = march(&topology, &capacities, &contacts, &demands);
    assert_conservation(&output);
    assert_eq!(output.totals.delivered_bits, 100);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_eq!(output.totals.in_transit_end_bits, 0);

    // Step 0 drains contact 0 completely (60 bits); the fallover moves
    // the remaining 40 bits over edge 1 during step 1.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        [60, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        [0, 40, 0, 0, 0, 0],
        "exhaustion falls over to the next scheduled contact"
    );
    assert_eq!(fills(&output, "g", "g"), &[0, 60, 100, 100, 100, 100]);
    assert_eq!(fills(&output, "a", "g"), &[0, 40, 0, 0, 0, 0]);

    // Latency split: 60 bits in 1 step, 40 bits in 2 steps.
    let latency = output
        .latency
        .iter()
        .find(|entry| entry.destination == node("g"))
        .expect("latency entry for g should exist");
    assert_eq!(latency.delivered_bits, 100);
    assert_eq!(latency.min_latency_steps, Some(1));
    assert_eq!(latency.max_latency_steps, Some(2));
    assert_eq!(latency.latency_bit_steps_sum, 140);
    assert_eq!(latency.mean_latency_s, Some(1.4));
}

/// Oracle 4 — unroutable traffic waits with exact conservation: a has
/// no outgoing contact at all, so every generated bit stays in a's
/// buffer — visible in-transit, never dropped, never delivered, and
/// the conservation identity still holds with `==`.
#[test]
fn unroutable_traffic_waits_with_exact_conservation() {
    let n = 6;
    let topology = NetworkTopology::new(
        vec![
            spec("a", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("b", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("g", NodeKind::GroundStation, &[("g", None)]),
        ],
        vec![edge(
            "b",
            "g",
            LinkDirection::Downlink,
            100.0,
            (0, n - 1),
            n,
        )],
    )
    .expect("unroutable topology should validate");
    let (capacities, contacts) = lower(&topology);

    // Continuous generation at a: 100 bits per step, steps 0..=4 (the
    // final sample never generates).
    let demands = [TrafficDemand {
        origin: node("a"),
        destination: node("g"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 100.0 },
    }];

    // The route table has no (a, g) entry — only b can reach g.
    let table = route_table(&topology, &capacities, &contacts, &demands);
    assert_eq!(
        table,
        vec![CgrRouteSummary {
            node: node("b"),
            destination: node("g"),
            contact_edges: vec![0],
            earliest_arrival_sample: 1,
        }],
        "the unroutable (a, g) pair is absent from the table"
    );

    let output = march(&topology, &capacities, &contacts, &demands);
    assert_conservation(&output);
    assert_eq!(output.totals.generated_bits, 500);
    assert_eq!(output.totals.delivered_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_eq!(
        output.totals.in_transit_end_bits, 500,
        "unroutable bits wait visibly as in-transit"
    );
    assert_eq!(
        fills(&output, "a", "g"),
        &[0, 100, 200, 300, 400, 500],
        "every generated bit accumulates at a, sample by sample"
    );
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        [0, 0, 0, 0, 0, 0],
        "the b -> g edge never moves a bit"
    );
    let latency = output
        .latency
        .iter()
        .find(|entry| entry.destination == node("g"))
        .expect("latency entry for g should exist");
    assert_eq!(latency.delivered_bits, 0);
    assert_eq!(latency.min_latency_steps, None);
    assert_eq!(latency.max_latency_steps, None);
    assert_eq!(latency.mean_latency_s, None);
}

/// Regression — the route table must follow the marching `now`: the
/// earliest-arrival metric ages with every step for an always-open
/// relay chain (arrival `now + 2`) while a not-yet-open direct
/// window's stays constant, so the fresh per-step search hands the
/// traffic to the wide direct downlink the moment its window wins. A
/// stale prepare-time table (neither exhaustion nor expiry ever fires
/// here) would ride the relay forever, leave the direct window idle,
/// and strand the final cohort at the relay — delivering 800 instead
/// of the full 900 that max-flow moves on the identical feasible net
/// (the milestone `CGR == max-flow` oracle).
#[test]
fn aging_relay_route_yields_to_a_later_direct_window_and_matches_maxflow() {
    let n = 10;
    let topology = NetworkTopology::new(
        vec![
            spec("a", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("b", NodeKind::Spacecraft, &[("g", Some(10_000))]),
            spec("g", NodeKind::GroundStation, &[("g", None)]),
        ],
        vec![
            edge("a", "b", LinkDirection::Crosslink, 100.0, (0, n - 2), n),
            edge("b", "g", LinkDirection::Downlink, 100.0, (0, n - 2), n),
            // The direct downlink: closed from sample 2, wide enough
            // (200 bit/step) to absorb the waiting backlog.
            edge("a", "g", LinkDirection::Downlink, 200.0, (2, n - 2), n),
        ],
    )
    .expect("crossover topology should validate");
    let (capacities, contacts) = lower(&topology);
    // Constant generation at a: 100 bits per step, steps 0..=8.
    let demands = [TrafficDemand {
        origin: node("a"),
        destination: node("g"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 100.0 },
    }];

    let output = march(&topology, &capacities, &contacts, &demands);
    assert_conservation(&output);
    assert_eq!(output.totals.generated_bits, 900);
    assert_eq!(
        output.totals.delivered_bits, 900,
        "the fresh table must hand the backlog to the direct window"
    );
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);

    // Step 0: the relay chain (arrival 2) beats the future direct
    // window (arrival 3) — 100 bits ride it. Step 1 ties on arrival 3
    // and fewest hops picks the (still closed) direct window: the
    // bits WAIT. From step 2 the open direct window wins outright and
    // carries the 200-bit backlog, then 100 per step.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        [100, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        "a->b carries only the step-0 cohort"
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        [0, 100, 0, 0, 0, 0, 0, 0, 0, 0],
        "b relays it one step later"
    );
    assert_eq!(
        output.edge_series[2].transferred_bits_step,
        [0, 0, 200, 100, 100, 100, 100, 100, 100, 0],
        "the direct window carries the backlog and every later cohort"
    );

    // == max-flow on the identical feasible net (the milestone
    // oracle; a stale table delivered 800 here).
    let input = NetworkFlowInput {
        topology: &topology,
        capacities: &capacities,
        contacts: &contacts,
        demands: &demands,
        step_s: STEP_S,
        power: None,
    };
    let mut maxflow = MinCostMaxFlowPolicy::new();
    let via_maxflow =
        NetworkFlowSim::run(&input, &mut maxflow).expect("max-flow march should succeed");
    assert_eq!(
        output.totals.delivered_bits, via_maxflow.totals.delivered_bits,
        "CGR == max-flow delivered on the feasible crossover net"
    );
}

/// Oracle 5 — bit-identical replay (the REQUIRED determinism
/// invariant): two independent builds and marches of the stateful
/// exhaustion-fallover scenario compare equal with `==` — the full
/// `NetworkFlowOutput` AND the prepare-time route table.
#[test]
fn replay_is_bit_identical() {
    let run = || {
        let topology = parallel_downlinks_topology(6);
        let (capacities, contacts) = lower(&topology);
        let demands = [one_shot_demand("a", "g")];
        let table = route_table(&topology, &capacities, &contacts, &demands);
        let output = march(&topology, &capacities, &contacts, &demands);
        (table, output)
    };
    let (first_table, first_output) = run();
    let (second_table, second_output) = run();
    assert_eq!(first_table, second_table, "route-table replay");
    assert_eq!(first_output, second_output, "full-output replay");
}
