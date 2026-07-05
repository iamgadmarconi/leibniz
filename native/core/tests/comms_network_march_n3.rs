//! N3 network-march public-API integration tests.
//!
//! OWNER: P2-network-march. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N3 march layer (`NetworkFlowInput`,
//! `NetworkFlowSim`, `NetworkFlowOutput`, `NetworkFlowTotals`,
//! `NodeDestinationSeries`, `EdgeFlowSeries`, `DeliveryLatency` via
//! `native_core::comms::network`) and the FROZEN march semantics
//! against the P1 graph shapes and the P3 routing seam.
//!
//! ORACLES (the P2 contract; all exact `==` unless stated):
//! 1. 2-node march reproduces `PairFlowSim` semantics on a single
//!    edge: fills, per-step transfers, and delivered totals
//!    bit-identical to the N1 pair march on the identical channel —
//!    drain-only AND with generation through the ONE shared
//!    generation-volume home (`graph::generated_bits_for_step`);
//! 2. 3-node relay A -> B -> G: exact conservation
//!    (`initial_in_transit + generated == delivered + in_transit_end +
//!    dropped`, delivered == destination self-store delta), the
//!    one-hop-per-step store-and-forward fills sample-by-sample, and
//!    the generation-to-delivery latency closed form (min/max/bit-step
//!    sum, seconds only at the reporting boundary);
//! 3. free-space backpressure: a small relay recorder pins the A -> B
//!    hop EXACTLY at the free space — never one bit beyond — with the
//!    full oscillating fill/transfer pattern hand-computed;
//! 4. drop-new overflow AFTER the step's transfers with FIFO
//!    (oldest-first) forwarding: the surviving delivered cohorts carry
//!    the OLD gen_steps (drop-newest proven through the latency
//!    oracle) and the open-window step drops nothing;
//! 5. assignments execute IN RETURNED ORDER with live clamping (the
//!    same step's outcome differs when a scripted policy reorders
//!    them, both orders conserving exactly);
//! 6. LOUD bad-assignment errors naming `policy.name()` and the step
//!    (out-of-range `edge_index`, unregistered destination `NodeId`);
//! 7. full-output bit-identical replay (`==` on `NetworkFlowOutput`
//!    across two runs).
//!
//! Fixtures are hand-built channels/topologies (the P2 contract: NO
//! dependency on the P3-P5 policies — scripted test-local
//! `RoutingPolicy` impls drive the march; capacities are hand-lowered
//! whole-bit grids honoring the P1 rule `bits[e][n-1] = 0`). Integer
//! rates and steps keep every oracle exactly representable, so all
//! assertions hold with `==` (no float tolerance anywhere).

use std::collections::BTreeMap;

use native_core::{
    comms::{
        link::budget::LinkDirection,
        network::{
            BufferCapacity, BufferSnapshot, BufferSpec, DirectedChannel, DirectedFlowSpec, Duplex,
            EdgeAssignment, EdgeCapacityGrid, LabeledFlowSpec, NetworkFlowInput, NetworkFlowOutput,
            NetworkFlowSim, NetworkNodeSpec, NetworkTopology, NodeId, NodeKind, PairFlowInput,
            PairFlowSim, RoutingPolicy, RoutingProblem, TrafficDemand,
        },
        simulation::profile::DataGenerationProfile,
    },
    runtime::errors::LeibnizResult,
};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("node id should build")
}

fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
        .expect("buffer spec should build")
}

fn infinite(initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits).expect("buffer spec should build")
}

/// Hand-built node spec (the P1 shapes; fields public).
fn node_spec(name: &str, kind: NodeKind, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    NetworkNodeSpec {
        id: node(name),
        kind,
        buffers: buffers
            .iter()
            .map(|(dest, spec)| (node(dest), *spec))
            .collect(),
    }
}

/// Hand-built directed edge on an `n`-sample grid: constant rate,
/// explicit closure (the march reads the endpoints; the hand-lowered
/// capacity grid is the integer-bit source of truth).
fn edge(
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

/// Hand-lowered capacity grid: `cap` whole bits per closed non-final
/// step per edge, index `n - 1` forced 0 (the P1 `lower_capacities`
/// rule — no step follows the final sample).
fn hand_grid(caps_closed: &[(u64, &[bool])]) -> EdgeCapacityGrid {
    EdgeCapacityGrid {
        bits: caps_closed
            .iter()
            .map(|&(cap, closed)| {
                let n = closed.len();
                closed
                    .iter()
                    .enumerate()
                    .map(|(i, &closed)| if closed && i + 1 < n { cap } else { 0 })
                    .collect()
            })
            .collect(),
    }
}

/// Static per-(node index, destination) forwarding table: forward the
/// FULL forwardable amount of each routed pair every step
/// (deterministic BTree iteration) — the minimal scripted
/// store-and-forward driver the P2 oracles need (NO dependency on the
/// P3-P5 policies).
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

/// Fixed per-step assignment script (empty for unscripted steps) —
/// drives the order-sensitivity and LOUD-error oracles.
struct ScriptedPolicy {
    script: BTreeMap<usize, Vec<EdgeAssignment>>,
}

impl ScriptedPolicy {
    fn new(script: &[(usize, Vec<EdgeAssignment>)]) -> Self {
        Self {
            script: script.iter().cloned().collect(),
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
}

fn assignment(edge_index: usize, dest: &str, bits: u64) -> EdgeAssignment {
    EdgeAssignment {
        edge_index,
        destination: node(dest),
        bits,
    }
}

/// Fill series of the `(node, destination)` pair (panics when absent —
/// the fixtures register every asserted pair).
fn fills<'a>(output: &'a NetworkFlowOutput, node_name: &str, dest: &str) -> &'a [u64] {
    &output
        .buffer_series
        .iter()
        .find(|series| series.node == node(node_name) && series.destination == node(dest))
        .unwrap_or_else(|| panic!("buffer series ({node_name}, {dest}) should exist"))
        .fill_bits
}

/// Assert the EXACT network conservation identity and the internal
/// output consistency rules on any march output:
/// `initial_in_transit + generated == delivered + in_transit_end +
/// dropped` (pure `u64`, `==`), delivered == the sum of destination
/// self-store deltas, the totals fields match the series, the latency
/// and drop lists integrate to the totals, and every edge's final
/// transfer entry is 0.
fn assert_exact_conservation(output: &NetworkFlowOutput) {
    let mut initial_in_transit = 0_u64;
    let mut in_transit_end = 0_u64;
    let mut self_store_delta = 0_u64;
    for series in &output.buffer_series {
        let first = *series.fill_bits.first().expect("non-empty series");
        let last = *series.fill_bits.last().expect("non-empty series");
        if series.node == series.destination {
            self_store_delta += last - first;
        } else {
            initial_in_transit += first;
            in_transit_end += last;
        }
    }
    assert_eq!(
        output.totals.delivered_bits, self_store_delta,
        "delivered must equal the destination self-store deltas"
    );
    assert_eq!(
        output.totals.in_transit_end_bits, in_transit_end,
        "in-transit end must equal the non-self final fills"
    );
    assert_eq!(
        initial_in_transit + output.totals.generated_bits,
        output.totals.delivered_bits
            + output.totals.in_transit_end_bits
            + output.totals.dropped_bits,
        "EXACT conservation identity"
    );
    assert_eq!(
        output
            .latency
            .iter()
            .map(|latency| latency.delivered_bits)
            .sum::<u64>(),
        output.totals.delivered_bits,
        "per-destination delivered integrates to the total"
    );
    assert_eq!(
        output
            .dropped_bits_by_destination
            .iter()
            .map(|(_, bits)| bits)
            .sum::<u64>(),
        output.totals.dropped_bits,
        "per-destination dropped integrates to the total"
    );
    for (e, series) in output.edge_series.iter().enumerate() {
        assert_eq!(
            *series.transferred_bits_step.last().expect("non-empty"),
            0,
            "edge {e}: the final sample transfers nothing (no step follows)"
        );
    }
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

// ---------------------------------------------------------------------------
// Oracle 1: the 2-node march reproduces PairFlowSim on a single edge
// ---------------------------------------------------------------------------

/// One spacecraft draining a prefilled recorder to an infinite ground
/// sink over a rectangular window — the N-node march and the N1
/// `PairFlowSim` must agree bit-for-bit on fills, per-step transfers,
/// and delivered totals (no generation: the drain-only semantics).
#[test]
fn two_node_march_reproduces_pair_flow_drain_semantics() {
    let n = 12;
    let mut closed = vec![false; n];
    closed[4..8].fill(true);
    let rate_bps = 4000.0;
    let channel = edge(
        "sc",
        "gs",
        LinkDirection::Downlink,
        rate_bps,
        closed.clone(),
    );

    // The N1 pair march (zero-rate profile: drain only).
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
    let pair = PairFlowSim::run(&PairFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        first: Some(LabeledFlowSpec {
            label: "downlink",
            spec: DirectedFlowSpec {
                channel: &channel,
                generation: &generation,
                source_buffer: finite(1_000_000, 6000),
                destination_store: infinite(0),
            },
        }),
        second: None,
    })
    .expect("pair march should run")
    .first
    .expect("downlink series present");

    // The N-node march on the identical single edge (4000 bits per
    // closed step — the hand-lowered bits_per_step(4000, 1.0) values).
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 6000))],
            ),
        ],
        edges: vec![channel],
        sample_count: n,
    };
    let grid = hand_grid(&[(4000, &closed)]);
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &[],
            step_s: 1.0,
            power: None,
        },
        &mut policy,
    )
    .expect("network march should run");

    assert_eq!(fills(&output, "sc", "gs"), &pair.source_fill_bits[..]);
    assert_eq!(fills(&output, "gs", "gs"), &pair.destination_fill_bits[..]);
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        pair.transferred_bits_step
    );
    assert_eq!(
        output.totals.delivered_bits,
        *pair.cumulative_delivered_bits.last().expect("non-empty")
    );
    assert_eq!(output.totals.generated_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_exact_conservation(&output);
}

/// The same 2-node equivalence WITH generation: the march generates
/// through `graph::generated_bits_for_step` (the ONE shared
/// generation-volume home) and must land on the identical integers the
/// N1 pair march computes from the same profile — including the
/// pass-through rule (bits generated within a step transfer within it)
/// and the final-sample never-evaluated rule.
#[test]
fn two_node_march_reproduces_pair_flow_with_generation() {
    let n = 12;
    let mut closed = vec![false; n];
    closed[4..8].fill(true);
    let channel = edge("sc", "gs", LinkDirection::Downlink, 4000.0, closed.clone());
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 1000.0 };

    let pair = PairFlowSim::run(&PairFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        first: Some(LabeledFlowSpec {
            label: "downlink",
            spec: DirectedFlowSpec {
                channel: &channel,
                generation: &generation,
                source_buffer: finite(1_000_000, 2000),
                destination_store: infinite(0),
            },
        }),
        second: None,
    })
    .expect("pair march should run")
    .first
    .expect("downlink series present");

    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 2000))],
            ),
        ],
        edges: vec![channel],
        sample_count: n,
    };
    let grid = hand_grid(&[(4000, &closed)]);
    let demands = [TrafficDemand {
        origin: node("sc"),
        destination: node("gs"),
        generation,
    }];
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &demands,
            step_s: 1.0,
            power: None,
        },
        &mut policy,
    )
    .expect("network march should run");

    // Bit-identical to the N1 closed form (asserted there):
    // fill rises 1000/step, the window drains min(4000, fill + 1000),
    // pass-through keeps the recorder at 0 while the window holds.
    assert_eq!(fills(&output, "sc", "gs"), &pair.source_fill_bits[..]);
    assert_eq!(fills(&output, "gs", "gs"), &pair.destination_fill_bits[..]);
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        pair.transferred_bits_step
    );
    assert_eq!(
        output.totals.generated_bits,
        *pair.cumulative_generated_bits.last().expect("non-empty"),
        "the shared generation home must produce the N1 integers"
    );
    assert_eq!(
        output.totals.delivered_bits,
        *pair.cumulative_delivered_bits.last().expect("non-empty")
    );
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 2: 3-node relay conservation + latency closed form
// ---------------------------------------------------------------------------

/// A -crosslink-> B -downlink-> G store-and-forward: one-hop-per-step
/// fills sample-by-sample, exact conservation, and the
/// generation-to-delivery latency closed form (initial fills are
/// gen_step-0 cohorts; a delivery during step `i` reports
/// `latency_steps = i + 1`). A zero-activity destination ("sat-b",
/// registered as a buffer key on A) reports a `None`-latency entry.
#[test]
fn three_node_relay_conservation_and_latency_closed_form() {
    let n = 8;
    let step_s = 10.0;
    let closed = vec![true; n];
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sat-a",
                NodeKind::Spacecraft,
                &[
                    ("gs", finite(1_000_000, 10_000)),
                    ("sat-b", finite(1000, 0)),
                ],
            ),
            node_spec("sat-b", NodeKind::Spacecraft, &[("gs", finite(100_000, 0))]),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                LinkDirection::Crosslink,
                300.0,
                closed.clone(),
            ),
            edge(
                "sat-b",
                "gs",
                LinkDirection::Downlink,
                200.0,
                closed.clone(),
            ),
        ],
        sample_count: n,
    };
    // bits_per_step(300, 10) = 3000 / bits_per_step(200, 10) = 2000.
    let grid = hand_grid(&[(3000, &closed), (2000, &closed)]);
    let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &[],
            step_s,
            power: None,
        },
        &mut policy,
    )
    .expect("network march should run");

    // Hand-marched closed form: A drains 3000/step toward B; B (one
    // hop per step: its receipts forward only from the NEXT step)
    // drains 2000/step toward G.
    assert_eq!(
        fills(&output, "sat-a", "gs"),
        &[10_000, 7000, 4000, 1000, 0, 0, 0, 0]
    );
    assert_eq!(
        fills(&output, "sat-b", "gs"),
        &[0, 3000, 4000, 5000, 4000, 2000, 0, 0]
    );
    assert_eq!(
        fills(&output, "gs", "gs"),
        &[0, 0, 2000, 4000, 6000, 8000, 10_000, 10_000]
    );
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![3000, 3000, 3000, 1000, 0, 0, 0, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        vec![0, 2000, 2000, 2000, 2000, 2000, 0, 0]
    );

    // Latency closed form: 2000-bit deliveries during steps 1..=5 of
    // gen_step-0 cohorts -> latencies 2, 3, 4, 5, 6 steps.
    assert_eq!(output.latency.len(), 2, "one entry per destination");
    let gs_latency = &output.latency[0];
    assert_eq!(gs_latency.destination, node("gs"));
    assert_eq!(gs_latency.delivered_bits, 10_000);
    assert_eq!(gs_latency.min_latency_steps, Some(2));
    assert_eq!(gs_latency.max_latency_steps, Some(6));
    assert_eq!(
        gs_latency.latency_bit_steps_sum,
        2000 * (2 + 3 + 4 + 5 + 6) as u128
    );
    // Seconds ONLY at the reporting boundary: mean = (40000 / 10000)
    // steps * 10 s = 40 s, exactly representable.
    assert_eq!(gs_latency.mean_latency_s, Some(40.0));
    // The zero-activity destination reports None latencies.
    let idle = &output.latency[1];
    assert_eq!(idle.destination, node("sat-b"));
    assert_eq!(idle.delivered_bits, 0);
    assert_eq!(idle.min_latency_steps, None);
    assert_eq!(idle.max_latency_steps, None);
    assert_eq!(idle.latency_bit_steps_sum, 0);
    assert_eq!(idle.mean_latency_s, None);
    assert_eq!(
        output.dropped_bits_by_destination,
        vec![(node("gs"), 0), (node("sat-b"), 0)]
    );

    assert_eq!(output.totals.generated_bits, 0);
    assert_eq!(output.totals.delivered_bits, 10_000);
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 3: free-space backpressure never moves one bit beyond
// ---------------------------------------------------------------------------

/// A small relay recorder (2500 bits) pins the A -> B hop exactly at
/// its free space every step — the oscillating fill/transfer pattern
/// is hand-computed and asserted sample-by-sample, and B's fill never
/// exceeds its capacity by one bit.
#[test]
fn free_space_backpressure_never_moves_one_bit_beyond() {
    let n = 8;
    let closed = vec![true; n];
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sat-a",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 10_000))],
            ),
            node_spec("sat-b", NodeKind::Spacecraft, &[("gs", finite(2500, 0))]),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                LinkDirection::Crosslink,
                3000.0,
                closed.clone(),
            ),
            edge(
                "sat-b",
                "gs",
                LinkDirection::Downlink,
                2000.0,
                closed.clone(),
            ),
        ],
        sample_count: n,
    };
    let grid = hand_grid(&[(3000, &closed), (2000, &closed)]);
    let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &[],
            step_s: 1.0,
            power: None,
        },
        &mut policy,
    )
    .expect("network march should run");

    // Hand-marched: A executes before B each step (the table order),
    // so A sees B's STEP-START free space; the pattern oscillates.
    assert_eq!(
        fills(&output, "sat-a", "gs"),
        &[10_000, 7500, 7500, 5500, 5000, 3000, 2500, 500]
    );
    assert_eq!(
        fills(&output, "sat-b", "gs"),
        &[0, 2500, 500, 2000, 500, 2000, 500, 2000]
    );
    assert_eq!(
        fills(&output, "gs", "gs"),
        &[0, 0, 2000, 2500, 4500, 5000, 7000, 7500]
    );
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![2500, 0, 2000, 500, 2000, 500, 2000, 0],
        "the A -> B hop moves EXACTLY B's free space, never one bit beyond"
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        vec![0, 2000, 500, 2000, 500, 2000, 500, 0]
    );
    for &fill in fills(&output, "sat-b", "gs") {
        assert!(fill <= 2500, "B's recorder never exceeds its capacity");
    }
    assert_eq!(output.totals.dropped_bits, 0, "backpressure, not drops");
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 4: drop-new AFTER transfer + FIFO forwarding (latency proof)
// ---------------------------------------------------------------------------

/// A full 1000-bit recorder generating 500 bits/step against a closed
/// gate drops EXACTLY the newest cohort each no-transfer step; the
/// step the window opens transfers BEFORE the clamp (dropping
/// nothing), and FIFO forwarding delivers the OLDEST cohorts first —
/// proven through the latency oracle (survivors carry gen_step 0 and
/// the pass-through cohorts, never the dropped middle ones).
#[test]
fn drop_new_overflow_after_transfer_with_fifo_latency() {
    let n = 6;
    let mut closed = vec![false; n];
    closed[3..].fill(true);
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec("sc", NodeKind::Spacecraft, &[("gs", finite(1000, 1000))]),
        ],
        edges: vec![edge(
            "sc",
            "gs",
            LinkDirection::Downlink,
            2000.0,
            closed.clone(),
        )],
        sample_count: n,
    };
    let grid = hand_grid(&[(2000, &closed)]);
    let demands = [TrafficDemand {
        origin: node("sc"),
        destination: node("gs"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 500.0 },
    }];
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &demands,
            step_s: 1.0,
            power: None,
        },
        &mut policy,
    )
    .expect("network march should run");

    // Steps 0-2 (gate closed): fill 1000 + 500 generated -> the NEWEST
    // 500 (that step's cohort) drops AFTER the (zero) transfer. Step 3
    // (gate open, cap 2000): 1000 + 500 forwardable transfer entirely
    // — drop-new AFTER transfer means NOTHING drops. Step 4: the 500
    // pass-through bits transfer.
    assert_eq!(fills(&output, "sc", "gs"), &[1000, 1000, 1000, 1000, 0, 0]);
    assert_eq!(fills(&output, "gs", "gs"), &[0, 0, 0, 0, 1500, 2000]);
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![0, 0, 0, 1500, 500, 0]
    );
    assert_eq!(output.totals.generated_bits, 2500, "steps 0-4 generate");
    assert_eq!(output.totals.delivered_bits, 2000);
    assert_eq!(output.totals.dropped_bits, 1500, "500 per closed step");
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.dropped_bits_by_destination, vec![(node("gs"), 1500)]);

    // The latency oracle PROVES the drop-new order: survivors are the
    // gen_step-0 initial fill (1000 bits, delivered during step 3 ->
    // latency 4) and the pass-through cohorts (500 bits at gen_step 3
    // and 500 at gen_step 4, each latency 1). Oldest-dropped would
    // have delivered gen_steps 1-2 instead (latencies 2-3).
    let gs_latency = &output.latency[0];
    assert_eq!(gs_latency.destination, node("gs"));
    assert_eq!(gs_latency.delivered_bits, 2000);
    assert_eq!(gs_latency.min_latency_steps, Some(1));
    assert_eq!(gs_latency.max_latency_steps, Some(4));
    assert_eq!(
        gs_latency.latency_bit_steps_sum,
        (1000 * 4 + 500 + 500) as u128
    );
    // mean = 5000 / 2000 * 1.0 s = 2.5 s, exactly representable.
    assert_eq!(gs_latency.mean_latency_s, Some(2.5));
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 5: assignments execute IN RETURNED ORDER
// ---------------------------------------------------------------------------

/// The same step's outcome depends on the returned order (live
/// clamping): draining the full relay BEFORE the upstream hop frees
/// space the upstream hop can use within the same step; the reverse
/// order clamps the upstream hop to zero. Both orders conserve
/// exactly.
#[test]
fn assignments_execute_in_returned_order() {
    let n = 3;
    let closed = vec![true; n];
    let build_topology = || NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sat-a",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 5000))],
            ),
            node_spec("sat-b", NodeKind::Spacecraft, &[("gs", finite(1000, 1000))]),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                LinkDirection::Crosslink,
                3000.0,
                closed.clone(),
            ),
            edge(
                "sat-b",
                "gs",
                LinkDirection::Downlink,
                1000.0,
                closed.clone(),
            ),
        ],
        sample_count: n,
    };
    let topology = build_topology();
    let grid = hand_grid(&[(3000, &closed), (1000, &closed)]);
    let run = |script: &[(usize, Vec<EdgeAssignment>)]| {
        NetworkFlowSim::run(
            &NetworkFlowInput {
                topology: &topology,
                capacities: &grid,
                contacts: &[],
                demands: &[],
                step_s: 1.0,
                power: None,
            },
            &mut ScriptedPolicy::new(script),
        )
        .expect("network march should run")
    };

    // Upstream first: B starts full, so A -> B clamps to 0; B's drain
    // executes after.
    let upstream_first = run(&[(
        0,
        vec![assignment(0, "gs", 5000), assignment(1, "gs", 1000)],
    )]);
    assert_eq!(
        upstream_first.edge_series[0].transferred_bits_step,
        vec![0, 0, 0]
    );
    assert_eq!(
        upstream_first.edge_series[1].transferred_bits_step,
        vec![1000, 0, 0]
    );

    // Drain first: B empties, freeing 1000 bits of space the SAME
    // step's A -> B hop then fills.
    let drain_first = run(&[(
        0,
        vec![assignment(1, "gs", 1000), assignment(0, "gs", 5000)],
    )]);
    assert_eq!(
        drain_first.edge_series[0].transferred_bits_step,
        vec![1000, 0, 0]
    );
    assert_eq!(
        drain_first.edge_series[1].transferred_bits_step,
        vec![1000, 0, 0]
    );

    assert_exact_conservation(&upstream_first);
    assert_exact_conservation(&drain_first);
}

// ---------------------------------------------------------------------------
// Oracle 6: LOUD bad-assignment errors
// ---------------------------------------------------------------------------

/// A malformed assignment rejects loudly naming `policy.name()` and
/// the step — out-of-range `edge_index` and unregistered destination
/// `NodeId` (the frozen march contract).
#[test]
fn loud_bad_assignment_errors_name_policy_and_step() {
    let n = 4;
    let closed = vec![true; n];
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 5000))],
            ),
        ],
        edges: vec![edge(
            "sc",
            "gs",
            LinkDirection::Downlink,
            1000.0,
            closed.clone(),
        )],
        sample_count: n,
    };
    let grid = hand_grid(&[(1000, &closed)]);
    let run = |script: &[(usize, Vec<EdgeAssignment>)]| {
        NetworkFlowSim::run(
            &NetworkFlowInput {
                topology: &topology,
                capacities: &grid,
                contacts: &[],
                demands: &[],
                step_s: 1.0,
                power: None,
            },
            &mut ScriptedPolicy::new(script),
        )
    };

    expect_validation_error(
        run(&[(1, vec![assignment(3, "gs", 100)])]),
        &["test-scripted", "edge_index 3", "1 edges", "step 1"],
    );
    expect_validation_error(
        run(&[(2, vec![assignment(0, "nowhere", 100)])]),
        &[
            "test-scripted",
            "unregistered destination",
            "nowhere",
            "step 2",
        ],
    );
}

// ---------------------------------------------------------------------------
// Oracle 7: bit-identical replay
// ---------------------------------------------------------------------------

/// Two independent marches of the same inputs (fresh policy state each
/// run) compare equal with `==` on the full `NetworkFlowOutput` — the
/// REQUIRED determinism invariant.
#[test]
fn full_output_bit_identical_replay() {
    let build = || {
        let n = 20;
        let mut isl_closed = vec![false; n];
        isl_closed[2..12].fill(true);
        let mut down_closed = vec![false; n];
        down_closed[6..18].fill(true);
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
                node_spec(
                    "sat-a",
                    NodeKind::Spacecraft,
                    &[("gs", finite(50_000, 12_345))],
                ),
                node_spec("sat-b", NodeKind::Spacecraft, &[("gs", finite(4000, 0))]),
            ],
            edges: vec![
                edge(
                    "sat-a",
                    "sat-b",
                    LinkDirection::Crosslink,
                    3000.0,
                    isl_closed.clone(),
                ),
                edge(
                    "sat-b",
                    "gs",
                    LinkDirection::Downlink,
                    2000.0,
                    down_closed.clone(),
                ),
            ],
            sample_count: n,
        };
        let grid = hand_grid(&[(3000, &isl_closed), (2000, &down_closed)]);
        let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
        let output = NetworkFlowSim::run(
            &NetworkFlowInput {
                topology: &topology,
                capacities: &grid,
                contacts: &[],
                demands: &[],
                step_s: 1.5,
                power: None,
            },
            &mut policy,
        )
        .expect("network march should run");
        assert_exact_conservation(&output);
        output
    };
    assert_eq!(build(), build(), "replay must be bit-identical");
}

// ---------------------------------------------------------------------------
// Frozen final-sample rule: generation volume never evaluated
// ---------------------------------------------------------------------------

/// REGRESSION (the N1/C6 frozen rule the march step 2 generalizes):
/// the final grid sample's generation volume is never evaluated — a
/// profile whose rate at the final grid time puts `rate * dt` above
/// the `bits_per_step` `2^53` bound must NOT reject the run (nothing
/// accumulates that volume; the N1 `PairFlowSim` accepts the identical
/// profile).
#[test]
fn final_sample_generation_volume_never_evaluated() {
    let n = 2;
    let closed = vec![true; n];
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec("sc", NodeKind::Spacecraft, &[("gs", finite(1_000_000, 0))]),
        ],
        edges: vec![edge(
            "sc",
            "gs",
            LinkDirection::Downlink,
            1000.0,
            closed.clone(),
        )],
        sample_count: n,
    };
    let grid = hand_grid(&[(1000, &closed)]);
    // The last knot lands exactly on the final grid time (1.0 s) with
    // rate * dt = 1e16 > 2^53.
    let demands = [TrafficDemand {
        origin: node("sc"),
        destination: node("gs"),
        generation: DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, 0.0), (1.0, 1.0e16)],
        },
    }];
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = NetworkFlowSim::run(
        &NetworkFlowInput {
            topology: &topology,
            capacities: &grid,
            contacts: &[],
            demands: &demands,
            step_s: 1.0,
            power: None,
        },
        &mut policy,
    )
    .expect("the final sample's generation volume is unused and must not reject");
    // The only step (starting at sample 0) generates 0 bits.
    assert_eq!(output.totals.generated_bits, 0);
    assert_eq!(output.edge_series[0].transferred_bits_step, vec![0, 0]);
    assert_exact_conservation(&output);
}
