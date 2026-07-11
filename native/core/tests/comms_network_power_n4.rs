//! N4 network power-gating public-API integration tests.
//!
//! OWNER: P2-network-power-gating. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards
//! the re-export wiring of the N4 power layer (`NetworkPowerInput`,
//! `NodePowerModel`, `NodePowerSeries` via `native_core::comms::network`
//! and the power-extended `NetworkFlowInput`/`NetworkFlowOutput`) and
//! the FROZEN march power hooks against the P1 graph shapes and the P3
//! routing seam.
//!
//! ORACLES (the P2 contract; all exact `==` — the power fixtures are
//! DYADIC (capacity 100 Wh, DoD 0.5 -> floor exactly 50 Wh, both
//! efficiencies 1.0, `step_s = 3600` s so `delta_wh == net_w`), so
//! every f64 op is exact and every assertion holds bitwise, the C7
//! test idiom):
//! 1. power-gated vs ungated delivered-bits delta closed form: the
//!    same scenario run gated and ungated differs by EXACTLY the
//!    gated-away whole-step transfers (power only zeroes whole-step
//!    edge transfers — `bits_per_step` stays the single rounding
//!    point);
//! 2. gate recovery after recharge: a solar pulse lifts the projected
//!    state back above the DoD floor and transmission resumes on the
//!    exact step the FROZEN `transmit_gate_allows` rule predicts;
//! 3. ground Tx is UNGATED (the frozen convention): a power model on a
//!    GroundStation node rejects loudly; an uplink from an unpowered
//!    ground keeps flowing while the powered spacecraft's own Tx edge
//!    is gated;
//! 4. `power: None` regression: no power series, and every flow
//!    channel bit-identical to a NEVER-gating powered run of the same
//!    scenario (the hooks change nothing but the telemetry);
//! 5. EXACT conservation with gating active (`initial_in_transit +
//!    generated == delivered + in_transit_end + dropped`, pure `u64`
//!    `==`) — gating shifts bits between the delivered and
//!    in-transit/dropped terms, never out of the identity;
//! 6. bit-identical replay of a powered march (`==` on the full
//!    `NetworkFlowOutput`, power telemetry included).
//!
//! Fixtures are hand-built channels/topologies (the P2 contract: NO
//! dependency on the P3-P5 policies — a scripted table policy drives
//! the march; capacities are hand-lowered whole-bit grids honoring the
//! P1 rule `bits[e][n-1] = 0`); solar series are hand-built (the
//! application layer owns `Context`/SPICE — the P4 service builds real
//! series through `power/energy.rs::solar_input_w`).

use std::collections::BTreeMap;

use native_core::{
    comms::{
        link::budget::LinkDirection,
        network::{
            BufferCapacity, BufferSnapshot, BufferSpec, DirectedChannel, EdgeAssignment,
            EdgeCapacityGrid, NetworkFlowInput, NetworkFlowOutput, NetworkFlowSim, NetworkNodeSpec,
            NetworkPowerInput, NetworkTopology, NodeId, NodeKind, NodePowerModel, RoutingPolicy,
            RoutingProblem, TrafficDemand,
        },
        simulation::profile::DataGenerationProfile,
    },
    mission::power::BatterySpec,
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
/// always closed (the march reads the endpoints; the hand-lowered
/// capacity grid is the integer-bit source of truth).
fn edge(from: &str, to: &str, direction: LinkDirection, n: usize) -> DirectedChannel {
    DirectedChannel {
        from: node(from),
        to: node(to),
        direction,
        rate_bps: vec![0.0; n],
        closed: vec![true; n],
    }
}

/// Hand-lowered capacity grid: `cap` whole bits per non-final step per
/// edge, index `n - 1` forced 0 (the P1 `lower_capacities` rule — no
/// step follows the final sample).
fn hand_grid(caps: &[u64], n: usize) -> EdgeCapacityGrid {
    EdgeCapacityGrid {
        bits: caps
            .iter()
            .map(|&cap| (0..n).map(|i| if i + 1 < n { cap } else { 0 }).collect())
            .collect(),
    }
}

/// The DYADIC battery every power oracle uses: capacity 100 Wh, DoD
/// 0.5 (floor exactly 50 Wh), both efficiencies 1.0 — with
/// `STEP_S = 3600` every Wh op is exact (`delta_wh == net_w`).
fn dyadic_battery() -> BatterySpec {
    BatterySpec::new(100.0, 0.5, 1.0, 1.0).expect("battery spec should build")
}

/// One sim hour per step: `net_power_w * step_s / 3600 == net_power_w`
/// exactly, keeping every battery closed form dyadic.
const STEP_S: f64 = 3600.0;

fn power_model(
    name: &str,
    base_load_w: f64,
    loads: &[(usize, f64)],
    solar_input_w: Vec<f64>,
) -> NodePowerModel {
    let battery = dyadic_battery();
    // The same battery's capacity as the P7 start state keeps every
    // pinned golden output bit-identical to the frozen pre-P7
    // start-FULL behavior.
    let initial_battery_wh = battery.capacity_wh();
    NodePowerModel {
        node: node(name),
        battery,
        initial_battery_wh,
        base_load_w,
        edge_transmit_loads_w: loads.to_vec(),
        solar_input_w,
    }
}

/// Static per-(node index, destination) forwarding table: forward the
/// FULL forwardable amount of each routed pair every step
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

fn run(
    topology: &NetworkTopology,
    grid: &EdgeCapacityGrid,
    demands: &[TrafficDemand],
    policy: &mut dyn RoutingPolicy,
    power: Option<&NetworkPowerInput>,
) -> LeibnizResult<NetworkFlowOutput> {
    NetworkFlowSim::run(
        &NetworkFlowInput {
            topology,
            capacities: grid,
            contacts: &[],
            demands,
            step_s: STEP_S,
            power,
        },
        policy,
    )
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

/// Assert the EXACT network conservation identity on any march output:
/// `initial_in_transit + generated == delivered + in_transit_end +
/// dropped` (pure `u64`, `==`), with delivered == the sum of
/// destination self-store deltas.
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

/// The 2-node downlink fixture every scalar oracle uses: sc -> gs, one
/// edge, `cap` whole bits per non-final step, prefilled recorder.
fn downlink_fixture(
    n: usize,
    cap: u64,
    initial_fill_bits: u64,
) -> (NetworkTopology, EdgeCapacityGrid) {
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, initial_fill_bits))],
            ),
        ],
        edges: vec![edge("sc", "gs", LinkDirection::Downlink, n)],
        sample_count: n,
    };
    let grid = hand_grid(&[cap], n);
    (topology, grid)
}

// ---------------------------------------------------------------------------
// Oracle 1: power-gated vs ungated delivered delta, closed form
// ---------------------------------------------------------------------------

/// Base 2 W + transmit 30 W against a 100 Wh / floor-50 battery with
/// no solar: the FROZEN gate transmits on step 0 only (projected
/// 100 - 32 = 68 >= 50) and gates every later step (step 1 projects
/// 68 - 32 = 36 < 50, and the base drain alone never recovers above
/// the transmit projection). Ungated the same scenario drains
/// 4000 bits every step, so the delivered delta is EXACTLY the five
/// gated-away whole-step transfers — power adds no rounding point.
#[test]
fn power_gated_vs_ungated_delivered_delta_closed_form() {
    let n = 7; // steps 0..=5
    let (topology, grid) = downlink_fixture(n, 4_000, 50_000);
    // Gate closed form (delta_wh == net_w exactly): step 0 projects
    // 100 - 32 = 68 >= 50 -> ON; step 1 projects 68 - 32 = 36 < 50 ->
    // OFF... with base 2 W the battery then drains 2 Wh per gated
    // step: 68, 66, 64, 62 — never back above the transmit projection.
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 2.0, &[(0, 30.0)], vec![0.0; n])],
    };

    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let gated = run(&topology, &grid, &[], &mut policy, Some(&power)).expect("gated march");
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let ungated = run(&topology, &grid, &[], &mut policy, None).expect("ungated march");

    // Ungated: 6 steps x 4000 bits = 24_000 delivered.
    assert_eq!(ungated.totals.delivered_bits, 24_000);
    assert_eq!(
        ungated.edge_series[0].transferred_bits_step,
        vec![4_000; 6].into_iter().chain([0]).collect::<Vec<_>>()
    );
    // Gated: only step 0 transmits (4000 bits).
    assert_eq!(gated.totals.delivered_bits, 4_000);
    assert_eq!(
        gated.edge_series[0].transferred_bits_step,
        vec![4_000, 0, 0, 0, 0, 0, 0]
    );
    // The delta is EXACTLY the five gated-away whole-step transfers.
    assert_eq!(
        ungated.totals.delivered_bits - gated.totals.delivered_bits,
        5 * 4_000,
        "power only zeroes whole-step transfers — no new rounding point"
    );

    // Power telemetry, bit-exact dyadic closed form.
    let series = &gated.power_series[0];
    assert_eq!(series.node, node("sc"));
    assert_eq!(
        series.battery_wh,
        vec![100.0, 68.0, 66.0, 64.0, 62.0, 60.0, 58.0]
    );
    assert_eq!(
        series.total_load_w,
        vec![32.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0],
        "transmit load only on the moved step; the final sample is base"
    );
    assert_eq!(
        series.transmit_suppressed,
        vec![false, true, true, true, true, true, false]
    );
    assert!(ungated.power_series.is_empty(), "power: None -> no series");

    assert_exact_conservation(&gated);
    assert_exact_conservation(&ungated);
}

/// The at-least gate boundary (condition 2 of the FROZEN C7 rule): a
/// projection landing EXACTLY on the floor still transmits. With base
/// 0 W and transmit 25 W the battery walks 100 -> 75 -> 50 over two ON
/// steps; at exactly the floor condition 1 (STRICTLY above) turns the
/// gate OFF for good.
#[test]
fn gate_at_least_boundary_transmits_onto_the_exact_floor() {
    let n = 6; // steps 0..=4
    let (topology, grid) = downlink_fixture(n, 1_000, 50_000);
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 0.0, &[(0, 25.0)], vec![0.0; n])],
    };
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = run(&topology, &grid, &[], &mut policy, Some(&power)).expect("powered march");

    // Step 0: 100 - 25 = 75 >= 50 ON; step 1: 75 - 25 = 50 >= 50 ON
    // (the at-least boundary); step 2: battery AT the floor — OFF by
    // the STRICT condition 1.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![1_000, 1_000, 0, 0, 0, 0]
    );
    assert_eq!(
        output.power_series[0].battery_wh,
        vec![100.0, 75.0, 50.0, 50.0, 50.0, 50.0]
    );
    assert_eq!(
        output.power_series[0].transmit_suppressed,
        vec![false, false, true, true, true, false]
    );
    assert_eq!(output.totals.delivered_bits, 2_000);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 2: gate recovery after recharge
// ---------------------------------------------------------------------------

/// A solar pulse recharges the battery and transmission resumes on the
/// EXACT step the frozen rule predicts: dark steps 0-1 drain 100 ->
/// 68 -> 50 (transmitting once), the battery parks at the floor
/// (suppressed), the step-2/3 solar pulse recharges to full THROUGH
/// the min/max assignment clamp (charging is allowed below the gate),
/// and the pulse itself already lifts the projection above the floor —
/// transmission resumes DURING the first lit step.
#[test]
fn gate_recovers_after_solar_recharge() {
    let n = 7; // steps 0..=5
    let (topology, grid) = downlink_fixture(n, 1_000, 50_000);
    // Solar: dark, dark, 100 W, 100 W, dark, dark, dark.
    let solar = vec![0.0, 0.0, 100.0, 100.0, 0.0, 0.0, 0.0];
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 0.0, &[(0, 32.0)], solar)],
    };
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = run(&topology, &grid, &[], &mut policy, Some(&power)).expect("powered march");

    // Step 0: 100 - 32 = 68 >= 50 ON -> b 68. Step 1: 68 - 32 = 36 <
    // 50 OFF (suppressed) -> b stays 68 (no load). Step 2 (lit): 68 +
    // (100 - 32) = 136 >= 50 ON -> b = min(68 + 68, 100) = 100 (the
    // assignment clamp). Step 3 (lit): ON, b stays 100. Step 4 (dark):
    // 100 - 32 = 68 >= 50 ON -> b 68. Step 5: 68 - 32 = 36 < 50 OFF.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![1_000, 0, 1_000, 1_000, 1_000, 0, 0],
        "transmission resumes during the FIRST lit step"
    );
    assert_eq!(
        output.power_series[0].battery_wh,
        vec![100.0, 68.0, 68.0, 100.0, 100.0, 68.0, 68.0]
    );
    assert_eq!(
        output.power_series[0].total_load_w,
        vec![32.0, 0.0, 32.0, 32.0, 32.0, 0.0, 0.0]
    );
    assert_eq!(
        output.power_series[0].transmit_suppressed,
        vec![false, true, false, false, false, true, false]
    );
    assert_eq!(output.totals.delivered_bits, 4_000);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 3: ground Tx is UNGATED (the frozen convention)
// ---------------------------------------------------------------------------

/// A power model on a GroundStation node rejects loudly naming the
/// node, the kind, and the convention.
#[test]
fn power_on_ground_node_rejected() {
    let (topology, grid) = downlink_fixture(4, 1_000, 5_000);
    let power = NetworkPowerInput {
        nodes: vec![power_model("gs", 0.0, &[], vec![0.0; 4])],
    };
    expect_validation_error(
        run(
            &topology,
            &grid,
            &[],
            &mut TablePolicy::new(&[]),
            Some(&power),
        ),
        &[
            "nodes[0].node",
            "gs",
            "GroundStation",
            "Spacecraft",
            "UNGATED",
        ],
    );
}

/// An Rx edge cannot be declared as a transmit load: an uplink INTO
/// the powered spacecraft rejects naming the edge endpoints (power
/// gates only the node's OWN Tx edges).
#[test]
fn rx_edge_declared_as_transmit_load_rejected() {
    let n = 4;
    let topology = NetworkTopology {
        nodes: vec![
            node_spec(
                "gs",
                NodeKind::GroundStation,
                &[("gs", infinite(0)), ("sc", infinite(5_000))],
            ),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[("gs", finite(1_000_000, 0)), ("sc", finite(1_000_000, 0))],
            ),
        ],
        edges: vec![
            edge("gs", "sc", LinkDirection::Uplink, n),
            edge("sc", "gs", LinkDirection::Downlink, n),
        ],
        sample_count: n,
    };
    let grid = hand_grid(&[1_000, 1_000], n);
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 0.0, &[(0, 30.0)], vec![0.0; n])],
    };
    expect_validation_error(
        run(
            &topology,
            &grid,
            &[],
            &mut TablePolicy::new(&[]),
            Some(&power),
        ),
        &[
            "nodes[0].edge_transmit_loads_w[0]",
            "Tx edge FROM \"sc\"",
            "\"gs\" -> \"sc\"",
        ],
    );
}

/// The UNGATED uplink keeps flowing while the powered spacecraft's own
/// downlink is power-gated: ground -> space delivery continues every
/// step, space -> ground stops after the gate trips.
#[test]
fn ground_uplink_flows_while_spacecraft_downlink_gated() {
    let n = 6; // steps 0..=4
    let topology = NetworkTopology {
        nodes: vec![
            node_spec(
                "gs",
                NodeKind::GroundStation,
                &[("gs", infinite(0)), ("sc", infinite(50_000))],
            ),
            node_spec(
                "sc",
                NodeKind::Spacecraft,
                &[
                    ("gs", finite(1_000_000, 50_000)),
                    ("sc", finite(1_000_000, 0)),
                ],
            ),
        ],
        edges: vec![
            edge("gs", "sc", LinkDirection::Uplink, n),
            edge("sc", "gs", LinkDirection::Downlink, n),
        ],
        sample_count: n,
    };
    let grid = hand_grid(&[2_000, 4_000], n);
    // Transmit 30 W on the downlink only; base 2 W. Gate: ON on step 0
    // (projects 68), OFF from step 1 (projects 36 < 50).
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 2.0, &[(1, 30.0)], vec![0.0; n])],
    };
    let mut policy = TablePolicy::new(&[((0, "sc"), 0), ((1, "gs"), 1)]);
    let output = run(&topology, &grid, &[], &mut policy, Some(&power)).expect("powered march");

    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![2_000, 2_000, 2_000, 2_000, 2_000, 0],
        "the ground Tx uplink is UNGATED — it flows every step"
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        vec![4_000, 0, 0, 0, 0, 0],
        "the spacecraft's own Tx edge gates after step 0"
    );
    // Uplink deliveries land in sc's self-store: 5 x 2000.
    assert_eq!(
        fills(&output, "sc", "sc"),
        &[0, 2_000, 4_000, 6_000, 8_000, 10_000]
    );
    assert_eq!(output.totals.delivered_bits, 10_000 + 4_000);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 4: power-None regression (bit-identical flow channels)
// ---------------------------------------------------------------------------

/// `power: None` carries no power series and every flow channel equals
/// the N3 closed form; a NEVER-gating powered run (abundant solar) of
/// the same scenario matches it bit-for-bit on every non-power channel
/// — the hooks change nothing but the telemetry.
#[test]
fn power_none_bit_identical_regression() {
    let n = 8;
    let (topology, grid) = downlink_fixture(n, 3_000, 10_000);
    let demands = [TrafficDemand {
        origin: node("sc"),
        destination: node("gs"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1.0 },
    }];

    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let ungated = run(&topology, &grid, &demands, &mut policy, None).expect("ungated march");
    assert!(ungated.power_series.is_empty());
    // N3 closed form: 3600 bits generated per step (1 bps x 3600 s),
    // pass-through; the drain moves min(3000, fill + 3600).
    assert_eq!(
        ungated.edge_series[0].transferred_bits_step,
        vec![3_000, 3_000, 3_000, 3_000, 3_000, 3_000, 3_000, 0]
    );
    assert_eq!(ungated.totals.generated_bits, 7 * 3_600);
    assert_eq!(ungated.totals.delivered_bits, 7 * 3_000);

    // Never-gating powered run: abundant solar keeps the gate ON.
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 2.0, &[(0, 30.0)], vec![1.0e6; n])],
    };
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let powered = run(&topology, &grid, &demands, &mut policy, Some(&power)).expect("powered");
    assert_eq!(powered.buffer_series, ungated.buffer_series);
    assert_eq!(powered.edge_series, ungated.edge_series);
    assert_eq!(powered.latency, ungated.latency);
    assert_eq!(
        powered.dropped_bits_by_destination,
        ungated.dropped_bits_by_destination
    );
    assert_eq!(powered.totals, ungated.totals);
    assert_eq!(powered.power_series.len(), 1);
    assert_eq!(
        powered.power_series[0].transmit_suppressed,
        vec![false; n],
        "the never-tripping gate suppresses nothing"
    );

    assert_exact_conservation(&ungated);
    assert_exact_conservation(&powered);
}

// ---------------------------------------------------------------------------
// Oracle 5: EXACT conservation with gating active
// ---------------------------------------------------------------------------

/// Gating plus generation plus a finite recorder: the suppressed steps
/// back the recorder up to its capacity and the drop-new overflow
/// takes over — the identity
/// `generated == delivered + in_transit_end + dropped` holds EXACTLY
/// (pure `u64` `==`), with every term hand-computed.
#[test]
fn exact_conservation_with_gating_active() {
    let n = 7; // steps 0..=5
    let topology = NetworkTopology {
        nodes: vec![
            node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
            node_spec("sc", NodeKind::Spacecraft, &[("gs", finite(2_000, 0))]),
        ],
        edges: vec![edge("sc", "gs", LinkDirection::Downlink, n)],
        sample_count: n,
    };
    let grid = hand_grid(&[1_000], n);
    // 1800 bits generated per step (0.5 bps x 3600 s — dyadic, exact).
    let demands = [TrafficDemand {
        origin: node("sc"),
        destination: node("gs"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 0.5 },
    }];
    // Transmit 40 W, no base, no solar: gate ON on step 0 only
    // (projects 60 >= 50; then 60 - 40 = 20 < 50 gates for good — no
    // load means the battery parks at 60).
    let power = NetworkPowerInput {
        nodes: vec![power_model("sc", 0.0, &[(0, 40.0)], vec![0.0; n])],
    };
    let mut policy = TablePolicy::new(&[((1, "gs"), 0)]);
    let output = run(&topology, &grid, &demands, &mut policy, Some(&power)).expect("powered");

    // Step 0 (ON): gen 1800, move 1000, fill 800. Step 1 (OFF): fill
    // 2600 -> drop-new 600 -> 2000. Steps 2-5 (OFF): each generates
    // 1800 into a full recorder — 1800 dropped per step.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![1_000, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        fills(&output, "sc", "gs"),
        &[0, 800, 2_000, 2_000, 2_000, 2_000, 2_000]
    );
    assert_eq!(output.totals.generated_bits, 6 * 1_800);
    assert_eq!(output.totals.delivered_bits, 1_000);
    assert_eq!(output.totals.in_transit_end_bits, 2_000);
    assert_eq!(output.totals.dropped_bits, 600 + 4 * 1_800);
    assert_eq!(
        output.totals.generated_bits,
        output.totals.delivered_bits
            + output.totals.in_transit_end_bits
            + output.totals.dropped_bits,
        "EXACT: gating shifts bits into in-transit/dropped, never away"
    );
    assert_eq!(
        output.power_series[0].battery_wh,
        vec![100.0, 60.0, 60.0, 60.0, 60.0, 60.0, 60.0]
    );
    assert_eq!(
        output.power_series[0].transmit_suppressed,
        vec![false, true, true, true, true, true, false]
    );
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 6: bit-identical powered replay
// ---------------------------------------------------------------------------

/// Two independent powered marches (fresh policy state each run,
/// gating active, generation and a solar pulse in play) compare equal
/// with `==` on the full `NetworkFlowOutput` — the REQUIRED
/// determinism invariant, power telemetry included.
#[test]
fn powered_march_bit_identical_replay() {
    let build = || {
        let n = 12;
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("gs", NodeKind::GroundStation, &[("gs", infinite(0))]),
                node_spec(
                    "sat-a",
                    NodeKind::Spacecraft,
                    &[("gs", finite(50_000, 12_345))],
                ),
                node_spec("sat-b", NodeKind::Spacecraft, &[("gs", finite(4_000, 0))]),
            ],
            edges: vec![
                edge("sat-a", "sat-b", LinkDirection::Crosslink, n),
                edge("sat-b", "gs", LinkDirection::Downlink, n),
            ],
            sample_count: n,
        };
        let grid = hand_grid(&[3_000, 2_000], n);
        let demands = [TrafficDemand {
            origin: node("sat-a"),
            destination: node("gs"),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 0.25 },
        }];
        let mut solar = vec![0.0; n];
        solar[5..9].fill(75.0);
        let power = NetworkPowerInput {
            nodes: vec![
                power_model("sat-a", 2.0, &[(0, 30.0)], solar.clone()),
                power_model("sat-b", 1.0, &[(1, 45.0)], solar),
            ],
        };
        let mut policy = TablePolicy::new(&[((1, "gs"), 0), ((2, "gs"), 1)]);
        let output =
            run(&topology, &grid, &demands, &mut policy, Some(&power)).expect("powered march");
        assert_exact_conservation(&output);
        output
    };
    let first = build();
    let second = build();
    assert_eq!(first, second, "powered replay must be bit-identical");
    // The scenario actually exercises the gate (both spacecraft trip).
    assert!(
        first
            .power_series
            .iter()
            .any(|series| series.transmit_suppressed.iter().any(|&s| s)),
        "the replay fixture must exercise active gating"
    );
}
