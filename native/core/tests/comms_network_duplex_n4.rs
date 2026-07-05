//! N4 duplex-capacity public-API integration tests.
//!
//! OWNER: P1-duplex-capacity. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N4 duplex seam (`Duplex`,
//! `allocated_transmit_time_s`, `lower_capacities` with the parallel
//! `duplexes` slice, `reverse_edge_index`, `validate_duplexes` via
//! `native_core::comms::network`) and the FROZEN N4 semantics through
//! the full N-node path (topology -> duplex validation -> capacity
//! lowering -> contact plan -> `NetworkFlowSim` march).
//!
//! ORACLES (the P1 contract; all exact `==` — dyadic rates/steps/
//! shares keep every closed form exactly representable, no float
//! tolerance anywhere):
//! 1. FDD independent up/down conservation on a 2-node net through the
//!    N-node path: each direction delivers ITS OWN closed form,
//!    unaffected by the other, and the EXACT identity holds
//!    (`initial_in_transit + generated == delivered + in_transit_end +
//!    dropped`);
//! 2. TDD half-duplex time-share conservation: with share `s` and both
//!    directions closed every step, each executed step moves EXACTLY
//!    `floor(rate * (step_s * s))` bits (the allocation modifies the
//!    SECONDS argument BEFORE the `bits_per_step` floor — never a
//!    post-floor), and the identity stays exact under saturation;
//! 3. exactly-one-closed gets the FULL step (the FROZEN
//!    `allocated_transmit_time_s` rule read through
//!    `lower_capacities`);
//! 4. the FROZEN pairing rule (`validate_duplexes`): shares summing to
//!    exactly 1.0 pass (no exact-equality trap), sums above 1.0 and
//!    every malformed pairing (missing reverse, mixed Fdd/HalfDuplex,
//!    ambiguous parallel duplicates, junk share, length mismatch)
//!    reject naming `edges[index]`;
//! 5. N3 all-`Fdd` regression: the lowered grid is bit-identical to
//!    the hand-computed FROZEN N3 rule (`bits_per_step(rate, step_s)`
//!    on closed non-final samples, else 0 — the pre-N4 baseline);
//! 6. bit-identical replay of the full duplex pipeline (`==` on
//!    `NetworkFlowOutput` across two runs).
//!
//! The pair layer (`PairFlowSim` / `TwoNodeFlowSim`) keeps calling THE
//! single-home `allocated_transmit_time_s` and stays bit-identical —
//! the existing comms_network_flow_n1 / comms_network_isl_n2 suites
//! are the regression there; this file covers the N-node reading
//! (`downlink_share` = the DECLARING edge's OWN transmit-time fraction
//! of the shared step when BOTH directions are closed).

use std::collections::BTreeMap;

use native_core::comms::{
    link::budget::LinkDirection,
    network::{
        BufferCapacity, BufferSpec, DirectedChannel, Duplex, GreedyPolicy, NetworkFlowInput,
        NetworkFlowOutput, NetworkFlowSim, NetworkNodeSpec, NetworkTopology, NodeId, NodeKind,
        TrafficDemand, allocated_transmit_time_s, bits_per_step, contact_plan, lower_capacities,
        reverse_edge_index, validate_duplexes,
    },
    simulation::profile::DataGenerationProfile,
};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// Sim march step, seconds (dyadic-friendly: every share used below
/// keeps `step_s * share` exactly representable).
const STEP_S: f64 = 10.0;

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
fn node_spec(name: &str, kind: NodeKind, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    NetworkNodeSpec {
        id: node(name),
        kind,
        buffers: buffers
            .iter()
            .map(|(dest, spec)| (node(dest), *spec))
            .collect::<BTreeMap<NodeId, BufferSpec>>(),
    }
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

/// The 2-node up/down fixture: sc-1 <-> gs-1 with edge 0 the downlink
/// (rate `down_bps`) and edge 1 the uplink (rate `up_bps`), buffers
/// sized so nothing overflows in any scenario below (ground infinite —
/// the FROZEN source/sink convention; spacecraft finite recorder).
fn pair_topology(
    down_bps: f64,
    up_bps: f64,
    down_closed: &[bool],
    up_closed: &[bool],
) -> NetworkTopology {
    NetworkTopology::new(
        vec![
            node_spec(
                "sc-1",
                NodeKind::Spacecraft,
                &[
                    ("gs-1", finite(1_000_000, 0)),
                    ("sc-1", finite(1_000_000, 0)),
                ],
            ),
            node_spec(
                "gs-1",
                NodeKind::GroundStation,
                &[("sc-1", infinite()), ("gs-1", infinite())],
            ),
        ],
        vec![
            edge(
                "sc-1",
                "gs-1",
                LinkDirection::Downlink,
                down_bps,
                down_closed,
            ),
            edge("gs-1", "sc-1", LinkDirection::Uplink, up_bps, up_closed),
        ],
    )
    .expect("pair topology should build")
}

/// Simultaneous up + down demands at constant generation rates.
fn pair_demands(down_gen_bps: f64, up_gen_bps: f64) -> Vec<TrafficDemand> {
    vec![
        TrafficDemand {
            origin: node("sc-1"),
            destination: node("gs-1"),
            generation: DataGenerationProfile::ConstantRate {
                rate_bps: down_gen_bps,
            },
        },
        TrafficDemand {
            origin: node("gs-1"),
            destination: node("sc-1"),
            generation: DataGenerationProfile::ConstantRate {
                rate_bps: up_gen_bps,
            },
        },
    ]
}

/// Run the full N-node pipeline: validate the duplex pairing, lower
/// the duplex-aware capacities, derive the contact plan, and march
/// with the greedy policy.
fn run_pipeline(
    topology: &NetworkTopology,
    duplexes: &[Duplex],
    demands: &[TrafficDemand],
) -> NetworkFlowOutput {
    validate_duplexes(topology, duplexes).expect("duplex pairing should validate");
    let capacities = lower_capacities(topology, STEP_S, duplexes).expect("lowering should succeed");
    let contacts = contact_plan(topology, &capacities).expect("contact plan should build");
    let input = NetworkFlowInput {
        topology,
        capacities: &capacities,
        contacts: &contacts,
        demands,
        step_s: STEP_S,
        power: None,
    };
    let mut policy = GreedyPolicy::new();
    NetworkFlowSim::run(&input, &mut policy).expect("march should succeed")
}

/// Assert the EXACT conservation identity on the totals (no initial
/// fills anywhere in these fixtures, so `initial_in_transit == 0`).
fn assert_exact_conservation(output: &NetworkFlowOutput) {
    assert_eq!(
        output.totals.generated_bits,
        output.totals.delivered_bits
            + output.totals.in_transit_end_bits
            + output.totals.dropped_bits,
        "exact conservation identity"
    );
}

/// Delivered bits for one destination (the per-destination latency
/// report is the delivered-by-destination home).
fn delivered_to(output: &NetworkFlowOutput, destination: &str) -> u64 {
    output
        .latency
        .iter()
        .find(|entry| entry.destination == node(destination))
        .map(|entry| entry.delivered_bits)
        .unwrap_or_else(|| panic!("latency entry for destination {destination} should exist"))
}

// ---------------------------------------------------------------------------
// Oracle 1: FDD independent up/down conservation (2-node, N-node path)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST — FDD: both directions get the FULL step
/// independently; each delivers ITS OWN closed form (capacity is never
/// the binding constraint here, so delivered == generated per
/// direction) and the identity holds exactly.
#[test]
fn fdd_independent_up_down_conservation_closed_form() {
    let n = 8;
    let closed = vec![true; n];
    // Capacities: 4000 * 10 = 40_000 (down) / 3000 * 10 = 30_000 (up)
    // bits per step — far above the generated 10_000 / 5_000 bits per
    // step, so every cohort forwards the step it is generated.
    let topology = pair_topology(4000.0, 3000.0, &closed, &closed);
    let demands = pair_demands(1000.0, 500.0);
    let duplexes = [Duplex::Fdd, Duplex::Fdd];
    let output = run_pipeline(&topology, &duplexes, &demands);

    // 7 executed steps (the final sample only records state): each
    // direction delivers exactly what it generated, independently.
    assert_eq!(delivered_to(&output, "gs-1"), 7 * 10_000, "downlink");
    assert_eq!(delivered_to(&output, "sc-1"), 7 * 5_000, "uplink");
    assert_eq!(output.totals.generated_bits, 7 * 15_000);
    assert_eq!(output.totals.delivered_bits, 7 * 15_000);
    assert_eq!(output.totals.in_transit_end_bits, 0);
    assert_eq!(output.totals.dropped_bits, 0);
    assert_exact_conservation(&output);

    // Per-step transfers: the full generated volume every executed
    // step, 0 at the final sample (no step follows it).
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![10_000, 10_000, 10_000, 10_000, 10_000, 10_000, 10_000, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        vec![5_000, 5_000, 5_000, 5_000, 5_000, 5_000, 5_000, 0]
    );
}

// ---------------------------------------------------------------------------
// Oracle 2: TDD half-duplex time-share conservation
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST — TDD: with both directions closed every step
/// and saturating generation, each executed step moves EXACTLY
/// `floor(rate * (step_s * share))` bits per direction (`downlink_share`
/// = the DECLARING edge's OWN fraction; the seconds are allocated
/// BEFORE the single `bits_per_step` floor), and the identity stays
/// exact.
#[test]
fn tdd_half_duplex_time_share_conservation_closed_form() {
    let n = 8;
    let closed = vec![true; n];
    let topology = pair_topology(4000.0, 3000.0, &closed, &closed);
    // Saturating generation: 100_000 / 20_000 bits per step against
    // shared-step capacities of 30_000 / 7_500 bits per step.
    let demands = pair_demands(10_000.0, 2_000.0);
    let duplexes = [
        Duplex::HalfDuplex {
            downlink_share: 0.75,
        },
        Duplex::HalfDuplex {
            downlink_share: 0.25,
        },
    ];
    // The lowered grid IS the closed form: floor(rate * (step * s)).
    let capacities =
        lower_capacities(&topology, STEP_S, &duplexes).expect("lowering should succeed");
    for i in 0..n - 1 {
        assert_eq!(
            capacities.bits[0][i],
            bits_per_step(4000.0, STEP_S * 0.75).expect("valid inputs"),
            "downlink capacity at step {i}"
        );
        assert_eq!(capacities.bits[0][i], 30_000, "downlink closed form");
        assert_eq!(
            capacities.bits[1][i],
            bits_per_step(3000.0, STEP_S * 0.25).expect("valid inputs"),
            "uplink capacity at step {i}"
        );
        assert_eq!(capacities.bits[1][i], 7_500, "uplink closed form");
    }

    let output = run_pipeline(&topology, &duplexes, &demands);
    // Saturated: every executed step moves exactly the allocated
    // capacity per direction.
    assert_eq!(
        output.edge_series[0].transferred_bits_step,
        vec![30_000, 30_000, 30_000, 30_000, 30_000, 30_000, 30_000, 0]
    );
    assert_eq!(
        output.edge_series[1].transferred_bits_step,
        vec![7_500, 7_500, 7_500, 7_500, 7_500, 7_500, 7_500, 0]
    );
    assert_eq!(delivered_to(&output, "gs-1"), 7 * 30_000);
    assert_eq!(delivered_to(&output, "sc-1"), 7 * 7_500);
    // Exact conservation under saturation: the undelivered remainder
    // is in transit at the origins, nothing dropped.
    assert_eq!(output.totals.generated_bits, 7 * (100_000 + 20_000));
    assert_eq!(output.totals.delivered_bits, 7 * 37_500);
    assert_eq!(
        output.totals.in_transit_end_bits,
        7 * (100_000 - 30_000) + 7 * (20_000 - 7_500)
    );
    assert_eq!(output.totals.dropped_bits, 0);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 3: exactly-one-closed gets the FULL step
// ---------------------------------------------------------------------------

/// When exactly one direction of a half-duplex pair is closed it gets
/// the FULL shared step; both-closed steps split it by the declaring
/// edge's own share — read through `lower_capacities` and conserved
/// exactly through the march.
#[test]
fn half_duplex_one_direction_closed_gets_full_step() {
    let down_closed = [true; 8];
    let up_closed = [true, true, true, true, false, false, false, false];
    let topology = pair_topology(4000.0, 3000.0, &down_closed, &up_closed);
    let duplexes = [
        Duplex::HalfDuplex {
            downlink_share: 0.5,
        },
        Duplex::HalfDuplex {
            downlink_share: 0.5,
        },
    ];
    let capacities =
        lower_capacities(&topology, STEP_S, &duplexes).expect("lowering should succeed");
    // Downlink: both closed on 0..=3 (half the step), alone on 4..=6
    // (the FULL step), final forced 0.
    assert_eq!(
        capacities.bits[0],
        vec![20_000, 20_000, 20_000, 20_000, 40_000, 40_000, 40_000, 0]
    );
    // Uplink: both closed on 0..=3 (half the step), own gate shut
    // after.
    assert_eq!(
        capacities.bits[1],
        vec![15_000, 15_000, 15_000, 15_000, 0, 0, 0, 0]
    );
    // Cross-check the FULL-step region against the single-home
    // allocation rule fed to the single rounding point.
    let (full_step_s, _) = allocated_transmit_time_s(duplexes[0], STEP_S, true, false);
    assert_eq!(full_step_s, STEP_S, "exactly-one-closed gets the full step");
    assert_eq!(
        capacities.bits[0][4],
        bits_per_step(4000.0, full_step_s).expect("valid inputs")
    );

    // Saturating downlink demand: the march delivers exactly the
    // region-by-region capacity sum, conserving exactly.
    let demands = pair_demands(10_000.0, 2_000.0);
    let output = run_pipeline(&topology, &duplexes, &demands);
    assert_eq!(delivered_to(&output, "gs-1"), 4 * 20_000 + 3 * 40_000);
    assert_eq!(delivered_to(&output, "sc-1"), 4 * 15_000);
    assert_exact_conservation(&output);
}

// ---------------------------------------------------------------------------
// Oracle 4: the FROZEN pairing rule (validate_duplexes)
// ---------------------------------------------------------------------------

fn expect_validation_error<T: std::fmt::Debug>(
    result: native_core::runtime::errors::LeibnizResult<T>,
    needles: &[&str],
) {
    let err = result.expect_err("input should be rejected").to_string();
    for needle in needles {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

/// The FROZEN pairing rule through the public seam: sums of exactly
/// 1.0 and strictly below 1.0 (guard time) pass; every malformed
/// pairing rejects naming `edges[index]`.
#[test]
fn validate_duplexes_pairing_rule_matrix() {
    let closed = [true; 4];
    let topology = pair_topology(4000.0, 3000.0, &closed, &closed);
    let half = |share: f64| Duplex::HalfDuplex {
        downlink_share: share,
    };

    // The deterministic pairing home (re-export wiring guard).
    assert_eq!(reverse_edge_index(&topology, 0), Some(1));
    assert_eq!(reverse_edge_index(&topology, 1), Some(0));
    assert_eq!(reverse_edge_index(&topology, 2), None);

    // Sum exactly 1.0 passes (no exact-equality trap); a sum strictly
    // below 1.0 models guard time; all-Fdd never needs a reverse.
    validate_duplexes(&topology, &[half(0.75), half(0.25)]).expect("sum of exactly 1.0");
    validate_duplexes(&topology, &[half(0.5), half(0.25)]).expect("guard time below 1.0");
    validate_duplexes(&topology, &[Duplex::Fdd, Duplex::Fdd]).expect("all-Fdd");

    // Sum above 1.0 rejects naming both edges and the shares.
    expect_validation_error(
        validate_duplexes(&topology, &[half(0.75), half(0.5)]),
        &["edges[0]", "edges[1]", "1.25", "at most 1.0"],
    );
    // Length mismatch.
    expect_validation_error(
        validate_duplexes(&topology, &[Duplex::Fdd]),
        &["duplexes length 1", "edge count 2"],
    );
    // Junk share.
    expect_validation_error(
        validate_duplexes(&topology, &[half(f64::NAN), half(0.25)]),
        &["edges[0]", "downlink_share"],
    );
    // Mixed Fdd/HalfDuplex pair.
    expect_validation_error(
        validate_duplexes(&topology, &[half(0.5), Duplex::Fdd]),
        &["edges[0]", "edges[1]", "Fdd"],
    );
    // Missing reverse edge.
    let one_way = NetworkTopology::new(
        vec![
            node_spec("sc-1", NodeKind::Spacecraft, &[("gs-1", finite(1_000, 0))]),
            node_spec("gs-1", NodeKind::GroundStation, &[("gs-1", infinite())]),
        ],
        vec![edge(
            "sc-1",
            "gs-1",
            LinkDirection::Downlink,
            4000.0,
            &closed,
        )],
    )
    .expect("one-way topology should build");
    expect_validation_error(
        validate_duplexes(&one_way, &[half(0.5)]),
        &["edges[0]", "no reverse edge"],
    );
    // Ambiguous parallel duplicate reverse edges.
    let duplicated = NetworkTopology::new(
        vec![
            node_spec("sc-1", NodeKind::Spacecraft, &[("gs-1", finite(1_000, 0))]),
            node_spec("gs-1", NodeKind::GroundStation, &[("gs-1", infinite())]),
        ],
        vec![
            edge("sc-1", "gs-1", LinkDirection::Downlink, 4000.0, &closed),
            edge("gs-1", "sc-1", LinkDirection::Uplink, 3000.0, &closed),
            edge("gs-1", "sc-1", LinkDirection::Uplink, 2000.0, &closed),
        ],
    )
    .expect("duplicated topology should build");
    expect_validation_error(
        validate_duplexes(&duplicated, &[half(0.5), half(0.25), half(0.25)]),
        &["edges[0]", "parallel reverse edges", "unambiguous"],
    );
}

// ---------------------------------------------------------------------------
// Oracle 5: N3 all-Fdd bit-identical regression
// ---------------------------------------------------------------------------

/// All-`Fdd` lowering is bit-identical to the hand-computed FROZEN N3
/// rule (the pre-N4 baseline): `bits_per_step(rate_bps[i], step_s)` on
/// closed non-final samples, else 0 — the N4 signature with neutral
/// flags changes NOTHING.
#[test]
fn all_fdd_lowering_bit_identical_to_n3_baseline() {
    let down_closed = [true, false, true, true, false, true];
    let up_closed = [true, true, true, false, true, true];
    // Rate 12.34 floors (123.4 -> 123 per step) — the baseline covers
    // the rounding path, not just integer products.
    let topology = pair_topology(4000.0, 12.34, &down_closed, &up_closed);
    let duplexes = vec![Duplex::Fdd; topology.edges.len()];
    let grid = lower_capacities(&topology, STEP_S, &duplexes).expect("lowering should succeed");

    // The hand-computed FROZEN N3 rule, edge by edge, sample by
    // sample.
    let n = topology.sample_count;
    for (e, channel) in topology.edges.iter().enumerate() {
        for i in 0..n {
            let expected = if i + 1 == n || !channel.closed[i] {
                0
            } else {
                bits_per_step(channel.rate_bps[i], STEP_S).expect("valid inputs")
            };
            assert_eq!(grid.bits[e][i], expected, "bits[{e}][{i}]");
        }
    }
    assert_eq!(grid.bits[0], vec![40_000, 0, 40_000, 40_000, 0, 0]);
    assert_eq!(grid.bits[1], vec![123, 123, 123, 0, 123, 0]);
}

// ---------------------------------------------------------------------------
// Oracle 6: bit-identical replay
// ---------------------------------------------------------------------------

/// REQUIRED determinism invariant: two independent runs of the full
/// duplex pipeline (validation -> lowering -> contact plan -> march)
/// compare equal with `==` on the full output.
#[test]
fn duplex_pipeline_bit_identical_replay() {
    let build = || {
        let down_closed = [true, true, false, true, true, true, false, true];
        let up_closed = [true, false, true, true, false, true, true, true];
        let topology = pair_topology(4000.0, 3000.0, &down_closed, &up_closed);
        let duplexes = [
            Duplex::HalfDuplex {
                downlink_share: 0.625,
            },
            Duplex::HalfDuplex {
                downlink_share: 0.25,
            },
        ];
        let demands = pair_demands(10_000.0, 2_000.0);
        let capacities =
            lower_capacities(&topology, STEP_S, &duplexes).expect("lowering should succeed");
        let output = run_pipeline(&topology, &duplexes, &demands);
        (capacities, output)
    };
    let (capacities_a, output_a) = build();
    let (capacities_b, output_b) = build();
    assert_eq!(
        capacities_a, capacities_b,
        "grid replay must be bit-identical"
    );
    assert_eq!(output_a, output_b, "march replay must be bit-identical");
    assert_exact_conservation(&output_a);
}
