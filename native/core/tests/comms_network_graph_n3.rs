//! N3 network topology + time-expanded lowering public-API integration
//! tests.
//!
//! OWNER: P1-network-graph. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N3 graph layer (`NetworkNodeSpec` /
//! `TrafficDemand` / `NetworkTopology` / `EdgeCapacityGrid` /
//! `Contact` / `contact_plan` / `lower_capacities` /
//! `generated_bits_for_step` / `MAX_NETWORK_NODES` /
//! `MAX_NETWORK_EDGES`).
//!
//! ORACLES (the P1 contract; FROZEN in `comms/network/graph.rs`):
//! - the validation matrix: EVERY topology/demand rule rejects via
//!   `LeibnizError::validation` naming the offending field — node
//!   count, distinct ids, buffer re-validation, edge count, endpoint
//!   registration, self-loops, the FROZEN direction-vs-kind
//!   consistency, series shape, the shared `MAX_DATA_FLOW_SAMPLES`
//!   cap, the ONE-grid equal-length rule, and the per-demand
//!   origin/destination/buffer/self-store rules;
//! - the capacity grid equals hand-computed `bits_per_step` values
//!   with exact `==` (`bits_per_step` is THE single rounding point;
//!   open samples are 0; index n - 1 is FORCED 0);
//! - contact-plan runs and volumes are closed-form (maximal runs of
//!   non-zero-capacity closed samples, checked volume sums, sorted by
//!   `(start_sample, edge_index)`);
//! - hop distances over the EVER-CLOSED edge set on a line and a
//!   diamond (BFS, `[from_index][to_index]`, `None` = unreachable);
//! - `generated_bits_for_step` is the ONE generation-volume home:
//!   its integers equal `bits_per_step` of the profile rate at grid
//!   time `step * step_s` (the PRODUCT);
//! - bit-identical deterministic replay (full `==`, no tolerance).

use std::collections::BTreeMap;

use native_core::{
    comms::{
        DataGenerationProfile, LinkDirection,
        network::{
            BufferCapacity, BufferSpec, Contact, DirectedChannel, Duplex, EdgeCapacityGrid,
            MAX_NETWORK_EDGES, MAX_NETWORK_NODES, NetworkNodeSpec, NetworkTopology, NodeId,
            NodeKind, TrafficDemand, bits_per_step, contact_plan, generated_bits_for_step,
            lower_capacities,
        },
    },
    runtime::errors::LeibnizResult,
};

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("test node id is non-empty")
}

/// One `Duplex::Fdd` flag per edge — the N3-neutral duplex slice (the
/// N4 `lower_capacities` signature with bit-identical N3 behavior).
fn all_fdd(topology: &NetworkTopology) -> Vec<Duplex> {
    vec![Duplex::Fdd; topology.edges.len()]
}

fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
        .expect("buffer spec should build")
}

fn infinite() -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec should build")
}

/// Node spec with per-destination buffers from `(dest, spec)` pairs.
fn node_spec(id: &str, kind: NodeKind, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    NetworkNodeSpec {
        id: node(id),
        kind,
        buffers: buffers
            .iter()
            .map(|(dest, spec)| (node(dest), *spec))
            .collect(),
    }
}

fn spacecraft(id: &str, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    node_spec(id, NodeKind::Spacecraft, buffers)
}

fn ground(id: &str, buffers: &[(&str, BufferSpec)]) -> NetworkNodeSpec {
    node_spec(id, NodeKind::GroundStation, buffers)
}

/// Hand-built directed channel: constant rate, explicit closure gate.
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

/// The multi-hop line fixture of the milestone oracles:
/// sc-a -crosslink-> sc-b -downlink-> gs-1 on a 6-sample grid.
fn line_topology() -> NetworkTopology {
    let closed = [true; 6];
    NetworkTopology::new(
        vec![
            spacecraft("sc-a", &[("gs-1", finite(1_000_000, 0))]),
            spacecraft("sc-b", &[("gs-1", finite(500_000, 0))]),
            ground("gs-1", &[("gs-1", infinite())]),
        ],
        vec![
            edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
            edge("sc-b", "gs-1", LinkDirection::Downlink, 2.0e6, &closed),
        ],
    )
    .expect("line topology should build")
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

// ---------------------------------------------------------------------
// Validation matrix — every rule rejects naming the field
// ---------------------------------------------------------------------

/// The FROZEN consts are re-exported with the contract values.
#[test]
fn frozen_consts_are_exported() {
    assert_eq!(MAX_NETWORK_NODES, 32);
    assert_eq!(MAX_NETWORK_EDGES, 128);
}

/// The topology validation matrix through the public API: each rule
/// rejects with the offending field (and index) named.
#[test]
fn topology_validation_matrix() {
    let closed = [true; 2];
    let pair = || vec![spacecraft("sc-a", &[]), ground("gs-1", &[])];
    let downlink = || edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed);

    // Node count: too few / too many.
    expect_validation_error(
        NetworkTopology::new(vec![spacecraft("sc-a", &[])], vec![downlink()]),
        &["nodes", "2..=32", "got 1"],
    );
    let mut crowd = vec![ground("gs-1", &[])];
    for i in 0..MAX_NETWORK_NODES {
        crowd.push(spacecraft(&format!("sc-{i}"), &[]));
    }
    expect_validation_error(
        NetworkTopology::new(crowd, vec![downlink()]),
        &["nodes", "2..=32", "got 33"],
    );

    // Distinct node ids.
    expect_validation_error(
        NetworkTopology::new(
            vec![
                spacecraft("sc-a", &[]),
                ground("gs-1", &[]),
                spacecraft("sc-a", &[]),
            ],
            vec![downlink()],
        ),
        &["nodes[2].id", "sc-a", "duplicates nodes[0].id"],
    );

    // Buffer specs re-validated (public fields — defense in depth).
    let bad_spec = BufferSpec {
        capacity: BufferCapacity::FiniteBits(5),
        initial_fill_bits: 6,
    };
    expect_validation_error(
        NetworkTopology::new(
            vec![
                NetworkNodeSpec {
                    id: node("sc-a"),
                    kind: NodeKind::Spacecraft,
                    buffers: BTreeMap::from([(node("gs-1"), bad_spec)]),
                },
                ground("gs-1", &[]),
            ],
            vec![downlink()],
        ),
        &["nodes[0]", "destination \"gs-1\"", "initial_fill_bits"],
    );

    // Edge count: zero / too many.
    expect_validation_error(
        NetworkTopology::new(pair(), vec![]),
        &["edges", "1..=128", "got 0"],
    );
    let flood: Vec<DirectedChannel> = (0..=MAX_NETWORK_EDGES).map(|_| downlink()).collect();
    expect_validation_error(
        NetworkTopology::new(pair(), flood),
        &["edges", "1..=128", "got 129"],
    );

    // Endpoints: unregistered from / to, self-loop.
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge(
                "sc-x",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        ),
        &["edges[0].from", "sc-x", "not a registered node id"],
    );
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge(
                "sc-a",
                "gs-x",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        ),
        &["edges[0].to", "gs-x", "not a registered node id"],
    );
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge(
                "sc-a",
                "sc-a",
                LinkDirection::Crosslink,
                1.0e6,
                &closed,
            )],
        ),
        &["edges[0]", "self-loops are not allowed"],
    );

    // FROZEN direction-vs-kind consistency (one wrong pairing per
    // direction; the exhaustive sweep lives in the unit tests).
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge("sc-a", "gs-1", LinkDirection::Uplink, 1.0e6, &closed)],
        ),
        &["edges[0]", "uplink", "GroundStation -> Spacecraft"],
    );
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge(
                "gs-1",
                "sc-a",
                LinkDirection::Downlink,
                1.0e6,
                &closed,
            )],
        ),
        &["edges[0]", "downlink", "Spacecraft -> GroundStation"],
    );
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge(
                "sc-a",
                "gs-1",
                LinkDirection::Crosslink,
                1.0e6,
                &closed,
            )],
        ),
        &["edges[0]", "crosslink", "Spacecraft -> Spacecraft"],
    );

    // Series shape: empty series (validate_shape) and the ONE-grid
    // equal-length rule.
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &[])],
        ),
        &["edges[0]", "rate_bps", "non-zero"],
    );
    expect_validation_error(
        NetworkTopology::new(
            pair(),
            vec![
                edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &[true; 4]),
                edge("gs-1", "sc-a", LinkDirection::Uplink, 1.0e6, &[true; 5]),
            ],
        ),
        &["edges[1]", "length 5", "shared series length 4"],
    );
}

/// The demand validation matrix through the public API.
#[test]
fn demand_validation_matrix() {
    let topology = line_topology();
    let demand = |origin: &str, destination: &str| TrafficDemand {
        origin: node(origin),
        destination: node(destination),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 100.0 },
    };
    topology
        .validate_demands(&[demand("sc-a", "gs-1")])
        .expect("well-formed demand should pass");
    expect_validation_error(
        topology.validate_demands(&[demand("sc-a", "sc-a")]),
        &["demands[0]", "origin and destination"],
    );
    expect_validation_error(
        topology.validate_demands(&[demand("sc-x", "gs-1")]),
        &["demands[0].origin", "sc-x", "not a registered node id"],
    );
    expect_validation_error(
        topology.validate_demands(&[demand("sc-a", "gs-x")]),
        &["demands[0].destination", "gs-x", "not a registered node id"],
    );
    // sc-a buffers gs-1 only: no buffer for a demand addressed to sc-b.
    expect_validation_error(
        topology.validate_demands(&[demand("sc-a", "sc-b")]),
        &["demands[0].origin", "sc-a", "no buffer for"],
    );
}

// ---------------------------------------------------------------------
// Capacity grid — exact == against the single rounding point
// ---------------------------------------------------------------------

/// The lowered grid equals hand-computed `bits_per_step` values with
/// exact `==`: closed samples floor `rate * dt`, open samples are 0,
/// and index n - 1 is FORCED 0 (no step follows the final sample).
#[test]
fn capacity_grid_matches_hand_computed_bits() {
    let step_s = 10.0;
    let closed = [true, false, true, true, false, true];
    let topology = NetworkTopology::new(
        vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
        vec![
            edge("sc-a", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
            // Fractional per-step product: 12.34 * 10 = 123.4 -> 123.
            edge("gs-1", "sc-a", LinkDirection::Uplink, 12.34, &[true; 6]),
        ],
    )
    .expect("topology should build");
    let grid =
        lower_capacities(&topology, step_s, &all_fdd(&topology)).expect("lowering should succeed");

    assert_eq!(
        grid.bits[0],
        vec![10_000_000, 0, 10_000_000, 10_000_000, 0, 0],
        "closed samples carry bits_per_step, open samples 0, final forced 0"
    );
    assert_eq!(grid.bits[1], vec![123, 123, 123, 123, 123, 0]);
    // Cross-check against THE single rounding point itself.
    assert_eq!(
        grid.bits[0][0],
        bits_per_step(1.0e6, step_s).expect("valid inputs")
    );
    assert_eq!(
        grid.bits[1][0],
        bits_per_step(12.34, step_s).expect("valid inputs")
    );
    // And the bad-step rejection names the field.
    expect_validation_error(
        lower_capacities(&topology, 0.0, &all_fdd(&topology)),
        &["lower_capacities", "step_s", "> 0"],
    );
}

// ---------------------------------------------------------------------
// Contact plan — closed-form runs, volumes, and order
// ---------------------------------------------------------------------

/// Contact runs and volumes are closed-form: gaps split runs, the
/// forced final zero trims a trailing run, volumes are exact per-step
/// sums, and the plan sorts by `(start_sample, edge_index)`.
#[test]
fn contact_plan_runs_volumes_and_order() {
    let step_s = 10.0;
    let topology = NetworkTopology::new(
        vec![spacecraft("sc-a", &[]), ground("gs-1", &[])],
        vec![
            // Edge 0: runs {1..=2} and {4..=6} (sample 7 forced 0).
            edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                1.0e6,
                &[false, true, true, false, true, true, true, true],
            ),
            // Edge 1: run {0..=1} — starts FIRST, so it sorts first
            // despite the higher edge index of its contact peer.
            edge(
                "sc-a",
                "gs-1",
                LinkDirection::Downlink,
                2.0e6,
                &[true, true, false, false, false, false, false, false],
            ),
        ],
    )
    .expect("topology should build");
    let grid =
        lower_capacities(&topology, step_s, &all_fdd(&topology)).expect("lowering should succeed");
    let contacts = contact_plan(&topology, &grid).expect("plan should build");

    assert_eq!(
        contacts,
        vec![
            Contact {
                edge_index: 1,
                start_sample: 0,
                end_sample: 1,
                volume_bits: 40_000_000,
            },
            Contact {
                edge_index: 0,
                start_sample: 1,
                end_sample: 2,
                volume_bits: 20_000_000,
            },
            Contact {
                edge_index: 0,
                start_sample: 4,
                end_sample: 6,
                volume_bits: 30_000_000,
            },
        ]
    );
    // The plan re-checks the grid against the topology (public fields).
    expect_validation_error(
        contact_plan(
            &topology,
            &EdgeCapacityGrid {
                bits: vec![vec![0; 8]],
            },
        ),
        &["contact_plan", "1 edges", "topology has 2"],
    );
}

// ---------------------------------------------------------------------
// Hop distances — the greedy policy's static table
// ---------------------------------------------------------------------

/// Line sc-a -> sc-b -> gs-1: distances follow the directed
/// reachability; nothing flows against the arrows (the ever-ACTIVE
/// table over the lowered grid — the greedy policy's production path).
#[test]
fn active_hop_distances_line() {
    let topology = line_topology();
    let grid =
        lower_capacities(&topology, 10.0, &all_fdd(&topology)).expect("lowering should succeed");
    assert_eq!(
        topology
            .active_hop_distances(&grid)
            .expect("grid-shaped inputs"),
        vec![
            vec![Some(0), Some(1), Some(2)],
            vec![None, Some(0), Some(1)],
            vec![None, None, Some(0)],
        ]
    );
    assert_eq!(topology.node_index(&node("sc-b")), Some(1));
    assert_eq!(topology.node_index(&node("sc-x")), None);
}

/// Diamond sc-a -> {sc-b, sc-c} -> gs-1 with one never-closed arm: the
/// EVER-ACTIVE rule drops the dead arm from the table (a never-closed
/// edge lowers to zero capacity everywhere).
#[test]
fn active_hop_distances_diamond_with_never_closed_arm() {
    let closed = [true; 4];
    let topology = NetworkTopology::new(
        vec![
            spacecraft("sc-a", &[]),
            spacecraft("sc-b", &[]),
            spacecraft("sc-c", &[]),
            ground("gs-1", &[]),
        ],
        vec![
            edge("sc-a", "sc-b", LinkDirection::Crosslink, 1.0e6, &closed),
            edge("sc-a", "sc-c", LinkDirection::Crosslink, 1.0e6, &closed),
            edge("sc-b", "gs-1", LinkDirection::Downlink, 1.0e6, &closed),
            // Never closed: sc-c is a dead end in the ever-closed set.
            edge("sc-c", "gs-1", LinkDirection::Downlink, 1.0e6, &[false; 4]),
        ],
    )
    .expect("diamond should build");
    let grid =
        lower_capacities(&topology, 10.0, &all_fdd(&topology)).expect("lowering should succeed");
    assert_eq!(
        topology
            .active_hop_distances(&grid)
            .expect("grid-shaped inputs"),
        vec![
            vec![Some(0), Some(1), Some(1), Some(2)],
            vec![None, Some(0), None, Some(1)],
            vec![None, None, Some(0), None],
            vec![None, None, None, Some(0)],
        ]
    );
}

// ---------------------------------------------------------------------
// Generation — the ONE shared volume home
// ---------------------------------------------------------------------

/// `generated_bits_for_step` equals `bits_per_step` of the profile rate
/// at grid time `step * step_s` (the PRODUCT) — the integers the march
/// and the max-flow source arcs both see.
#[test]
fn generation_volume_home_matches_bits_per_step() {
    let step_s = 10.0;
    let demand = TrafficDemand {
        origin: node("sc-a"),
        destination: node("gs-1"),
        generation: DataGenerationProfile::DutyCycled {
            rate_bps: 2048.0,
            period_s: 100.0,
            duty_fraction: 0.25,
        },
    };
    for step in 0..12 {
        let expected = bits_per_step(demand.generation.rate_bps(step as f64 * step_s), step_s)
            .expect("valid inputs");
        assert_eq!(
            generated_bits_for_step(&demand, step, step_s).expect("valid inputs"),
            expected,
            "step {step}"
        );
    }
    // The closed form: ON steps (t mod 100 < 25) yield 20_480 bits,
    // OFF steps 0.
    assert_eq!(
        generated_bits_for_step(&demand, 2, step_s).expect("valid inputs"),
        20_480
    );
    assert_eq!(
        generated_bits_for_step(&demand, 3, step_s).expect("valid inputs"),
        0
    );
    // Junk rejects loudly at the single rounding point.
    let junk = TrafficDemand {
        origin: node("sc-a"),
        destination: node("gs-1"),
        generation: DataGenerationProfile::ConstantRate { rate_bps: f64::NAN },
    };
    expect_validation_error(
        generated_bits_for_step(&junk, 0, step_s),
        &["bits_per_step", "rate_bps"],
    );
}

// ---------------------------------------------------------------------
// Deterministic replay — the REQUIRED invariant
// ---------------------------------------------------------------------

/// Bit-identical replay: two independent builds of every P1 artifact
/// (topology, capacity grid, contact plan, hop distances, generation
/// volumes) compare equal with `==` — no tolerance anywhere.
#[test]
fn deterministic_replay() {
    let build = || {
        let topology = line_topology();
        let grid = lower_capacities(&topology, 10.0, &all_fdd(&topology))
            .expect("lowering should succeed");
        let contacts = contact_plan(&topology, &grid).expect("plan should build");
        let distances = topology
            .active_hop_distances(&grid)
            .expect("grid-shaped inputs");
        let demand = TrafficDemand {
            origin: node("sc-a"),
            destination: node("gs-1"),
            generation: DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(0.0, 512.0), (30.0, 0.0), (40.0, 1024.0)],
            },
        };
        let generated: Vec<u64> = (0..topology.sample_count)
            .map(|step| generated_bits_for_step(&demand, step, 10.0).expect("valid inputs"))
            .collect();
        (topology, grid, contacts, distances, generated)
    };
    assert_eq!(build(), build(), "replay must be bit-identical");
}
