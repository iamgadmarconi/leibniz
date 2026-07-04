//! N1 integer-bit 2-node flow-march public-API integration tests.
//!
//! OWNER: P1-network-flow-core. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N1 node/flow layer (`NodeId` / `NodeKind` /
//! `BufferCapacity` / `BufferSpec` / `NodeBuffers` /
//! `buffer_spec_from_recorder`, and the `TwoNodeFlowSim` march family).
//!
//! ORACLES (the P1 contract; FROZEN in `comms/network/flow.rs`):
//! - EXACT `==` integer-bit conservation per direction —
//!   `initial_source_fill + sum(generated) == sum(delivered) +
//!   source_fill_end + sum(dropped)` and `sum(delivered) ==
//!   destination_fill_end - initial_destination_fill` — on
//!   downlink-only, uplink-only, simultaneous FDD, and half-duplex
//!   (share 0.5 and asymmetric) runs;
//! - destination backpressure: the transfer stops exactly at the free
//!   space, bits wait at the source;
//! - drop-new overflow at a finite source buffer, applied AFTER the
//!   step's transfer;
//! - bit-identical replay: run twice, full struct equality with `==`.
//!
//! Expected values are closed forms in whole bits: every per-step
//! quantity passes through `bits_per_step` (THE single rounding point),
//! so the assertions are exact `==` — no float tolerance anywhere.

use std::collections::BTreeMap;

use native_core::{
    comms::{
        DataGenerationProfile, LinkDirection,
        network::{
            BufferCapacity, BufferSpec, DirectedChannel, DirectedFlowSeries, DirectedFlowSpec,
            Duplex, NodeBuffers, NodeId, NodeKind, TwoNodeFlowInput, TwoNodeFlowSim, bits_per_step,
            buffer_spec_from_recorder,
        },
    },
    mission::comms::RecorderSpec,
};

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("node id should build")
}

/// Hand-built directed channel: constant rate, explicit closure gate.
fn channel(direction: LinkDirection, rate_bps: f64, closed: Vec<bool>) -> DirectedChannel {
    let (from, to) = match direction {
        LinkDirection::Downlink => (node("sc-1"), node("gs-1")),
        LinkDirection::Uplink => (node("gs-1"), node("sc-1")),
        LinkDirection::Crosslink => (node("sc-1"), node("sc-2")),
    };
    DirectedChannel {
        from,
        to,
        direction,
        rate_bps: vec![rate_bps; closed.len()],
        closed,
    }
}

fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
        .expect("buffer spec should build")
}

fn infinite(initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits).expect("buffer spec should build")
}

/// MILESTONE KEY ORACLE: the EXACT `==` per-direction conservation
/// identity, checked at EVERY sample (state-at-sample: the cumulative
/// channels at sample `i` cover the steps strictly before it), plus the
/// end-of-run identities of the P1 contract.
fn assert_exact_conservation(series: &DirectedFlowSeries, direction: &str) {
    let n = series.source_fill_bits.len();
    assert!(n > 0, "{direction} series must be non-empty");
    for channel_len in [
        series.destination_fill_bits.len(),
        series.transferred_bits_step.len(),
        series.cumulative_generated_bits.len(),
        series.cumulative_delivered_bits.len(),
        series.cumulative_dropped_bits.len(),
    ] {
        assert_eq!(channel_len, n, "{direction} channel lengths");
    }
    let initial_source = series.source_fill_bits[0];
    let initial_destination = series.destination_fill_bits[0];
    for i in 0..n {
        assert_eq!(
            initial_source + series.cumulative_generated_bits[i],
            series.cumulative_delivered_bits[i]
                + series.source_fill_bits[i]
                + series.cumulative_dropped_bits[i],
            "{direction} source-side conservation at sample {i}"
        );
        assert_eq!(
            series.cumulative_delivered_bits[i],
            series.destination_fill_bits[i] - initial_destination,
            "{direction} destination-side conservation at sample {i}"
        );
    }
    // The transferred channel integrates to the delivered total; the
    // final entry is 0 (no step follows the final sample).
    assert_eq!(series.transferred_bits_step[n - 1], 0);
    assert_eq!(
        series.transferred_bits_step.iter().sum::<u64>(),
        series.cumulative_delivered_bits[n - 1],
        "{direction} transferred integrates to delivered"
    );
}

/// MILESTONE KEY TEST: downlink-only exact conservation with a closed
/// form — spacecraft recorder draining to an infinite ground sink,
/// overflow and starvation both exercised.
#[test]
fn downlink_only_exact_conservation() {
    // 750 bits generated per step against a 3000-bit recorder starting
    // at 2700: the recorder overflows before the window, starves inside
    // it (cap 5000/step), then refills after it.
    let n = 16;
    let mut closed = vec![false; n];
    closed[6..10].fill(true);
    let ch = channel(LinkDirection::Downlink, 5000.0, closed);
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 750.0 };
    let input = TwoNodeFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        downlink: Some(DirectedFlowSpec {
            channel: &ch,
            generation: &generation,
            source_buffer: finite(3000, 2700),
            destination_store: infinite(0),
        }),
        uplink: None,
    };
    let output = TwoNodeFlowSim::run(&input).expect("march should run");
    assert!(output.uplink.is_none(), "absent direction yields no series");
    let series = output.downlink.expect("downlink series present");

    // Overflow before the window: fill 2700 -> 3000 (450 dropped on the
    // first step), then 750 dropped per full step.
    assert_eq!(
        series.source_fill_bits[..7],
        [2700, 3000, 3000, 3000, 3000, 3000, 3000]
    );
    assert_eq!(series.cumulative_dropped_bits[6], 450 + 5 * 750);
    // Window step 6: transfer min(5000, 3000 + 750) = 3750 — starves the
    // recorder in one step; pass-through 750/step afterwards.
    assert_eq!(series.transferred_bits_step[6..10], [3750, 750, 750, 750]);
    assert_eq!(series.source_fill_bits[7], 0, "starved inside the window");
    // Dropping stopped the moment the window opened (drop-new AFTER the
    // step's transfer) and stayed off while the link drained.
    assert_eq!(
        series.cumulative_dropped_bits[10],
        series.cumulative_dropped_bits[6]
    );
    // After the window the recorder refills 750/step from empty, tops
    // out at step 13 (fill 3000 at sample 14), and overflows one more
    // 750-bit step at the very end.
    assert_eq!(series.source_fill_bits[n - 1], 3000, "refilled to full");
    assert_eq!(
        series.cumulative_dropped_bits[n - 1],
        series.cumulative_dropped_bits[6] + 750
    );
    assert_eq!(series.cumulative_delivered_bits[n - 1], 3750 + 3 * 750);
    assert_exact_conservation(&series, "downlink");
}

/// MILESTONE KEY TEST: uplink-only exact conservation — infinite ground
/// queue filling a finite spacecraft store; delivered equals the
/// bits_per_step closed form over the closed steps.
#[test]
fn uplink_only_exact_conservation() {
    let n = 10;
    let mut closed = vec![false; n];
    closed[2..7].fill(true);
    // A fractional rate exercises the single rounding point: 1536.5
    // bit/s over 2 s floors to 3073 bits per closed step.
    let rate_bps = 1536.5;
    let step_s = 2.0;
    let ch = channel(LinkDirection::Uplink, rate_bps, closed.clone());
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 4000.0 };
    let input = TwoNodeFlowInput {
        step_s,
        duplex: Duplex::Fdd,
        downlink: None,
        uplink: Some(DirectedFlowSpec {
            channel: &ch,
            generation: &generation,
            source_buffer: infinite(0),
            destination_store: finite(1_000_000, 0),
        }),
    };
    let output = TwoNodeFlowSim::run(&input).expect("march should run");
    assert!(output.downlink.is_none());
    let series = output.uplink.expect("uplink series present");

    let per_step = bits_per_step(rate_bps, step_s).expect("cap per step");
    assert_eq!(per_step, 3073, "floor(1536.5 * 2.0) whole bits");
    // Delivered == sum over closed steps of bits_per_step(rate, dt):
    // the ground queue holds plenty (8000 generated per step > cap).
    let closed_steps = closed[..n - 1].iter().filter(|&&c| c).count() as u64;
    assert_eq!(
        series.cumulative_delivered_bits[n - 1],
        closed_steps * per_step
    );
    // The store fill rises by exactly the delivered amount.
    assert_eq!(series.destination_fill_bits[n - 1], closed_steps * per_step);
    // The infinite ground queue never drops.
    assert_eq!(series.cumulative_dropped_bits[n - 1], 0);
    assert_exact_conservation(&series, "uplink");
}

/// MILESTONE KEY TEST: simultaneous FDD up+down — both per-direction
/// conservation identities exact, and the downlink series is
/// bit-identical to its downlink-only run (FDD independence).
#[test]
fn simultaneous_fdd_exact_conservation_and_independence() {
    let n = 40;
    let mut down_closed = vec![false; n];
    down_closed[10..25].fill(true);
    let mut up_closed = vec![false; n];
    up_closed[5..30].fill(true);
    let down_ch = channel(LinkDirection::Downlink, 8192.0, down_closed);
    let up_ch = channel(LinkDirection::Uplink, 2048.0, up_closed);
    let down_gen = DataGenerationProfile::ConstantRate { rate_bps: 1200.0 };
    let up_gen = DataGenerationProfile::DutyCycled {
        rate_bps: 3000.0,
        period_s: 20.0,
        duty_fraction: 0.5,
    };
    let downlink_spec = DirectedFlowSpec {
        channel: &down_ch,
        generation: &down_gen,
        source_buffer: finite(50_000, 4000),
        destination_store: infinite(0),
    };
    let uplink_spec = DirectedFlowSpec {
        channel: &up_ch,
        generation: &up_gen,
        source_buffer: infinite(0),
        destination_store: finite(200_000, 100),
    };

    let both = TwoNodeFlowSim::run(&TwoNodeFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        downlink: Some(downlink_spec.clone()),
        uplink: Some(uplink_spec),
    })
    .expect("FDD march should run");
    let down = both.downlink.expect("downlink series present");
    let up = both.uplink.expect("uplink series present");
    assert_exact_conservation(&down, "downlink");
    assert_exact_conservation(&up, "uplink");
    assert!(
        down.cumulative_delivered_bits[n - 1] > 0 && up.cumulative_delivered_bits[n - 1] > 0,
        "both directions must move data"
    );

    // FDD: each direction gets the full step independently — the
    // downlink series must not change when the uplink marches alongside.
    let alone = TwoNodeFlowSim::run(&TwoNodeFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        downlink: Some(downlink_spec),
        uplink: None,
    })
    .expect("downlink-only march should run");
    assert_eq!(
        alone.downlink.expect("downlink series present"),
        down,
        "FDD downlink must be independent of the uplink's presence"
    );
}

/// MILESTONE KEY TEST: half-duplex time-sharing — share 0.5 and an
/// asymmetric share, per-step caps exactly `bits_per_step(rate,
/// share * dt)` while both directions are closed, full dt when alone,
/// conservation exact throughout.
#[test]
fn half_duplex_time_share_exact_conservation() {
    // Both directions closed over the whole grid; abundant prefilled
    // sources so the transfer equals the allocated capacity exactly.
    let n = 7;
    let rate_bps = 4096.0;
    let step_s = 1.0;
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
    for (downlink_share, expect_down, expect_up) in [
        (0.5, 2048_u64, 2048_u64),
        (0.75, 3072, 1024),
        (0.125, 512, 3584),
    ] {
        let down_ch = channel(LinkDirection::Downlink, rate_bps, vec![true; n]);
        let up_ch = channel(LinkDirection::Uplink, rate_bps, vec![true; n]);
        let output = TwoNodeFlowSim::run(&TwoNodeFlowInput {
            step_s,
            duplex: Duplex::HalfDuplex { downlink_share },
            downlink: Some(DirectedFlowSpec {
                channel: &down_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
            uplink: Some(DirectedFlowSpec {
                channel: &up_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
        })
        .expect("half-duplex march should run");
        let down = output.downlink.expect("downlink series present");
        let up = output.uplink.expect("uplink series present");

        // Per-step caps match the frozen allocation rule exactly.
        assert_eq!(
            expect_down,
            bits_per_step(rate_bps, step_s * downlink_share).expect("down cap"),
            "share {downlink_share}: closed-form down cap"
        );
        for i in 0..n - 1 {
            assert_eq!(
                down.transferred_bits_step[i], expect_down,
                "share {downlink_share}: downlink step {i}"
            );
            assert_eq!(
                up.transferred_bits_step[i], expect_up,
                "share {downlink_share}: uplink step {i}"
            );
        }
        // The shared step is never oversubscribed: the two allocations
        // sum to exactly one full-step capacity.
        assert_eq!(expect_down + expect_up, 4096);
        assert_exact_conservation(&down, "downlink");
        assert_exact_conservation(&up, "uplink");
    }

    // One direction alone in its window gets the FULL step: downlink
    // closed on [0, 3), uplink on [3, 6), share 0.5 — no splitting
    // because the directions never overlap.
    let mut down_closed = vec![false; n];
    down_closed[0..3].fill(true);
    let mut up_closed = vec![false; n];
    up_closed[3..6].fill(true);
    let down_ch = channel(LinkDirection::Downlink, rate_bps, down_closed);
    let up_ch = channel(LinkDirection::Uplink, rate_bps, up_closed);
    let output = TwoNodeFlowSim::run(&TwoNodeFlowInput {
        step_s,
        duplex: Duplex::HalfDuplex {
            downlink_share: 0.5,
        },
        downlink: Some(DirectedFlowSpec {
            channel: &down_ch,
            generation: &generation,
            source_buffer: infinite(1_000_000),
            destination_store: infinite(0),
        }),
        uplink: Some(DirectedFlowSpec {
            channel: &up_ch,
            generation: &generation,
            source_buffer: infinite(1_000_000),
            destination_store: infinite(0),
        }),
    })
    .expect("half-duplex march should run");
    assert_eq!(
        output.downlink.expect("downlink").transferred_bits_step,
        vec![4096, 4096, 4096, 0, 0, 0, 0],
        "alone in its window the downlink takes the full step"
    );
    assert_eq!(
        output.uplink.expect("uplink").transferred_bits_step,
        vec![0, 0, 0, 4096, 4096, 4096, 0],
        "alone in its window the uplink takes the full step"
    );
}

/// Destination backpressure: the transfer stops EXACTLY at the free
/// space of the finite store; the undelivered bits wait at the source
/// (no drops — the source is infinite).
#[test]
fn destination_backpressure_bits_wait_at_source() {
    let n = 10;
    let ch = channel(LinkDirection::Uplink, 1000.0, vec![true; n]);
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
    let input = TwoNodeFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        downlink: None,
        uplink: Some(DirectedFlowSpec {
            channel: &ch,
            generation: &generation,
            source_buffer: infinite(20_000),
            destination_store: finite(4200, 1000),
        }),
    };
    let series = TwoNodeFlowSim::run(&input)
        .expect("march should run")
        .uplink
        .expect("uplink series present");
    // Free space 3200: 1000, 1000, 1000, then exactly the remaining 200,
    // then zero forever (a full store backpressures permanently).
    assert_eq!(
        series.transferred_bits_step,
        vec![1000, 1000, 1000, 200, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        series.destination_fill_bits[n - 1],
        4200,
        "store pinned full"
    );
    assert_eq!(
        series.source_fill_bits[n - 1],
        20_000 - 3200,
        "undelivered bits wait at the source"
    );
    assert_eq!(series.cumulative_dropped_bits[n - 1], 0);
    assert_exact_conservation(&series, "uplink");
}

/// Drop-new overflow at a finite source buffer, applied AFTER the
/// step's transfer: a full recorder drops exactly the generated bits
/// per no-drain step, and dropping stops the step the window opens.
#[test]
fn drop_new_overflow_at_finite_source() {
    let n = 8;
    let mut closed = vec![false; n];
    closed[4..].fill(true);
    let ch = channel(LinkDirection::Downlink, 2000.0, closed);
    let generation = DataGenerationProfile::ConstantRate { rate_bps: 600.0 };
    let input = TwoNodeFlowInput {
        step_s: 1.0,
        duplex: Duplex::Fdd,
        downlink: Some(DirectedFlowSpec {
            channel: &ch,
            generation: &generation,
            // Starts FULL: every no-drain step drops its 600 new bits.
            source_buffer: finite(5000, 5000),
            destination_store: infinite(0),
        }),
        uplink: None,
    };
    let series = TwoNodeFlowSim::run(&input)
        .expect("march should run")
        .downlink
        .expect("downlink series present");
    // Steps 0-3 (window open... closed[0..4] false): fill pinned at
    // capacity, 600 dropped per step.
    assert_eq!(
        series.cumulative_dropped_bits[..5],
        [0, 600, 1200, 1800, 2400]
    );
    assert_eq!(series.source_fill_bits[..5], [5000; 5]);
    // Window step 4: transfer 2000 happens BEFORE the drop-new clamp —
    // after = 5000 + 600 - 2000 = 3600 <= 5000, so NOTHING drops.
    assert_eq!(series.transferred_bits_step[4], 2000);
    assert_eq!(series.cumulative_dropped_bits[5], 2400, "dropping stopped");
    assert_eq!(series.source_fill_bits[5], 3600);
    assert_exact_conservation(&series, "downlink");
}

/// MILESTONE KEY TEST: bit-identical replay — run the identical input
/// twice and assert FULL struct equality with `==`.
#[test]
fn bit_identical_replay() {
    let n = 500;
    let mut down_closed = vec![false; n];
    down_closed[50..180].fill(true);
    down_closed[300..420].fill(true);
    let mut up_closed = vec![false; n];
    up_closed[100..250].fill(true);
    let down_ch = channel(LinkDirection::Downlink, 54_321.9, down_closed);
    let up_ch = channel(LinkDirection::Uplink, 9_876.5, up_closed);
    let down_gen = DataGenerationProfile::DutyCycled {
        rate_bps: 7_777.7,
        period_s: 93.0,
        duty_fraction: 0.66,
    };
    let up_gen = DataGenerationProfile::PiecewiseTimeline {
        steps: vec![(0.0, 1000.0), (120.0, 250.5), (400.0, 0.0)],
    };
    let input = TwoNodeFlowInput {
        step_s: 1.25,
        duplex: Duplex::HalfDuplex {
            downlink_share: 0.375,
        },
        downlink: Some(DirectedFlowSpec {
            channel: &down_ch,
            generation: &down_gen,
            source_buffer: finite(600_000, 12_345),
            destination_store: infinite(0),
        }),
        uplink: Some(DirectedFlowSpec {
            channel: &up_ch,
            generation: &up_gen,
            source_buffer: infinite(0),
            destination_store: finite(900_000, 777),
        }),
    };
    let first = TwoNodeFlowSim::run(&input).expect("march should run");
    let second = TwoNodeFlowSim::run(&input).expect("march should run");
    assert_eq!(first, second, "replay must be bit-identical");
    assert_exact_conservation(first.downlink.as_ref().expect("downlink"), "downlink");
    assert_exact_conservation(first.uplink.as_ref().expect("uplink"), "uplink");
}

/// Re-export wiring of the node layer: constructors validate, the
/// buffer state machine behaves (deposit drop-new / loud withdraw), and
/// the C6 recorder bridges exactly into the integer engine.
#[test]
fn node_layer_public_api() {
    let spacecraft = node("sc-1");
    assert_eq!(spacecraft.as_str(), "sc-1");
    assert!(NodeId::new("").is_err(), "empty node id must be rejected");
    assert_ne!(NodeKind::Spacecraft, NodeKind::GroundStation);

    let spec =
        BufferSpec::new(BufferCapacity::FiniteBits(8), 8).expect("full finite buffer should build");
    assert_eq!(spec.initial_fill_bits, 8);
    assert!(
        BufferSpec::new(BufferCapacity::FiniteBits(8), 9).is_err(),
        "initial fill above a finite capacity must be rejected"
    );
    BufferSpec::new(BufferCapacity::Infinite, u64::MAX)
        .expect("any fill is valid against an infinite capacity");

    // NodeBuffers keyed by final destination: drop-new deposit and loud
    // withdraw through the public API.
    let ground = node("gs-1");
    let mut buffers = NodeBuffers::from_specs(BTreeMap::from([(
        ground.clone(),
        BufferSpec::new(BufferCapacity::FiniteBits(100), 90).expect("spec should build"),
    )]))
    .expect("buffers should build");
    let outcome = buffers.deposit(&ground, 25);
    assert_eq!(outcome.accepted_bits, 10, "accepts exactly the free space");
    assert_eq!(outcome.dropped_bits, 15, "drop-new overflow visible");
    assert_eq!(buffers.available_bits(&ground), 100);
    assert_eq!(buffers.free_bits(&ground), Some(0));
    buffers.withdraw(&ground, 100).expect("withdraw the fill");
    assert!(
        buffers.withdraw(&ground, 1).is_err(),
        "underflowing withdraw must reject loudly"
    );

    // The recorder bridge converts whole-bit specs exactly and never
    // rounds fractional ones.
    let recorder = RecorderSpec::new(2_000_000.0, 1024.0).expect("recorder should build");
    let bridged = buffer_spec_from_recorder(&recorder).expect("whole-bit recorder converts");
    assert_eq!(bridged.capacity, BufferCapacity::FiniteBits(2_000_000));
    assert_eq!(bridged.initial_fill_bits, 1024);
    let fractional = RecorderSpec::new(12_345.678, 0.0).expect("recorder should build");
    let err = buffer_spec_from_recorder(&fractional)
        .expect_err("fractional capacity must be rejected")
        .to_string();
    for needle in ["capacity_bits", "whole number", "never rounded"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}
