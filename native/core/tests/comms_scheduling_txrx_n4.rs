//! N4 generalized (Tx node x Rx antenna) contact-scheduling public-API
//! integration tests.
//!
//! OWNER: P3-txrx-scheduler. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N4 `comms/scheduling/txrx.rs` core
//! (`GreedyTxRxScheduler`, `TxRxOpportunity`, `RxAntennaCapacity`, the
//! schedule/rejection types) and its composition with the landed C8
//! surface (the `GreedyPriorityScheduler` thin wrapper and the
//! `GroundTerminalSpec` capacity fields).
//!
//! FROZEN N4 conventions under test (the C8 invariants generalized to
//! any transmitting node against any receiving node's antenna pool —
//! ground downlink contention AND inter-satellite-link antenna
//! contention through ONE core):
//! - DETERMINISTIC TOTAL-ORDER GREEDY with NO PREEMPTION: opportunities
//!   process in the frozen comparator chain (priority DESCENDING via
//!   `f64::total_cmp`, start ascending, tx id, rx id, end, mean rate,
//!   peak rate — EVERY field compared, the permutation-stability
//!   guarantee).
//! - Per-Rx-NODE antenna occupancy: `antenna_count` simultaneous
//!   contacts with setup/teardown busy gaps
//!   (`busy = [start - setup_s, end + teardown_s]`); two busy intervals
//!   conflict iff `s1 < e2 && s2 < e1` — TOUCHING endpoints allowed;
//!   deterministic first-free antenna assignment (indices ascending).
//! - Per-Tx-NODE exclusivity (v1: one transmit chain per Tx node): the
//!   placed contact intervals of one Tx node never overlap across
//!   receivers/antennas (touching allowed; no Tx-side gaps).
//! - FROZEN v1 RESOURCE MODEL: a node's Tx chain and its Rx antenna
//!   pool are SEPARATE resources — a spacecraft may receive on one of
//!   its ISL antennas while its own Tx chain transmits elsewhere.
//! - Optional TRIMMING with the `min_contact_s` floor — `TrimBelowFloor`
//!   when only positive-but-below-floor candidates exist, `TxNodeBusy`
//!   when free Rx capacity was erased by the Tx node's own commitments,
//!   else `NoFreeAntenna`.
//! - The C8 `GreedyPriorityScheduler` is a BIT-IDENTICAL thin wrapper
//!   over the txrx core (`spacecraft_id -> tx_id`,
//!   `station_id -> rx_id`, `SpacecraftBusy <-> TxNodeBusy`) — asserted
//!   here with an explicit wrapper==core equivalence sweep.
//! - Time is TDB `et` seconds past J2000; rates are bit/s; no RNG
//!   anywhere in the production scheduling code — bit-identical replay
//!   is a test invariant (the seeded `SeededRng` below drives TEST-SIDE
//!   case generation only). Dyadic epochs everywhere, zero float
//!   tolerance.

use native_core::{
    analysis::coverage::GroundStationSpec,
    comms::{
        ContactOpportunity, ContactScheduler, GreedyPriorityScheduler, GreedyTxRxScheduler,
        GroundTerminalSpec, RejectionReason, RxAntennaCapacity, Schedule, StationCapacity,
        TxRxOpportunity, TxRxRejectionReason, TxRxSchedule,
    },
    math::rng::SeededRng,
};

/// Master seed / substream name for the seeded sweeps (the frozen
/// substream idiom from `math/rng.rs`).
const MASTER_SEED: u64 = 0x144C8;
const SUBSTREAM: &str = "comms.tests.scheduling.txrx.n4";

fn txrx_opportunity(
    tx_id: &str,
    rx_id: &str,
    start_et_s: f64,
    end_et_s: f64,
    rate_bps: f64,
    priority: f64,
) -> TxRxOpportunity {
    TxRxOpportunity {
        tx_id: tx_id.to_string(),
        rx_id: rx_id.to_string(),
        start_et_s,
        end_et_s,
        mean_rate_bps: rate_bps,
        peak_rate_bps: rate_bps,
        priority,
        source_index: 0,
    }
}

fn rx_capacity(
    rx_id: &str,
    antenna_count: usize,
    setup_s: f64,
    teardown_s: f64,
) -> RxAntennaCapacity {
    RxAntennaCapacity {
        rx_id: rx_id.to_string(),
        antenna_count,
        setup_s,
        teardown_s,
    }
}

/// FROZEN strict-overlap rule (test-side restatement of the single-home
/// predicate): busy intervals conflict iff `s1 < e2 && s2 < e1`;
/// touching endpoints do NOT conflict.
fn busy_conflict(a: (f64, f64), b: (f64, f64)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// Assert the two frozen no-overlap invariants plus the exact
/// contacts+rejected partition on a schedule.
fn assert_no_overlap_invariants(
    schedule: &TxRxSchedule,
    opportunities: &[TxRxOpportunity],
    receivers: &[RxAntennaCapacity],
) {
    assert_eq!(
        schedule.contacts.len() + schedule.rejected.len(),
        opportunities.len(),
        "each opportunity must land in exactly one output list"
    );
    for contact in &schedule.contacts {
        let capacity = receivers
            .iter()
            .find(|candidate| candidate.rx_id == contact.rx_id)
            .expect("contact receiver must exist");
        assert!(contact.antenna_index < capacity.antenna_count);
        assert_eq!(
            contact.busy_start_et_s.to_bits(),
            (contact.start_et_s - capacity.setup_s).to_bits()
        );
        assert_eq!(
            contact.busy_end_et_s.to_bits(),
            (contact.end_et_s + capacity.teardown_s).to_bits()
        );
    }
    for (index_a, contact_a) in schedule.contacts.iter().enumerate() {
        for contact_b in schedule.contacts.iter().skip(index_a + 1) {
            // Per Rx-node antenna: busy intervals never conflict.
            if contact_a.rx_id == contact_b.rx_id
                && contact_a.antenna_index == contact_b.antenna_index
            {
                assert!(
                    !busy_conflict(
                        (contact_a.busy_start_et_s, contact_a.busy_end_et_s),
                        (contact_b.busy_start_et_s, contact_b.busy_end_et_s),
                    ),
                    "busy intervals on one antenna must not conflict: '{}' \
                     [{}, {}] vs [{}, {}]",
                    contact_a.rx_id,
                    contact_a.busy_start_et_s,
                    contact_a.busy_end_et_s,
                    contact_b.busy_start_et_s,
                    contact_b.busy_end_et_s,
                );
            }
            // Per Tx node: contact intervals never conflict across ALL
            // receivers and antennas.
            if contact_a.tx_id == contact_b.tx_id {
                assert!(
                    !busy_conflict(
                        (contact_a.start_et_s, contact_a.end_et_s),
                        (contact_b.start_et_s, contact_b.end_et_s),
                    ),
                    "contact intervals of one Tx node must not conflict: '{}' \
                     [{}, {}] vs [{}, {}]",
                    contact_a.tx_id,
                    contact_a.start_et_s,
                    contact_a.end_et_s,
                    contact_b.start_et_s,
                    contact_b.end_et_s,
                );
            }
        }
    }
}

/// MILESTONE KEY TEST: the Tx->Rx no-overlap invariant on a MIXED net —
/// two spacecraft with an ISL (sat-b receives on its own single-antenna
/// pool) plus ground contention over one two-antenna station, uplink
/// included. Every placed pair satisfies both frozen no-overlap rules;
/// the v1 resource model lets sat-b receive the ISL while its own Tx
/// chain downlinks.
#[test]
fn mixed_net_no_overlap_invariant() {
    let receivers = [
        rx_capacity("gs-1", 2, 30.0, 30.0),
        rx_capacity("sat-b", 1, 0.0, 0.0),
        rx_capacity("sat-a", 1, 0.0, 0.0),
    ];
    let opportunities = [
        // Ground contention: both spacecraft downlink to gs-1 at
        // overlapping times (two antennas -> both place).
        txrx_opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 4.0),
        txrx_opportunity("sat-b", "gs-1", 1200.0, 1800.0, 4.0e6, 3.5),
        // ISL into sat-b's antenna pool WHILE sat-b's own Tx chain
        // downlinks (the v1 separate-resource model) — but sat-a's Tx
        // chain is busy on gs-1 until 1600, so this ISL window starting
        // inside sat-a's downlink is rejected TxNodeBusy.
        txrx_opportunity("sat-a", "sat-b", 1400.0, 1700.0, 2.0e6, 3.0),
        // A later ISL window touching sat-a's downlink end places.
        txrx_opportunity("sat-a", "sat-b", 1600.0, 1900.0, 2.0e6, 2.5),
        // Reverse ISL into sat-a's pool, clear of sat-b's downlink.
        txrx_opportunity("sat-b", "sat-a", 1800.0, 2100.0, 2.0e6, 2.0),
        // Second uplink-style contender for sat-b's single ISL antenna,
        // overlapping the placed [1600, 1900] ISL: rejected.
        txrx_opportunity("gs-1", "sat-b", 1700.0, 2000.0, 1.0e6, 1.0),
    ];

    let schedule = GreedyTxRxScheduler::new()
        .schedule(&opportunities, &receivers)
        .expect("mixed net must schedule");
    assert_no_overlap_invariants(&schedule, &opportunities, &receivers);

    // The exact greedy outcome (dyadic epochs, zero tolerance).
    assert_eq!(schedule.contacts.len(), 4);
    let placed: Vec<(&str, &str, usize)> = schedule
        .contacts
        .iter()
        .map(|contact| {
            (
                contact.tx_id.as_str(),
                contact.rx_id.as_str(),
                contact.antenna_index,
            )
        })
        .collect();
    assert_eq!(
        placed,
        [
            ("sat-a", "gs-1", 0),
            ("sat-b", "gs-1", 1),
            ("sat-a", "sat-b", 0),
            ("sat-b", "sat-a", 0),
        ]
    );
    // sat-b downlinks [1200, 1800] while RECEIVING the ISL [1600, 1900]
    // on its own antenna — Tx chain and Rx pool are separate resources.
    assert_eq!(
        schedule.contacts[1].start_et_s.to_bits(),
        1200.0f64.to_bits()
    );
    assert_eq!(schedule.contacts[1].end_et_s.to_bits(), 1800.0f64.to_bits());
    assert_eq!(
        schedule.contacts[2].start_et_s.to_bits(),
        1600.0f64.to_bits()
    );
    assert_eq!(schedule.contacts[2].end_et_s.to_bits(), 1900.0f64.to_bits());

    assert_eq!(schedule.rejected.len(), 2);
    // The [1400, 1700] ISL lost to sat-a's own downlink commitment.
    assert_eq!(
        schedule.rejected[0].opportunity.start_et_s.to_bits(),
        1400.0f64.to_bits()
    );
    assert_eq!(schedule.rejected[0].reason, TxRxRejectionReason::TxNodeBusy);
    // The ground uplink lost sat-b's single ISL antenna.
    assert_eq!(schedule.rejected[1].opportunity.tx_id, "gs-1");
    assert_eq!(
        schedule.rejected[1].reason,
        TxRxRejectionReason::NoFreeAntenna
    );
}

/// MILESTONE KEY TEST: ISL antenna contention — two Tx spacecraft
/// against ONE Rx spacecraft antenna with overlapping windows; the
/// lower-priority opportunity is rejected `NoFreeAntenna` (stable
/// transport spelling asserted).
#[test]
fn isl_antenna_contention_rejects_lower_priority() {
    let receivers = [rx_capacity("relay-sat", 1, 60.0, 60.0)];
    let opportunities = [
        txrx_opportunity("sat-b", "relay-sat", 1200.0, 1800.0, 4.0e6, 1.0),
        txrx_opportunity("sat-a", "relay-sat", 1000.0, 1600.0, 8.0e6, 2.0),
    ];

    let schedule = GreedyTxRxScheduler::new()
        .schedule(&opportunities, &receivers)
        .expect("ISL contention must schedule");
    assert_no_overlap_invariants(&schedule, &opportunities, &receivers);
    assert_eq!(schedule.contacts.len(), 1);
    let placed = &schedule.contacts[0];
    assert_eq!(placed.tx_id, "sat-a");
    assert_eq!(placed.rx_id, "relay-sat");
    assert_eq!(placed.antenna_index, 0);
    assert!(!placed.trimmed);
    assert_eq!(placed.busy_start_et_s.to_bits(), 940.0f64.to_bits());
    assert_eq!(placed.busy_end_et_s.to_bits(), 1660.0f64.to_bits());
    assert_eq!(
        placed.scheduled_volume_bits.to_bits(),
        (8.0e6f64 * 600.0).to_bits()
    );

    assert_eq!(schedule.rejected.len(), 1);
    let lost = &schedule.rejected[0];
    assert_eq!(lost.opportunity.tx_id, "sat-b");
    assert_eq!(lost.reason, TxRxRejectionReason::NoFreeAntenna);
    assert_eq!(lost.reason.as_str(), "no_free_antenna");
}

/// MILESTONE KEY TEST: Tx-node exclusivity across a ground downlink and
/// an ISL from the SAME node — sat-b has a free ISL antenna, but sat-a's
/// single transmit chain is committed to the ground station over the
/// overlap (`TxNodeBusy`, stable spelling asserted); a touching ISL
/// window places.
#[test]
fn tx_node_busy_across_ground_downlink_and_isl() {
    let receivers = [
        rx_capacity("gs-1", 1, 0.0, 0.0),
        rx_capacity("sat-b", 1, 0.0, 0.0),
    ];
    let opportunities = [
        txrx_opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
        txrx_opportunity("sat-a", "sat-b", 1200.0, 1800.0, 4.0e6, 1.0),
    ];

    let schedule = GreedyTxRxScheduler::new()
        .schedule(&opportunities, &receivers)
        .expect("tx exclusivity case must schedule");
    assert_no_overlap_invariants(&schedule, &opportunities, &receivers);
    assert_eq!(schedule.contacts.len(), 1);
    assert_eq!(schedule.contacts[0].rx_id, "gs-1");
    assert_eq!(schedule.rejected.len(), 1);
    assert_eq!(schedule.rejected[0].opportunity.rx_id, "sat-b");
    assert_eq!(schedule.rejected[0].reason, TxRxRejectionReason::TxNodeBusy);
    assert_eq!(schedule.rejected[0].reason.as_str(), "tx_node_busy");

    // A touching ISL window is allowed (retarget at the shared instant).
    let touching = [
        txrx_opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
        txrx_opportunity("sat-a", "sat-b", 1600.0, 1900.0, 4.0e6, 1.0),
    ];
    let schedule = GreedyTxRxScheduler::new()
        .schedule(&touching, &receivers)
        .expect("touching windows must schedule");
    assert_eq!(schedule.contacts.len(), 2);
    assert_eq!(schedule.rejected.len(), 0);
}

/// MILESTONE KEY TEST: the trimming floor on the generalized core — a
/// blocked ISL opportunity trims to the exact free gap with a
/// permissive floor (busy arithmetic and volume asserted bit-exactly),
/// and rejects `TrimBelowFloor` with a strict one; trimming around the
/// Tx node's OWN commitment works the same way.
#[test]
fn trimming_floor_on_generalized_core() {
    // (a) Antenna-side trim: one Rx antenna with setup/teardown 60 s.
    let receivers = [rx_capacity("relay-sat", 1, 60.0, 60.0)];
    let opportunities = [
        txrx_opportunity("sat-b", "relay-sat", 1200.0, 1800.0, 4.0e6, 1.0),
        txrx_opportunity("sat-a", "relay-sat", 1000.0, 1600.0, 8.0e6, 2.0),
    ];
    let scheduler = GreedyTxRxScheduler::with_trimming(60.0).expect("floor 60");
    assert_eq!(scheduler.trim_min_contact_s(), Some(60.0));
    assert_eq!(scheduler.strategy_id(), "greedy-txrx-v1");
    let schedule = scheduler
        .schedule(&opportunities, &receivers)
        .expect("schedule with trimming floor 60");
    assert_no_overlap_invariants(&schedule, &opportunities, &receivers);
    assert_eq!(schedule.rejected.len(), 0);
    assert_eq!(schedule.contacts.len(), 2);
    let trimmed = &schedule.contacts[1];
    assert_eq!(trimmed.tx_id, "sat-b");
    assert!(trimmed.trimmed);
    // cs = (1660 busy end) + 60 setup = 1720; window end 1800.
    assert_eq!(trimmed.start_et_s.to_bits(), 1720.0f64.to_bits());
    assert_eq!(trimmed.end_et_s.to_bits(), 1800.0f64.to_bits());
    assert_eq!(trimmed.busy_start_et_s.to_bits(), 1660.0f64.to_bits());
    assert_eq!(trimmed.busy_end_et_s.to_bits(), 1860.0f64.to_bits());
    assert_eq!(
        trimmed.scheduled_volume_bits.to_bits(),
        (4.0e6f64 * 80.0).to_bits()
    );

    // The 80 s candidate is positive but below a 120 s floor.
    let strict = GreedyTxRxScheduler::with_trimming(120.0).expect("floor 120");
    let schedule = strict
        .schedule(&opportunities, &receivers)
        .expect("schedule with trimming floor 120");
    assert_eq!(schedule.contacts.len(), 1);
    assert_eq!(schedule.rejected.len(), 1);
    assert_eq!(
        schedule.rejected[0].reason,
        TxRxRejectionReason::TrimBelowFloor
    );
    assert_eq!(schedule.rejected[0].reason.as_str(), "trim_below_floor");

    // (b) Tx-side trim: the same node's ISL trims to AFTER its ground
    // downlink commitment (touching), across two receivers.
    let receivers = [
        rx_capacity("gs-1", 1, 0.0, 0.0),
        rx_capacity("sat-b", 1, 0.0, 0.0),
    ];
    let opportunities = [
        txrx_opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
        txrx_opportunity("sat-a", "sat-b", 1200.0, 1800.0, 4.0e6, 1.0),
    ];
    let scheduler = GreedyTxRxScheduler::with_trimming(100.0).expect("floor 100");
    let schedule = scheduler
        .schedule(&opportunities, &receivers)
        .expect("schedule with tx-side trimming");
    assert_no_overlap_invariants(&schedule, &opportunities, &receivers);
    assert_eq!(schedule.rejected.len(), 0);
    assert_eq!(schedule.contacts.len(), 2);
    let second = &schedule.contacts[1];
    assert_eq!(second.rx_id, "sat-b");
    assert!(second.trimmed);
    assert_eq!(second.start_et_s.to_bits(), 1600.0f64.to_bits());
    assert_eq!(second.end_et_s.to_bits(), 1800.0f64.to_bits());

    // Invalid floors are rejected loudly.
    for bad_floor in [0.0, -5.0, f64::NAN, f64::INFINITY] {
        let err =
            GreedyTxRxScheduler::with_trimming(bad_floor).expect_err("invalid trimming floor");
        assert!(err.to_string().contains("min_contact_s"));
    }
}

/// The C8 `StationCapacity::from_terminal` reader stays the ONE
/// terminal-to-capacity bridge (the core's mirror was production-dead
/// and deleted): the terminal capacity fields land 1:1 and validate.
#[test]
fn from_terminal_reads_the_terminal_capacity_fields() {
    let terminal = GroundTerminalSpec::new(
        GroundStationSpec::new("dss-14", 35.4, -116.9, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid"),
    )
    .with_antenna_count(3)
    .expect("antenna count 3")
    .with_setup_teardown_s(30.0, 45.0)
    .expect("setup/teardown");
    let station = StationCapacity::from_terminal(&terminal);
    assert_eq!(station.station_id, "dss-14");
    assert_eq!(station.antenna_count, 3);
    assert_eq!(station.setup_s.to_bits(), 30.0f64.to_bits());
    assert_eq!(station.teardown_s.to_bits(), 45.0f64.to_bits());
    station.validate().expect("terminal-derived capacity");
}

/// Draw a dyadic value (multiple of 1/8) in [lo, hi): sums and
/// differences of dyadic multiples at these magnitudes are EXACT in
/// f64, so the frozen interval arithmetic incurs no rounding and the
/// equivalence sweeps below compare bit-exactly.
fn dyadic(rng: &mut SeededRng, lo: f64, hi: f64) -> f64 {
    let steps = ((hi - lo) * 8.0) as u64;
    lo + (rng.next_u64() % steps) as f64 / 8.0
}

struct RandomC8Case {
    stations: Vec<StationCapacity>,
    opportunities: Vec<ContactOpportunity>,
}

/// Random C8-shaped contention case (the `comms_scheduling_c8` fixture
/// idiom): 1-3 stations, 0-40 opportunities over 7 spacecraft.
fn random_c8_case(rng: &mut SeededRng) -> RandomC8Case {
    let station_count = 1 + (rng.next_u64() % 3) as usize;
    let stations: Vec<StationCapacity> = (0..station_count)
        .map(|index| StationCapacity {
            station_id: format!("gs-{index}"),
            antenna_count: 1 + (rng.next_u64() % 3) as usize,
            setup_s: dyadic(rng, 0.0, 120.0),
            teardown_s: dyadic(rng, 0.0, 120.0),
        })
        .collect();
    let opportunity_count = (rng.next_u64() % 41) as usize;
    let opportunities: Vec<ContactOpportunity> = (0..opportunity_count)
        .map(|index| {
            let start_et_s = dyadic(rng, 0.0, 5000.0);
            let duration_s = dyadic(rng, 1.0, 900.0);
            let mean_rate_bps = rng.uniform_range(0.0, 1.0e7);
            let peak_rate_bps = mean_rate_bps * rng.uniform_range(1.0, 2.0);
            ContactOpportunity {
                spacecraft_id: format!("sat-{}", index % 7),
                station_id: format!("gs-{}", rng.next_u64() as usize % station_count),
                start_et_s,
                end_et_s: start_et_s + duration_s,
                mean_rate_bps,
                peak_rate_bps,
                priority: rng.uniform_range(-5.0, 5.0),
            }
        })
        .collect();
    RandomC8Case {
        stations,
        opportunities,
    }
}

/// Assert a C8 wrapper `Schedule` and a generalized-core `TxRxSchedule`
/// are the SAME result: field-for-field with to_bits float equality,
/// `spacecraft_id == tx_id`, `station_id == rx_id`, and the reason map
/// `SpacecraftBusy <-> TxNodeBusy` (the other reasons by name).
fn assert_wrapper_equals_core(wrapper: &Schedule, core: &TxRxSchedule) {
    assert_eq!(wrapper.contacts.len(), core.contacts.len());
    assert_eq!(wrapper.rejected.len(), core.rejected.len());
    for (c8, txrx) in wrapper.contacts.iter().zip(&core.contacts) {
        assert_eq!(c8.spacecraft_id, txrx.tx_id);
        assert_eq!(c8.station_id, txrx.rx_id);
        assert_eq!(c8.antenna_index, txrx.antenna_index);
        assert_eq!(c8.trimmed, txrx.trimmed);
        for (x, y) in [
            (c8.start_et_s, txrx.start_et_s),
            (c8.end_et_s, txrx.end_et_s),
            (c8.busy_start_et_s, txrx.busy_start_et_s),
            (c8.busy_end_et_s, txrx.busy_end_et_s),
            (c8.mean_rate_bps, txrx.mean_rate_bps),
            (c8.peak_rate_bps, txrx.peak_rate_bps),
            (c8.priority, txrx.priority),
            (c8.scheduled_volume_bits, txrx.scheduled_volume_bits),
        ] {
            assert_eq!(x.to_bits(), y.to_bits());
        }
    }
    for (c8, txrx) in wrapper.rejected.iter().zip(&core.rejected) {
        assert_eq!(c8.opportunity.spacecraft_id, txrx.opportunity.tx_id);
        assert_eq!(c8.opportunity.station_id, txrx.opportunity.rx_id);
        let expected = match txrx.reason {
            TxRxRejectionReason::NoFreeAntenna => RejectionReason::NoFreeAntenna,
            TxRxRejectionReason::TxNodeBusy => RejectionReason::SpacecraftBusy,
            TxRxRejectionReason::TrimBelowFloor => RejectionReason::TrimBelowFloor,
        };
        assert_eq!(c8.reason, expected);
        for (x, y) in [
            (c8.opportunity.start_et_s, txrx.opportunity.start_et_s),
            (c8.opportunity.end_et_s, txrx.opportunity.end_et_s),
            (c8.opportunity.mean_rate_bps, txrx.opportunity.mean_rate_bps),
            (c8.opportunity.peak_rate_bps, txrx.opportunity.peak_rate_bps),
            (c8.opportunity.priority, txrx.opportunity.priority),
        ] {
            assert_eq!(x.to_bits(), y.to_bits());
        }
    }
}

/// MILESTONE KEY TEST: the C8 `GreedyPriorityScheduler` wrapper is
/// BIT-IDENTICAL to the generalized txrx core over a seeded sweep of
/// C8-shaped contention cases (with and without trimming): mapping the
/// inputs `spacecraft_id -> tx_id` / `station_id -> rx_id` and running
/// `GreedyTxRxScheduler` reproduces every contact and rejection
/// field-for-field with to_bits float equality.
#[test]
fn c8_wrapper_bit_identical_to_txrx_core() {
    let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
    for case_index in 0..60 {
        let case = random_c8_case(&mut rng);

        let txrx_opportunities: Vec<TxRxOpportunity> = case
            .opportunities
            .iter()
            .enumerate()
            .map(|(index, opportunity)| TxRxOpportunity {
                tx_id: opportunity.spacecraft_id.clone(),
                rx_id: opportunity.station_id.clone(),
                start_et_s: opportunity.start_et_s,
                end_et_s: opportunity.end_et_s,
                mean_rate_bps: opportunity.mean_rate_bps,
                peak_rate_bps: opportunity.peak_rate_bps,
                priority: opportunity.priority,
                // The wrapper's mapping rule: source index = the input
                // slot (the core's final total-order tie-break).
                source_index: index,
            })
            .collect();
        let receivers: Vec<RxAntennaCapacity> = case
            .stations
            .iter()
            .map(|station| RxAntennaCapacity {
                rx_id: station.station_id.clone(),
                antenna_count: station.antenna_count,
                setup_s: station.setup_s,
                teardown_s: station.teardown_s,
            })
            .collect();

        let (wrapper, core_schedule) = if case_index % 2 == 0 {
            (
                GreedyPriorityScheduler::new()
                    .schedule(&case.opportunities, &case.stations)
                    .expect("wrapper schedule"),
                GreedyTxRxScheduler::new()
                    .schedule(&txrx_opportunities, &receivers)
                    .expect("core schedule"),
            )
        } else {
            (
                GreedyPriorityScheduler::with_trimming(30.0)
                    .expect("wrapper floor 30")
                    .schedule(&case.opportunities, &case.stations)
                    .expect("wrapper schedule"),
                GreedyTxRxScheduler::with_trimming(30.0)
                    .expect("core floor 30")
                    .schedule(&txrx_opportunities, &receivers)
                    .expect("core schedule"),
            )
        };
        assert_wrapper_equals_core(&wrapper, &core_schedule);
    }
}

fn assert_txrx_schedules_bit_identical(a: &TxRxSchedule, b: &TxRxSchedule) {
    assert_eq!(a, b, "schedules must be PartialEq-equal");
    for (contact_a, contact_b) in a.contacts.iter().zip(&b.contacts) {
        for (x, y) in [
            (contact_a.start_et_s, contact_b.start_et_s),
            (contact_a.end_et_s, contact_b.end_et_s),
            (contact_a.busy_start_et_s, contact_b.busy_start_et_s),
            (contact_a.busy_end_et_s, contact_b.busy_end_et_s),
            (contact_a.mean_rate_bps, contact_b.mean_rate_bps),
            (contact_a.peak_rate_bps, contact_b.peak_rate_bps),
            (contact_a.priority, contact_b.priority),
            (
                contact_a.scheduled_volume_bits,
                contact_b.scheduled_volume_bits,
            ),
        ] {
            assert_eq!(x.to_bits(), y.to_bits());
        }
    }
    for (rejected_a, rejected_b) in a.rejected.iter().zip(&b.rejected) {
        assert_eq!(rejected_a.reason, rejected_b.reason);
    }
}

/// Seeded Fisher-Yates shuffle (deterministic via the substream).
fn shuffle(rng: &mut SeededRng, items: &mut [TxRxOpportunity]) {
    for index in (1..items.len()).rev() {
        let other = (rng.next_u64() % (index as u64 + 1)) as usize;
        items.swap(index, other);
    }
}

/// MILESTONE KEY TEST: deterministic replay under input permutation on
/// a mixed (ground + ISL receiver) net — two identical `schedule()`
/// calls produce PartialEq-equal schedules with to_bits-identical f64
/// fields, and every seeded shuffle of the opportunity slice yields the
/// identical schedule (the total-order sort restores the frozen
/// processing order).
#[test]
fn deterministic_replay_under_permutation() {
    let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
    let receivers = [
        rx_capacity("gs-1", 2, 30.0, 30.0),
        rx_capacity("gs-2", 1, 60.0, 60.0),
        rx_capacity("sat-b", 1, 0.0, 0.0),
        rx_capacity("sat-c", 2, 15.0, 15.0),
    ];
    // A dense mixed case: 30 opportunities over 5 Tx nodes and the 4
    // receivers (self-contacts skipped by construction).
    let tx_ids = ["sat-a", "sat-b", "sat-c", "sat-d", "gs-1"];
    let mut opportunities = Vec::new();
    for index in 0..30 {
        let tx_id = tx_ids[index % tx_ids.len()];
        let rx_id = receivers[(index * 7 + 3) % receivers.len()].rx_id.as_str();
        if tx_id == rx_id {
            continue;
        }
        let start_et_s = dyadic(&mut rng, 0.0, 4000.0);
        let duration_s = dyadic(&mut rng, 60.0, 900.0);
        opportunities.push(txrx_opportunity(
            tx_id,
            rx_id,
            start_et_s,
            start_et_s + duration_s,
            rng.uniform_range(1.0e6, 1.0e7),
            rng.uniform_range(-5.0, 5.0),
        ));
    }

    for scheduler in [
        GreedyTxRxScheduler::new(),
        GreedyTxRxScheduler::with_trimming(30.0).expect("floor 30"),
    ] {
        let baseline = scheduler
            .schedule(&opportunities, &receivers)
            .expect("baseline schedule");
        assert_no_overlap_invariants(&baseline, &opportunities, &receivers);

        // (i) Bit-identical replay.
        let replay = scheduler
            .schedule(&opportunities, &receivers)
            .expect("replay schedule");
        assert_txrx_schedules_bit_identical(&baseline, &replay);

        // (ii) Permutation stability across seeded shuffles.
        let mut shuffled = opportunities.clone();
        for _ in 0..10 {
            shuffle(&mut rng, &mut shuffled);
            let permuted = scheduler
                .schedule(&shuffled, &receivers)
                .expect("permuted schedule");
            assert_txrx_schedules_bit_identical(&baseline, &permuted);
        }
    }
}
