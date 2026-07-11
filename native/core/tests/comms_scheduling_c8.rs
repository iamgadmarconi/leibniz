//! C8 contact-scheduling and station-contention public-API integration
//! tests.
//!
//! OWNER: c8-docs-validation-integration. This file compiles as a
//! separate crate: only `pub` items of native-core are reachable, so it
//! guards the re-export wiring of the C8 packages (the
//! `comms/scheduling` module family — opportunity, scheduler, metrics,
//! batch — plus the `GroundTerminalSpec` capacity surface and the
//! `CommsDataFlowRequest.schedule` drain gate) and their composition
//! with the landed C2/C4/C6 machinery.
//!
//! FROZEN conventions under test:
//! - DETERMINISTIC TOTAL-ORDER GREEDY with NO PREEMPTION: opportunities
//!   process in the frozen comparator chain (priority DESCENDING via
//!   `f64::total_cmp`, start ascending, spacecraft id, station id, end,
//!   mean rate, peak rate); once placed, a contact is never displaced.
//! - Busy interval = the contact interval extended by setup/teardown
//!   (`[start - setup_s, end + teardown_s]`); two busy intervals
//!   conflict iff `s1 < e2 && s2 < e1` — TOUCHING endpoints allowed.
//! - Per-SPACECRAFT exclusivity (v1: one transmit chain per spacecraft):
//!   the placed contact intervals of one spacecraft never overlap across
//!   stations or antennas (touching allowed).
//! - Trim rule: a blocked opportunity may be shortened to the first
//!   acceptable free gap (antenna ascending, then antenna gap time
//!   ascending, then spacecraft gap time ascending), never below the
//!   `min_contact_s` floor — `TrimBelowFloor` when only
//!   positive-but-below-floor candidates exist, `SpacecraftBusy` when
//!   free station capacity was erased by the spacecraft's own
//!   commitments, else `NoFreeAntenna`.
//! - Mean/peak achievable rates derive from the C4 contact series with
//!   INCLUSIVE window membership at both endpoints (plain arithmetic
//!   mean clamped to the peak — the one-ulp FP guard — and the
//!   `f64::max` peak fold) and the modem-absent fallback (the raw
//!   information bit rate).
//! - Schedule drain gate = scheduled INTERSECT link-closed through the
//!   single-home interval intersection (`comms/intervals.rs`) — the
//!   frozen throughput convention; `schedule: None` reproduces the
//!   C6/C7 behavior bit-identically (regression-locked).
//! - Conflict/utilization arithmetic: `satisfied_fraction =
//!   scheduled / (scheduled + rejected)` (exactly 0.0 at zero
//!   opportunities), `conflict_count = rejected`, horizon-clipped busy
//!   time normalized by `antenna_count * horizon_duration`.
//! - Time is TDB `et` seconds past J2000 everywhere.
//! - No RNG anywhere in the C8 production code — bit-identical replay
//!   is a test invariant (the seeded `SeededRng` below drives TEST-SIDE
//!   case generation only).
//!
//! Fixtures are self-contained copies of the `comms_dataflow_c6.rs`
//! idiom: a per-file `SpiceBackend` stub with identity `sxform` (ECEF
//! equals J2000), a `BodyRegistry`, an equatorial `GroundStationSpec` +
//! X-band RF chain, and straight-line flyby trajectories on a dyadic
//! grid; the two spacecraft trajectories are time-offset so their
//! passes over ONE terminal overlap (real contention).

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService,
        ContactBatchItem, ContactBatchItemResult, ContactBatchService, ContactOpportunity,
        ContactRequest, ContactScheduler, ContactService, ContactSource, DataGenerationProfile,
        GainPattern, GreedyPriorityScheduler, GroundTerminalSpec, LinkBudgetRequest, LinkDirection,
        MAX_CONTACT_BATCH_SIZE, ModemConfig, RejectedOpportunity, RejectionReason, Schedule,
        ScheduleMetrics, ScheduledContact, SpacecraftVolume, StationCapacity,
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::RfPropagationConfig,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    math::rng::SeededRng,
    mission::comms::{
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
        TransmitterSpec,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (self-contained copy of the dataflow-c6 idiom)
// ---------------------------------------------------------------------------

/// Identity 3x3 rotation for the pxform mock.
fn identity3() -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity, so ECEF equals
/// J2000 and the flyby pass geometry has closed forms. `spkezr` stays
/// unreachable (earth-to-earth frame hops never translate).
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok(identity3())
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
    }
    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unimplemented!()
    }
}

// ---------------------------------------------------------------------------
// Contention fixture: two time-offset straight-line flybys over ONE
// equatorial terminal, on a dyadic grid
// ---------------------------------------------------------------------------

/// Evaluation span, TDB `et` seconds (dyadic).
const SPAN: (f64, f64) = (0.0, 1024.0);

/// Contact-search sample step, seconds (dyadic: the sim grid is exact).
const STEP_S: f64 = 64.0;

/// Flyby x-coordinate: 1000 km above the spherical station radius.
const X_KM: f64 = 7378.137;

/// Along-y flyby speed, km/s (dyadic knot positions: 5 * 64 = 320 km).
const VY_KM_S: f64 = 5.0;

/// Sat-a crosses the station zenith (y = 0) at t = 512 s.
const SAT_A_Y0_KM: f64 = -2560.0;

/// Sat-b crosses at t = 576 s — 64 s later, so the two 30-degree-mask
/// passes over the single terminal overlap (real contention).
const SAT_B_Y0_KM: f64 = -2880.0;

/// X-band downlink carrier, Hz.
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Information bit rate, bit/s — also the FROZEN modem-absent fallback
/// achievable rate and the modem-free scheduled drain rate (dyadic-exact
/// integer in f64).
const BIT_RATE_BPS: f64 = 2.0e6;

/// Required Eb/N0, dB.
const REQUIRED_EBN0_DB: f64 = 4.4;

/// Recorder capacity AND initial fill, bits: 2^40 — the recorder never
/// starves during the gated drain, keeping the volume oracle dyadic.
const FILL_BITS: f64 = 1_099_511_627_776.0;

/// Earth-centered J2000 straight-line flyby `[X_KM, y0 + vy*t, 0]` km
/// with a knot every 64 s (linear resampling reproduces a linear path
/// exactly — the dyadic-grid fixture idiom).
fn flyby_trajectory(y0_km: f64) -> Trajectory {
    let n_knots = (SPAN.1 / STEP_S) as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| STEP_S * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&[X_KM, y0_km + VY_KM_S * t, 0.0, 0.0, VY_KM_S, 0.0]);
    }
    let frame = Frame {
        origin: FrameOrigin::CentralBody("earth".into()),
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    };
    let meta = TrajectoryMetadata {
        epoch_et: Some(0.0),
        state_layout: StateLayout::Translational6,
        accepted_steps: times.len(),
        rejected_steps: 0,
    };
    Trajectory::new(
        times,
        states,
        6,
        frame,
        UnitSystem::DimensionalKm,
        meta,
        None,
    )
    .expect("fixture trajectory should build")
}

/// Equatorial ground station `gs` (30-degree mask) with an X-band
/// receive chain; C8 capacity left at the defaults (1 antenna, zero
/// setup/teardown), so the single terminal is the contention bottleneck.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 30.0, "earth", 6378.137)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![
            AntennaSpec::new(
                "dish",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                GainPattern::Gaussian {
                    peak_gain_dbi: 60.0,
                    half_power_beamwidth_rad: 0.01,
                },
                Polarization::Rhcp,
            )
            .expect("ground antenna should build"),
        ])
        .expect("antennas should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                0.0,
            )
            .expect("ground receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Spacecraft X-band transmit chain.
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                GainPattern::Gaussian {
                    peak_gain_dbi: 40.0,
                    half_power_beamwidth_rad: 0.02,
                },
                Polarization::Rhcp,
            )
            .expect("spacecraft antenna should build"),
        ])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter should build"),
        ])
        .expect("transmitters should validate")
}

/// C4 modem fixture: the 4-rung DVB-S2 ladder under
/// threshold-hysteresis ACM, so `achieved_info_rate_bps` is present and
/// rung-dependent on the modem item.
fn modem_config() -> ModemConfig {
    ModemConfig {
        symbol_rate_hz: 5.0e6,
        modcod_ids: [
            "dvbs2-qpsk-1/2",
            "dvbs2-qpsk-3/4",
            "dvbs2-8psk-3/4",
            "dvbs2-16apsk-3/4",
        ]
        .iter()
        .map(|id| id.to_string())
        .collect(),
        acm: AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: -1.0,
            initial_modcod_id: None,
        },
    }
}

/// Modem-free (or modem-carrying) downlink contact search for one flyby.
/// The hugely negative closure threshold makes the link gate
/// non-binding, so the windows are the 30-degree elevation windows.
fn contact_request(y0_km: f64, with_modem: bool) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: flyby_trajectory(y0_km),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            time_span: SPAN,
            sample_step_s: STEP_S,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: with_modem.then(modem_config),
        },
        closure_threshold_db: -1.0e6,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// The two contention batch items in the FROZEN row-major order
/// (spacecraft outer, the single terminal inner): sat-a carries the C4
/// modem (achieved-rate column present), sat-b is modem-free (the
/// FROZEN fallback path).
fn contention_items() -> Vec<ContactBatchItem> {
    vec![
        ContactBatchItem {
            spacecraft_id: "sat-a".to_string(),
            priority: 2.0,
            request: contact_request(SAT_A_Y0_KM, true),
        },
        ContactBatchItem {
            spacecraft_id: "sat-b".to_string(),
            priority: 1.0,
            request: contact_request(SAT_B_Y0_KM, false),
        },
    ]
}

/// Simulation request on the FROZEN default grid (`sim_step_s = None`:
/// the march runs on the 64 s contact sample grid): zero generation and
/// a huge pre-filled recorder, so the gated drain rate is exactly the
/// modem-absent fallback `BIT_RATE_BPS` at every draining step.
fn simulation_request(schedule: Option<Vec<(f64, f64)>>) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(SAT_A_Y0_KM, false)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 0.0 },
        recorder: RecorderSpec::new(FILL_BITS, FILL_BITS).expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule,
    }
}

fn simulate(schedule: Option<Vec<(f64, f64)>>) -> CommsDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(simulation_request(schedule), ctx)
        .expect("simulate should succeed")
}

// ---------------------------------------------------------------------------
// Shared assertion helpers
// ---------------------------------------------------------------------------

/// FROZEN strict-overlap rule (test-side restatement): two busy
/// intervals conflict iff `s1 < e2 && s2 < e1` — touching allowed.
fn busy_conflict(a: (f64, f64), b: (f64, f64)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// Assert two schedules are PartialEq-equal AND every f64 field is
/// to_bits-identical (PartialEq alone would accept `-0.0 == 0.0`).
fn assert_schedules_bit_identical(a: &Schedule, b: &Schedule) {
    assert_eq!(a, b, "schedules must be PartialEq-equal");
    for (x, y) in a.contacts.iter().zip(&b.contacts) {
        assert_eq!(x.antenna_index, y.antenna_index);
        assert_eq!(x.trimmed, y.trimmed);
        for (u, v) in [
            (x.start_et_s, y.start_et_s),
            (x.end_et_s, y.end_et_s),
            (x.busy_start_et_s, y.busy_start_et_s),
            (x.busy_end_et_s, y.busy_end_et_s),
            (x.mean_rate_bps, y.mean_rate_bps),
            (x.peak_rate_bps, y.peak_rate_bps),
            (x.priority, y.priority),
            (x.scheduled_volume_bits, y.scheduled_volume_bits),
        ] {
            assert_eq!(u.to_bits(), v.to_bits());
        }
    }
    for (x, y) in a.rejected.iter().zip(&b.rejected) {
        assert_eq!(x.reason, y.reason);
        for (u, v) in [
            (x.opportunity.start_et_s, y.opportunity.start_et_s),
            (x.opportunity.end_et_s, y.opportunity.end_et_s),
            (x.opportunity.mean_rate_bps, y.opportunity.mean_rate_bps),
            (x.opportunity.peak_rate_bps, y.opportunity.peak_rate_bps),
            (x.opportunity.priority, y.opportunity.priority),
        ] {
            assert_eq!(u.to_bits(), v.to_bits());
        }
    }
}

fn assert_opportunities_bit_identical(a: &[ContactOpportunity], b: &[ContactOpportunity]) {
    assert_eq!(a.len(), b.len(), "opportunity counts must match");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(x.spacecraft_id, y.spacecraft_id, "opportunity {i}");
        assert_eq!(x.station_id, y.station_id, "opportunity {i}");
        for (u, v) in [
            (x.start_et_s, y.start_et_s),
            (x.end_et_s, y.end_et_s),
            (x.mean_rate_bps, y.mean_rate_bps),
            (x.peak_rate_bps, y.peak_rate_bps),
            (x.priority, y.priority),
        ] {
            assert_eq!(u.to_bits(), v.to_bits(), "opportunity {i}");
        }
    }
}

/// Assert two simulation responses are fully bit-identical: every f64
/// telemetry channel (`to_bits` tolerance 0), every bool channel, the
/// windows, and the summary.
fn assert_responses_bit_identical(a: &CommsDataFlowResponse, b: &CommsDataFlowResponse) {
    let channels = |r: &CommsDataFlowResponse| {
        [
            ("times_s", r.telemetry.times_s.clone()),
            ("recorder_fill_bits", r.telemetry.recorder_fill_bits.clone()),
            (
                "generation_rate_bps",
                r.telemetry.generation_rate_bps.clone(),
            ),
            ("downlink_rate_bps", r.telemetry.downlink_rate_bps.clone()),
            ("margin_db", r.telemetry.margin_db.clone()),
            (
                "cumulative_generated_bits",
                r.telemetry.cumulative_generated_bits.clone(),
            ),
            (
                "cumulative_downlinked_bits",
                r.telemetry.cumulative_downlinked_bits.clone(),
            ),
            (
                "cumulative_dropped_bits",
                r.telemetry.cumulative_dropped_bits.clone(),
            ),
        ]
    };
    for ((name, x), (_, y)) in channels(a).iter().zip(channels(b)) {
        assert_eq!(x.len(), y.len(), "channel {name} length");
        for (i, (u, v)) in x.iter().zip(&y).enumerate() {
            assert_eq!(u.to_bits(), v.to_bits(), "channel {name} sample {i}");
        }
    }
    assert_eq!(
        a.telemetry.capacity_bits.to_bits(),
        b.telemetry.capacity_bits.to_bits()
    );
    assert_eq!(a.telemetry.link_closed, b.telemetry.link_closed);
    assert_eq!(a.telemetry.transmit_gated, b.telemetry.transmit_gated);
    assert_eq!(
        a.telemetry.transmit_gate_events,
        b.telemetry.transmit_gate_events
    );

    assert_eq!(a.windows.len(), b.windows.len());
    for (i, (wa, wb)) in a.windows.iter().zip(&b.windows).enumerate() {
        for (u, v) in [
            (wa.start_epoch_et(), wb.start_epoch_et()),
            (wa.end_epoch_et(), wb.end_epoch_et()),
            (wa.duration_s(), wb.duration_s()),
        ] {
            assert_eq!(u.to_bits(), v.to_bits(), "window {i}");
        }
        assert_eq!(
            wa.tca_epoch_et().map(f64::to_bits),
            wb.tca_epoch_et().map(f64::to_bits),
            "window {i} tca epoch"
        );
        assert_eq!(
            wa.tca_range_km().map(f64::to_bits),
            wb.tca_range_km().map(f64::to_bits),
            "window {i} tca range"
        );
        assert_eq!(
            wa.max_elevation_rad().map(f64::to_bits),
            wb.max_elevation_rad().map(f64::to_bits),
            "window {i} max elevation"
        );
        assert_eq!(wa.observer_id(), wb.observer_id(), "window {i}");
        assert_eq!(wa.target_id(), wb.target_id(), "window {i}");
    }

    for (u, v) in [
        (
            a.summary.total_generated_bits,
            b.summary.total_generated_bits,
        ),
        (
            a.summary.total_downlinked_bits,
            b.summary.total_downlinked_bits,
        ),
        (a.summary.total_dropped_bits, b.summary.total_dropped_bits),
        (a.summary.peak_fill_bits, b.summary.peak_fill_bits),
        (a.summary.final_fill_bits, b.summary.final_fill_bits),
    ] {
        assert_eq!(u.to_bits(), v.to_bits(), "summary field");
    }
    assert_eq!(a.summary.pass_count, b.summary.pass_count);
    assert_eq!(a.summary.sample_count, b.summary.sample_count);
}

/// Whether `t` lies inside any window, BOTH endpoints inclusive (the
/// FROZEN gate membership rule).
fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
    windows
        .iter()
        .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
}

// ---------------------------------------------------------------------------
// Seeded test-side case generation (production code has NO RNG)
// ---------------------------------------------------------------------------

/// Master seed / substream name of the seeded property sweeps.
const MASTER_SEED: u64 = 0xC8C8;
const SUBSTREAM: &str = "comms.tests.scheduling.c8";

/// Draw a dyadic value (multiple of 1/8) in `[lo, hi)`: sums and
/// differences of dyadic multiples at these magnitudes are EXACT in
/// f64, so the frozen interval arithmetic incurs no rounding.
fn dyadic(rng: &mut SeededRng, lo: f64, hi: f64) -> f64 {
    let steps = ((hi - lo) * 8.0) as u64;
    lo + (rng.next_u64() % steps) as f64 / 8.0
}

struct RandomCase {
    stations: Vec<StationCapacity>,
    opportunities: Vec<ContactOpportunity>,
}

/// One randomized contention case: 1-3 stations with `antenna_count`
/// 1..=3 and dyadic setup/teardown gaps, 0-39 opportunities with dyadic
/// windows over a few thousand seconds.
fn random_case(rng: &mut SeededRng) -> RandomCase {
    let station_count = 1 + (rng.next_u64() % 3) as usize;
    let stations: Vec<StationCapacity> = (0..station_count)
        .map(|index| StationCapacity {
            station_id: format!("gs-{index}"),
            antenna_count: 1 + (rng.next_u64() % 3) as usize,
            setup_s: dyadic(rng, 0.0, 128.0),
            teardown_s: dyadic(rng, 0.0, 128.0),
        })
        .collect();
    let opportunity_count = (rng.next_u64() % 40) as usize;
    let opportunities: Vec<ContactOpportunity> = (0..opportunity_count)
        .map(|index| {
            let start_et_s = dyadic(rng, 0.0, 4096.0);
            let duration_s = dyadic(rng, 1.0, 512.0);
            let mean_rate_bps = rng.uniform_range(0.0, 1.0e7);
            let peak_rate_bps = mean_rate_bps * rng.uniform_range(1.0, 2.0);
            ContactOpportunity {
                spacecraft_id: format!("sat-{}", index % 5),
                station_id: format!("gs-{}", rng.next_u64() as usize % station_count),
                start_et_s,
                end_et_s: start_et_s + duration_s,
                mean_rate_bps,
                peak_rate_bps,
                priority: rng.uniform_range(-4.0, 4.0),
            }
        })
        .collect();
    RandomCase {
        stations,
        opportunities,
    }
}

/// Seeded Fisher-Yates shuffle (deterministic via the substream).
fn shuffle(rng: &mut SeededRng, items: &mut [ContactOpportunity]) {
    for index in (1..items.len()).rev() {
        let other = (rng.next_u64() % (index as u64 + 1)) as usize;
        items.swap(index, other);
    }
}

// ---------------------------------------------------------------------------
// (1) MILESTONE KEY TEST: constructed contention with the known optimum
// ---------------------------------------------------------------------------

fn hand_opportunity(
    spacecraft_id: &str,
    start_et_s: f64,
    end_et_s: f64,
    rate_bps: f64,
    priority: f64,
) -> ContactOpportunity {
    ContactOpportunity {
        spacecraft_id: spacecraft_id.to_string(),
        station_id: "gs".to_string(),
        start_et_s,
        end_et_s,
        mean_rate_bps: rate_bps,
        peak_rate_bps: rate_bps,
        priority,
    }
}

/// MILESTONE KEY TEST (exact, dyadic, `to_bits` where f64): the plan's
/// constructed 2-spacecraft/1-station contention through PUBLIC paths —
/// hand-built `ContactOpportunity` pairs on one `antenna_count = 1`
/// station with 64 s setup/teardown gaps. Without trimming the
/// higher-priority sat-a wins whole and sat-b is rejected
/// `NoFreeAntenna` without trimming; with a permissive 64 s floor sat-b
/// trims to the exact epochs `[1664, 1792]`; with a strict 256 s floor
/// the 128 s candidate is rejected `TrimBelowFloor`. Busy epochs,
/// volumes, and emission order are all asserted bit-exactly.
#[test]
fn contention_two_sat_one_station_known_optimum() {
    let stations = [StationCapacity {
        station_id: "gs".to_string(),
        antenna_count: 1,
        setup_s: 64.0,
        teardown_s: 64.0,
    }];
    // Deliberately OUT of the frozen processing order (sat-b listed
    // first): the total-order sort must put sat-a (priority 2.0) first.
    let opportunities = [
        hand_opportunity("sat-b", 1152.0, 1792.0, 4.0e6, 1.0),
        hand_opportunity("sat-a", 1024.0, 1536.0, 8.0e6, 2.0),
    ];

    // The trait object proves `ContactScheduler` is pub and object-safe.
    let greedy = GreedyPriorityScheduler::new();
    let scheduler: &dyn ContactScheduler = &greedy;
    assert_eq!(scheduler.strategy_id(), "greedy-priority-v1");

    // (a) Trimming disabled: winner by priority, loser rejected whole.
    let schedule = scheduler
        .schedule(&opportunities, &stations)
        .expect("schedule without trimming");
    assert_eq!(schedule.contacts.len(), 1);
    assert_eq!(schedule.rejected.len(), 1);
    let winner = &schedule.contacts[0];
    assert_eq!(winner.spacecraft_id, "sat-a");
    assert_eq!(winner.station_id, "gs");
    assert_eq!(winner.antenna_index, 0);
    assert!(!winner.trimmed);
    assert_eq!(winner.start_et_s.to_bits(), 1024.0f64.to_bits());
    assert_eq!(winner.end_et_s.to_bits(), 1536.0f64.to_bits());
    // Busy = contact extended by setup/teardown: [960, 1600].
    assert_eq!(winner.busy_start_et_s.to_bits(), 960.0f64.to_bits());
    assert_eq!(winner.busy_end_et_s.to_bits(), 1600.0f64.to_bits());
    assert_eq!(winner.mean_rate_bps.to_bits(), 8.0e6f64.to_bits());
    assert_eq!(winner.peak_rate_bps.to_bits(), 8.0e6f64.to_bits());
    assert_eq!(winner.priority.to_bits(), 2.0f64.to_bits());
    // Volume = mean rate times duration: 8e6 * 512, exact.
    assert_eq!(
        winner.scheduled_volume_bits.to_bits(),
        (8.0e6f64 * 512.0).to_bits()
    );
    let loser = &schedule.rejected[0];
    assert_eq!(loser.reason, RejectionReason::NoFreeAntenna);
    assert_eq!(loser.opportunity.spacecraft_id, "sat-b");
    assert_eq!(loser.opportunity.start_et_s.to_bits(), 1152.0f64.to_bits());
    assert_eq!(loser.opportunity.end_et_s.to_bits(), 1792.0f64.to_bits());

    // (b) Permissive 64 s floor: sat-b trims to the free capacity after
    // sat-a's busy end — cs = 1600 + 64 = 1664, ce = 1792 (128 s >= 64).
    let permissive = GreedyPriorityScheduler::with_trimming(64.0).expect("floor 64");
    let schedule = permissive
        .schedule(&opportunities, &stations)
        .expect("schedule with the permissive floor");
    assert_eq!(schedule.rejected.len(), 0);
    assert_eq!(schedule.contacts.len(), 2);
    // Emission order = the frozen processing order: sat-a first.
    assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
    assert!(!schedule.contacts[0].trimmed);
    let trimmed = &schedule.contacts[1];
    assert_eq!(trimmed.spacecraft_id, "sat-b");
    assert_eq!(trimmed.antenna_index, 0);
    assert!(trimmed.trimmed);
    assert_eq!(trimmed.start_et_s.to_bits(), 1664.0f64.to_bits());
    assert_eq!(trimmed.end_et_s.to_bits(), 1792.0f64.to_bits());
    // Trimmed busy touches sat-a's busy end exactly (touching allowed).
    assert_eq!(trimmed.busy_start_et_s.to_bits(), 1600.0f64.to_bits());
    assert_eq!(trimmed.busy_end_et_s.to_bits(), 1856.0f64.to_bits());
    assert_eq!(
        trimmed.scheduled_volume_bits.to_bits(),
        (4.0e6f64 * 128.0).to_bits()
    );
    assert_eq!(trimmed.priority.to_bits(), 1.0f64.to_bits());

    // (c) Strict 256 s floor: the only candidate is 128 s — positive
    // but below the floor, so the reason is TrimBelowFloor.
    let strict = GreedyPriorityScheduler::with_trimming(256.0).expect("floor 256");
    let schedule = strict
        .schedule(&opportunities, &stations)
        .expect("schedule with the strict floor");
    assert_eq!(schedule.contacts.len(), 1);
    assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
    assert_eq!(schedule.rejected.len(), 1);
    assert_eq!(schedule.rejected[0].opportunity.spacecraft_id, "sat-b");
    assert_eq!(schedule.rejected[0].reason, RejectionReason::TrimBelowFloor);
}

// ---------------------------------------------------------------------------
// (2) MILESTONE KEY TEST: per-antenna no-overlap invariant property
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (seeded property sweep, 120 cases): per-antenna
/// busy intervals are pairwise non-conflicting under the FROZEN
/// strict-overlap rule, and per-spacecraft contact intervals are
/// pairwise non-conflicting across all stations and antennas (the v1
/// spacecraft-exclusivity rule); every opportunity lands exactly once
/// across contacts XOR rejected; contact intervals are contained in
/// their opportunity windows (untrimmed = bit-equal); trimmed durations
/// are at least the floor. Cases span multiple stations,
/// `antenna_count` 1..=3, and trimming both on and off (the reused
/// spacecraft ids across stations make double-booking reachable, so the
/// spacecraft invariant is non-vacuous).
#[test]
fn no_overlap_per_antenna_invariant_property() {
    let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
    for case_index in 0..120 {
        let case = random_case(&mut rng);
        let scheduler = if case_index % 2 == 0 {
            GreedyPriorityScheduler::new()
        } else {
            GreedyPriorityScheduler::with_trimming(32.0).expect("floor 32")
        };
        let floor = scheduler.trim_min_contact_s();
        let schedule = scheduler
            .schedule(&case.opportunities, &case.stations)
            .expect("property case must schedule");

        // Exactly-once accounting: contacts + rejected = inputs, and
        // every input matches one output (used-flag bipartite match).
        assert_eq!(
            schedule.contacts.len() + schedule.rejected.len(),
            case.opportunities.len(),
            "case {case_index}: each opportunity lands in exactly one list"
        );
        let mut used = vec![false; case.opportunities.len()];
        for rejection in &schedule.rejected {
            let slot = case
                .opportunities
                .iter()
                .enumerate()
                .position(|(k, candidate)| !used[k] && candidate == &rejection.opportunity)
                .expect("rejected opportunity must match an unused input");
            used[slot] = true;
        }
        for contact in &schedule.contacts {
            let slot = case
                .opportunities
                .iter()
                .enumerate()
                .position(|(k, candidate)| {
                    !used[k]
                        && candidate.spacecraft_id == contact.spacecraft_id
                        && candidate.station_id == contact.station_id
                        && candidate.mean_rate_bps.to_bits() == contact.mean_rate_bps.to_bits()
                        && candidate.peak_rate_bps.to_bits() == contact.peak_rate_bps.to_bits()
                        && candidate.priority.to_bits() == contact.priority.to_bits()
                        && if contact.trimmed {
                            // Containment in the opportunity window.
                            candidate.start_et_s <= contact.start_et_s
                                && contact.end_et_s <= candidate.end_et_s
                        } else {
                            // Untrimmed reproduces the window bit-exactly.
                            candidate.start_et_s.to_bits() == contact.start_et_s.to_bits()
                                && candidate.end_et_s.to_bits() == contact.end_et_s.to_bits()
                        }
                })
                .expect("scheduled contact must match an unused input opportunity");
            used[slot] = true;
        }
        assert!(used.iter().all(|&flag| flag), "case {case_index}");

        // Busy fields, floors, and antenna-index bounds.
        for contact in &schedule.contacts {
            let station = case
                .stations
                .iter()
                .find(|candidate| candidate.station_id == contact.station_id)
                .expect("contact station must exist");
            assert!(contact.antenna_index < station.antenna_count);
            assert_eq!(
                contact.busy_start_et_s.to_bits(),
                (contact.start_et_s - station.setup_s).to_bits(),
                "case {case_index}: busy start = start - setup"
            );
            assert_eq!(
                contact.busy_end_et_s.to_bits(),
                (contact.end_et_s + station.teardown_s).to_bits(),
                "case {case_index}: busy end = end + teardown"
            );
            if contact.trimmed {
                let floor = floor.expect("trimmed contact requires a trimming floor");
                assert!(
                    contact.end_et_s - contact.start_et_s >= floor,
                    "case {case_index}: trimmed duration at least the floor"
                );
            }
        }

        // The headline invariants: per station-antenna, busy intervals
        // are pairwise non-conflicting, and per SPACECRAFT, contact
        // intervals are pairwise non-conflicting across ALL stations and
        // antennas (both touching allowed).
        for (index_a, contact_a) in schedule.contacts.iter().enumerate() {
            for contact_b in schedule.contacts.iter().skip(index_a + 1) {
                if contact_a.station_id == contact_b.station_id
                    && contact_a.antenna_index == contact_b.antenna_index
                {
                    assert!(
                        !busy_conflict(
                            (contact_a.busy_start_et_s, contact_a.busy_end_et_s),
                            (contact_b.busy_start_et_s, contact_b.busy_end_et_s),
                        ),
                        "case {case_index}: busy conflict on one antenna: \
                         [{}, {}] vs [{}, {}]",
                        contact_a.busy_start_et_s,
                        contact_a.busy_end_et_s,
                        contact_b.busy_start_et_s,
                        contact_b.busy_end_et_s,
                    );
                }
                if contact_a.spacecraft_id == contact_b.spacecraft_id {
                    assert!(
                        !busy_conflict(
                            (contact_a.start_et_s, contact_a.end_et_s),
                            (contact_b.start_et_s, contact_b.end_et_s),
                        ),
                        "case {case_index}: one spacecraft double-booked: \
                         '{}' [{}, {}] vs [{}, {}]",
                        contact_a.spacecraft_id,
                        contact_a.start_et_s,
                        contact_a.end_et_s,
                        contact_b.start_et_s,
                        contact_b.end_et_s,
                    );
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// (3) MILESTONE KEY TEST: deterministic replay + permutation stability
// ---------------------------------------------------------------------------

/// One full engine-backed C8 pipeline pass over the contention fixture.
struct EnginePipelineRun {
    /// Per-pair direct `ContactService::compute` windows.
    windows: Vec<Vec<AccessPass>>,
    /// Batch opportunities flattened in row-major item order.
    opportunities: Vec<ContactOpportunity>,
    schedule: Schedule,
    metrics: ScheduleMetrics,
}

/// Run the full pipeline: batch opportunities over the contention
/// fixture, per-pair direct windows, the greedy schedule, the metrics.
fn engine_pipeline() -> EnginePipelineRun {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let response =
        ContactBatchService::run(contention_items(), ctx.clone()).expect("batch should succeed");
    assert_eq!(response.success_count(), 2);
    let mut opportunities = Vec::new();
    for result in response.results {
        match result {
            ContactBatchItemResult::Ok(item) => opportunities.extend(item.opportunities),
            ContactBatchItemResult::Err(e) => panic!("batch item should succeed: {e}"),
        }
    }

    let windows = [SAT_A_Y0_KM, SAT_B_Y0_KM]
        .iter()
        .zip([true, false])
        .map(|(&y0, with_modem)| {
            ContactService::compute(contact_request(y0, with_modem), &[], ctx.clone())
                .expect("direct contact compute should succeed")
                .windows
        })
        .collect();

    let capacities = vec![StationCapacity::from_terminal(&ground_terminal())];
    let schedule = GreedyPriorityScheduler::new()
        .schedule(&opportunities, &capacities)
        .expect("schedule should succeed");
    let metrics =
        ScheduleMetrics::compute(&schedule, &capacities, SPAN).expect("metrics should compute");
    EnginePipelineRun {
        windows,
        opportunities,
        schedule,
        metrics,
    }
}

/// MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): (i)
/// identical inputs give PartialEq-equal Schedules with
/// to_bits-identical f64 fields across two runs AND across 10 seeded
/// permutations of the opportunity list (the total-order sort restores
/// the frozen processing order); (ii) an engine-backed batch run
/// repeated twice is bit-identical end to end — windows,
/// opportunities, schedule, and metrics.
#[test]
fn deterministic_replay_and_permutation_stability() {
    // (i) Seeded random cases: replay + permutation stability.
    let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
    for case_index in 0..20 {
        let case = random_case(&mut rng);
        let scheduler = if case_index % 2 == 0 {
            GreedyPriorityScheduler::new()
        } else {
            GreedyPriorityScheduler::with_trimming(32.0).expect("floor 32")
        };
        let baseline = scheduler
            .schedule(&case.opportunities, &case.stations)
            .expect("baseline schedule");
        let replay = scheduler
            .schedule(&case.opportunities, &case.stations)
            .expect("replay schedule");
        assert_schedules_bit_identical(&baseline, &replay);

        let mut shuffled = case.opportunities.clone();
        for _ in 0..10 {
            shuffle(&mut rng, &mut shuffled);
            let permuted = scheduler
                .schedule(&shuffled, &case.stations)
                .expect("permuted schedule");
            assert_schedules_bit_identical(&baseline, &permuted);
        }
    }

    // (ii) Engine-backed end-to-end bit-identical replay.
    let first = engine_pipeline();
    let second = engine_pipeline();
    let (windows_a, opportunities_a, schedule_a, metrics_a) = (
        &first.windows,
        &first.opportunities,
        &first.schedule,
        &first.metrics,
    );
    let (windows_b, opportunities_b, schedule_b, metrics_b) = (
        &second.windows,
        &second.opportunities,
        &second.schedule,
        &second.metrics,
    );

    assert_eq!(windows_a.len(), windows_b.len());
    for (pair_index, (wa, wb)) in windows_a.iter().zip(windows_b).enumerate() {
        assert_eq!(wa.len(), wb.len(), "pair {pair_index} window count");
        assert!(!wa.is_empty(), "pair {pair_index} must produce windows");
        for (i, (x, y)) in wa.iter().zip(wb).enumerate() {
            for (u, v) in [
                (x.start_epoch_et(), y.start_epoch_et()),
                (x.end_epoch_et(), y.end_epoch_et()),
                (x.duration_s(), y.duration_s()),
            ] {
                assert_eq!(u.to_bits(), v.to_bits(), "pair {pair_index} window {i}");
            }
            assert_eq!(
                x.tca_epoch_et().map(f64::to_bits),
                y.tca_epoch_et().map(f64::to_bits),
                "pair {pair_index} window {i} tca epoch"
            );
            assert_eq!(
                x.tca_range_km().map(f64::to_bits),
                y.tca_range_km().map(f64::to_bits),
                "pair {pair_index} window {i} tca range"
            );
        }
    }
    assert!(!opportunities_a.is_empty());
    assert_opportunities_bit_identical(opportunities_a, opportunities_b);
    assert!(
        !schedule_a.contacts.is_empty(),
        "the contention fixture must place a contact"
    );
    assert_schedules_bit_identical(schedule_a, schedule_b);

    assert_eq!(metrics_a, metrics_b, "metrics must be PartialEq-equal");
    assert_eq!(
        metrics_a.satisfied_fraction.to_bits(),
        metrics_b.satisfied_fraction.to_bits()
    );
    for (x, y) in metrics_a
        .station_utilization
        .iter()
        .zip(&metrics_b.station_utilization)
    {
        assert_eq!(x.busy_s.to_bits(), y.busy_s.to_bits());
        assert_eq!(x.utilization.to_bits(), y.utilization.to_bits());
    }
    for (x, y) in metrics_a
        .spacecraft_volume
        .iter()
        .zip(&metrics_b.spacecraft_volume)
    {
        assert_eq!(
            x.scheduled_volume_bits.to_bits(),
            y.scheduled_volume_bits.to_bits()
        );
    }
}

// ---------------------------------------------------------------------------
// (4) MILESTONE KEY TEST: closed-form utilization arithmetic
// ---------------------------------------------------------------------------

/// Hand-built contact whose busy interval equals its contact interval
/// (zero setup/teardown) with the volume set directly.
fn hand_contact(
    spacecraft_id: &str,
    station_id: &str,
    antenna_index: usize,
    busy_start_et_s: f64,
    busy_end_et_s: f64,
    scheduled_volume_bits: f64,
) -> ScheduledContact {
    ScheduledContact {
        spacecraft_id: spacecraft_id.to_string(),
        station_id: station_id.to_string(),
        antenna_index,
        start_et_s: busy_start_et_s,
        end_et_s: busy_end_et_s,
        busy_start_et_s,
        busy_end_et_s,
        trimmed: false,
        mean_rate_bps: 1.0e6,
        peak_rate_bps: 1.0e6,
        priority: 1.0,
        scheduled_volume_bits,
    }
}

/// MILESTONE KEY TEST (exact, dyadic): a hand-built dyadic schedule
/// against `ScheduleMetrics::compute` — `busy_s` (horizon clipping
/// included), `utilization` (per-antenna normalization), the
/// `satisfied_fraction`, the `conflict_count`, and the sorted
/// per-spacecraft volumes (a rejected-only spacecraft present at zero)
/// are all exact.
#[test]
fn utilization_arithmetic_closed_form() {
    // Horizon (0, 8192); station A (2 antennas) with busy [0, 1024] and
    // [512, 1536] on DIFFERENT antennas (cross-antenna time overlap is
    // fine); station B (1 antenna) with busy [8000, 8400] clipped to
    // [8000, 8192] = exactly 192 s.
    let schedule = Schedule {
        contacts: vec![
            hand_contact("sc-b", "A", 0, 0.0, 1024.0, 4096.0),
            hand_contact("sc-b", "A", 1, 512.0, 1536.0, 2048.0),
            hand_contact("sc-c", "B", 0, 8000.0, 8400.0, 128.0),
        ],
        rejected: vec![RejectedOpportunity {
            opportunity: hand_opportunity("sc-a", 0.0, 64.0, 1.0e6, 1.0),
            reason: RejectionReason::NoFreeAntenna,
        }],
    };
    // The rejected opportunity names station "gs" via the shared
    // helper; metrics only requires CONTACT stations to resolve, so the
    // station list carries A and B.
    let stations = [
        StationCapacity {
            station_id: "A".to_string(),
            antenna_count: 2,
            setup_s: 0.0,
            teardown_s: 0.0,
        },
        StationCapacity {
            station_id: "B".to_string(),
            antenna_count: 1,
            setup_s: 0.0,
            teardown_s: 0.0,
        },
    ];

    let metrics = ScheduleMetrics::compute(&schedule, &stations, (0.0, 8192.0))
        .expect("metrics should compute");

    assert_eq!(metrics.scheduled_count, 3);
    assert_eq!(metrics.rejected_count, 1);
    // 3 / 4 = 0.75, exact in f64.
    assert_eq!(metrics.satisfied_fraction.to_bits(), 0.75f64.to_bits());
    assert_eq!(metrics.conflict_count, 1);

    // Station rows in INPUT order, exact dyadic arithmetic.
    assert_eq!(metrics.station_utilization.len(), 2);
    let a = &metrics.station_utilization[0];
    assert_eq!(a.station_id, "A");
    assert_eq!(a.scheduled_contacts, 2);
    assert_eq!(a.busy_s.to_bits(), 2048.0f64.to_bits());
    // 2048 / (2 * 8192) = 0.125 exactly.
    assert_eq!(a.utilization.to_bits(), 0.125f64.to_bits());
    let b = &metrics.station_utilization[1];
    assert_eq!(b.station_id, "B");
    assert_eq!(b.scheduled_contacts, 1);
    // Horizon clipping: min(8400, 8192) - max(8000, 0) = 192 exactly.
    assert_eq!(b.busy_s.to_bits(), 192.0f64.to_bits());
    // 192 / (1 * 8192) = 0.0234375 exactly.
    assert_eq!(b.utilization.to_bits(), 0.023_437_5f64.to_bits());

    // Per-spacecraft volumes sorted ascending; the rejected-only sc-a
    // is present with an all-zero row.
    assert_eq!(
        metrics.spacecraft_volume,
        vec![
            SpacecraftVolume {
                spacecraft_id: "sc-a".to_string(),
                scheduled_contacts: 0,
                scheduled_volume_bits: 0.0,
            },
            SpacecraftVolume {
                spacecraft_id: "sc-b".to_string(),
                scheduled_contacts: 2,
                scheduled_volume_bits: 6144.0,
            },
            SpacecraftVolume {
                spacecraft_id: "sc-c".to_string(),
                scheduled_contacts: 1,
                scheduled_volume_bits: 128.0,
            },
        ]
    );
}

// ---------------------------------------------------------------------------
// (5) End-to-end: batch -> schedule -> gated simulation
// ---------------------------------------------------------------------------

/// End-to-end C8 composition (exact, dyadic): `ContactBatchService`
/// over 2 spacecraft x 1 terminal with the SPICE stub, row-major item
/// order — every item Ok, opportunities non-empty with epochs bit-equal
/// to per-pair `ContactService::compute` runs and mean/peak bit-equal
/// to a test-side recompute of the FROZEN derivation rule (inclusive
/// membership, arithmetic mean, `f64::max` fold, modem-absent
/// fallback); the greedy schedule places sat-a whole and rejects sat-b
/// (real contention); feeding the winner's scheduled contact epochs
/// into `CommsDataFlowRequest.schedule` is (a) bit-identical to
/// `schedule: None` across every telemetry channel and summary field
/// (the winner's untrimmed contact IS the RF window; a full-span
/// schedule likewise), and (b) a dyadic sub-interval schedule drains
/// exactly the closed-form volume over scheduled INTERSECT closed grid
/// samples.
#[test]
fn end_to_end_batch_schedule_and_gated_simulation() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    // Batch over the contention items (row-major: sat-a then sat-b over
    // the single terminal).
    let response =
        ContactBatchService::run(contention_items(), ctx.clone()).expect("batch should succeed");
    assert_eq!(response.results.len(), 2);
    assert_eq!(response.success_count(), 2);
    assert_eq!(response.failure_count(), 0);

    let mut opportunities = Vec::new();
    for (index, (result, (y0, with_modem, expected_id))) in response
        .results
        .iter()
        .zip([(SAT_A_Y0_KM, true, "sat-a"), (SAT_B_Y0_KM, false, "sat-b")])
        .enumerate()
    {
        let item = match result {
            ContactBatchItemResult::Ok(item) => item,
            ContactBatchItemResult::Err(e) => panic!("item {index} should succeed: {e}"),
        };
        // Row-major item order preserved.
        assert_eq!(item.spacecraft_id, expected_id, "item {index} id");
        assert_eq!(item.station_id, "gs", "item {index} station");
        assert!(!item.opportunities.is_empty(), "item {index} opportunities");

        // Direct per-pair oracle: identical request through the C2
        // contact service; epochs bit-equal, mean/peak recomputed
        // through the FROZEN derivation rule.
        let direct = ContactService::compute(contact_request(y0, with_modem), &[], ctx.clone())
            .expect("direct compute should succeed");
        assert_eq!(direct.windows.len(), 1, "item {index}: one flyby pass");
        assert_eq!(item.opportunities.len(), direct.windows.len());
        for (opportunity, window) in item.opportunities.iter().zip(&direct.windows) {
            assert_eq!(
                opportunity.start_et_s.to_bits(),
                window.start_epoch_et().to_bits()
            );
            assert_eq!(
                opportunity.end_et_s.to_bits(),
                window.end_epoch_et().to_bits()
            );
            let rates: Vec<f64> = direct
                .series
                .iter()
                .filter(|s| {
                    s.t_et_s >= window.start_epoch_et() && s.t_et_s <= window.end_epoch_et()
                })
                .map(|s| s.achieved_info_rate_bps.unwrap_or(BIT_RATE_BPS))
                .collect();
            assert!(!rates.is_empty(), "item {index}: in-window samples");
            let peak = rates.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mean = (rates.iter().sum::<f64>() / rates.len() as f64).min(peak);
            assert_eq!(opportunity.mean_rate_bps.to_bits(), mean.to_bits());
            assert_eq!(opportunity.peak_rate_bps.to_bits(), peak.to_bits());
            if !with_modem {
                // The FROZEN modem-absent fallback: every sample rate is
                // the raw information bit rate.
                assert_eq!(opportunity.mean_rate_bps.to_bits(), BIT_RATE_BPS.to_bits());
                assert_eq!(opportunity.peak_rate_bps.to_bits(), BIT_RATE_BPS.to_bits());
            }
        }
        opportunities.extend(item.opportunities.iter().cloned());
    }

    // Real contention: the two single-terminal passes overlap in time.
    assert!(
        opportunities[1].start_et_s < opportunities[0].end_et_s
            && opportunities[0].start_et_s < opportunities[1].end_et_s,
        "the fixture passes must overlap"
    );

    // Greedy schedule against the terminal capacity (1 antenna, zero
    // gaps): sat-a (priority 2.0) wins whole, sat-b rejected.
    let capacities = vec![StationCapacity::from_terminal(&ground_terminal())];
    assert_eq!(capacities[0].antenna_count, 1);
    let schedule = GreedyPriorityScheduler::new()
        .schedule(&opportunities, &capacities)
        .expect("schedule should succeed");
    assert_eq!(schedule.contacts.len(), 1);
    assert_eq!(schedule.rejected.len(), 1);
    let winner = &schedule.contacts[0];
    assert_eq!(winner.spacecraft_id, "sat-a");
    assert!(!winner.trimmed);
    assert_eq!(schedule.rejected[0].opportunity.spacecraft_id, "sat-b");
    assert_eq!(schedule.rejected[0].reason, RejectionReason::NoFreeAntenna);

    // (a) The winner's scheduled contact epochs fed into the C8
    // schedule gate: the untrimmed contact IS the RF-feasible window,
    // so the gated run is bit-identical to `schedule: None`; a schedule
    // covering the whole source span likewise.
    let baseline = simulate(None);
    assert_eq!(baseline.windows.len(), 1, "one raw RF window");
    assert!(
        baseline.summary.total_downlinked_bits > 0.0,
        "non-vacuous: the pass must drain data"
    );
    // The winner's epochs bit-equal the simulation's raw window (the C4
    // freeze: windows are modem-independent).
    assert_eq!(
        winner.start_et_s.to_bits(),
        baseline.windows[0].start_epoch_et().to_bits()
    );
    assert_eq!(
        winner.end_et_s.to_bits(),
        baseline.windows[0].end_epoch_et().to_bits()
    );
    let winner_gated = simulate(Some(vec![(winner.start_et_s, winner.end_et_s)]));
    assert_responses_bit_identical(&baseline, &winner_gated);
    let full_span = simulate(Some(vec![SPAN]));
    assert_responses_bit_identical(&baseline, &full_span);

    // (b) A dyadic sub-interval schedule strictly inside the window:
    // the drain gate is scheduled INTERSECT closed, so exactly the five
    // grid samples 384, 448, 512, 576, 640 drain — the closed-form
    // volume 5 * BIT_RATE_BPS * STEP_S, exact.
    const SCHED: (f64, f64) = (384.0, 640.0);
    let window = &baseline.windows[0];
    assert!(
        window.start_epoch_et() < SCHED.0 && SCHED.1 < window.end_epoch_et(),
        "the sub-interval must sit strictly inside the RF window [{}, {}]",
        window.start_epoch_et(),
        window.end_epoch_et()
    );
    let gated = simulate(Some(vec![SCHED]));

    // The response windows stay the RAW RF-feasible windows.
    assert_eq!(gated.windows.len(), 1);
    assert_eq!(
        gated.windows[0].start_epoch_et().to_bits(),
        window.start_epoch_et().to_bits()
    );
    assert_eq!(
        gated.windows[0].end_epoch_et().to_bits(),
        window.end_epoch_et().to_bits()
    );
    assert_eq!(gated.summary.pass_count, 1);

    let telemetry = &gated.telemetry;
    let n = telemetry.len();
    let mut draining_steps = 0usize;
    let mut rf_only = 0usize;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        assert_eq!(telemetry.times_s[i].to_bits(), t_i.to_bits(), "grid time");
        let scheduled = t_i >= SCHED.0 && t_i <= SCHED.1;
        // The composed drain-eligibility gate (the schedule is strictly
        // inside the window, so the intersection is exactly [c, d]).
        assert_eq!(telemetry.link_closed[i], scheduled, "link_closed[{i}]");
        if scheduled && i < n - 1 {
            draining_steps += 1;
        }
        if in_any_window(&gated.windows, t_i) && !scheduled {
            rf_only += 1;
            assert_eq!(
                telemetry.downlink_rate_bps[i], 0.0,
                "RF-closed but unscheduled sample {i} must not drain"
            );
        }
    }
    assert_eq!(draining_steps, 5, "dyadic schedule step count");
    assert!(
        rf_only >= 2,
        "non-vacuous: {rf_only} RF-closed-but-unscheduled samples"
    );
    assert_eq!(
        gated.summary.total_downlinked_bits.to_bits(),
        (draining_steps as f64 * BIT_RATE_BPS * STEP_S).to_bits(),
        "downlinked total must equal drain_rate * dt * draining steps exactly"
    );

    // The schedule never touches the RF chain: the margin channel is
    // bit-identical to the unscheduled run.
    assert_eq!(
        telemetry.margin_db.len(),
        baseline.telemetry.margin_db.len()
    );
    for (i, (x, y)) in telemetry
        .margin_db
        .iter()
        .zip(&baseline.telemetry.margin_db)
        .enumerate()
    {
        assert_eq!(x.to_bits(), y.to_bits(), "margin_db sample {i}");
    }
}

// ---------------------------------------------------------------------------
// (6) Batch isolation, order preservation, and the oversize guard
// ---------------------------------------------------------------------------

/// One invalid middle item (failing request validation with a NaN
/// closure threshold) is captured as `Err` while its neighbors succeed;
/// order is preserved; the success/failure counts are correct; and an
/// oversized batch is rejected whole with the frozen "exceeds the
/// supported limit" message.
#[test]
fn batch_isolation_and_order_public() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let mut bad_request = contact_request(SAT_B_Y0_KM, false);
    bad_request.closure_threshold_db = f64::NAN;
    let items = vec![
        ContactBatchItem {
            spacecraft_id: "sc-0".to_string(),
            priority: 1.0,
            request: contact_request(SAT_A_Y0_KM, false),
        },
        ContactBatchItem {
            spacecraft_id: "sc-1".to_string(),
            priority: 2.0,
            request: bad_request,
        },
        ContactBatchItem {
            spacecraft_id: "sc-2".to_string(),
            priority: 3.0,
            request: contact_request(SAT_B_Y0_KM, false),
        },
    ];
    let response = ContactBatchService::run(items, ctx.clone()).expect("batch should succeed");

    assert_eq!(response.results.len(), 3);
    assert_eq!(response.success_count(), 2);
    assert_eq!(response.failure_count(), 1);
    match &response.results[1] {
        ContactBatchItemResult::Err(e) => {
            let message = e.to_string();
            assert!(
                message.contains("closure_threshold_db"),
                "the captured error must name the offending field: {message}"
            );
        }
        ContactBatchItemResult::Ok(_) => panic!("the middle item must fail"),
    }
    for (index, expected_id) in [(0usize, "sc-0"), (2usize, "sc-2")] {
        match &response.results[index] {
            ContactBatchItemResult::Ok(item) => {
                assert_eq!(item.spacecraft_id, expected_id, "item {index} id");
                assert_eq!(item.station_id, "gs", "item {index} station");
                assert!(!item.opportunities.is_empty(), "item {index}");
            }
            ContactBatchItemResult::Err(e) => panic!("item {index} should succeed: {e}"),
        }
    }

    // The oversize guard rejects the whole batch loudly.
    let oversized = vec![
        ContactBatchItem {
            spacecraft_id: "sc".to_string(),
            priority: 1.0,
            request: contact_request(SAT_A_Y0_KM, false),
        };
        MAX_CONTACT_BATCH_SIZE + 1
    ];
    let err = ContactBatchService::run(oversized, ctx).expect_err("oversized batch must fail");
    assert!(
        err.to_string().contains("exceeds the supported limit"),
        "oversize message: {err}"
    );
}

// ---------------------------------------------------------------------------
// (7) Re-export reachability
// ---------------------------------------------------------------------------

/// Every new C8 pub item is importable at BOTH its deep module path
/// (`native_core::comms::scheduling::...`) and the curated comms root
/// re-export (`native_core::comms::...`), with identity coercions
/// proving the paths name the SAME items; the `GroundTerminalSpec`
/// capacity getters/builders and `CommsDataFlowRequest.schedule` are
/// reachable; `MAX_CONTACT_BATCH_SIZE` equals 1000 at every path.
#[test]
fn c8_reexports_reachable() {
    use native_core::comms;

    // scheduling/opportunity.rs: comms root, scheduling root, deep path.
    let _: fn(comms::ContactOpportunity) -> comms::scheduling::ContactOpportunity = |x| x;
    let _: fn(
        comms::scheduling::ContactOpportunity,
    ) -> comms::scheduling::opportunity::ContactOpportunity = |x| x;

    // scheduling/scheduler.rs family.
    let _: fn(comms::StationCapacity) -> comms::scheduling::scheduler::StationCapacity = |x| x;
    let _: fn(comms::RejectionReason) -> comms::scheduling::scheduler::RejectionReason = |x| x;
    let _: fn(comms::ScheduledContact) -> comms::scheduling::scheduler::ScheduledContact = |x| x;
    let _: fn(comms::RejectedOpportunity) -> comms::scheduling::scheduler::RejectedOpportunity =
        |x| x;
    let _: fn(comms::Schedule) -> comms::scheduling::scheduler::Schedule = |x| x;
    let _: fn(
        comms::GreedyPriorityScheduler,
    ) -> comms::scheduling::scheduler::GreedyPriorityScheduler = |x| x;
    let _: fn(comms::GreedyPriorityScheduler) -> comms::scheduling::GreedyPriorityScheduler = |x| x;
    // The strategy trait is pub, object-safe, and the same item at both
    // paths (a Box of one dyn type only coerces to itself).
    let _: fn(
        Box<dyn comms::ContactScheduler>,
    ) -> Box<dyn comms::scheduling::scheduler::ContactScheduler> = |x| x;

    // scheduling/metrics.rs family.
    let _: fn(comms::ScheduleMetrics) -> comms::scheduling::metrics::ScheduleMetrics = |x| x;
    let _: fn(comms::StationUtilization) -> comms::scheduling::metrics::StationUtilization = |x| x;
    let _: fn(comms::SpacecraftVolume) -> comms::scheduling::metrics::SpacecraftVolume = |x| x;

    // scheduling/batch.rs family.
    let _: fn(comms::ContactBatchItem) -> comms::scheduling::batch::ContactBatchItem = |x| x;
    let _: fn(comms::ContactBatchItemResult) -> comms::scheduling::batch::ContactBatchItemResult =
        |x| x;
    let _: fn(comms::ContactBatchResponse) -> comms::scheduling::batch::ContactBatchResponse =
        |x| x;
    let _: fn(comms::ContactItemResponse) -> comms::scheduling::ContactItemResponse = |x| x;
    let _: fn(
        comms::scheduling::ContactItemResponse,
    ) -> comms::scheduling::batch::ContactItemResponse = |x| x;
    let _ = comms::ContactBatchService;
    let _ = comms::scheduling::ContactBatchService;
    let _ = comms::scheduling::batch::ContactBatchService;

    // The frozen derivation fn at all three paths (one fn item).
    type OpportunitiesFn = fn(
        &str,
        &str,
        f64,
        &[AccessPass],
        &[native_core::comms::ContactSamplePoint],
        f64,
    ) -> Vec<comms::ContactOpportunity>;
    // The three coercions only compile when each path names a fn item
    // with the identical signature; calling through the root path
    // exercises it.
    let root: OpportunitiesFn = comms::opportunities_from_windows;
    let _module_root: OpportunitiesFn = comms::scheduling::opportunities_from_windows;
    let _deep: OpportunitiesFn = comms::scheduling::batch::opportunities_from_windows;
    assert!(root("sc", "gs", 1.0, &[], &[], 1.0e6).is_empty());

    // The batch cap: 1000 at every path.
    assert_eq!(comms::MAX_CONTACT_BATCH_SIZE, 1000);
    assert_eq!(
        comms::MAX_CONTACT_BATCH_SIZE,
        comms::scheduling::MAX_CONTACT_BATCH_SIZE
    );
    assert_eq!(
        comms::MAX_CONTACT_BATCH_SIZE,
        comms::scheduling::batch::MAX_CONTACT_BATCH_SIZE
    );

    // Stable rejection-reason transport ids.
    assert_eq!(
        comms::RejectionReason::NoFreeAntenna.as_str(),
        "no_free_antenna"
    );
    assert_eq!(
        comms::RejectionReason::SpacecraftBusy.as_str(),
        "spacecraft_busy"
    );
    assert_eq!(
        comms::RejectionReason::TrimBelowFloor.as_str(),
        "trim_below_floor"
    );

    // GroundTerminalSpec capacity builders/getters (defaults 1 / 0 / 0;
    // explicit values echo; StationCapacity::from_terminal reads them).
    let plain = GroundTerminalSpec::new(
        GroundStationSpec::new("d0", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid"),
    );
    assert_eq!(plain.antenna_count(), 1);
    assert_eq!(plain.setup_s().to_bits(), 0.0f64.to_bits());
    assert_eq!(plain.teardown_s().to_bits(), 0.0f64.to_bits());
    let terminal = GroundTerminalSpec::new(
        GroundStationSpec::new("d1", 10.0, 20.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid"),
    )
    .with_antenna_count(2)
    .expect("antenna count 2")
    .with_setup_teardown_s(30.0, 45.0)
    .expect("setup/teardown");
    assert_eq!(terminal.antenna_count(), 2);
    assert_eq!(terminal.setup_s().to_bits(), 30.0f64.to_bits());
    assert_eq!(terminal.teardown_s().to_bits(), 45.0f64.to_bits());
    let capacity = StationCapacity::from_terminal(&terminal);
    assert_eq!(capacity.station_id, "d1");
    assert_eq!(capacity.antenna_count, 2);
    capacity.validate().expect("terminal-derived capacity");

    // CommsDataFlowRequest.schedule is a pub field, and the request
    // type is the same item at the comms root and the deep path.
    let _: fn(comms::CommsDataFlowRequest) -> comms::simulation::service::CommsDataFlowRequest =
        |x| x;
    let request = simulation_request(Some(vec![(0.0, 1.0)]));
    assert_eq!(request.schedule, Some(vec![(0.0, 1.0)]));
    let ungated = simulation_request(None);
    assert_eq!(ungated.schedule, None);
}
