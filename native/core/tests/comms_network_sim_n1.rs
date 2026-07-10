//! N1 2-node network-simulation public-API integration tests.
//!
//! OWNER: P3-network-sim-service. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards
//! the re-export wiring of the N1 sim layer (`NetworkChannelRequest`,
//! `NetworkDataFlowRequest`, `NetworkDataFlowResponse`,
//! `NetworkDataFlowSummary`, `DirectedFlowTotals`,
//! `DirectedChannelReport`, `NetworkDataFlowService`) and its
//! composition with the landed C2 contact engine (real Context/SPICE
//! fixtures following the `comms_dataflow_c6.rs` patterns).
//!
//! ORACLES (the P3 contract; FROZEN in `comms/network/sim.rs`):
//! - uplink-only fill closed form: constant ground generation, constant
//!   uplink rate, known windows — `delivered ==` the sum over closed
//!   steps of `bits_per_step(rate * (1 - FER) * ovh, dt)`, the store
//!   fill rises accordingly, EXACT `==` conservation;
//! - simultaneous FDD up+down: BOTH per-direction conservation
//!   identities exact, and the downlink series is unaffected by the
//!   uplink's presence;
//! - half-duplex time-share on one window (share 0.5): each
//!   direction's per-step cap `== bits_per_step(rate, dt / 2)`,
//!   conservation exact;
//! - per-direction schedule gating;
//! - validation rejections: mismatched spans, `HalfDuplex` with one
//!   direction, wrong per-direction link directions;
//! - bit-identical replay: simulate twice, assert response equality
//!   with `==`.
//!
//! Fixtures are self-contained copies of the `comms_dataflow_c6.rs`
//! idiom: a per-file `SpiceBackend` stub with identity `sxform` (ECEF
//! equals J2000), an earth-centered J2000 knotted circular trajectory
//! built from closures, an equatorial `GroundStationSpec`, and X-band
//! chains at BOTH ends (the ground terminal transmits the uplink, the
//! spacecraft receives it). The circular LEO period and span cover
//! THREE station passes; the elevation windows are direction-agnostic
//! (the hugely negative closure threshold makes the link gate
//! non-binding), so both directions see identical RAW windows.

use std::f64::consts::{PI, TAU};

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, GainPattern, GroundTerminalSpec, LinkBudgetRequest, LinkDirection,
        network::{
            BufferCapacity, BufferSpec, DirectedChannelReport, Duplex, NetworkChannelRequest,
            NetworkDataFlowRequest, NetworkDataFlowResponse, NetworkDataFlowService, bits_per_step,
        },
        simulation::profile::DataGenerationProfile,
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
    mission::comms::{
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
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
/// J2000 and the station-pass geometry is a pure function of the orbit
/// phase.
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
// Multi-pass fixture: circular equatorial LEO over an equatorial station
// ---------------------------------------------------------------------------

/// Circular orbit radius, km.
const A_KM: f64 = 7000.0;

/// Orbit period, seconds (pure geometry — no gravity model).
const PERIOD_S: f64 = 6000.0;

/// Evaluation span, TDB `et` seconds: three orbits = three station
/// passes (pass centers near t = 3000, 9000, and 15000 s).
const SPAN: (f64, f64) = (0.0, 18_000.0);

/// Contact-search sample step, seconds (also the FROZEN default march
/// grid).
const STEP_S: f64 = 60.0;

/// Number of samples on the shared grid: `(18000 - 0) / 60 + 1`.
const N_SAMPLES: usize = 301;

/// Information bit rate, bit/s: the modem-absent FROZEN fallback rate
/// of both directions.
const BIT_RATE_BPS: f64 = 2.0e6;

/// Framing overhead factor: the marched rate is
/// `BIT_RATE_BPS * OVERHEAD = 1e6 bit/s`, so a full 60 s step moves
/// exactly 60_000_000 bits (dyadic-exact products).
const OVERHEAD: f64 = 0.5;

/// Constant generation rate, bit/s: `4096 * 60 = 245_760` bits per step
/// exactly.
const GEN_RATE_BPS: f64 = 4096.0;

/// Uplink ground-queue initial stock, bits: large enough that the queue
/// never starves any closed step (~3e9 bits over three passes).
const UPLINK_INITIAL_FILL_BITS: u64 = 1_000_000_000_000;

/// Earth-centered J2000 trajectory with a knot every 60 s of
/// `[0, t_end]` holding the given per-knot state closure.
fn knotted_trajectory(t_end_s: f64, state_at: impl Fn(f64) -> [f64; 6]) -> Trajectory {
    let n_knots = (t_end_s / 60.0) as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&state_at(t));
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

/// Circular equatorial LEO starting at phase `pi` (opposite the
/// station, which sits at lat 0, lon 0 under the identity rotation).
fn circular_trajectory() -> Trajectory {
    let n_rad_s = TAU / PERIOD_S;
    knotted_trajectory(SPAN.1, move |t| {
        let angle = PI + n_rad_s * t;
        let (s, c) = angle.sin_cos();
        [
            A_KM * c,
            A_KM * s,
            0.0,
            -A_KM * n_rad_s * s,
            A_KM * n_rad_s * c,
            0.0,
        ]
    })
}

/// Equatorial ground station (default 5 deg mask) with BOTH an X-band
/// transmit chain (the uplink source) and a receive chain (the downlink
/// sink).
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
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
        .with_transmitters(vec![
            TransmitterSpec::new("gs-tx", 7.15e9, 100.0, 0.0, "dish")
                .expect("ground transmitter should build"),
        ])
        .expect("transmitters should validate")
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

/// Spacecraft with BOTH an X-band transmit chain (the downlink source)
/// and a receive chain (the uplink store).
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
            TransmitterSpec::new("sc-tx", 8.425e9, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "sc-rx",
                "hga",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                0.5,
            )
            .expect("spacecraft receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Modem-free contact search in the given direction over the three-pass
/// span. The hugely negative closure threshold makes the link gate
/// non-binding, so the windows are the station elevation windows in
/// BOTH directions (identical geometry, identical windows).
fn contact(direction: LinkDirection) -> ContactRequest {
    let (transmitter, receiver) = match direction {
        LinkDirection::Downlink => ("sc-tx", "gs-rx"),
        LinkDirection::Uplink => ("gs-tx", "sc-rx"),
        LinkDirection::Crosslink => unreachable!("2-node fixture has no crosslink"),
    };
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: circular_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction,
            transmitter: transmitter.to_string(),
            receiver: receiver.to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: 4.4,
            time_span: SPAN,
            sample_step_s: STEP_S,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        },
        closure_threshold_db: -1.0e6,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

fn finite_buffer(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
        .expect("finite buffer spec should build")
}

fn infinite_buffer(initial_fill_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits)
        .expect("infinite buffer spec should build")
}

/// Uplink direction: SATURATED infinite ground queue (never starves a
/// closed step), roomy finite spacecraft store (never backpressures).
fn uplink_channel() -> NetworkChannelRequest {
    NetworkChannelRequest {
        contact: contact(LinkDirection::Uplink),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
        source_buffer: infinite_buffer(UPLINK_INITIAL_FILL_BITS),
        destination_store: finite_buffer(1 << 50, 0),
        schedule: None,
    }
}

/// Downlink direction: finite spacecraft recorder sized to OVERFLOW in
/// the inter-pass gaps (~2e7 bits generated per gap against a 2^24 bit
/// recorder) and to fully drain during passes, infinite ground sink.
fn downlink_channel() -> NetworkChannelRequest {
    NetworkChannelRequest {
        contact: contact(LinkDirection::Downlink),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
        source_buffer: finite_buffer(1 << 24, 0),
        destination_store: infinite_buffer(0),
        schedule: None,
    }
}

/// Downlink direction with a SATURATED source (huge finite recorder
/// pre-filled with 2^51 bits, zero generation): every closed step moves
/// exactly the capacity — the half-duplex closed-form fixture.
fn saturated_downlink_channel() -> NetworkChannelRequest {
    NetworkChannelRequest {
        contact: contact(LinkDirection::Downlink),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 0.0 },
        source_buffer: finite_buffer(1 << 52, 1 << 51),
        destination_store: infinite_buffer(0),
        schedule: None,
    }
}

fn request(
    downlink: Option<NetworkChannelRequest>,
    uplink: Option<NetworkChannelRequest>,
    duplex: Duplex,
) -> NetworkDataFlowRequest {
    NetworkDataFlowRequest {
        downlink,
        uplink,
        duplex,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
    }
}

fn simulate(request: NetworkDataFlowRequest) -> NetworkDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    NetworkDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// Whether `t` lies inside any window, BOTH endpoints inclusive (the
/// FROZEN closure-gate rule).
fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
    windows
        .iter()
        .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
}

/// The EXACT per-direction conservation identity (u64 `==`, no
/// tolerance): `initial_source_fill + generated == delivered +
/// source_fill_end + dropped` and `delivered == store_fill_end -
/// initial_store_fill`, from the report series' last state-at-sample
/// entries.
fn assert_exact_conservation(
    report: &DirectedChannelReport,
    initial_source_fill: u64,
    initial_store_fill: u64,
    slot: &str,
) {
    let series = &report.series;
    let last = series.source_fill_bits.len() - 1;
    assert_eq!(
        initial_source_fill + series.cumulative_generated_bits[last],
        series.cumulative_delivered_bits[last]
            + series.source_fill_bits[last]
            + series.cumulative_dropped_bits[last],
        "{slot}: initial + generated == delivered + buffered + dropped must hold EXACTLY"
    );
    assert_eq!(
        series.cumulative_delivered_bits[last],
        series.destination_fill_bits[last] - initial_store_fill,
        "{slot}: delivered == store fill rise must hold EXACTLY"
    );
}

// ---------------------------------------------------------------------------
// (n1-t1) MILESTONE KEY TEST: uplink-only fill closed form
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle, EXACT integer `==`): constant
/// ground generation, constant modem-free uplink rate, saturated ground
/// queue — `delivered ==` (number of closed non-final samples) times
/// `bits_per_step(BIT_RATE_BPS * OVERHEAD, STEP_S)`, the spacecraft
/// store fill rises by exactly that amount, per-step transfers equal
/// the cap on closed steps and 0 elsewhere, and the conservation
/// identity holds exactly.
#[test]
fn uplink_only_fill_matches_closed_form() {
    let response = simulate(request(None, Some(uplink_channel()), Duplex::Fdd));

    assert!(response.downlink.is_none(), "no downlink was requested");
    assert!(
        response.summary.downlink.is_none(),
        "no downlink summary either"
    );
    let report = response.uplink.as_ref().expect("uplink report");
    let n = response.times_s.len();
    assert_eq!(n, N_SAMPLES, "the shared single-home grid count");
    assert_eq!(response.summary.sample_count, n);
    assert!(
        report.windows.len() >= 3,
        "expected at least 3 passes, got {}",
        report.windows.len()
    );

    // Grid times: start + i * dt as the PRODUCT, bit-exact.
    for (i, &t) in response.times_s.iter().enumerate() {
        assert_eq!(
            t.to_bits(),
            (SPAN.0 + i as f64 * STEP_S).to_bits(),
            "sample {i} grid time"
        );
    }

    // Channel columns: the modem-free FROZEN fallback rate scaled by
    // the overhead factor on every sample; the drain gate is RAW window
    // membership (no schedule), both endpoints inclusive.
    let mut closed_steps = 0u64;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        let closed = in_any_window(&report.windows, t_i);
        assert_eq!(report.closed[i], closed, "sample {i} gate");
        assert_eq!(
            report.rate_bps[i].to_bits(),
            (BIT_RATE_BPS * OVERHEAD).to_bits(),
            "sample {i} rate"
        );
        if closed && i < n - 1 {
            closed_steps += 1;
        }
    }
    assert!(closed_steps > 0, "the fixture must close during passes");
    assert_eq!(report.margin_db.len(), n, "margin column on the sim grid");

    // Closed forms (EXACT integer ==): the saturated queue moves the
    // full capacity every closed step; generation is (n - 1) uniform
    // steps.
    let cap_bits = bits_per_step(BIT_RATE_BPS * OVERHEAD, STEP_S).expect("cap should compute");
    assert_eq!(cap_bits, 60_000_000, "dyadic-exact fixture cap");
    let series = &report.series;
    let last = n - 1;
    for i in 0..n {
        let expected = if i < last && report.closed[i] {
            cap_bits
        } else {
            0
        };
        assert_eq!(
            series.transferred_bits_step[i], expected,
            "step {i} transfer"
        );
    }
    let expected_delivered = closed_steps * cap_bits;
    assert_eq!(series.cumulative_delivered_bits[last], expected_delivered);
    assert_eq!(
        series.destination_fill_bits[last], expected_delivered,
        "the store fill rises by exactly the delivered volume"
    );
    let gen_step_bits = bits_per_step(GEN_RATE_BPS, STEP_S).expect("generation should compute");
    assert_eq!(
        series.cumulative_generated_bits[last],
        last as u64 * gen_step_bits,
        "constant-rate generation closed form"
    );
    assert_eq!(
        series.cumulative_dropped_bits[last], 0,
        "an infinite ground queue never drops"
    );
    assert_exact_conservation(report, UPLINK_INITIAL_FILL_BITS, 0, "uplink");

    // The store fill is non-decreasing (v1 has no onboard consumption).
    for i in 1..n {
        assert!(
            series.destination_fill_bits[i] >= series.destination_fill_bits[i - 1],
            "store fill must not decrease at sample {i}"
        );
    }

    // Summary totals mirror the series' last entries.
    let totals = response.summary.uplink.expect("uplink totals");
    assert_eq!(totals.delivered_bits, expected_delivered);
    assert_eq!(
        totals.generated_bits,
        series.cumulative_generated_bits[last]
    );
    assert_eq!(totals.dropped_bits, 0);
    assert_eq!(totals.source_fill_end_bits, series.source_fill_bits[last]);
    assert_eq!(totals.store_fill_end_bits, expected_delivered);
    assert_eq!(totals.pass_count, report.windows.len());
}

// ---------------------------------------------------------------------------
// (n1-t2) MILESTONE KEY TEST: simultaneous FDD up+down
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: under FDD the two directions are independent —
/// the downlink report of a simultaneous up+down run equals the
/// downlink-only run's report EXACTLY (`==`), and BOTH per-direction
/// conservation identities hold exactly (the downlink fixture overflows
/// between passes, so its identity is non-vacuous in the dropped term).
#[test]
fn fdd_directions_are_independent_and_conserve_exactly() {
    let downlink_only = simulate(request(Some(downlink_channel()), None, Duplex::Fdd));
    let both = simulate(request(
        Some(downlink_channel()),
        Some(uplink_channel()),
        Duplex::Fdd,
    ));

    // The downlink series/report is unaffected by the uplink's
    // presence (FDD independence, PartialEq on the whole report).
    assert_eq!(
        both.downlink, downlink_only.downlink,
        "FDD downlink must be independent of the uplink"
    );
    assert_eq!(both.summary.downlink, downlink_only.summary.downlink);
    assert!(downlink_only.uplink.is_none());

    // Non-vacuous downlink scenario: drops between passes AND delivery
    // during passes.
    let down_totals = both.summary.downlink.expect("downlink totals");
    assert!(
        down_totals.dropped_bits > 0,
        "the downlink recorder must overflow between passes"
    );
    assert!(
        down_totals.delivered_bits > 0,
        "the downlink must deliver during passes"
    );
    let up_totals = both.summary.uplink.expect("uplink totals");
    assert!(up_totals.delivered_bits > 0, "the uplink must deliver");

    // EXACT per-direction conservation on both reports.
    let down_report = both.downlink.as_ref().expect("downlink report");
    let up_report = both.uplink.as_ref().expect("uplink report");
    assert_exact_conservation(down_report, 0, 0, "downlink");
    assert_exact_conservation(up_report, UPLINK_INITIAL_FILL_BITS, 0, "uplink");

    // Summary totals mirror the series for both directions.
    let last = both.times_s.len() - 1;
    assert_eq!(
        down_totals.generated_bits,
        down_report.series.cumulative_generated_bits[last]
    );
    assert_eq!(
        down_totals.delivered_bits,
        down_report.series.cumulative_delivered_bits[last]
    );
    assert_eq!(
        down_totals.dropped_bits,
        down_report.series.cumulative_dropped_bits[last]
    );
    assert_eq!(
        up_totals.store_fill_end_bits,
        up_report.series.destination_fill_bits[last]
    );
}

// ---------------------------------------------------------------------------
// (n1-t3) MILESTONE KEY TEST: half-duplex time-share
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: half-duplex with share 0.5 over saturated
/// sources — both directions see identical closed flags (same window
/// geometry both ways), and every both-closed step moves EXACTLY
/// `bits_per_step(rate, dt / 2)` per direction (the FROZEN allocation
/// rule); conservation holds exactly on both directions.
#[test]
fn half_duplex_share_splits_step_time_exactly() {
    let response = simulate(request(
        Some(saturated_downlink_channel()),
        Some(uplink_channel()),
        Duplex::HalfDuplex {
            downlink_share: 0.5,
        },
    ));
    let down_report = response.downlink.as_ref().expect("downlink report");
    let up_report = response.uplink.as_ref().expect("uplink report");
    let n = response.times_s.len();
    let last = n - 1;

    // Same elevation geometry in both directions: identical RAW windows
    // and identical closed flags, so every closed step is BOTH-closed
    // (the dt*share / dt*(1-share) arm of the FROZEN rule).
    assert_eq!(down_report.windows, up_report.windows, "identical windows");
    assert_eq!(down_report.closed, up_report.closed, "identical gates");

    // Each direction's per-step cap is bits_per_step(rate, dt/2)
    // exactly: 1e6 bit/s * 30 s = 30_000_000 bits.
    let half_cap_bits =
        bits_per_step(BIT_RATE_BPS * OVERHEAD, STEP_S / 2.0).expect("half cap should compute");
    assert_eq!(half_cap_bits, 30_000_000, "dyadic-exact fixture half cap");
    let mut closed_steps = 0u64;
    for i in 0..n {
        let expected = if i < last && down_report.closed[i] {
            closed_steps += 1;
            half_cap_bits
        } else {
            0
        };
        assert_eq!(
            down_report.series.transferred_bits_step[i], expected,
            "downlink step {i} transfer"
        );
        assert_eq!(
            up_report.series.transferred_bits_step[i], expected,
            "uplink step {i} transfer"
        );
    }
    assert!(closed_steps > 0, "the fixture must close during passes");
    assert_eq!(
        down_report.series.cumulative_delivered_bits[last],
        closed_steps * half_cap_bits
    );
    assert_eq!(
        up_report.series.cumulative_delivered_bits[last],
        closed_steps * half_cap_bits
    );

    // EXACT conservation, both directions.
    assert_exact_conservation(down_report, 1 << 51, 0, "downlink");
    assert_exact_conservation(up_report, UPLINK_INITIAL_FILL_BITS, 0, "uplink");
}

// ---------------------------------------------------------------------------
// (n1-t4) Per-direction schedule gating
// ---------------------------------------------------------------------------

/// A C8 schedule on ONE direction gates only that direction: the uplink
/// drain-eligibility flags become the scheduled INTERSECT window
/// membership (report windows stay RAW), delivery follows the clipped
/// closed-step count exactly, the downlink is untouched, and an EMPTY
/// schedule closes the uplink gate entirely (zero delivered) while the
/// RAW windows remain.
#[test]
fn schedule_gates_each_direction_independently() {
    let ungated = simulate(request(
        Some(downlink_channel()),
        Some(uplink_channel()),
        Duplex::Fdd,
    ));
    let raw_windows = ungated
        .uplink
        .as_ref()
        .expect("uplink report")
        .windows
        .clone();
    assert!(raw_windows.len() >= 3, "multi-pass fixture");

    // Schedule interval strictly inside the first window: the gate
    // becomes exactly [w0.start, w0.start + 300].
    let w0 = &raw_windows[0];
    let schedule_span = (w0.start_epoch_et(), w0.start_epoch_et() + 300.0);
    assert!(
        schedule_span.1 < w0.end_epoch_et(),
        "fixture geometry: the schedule must clip window 0"
    );
    let mut gated_uplink = uplink_channel();
    gated_uplink.schedule = Some(vec![schedule_span]);
    let gated = simulate(request(
        Some(downlink_channel()),
        Some(gated_uplink),
        Duplex::Fdd,
    ));

    // The downlink is untouched by the uplink's schedule.
    assert_eq!(gated.downlink, ungated.downlink);

    // Uplink report windows stay RAW; the gate surfaces only through
    // the closed flags: membership of the single intersected interval,
    // both endpoints inclusive.
    let report = gated.uplink.as_ref().expect("uplink report");
    assert_eq!(report.windows, raw_windows, "report windows stay RAW");
    let n = gated.times_s.len();
    let last = n - 1;
    let cap_bits = bits_per_step(BIT_RATE_BPS * OVERHEAD, STEP_S).expect("cap should compute");
    let mut closed_steps = 0u64;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        let expected_closed = t_i >= schedule_span.0 && t_i <= schedule_span.1;
        assert_eq!(report.closed[i], expected_closed, "sample {i} gate");
        if expected_closed && i < last {
            closed_steps += 1;
        }
    }
    assert!(closed_steps > 0, "the clipped gate must keep some steps");
    assert_eq!(
        report.series.cumulative_delivered_bits[last],
        closed_steps * cap_bits,
        "delivery follows the clipped gate exactly"
    );
    assert_eq!(
        gated.summary.uplink.expect("uplink totals").pass_count,
        raw_windows.len(),
        "pass_count counts the RAW windows (schedule-independent)"
    );
    assert_exact_conservation(report, UPLINK_INITIAL_FILL_BITS, 0, "uplink");

    // An EMPTY schedule is valid: zero scheduled contact time — the
    // gate is never open, nothing is delivered, windows stay RAW.
    let mut blocked_uplink = uplink_channel();
    blocked_uplink.schedule = Some(Vec::new());
    let blocked = simulate(request(None, Some(blocked_uplink), Duplex::Fdd));
    let report = blocked.uplink.as_ref().expect("uplink report");
    assert!(report.closed.iter().all(|&closed| !closed));
    assert_eq!(
        blocked
            .summary
            .uplink
            .expect("uplink totals")
            .delivered_bits,
        0
    );
    assert_eq!(report.windows, raw_windows, "windows stay RAW");
    assert_exact_conservation(report, UPLINK_INITIAL_FILL_BITS, 0, "uplink");
}

// ---------------------------------------------------------------------------
// (n1-t5) Validation rejections through the public API
// ---------------------------------------------------------------------------

/// The N1 validation rules reject through the public `Validatable`
/// boundary, naming the field: mismatched grids, `HalfDuplex` with a
/// single direction, and wrong per-slot link directions.
#[test]
fn validation_rejections_name_the_field() {
    fn expect_rejects(request: NetworkDataFlowRequest, needles: &[&str]) {
        let err = request
            .validate()
            .expect_err("request should be rejected")
            .to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    // Mismatched spans between the two contacts.
    let mut uplink = uplink_channel();
    uplink.contact.link.time_span = (0.0, 12_000.0);
    expect_rejects(
        request(Some(downlink_channel()), Some(uplink), Duplex::Fdd),
        &["identical time_span"],
    );

    // Mismatched sample steps.
    let mut uplink = uplink_channel();
    uplink.contact.link.sample_step_s = 30.0;
    expect_rejects(
        request(Some(downlink_channel()), Some(uplink), Duplex::Fdd),
        &["identical sample_step_s"],
    );

    // HalfDuplex with a single direction.
    expect_rejects(
        request(
            Some(downlink_channel()),
            None,
            Duplex::HalfDuplex {
                downlink_share: 0.5,
            },
        ),
        &["HalfDuplex", "BOTH directions"],
    );

    // Wrong direction in each slot.
    let mut wrong_down = downlink_channel();
    wrong_down.contact = contact(LinkDirection::Uplink);
    expect_rejects(
        request(Some(wrong_down), None, Duplex::Fdd),
        &["downlink.contact.link.direction"],
    );
    let mut wrong_up = uplink_channel();
    wrong_up.contact = contact(LinkDirection::Downlink);
    expect_rejects(
        request(None, Some(wrong_up), Duplex::Fdd),
        &["uplink.contact.link.direction"],
    );

    // No direction at all.
    expect_rejects(
        request(None, None, Duplex::Fdd),
        &["at least one direction"],
    );
}

// ---------------------------------------------------------------------------
// (n1-t6) MILESTONE KEY TEST: bit-identical replay via the public API
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (determinism): two full simulate calls through
/// public paths only are EQUAL (`==` on the whole `PartialEq` response
/// — every f64 channel, gate flag, window epoch, integer series entry,
/// and summary field).
#[test]
fn simulation_replays_bit_identically_via_public_api() {
    let build = || {
        request(
            Some(downlink_channel()),
            Some(uplink_channel()),
            Duplex::Fdd,
        )
    };
    let first = simulate(build());
    let second = simulate(build());
    assert_eq!(
        first, second,
        "bit-identical replay is a REQUIRED invariant"
    );
    assert!(!first.times_s.is_empty(), "non-vacuous replay");
}
