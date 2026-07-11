//! N1 per-direction `CommsDataFlowService` public-API integration
//! tests.
//!
//! OWNER: P4-c6-per-direction-semantics. This file compiles as a
//! separate crate: only `pub` items of native-core are reachable, so it
//! guards the per-direction routing of `CommsDataFlowService` (the
//! (a2) downlink-only guard removed; uplink ground sources lowered into
//! `NetworkDataFlowService`) against the `CommsTelemetry` /
//! `CommsDataFlowSummary` / response shapes (unchanged except the N1
//! `FlowDirection` marker fixing the fill-channel semantics).
//! The bit-identical downlink/relay regression lock is the untouched
//! `comms_dataflow_c6.rs` / `comms_power_c7.rs` /
//! `comms_scheduling_c8.rs` / `comms_golden_c10.rs` suites.
//!
//! ORACLES (the P4 contract):
//! - an uplink request now VALIDATES and produces the closed-form fill:
//!   `delivered ==` the sum of `bits_per_step` over closed steps,
//!   `recorder_fill_bits` rises, EXACT integer conservation recovered
//!   from the f64 channels with `==`;
//! - backpressure at a full uplink store: the transfer stops exactly,
//!   no drops at the infinite ground queue;
//! - a downlink request reproduces the documented C6 closed forms
//!   exactly (belt-and-braces alongside the untouched c6 suite);
//! - uplink + power rejects with the existing rule (f3) message;
//! - uplink + schedule gates correctly;
//! - a non-whole-bit recorder on uplink rejects (the
//!   `buffer_spec_from_recorder` integer-engine boundary — never
//!   rounds);
//! - bit-identical replay of the uplink path;
//! - the uplink response is marked `FlowDirection::Uplink`, so the
//!   downlink-FIFO `data_latency_series` rejects it LOUDLY (never a
//!   silently mis-dated age); the downlink response stays `Downlink`
//!   and keeps the metric.
//!
//! Fixtures are self-contained copies of the `comms/simulation/service`
//! flyby idiom: a per-file `SpiceBackend` stub with identity `sxform`
//! (ECEF equals J2000), a straight-line flyby pinned 1000 km above an
//! equatorial station with a 30 deg mask (one pass, approximately
//! [253.59, 946.41] s), and X-band chains in BOTH directions (ground
//! transmitter to spacecraft receiver for uplink, the reverse for
//! downlink). The 64 s step is a power of two and all rates are dyadic,
//! so every closed form below is exact in f64 AND lands on whole bits.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        comms::{FlowDirection, backlog_stats, data_latency_series},
        coverage::GroundStationSpec,
    },
    comms::{
        CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, ContactRequest,
        ContactSource, DataGenerationProfile, GainPattern, GroundTerminalSpec, LinkBudgetRequest,
        LinkDirection, network::bits_per_step,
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
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
            TransmitterSpec,
        },
        power::{BatterySpec, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec},
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (the per-file idiom)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity, so ECEF equals
/// J2000 and the flyby geometry has closed forms.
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
        unimplemented!()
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
// Single-pass flyby fixture with chains in BOTH directions
// ---------------------------------------------------------------------------

const GROUND_FREQUENCY_HZ: f64 = 7.15e9;
const SC_FREQUENCY_HZ: f64 = 8.425e9;
const BIT_RATE_BPS: f64 = 2.0e6;
const REQUIRED_EBN0_DB: f64 = 4.4;
const MASK_DEG: f64 = 30.0;

/// Evaluation span / step: 20 samples on the 64 s power-of-two grid.
const SPAN: (f64, f64) = (0.0, 1216.0);
const STEP_S: f64 = 64.0;

/// Ground-queue generation rate, bit/s: STRICTLY above the 2e6 bit/s
/// link rate, so the uplink queue never starves during the pass and
/// every closed step transfers the full per-step link capacity — the
/// closed-form `delivered == closed_steps * bits_per_step(rate, dt)`.
const UPLINK_GEN_RATE_BPS: f64 = 4.0e6;

/// Flyby geometry: `y(t) = -3000 + 5 t` km with x pinned 1000 km above
/// the station; the 30 deg mask window is approximately
/// [253.59, 946.41] s — in-window grid samples i = 4..=14 (11 samples,
/// all strictly before the final sample).
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;

fn gaussian(peak_gain_dbi: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad: 0.02,
    }
}

/// Equatorial station (30 deg mask) with BOTH a transmit chain
/// (`gs-tx`, the uplink source) and a receive chain (`gs-rx`, the
/// downlink sink) on one dish.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![
            AntennaSpec::new(
                "dish",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(60.0),
                Polarization::Rhcp,
            )
            .expect("ground antenna should build"),
        ])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("gs-tx", GROUND_FREQUENCY_HZ, 100.0, 0.0, "dish")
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

/// Spacecraft subsystem with BOTH a transmit chain (`sc-tx`, the
/// downlink source) and a receive chain (`sc-rx`, the uplink sink) on
/// one HGA.
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(40.0),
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

/// Straight-line flyby: position `[7378.137, y0 + vy*t, 0]`, velocity
/// `[0, vy, 0]`, knots every 60 s covering the span.
fn flyby_trajectory() -> Trajectory {
    let n_knots = (1260.0_f64 / 60.0) as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&[
            7378.137,
            FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
            0.0,
            0.0,
            FLYBY_VY_KM_S,
            0.0,
        ]);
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

/// Modem-free contact search over the flyby in the requested direction
/// (the FROZEN direction-appropriate ends: uplink transmits from the
/// ground, downlink from the spacecraft). The hugely negative closure
/// threshold makes the link gate non-binding, so the windows are the
/// 30 deg elevation windows in BOTH directions — one identical pass.
fn contact_request(direction: LinkDirection) -> ContactRequest {
    let (transmitter, receiver) = match direction {
        LinkDirection::Uplink => ("gs-tx", "sc-rx"),
        _ => ("sc-tx", "gs-rx"),
    };
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: flyby_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction,
            transmitter: transmitter.to_string(),
            receiver: receiver.to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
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

/// An UPLINK simulation request: saturating constant ground generation
/// against the given spacecraft store recorder.
fn uplink_request(
    recorder: RecorderSpec,
    schedule: Option<Vec<(f64, f64)>>,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Uplink)),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: UPLINK_GEN_RATE_BPS,
        },
        recorder,
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule,
    }
}

fn simulate(request: CommsDataFlowRequest) -> CommsDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// Whether `t` lies inside any window, BOTH endpoints inclusive (the
/// FROZEN closure-gate rule).
fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
    windows
        .iter()
        .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
}

fn assert_bits_identical(a: &[f64], b: &[f64], channel: &str) {
    assert_eq!(a.len(), b.len(), "channel {channel} length");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "channel {channel} sample {i}: {x} vs {y}"
        );
    }
}

/// Per-step uplink link capacity, whole bits — THE single rounding
/// point of the N1 accounting, exercised through the public seam.
fn link_cap_bits() -> u64 {
    bits_per_step(BIT_RATE_BPS, STEP_S).expect("dyadic capacity should convert")
}

/// Per-step ground generation, whole bits.
fn generated_bits_per_step() -> u64 {
    bits_per_step(UPLINK_GEN_RATE_BPS, STEP_S).expect("dyadic generation should convert")
}

// ---------------------------------------------------------------------------
// (n1-t1) MILESTONE KEY TEST: uplink closed-form fill + exact conservation
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (uplink closed form, `to_bits` tolerance 0 /
/// exact integer `==`): an uplink request VALIDATES and runs — the
/// spacecraft store fills at exactly `bits_per_step(rate, dt)` per
/// closed step (saturating ground generation). Every telemetry channel
/// is recomputed IN THE TEST from ONLY the response windows, the frozen
/// N1 integer march rule, and the request scalars — an independent
/// reimplementation — and asserted exactly. EXACT integer conservation
/// is recovered from the f64 channels with `==` at EVERY sample:
/// `cumulative_downlinked[i] == recorder_fill[i] - recorder_fill[0]`
/// (delivered equals the store delta — the 2-node identity) and
/// `cumulative_dropped[i] == 0` (no drops at the infinite ground
/// queue). The five C7 power channels stay EMPTY.
#[test]
fn uplink_fill_matches_closed_form_with_exact_conservation() {
    let response = simulate(uplink_request(
        RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        None,
    ));
    let telemetry = &response.telemetry;
    let n = telemetry.len();

    assert_eq!(response.windows.len(), 1, "the flyby is a single pass");
    assert_eq!(response.summary.pass_count, 1);
    assert_eq!(response.summary.sample_count, n);
    assert_eq!(n, 20, "the 64 s grid over [0, 1216] s carries 20 samples");
    assert_eq!(telemetry.capacity_bits, 1.0e12);

    // The five C7 power channels stay EMPTY (power rejects on uplink).
    assert!(telemetry.battery_wh.is_empty());
    assert!(telemetry.solar_input_w.is_empty());
    assert!(telemetry.load_w.is_empty());
    assert!(telemetry.transmit_gated.is_empty());
    assert!(telemetry.transmit_gate_events.is_empty());

    // Independent integer reimplementation from the response windows
    // and the request scalars only (the FROZEN N1 march: generation
    // into the infinite ground queue, transfer = min(cap, available,
    // free) per closed step, delivered lands in the store).
    let cap_bits = link_cap_bits();
    let gen_bits = generated_bits_per_step();
    assert!(gen_bits > cap_bits, "generation must saturate the link");

    let (mut queue, mut store, mut gen_cum, mut del_cum) = (0u64, 0u64, 0u64, 0u64);
    let mut closed_steps = 0usize;
    for i in 0..n {
        // Grid time as the PRODUCT (the frozen grid rule): the default
        // grid reproduces the contact grid bit-for-bit.
        let t_i = SPAN.0 + i as f64 * STEP_S;
        assert_eq!(
            telemetry.times_s[i].to_bits(),
            t_i.to_bits(),
            "sample {i} grid time"
        );
        let closed = in_any_window(&response.windows, t_i);
        assert_eq!(telemetry.link_closed[i], closed, "sample {i} gate");

        // State-at-sample channels (exact u64 -> f64: all values are
        // far below 2^53).
        assert_eq!(
            telemetry.recorder_fill_bits[i].to_bits(),
            (store as f64).to_bits(),
            "sample {i} store fill"
        );
        assert_eq!(
            telemetry.cumulative_generated_bits[i].to_bits(),
            (gen_cum as f64).to_bits(),
            "sample {i} cumulative generated"
        );
        assert_eq!(
            telemetry.cumulative_downlinked_bits[i].to_bits(),
            (del_cum as f64).to_bits(),
            "sample {i} cumulative delivered"
        );
        assert_eq!(
            telemetry.cumulative_dropped_bits[i], 0.0,
            "no drops at the infinite ground queue (sample {i})"
        );
        assert_eq!(
            telemetry.generation_rate_bps[i].to_bits(),
            UPLINK_GEN_RATE_BPS.to_bits(),
            "sample {i} generation rate"
        );

        // EXACT conservation recovered from the f64 channels with ==:
        // delivered equals the store delta (the 2-node identity).
        assert_eq!(
            telemetry.cumulative_downlinked_bits[i],
            telemetry.recorder_fill_bits[i] - telemetry.recorder_fill_bits[0],
            "sample {i} conservation: delivered == store delta"
        );

        if i == n - 1 {
            assert_eq!(
                telemetry.downlink_rate_bps[i], 0.0,
                "no step follows the final sample"
            );
            break;
        }
        // The frozen integer step: saturating generation, big store —
        // every closed step transfers the full per-step capacity.
        queue += gen_bits;
        gen_cum += gen_bits;
        let transfer = if closed {
            closed_steps += 1;
            cap_bits.min(queue)
        } else {
            0
        };
        queue -= transfer;
        store += transfer;
        del_cum += transfer;
        assert_eq!(
            telemetry.downlink_rate_bps[i].to_bits(),
            (transfer as f64 / STEP_S).to_bits(),
            "sample {i} achieved transfer rate across the requested link"
        );
        if closed {
            assert_eq!(
                telemetry.downlink_rate_bps[i].to_bits(),
                BIT_RATE_BPS.to_bits(),
                "sample {i} closed step must transfer at the full link rate"
            );
        }
    }

    // Closed form: delivered == the sum of bits_per_step over closed
    // steps; the store fill ROSE to exactly that volume.
    assert_eq!(closed_steps, 11, "the pass spans 11 draining steps");
    let expected_delivered = cap_bits * closed_steps as u64;
    assert_eq!(
        response.summary.total_downlinked_bits.to_bits(),
        (expected_delivered as f64).to_bits(),
        "delivered must equal the closed-form sum of bits_per_step over closed steps"
    );
    assert!(
        telemetry.recorder_fill_bits[n - 1] > 0.0,
        "the uplink store must rise"
    );
    assert_eq!(
        telemetry.recorder_fill_bits[n - 1].to_bits(),
        (expected_delivered as f64).to_bits(),
    );

    // Summary reduction: totals from the LAST cumulative entries, peak
    // from the (monotonic) fill channel.
    let last = n - 1;
    assert_eq!(
        response.summary.total_generated_bits.to_bits(),
        telemetry.cumulative_generated_bits[last].to_bits()
    );
    assert_eq!(response.summary.total_dropped_bits, 0.0);
    assert_eq!(
        response.summary.peak_fill_bits.to_bits(),
        telemetry.recorder_fill_bits[last].to_bits(),
        "the fill only rises, so the peak is the final fill"
    );
    assert_eq!(
        response.summary.final_fill_bits.to_bits(),
        telemetry.recorder_fill_bits[last].to_bits()
    );
}

// ---------------------------------------------------------------------------
// (n1-t1b) REGRESSION: the direction marker gates the downlink-FIFO metrics
// ---------------------------------------------------------------------------

/// REGRESSION (review finding): the N1 uplink mapping fills
/// `recorder_fill_bits` with DELIVERED bits (the inverse of the C6
/// downlink drain), so `analysis::comms::data_latency_series` — which
/// hard-codes the downlink FIFO-drain arithmetic — would silently date
/// the store's oldest bit by when the GROUND generation stream crossed
/// the delivered coordinate. The response therefore carries
/// `telemetry.direction = FlowDirection::Uplink` and the metric rejects
/// it loudly naming both directions; the direction-agnostic
/// `backlog_stats` keeps working (it describes the spacecraft
/// destination store), and the downlink path stays marked `Downlink`
/// with the latency metric available.
#[test]
fn uplink_direction_marker_gates_the_latency_metric() {
    // The n1-t1 scenario: saturating ground generation, big store.
    let response = simulate(uplink_request(
        RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        None,
    ));
    assert_eq!(response.telemetry.direction, FlowDirection::Uplink);
    let err = data_latency_series(&response.telemetry)
        .expect_err("the downlink-FIFO latency metric must reject uplink telemetry")
        .to_string();
    for needle in ["data_latency_series", "Uplink", "Downlink"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
    // The direction-agnostic backlog stats stay available on the store.
    let stats = backlog_stats(&response.telemetry).expect("backlog_stats works on uplink");
    assert_eq!(
        stats.final_fill_bits.to_bits(),
        response.summary.final_fill_bits.to_bits()
    );

    // The downlink path stays marked Downlink and keeps the metric.
    let response = simulate(CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Downlink)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule: None,
    });
    assert_eq!(response.telemetry.direction, FlowDirection::Downlink);
    let latency = data_latency_series(&response.telemetry)
        .expect("the latency metric must keep working on downlink telemetry");
    assert_eq!(latency.len(), response.telemetry.len());
}

// ---------------------------------------------------------------------------
// (n1-t2) Backpressure at a full uplink store
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (backpressure, exact): a 320e6 bit spacecraft
/// store (2.5 closed steps of capacity) fills over the pass — the
/// boundary step transfers EXACTLY the remaining free space (64e6
/// bits), every later closed step transfers 0 (a full store
/// backpressures permanently — no onboard consumption in v1), and NO
/// bits are dropped anywhere (the infinite ground queue holds the
/// backlog; backpressure is not overflow). Conservation stays exact:
/// delivered == store delta == the full capacity.
#[test]
fn uplink_store_backpressure_stops_transfer_exactly() {
    const STORE_CAPACITY_BITS: f64 = 320.0e6; // 2.5 * 128e6, whole bits
    let response = simulate(uplink_request(
        RecorderSpec::new(STORE_CAPACITY_BITS, 0.0).expect("recorder should build"),
        None,
    ));
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert_eq!(response.windows.len(), 1);

    let cap_bits = link_cap_bits();
    // The three transferring steps: full, full, the exact 64e6-bit
    // remainder; then zero while the link stays closed.
    let expected_transfers = [cap_bits, cap_bits, 64_000_000u64];
    let first_closed = (0..n)
        .find(|&i| telemetry.link_closed[i])
        .expect("the pass must exist");

    let mut backpressured_closed_steps = 0usize;
    for i in 0..n - 1 {
        let step_bits = telemetry.downlink_rate_bps[i] * STEP_S;
        if !telemetry.link_closed[i] {
            assert_eq!(step_bits, 0.0, "open-link sample {i} must not transfer");
            continue;
        }
        let k = i - first_closed;
        let expected = expected_transfers.get(k).copied().unwrap_or(0);
        assert_eq!(
            step_bits.to_bits(),
            (expected as f64).to_bits(),
            "closed step {k} (sample {i}) must transfer exactly {expected} bits"
        );
        if expected == 0 {
            backpressured_closed_steps += 1;
        }
    }
    assert!(
        backpressured_closed_steps >= 5,
        "non-vacuous: {backpressured_closed_steps} closed steps fully backpressured"
    );

    // The store saturates exactly at capacity and holds there.
    let saturation_index = first_closed + expected_transfers.len();
    for i in saturation_index..n {
        assert_eq!(
            telemetry.recorder_fill_bits[i].to_bits(),
            STORE_CAPACITY_BITS.to_bits(),
            "store fill must hold at capacity bit-exactly at sample {i}"
        );
    }

    // NO drops anywhere: the infinite ground queue absorbs the backlog.
    for (i, &dropped) in telemetry.cumulative_dropped_bits.iter().enumerate() {
        assert_eq!(dropped, 0.0, "sample {i} must drop nothing");
    }
    assert_eq!(response.summary.total_dropped_bits, 0.0);

    // Exact conservation: delivered == store delta == the capacity.
    let last = n - 1;
    assert_eq!(
        telemetry.cumulative_downlinked_bits[last].to_bits(),
        STORE_CAPACITY_BITS.to_bits()
    );
    assert_eq!(
        telemetry.cumulative_downlinked_bits[last],
        telemetry.recorder_fill_bits[last] - telemetry.recorder_fill_bits[0]
    );
}

// ---------------------------------------------------------------------------
// (n1-t3) Belt-and-braces: the downlink path keeps the C6 closed forms
// ---------------------------------------------------------------------------

/// The downlink path (UNTOUCHED by N1 — the c6/c7/c8/golden suites are
/// the bit-identical lock; this is belt-and-braces through the same
/// public API the uplink tests use): constant-rate generation over the
/// modem-free flyby reproduces the documented C6 float closed forms
/// exactly — the frozen per-step rule (gate at the step-start sample,
/// min-clamp drain, drop-new after the drain) recomputed in the test
/// from only the response windows and request scalars, `to_bits`
/// tolerance 0.
#[test]
fn downlink_reproduces_the_documented_c6_closed_forms() {
    const GEN_RATE_BPS: f64 = 1000.0;
    const CAPACITY_BITS: f64 = 1.0e12;
    const INITIAL_FILL_BITS: f64 = 1.0e11;

    let response = simulate(CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Downlink)),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
        recorder: RecorderSpec::new(CAPACITY_BITS, INITIAL_FILL_BITS)
            .expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule: None,
    });
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert_eq!(response.windows.len(), 1, "the flyby is a single pass");

    // Independent per-step float reimplementation (the frozen C6 rule).
    let mut fill = INITIAL_FILL_BITS;
    let (mut gen_cum, mut down_cum, mut drop_cum) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut in_window_steps = 0usize;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        assert_eq!(telemetry.times_s[i].to_bits(), t_i.to_bits());
        assert_eq!(telemetry.recorder_fill_bits[i].to_bits(), fill.to_bits());
        assert_eq!(
            telemetry.cumulative_generated_bits[i].to_bits(),
            gen_cum.to_bits()
        );
        assert_eq!(
            telemetry.cumulative_downlinked_bits[i].to_bits(),
            down_cum.to_bits()
        );
        assert_eq!(
            telemetry.cumulative_dropped_bits[i].to_bits(),
            drop_cum.to_bits()
        );
        let closed = in_any_window(&response.windows, t_i);
        assert_eq!(telemetry.link_closed[i], closed, "sample {i} gate");
        if i == n - 1 {
            assert_eq!(telemetry.downlink_rate_bps[i], 0.0);
            break;
        }
        let generated = GEN_RATE_BPS * STEP_S;
        let scheduled_bps = if closed { BIT_RATE_BPS } else { 0.0 };
        let drained = f64::min(scheduled_bps * STEP_S, fill + generated);
        let after = fill + generated - drained;
        fill = f64::min(after, CAPACITY_BITS);
        drop_cum += after - fill;
        gen_cum += generated;
        down_cum += drained;
        assert_eq!(
            telemetry.downlink_rate_bps[i].to_bits(),
            (drained / STEP_S).to_bits(),
            "sample {i} achieved downlink rate"
        );
        if closed {
            in_window_steps += 1;
            // The big pre-filled recorder never starves: the achieved
            // rate equals the modem-absent fallback rate exactly.
            assert_eq!(
                telemetry.downlink_rate_bps[i].to_bits(),
                BIT_RATE_BPS.to_bits()
            );
        }
    }
    assert_eq!(in_window_steps, 11, "the pass spans 11 draining steps");
    assert_eq!(
        response.summary.total_downlinked_bits.to_bits(),
        (11.0 * BIT_RATE_BPS * STEP_S).to_bits(),
        "the downlinked total keeps the C6 closed form"
    );
}

// ---------------------------------------------------------------------------
// (n1-t4) Uplink + power rejects with the rule (f3) message
// ---------------------------------------------------------------------------

/// Uplink + power rejects with the EXISTING rule (f3) message (an
/// uplink-driven transmit power gate stays meaningless in v1: the
/// spacecraft transmits on downlink only) — the removed (a2) scope
/// gate no longer masks it. The recorder is whole-bit, so rule (a2')
/// passes and the rejection is attributable to (f3) alone; it arrives
/// from `validate()` before any engine work.
#[test]
fn uplink_with_power_rejects_with_the_f3_message() {
    let mut request = uplink_request(
        RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        None,
    );
    request.power = Some(
        PowerSubsystem::new(
            SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
                .expect("solar array should build"),
            BatterySpec::new(128.0, 0.25, 1.0, 1.0).expect("battery should build"),
            LoadSpec::new(0.0, vec![("gs-tx".to_string(), 225.0)]).expect("loads should build"),
        )
        .expect("power subsystem should build"),
    );

    let err = request
        .validate()
        .map(|_| ())
        .expect_err("uplink + power must be rejected")
        .to_string();
    for needle in ["power gating requires link.direction = downlink", "uplink"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

// ---------------------------------------------------------------------------
// (n1-t5) Uplink + schedule gates correctly
// ---------------------------------------------------------------------------

/// The C8 schedule gates the UPLINK transfer exactly like the C6
/// downlink drain: with a dyadic-grid schedule `[384, 640]` strictly
/// inside the RF pass, `link_closed` is true exactly at grid samples
/// inside the schedule (both endpoints inclusive), RF-closed but
/// unscheduled samples transfer nothing, the delivered total equals
/// `5 * bits_per_step(rate, dt)` exactly (the five step-start samples
/// 384..640), and the response windows stay RAW.
#[test]
fn uplink_schedule_gates_the_transfer() {
    const SCHED: (f64, f64) = (384.0, 640.0);
    let unscheduled = simulate(uplink_request(
        RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        None,
    ));
    assert_eq!(unscheduled.windows.len(), 1);
    let window = &unscheduled.windows[0];
    assert!(
        window.start_epoch_et() < SCHED.0 && SCHED.1 < window.end_epoch_et(),
        "the schedule must sit strictly inside the RF window [{}, {}]",
        window.start_epoch_et(),
        window.end_epoch_et()
    );

    let response = simulate(uplink_request(
        RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        Some(vec![SCHED]),
    ));
    let telemetry = &response.telemetry;
    let n = telemetry.len();

    // The response windows stay the RAW RF-feasible windows.
    assert_eq!(response.windows.len(), 1);
    assert_eq!(
        response.windows[0].start_epoch_et().to_bits(),
        window.start_epoch_et().to_bits()
    );
    assert_eq!(
        response.windows[0].end_epoch_et().to_bits(),
        window.end_epoch_et().to_bits()
    );
    assert_eq!(response.summary.pass_count, 1);

    let mut draining_steps = 0usize;
    let mut rf_only = 0usize;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        let scheduled = t_i >= SCHED.0 && t_i <= SCHED.1;
        assert_eq!(
            telemetry.link_closed[i], scheduled,
            "link_closed[{i}] must carry the scheduled INTERSECT closed gate at t = {t_i}"
        );
        if scheduled && i < n - 1 {
            draining_steps += 1;
        }
        if in_any_window(&response.windows, t_i) && !scheduled {
            rf_only += 1;
            assert_eq!(
                telemetry.downlink_rate_bps[i], 0.0,
                "RF-closed but unscheduled sample {i} must not transfer"
            );
        }
    }
    // 384, 448, 512, 576, 640 — five transferring step-start samples.
    assert_eq!(draining_steps, 5, "dyadic schedule step count");
    assert!(
        rf_only >= 2,
        "non-vacuous: {rf_only} RF-closed-but-unscheduled samples"
    );

    let expected_delivered = link_cap_bits() * draining_steps as u64;
    assert_eq!(
        response.summary.total_downlinked_bits.to_bits(),
        (expected_delivered as f64).to_bits(),
        "delivered must equal the closed-form sum over scheduled closed steps"
    );
}

// ---------------------------------------------------------------------------
// (n1-t6) The integer-engine boundary rejects non-whole-bit recorders
// ---------------------------------------------------------------------------

/// A non-whole-bit (or above-2^53) recorder on UPLINK rejects at
/// `validate()` through the `buffer_spec_from_recorder` integer-engine
/// boundary — never rounded; the SAME recorder on DOWNLINK keeps
/// validating (the C6 float path is unchanged — rule (a2') is
/// uplink-scoped).
#[test]
fn non_whole_bit_recorder_on_uplink_rejects() {
    // Fractional capacity.
    let request = uplink_request(
        RecorderSpec::new(1.0e9 + 0.5, 0.0).expect("fractional recorder should build"),
        None,
    );
    let err = request
        .validate()
        .map(|_| ())
        .expect_err("a fractional uplink capacity must be rejected")
        .to_string();
    assert!(
        err.contains("capacity"),
        "error '{err}' should name the capacity field"
    );

    // Fractional initial fill.
    let request = uplink_request(
        RecorderSpec::new(1.0e9, 0.25).expect("fractional-fill recorder should build"),
        None,
    );
    let err = request
        .validate()
        .map(|_| ())
        .expect_err("a fractional uplink initial fill must be rejected")
        .to_string();
    assert!(
        err.contains("initial"),
        "error '{err}' should name the initial-fill field"
    );

    // Above the 2^53 exact-integer bound (2^54 bits).
    let request = uplink_request(
        RecorderSpec::new(18_014_398_509_481_984.0, 0.0).expect("oversize recorder should build"),
        None,
    );
    assert!(
        request.validate().is_err(),
        "an above-2^53 uplink capacity must be rejected"
    );

    // The SAME fractional recorder on DOWNLINK stays valid.
    let request = CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Downlink)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: RecorderSpec::new(1.0e9 + 0.5, 0.0).expect("fractional recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule: None,
    };
    request
        .validate()
        .expect("a fractional downlink recorder must keep validating");
}

// ---------------------------------------------------------------------------
// (n1-t7) MILESTONE KEY TEST: bit-identical replay of the uplink path
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): two full
/// uplink simulate calls through public paths only are bit-identical
/// across every f64 channel, the gate flags, every window field, and
/// every summary field — the integer-bit network lowering is fully
/// deterministic.
#[test]
fn uplink_replays_bit_identically() {
    let make = || {
        uplink_request(
            RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
            Some(vec![(384.0, 946.0)]),
        )
    };
    let first = simulate(make());
    let second = simulate(make());

    let channels = |r: &CommsDataFlowResponse| {
        [
            r.telemetry.times_s.clone(),
            r.telemetry.recorder_fill_bits.clone(),
            r.telemetry.generation_rate_bps.clone(),
            r.telemetry.downlink_rate_bps.clone(),
            r.telemetry.margin_db.clone(),
            r.telemetry.cumulative_generated_bits.clone(),
            r.telemetry.cumulative_downlinked_bits.clone(),
            r.telemetry.cumulative_dropped_bits.clone(),
        ]
    };
    let names = [
        "times_s",
        "recorder_fill_bits",
        "generation_rate_bps",
        "downlink_rate_bps",
        "margin_db",
        "cumulative_generated_bits",
        "cumulative_downlinked_bits",
        "cumulative_dropped_bits",
    ];
    for ((a, b), name) in channels(&first)
        .iter()
        .zip(channels(&second).iter())
        .zip(names)
    {
        assert_bits_identical(a, b, name);
    }
    assert_eq!(first.telemetry.link_closed, second.telemetry.link_closed);
    assert_eq!(
        first.telemetry.capacity_bits.to_bits(),
        second.telemetry.capacity_bits.to_bits()
    );
    // Non-vacuous: the run moved data through the composed gate.
    assert!(first.summary.total_downlinked_bits > 0.0);

    assert_eq!(first.windows.len(), second.windows.len());
    assert!(!first.windows.is_empty());
    for (i, (a, b)) in first.windows.iter().zip(&second.windows).enumerate() {
        assert_eq!(
            a.start_epoch_et().to_bits(),
            b.start_epoch_et().to_bits(),
            "window {i} start"
        );
        assert_eq!(
            a.end_epoch_et().to_bits(),
            b.end_epoch_et().to_bits(),
            "window {i} end"
        );
        assert_eq!(
            a.duration_s().to_bits(),
            b.duration_s().to_bits(),
            "window {i} duration"
        );
        assert_eq!(
            a.tca_epoch_et().map(f64::to_bits),
            b.tca_epoch_et().map(f64::to_bits),
            "window {i} tca epoch"
        );
        assert_eq!(
            a.tca_range_km().map(f64::to_bits),
            b.tca_range_km().map(f64::to_bits),
            "window {i} tca range"
        );
    }

    let summary_bits = |r: &CommsDataFlowResponse| {
        (
            [
                r.summary.total_generated_bits,
                r.summary.total_downlinked_bits,
                r.summary.total_dropped_bits,
                r.summary.peak_fill_bits,
                r.summary.final_fill_bits,
            ]
            .map(f64::to_bits),
            r.summary.pass_count,
            r.summary.sample_count,
        )
    };
    assert_eq!(summary_bits(&first), summary_bits(&second));
}
