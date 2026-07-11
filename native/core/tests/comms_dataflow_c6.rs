//! C6 data-flow simulation public-API integration tests.
//!
//! OWNER: c6-simulation-service. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C6 packages (the `CommsDataFlowService`
//! family with `ContactSource` / `DataGenerationProfile` /
//! `RecorderSpec`, the `DataFlowSim` march core, and the
//! `analysis::comms` telemetry + metrics home) and their composition
//! with the landed C2 contact engine.
//!
//! FROZEN conventions under test:
//! - Conservation identity: `generated = downlinked + delta-stored +
//!   dropped` to 1e-12 RELATIVE at every sample of a multi-pass run
//!   (the plan oracle).
//! - Drop-new overflow: overflow discards the NEWEST bits, applied
//!   AFTER the step's drain, so fill saturates exactly at capacity and
//!   the overflow onset epoch has a closed form.
//! - Margin sign: `margin_db = achieved - required`; a link closes iff
//!   `margin_db >= closure_threshold_db`.
//! - Windows-gated ZOH drain: the recorder drains only during the
//!   C2/C5 contact windows, with the closure gate evaluated at each
//!   step-start sample and held across the step (window edges between
//!   grid samples quantize to the grid — the documented v1
//!   approximation).
//! - Determinism: no RNG anywhere in C6 — bit-identical replay of every
//!   f64 channel, gate flag, window epoch, and summary field is a test
//!   invariant.
//! - Time is TDB `et` seconds past J2000 everywhere.
//!
//! Fixtures are self-contained copies of the `comms_contacts_c2.rs`
//! idiom: a per-file `SpiceBackend` stub with identity `sxform` (ECEF
//! equals J2000), an earth-centered J2000 knotted circular trajectory
//! built from closures, an equatorial `GroundStationSpec`, and an
//! X-band chain via the `mission/comms` and `GroundTerminalSpec`
//! builders. The circular LEO period and span cover THREE station
//! passes (multi-pass geometry).

use std::f64::consts::{PI, TAU};

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        comms::{backlog_stats, data_latency_series, overflow_events, per_pass_volume},
        coverage::GroundStationSpec,
    },
    comms::{
        CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, ContactRequest,
        ContactSource, DataGenerationProfile, GainPattern, GroundTerminalSpec, LinkBudgetRequest,
        LinkDirection,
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
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
        TransmitterSpec,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (self-contained copy of the contacts-c2 idiom)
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
/// phase. `spkezr` stays unreachable (earth-to-earth frame hops never
/// translate).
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

/// Orbit period, seconds (pure geometry: the mean motion is chosen
/// directly, no gravitational model enters the fixture).
const PERIOD_S: f64 = 6000.0;

/// Evaluation span, TDB `et` seconds: three orbits = three station
/// passes (the spacecraft starts at phase `pi`, opposite the station,
/// so the pass centers sit at t = 3000, 9000, and 15000 s).
const SPAN: (f64, f64) = (0.0, 18_000.0);

/// Contact-search sample step, seconds.
const STEP_S: f64 = 60.0;

/// X-band downlink carrier, Hz.
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Information bit rate, bit/s (also the modem-absent scheduled drain
/// rate — the FROZEN fallback under test).
const BIT_RATE_BPS: f64 = 2.0e6;

/// Required Eb/N0, dB.
const REQUIRED_EBN0_DB: f64 = 4.4;

/// Earth-centered J2000 trajectory with a knot every 60 s of
/// `[0, t_end]` holding the given per-knot state closure (the
/// `comms_contacts_c2.rs` fixture idiom).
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

/// Circular equatorial LEO starting at phase `pi` (opposite the station,
/// which sits at lat 0, lon 0 under the identity rotation): position
/// `a*[cos, sin, 0]`, velocity `a*n*[-sin, cos, 0]` at
/// `angle = pi + n*t`.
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

/// Equatorial ground station (default 5 deg mask) with an X-band
/// receive chain.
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

/// Modem-free downlink contact search over the three-pass span. The
/// hugely negative closure threshold makes the link gate non-binding,
/// so the windows are the station elevation windows.
fn leo_contact_request() -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: circular_trajectory(),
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
            modem: None,
        },
        closure_threshold_db: -1.0e6,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// The full simulation request on the FROZEN default grid
/// (`sim_step_s = None`: the march runs on the contact sample grid).
fn simulation_request(
    generation: DataGenerationProfile,
    recorder: RecorderSpec,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(leo_contact_request()),
        generation,
        recorder,
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: None,
        spacecraft: None,
        schedule: None,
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

/// The duty-cycled multi-pass scenario shared by the conservation,
/// metrics, and replay tests: sized to OVERFLOW the recorder between
/// passes (average generation 1e5 bit/s over the ~5300 s inter-pass gap
/// is ~5.3e8 bits against a 3e8 bit recorder) and to fully drain during
/// passes (scheduled drain 2e6 bit/s).
fn duty_cycled_request() -> CommsDataFlowRequest {
    simulation_request(
        DataGenerationProfile::DutyCycled {
            rate_bps: 2.0e5,
            period_s: 300.0,
            duty_fraction: 0.5,
        },
        RecorderSpec::new(3.0e8, 0.0).expect("recorder should build"),
    )
}

// ---------------------------------------------------------------------------
// (t9) MILESTONE KEY TEST: conservation over a multi-pass scenario
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle, 1e-12 RELATIVE): over a three-pass
/// scenario with duty-cycled generation sized to overflow between
/// passes and drain during passes, the conservation identity
/// `cum_generated - cum_downlinked - cum_dropped - (fill - fill0)` holds
/// within `1e-12 * max(1, cum_generated)` at EVERY sample, and the same
/// identity holds on the summary totals.
#[test]
fn conservation_over_multi_pass_scenario() {
    let response = simulate(duty_cycled_request());

    // Multi-pass, overflowing, draining: the oracle is non-vacuous.
    assert!(
        response.windows.len() >= 3,
        "expected at least 3 passes, got {}",
        response.windows.len()
    );
    assert!(
        response.summary.total_dropped_bits > 0.0,
        "the scenario must overflow between passes"
    );
    assert!(
        response.summary.total_downlinked_bits > 0.0,
        "the scenario must drain during passes"
    );

    let telemetry = &response.telemetry;
    let fill0 = telemetry.recorder_fill_bits[0];
    for i in 0..telemetry.len() {
        let residual = (telemetry.cumulative_generated_bits[i]
            - telemetry.cumulative_downlinked_bits[i]
            - telemetry.cumulative_dropped_bits[i]
            - (telemetry.recorder_fill_bits[i] - fill0))
            .abs();
        let tolerance = 1e-12 * f64::max(1.0, telemetry.cumulative_generated_bits[i]);
        assert!(
            residual <= tolerance,
            "conservation residual {residual} above tolerance {tolerance} at sample {i}"
        );
    }

    // The same identity on the summary totals.
    let summary = &response.summary;
    let summary_residual = (summary.total_generated_bits
        - summary.total_downlinked_bits
        - summary.total_dropped_bits
        - (summary.final_fill_bits - fill0))
        .abs();
    assert!(
        summary_residual <= 1e-12 * f64::max(1.0, summary.total_generated_bits),
        "summary conservation residual {summary_residual}"
    );
}

// ---------------------------------------------------------------------------
// (t10) MILESTONE KEY TEST: window-quantized fill oracle
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (`to_bits` tolerance 0): constant-rate generation
/// over a modem-free constant-bit-rate link. Every telemetry channel is
/// recomputed IN THE TEST from ONLY the response windows, the frozen
/// per-step rule (gate at the step-start sample, min-clamp drain,
/// drop-new after the drain), and the request scalars — an independent
/// reimplementation, not a call into the flow — and asserted bit-equal.
#[test]
fn fill_trajectory_matches_independent_window_quantized_oracle() {
    const RATE_BPS: f64 = 4096.0;
    const CAPACITY_BITS: f64 = 16_777_216.0; // 2^24: overflows in the gaps

    let response = simulate(simulation_request(
        DataGenerationProfile::ConstantRate { rate_bps: RATE_BPS },
        RecorderSpec::new(CAPACITY_BITS, 0.0).expect("recorder should build"),
    ));
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert!(response.windows.len() >= 3, "multi-pass fixture");
    assert!(
        response.summary.total_dropped_bits > 0.0,
        "the oracle must exercise the drop-new rule"
    );

    // Independent per-step reimplementation from the response windows
    // and the request scalars only.
    let mut fill = 0.0_f64;
    let (mut gen_cum, mut down_cum, mut drop_cum) = (0.0_f64, 0.0_f64, 0.0_f64);
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        assert_eq!(
            telemetry.times_s[i].to_bits(),
            t_i.to_bits(),
            "sample {i} grid time"
        );
        // State-at-sample channels (recorded BEFORE the step).
        assert_eq!(
            telemetry.recorder_fill_bits[i].to_bits(),
            fill.to_bits(),
            "sample {i} fill"
        );
        assert_eq!(
            telemetry.cumulative_generated_bits[i].to_bits(),
            gen_cum.to_bits(),
            "sample {i} cumulative generated"
        );
        assert_eq!(
            telemetry.cumulative_downlinked_bits[i].to_bits(),
            down_cum.to_bits(),
            "sample {i} cumulative downlinked"
        );
        assert_eq!(
            telemetry.cumulative_dropped_bits[i].to_bits(),
            drop_cum.to_bits(),
            "sample {i} cumulative dropped"
        );
        assert_eq!(
            telemetry.generation_rate_bps[i].to_bits(),
            RATE_BPS.to_bits(),
            "sample {i} generation rate"
        );
        // Closure gate at the step-start sample, both endpoints
        // inclusive.
        let closed = in_any_window(&response.windows, t_i);
        assert_eq!(telemetry.link_closed[i], closed, "sample {i} gate");
        if i == n - 1 {
            assert_eq!(
                telemetry.downlink_rate_bps[i], 0.0,
                "no step follows the final sample"
            );
            break;
        }
        // The frozen per-step rule.
        let generated = RATE_BPS * STEP_S;
        let scheduled_bps = if closed { BIT_RATE_BPS } else { 0.0 };
        let drained = f64::min(scheduled_bps * STEP_S, fill + generated);
        let after = fill + generated - drained;
        let dropped = f64::max(after - CAPACITY_BITS, 0.0);
        fill = after - dropped;
        gen_cum += generated;
        down_cum += drained;
        drop_cum += dropped;
        assert_eq!(
            telemetry.downlink_rate_bps[i].to_bits(),
            (drained / STEP_S).to_bits(),
            "sample {i} achieved downlink rate"
        );
    }
}

// ---------------------------------------------------------------------------
// (t11) Closed-form overflow onset between passes
// ---------------------------------------------------------------------------

/// Between the first two passes (drain 0) the fill grows linearly from
/// EXACTLY 0.0 (the first pass starves the recorder), with dyadic
/// rate/capacity chosen so the closed-form onset epoch
/// `(capacity - fill_at_gap_start) / rate` lands exactly on the grid:
/// `analysis::comms::overflow_events` reports the first event starting
/// exactly there, and fill holds at capacity bit-exactly until the next
/// window.
#[test]
fn overflow_between_passes_has_closed_form_onset() {
    // 512 bit/s * 60 s = 30720 bits/step; capacity = 64 steps of growth,
    // so the onset lands 3840 s after the gap start, on the 60 s grid.
    const RATE_BPS: f64 = 512.0;
    const CAPACITY_BITS: f64 = 1_966_080.0; // 512 * 60 * 64

    let response = simulate(simulation_request(
        DataGenerationProfile::ConstantRate { rate_bps: RATE_BPS },
        RecorderSpec::new(CAPACITY_BITS, 0.0).expect("recorder should build"),
    ));
    let telemetry = &response.telemetry;
    assert!(response.windows.len() >= 2, "need two passes for a gap");
    let first_window_end = response.windows[0].end_epoch_et();
    let second_window_start = response.windows[1].start_epoch_et();

    // The first grid sample strictly after pass 1: the pass has starved
    // the recorder to exactly 0.0 (scheduled drain 2e6 bit/s dwarfs the
    // 512 bit/s generation).
    let gap_start_index = telemetry
        .times_s
        .iter()
        .position(|&t| t > first_window_end)
        .expect("a gap sample must exist");
    assert_eq!(
        telemetry.recorder_fill_bits[gap_start_index], 0.0,
        "pass 1 must starve the recorder to exactly 0.0"
    );

    // Closed-form onset: (capacity - 0) / rate = 3840 s = 64 grid steps
    // past the gap start (all values dyadic-exact integers in f64).
    let expected_onset_t = telemetry.times_s[gap_start_index] + CAPACITY_BITS / RATE_BPS;
    assert!(
        expected_onset_t < second_window_start,
        "fixture geometry: the onset must precede pass 2"
    );

    let events = overflow_events(telemetry).expect("overflow_events should succeed");
    assert!(!events.is_empty(), "the gap must overflow");
    assert_eq!(
        events[0].start_time_s.to_bits(),
        expected_onset_t.to_bits(),
        "first overflow event onset {} vs closed form {expected_onset_t}",
        events[0].start_time_s
    );

    // Fill holds at capacity bit-exactly from the onset until the first
    // in-window sample of pass 2 (state-at-sample: the fill is recorded
    // before that sample's draining step executes).
    let first_in_pass2_index = telemetry
        .times_s
        .iter()
        .position(|&t| t >= second_window_start)
        .expect("a pass-2 sample must exist");
    let onset_index = telemetry
        .times_s
        .iter()
        .position(|&t| t == expected_onset_t)
        .expect("the onset lands on the grid");
    assert!(onset_index < first_in_pass2_index);
    for i in onset_index..=first_in_pass2_index {
        assert_eq!(
            telemetry.recorder_fill_bits[i], CAPACITY_BITS,
            "fill must hold at capacity bit-exactly at sample {i}"
        );
    }
}

// ---------------------------------------------------------------------------
// (t12) Metrics compose with the simulation output
// ---------------------------------------------------------------------------

/// The four `analysis::comms` metrics all succeed on the response
/// telemetry; the per-pass downlinked volumes (fed with the response
/// windows) sum to the total within the documented edge-quantization
/// bound `windows.len() * max_drain_rate * dt`; and `backlog_stats`
/// reports exactly the summary peak.
#[test]
fn metrics_compose_with_simulation_output() {
    let response = simulate(duty_cycled_request());
    let telemetry = &response.telemetry;

    // backlog_stats: peak agrees with the summary exactly.
    let stats = backlog_stats(telemetry).expect("backlog_stats should succeed");
    assert_eq!(
        stats.peak_fill_bits.to_bits(),
        response.summary.peak_fill_bits.to_bits(),
        "backlog peak vs summary peak"
    );
    assert_eq!(
        stats.final_fill_bits.to_bits(),
        response.summary.final_fill_bits.to_bits()
    );

    // data_latency_series: one sample per telemetry sample.
    let latency = data_latency_series(telemetry).expect("data_latency_series should succeed");
    assert_eq!(latency.len(), telemetry.len());

    // overflow_events: the scenario overflows between passes.
    let events = overflow_events(telemetry).expect("overflow_events should succeed");
    assert!(!events.is_empty());

    // per_pass_volume over the response windows: the sum differs from
    // the total by at most the documented edge-quantization bound (each
    // window's trailing partially-inside step drains for up to one full
    // step past the window end).
    let volumes =
        per_pass_volume(telemetry, &response.windows).expect("per_pass_volume should succeed");
    assert_eq!(volumes.len(), response.windows.len());
    let per_pass_sum: f64 = volumes.iter().map(|v| v.downlinked_bits).sum();
    let bound = response.windows.len() as f64 * BIT_RATE_BPS * STEP_S;
    let mismatch = (per_pass_sum - response.summary.total_downlinked_bits).abs();
    assert!(
        mismatch <= bound,
        "per-pass sum {per_pass_sum} vs total {} differs by {mismatch}, above the \
         edge-quantization bound {bound}",
        response.summary.total_downlinked_bits
    );
    // Non-vacuous: every pass moved data.
    for (i, volume) in volumes.iter().enumerate() {
        assert!(volume.downlinked_bits > 0.0, "pass {i} moved no data");
    }
}

// ---------------------------------------------------------------------------
// (t13) MILESTONE KEY TEST: bit-identical replay via the public API
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): two full
/// simulate calls through public paths only are bit-identical across
/// every f64 channel, the gate flags, every window field, and every
/// summary field.
#[test]
fn simulation_replays_bit_identically_via_public_api() {
    let first = simulate(duty_cycled_request());
    let second = simulate(duty_cycled_request());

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
        assert_eq!(a.len(), b.len(), "channel {name} length");
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(
                x.to_bits(),
                y.to_bits(),
                "channel {name} sample {i}: {x} vs {y}"
            );
        }
    }
    assert_eq!(first.telemetry.link_closed, second.telemetry.link_closed);
    assert_eq!(
        first.telemetry.capacity_bits.to_bits(),
        second.telemetry.capacity_bits.to_bits()
    );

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
        assert_eq!(
            a.max_elevation_rad().map(f64::to_bits),
            b.max_elevation_rad().map(f64::to_bits),
            "window {i} max elevation"
        );
        assert_eq!(a.observer_id(), b.observer_id(), "window {i} observer id");
        assert_eq!(a.target_id(), b.target_id(), "window {i} target id");
    }

    assert_eq!(
        first.summary.total_generated_bits.to_bits(),
        second.summary.total_generated_bits.to_bits()
    );
    assert_eq!(
        first.summary.total_downlinked_bits.to_bits(),
        second.summary.total_downlinked_bits.to_bits()
    );
    assert_eq!(
        first.summary.total_dropped_bits.to_bits(),
        second.summary.total_dropped_bits.to_bits()
    );
    assert_eq!(
        first.summary.peak_fill_bits.to_bits(),
        second.summary.peak_fill_bits.to_bits()
    );
    assert_eq!(
        first.summary.final_fill_bits.to_bits(),
        second.summary.final_fill_bits.to_bits()
    );
    assert_eq!(first.summary.pass_count, second.summary.pass_count);
    assert_eq!(first.summary.sample_count, second.summary.sample_count);
}

// ---------------------------------------------------------------------------
// (t14) Re-export reachability
// ---------------------------------------------------------------------------

/// Every new C6 pub item is reachable BOTH at its module path and via
/// the curated `comms::` / `analysis::comms::` root re-exports, and the
/// two paths name the SAME items (the identity coercions only compile
/// when the types are equal) — the C5 test idiom.
#[test]
fn c6_reexports_reachable_at_module_roots() {
    use native_core::{analysis, comms};

    // simulation/service.rs family: comms root vs deep module path.
    let _: fn(comms::CommsDataFlowRequest) -> comms::simulation::service::CommsDataFlowRequest =
        |x| x;
    let _: fn(comms::CommsDataFlowResponse) -> comms::simulation::service::CommsDataFlowResponse =
        |x| x;
    let _: fn(comms::CommsDataFlowSummary) -> comms::simulation::service::CommsDataFlowSummary =
        |x| x;
    let _: fn(comms::ContactSource) -> comms::simulation::service::ContactSource = |x| x;
    let _ = comms::CommsDataFlowService;
    let _ = comms::simulation::CommsDataFlowService;
    let _ = comms::simulation::service::CommsDataFlowService;

    // simulation/profile.rs + simulation/flow.rs: the profile and march
    // core at the comms root, the flow input/output at the simulation
    // module root.
    let _: fn(comms::DataGenerationProfile) -> comms::simulation::profile::DataGenerationProfile =
        |x| x;
    let _ = comms::DataFlowSim;
    let _ = comms::simulation::flow::DataFlowSim;
    let _: fn(
        comms::simulation::DataFlowInput<'static>,
    ) -> comms::simulation::flow::DataFlowInput<'static> = |x| x;
    let _: fn(comms::simulation::DataFlowOutput) -> comms::simulation::flow::DataFlowOutput = |x| x;
    assert_eq!(
        comms::simulation::MAX_DATA_FLOW_SAMPLES,
        comms::simulation::flow::MAX_DATA_FLOW_SAMPLES
    );

    // analysis/comms: the telemetry SoA contract and the four metrics at
    // both the module root and their deep paths.
    let _: fn(analysis::comms::CommsTelemetry) -> analysis::comms::telemetry::CommsTelemetry =
        |x| x;
    let _: fn(analysis::comms::BacklogStats) -> analysis::comms::metrics::BacklogStats = |x| x;
    let _: fn(analysis::comms::DataLatencySample) -> analysis::comms::metrics::DataLatencySample =
        |x| x;
    let _: fn(analysis::comms::OverflowEvent) -> analysis::comms::metrics::OverflowEvent = |x| x;
    let _: fn(analysis::comms::PassVolume) -> analysis::comms::metrics::PassVolume = |x| x;
    let _: fn(&analysis::comms::CommsTelemetry) -> LeibnizResult<analysis::comms::BacklogStats> =
        analysis::comms::backlog_stats;
    let _: fn(&analysis::comms::CommsTelemetry) -> LeibnizResult<analysis::comms::BacklogStats> =
        analysis::comms::metrics::backlog_stats;
    let _: fn(
        &analysis::comms::CommsTelemetry,
    ) -> LeibnizResult<Vec<analysis::comms::DataLatencySample>> =
        analysis::comms::data_latency_series;
    let _: fn(
        &analysis::comms::CommsTelemetry,
    ) -> LeibnizResult<Vec<analysis::comms::DataLatencySample>> =
        analysis::comms::metrics::data_latency_series;
    let _: fn(
        &analysis::comms::CommsTelemetry,
        &[AccessPass],
    ) -> LeibnizResult<Vec<analysis::comms::PassVolume>> = analysis::comms::per_pass_volume;
    let _: fn(
        &analysis::comms::CommsTelemetry,
        &[AccessPass],
    ) -> LeibnizResult<Vec<analysis::comms::PassVolume>> =
        analysis::comms::metrics::per_pass_volume;
    let _: fn(
        &analysis::comms::CommsTelemetry,
    ) -> LeibnizResult<Vec<analysis::comms::OverflowEvent>> = analysis::comms::overflow_events;
    let _: fn(
        &analysis::comms::CommsTelemetry,
    ) -> LeibnizResult<Vec<analysis::comms::OverflowEvent>> =
        analysis::comms::metrics::overflow_events;

    // mission/comms.rs RecorderSpec: the single spacecraft-RF-spec home.
    let recorder = RecorderSpec::new(1024.0, 512.0).expect("recorder should build");
    assert_eq!(recorder.capacity_bits(), 1024.0);
    assert_eq!(recorder.initial_fill_bits(), 512.0);
}
