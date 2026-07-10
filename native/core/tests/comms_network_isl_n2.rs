//! N2 ISL point-to-point simulation public-API integration tests.
//!
//! OWNER: P4-n2-integration-tests. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards
//! the re-export wiring of the N2 ISL layer (`IslChannelRequest`,
//! `IslDataFlowRequest`, `IslDataFlowResponse`,
//! `IslDataFlowSummary`, `IslDirectionReport`,
//! `IslDataFlowService` via `native_core::comms::network`) and its
//! composition with the landed C5 crosslink engine.
//!
//! ORACLES (the P4 contract; all exact `==` unless stated):
//! 1. A-to-B-only conservation: `initial_fill + cumulative_generated ==
//!    cumulative_delivered + source_fill + cumulative_dropped` at EVERY
//!    sample, `delivered ==` B store fill delta, and
//!    `transferred_bits_step` integrates to delivered;
//! 2. ISL windows equivalence: the response `a_to_b.windows`
//!    BIT-IDENTICAL (`to_bits`) to a direct
//!    `CrosslinkContactService::compute` on identical inputs,
//!    `closed[i] ==` grid-time membership in those windows (both
//!    endpoints inclusive), and with earth occluders every occluded
//!    sample has `transferred_bits_step == 0` while the Earth-limb gap
//!    closed-form epochs (`s_crit = 2 * acos(Re / R)`) bound the
//!    transfer window;
//! 3. backpressure when B's recorder is full: a small finite
//!    `destination_store` pins — the transfer stops EXACTLY at the free
//!    space (never one bit beyond), undelivered bits wait in A's
//!    buffer, `cumulative_dropped` stays 0 while A's own recorder has
//!    headroom, and drop-new accounting activates only when A overflows
//!    (AFTER the step's transfer);
//! 4. bidirectional A-to-B and B-to-A under `Fdd`: both directions'
//!    conservation exact, the A-to-B report BIT-IDENTICAL whether or
//!    not B-to-A marches alongside, and full-response bit-identical
//!    replay (`==` on `IslDataFlowResponse` across two simulate
//!    calls);
//! 5. `HalfDuplex` share on the shared ISL window: per-step transfer
//!    `== bits_per_step(rate, dt * share)` for A-to-B and
//!    `bits_per_step(rate, dt * (1 - share))` for B-to-A while both
//!    gates are closed, with abundant prefilled sources and
//!    infinite-headroom stores;
//! 6. schedule gating: an `a_to_b` schedule shrinks the closed samples
//!    to the intersection while `windows` stay RAW and `pass_count`
//!    counts the RAW windows;
//! 7. validation rejections propagate through the public API naming the
//!    field: `node_a == node_b`, mismatched `time_span` /
//!    `sample_step_s`, `HalfDuplex` with one direction, `schedule[i]`
//!    endpoint rules, and a ground-to-space `LinkSpec` rejected by the
//!    embedded crosslink boundary.
//!
//! Fixtures are self-contained copies of the `crosslink.rs` /
//! `comms_isl_relay_c5.rs` test idiom: an `IdentitySpice` stub
//! (identity `sxform`) for occlusion tests, a `NullSpice` (panicking
//! stub) for occluder-free tests, the coplanar circular kinematic pair
//! at R = 7000 km with exact Hermite derivatives (rates 1e-3 / 2e-3
//! rad/s, initial separation 0.4 rad, span 6000 s), X-band spacecraft
//! chains at both ends, and a hugely negative closure threshold where
//! the geometry gate must dominate. For closed-form transfer counts,
//! pick integer rates and steps so `bits_per_step` round-trips exactly
//! (the documented exactness guarantee).

use std::f64::consts::PI;

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        GainPattern, GroundTerminalSpec, LinkEnd, LinkSpec,
        crosslink::{CrosslinkContactRequest, CrosslinkContactService},
        network::{
            BufferCapacity, BufferSpec, Duplex, IslChannelRequest, IslDataFlowRequest,
            IslDataFlowResponse, IslDataFlowService, IslDataFlowSummary, IslDirectionReport,
            bits_per_step,
        },
        simulation::profile::DataGenerationProfile,
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::{BodyRegistry, global_body_registry},
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::RfPropagationConfig,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
        scenario::BodyRegistryKey,
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

// ---------------------------------------------------------------------------
// SpiceBackend stubs (self-contained copies of the crosslink.rs idiom)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity, so the
/// Earth-limb occlusion geometry has a closed-form oracle in J2000.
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
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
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

/// SPICE stub whose every frame query panics: proves the occluder-free
/// ISL simulation path never touches topocentric or body-fixed
/// machinery end to end (the N2 layer adds no hidden SPICE dependency
/// on top of the C5 no-occluder guarantee).
struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        unimplemented!()
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unimplemented!()
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unimplemented!()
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
// Kinematic fixture: the frozen coplanar circular pair
// ---------------------------------------------------------------------------

/// Frozen circular-pair geometry: both satellites at `R_ORBIT_KM`,
/// kinematic angular rates `N_A`/`N_B` rad/s, initial separation
/// `DELTA0` rad, so the separation angle is
/// `s(t) = DELTA0 + (N_B - N_A) * t`.
const R_ORBIT_KM: f64 = 7000.0;
const N_A_RAD_S: f64 = 1.0e-3;
const N_B_RAD_S: f64 = 2.0e-3;
const DELTA0_RAD: f64 = 0.4;
const SEPARATION_RATE_RAD_S: f64 = N_B_RAD_S - N_A_RAD_S;

/// Evaluation span, TDB `et` seconds.
const SPAN: (f64, f64) = (0.0, 6000.0);

/// Crosslink sample step, seconds (also the FROZEN default march grid).
const STEP_S: f64 = 30.0;

/// Samples on the shared single-home grid: `(6000 - 0) / 30 + 1`.
const N_SAMPLES: usize = 201;

/// Information bit rate, bit/s: the modem-absent FROZEN fallback rate.
const BIT_RATE_BPS: f64 = 2.0e6;

/// Framing overhead factor: the marched rate is
/// `BIT_RATE_BPS * OVERHEAD = 1e6 bit/s`, so a full 30 s step moves
/// exactly 30_000_000 bits (dyadic-exact integer products through
/// `bits_per_step`).
const OVERHEAD: f64 = 0.5;

/// The marched throughput-convention rate, bit/s.
const RATE_BPS: f64 = BIT_RATE_BPS * OVERHEAD;

/// Constant generation rate, bit/s: `4096 * 30 = 122_880` bits per step
/// exactly.
const GEN_RATE_BPS: f64 = 4096.0;

fn earth_frame() -> Frame {
    Frame {
        origin: FrameOrigin::CentralBody("earth".into()),
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    }
}

fn metadata(n_knots: usize) -> TrajectoryMetadata {
    TrajectoryMetadata {
        epoch_et: Some(0.0),
        state_layout: StateLayout::Translational6,
        accepted_steps: n_knots,
        rejected_steps: 0,
    }
}

/// Coplanar circular KINEMATIC trajectory: position
/// `R*[cos(theta), sin(theta), 0]`, velocity
/// `R*n*[-sin(theta), cos(theta), 0]` with `theta = delta0 + n*t`,
/// knots every `knot_dt_s` over `[0, 6000]`.
///
/// `with_derivatives` supplies the exact kinematic state derivatives
/// `[v, a]` (`a = -n^2 * r`) so Hermite interpolation reproduces the
/// circle to O((n*dt)^4) between knots — the analytic Earth-limb-epoch
/// test needs 1 s knots WITH derivatives to hold the Brent-refined
/// edges within 1e-3 s of the closed form (the crosslink.rs finding).
fn circular_trajectory(
    n_rad_s: f64,
    delta0_rad: f64,
    knot_dt_s: f64,
    with_derivatives: bool,
) -> Trajectory {
    let n_knots = (SPAN.1 / knot_dt_s).round() as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| knot_dt_s * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    let mut derivatives = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        let theta = delta0_rad + n_rad_s * t;
        let (s, c) = theta.sin_cos();
        let v = R_ORBIT_KM * n_rad_s;
        states.extend_from_slice(&[R_ORBIT_KM * c, R_ORBIT_KM * s, 0.0, -v * s, v * c, 0.0]);
        let a = R_ORBIT_KM * n_rad_s * n_rad_s;
        derivatives.extend_from_slice(&[-v * s, v * c, 0.0, -a * c, -a * s, 0.0]);
    }
    Trajectory::new(
        times.clone(),
        states,
        6,
        earth_frame(),
        UnitSystem::DimensionalKm,
        metadata(times.len()),
        with_derivatives.then_some(derivatives),
    )
    .expect("fixture trajectory should build")
}

/// Satellite A's trajectory (rate `N_A`, phase 0).
fn trajectory_a(knot_dt_s: f64, with_derivatives: bool) -> Trajectory {
    circular_trajectory(N_A_RAD_S, 0.0, knot_dt_s, with_derivatives)
}

/// Satellite B's trajectory (rate `N_B`, phase `DELTA0`).
fn trajectory_b(knot_dt_s: f64, with_derivatives: bool) -> Trajectory {
    circular_trajectory(N_B_RAD_S, DELTA0_RAD, knot_dt_s, with_derivatives)
}

// ---------------------------------------------------------------------------
// RF-chain and request fixtures (X-band spacecraft chains at both ends)
// ---------------------------------------------------------------------------

/// X-band spacecraft chain with BOTH a transmit and a receive path (both
/// ends of the ISL carry the identical subsystem, so the two directions
/// see the same symmetric geometry and budget).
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

/// Space-to-space link between the two trajectory-backed ends.
fn crosslink_spec(tx_trajectory: Trajectory, rx_trajectory: Trajectory) -> LinkSpec {
    LinkSpec {
        tx: LinkEnd::SpacecraftAntenna {
            trajectory: tx_trajectory,
            comms: spacecraft_subsystem(),
        },
        transmitter: "sc-tx".to_string(),
        rx: LinkEnd::SpacecraftAntenna {
            trajectory: rx_trajectory,
            comms: spacecraft_subsystem(),
        },
        receiver: "sc-rx".to_string(),
        bit_rate_bps: BIT_RATE_BPS,
        required_ebn0_db: 4.4,
        rf_propagation: RfPropagationConfig::FreeSpaceOnly,
        modem: None,
    }
}

fn earth_occluders() -> Vec<BodyRegistryKey> {
    vec![BodyRegistryKey::new("earth").expect("earth id should build")]
}

/// Crosslink contact search over the frozen span/step with a hugely
/// negative closure threshold: the geometry (occlusion) gate must
/// dominate — the link gate can never be the composite max.
fn crosslink_request(
    tx_trajectory: Trajectory,
    rx_trajectory: Trajectory,
    occluders: Vec<BodyRegistryKey>,
) -> CrosslinkContactRequest {
    CrosslinkContactRequest {
        link: crosslink_spec(tx_trajectory, rx_trajectory),
        occluders,
        skimming_altitude_km: 0.0,
        closure_threshold_db: -1.0e6,
        time_span: SPAN,
        sample_step_s: STEP_S,
        central_mu_km3_s2: 0.0,
        access_config: AccessConfig::default(),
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

/// One ISL direction: the crosslink search plus flow ingredients (no
/// schedule).
fn isl_channel(
    crosslink: CrosslinkContactRequest,
    generation: DataGenerationProfile,
    source_buffer: BufferSpec,
    destination_store: BufferSpec,
) -> IslChannelRequest {
    IslChannelRequest {
        crosslink,
        generation,
        source_buffer,
        destination_store,
        schedule: None,
    }
}

/// SATURATED direction: a huge finite recorder pre-filled with 2^51
/// bits and zero generation, so every closed step moves exactly the
/// allocated capacity (the closed-form fixture), into an
/// infinite-headroom store.
fn saturated_channel(crosslink: CrosslinkContactRequest) -> IslChannelRequest {
    isl_channel(
        crosslink,
        DataGenerationProfile::ConstantRate { rate_bps: 0.0 },
        finite_buffer(1 << 52, 1 << 51),
        infinite_buffer(0),
    )
}

fn isl_request(
    a_to_b: Option<IslChannelRequest>,
    b_to_a: Option<IslChannelRequest>,
    duplex: Duplex,
) -> IslDataFlowRequest {
    IslDataFlowRequest {
        node_a: "sat-a".to_string(),
        node_b: "sat-b".to_string(),
        a_to_b,
        b_to_a,
        duplex,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
    }
}

fn simulate_with_identity_spice(request: IslDataFlowRequest) -> IslDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    IslDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

fn simulate_with_null_spice(request: IslDataFlowRequest) -> IslDataFlowResponse {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    IslDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

// ---------------------------------------------------------------------------
// Assertion helpers
// ---------------------------------------------------------------------------

/// Whether `t` lies inside any window, BOTH endpoints inclusive (the
/// FROZEN closure-gate rule).
fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
    windows
        .iter()
        .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
}

/// BIT-IDENTICAL window comparison (`to_bits` on every f64 field — the
/// crosslink.rs oracle helper).
fn assert_windows_bit_identical(got: &[AccessPass], oracle: &[AccessPass]) {
    assert_eq!(got.len(), oracle.len(), "window counts differ");
    for (i, (a, b)) in got.iter().zip(oracle.iter()).enumerate() {
        assert_eq!(
            a.start_epoch_et().to_bits(),
            b.start_epoch_et().to_bits(),
            "window {i} start: {} vs {}",
            a.start_epoch_et(),
            b.start_epoch_et()
        );
        assert_eq!(
            a.end_epoch_et().to_bits(),
            b.end_epoch_et().to_bits(),
            "window {i} end: {} vs {}",
            a.end_epoch_et(),
            b.end_epoch_et()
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
}

/// The EXACT per-direction conservation identity at EVERY sample (u64
/// `==`, no tolerance): `initial_source_fill + cumulative_generated ==
/// cumulative_delivered + source_fill + cumulative_dropped`, `delivered
/// ==` the destination-store fill delta, and `transferred_bits_step`
/// integrates to the delivered total (with the frozen final-sample 0).
/// Also pins every report channel parallel to the shared `n`-sample
/// grid.
fn assert_exact_conservation(report: &IslDirectionReport, n: usize, slot: &str) {
    let series = &report.series;
    for (name, len) in [
        ("windows-independent margin_db", report.margin_db.len()),
        ("occluded", report.occluded.len()),
        ("closed", report.closed.len()),
        ("rate_bps", report.rate_bps.len()),
        ("source_fill_bits", series.source_fill_bits.len()),
        ("destination_fill_bits", series.destination_fill_bits.len()),
        ("transferred_bits_step", series.transferred_bits_step.len()),
        (
            "cumulative_generated_bits",
            series.cumulative_generated_bits.len(),
        ),
        (
            "cumulative_delivered_bits",
            series.cumulative_delivered_bits.len(),
        ),
        (
            "cumulative_dropped_bits",
            series.cumulative_dropped_bits.len(),
        ),
    ] {
        assert_eq!(len, n, "{slot} report channel {name} length");
    }
    let initial_source = series.source_fill_bits[0];
    let initial_store = series.destination_fill_bits[0];
    for i in 0..n {
        assert_eq!(
            initial_source + series.cumulative_generated_bits[i],
            series.cumulative_delivered_bits[i]
                + series.source_fill_bits[i]
                + series.cumulative_dropped_bits[i],
            "{slot} source-side conservation at sample {i}"
        );
        assert_eq!(
            series.cumulative_delivered_bits[i],
            series.destination_fill_bits[i] - initial_store,
            "{slot} delivered == store fill delta at sample {i}"
        );
    }
    assert_eq!(
        series.transferred_bits_step[n - 1],
        0,
        "{slot} final-sample transfer is 0 (no step follows)"
    );
    assert_eq!(
        series.transferred_bits_step.iter().sum::<u64>(),
        series.cumulative_delivered_bits[n - 1],
        "{slot} transferred integrates to delivered"
    );
}

// ---------------------------------------------------------------------------
// (n2-t1) MILESTONE KEY TEST: A-to-B-only conservation
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle, EXACT integer `==`): A generates
/// into a small finite recorder that overflows during the Earth-limb
/// blockage gap and fully drains over the two ISL windows — the
/// conservation identity holds at EVERY sample with every term
/// (generated, delivered, buffered, dropped) non-vacuous, delivered
/// equals B's store fill delta, and the per-step transfers integrate to
/// the delivered total.
#[test]
fn a_to_b_only_conservation_exact_at_every_sample() {
    // 2^24-bit recorder vs ~18.8 Mbit generated over the ~4589 s
    // blockage gap: the recorder must overflow (drop-new) between the
    // two windows and drain at the 30 Mbit/step cap inside them.
    let channel = isl_channel(
        crosslink_request(
            trajectory_a(60.0, false),
            trajectory_b(60.0, false),
            earth_occluders(),
        ),
        DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
        finite_buffer(1 << 24, 0),
        finite_buffer(1 << 50, 0),
    );
    let response = simulate_with_identity_spice(isl_request(Some(channel), None, Duplex::Fdd));

    assert!(response.b_to_a.is_none(), "no B-to-A was requested");
    assert!(
        response.summary.b_to_a.is_none(),
        "no B-to-A summary either"
    );
    let report = response.a_to_b.as_ref().expect("a_to_b report");
    let n = response.times_s.len();
    assert_eq!(n, N_SAMPLES, "the shared single-home grid count");
    let summary: IslDataFlowSummary = response.summary;
    assert_eq!(summary.sample_count, n);

    // Grid times: start + i * dt as the PRODUCT, bit-exact.
    for (i, &t) in response.times_s.iter().enumerate() {
        assert_eq!(
            t.to_bits(),
            (SPAN.0 + i as f64 * STEP_S).to_bits(),
            "sample {i} grid time"
        );
    }

    // The Earth-limb geometry splits the span into exactly two RAW
    // windows; the drain gate is RAW window membership (no schedule),
    // both endpoints inclusive; the rate column is the modem-absent
    // FROZEN fallback scaled by the overhead factor.
    assert_eq!(report.windows.len(), 2, "two Earth-limb windows");
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        assert_eq!(
            report.closed[i],
            in_any_window(&report.windows, t_i),
            "sample {i} gate"
        );
        assert_eq!(
            report.rate_bps[i].to_bits(),
            RATE_BPS.to_bits(),
            "sample {i} rate"
        );
    }

    // EXACT conservation at every sample (the oracle-1 identity), with
    // every term non-vacuous.
    assert_exact_conservation(report, n, "a_to_b");
    let last = n - 1;
    let series = &report.series;
    assert!(
        series.cumulative_generated_bits[last] > 0,
        "the fixture must generate"
    );
    assert!(
        series.cumulative_delivered_bits[last] > 0,
        "the fixture must deliver during the windows"
    );
    assert!(
        series.cumulative_dropped_bits[last] > 0,
        "the recorder must overflow during the blockage gap"
    );
    assert_eq!(
        series.source_fill_bits[last], 0,
        "the second window fully drains the recorder"
    );
    let gen_step_bits = bits_per_step(GEN_RATE_BPS, STEP_S).expect("generation should compute");
    assert_eq!(gen_step_bits, 122_880, "dyadic-exact fixture generation");
    assert_eq!(
        series.cumulative_generated_bits[last],
        last as u64 * gen_step_bits,
        "constant-rate generation closed form ((n - 1) uniform steps)"
    );

    // Summary totals mirror the series' last state-at-sample entries.
    let totals = summary.a_to_b.expect("a_to_b totals");
    assert_eq!(
        totals.generated_bits,
        series.cumulative_generated_bits[last]
    );
    assert_eq!(
        totals.delivered_bits,
        series.cumulative_delivered_bits[last]
    );
    assert_eq!(totals.dropped_bits, series.cumulative_dropped_bits[last]);
    assert_eq!(totals.source_fill_end_bits, series.source_fill_bits[last]);
    assert_eq!(
        totals.store_fill_end_bits,
        series.destination_fill_bits[last]
    );
    assert_eq!(totals.pass_count, report.windows.len());

    // The store fill is non-decreasing (v1 has no onboard consumption).
    for i in 1..n {
        assert!(
            series.destination_fill_bits[i] >= series.destination_fill_bits[i - 1],
            "store fill must not decrease at sample {i}"
        );
    }
}

// ---------------------------------------------------------------------------
// (n2-t2) MILESTONE KEY TEST: ISL windows equivalence + Earth-limb bounds
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: the response windows are BIT-IDENTICAL
/// (`to_bits`) to a direct `CrosslinkContactService::compute` on
/// identical inputs (capacity/closure/occlusion NEVER recomputed by the
/// N2 layer), the drain gate is grid-time window membership with both
/// endpoints inclusive, the margin/occluded report columns bit-match
/// the C5 series (default grid: `j = i`), every occluded sample moves
/// zero bits, and the transfer window is bounded by the Earth-limb
/// closed-form epochs `t1 = (s_crit - DELTA0)/k`,
/// `t2 = (2*pi - s_crit - DELTA0)/k` with `s_crit = 2*acos(Re/R)`.
#[test]
fn isl_windows_equal_direct_crosslink_compute_and_occlusion_bounds_transfer() {
    // Exact Hermite derivatives at 1 s knots hold the Brent-refined
    // window edges within 1e-3 s of the closed form (the crosslink.rs
    // finding); brent_tol 1e-6 sharpens the refinement to match.
    let build_crosslink = || {
        let mut request = crosslink_request(
            trajectory_a(1.0, true),
            trajectory_b(1.0, true),
            earth_occluders(),
        );
        request.access_config = AccessConfig {
            brent_tol_s: 1.0e-6,
            ..AccessConfig::default()
        };
        request
    };

    // Direct C5 oracle on IDENTICAL inputs (fresh identical Context).
    let direct = {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        CrosslinkContactService::compute(build_crosslink(), ctx)
            .expect("direct crosslink compute should run")
    };

    // ISL run with a saturated source: every closed non-final step
    // moves exactly the 30 Mbit cap, so the transfer window IS the
    // closure window.
    let response = simulate_with_identity_spice(isl_request(
        Some(saturated_channel(build_crosslink())),
        None,
        Duplex::Fdd,
    ));
    let report = response.a_to_b.as_ref().expect("a_to_b report");
    let n = response.times_s.len();
    assert_eq!(n, N_SAMPLES);

    // Windows equivalence, BIT-IDENTICAL.
    assert_eq!(report.windows.len(), 2, "two Earth-limb windows");
    assert_windows_bit_identical(&report.windows, &direct.windows);

    // Earth-limb closed-form epochs of the frozen circular pair.
    let earth_radius_km = global_body_registry()
        .get("earth")
        .expect("earth should be registered")
        .radius_km;
    let s_crit = 2.0 * (earth_radius_km / R_ORBIT_KM).acos();
    let t1 = (s_crit - DELTA0_RAD) / SEPARATION_RATE_RAD_S;
    let t2 = (2.0 * PI - s_crit - DELTA0_RAD) / SEPARATION_RATE_RAD_S;
    assert!(
        SPAN.0 < t1 && t1 < t2 && t2 < SPAN.1,
        "fixture geometry: the blockage gap lies inside the span"
    );

    let cap_bits = bits_per_step(RATE_BPS, STEP_S).expect("cap should compute");
    assert_eq!(cap_bits, 30_000_000, "dyadic-exact fixture cap");
    let last = n - 1;
    assert_eq!(direct.series.len(), n, "default grid: j = i");
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;

        // The drain gate is window membership at the grid time, both
        // endpoints inclusive.
        assert_eq!(
            report.closed[i],
            in_any_window(&report.windows, t_i),
            "sample {i} gate"
        );

        // Report columns bit-match the C5 series via the identity
        // index mapping (the C6 steps 5a/5b rule on the default grid).
        assert_eq!(
            report.margin_db[i].to_bits(),
            direct.series[i].margin_db.to_bits(),
            "sample {i} margin column"
        );
        assert_eq!(
            report.occluded[i], direct.series[i].occluded,
            "sample {i} occluded column"
        );

        // The occluded flag matches the strict-interior closed form
        // (grid samples sit several seconds away from the limb
        // crossings, far beyond the 1e-3 s edge tolerance).
        assert_eq!(
            report.occluded[i],
            t_i > t1 && t_i < t2,
            "sample {i} occlusion closed form at t = {t_i}"
        );

        // Occluded samples move ZERO bits.
        let transferred = report.series.transferred_bits_step[i];
        if report.occluded[i] {
            assert_eq!(transferred, 0, "occluded sample {i} must move no bits");
        }

        // The Earth-limb epochs bound the transfer window, and the
        // saturated source moves exactly the cap on every closed
        // non-final step.
        if transferred > 0 {
            assert!(
                t_i <= t1 + 1.0e-3 || t_i >= t2 - 1.0e-3,
                "sample {i} transfers at t = {t_i} outside the closed-form \
                 windows [0, {t1}] and [{t2}, 6000]"
            );
        }
        let expected = if i < last && report.closed[i] {
            cap_bits
        } else {
            0
        };
        assert_eq!(transferred, expected, "sample {i} saturated transfer");
    }

    // Non-vacuous: the span must contain both clear and blocked
    // samples.
    assert!(report.occluded.iter().any(|&occluded| occluded));
    assert!(report.occluded.iter().any(|&occluded| !occluded));
    assert_exact_conservation(report, n, "a_to_b");
}

// ---------------------------------------------------------------------------
// (n2-t3) MILESTONE KEY TEST: backpressure when B's recorder is full
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: a small finite destination store pins — the
/// transfer stops EXACTLY at the free space (never one bit beyond), the
/// undelivered bits wait in A's buffer with zero drops while A has
/// headroom; and with A's own recorder full, drop-new accounting
/// activates only AFTER the step's transfer (the step that frees
/// destination space drops nothing).
#[test]
fn destination_backpressure_stops_exactly_and_drop_new_after_transfer() {
    // Occluder-free + hugely negative threshold: one whole-span window,
    // the gate closed at every sample (NullSpice proves no SPICE is
    // touched).
    let no_occluder_crosslink = || {
        crosslink_request(
            trajectory_a(60.0, false),
            trajectory_b(60.0, false),
            Vec::new(),
        )
    };

    // Part 1 — the transfer stops exactly at the free space. A holds
    // 2^30 bits (no generation); B's store has exactly 100 Mbit free
    // against the 30 Mbit/step cap: 30M, 30M, 30M, 10M, then 0 forever.
    const A_INITIAL_BITS: u64 = 1 << 30;
    const STORE_CAPACITY_BITS: u64 = 100_000_000;
    let channel = isl_channel(
        no_occluder_crosslink(),
        DataGenerationProfile::ConstantRate { rate_bps: 0.0 },
        finite_buffer(1 << 50, A_INITIAL_BITS),
        finite_buffer(STORE_CAPACITY_BITS, 0),
    );
    let response = simulate_with_null_spice(isl_request(Some(channel), None, Duplex::Fdd));
    let report = response.a_to_b.as_ref().expect("a_to_b report");
    let n = response.times_s.len();
    assert_eq!(n, N_SAMPLES);
    assert!(
        report.closed.iter().all(|&closed| closed),
        "occluder-free fixture: the gate is closed at every sample"
    );

    let series = &report.series;
    let cap_bits = bits_per_step(RATE_BPS, STEP_S).expect("cap should compute");
    for i in 0..n {
        let expected = match i {
            0..=2 => cap_bits,
            3 => STORE_CAPACITY_BITS - 3 * cap_bits, // exactly the free space
            _ => 0,
        };
        assert_eq!(
            series.transferred_bits_step[i], expected,
            "step {i} transfer"
        );
        assert!(
            series.destination_fill_bits[i] <= STORE_CAPACITY_BITS,
            "sample {i}: never one bit beyond the store capacity"
        );
    }
    let last = n - 1;
    assert_eq!(
        series.destination_fill_bits[last], STORE_CAPACITY_BITS,
        "the store pins exactly full"
    );
    assert_eq!(
        series.source_fill_bits[last],
        A_INITIAL_BITS - STORE_CAPACITY_BITS,
        "undelivered bits wait in A's buffer"
    );
    assert_eq!(
        series.cumulative_dropped_bits[last], 0,
        "no drops anywhere: A's recorder has headroom"
    );
    assert_exact_conservation(report, n, "a_to_b");

    // Part 2 — drop-new activates only when A overflows, AFTER the
    // step's transfer. A starts FULL (1_000_000 bits) generating
    // 122_880 bits/step; B's store has 200_000 bits of free space.
    // Step 0 transfers 200_000 (freeing A below capacity): NO drop.
    // Step 1 transfers 0 (store full): A clamps, dropping 45_760.
    // Every later step drops the full 122_880 generated bits.
    const A_CAPACITY_BITS: u64 = 1_000_000;
    const STORE_FREE_BITS: u64 = 200_000;
    let channel = isl_channel(
        no_occluder_crosslink(),
        DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
        finite_buffer(A_CAPACITY_BITS, A_CAPACITY_BITS),
        finite_buffer(STORE_FREE_BITS, 0),
    );
    let response = simulate_with_null_spice(isl_request(Some(channel), None, Duplex::Fdd));
    let report = response.a_to_b.as_ref().expect("a_to_b report");
    let series = &report.series;
    let gen_step_bits = bits_per_step(GEN_RATE_BPS, STEP_S).expect("generation should compute");

    assert_eq!(
        series.transferred_bits_step[0], STORE_FREE_BITS,
        "step 0 fills the store exactly"
    );
    assert_eq!(
        series.cumulative_dropped_bits[1], 0,
        "step 0 drops NOTHING: the transfer freed space before the \
         drop-new clamp (drop-new AFTER transfer)"
    );
    // Closed form: after step 0, A holds capacity + gen - transfer =
    // 922_880 bits; step 1 adds gen (1_045_760 available), transfers 0,
    // clamps back to capacity — dropping 2*gen - transfer = 45_760.
    assert_eq!(
        series.cumulative_dropped_bits[2],
        2 * gen_step_bits - STORE_FREE_BITS,
        "step 1 drops exactly the overflow left after step 0's transfer"
    );
    assert_eq!(series.cumulative_dropped_bits[2], 45_760);
    for i in 3..series.cumulative_dropped_bits.len() {
        assert_eq!(
            series.cumulative_dropped_bits[i] - series.cumulative_dropped_bits[i - 1],
            gen_step_bits,
            "step {} drops the full generated volume (A pinned full, \
             store pinned full)",
            i - 1
        );
        assert_eq!(
            series.transferred_bits_step[i - 1],
            0,
            "step {} moves nothing against the full store",
            i - 1
        );
    }
    assert_eq!(
        series.destination_fill_bits[N_SAMPLES - 1],
        STORE_FREE_BITS,
        "a full store backpressures permanently (no consumption in v1)"
    );
    assert_exact_conservation(report, N_SAMPLES, "a_to_b");
}

// ---------------------------------------------------------------------------
// (n2-t4) MILESTONE KEY TEST: bidirectional FDD + bit-identical replay
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: under `Fdd` the two directions are independent —
/// the A-to-B report is BIT-IDENTICAL whether or not B-to-A marches
/// alongside, both directions' conservation identities hold exactly,
/// and two full simulate calls replay bit-identically (`==` on the
/// whole `PartialEq` response).
#[test]
fn fdd_bidirectional_independent_conserving_and_replays_bit_identically() {
    // A-to-B: generation into an overflowing recorder (the t1 fixture);
    // B-to-A: a prefilled recorder draining the other way over the SAME
    // symmetric geometry (tx/rx trajectories swapped).
    let a_to_b = || {
        isl_channel(
            crosslink_request(
                trajectory_a(60.0, false),
                trajectory_b(60.0, false),
                earth_occluders(),
            ),
            DataGenerationProfile::ConstantRate {
                rate_bps: GEN_RATE_BPS,
            },
            finite_buffer(1 << 24, 0),
            finite_buffer(1 << 50, 0),
        )
    };
    let b_to_a = || {
        isl_channel(
            crosslink_request(
                trajectory_b(60.0, false),
                trajectory_a(60.0, false),
                earth_occluders(),
            ),
            DataGenerationProfile::ConstantRate { rate_bps: 8192.0 },
            finite_buffer(1 << 30, 1 << 26),
            finite_buffer(1 << 50, 0),
        )
    };

    let alone = simulate_with_identity_spice(isl_request(Some(a_to_b()), None, Duplex::Fdd));
    let both =
        simulate_with_identity_spice(isl_request(Some(a_to_b()), Some(b_to_a()), Duplex::Fdd));

    // FDD independence: the A-to-B report is bit-identical with or
    // without the B-to-A direction marching alongside.
    assert_eq!(
        both.a_to_b, alone.a_to_b,
        "FDD: B-to-A's presence must not perturb A-to-B"
    );
    assert_eq!(both.summary.a_to_b, alone.summary.a_to_b);
    assert!(alone.b_to_a.is_none());
    assert_windows_bit_identical(
        &both.a_to_b.as_ref().expect("a_to_b report").windows,
        &alone.a_to_b.as_ref().expect("a_to_b report").windows,
    );

    // Both directions conserve exactly and actually deliver.
    let n = both.times_s.len();
    assert_eq!(n, N_SAMPLES);
    let a_report = both.a_to_b.as_ref().expect("a_to_b report");
    let b_report = both.b_to_a.as_ref().expect("b_to_a report");
    assert_exact_conservation(a_report, n, "a_to_b");
    assert_exact_conservation(b_report, n, "b_to_a");
    assert!(
        both.summary.a_to_b.expect("a_to_b totals").delivered_bits > 0,
        "A-to-B must deliver"
    );
    assert!(
        both.summary.b_to_a.expect("b_to_a totals").delivered_bits > 0,
        "B-to-A must deliver"
    );

    // Symmetric geometry: the two directions see identical RAW windows
    // (identical chains at both ends, tx/rx swapped).
    assert_eq!(
        a_report.windows, b_report.windows,
        "symmetric fixture windows"
    );

    // Full-response bit-identical replay through public paths only.
    let replay =
        simulate_with_identity_spice(isl_request(Some(a_to_b()), Some(b_to_a()), Duplex::Fdd));
    assert_eq!(both, replay, "bit-identical replay is a REQUIRED invariant");
}

// ---------------------------------------------------------------------------
// (n2-t5) MILESTONE KEY TEST: half-duplex share on the shared ISL window
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: `HalfDuplex { downlink_share }` reads the share
/// as the A-to-B (first-slot) fraction — with abundant prefilled
/// sources, infinite-headroom stores, and both gates closed at every
/// sample, every non-final step moves EXACTLY
/// `bits_per_step(rate, dt * share)` A-to-B and
/// `bits_per_step(rate, dt * (1 - share))` B-to-A.
#[test]
fn half_duplex_share_splits_the_shared_isl_window_exactly() {
    const SHARE: f64 = 0.25;
    let response = simulate_with_null_spice(isl_request(
        Some(saturated_channel(crosslink_request(
            trajectory_a(60.0, false),
            trajectory_b(60.0, false),
            Vec::new(),
        ))),
        Some(saturated_channel(crosslink_request(
            trajectory_b(60.0, false),
            trajectory_a(60.0, false),
            Vec::new(),
        ))),
        Duplex::HalfDuplex {
            downlink_share: SHARE,
        },
    ));
    let a_report = response.a_to_b.as_ref().expect("a_to_b report");
    let b_report = response.b_to_a.as_ref().expect("b_to_a report");
    let n = response.times_s.len();
    assert_eq!(n, N_SAMPLES);

    // Occluder-free with a hugely negative threshold: both gates are
    // closed at every sample, so every step takes the BOTH-closed arm
    // of the frozen allocation rule.
    assert!(a_report.closed.iter().all(|&closed| closed));
    assert!(b_report.closed.iter().all(|&closed| closed));

    // dt * share = 7.5 s and dt * (1 - share) = 22.5 s at rate 1e6:
    // 7_500_000 / 22_500_000 bits — dyadic-exact products.
    let a_step_bits = bits_per_step(RATE_BPS, STEP_S * SHARE).expect("A share should compute");
    let b_step_bits =
        bits_per_step(RATE_BPS, STEP_S * (1.0 - SHARE)).expect("B share should compute");
    assert_eq!(a_step_bits, 7_500_000, "dyadic-exact A-to-B share cap");
    assert_eq!(b_step_bits, 22_500_000, "dyadic-exact B-to-A share cap");
    let last = n - 1;
    for i in 0..n {
        let (expected_a, expected_b) = if i < last {
            (a_step_bits, b_step_bits)
        } else {
            (0, 0)
        };
        assert_eq!(
            a_report.series.transferred_bits_step[i], expected_a,
            "A-to-B step {i}: share of the shared step"
        );
        assert_eq!(
            b_report.series.transferred_bits_step[i], expected_b,
            "B-to-A step {i}: complement share of the shared step"
        );
    }
    assert_eq!(
        a_report.series.cumulative_delivered_bits[last],
        last as u64 * a_step_bits
    );
    assert_eq!(
        b_report.series.cumulative_delivered_bits[last],
        last as u64 * b_step_bits
    );
    assert_exact_conservation(a_report, n, "a_to_b");
    assert_exact_conservation(b_report, n, "b_to_a");
}

// ---------------------------------------------------------------------------
// (n2-t6) Schedule gating: closed shrinks, windows stay RAW
// ---------------------------------------------------------------------------

/// An `a_to_b` C8 schedule shrinks the closed samples to the
/// intersection with the RAW crosslink windows while the report
/// `windows` stay RAW and `pass_count` counts the RAW windows; an EMPTY
/// schedule is valid and closes the gate entirely.
#[test]
fn schedule_gates_a_to_b_while_windows_stay_raw() {
    let build_channel = || {
        saturated_channel(crosslink_request(
            trajectory_a(60.0, false),
            trajectory_b(60.0, false),
            earth_occluders(),
        ))
    };
    let ungated =
        simulate_with_identity_spice(isl_request(Some(build_channel()), None, Duplex::Fdd));
    let raw_windows = ungated
        .a_to_b
        .as_ref()
        .expect("a_to_b report")
        .windows
        .clone();
    assert_eq!(raw_windows.len(), 2, "two RAW Earth-limb windows");

    // Schedule interval strictly inside the first RAW window: the gate
    // becomes exactly [60, 240].
    const SCHEDULE_SPAN: (f64, f64) = (60.0, 240.0);
    assert!(
        SCHEDULE_SPAN.0 > raw_windows[0].start_epoch_et()
            && SCHEDULE_SPAN.1 < raw_windows[0].end_epoch_et(),
        "fixture geometry: the schedule must clip window 0"
    );
    let mut gated_channel = build_channel();
    gated_channel.schedule = Some(vec![SCHEDULE_SPAN]);
    let gated = simulate_with_identity_spice(isl_request(Some(gated_channel), None, Duplex::Fdd));

    // Report windows stay RAW; the gate surfaces only through `closed`:
    // membership of the single intersected interval, both endpoints
    // inclusive. The saturated source makes delivery follow the clipped
    // gate exactly.
    let report = gated.a_to_b.as_ref().expect("a_to_b report");
    assert_eq!(report.windows, raw_windows, "report windows stay RAW");
    let n = gated.times_s.len();
    let last = n - 1;
    let cap_bits = bits_per_step(RATE_BPS, STEP_S).expect("cap should compute");
    let mut closed_steps = 0u64;
    for i in 0..n {
        let t_i = SPAN.0 + i as f64 * STEP_S;
        let expected_closed = t_i >= SCHEDULE_SPAN.0 && t_i <= SCHEDULE_SPAN.1;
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
        gated.summary.a_to_b.expect("a_to_b totals").pass_count,
        raw_windows.len(),
        "pass_count counts the RAW windows (schedule-independent)"
    );
    assert_exact_conservation(report, n, "a_to_b");

    // An EMPTY schedule is valid: zero scheduled contact time — the
    // gate is never open, nothing is delivered, windows stay RAW.
    let mut blocked_channel = build_channel();
    blocked_channel.schedule = Some(Vec::new());
    let blocked =
        simulate_with_identity_spice(isl_request(Some(blocked_channel), None, Duplex::Fdd));
    let report = blocked.a_to_b.as_ref().expect("a_to_b report");
    assert!(report.closed.iter().all(|&closed| !closed));
    assert_eq!(
        blocked
            .summary
            .a_to_b
            .expect("a_to_b totals")
            .delivered_bits,
        0
    );
    assert_eq!(report.windows, raw_windows, "windows stay RAW");
    assert_exact_conservation(report, blocked.times_s.len(), "a_to_b");
}

// ---------------------------------------------------------------------------
// (n2-t7) Validation rejections through the public API
// ---------------------------------------------------------------------------

/// The N2 validation rules reject through the public `Validatable`
/// boundary, naming the field: identical node names, mismatched grids,
/// `HalfDuplex` with one direction, malformed schedule intervals
/// (naming the slot and index), and a ground-to-space link rejected by
/// the embedded crosslink boundary.
#[test]
fn validation_rejections_name_the_field() {
    fn expect_rejects(request: IslDataFlowRequest, needles: &[&str]) {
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

    let base_channel = || {
        isl_channel(
            crosslink_request(
                trajectory_a(60.0, false),
                trajectory_b(60.0, false),
                Vec::new(),
            ),
            DataGenerationProfile::ConstantRate {
                rate_bps: GEN_RATE_BPS,
            },
            finite_buffer(1 << 24, 0),
            finite_buffer(1 << 30, 0),
        )
    };
    let reversed_channel = || {
        isl_channel(
            crosslink_request(
                trajectory_b(60.0, false),
                trajectory_a(60.0, false),
                Vec::new(),
            ),
            DataGenerationProfile::ConstantRate {
                rate_bps: GEN_RATE_BPS,
            },
            finite_buffer(1 << 24, 0),
            finite_buffer(1 << 30, 0),
        )
    };

    // The base request itself validates (the rejections below are each
    // a single mutation away from it).
    isl_request(Some(base_channel()), Some(reversed_channel()), Duplex::Fdd)
        .validate()
        .expect("the base fixture request should validate");

    // Identical node names.
    let mut request = isl_request(Some(base_channel()), None, Duplex::Fdd);
    request.node_b = request.node_a.clone();
    expect_rejects(request, &["node_a", "node_b"]);

    // No direction at all.
    expect_rejects(
        isl_request(None, None, Duplex::Fdd),
        &["at least one direction"],
    );

    // HalfDuplex with a single direction.
    expect_rejects(
        isl_request(
            Some(base_channel()),
            None,
            Duplex::HalfDuplex {
                downlink_share: 0.5,
            },
        ),
        &["HalfDuplex", "BOTH directions"],
    );

    // Mismatched time_span between the two crosslinks (still contained
    // in both trajectories, so the per-slot boundary passes first).
    let mut mismatched = reversed_channel();
    mismatched.crosslink.time_span = (0.0, 3000.0);
    expect_rejects(
        isl_request(Some(base_channel()), Some(mismatched), Duplex::Fdd),
        &["identical time_span"],
    );

    // Mismatched sample_step_s.
    let mut mismatched = reversed_channel();
    mismatched.crosslink.sample_step_s = 60.0;
    expect_rejects(
        isl_request(Some(base_channel()), Some(mismatched), Duplex::Fdd),
        &["identical sample_step_s"],
    );

    // Schedule rule (g): degenerate interval names the slot and index.
    let mut degenerate = base_channel();
    degenerate.schedule = Some(vec![(120.0, 120.0)]);
    expect_rejects(
        isl_request(Some(degenerate), None, Duplex::Fdd),
        &["a_to_b.schedule[0]", "strictly"],
    );

    // Schedule rule (g): non-finite endpoint.
    let mut non_finite = base_channel();
    non_finite.schedule = Some(vec![(f64::NAN, 100.0)]);
    expect_rejects(
        isl_request(Some(non_finite), None, Duplex::Fdd),
        &["a_to_b.schedule[0]", "finite"],
    );

    // Schedule rule (g) on the OTHER slot names b_to_a.
    let mut reversed_bad = reversed_channel();
    reversed_bad.schedule = Some(vec![(200.0, 100.0)]);
    expect_rejects(
        isl_request(Some(base_channel()), Some(reversed_bad), Duplex::Fdd),
        &["b_to_a.schedule[0]"],
    );

    // Overhead efficiency outside (0.0, 1.0].
    let mut request = isl_request(Some(base_channel()), None, Duplex::Fdd);
    request.overhead_efficiency = 1.5;
    expect_rejects(request, &["overhead_efficiency"]);

    // A ground-to-space (uplink) LinkSpec is rejected by the embedded
    // crosslink boundary, naming the actual direction.
    let ground_terminal = GroundTerminalSpec::new(
        GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid"),
    )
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
    .expect("transmitters should validate");
    let mut ground_to_space = base_channel();
    ground_to_space.crosslink.link.tx = LinkEnd::GroundTerminal {
        terminal: ground_terminal,
    };
    ground_to_space.crosslink.link.transmitter = "gs-tx".to_string();
    expect_rejects(
        isl_request(Some(ground_to_space), None, Duplex::Fdd),
        &["must be crosslink", "uplink"],
    );
}
