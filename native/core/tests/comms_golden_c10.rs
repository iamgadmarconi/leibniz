//! C10 golden fixed-seed end-to-end tests over the comms core services.
//!
//! OWNER: c10-rust-examples-golden. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it also
//! guards the re-export wiring of the C2/C6/C7/C8 service surfaces
//! (`ContactService`, `CommsDataFlowService`, `ContactBatchService`,
//! `GreedyPriorityScheduler`).
//!
//! FROZEN conventions under test:
//! - Determinism: the whole comms pipeline is deterministic BY
//!   CONSTRUCTION — no RNG is used anywhere in the C1-C9 production
//!   code (the seeded `math/rng.rs` substreams exist for stochastic
//!   models, but no comms model draws from them), so two in-process
//!   runs must replay every f64 output BIT-IDENTICALLY (`to_bits`
//!   tolerance 0): windows, every series column, every telemetry
//!   channel, schedule epochs.
//! - Margin sign: `margin_db = achieved - required`; the link closes
//!   iff `margin_db >= closure_threshold_db`.
//! - Doppler sign: `f_rx = f_tx * (1 - range_rate/c)`, positive range
//!   rate = opening.
//! - Throughput: achieved bits = integral of `rate * (1 - FER)` over
//!   scheduled INTERSECT link-closed intervals; protocol overhead as a
//!   single efficiency factor; conservation identity generated =
//!   downlinked + stored + dropped.
//! - Time is TDB `et` seconds past J2000 everywhere.
//!
//! EMBEDDED GOLDEN CONSTANTS: the `golden` module below was produced by
//! running this exact fixture once and embedding the printed values.
//! Documented tolerances (each restated inline at its assertion):
//! epochs 1e-6 s absolute; dB / Hz / Wh columns 1e-9 absolute; bits
//! 1e-6 absolute; ids, counts, and orders exact.
//!
//! REGENERATION recipe (after an INTENDED behavior change only):
//!   cargo test -p native-core --test comms_golden_c10 -- \
//!     --ignored regen_print_golden_constants --nocapture
//! then replace the whole `mod golden` block with the printed one, and
//! update `validation/baselines/comms_c10_golden.json` via the
//! `LEIBNIZ_REGEN_GOLDEN=1` path of the leibniz-config golden test
//! (see native/config/tests/comms_golden_c10.rs).
//!
//! Fixtures: an analytic two-body circular equatorial LEO sampled on a
//! fixed 60 s grid (the comms_contacts_c2.rs knotted-trajectory
//! construction), an equatorial station terminal with a full X-band RF
//! chain, the 4-rung DVB-S2 modem ladder under threshold-hysteresis
//! ACM, and the `itu_analytic` atmosphere. SPICE stubs are
//! self-contained copies of the per-file idioms: `IdentitySpice` from
//! comms_scheduling_c8.rs (identity pxform/sxform, so ECEF equals
//! J2000) and `SunSpice` from comms_power_c7.rs (identity rotations
//! plus an `spkezr` arm answering the sun query with a fabricated fixed
//! sun state).

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService,
        ContactBatchItem, ContactBatchItemResult, ContactBatchService, ContactRequest,
        ContactResult, ContactSamplePoint, ContactScheduler, ContactService, ContactSource,
        DataGenerationProfile, GainPattern, GreedyPriorityScheduler, GroundTerminalSpec,
        LinkBudgetRequest, LinkDirection, ModemConfig, RejectionReason, Schedule, ScheduleMetrics,
        StationCapacity,
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::{RainPolarization, RfPropagationConfig},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
            TransmitterSpec,
        },
        power::{BatterySpec, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec},
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stubs (per-file idiom copies)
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
/// J2000 and the circular-orbit pass geometry has closed forms
/// (comms_scheduling_c8.rs idiom). `spkezr` stays unreachable
/// (earth-to-earth frame hops never translate).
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

/// Fabricated sun placement, km: order 1 au on the +x axis, so the
/// spacecraft is eclipsed over the far (-x) arc of its equatorial orbit
/// (cylindrical shadow) — both battery clamps get exercised.
const SUN_POS_KM: [f64; 3] = [1.496e8, 0.0, 0.0];

/// SPICE stub extending the identity idiom with a fabricated sun
/// ephemeris (comms_power_c7.rs idiom): identity body-fixed rotation
/// plus an `spkezr` arm answering the `CelestialBody::state_at` sun
/// query (target NAIF `"10"`, observer earth `"399"`, frame `"J2000"`)
/// with a fixed position and zero velocity.
struct SunSpice {
    sun_pos_km: [f64; 3],
}

impl SpiceBackend for SunSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
            .with(SpiceCapability::EphemerisStates)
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
        target: &str,
        _et: f64,
        frame: &str,
        _abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        if target == "10" && observer == "399" && frame == "J2000" {
            Ok([
                self.sun_pos_km[0],
                self.sun_pos_km[1],
                self.sun_pos_km[2],
                0.0,
                0.0,
                0.0,
            ])
        } else {
            unimplemented!("unexpected spkezr query: target {target} observer {observer}")
        }
    }
}

// ---------------------------------------------------------------------------
// Fixture: analytic two-body circular LEO over an equatorial X-band
// terminal (the comms_contacts_c2.rs knotted-trajectory construction)
// ---------------------------------------------------------------------------

/// Earth gravitational parameter, km^3/s^2.
const MU_KM3_S2: f64 = 398_600.441_8;

/// Circular orbit radius, km (~622 km altitude).
const A_KM: f64 = 7000.0;

/// Evaluation span, TDB `et` seconds.
const SPAN: (f64, f64) = (0.0, 5400.0);

/// Contact-search / march sample step, seconds (knots and samples share
/// the grid, so series samples land exactly on trajectory knots).
const STEP_S: f64 = 60.0;

/// Orbit phase at t = 0, rad: sat-a crosses the station zenith at
/// `t = 0.35 / n ~ 325 s`, giving one full 10-degree-mask pass inside
/// the span.
const SAT_A_THETA0_RAD: f64 = -0.35;

/// Case (c) stagger: sat-b trails sat-a by 0.12 rad (~111 s), so the
/// two passes over the single-antenna terminal overlap (real
/// contention).
const SAT_B_THETA0_RAD: f64 = -0.47;

/// X-band downlink carrier, Hz.
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Information bit rate, bit/s (also the modem-absent fallback).
const BIT_RATE_BPS: f64 = 2.0e6;

/// Required Eb/N0, dB.
const REQUIRED_EBN0_DB: f64 = 4.4;

/// Case (b) recorder: 6e8 bit capacity, half full at start.
const RECORDER_CAPACITY_BITS: f64 = 6.0e8;
const RECORDER_INITIAL_FILL_BITS: f64 = 3.0e8;

/// Case (b) constant generation rate, bit/s.
const GENERATION_RATE_BPS: f64 = 5.0e5;

/// Case (b) protocol overhead efficiency (single-factor convention).
const OVERHEAD_EFFICIENCY: f64 = 0.96;

/// Case (b) explicit schedule intervals, absolute `et` seconds.
const SCHEDULE_INTERVALS: [(f64, f64); 2] = [(120.0, 300.0), (420.0, 5400.0)];

/// Analytic two-body circular equatorial LEO sampled on the fixed 60 s
/// grid: position `A * [cos(theta0 + n t), sin(theta0 + n t), 0]` km,
/// velocity `A n * [-sin, cos, 0]` km/s, `n = sqrt(mu / A^3)`.
fn circular_leo_trajectory(theta0_rad: f64) -> Trajectory {
    let n_rad_s = (MU_KM3_S2 / (A_KM * A_KM * A_KM)).sqrt();
    let n_knots = (SPAN.1 / STEP_S) as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| STEP_S * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        let theta = theta0_rad + n_rad_s * t;
        states.extend_from_slice(&[
            A_KM * theta.cos(),
            A_KM * theta.sin(),
            0.0,
            -A_KM * n_rad_s * theta.sin(),
            A_KM * n_rad_s * theta.cos(),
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

/// Equatorial ground station `gs` (10-degree mask) with a full X-band RF
/// chain (antenna + transmitter + receiver) and the C8 capacity fields
/// (1 antenna, 60 s setup, 60 s teardown).
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 10.0, "earth", 6378.137)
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
        .with_antenna_count(1)
        .expect("antenna count should validate")
        .with_setup_teardown_s(60.0, 60.0)
        .expect("setup/teardown should validate")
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

/// C4 modem fixture: the 4-rung DVB-S2 ladder under threshold-hysteresis
/// ACM (the comms_scheduling_c8.rs fixture values).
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

/// The `itu_analytic` atmosphere (C3): ITU reference water vapor plus a
/// light 5 mm/h rain at 0.01% exceedance, circular polarization.
fn itu_atmosphere() -> RfPropagationConfig {
    RfPropagationConfig::ItuAnalytic {
        water_vapor_density_g_m3: 7.5,
        rain_rate_mm_h: 5.0,
        rain_exceedance_percent: 0.01,
        rain_height_km: 4.0,
        rain_polarization: RainPolarization::Circular,
    }
}

/// The downlink contact request for one circular-LEO pass: modem ladder
/// plus threshold-hysteresis ACM, itu_analytic atmosphere, closure
/// threshold 0.0 dB (the frozen margin sign makes the strongly positive
/// X-band chain close throughout the elevation window).
fn contact_request(theta0_rad: f64) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: circular_leo_trajectory(theta0_rad),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            time_span: SPAN,
            sample_step_s: STEP_S,
            rf_propagation: itu_atmosphere(),
            central_mu_km3_s2: MU_KM3_S2,
            modem: Some(modem_config()),
        },
        closure_threshold_db: 0.0,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// Case (b): sun-tracking power subsystem keyed to the spacecraft
/// transmitter. Lit solar input ~680 W against a 300 W base load and a
/// 500 W transmit load; battery 200 Wh at DoD 0.6 (floor 80 Wh), unit
/// efficiencies — the mid-run eclipse arc drives the battery to its
/// floor clamp and the post-eclipse arc back to its capacity clamp.
fn power_subsystem() -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        BatterySpec::new(200.0, 0.6, 1.0, 1.0).expect("battery should build"),
        LoadSpec::new(300.0, vec![("sc-tx".to_string(), 500.0)]).expect("loads should build"),
    )
    .expect("power subsystem should build")
}

/// Case (b) simulation request: recorder, constant-rate generation,
/// explicit schedule intervals, and the power subsystem.
fn simulation_request() -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(SAT_A_THETA0_RAD)),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: GENERATION_RATE_BPS,
        },
        recorder: RecorderSpec::new(RECORDER_CAPACITY_BITS, RECORDER_INITIAL_FILL_BITS)
            .expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: OVERHEAD_EFFICIENCY,
        power: Some(power_subsystem()),
        spacecraft: None,
        schedule: Some(SCHEDULE_INTERVALS.to_vec()),
    }
}

fn compute_contacts() -> ContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    ContactService::compute(contact_request(SAT_A_THETA0_RAD), &[], ctx)
        .expect("contact compute should succeed")
}

fn simulate() -> CommsDataFlowResponse {
    let spice = SunSpice {
        sun_pos_km: SUN_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(simulation_request(), ctx).expect("simulate should succeed")
}

/// Case (c): the two staggered spacecraft against the single-antenna
/// terminal — batch contact search, then greedy scheduling.
fn compute_schedule() -> Schedule {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let items = vec![
        ContactBatchItem {
            spacecraft_id: "sat-a".to_string(),
            priority: 2.0,
            request: contact_request(SAT_A_THETA0_RAD),
        },
        ContactBatchItem {
            spacecraft_id: "sat-b".to_string(),
            priority: 1.0,
            request: contact_request(SAT_B_THETA0_RAD),
        },
    ];
    let response = ContactBatchService::run(items, ctx).expect("batch should succeed");
    let mut opportunities = Vec::new();
    for result in response.results {
        match result {
            ContactBatchItemResult::Ok(item) => opportunities.extend(item.opportunities),
            ContactBatchItemResult::Err(e) => panic!("batch item should succeed: {e}"),
        }
    }
    let capacities = [StationCapacity::from_terminal(&ground_terminal())];
    GreedyPriorityScheduler::new()
        .schedule(&opportunities, &capacities)
        .expect("schedule should succeed")
}

// ---------------------------------------------------------------------------
// Bit-identical replay helpers (to_bits tolerance 0)
// ---------------------------------------------------------------------------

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

fn assert_windows_bit_identical(a: &[AccessPass], b: &[AccessPass]) {
    assert_eq!(a.len(), b.len(), "window counts must match");
    for (i, (wa, wb)) in a.iter().zip(b).enumerate() {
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
        assert_eq!(wa.observer_id(), wb.observer_id(), "window {i} observer id");
        assert_eq!(wa.target_id(), wb.target_id(), "window {i} target id");
    }
}

/// Every column of two contact series, bit-identically.
fn assert_series_bit_identical(a: &[ContactSamplePoint], b: &[ContactSamplePoint]) {
    assert_eq!(a.len(), b.len(), "series lengths must match");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        for (u, v) in [
            (x.t_et_s, y.t_et_s),
            (x.azimuth_rad, y.azimuth_rad),
            (x.elevation_rad, y.elevation_rad),
            (x.range_km, y.range_km),
            (x.range_rate_km_s, y.range_rate_km_s),
            (x.doppler_hz, y.doppler_hz),
            (x.doppler_rate_hz_s, y.doppler_rate_hz_s),
            (x.margin_db, y.margin_db),
            (x.atmospheric_db, y.atmospheric_db),
        ] {
            assert_eq!(u.to_bits(), v.to_bits(), "series sample {i}");
        }
        assert_eq!(x.selected_modcod, y.selected_modcod, "sample {i} modcod");
        assert_eq!(
            x.achieved_info_rate_bps.map(f64::to_bits),
            y.achieved_info_rate_bps.map(f64::to_bits),
            "sample {i} achieved rate"
        );
        assert_eq!(
            x.off_boresight_rad.map(f64::to_bits),
            y.off_boresight_rad.map(f64::to_bits),
            "sample {i} off-boresight"
        );
        assert_eq!(
            x.pointing_loss_db.map(f64::to_bits),
            y.pointing_loss_db.map(f64::to_bits),
            "sample {i} pointing loss"
        );
        assert_eq!(
            x.above_min_elevation, y.above_min_elevation,
            "sample {i} mask flag"
        );
    }
}

/// Every telemetry channel, windows, and summary of two simulation
/// responses, bit-identically.
fn assert_responses_bit_identical(a: &CommsDataFlowResponse, b: &CommsDataFlowResponse) {
    let channels = [
        (&a.telemetry.times_s, &b.telemetry.times_s, "times_s"),
        (
            &a.telemetry.recorder_fill_bits,
            &b.telemetry.recorder_fill_bits,
            "recorder_fill_bits",
        ),
        (
            &a.telemetry.generation_rate_bps,
            &b.telemetry.generation_rate_bps,
            "generation_rate_bps",
        ),
        (
            &a.telemetry.downlink_rate_bps,
            &b.telemetry.downlink_rate_bps,
            "downlink_rate_bps",
        ),
        (&a.telemetry.margin_db, &b.telemetry.margin_db, "margin_db"),
        (
            &a.telemetry.cumulative_generated_bits,
            &b.telemetry.cumulative_generated_bits,
            "cumulative_generated_bits",
        ),
        (
            &a.telemetry.cumulative_downlinked_bits,
            &b.telemetry.cumulative_downlinked_bits,
            "cumulative_downlinked_bits",
        ),
        (
            &a.telemetry.cumulative_dropped_bits,
            &b.telemetry.cumulative_dropped_bits,
            "cumulative_dropped_bits",
        ),
        (
            &a.telemetry.battery_wh,
            &b.telemetry.battery_wh,
            "battery_wh",
        ),
        (
            &a.telemetry.solar_input_w,
            &b.telemetry.solar_input_w,
            "solar_input_w",
        ),
        (&a.telemetry.load_w, &b.telemetry.load_w, "load_w"),
    ];
    for (x, y, name) in channels {
        assert_bits_identical(x, y, name);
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
    assert_windows_bit_identical(&a.windows, &b.windows);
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

/// Every f64 of two schedules (epochs, rates, volumes), bit-identically,
/// plus exact ids/order/reasons.
fn assert_schedules_bit_identical(a: &Schedule, b: &Schedule) {
    assert_eq!(a.contacts.len(), b.contacts.len());
    assert_eq!(a.rejected.len(), b.rejected.len());
    for (x, y) in a.contacts.iter().zip(&b.contacts) {
        assert_eq!(x.spacecraft_id, y.spacecraft_id);
        assert_eq!(x.station_id, y.station_id);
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
        assert_eq!(x.opportunity.spacecraft_id, y.opportunity.spacecraft_id);
        assert_eq!(x.opportunity.station_id, y.opportunity.station_id);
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

// ---------------------------------------------------------------------------
// EMBEDDED GOLDEN CONSTANTS (produced by regen_print_golden_constants)
// ---------------------------------------------------------------------------

/// Pinned series/telemetry sample indices for the margin/Doppler
/// columns: samples 1/3/5/7/9 straddle the single pass (in-window from
/// about sample 2 to sample 9).
const PINNED_SERIES_INDICES: [usize; 5] = [1, 3, 5, 7, 9];

/// Pinned telemetry sample indices for the battery channel: start,
/// pre-eclipse, in-eclipse discharge, floor hold, and post-eclipse
/// recharge.
const PINNED_BATTERY_INDICES: [usize; 5] = [0, 20, 40, 60, 90];

#[rustfmt::skip]
mod golden {
    //! Produced by `regen_print_golden_constants` (see the file header
    //! for the recipe). Do not edit by hand.

    /// Case (a)/(b): the single RF-feasible pass, `et` seconds.
    pub const WINDOW_START_ET_S: f64 = 62.68944232642614;
    pub const WINDOW_END_ET_S: f64 = 586.1211657868773;

    /// Case (a): margin at the pinned series indices, dB.
    pub const MARGIN_DB: [f64; 5] = [74.84799051945603, 79.64553732115735, 85.30143477613481, 82.09315907546326, 76.65846994178682];
    /// Case (a): Doppler shift at the pinned series indices, Hz.
    pub const DOPPLER_HZ: [f64; 5] = [190429.6755310262, 173253.80410157362, 55617.80367398317, -149812.1954158684, -186565.01464935063];

    /// Case (b): scalar summary, bits.
    pub const TOTAL_GENERATED_BITS: f64 = 2700000000.0;
    pub const TOTAL_DOWNLINKED_BITS: f64 = 600000000.0;
    pub const TOTAL_DROPPED_BITS: f64 = 1800000000.0;
    pub const PEAK_FILL_BITS: f64 = 600000000.0;
    pub const FINAL_FILL_BITS: f64 = 600000000.0;
    /// Case (b): battery at the pinned battery indices, Wh.
    pub const BATTERY_WH: [f64; 5] = [200.0, 200.0, 185.0, 85.0, 194.14678503907655];

    /// Case (c): the placed sat-a contact and the rejected sat-b
    /// opportunity, `et` seconds and bits.
    pub const SCHEDULED_START_ET_S: f64 = 62.68944232642614;
    pub const SCHEDULED_END_ET_S: f64 = 586.1211657868773;
    pub const SCHEDULED_BUSY_START_ET_S: f64 = 2.689442326426139;
    pub const SCHEDULED_BUSY_END_ET_S: f64 = 646.1211657868773;
    pub const SCHEDULED_VOLUME_BITS: f64 = 7764397746.633295;
    pub const REJECTED_START_ET_S: f64 = 174.17817083393595;
    pub const REJECTED_END_ET_S: f64 = 697.2105096264304;
}

/// Absolute tolerance for window/contact epochs, seconds.
const EPOCH_TOL_S: f64 = 1e-6;

/// Absolute tolerance for dB / Hz / Wh columns.
const COLUMN_TOL: f64 = 1e-9;

/// Absolute tolerance for bit volumes.
const BITS_TOL: f64 = 1e-6;

fn assert_close(got: f64, expected: f64, tol: f64, what: &str) {
    assert!(
        (got - expected).abs() <= tol,
        "{what}: got {got}, golden {expected}, |diff| {} above tolerance {tol}",
        (got - expected).abs()
    );
}

// ---------------------------------------------------------------------------
// (a) MILESTONE KEY TEST: contacts golden
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: (i) DETERMINISTIC REPLAY — two in-process
/// `ContactService::compute` runs replay every window field and every
/// series column bit-identically (`to_bits` tolerance 0; the pipeline
/// is deterministic by construction — no RNG is used); (ii) EMBEDDED
/// GOLDEN CONSTANTS — the single pass window epochs within 1e-6 s, the
/// margin (dB) and Doppler (Hz) columns at the 5 pinned sample indices
/// within 1e-9 absolute, ids exact.
#[test]
fn golden_contacts_bit_identical_replay_and_pinned_values() {
    let first = compute_contacts();
    let second = compute_contacts();

    // (i) Bit-identical replay: windows and every series column.
    assert_windows_bit_identical(&first.windows, &second.windows);
    assert_series_bit_identical(&first.series, &second.series);

    // (ii) Embedded golden constants.
    assert_eq!(first.windows.len(), 1, "exactly one pass in the span");
    let window = &first.windows[0];
    assert_close(
        window.start_epoch_et(),
        golden::WINDOW_START_ET_S,
        EPOCH_TOL_S,
        "window start (1e-6 s)",
    );
    assert_close(
        window.end_epoch_et(),
        golden::WINDOW_END_ET_S,
        EPOCH_TOL_S,
        "window end (1e-6 s)",
    );
    // Ids exact: the station id rides target_id; the trajectory end has
    // no id.
    assert_eq!(window.target_id(), Some("gs"));
    assert_eq!(window.observer_id(), None);

    assert_eq!(first.series.len(), 91, "one sample per 60 s grid point");
    for (k, &i) in PINNED_SERIES_INDICES.iter().enumerate() {
        assert_close(
            first.series[i].margin_db,
            golden::MARGIN_DB[k],
            COLUMN_TOL,
            &format!("margin_db[{i}] (1e-9 dB)"),
        );
        assert_close(
            first.series[i].doppler_hz,
            golden::DOPPLER_HZ[k],
            COLUMN_TOL,
            &format!("doppler_hz[{i}] (1e-9 Hz)"),
        );
    }
}

// ---------------------------------------------------------------------------
// (b) MILESTONE KEY TEST: simulate golden (power + schedule gate)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: (i) DETERMINISTIC REPLAY — two in-process
/// `CommsDataFlowService::simulate` runs (recorder, constant-rate
/// generation, explicit schedule intervals, power subsystem under
/// `SunSpice`) replay every telemetry channel, window, and summary
/// field bit-identically (`to_bits` tolerance 0; deterministic by
/// construction — no RNG); (ii) the frozen CONSERVATION identity
/// generated = downlinked + stored + dropped within 1e-6 bits; (iii)
/// EMBEDDED GOLDEN CONSTANTS — window epochs within 1e-6 s, summary
/// bits within 1e-6 absolute, margin (dB) and battery (Wh) at the
/// pinned indices within 1e-9 absolute.
#[test]
fn golden_simulate_power_schedule_conservation_and_pinned_values() {
    let first = simulate();
    let second = simulate();

    // (i) Bit-identical replay across every channel.
    assert_responses_bit_identical(&first, &second);

    // (ii) The frozen conservation identity: generated = downlinked +
    // stored + dropped, stored being the fill delta over the run
    // (tolerance 1e-6 bits absolute).
    let telemetry = &first.telemetry;
    let stored =
        telemetry.recorder_fill_bits[telemetry.len() - 1] - telemetry.recorder_fill_bits[0];
    let residual = first.summary.total_generated_bits
        - first.summary.total_downlinked_bits
        - stored
        - first.summary.total_dropped_bits;
    assert!(
        residual.abs() <= BITS_TOL,
        "conservation identity residual {residual} above 1e-6 bits"
    );

    // The case must exercise BOTH the drain gate and the overflow path.
    assert!(first.summary.total_downlinked_bits > 0.0);
    assert!(first.summary.total_dropped_bits > 0.0);

    // (iii) Embedded golden constants.
    assert_eq!(first.summary.pass_count, 1, "one RF-feasible pass");
    assert_eq!(first.summary.sample_count, 91);
    let window = &first.windows[0];
    assert_close(
        window.start_epoch_et(),
        golden::WINDOW_START_ET_S,
        EPOCH_TOL_S,
        "raw RF window start (1e-6 s)",
    );
    assert_close(
        window.end_epoch_et(),
        golden::WINDOW_END_ET_S,
        EPOCH_TOL_S,
        "raw RF window end (1e-6 s)",
    );
    for (got, expected, what) in [
        (
            first.summary.total_generated_bits,
            golden::TOTAL_GENERATED_BITS,
            "total_generated_bits",
        ),
        (
            first.summary.total_downlinked_bits,
            golden::TOTAL_DOWNLINKED_BITS,
            "total_downlinked_bits",
        ),
        (
            first.summary.total_dropped_bits,
            golden::TOTAL_DROPPED_BITS,
            "total_dropped_bits",
        ),
        (
            first.summary.peak_fill_bits,
            golden::PEAK_FILL_BITS,
            "peak_fill_bits",
        ),
        (
            first.summary.final_fill_bits,
            golden::FINAL_FILL_BITS,
            "final_fill_bits",
        ),
    ] {
        assert_close(got, expected, BITS_TOL, &format!("{what} (1e-6 bits)"));
    }
    for (k, &i) in PINNED_SERIES_INDICES.iter().enumerate() {
        // The default march grid is the contact grid, so the margin
        // channel pins the same values as case (a) (1e-9 dB).
        assert_close(
            telemetry.margin_db[i],
            golden::MARGIN_DB[k],
            COLUMN_TOL,
            &format!("telemetry margin_db[{i}] (1e-9 dB)"),
        );
    }
    for (k, &i) in PINNED_BATTERY_INDICES.iter().enumerate() {
        assert_close(
            telemetry.battery_wh[i],
            golden::BATTERY_WH[k],
            COLUMN_TOL,
            &format!("battery_wh[{i}] (1e-9 Wh)"),
        );
    }
    // The battery trajectory must exercise both clamps: full at start
    // (capacity clamp) and the DoD floor mid-eclipse.
    assert_eq!(telemetry.battery_wh[0], 200.0, "battery starts full");
    assert!(
        telemetry.battery_wh.contains(&80.0),
        "the eclipse arc must reach the 80 Wh DoD floor"
    );
}

// ---------------------------------------------------------------------------
// (c) MILESTONE KEY TEST: schedule contention golden
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: (i) DETERMINISTIC REPLAY — two in-process
/// batch-search + greedy-schedule runs over the two staggered
/// spacecraft replay every schedule epoch/rate/volume bit-identically
/// (`to_bits` tolerance 0; deterministic by construction — the rayon
/// batch has no cross-item float reduction and the scheduler has no
/// RNG); (ii) EMBEDDED GOLDEN CONSTANTS — scheduled/rejected ids and
/// order exact, the placed contact and rejected opportunity epochs
/// within 1e-6 s, the scheduled volume within 1e-6 bits.
#[test]
fn golden_schedule_contention_deterministic() {
    let first = compute_schedule();
    let second = compute_schedule();

    // (i) Bit-identical replay.
    assert_schedules_bit_identical(&first, &second);

    // (ii) Embedded golden constants: ids and order exact.
    assert_eq!(first.contacts.len(), 1, "sat-a wins the contention whole");
    assert_eq!(first.rejected.len(), 1, "sat-b is rejected whole");
    let placed = &first.contacts[0];
    assert_eq!(placed.spacecraft_id, "sat-a");
    assert_eq!(placed.station_id, "gs");
    assert_eq!(placed.antenna_index, 0);
    assert!(!placed.trimmed);
    assert_close(
        placed.start_et_s,
        golden::SCHEDULED_START_ET_S,
        EPOCH_TOL_S,
        "scheduled start (1e-6 s)",
    );
    assert_close(
        placed.end_et_s,
        golden::SCHEDULED_END_ET_S,
        EPOCH_TOL_S,
        "scheduled end (1e-6 s)",
    );
    assert_close(
        placed.busy_start_et_s,
        golden::SCHEDULED_BUSY_START_ET_S,
        EPOCH_TOL_S,
        "busy start (1e-6 s)",
    );
    assert_close(
        placed.busy_end_et_s,
        golden::SCHEDULED_BUSY_END_ET_S,
        EPOCH_TOL_S,
        "busy end (1e-6 s)",
    );
    assert_close(
        placed.scheduled_volume_bits,
        golden::SCHEDULED_VOLUME_BITS,
        BITS_TOL,
        "scheduled volume (1e-6 bits)",
    );
    let lost = &first.rejected[0];
    assert_eq!(lost.opportunity.spacecraft_id, "sat-b");
    assert_eq!(lost.opportunity.station_id, "gs");
    assert_eq!(lost.reason, RejectionReason::NoFreeAntenna);
    assert_close(
        lost.opportunity.start_et_s,
        golden::REJECTED_START_ET_S,
        EPOCH_TOL_S,
        "rejected start (1e-6 s)",
    );
    assert_close(
        lost.opportunity.end_et_s,
        golden::REJECTED_END_ET_S,
        EPOCH_TOL_S,
        "rejected end (1e-6 s)",
    );

    // Metrics over the span stay consistent with the schedule (counts
    // exact; the satisfied fraction is 1/2 exactly).
    let capacities = [StationCapacity::from_terminal(&ground_terminal())];
    let metrics =
        ScheduleMetrics::compute(&first, &capacities, SPAN).expect("metrics should compute");
    assert_eq!(metrics.scheduled_count, 1);
    assert_eq!(metrics.rejected_count, 1);
    assert_eq!(metrics.conflict_count, 1);
    assert_eq!(metrics.satisfied_fraction.to_bits(), 0.5_f64.to_bits());
}

// ---------------------------------------------------------------------------
// Regeneration (ignored): prints the `mod golden` block
// ---------------------------------------------------------------------------

/// Regeneration helper (see the file-header recipe): runs the three
/// fixtures once and prints a replacement `mod golden` block with the
/// exact (round-trip `{:?}`) values.
#[test]
#[ignore = "regeneration helper: run with --ignored --nocapture and paste the printed module"]
fn regen_print_golden_constants() {
    let contacts = compute_contacts();
    let response = simulate();
    let schedule = compute_schedule();

    let window = &contacts.windows[0];
    let margins: Vec<f64> = PINNED_SERIES_INDICES
        .iter()
        .map(|&i| contacts.series[i].margin_db)
        .collect();
    let dopplers: Vec<f64> = PINNED_SERIES_INDICES
        .iter()
        .map(|&i| contacts.series[i].doppler_hz)
        .collect();
    let battery: Vec<f64> = PINNED_BATTERY_INDICES
        .iter()
        .map(|&i| response.telemetry.battery_wh[i])
        .collect();
    let placed = &schedule.contacts[0];
    let lost = &schedule.rejected[0];

    println!("#[rustfmt::skip]");
    println!("mod golden {{");
    println!("    //! Produced by `regen_print_golden_constants` (see the file header");
    println!("    //! for the recipe). Do not edit by hand.");
    println!();
    println!("    /// Case (a)/(b): the single RF-feasible pass, `et` seconds.");
    println!(
        "    pub const WINDOW_START_ET_S: f64 = {:?};",
        window.start_epoch_et()
    );
    println!(
        "    pub const WINDOW_END_ET_S: f64 = {:?};",
        window.end_epoch_et()
    );
    println!();
    println!("    /// Case (a): margin at the pinned series indices, dB.");
    println!("    pub const MARGIN_DB: [f64; 5] = {margins:?};");
    println!("    /// Case (a): Doppler shift at the pinned series indices, Hz.");
    println!("    pub const DOPPLER_HZ: [f64; 5] = {dopplers:?};");
    println!();
    println!("    /// Case (b): scalar summary, bits.");
    println!(
        "    pub const TOTAL_GENERATED_BITS: f64 = {:?};",
        response.summary.total_generated_bits
    );
    println!(
        "    pub const TOTAL_DOWNLINKED_BITS: f64 = {:?};",
        response.summary.total_downlinked_bits
    );
    println!(
        "    pub const TOTAL_DROPPED_BITS: f64 = {:?};",
        response.summary.total_dropped_bits
    );
    println!(
        "    pub const PEAK_FILL_BITS: f64 = {:?};",
        response.summary.peak_fill_bits
    );
    println!(
        "    pub const FINAL_FILL_BITS: f64 = {:?};",
        response.summary.final_fill_bits
    );
    println!("    /// Case (b): battery at the pinned battery indices, Wh.");
    println!("    pub const BATTERY_WH: [f64; 5] = {battery:?};");
    println!();
    println!("    /// Case (c): the placed sat-a contact and the rejected sat-b");
    println!("    /// opportunity, `et` seconds and bits.");
    println!(
        "    pub const SCHEDULED_START_ET_S: f64 = {:?};",
        placed.start_et_s
    );
    println!(
        "    pub const SCHEDULED_END_ET_S: f64 = {:?};",
        placed.end_et_s
    );
    println!(
        "    pub const SCHEDULED_BUSY_START_ET_S: f64 = {:?};",
        placed.busy_start_et_s
    );
    println!(
        "    pub const SCHEDULED_BUSY_END_ET_S: f64 = {:?};",
        placed.busy_end_et_s
    );
    println!(
        "    pub const SCHEDULED_VOLUME_BITS: f64 = {:?};",
        placed.scheduled_volume_bits
    );
    println!(
        "    pub const REJECTED_START_ET_S: f64 = {:?};",
        lost.opportunity.start_et_s
    );
    println!(
        "    pub const REJECTED_END_ET_S: f64 = {:?};",
        lost.opportunity.end_et_s
    );
    println!("}}");
}
