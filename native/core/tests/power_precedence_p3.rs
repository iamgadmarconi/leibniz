//! P3 comms power-seam public-API integration tests.
//!
//! OWNER: p3-comms-power-seam. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the two
//! P3 seam closures on the comms data-flow path end to end:
//!
//! - PRECEDENCE (validation rule (a3), the single home
//!   `mission::power::resolve_power_subsystem`): the service resolves
//!   the `PowerSubsystem` from `Spacecraft.power` when the request does
//!   not carry one; the EXPLICIT request field wins. The fallback is
//!   adopted ONLY for gate-eligible (ground downlink) requests — relay
//!   and uplink requests never adopt it and simply run ungated (the C6
//!   path), while an EXPLICIT power block there keeps the loud
//!   (f2)/(f3) rejections (regression-locked).
//! - INITIAL SoC (frozen convention 2): the C7 march honors
//!   `PowerSubsystem::initial_soc` instead of hard-starting the battery
//!   full — `battery_wh[0] = initial_soc * capacity_wh` through the
//!   mission single home `PowerSubsystem::initial_battery_wh`, and
//!   `DataFlowSim` validates `PowerFlowInput::initial_battery_wh` into
//!   the closed interval `[floor_wh, capacity_wh]` (exactly-floor and
//!   exactly-capacity accepted; at exactly the floor the
//!   strictly-above-floor gate rule keeps the first step gated).
//!
//! Frozen conventions under test: 2 (SoC over full capacity,
//! `battery_wh = soc * capacity_wh`), 4 (ZOH march, gate decisions at
//! step start), 5 (`EnergyBalance` bit-frozen — the default
//! `initial_soc = 1.0` multiplies by exactly 1.0, IEEE-exact, so the
//! C7/C10/N4 goldens never change). Determinism: no RNG anywhere —
//! bit-identical replay (`to_bits` tolerance 0) is a test invariant.
//!
//! Fixtures are self-contained copies of the `comms_power_c7.rs` /
//! `comms_dataflow_n1.rs` idiom (per-file `SpiceBackend` stubs with
//! identity `sxform`, the SunSpice arm answering the sun query with a
//! fabricated fixed state, straight-line flyby trajectories, X-band
//! chains in BOTH directions) plus the `comms_isl_relay_c5.rs`
//! bent-pipe relay fixture. The total-eclipse flyby (`|y|` below the
//! earth radius over the whole span, sun on the -x axis) zeroes the
//! solar channel, so every battery closed form below is dyadic-exact.

use native_core::{
    analysis::{access::AccessConfig, coverage::GroundStationSpec},
    comms::{
        CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, ContactRequest,
        ContactSource, DataFlowSim, DataGenerationProfile, GainPattern, GroundTerminalSpec,
        LinkBudgetRequest, LinkDirection, LinkEnd, LinkSpec, RelayContactRequest, RelayPath,
        simulation::DataFlowInput,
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
            TransmitterSpec, TransponderSpec,
        },
        power::{
            ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
            ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity,
            PowerSubsystem, SolarArrayPointing, SolarArraySpec, SolarCellSpec,
        },
        spacecraft::{PhysicalProperties, Spacecraft},
    },
    power::{PowerFlowInput, battery_step_wh},
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

// ---------------------------------------------------------------------------
// SpiceBackend stubs (the C7 idiom)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity (ECEF equals
/// J2000) AND whose `spkezr` answers the sun query (target NAIF `"10"`,
/// observer earth `"399"`, frame `"J2000"`) with a fabricated fixed
/// position and zero velocity.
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
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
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

/// Plain identity stub with NO sun ephemeris — the exact C6 baseline
/// environment (the power-None path must never query the sun).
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

// ---------------------------------------------------------------------------
// Ground-downlink/uplink fixtures (the C7/N1 flyby idiom)
// ---------------------------------------------------------------------------

const GROUND_FREQUENCY_HZ: f64 = 7.15e9;
const SC_FREQUENCY_HZ: f64 = 8.425e9;
const BIT_RATE_BPS: f64 = 2.0e6;
const REQUIRED_EBN0_DB: f64 = 4.4;
const MASK_DEG: f64 = 30.0;

/// Evaluation span / step: 20 samples on the 64 s power-of-two grid.
const SPAN: (f64, f64) = (0.0, 1216.0);
const STEP_S: f64 = 64.0;

/// TOTAL-ECLIPSE flyby geometry (the C7 idiom): `y(t) = -3000 + 5t` km
/// with x pinned above the station; `|y|` stays below the earth radius
/// over the whole span, so under the -x sun the solar channel is
/// exactly 0.0 everywhere and every battery step is dyadic-exact.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;

/// Fabricated sun placement (order 1 au on the -x axis).
const SUN_POS_KM: [f64; 3] = [-1.496e8, 0.0, 0.0];

/// Transmit load, W: `225 W * 64 s / 3600 = 4 Wh` per transmit step at
/// unit efficiencies (dyadic-exact).
const TRANSMIT_LOAD_W: f64 = 225.0;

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
/// downlink source) and a receive chain (`sc-rx`, the uplink sink).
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

/// Earth-centered J2000 knotted trajectory over `[0, t_end]`.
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

/// Straight-line flyby `[7378.137, y0 + vy*t, 0]` covering the span.
fn flyby_trajectory() -> Trajectory {
    knotted_trajectory(1260.0, |t| {
        [
            7378.137,
            FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
            0.0,
            0.0,
            FLYBY_VY_KM_S,
            0.0,
        ]
    })
}

/// Modem-free contact search over the flyby in the requested direction
/// (uplink transmits from the ground, downlink from the spacecraft).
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

/// Recorder big enough that no in-window step ever starves and no step
/// overflows; whole bits, so the uplink integer boundary (a2') passes.
fn big_recorder() -> RecorderSpec {
    RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build")
}

/// A sun-tracking subsystem: unit-efficiency battery, the given base
/// load, and a transmit load keyed to the given transmitter name.
fn subsystem(
    capacity_wh: f64,
    depth_of_discharge_limit: f64,
    base_load_w: f64,
    transmitter: &str,
) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        BatterySpec::new(capacity_wh, depth_of_discharge_limit, 1.0, 1.0)
            .expect("battery should build"),
        LoadSpec::new(
            base_load_w,
            vec![(transmitter.to_string(), TRANSMIT_LOAD_W)],
        )
        .expect("loads should build"),
    )
    .expect("power subsystem should build")
}

/// Subsystem A (the SPACECRAFT-side subsystem of the precedence cases):
/// capacity 200 Wh, DoD 0.125 (floor 175 Wh, headroom 25 Wh) — the gate
/// trips after 6 transmit steps of 4 Wh.
fn subsystem_a() -> PowerSubsystem {
    subsystem(200.0, 0.125, 0.0, "sc-tx")
}

/// Subsystem B (the EXPLICIT-request subsystem): capacity 128 Wh, DoD
/// 0.25 (floor 96 Wh, headroom 32 Wh) — the gate trips after 8
/// transmit steps of 4 Wh (the C7 gated closed form).
fn subsystem_b() -> PowerSubsystem {
    subsystem(128.0, 0.25, 0.0, "sc-tx")
}

/// A spacecraft owning the given power subsystem.
fn spacecraft_with(power: PowerSubsystem) -> Spacecraft {
    let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
    Spacecraft::new(physical)
        .expect("spacecraft should build")
        .with_power(power)
        .expect("spacecraft with power should validate")
}

/// A spacecraft that owns NO power subsystem.
fn spacecraft_without_power() -> Spacecraft {
    let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
    Spacecraft::new(physical).expect("spacecraft should build")
}

/// The full DOWNLINK simulation request on the FROZEN default grid.
fn downlink_request(
    power: Option<PowerSubsystem>,
    spacecraft: Option<Spacecraft>,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Downlink)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power,
        spacecraft,
        schedule: None,
    }
}

/// The UPLINK simulation request (whole-bit recorder for rule (a2')).
fn uplink_request(
    power: Option<PowerSubsystem>,
    spacecraft: Option<Spacecraft>,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(LinkDirection::Uplink)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 4.0e6 },
        recorder: RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power,
        spacecraft,
        schedule: None,
    }
}

// ---------------------------------------------------------------------------
// Bent-pipe relay fixture (the C5 idiom, self-contained)
// ---------------------------------------------------------------------------

const RELAY_SPAN: (f64, f64) = (0.0, 1200.0);
const RELAY_STEP_S: f64 = 60.0;
const RELAY_F_HZ: f64 = 8.425e9;

fn relay_antenna(name: &str) -> AntennaSpec {
    AntennaSpec::new(
        name,
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        gaussian(40.0),
        Polarization::Rhcp,
    )
    .expect("antenna should build")
}

/// Ground terminal mirroring the relay chain (one shared carrier).
fn relay_ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![relay_antenna("dish")])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("gs-tx", RELAY_F_HZ, 20.0, 1.5, "dish")
                .expect("ground transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                0.5,
            )
            .expect("ground receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Relay node: uplink receiver on `up-ant`, downlink transmitter on
/// `down-ant`, junction transponder wiring the two.
fn relay_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![relay_antenna("up-ant"), relay_antenna("down-ant")])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("relay-tx", RELAY_F_HZ, 20.0, 1.5, "down-ant")
                .expect("relay transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "relay-rx",
                "up-ant",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                0.5,
            )
            .expect("relay receiver should build"),
        ])
        .expect("receivers should validate")
        .with_transponders(vec![
            TransponderSpec::new("xpond", "up-ant", "down-ant", 0.0, 100.0)
                .expect("transponder should build"),
        ])
        .expect("transponders should validate")
}

fn relay_link_spec(tx: LinkEnd, transmitter: &str, rx: LinkEnd, receiver: &str) -> LinkSpec {
    LinkSpec {
        tx,
        transmitter: transmitter.to_string(),
        rx,
        receiver: receiver.to_string(),
        bit_rate_bps: BIT_RATE_BPS,
        required_ebn0_db: REQUIRED_EBN0_DB,
        rf_propagation: RfPropagationConfig::FreeSpaceOnly,
        modem: None,
    }
}

/// The symmetric two-leg ground-to-relay-to-ground bent pipe over the
/// flyby.
fn bent_pipe_path() -> RelayPath {
    let uplink = relay_link_spec(
        LinkEnd::GroundTerminal {
            terminal: relay_ground_terminal(),
        },
        "gs-tx",
        LinkEnd::SpacecraftAntenna {
            trajectory: flyby_trajectory(),
            comms: relay_subsystem(),
        },
        "relay-rx",
    );
    let downlink = relay_link_spec(
        LinkEnd::SpacecraftAntenna {
            trajectory: flyby_trajectory(),
            comms: relay_subsystem(),
        },
        "relay-tx",
        LinkEnd::GroundTerminal {
            terminal: relay_ground_terminal(),
        },
        "gs-rx",
    );
    RelayPath::new(vec![uplink, downlink], vec!["xpond".to_string()])
        .expect("bent-pipe path should build")
}

/// The RELAY simulation request.
fn relay_dataflow_request(
    power: Option<PowerSubsystem>,
    spacecraft: Option<Spacecraft>,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Relay(RelayContactRequest {
            path: bent_pipe_path(),
            occluders: Vec::new(),
            skimming_altitude_km: 0.0,
            closure_threshold_db: -1.0e6,
            time_span: RELAY_SPAN,
            sample_step_s: RELAY_STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
        }),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power,
        spacecraft,
        schedule: None,
    }
}

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// Simulate under the sun-capable stub and the default solar-system
/// registry (earth and sun present).
fn simulate_with_sun(request: CommsDataFlowRequest) -> CommsDataFlowResponse {
    let spice = SunSpice {
        sun_pos_km: SUN_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// Simulate under the plain C6 environment (no sun ephemeris, EMPTY
/// body registry) — only valid for effectively-unpowered requests.
fn simulate_c6_baseline(request: CommsDataFlowRequest) -> CommsDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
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

/// The P3 power-group oracle: `battery_wh`, `load_w`, `transmit_gated`
/// bit-identical per sample (`to_bits` tolerance 0) and the gate events
/// exact in both epochs.
fn assert_power_group_identical(a: &CommsDataFlowResponse, b: &CommsDataFlowResponse) {
    assert_bits_identical(
        &a.telemetry.battery_wh,
        &b.telemetry.battery_wh,
        "battery_wh",
    );
    assert_bits_identical(&a.telemetry.load_w, &b.telemetry.load_w, "load_w");
    assert_eq!(
        a.telemetry.transmit_gated, b.telemetry.transmit_gated,
        "transmit_gated"
    );
    assert_eq!(
        a.telemetry.transmit_gate_events.len(),
        b.telemetry.transmit_gate_events.len(),
        "gate event count"
    );
    for (i, (x, y)) in a
        .telemetry
        .transmit_gate_events
        .iter()
        .zip(&b.telemetry.transmit_gate_events)
        .enumerate()
    {
        assert_eq!(
            x.start_et_s.to_bits(),
            y.start_et_s.to_bits(),
            "gate event {i} start"
        );
        assert_eq!(
            x.end_et_s.to_bits(),
            y.end_et_s.to_bits(),
            "gate event {i} end"
        );
    }
}

/// Every telemetry channel, gate flag, event epoch, window field, and
/// summary field bit-identical (the determinism oracle).
fn assert_responses_identical(a: &CommsDataFlowResponse, b: &CommsDataFlowResponse) {
    for (x, y, name) in [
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
            &a.telemetry.solar_input_w,
            &b.telemetry.solar_input_w,
            "solar_input_w",
        ),
    ] {
        assert_bits_identical(x, y, name);
    }
    assert_eq!(a.telemetry.link_closed, b.telemetry.link_closed);
    assert_eq!(
        a.telemetry.capacity_bits.to_bits(),
        b.telemetry.capacity_bits.to_bits()
    );
    assert_power_group_identical(a, b);

    assert_eq!(a.windows.len(), b.windows.len());
    for (i, (x, y)) in a.windows.iter().zip(&b.windows).enumerate() {
        assert_eq!(
            x.start_epoch_et().to_bits(),
            y.start_epoch_et().to_bits(),
            "window {i} start"
        );
        assert_eq!(
            x.end_epoch_et().to_bits(),
            y.end_epoch_et().to_bits(),
            "window {i} end"
        );
        assert_eq!(
            x.duration_s().to_bits(),
            y.duration_s().to_bits(),
            "window {i} duration"
        );
    }
    assert_eq!(
        [
            a.summary.total_generated_bits,
            a.summary.total_downlinked_bits,
            a.summary.total_dropped_bits,
            a.summary.peak_fill_bits,
            a.summary.final_fill_bits,
        ]
        .map(f64::to_bits),
        [
            b.summary.total_generated_bits,
            b.summary.total_downlinked_bits,
            b.summary.total_dropped_bits,
            b.summary.peak_fill_bits,
            b.summary.final_fill_bits,
        ]
        .map(f64::to_bits)
    );
    assert_eq!(a.summary.pass_count, b.summary.pass_count);
    assert_eq!(a.summary.sample_count, b.summary.sample_count);
}

/// All five optional power fields empty (the C6-identical shape).
fn assert_power_group_empty(response: &CommsDataFlowResponse) {
    assert!(response.telemetry.battery_wh.is_empty(), "battery_wh");
    assert!(response.telemetry.solar_input_w.is_empty(), "solar_input_w");
    assert!(response.telemetry.load_w.is_empty(), "load_w");
    assert!(
        response.telemetry.transmit_gated.is_empty(),
        "transmit_gated"
    );
    assert!(
        response.telemetry.transmit_gate_events.is_empty(),
        "transmit_gate_events"
    );
}

fn assert_gate_trips(response: &CommsDataFlowResponse) {
    assert!(
        response.telemetry.transmit_gated.iter().any(|&gated| gated),
        "the fixture must exercise the transmit gate (non-vacuous)"
    );
}

fn expect_validation_error(request: CommsDataFlowRequest, needles: &[&str]) {
    let err = request
        .validate()
        .map(|_| ())
        .expect_err("the request must be rejected")
        .to_string();
    for needle in needles {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

// ---------------------------------------------------------------------------
// (a) Precedence: the explicit request field WINS
// ---------------------------------------------------------------------------

/// PRECEDENCE KEY TEST (plan P3 oracle, `to_bits` tolerance 0 per
/// sample, exact event epochs): a request whose `power` field carries
/// subsystem B (capacity 128 Wh) while its `spacecraft` owns subsystem
/// A (capacity 200 Wh) is bit-identical — `battery_wh`, `load_w`,
/// `transmit_gated`, `transmit_gate_events` — to the same request with
/// power B and NO spacecraft: the explicit field wins and the
/// spacecraft fallback is demonstrably never consulted. The battery
/// starts at B's capacity (128, not A's 200), pinning WHICH subsystem
/// ran.
#[test]
fn explicit_power_wins_over_spacecraft_fallback() {
    let with_spacecraft = simulate_with_sun(downlink_request(
        Some(subsystem_b()),
        Some(spacecraft_with(subsystem_a())),
    ));
    let explicit_only = simulate_with_sun(downlink_request(Some(subsystem_b()), None));

    // Subsystem B ran (capacity 128, default initial_soc 1.0) — not A.
    assert_eq!(
        with_spacecraft.telemetry.battery_wh[0].to_bits(),
        128.0_f64.to_bits(),
        "the EXPLICIT subsystem (B) must drive the march"
    );
    assert_gate_trips(&with_spacecraft);
    assert!(
        !with_spacecraft.telemetry.transmit_gate_events.is_empty(),
        "non-vacuous: the gated fixture must record events"
    );
    assert_power_group_identical(&with_spacecraft, &explicit_only);
}

// ---------------------------------------------------------------------------
// (b) Precedence: the spacecraft subsystem is the fallback
// ---------------------------------------------------------------------------

/// FALLBACK KEY TEST: `power: None` plus a spacecraft owning subsystem
/// A is bit-identical (every channel, window, and summary field) to
/// the same request with EXPLICIT power A and no spacecraft — the
/// (a3) adoption feeds the exact same subsystem through the unchanged
/// (f) rules and march.
#[test]
fn spacecraft_fallback_matches_explicit_power() {
    let fallback = simulate_with_sun(downlink_request(None, Some(spacecraft_with(subsystem_a()))));
    let explicit = simulate_with_sun(downlink_request(Some(subsystem_a()), None));

    // Subsystem A ran through the fallback (capacity 200, start full).
    assert_eq!(
        fallback.telemetry.battery_wh[0].to_bits(),
        200.0_f64.to_bits(),
        "the spacecraft subsystem (A) must drive the march"
    );
    assert_gate_trips(&fallback);
    assert_responses_identical(&fallback, &explicit);
}

// ---------------------------------------------------------------------------
// (c) Both None: the exact C6 path, bit-identical
// ---------------------------------------------------------------------------

/// BOTH-NONE REGRESSION: a request with `power: None` and
/// `spacecraft: None` (the pre-P3 shape) runs UNGATED — the power
/// telemetry group is empty and every other channel is bit-identical
/// to the same request under the plain C6 environment (no sun
/// ephemeris, EMPTY body registry: the seam demonstrably never touches
/// the ungated path). A spacecraft that owns NO power subsystem is
/// equally inert: `resolve_power_subsystem(None, sc_without_power)`
/// yields `None`.
#[test]
fn both_none_is_c6_bit_identical() {
    let both_none = simulate_with_sun(downlink_request(None, None));
    let pre_p3_baseline = simulate_c6_baseline(downlink_request(None, None));
    let inert_spacecraft =
        simulate_with_sun(downlink_request(None, Some(spacecraft_without_power())));

    assert_power_group_empty(&both_none);
    assert_power_group_empty(&pre_p3_baseline);
    assert_power_group_empty(&inert_spacecraft);
    both_none
        .telemetry
        .validate()
        .expect("the unpowered telemetry must validate");

    assert_responses_identical(&both_none, &pre_p3_baseline);
    assert_responses_identical(&both_none, &inert_spacecraft);
    assert!(
        !both_none.windows.is_empty(),
        "non-vacuous: the flyby must produce a pass"
    );
}

// ---------------------------------------------------------------------------
// (d) Eligibility asymmetry: uplink/relay fallback NOT adopted;
//     explicit power there still rejects (f2)/(f3)
// ---------------------------------------------------------------------------

/// An UPLINK ground request whose spacecraft owns a power subsystem
/// validates Ok and runs with an EMPTY power group: the (a3) fallback
/// is intentionally NOT adopted for non-gateable directions — a
/// spacecraft owning power (e.g. for the P6 standalone sim) must not
/// make its uplink requests invalid. The request runs exactly the
/// ungated N1 path.
#[test]
fn uplink_spacecraft_fallback_not_adopted() {
    let response = simulate_c6_baseline(uplink_request(None, Some(spacecraft_with(subsystem_a()))));
    assert_power_group_empty(&response);
    assert_eq!(response.windows.len(), 1, "the flyby is a single pass");
    assert!(
        response.summary.total_downlinked_bits > 0.0,
        "non-vacuous: the uplink must transfer data"
    );
}

/// A RELAY request whose spacecraft owns a power subsystem validates
/// Ok and runs with an EMPTY power group (the same eligibility
/// asymmetry — relay-fed power gating stays a documented deferral).
#[test]
fn relay_spacecraft_fallback_not_adopted() {
    let response = simulate_c6_baseline(relay_dataflow_request(
        None,
        Some(spacecraft_with(subsystem_a())),
    ));
    assert_power_group_empty(&response);
    assert!(
        !response.windows.is_empty(),
        "non-vacuous: the bent pipe must produce end-to-end windows"
    );
}

/// A relay request with an EXPLICIT power block still rejects with the
/// rule (f2) message (regression lock: the P3 precedence rule must not
/// soften the loud v1 scope rejections).
#[test]
fn relay_explicit_power_still_rejects_f2() {
    expect_validation_error(
        relay_dataflow_request(Some(subsystem_b()), None),
        &[
            "power gating v1 supports ground downlink",
            "Relay source with a power block",
        ],
    );
}

/// An uplink request with an EXPLICIT power block still rejects with
/// the rule (f3) message — and the spacecraft field does not change
/// that.
#[test]
fn uplink_explicit_power_still_rejects_f3() {
    expect_validation_error(
        uplink_request(
            Some(subsystem(128.0, 0.25, 0.0, "gs-tx")),
            Some(spacecraft_with(subsystem_a())),
        ),
        &["power gating requires link.direction = downlink", "uplink"],
    );
}

// ---------------------------------------------------------------------------
// (e) The RESOLVED fallback subsystem flows through rule (f4)
// ---------------------------------------------------------------------------

/// A spacecraft-owned subsystem whose `LoadSpec` lacks the ground
/// link's transmitter entry rejects a downlink request with the (f4)
/// message NAMING the transmitter: the (a3) adoption happens BEFORE
/// the (f) rules, so they police the resolved subsystem exactly like
/// an explicit one.
#[test]
fn fallback_subsystem_hits_f4_transmitter_rule() {
    let mismatched = subsystem(128.0, 0.25, 0.0, "other-tx");
    expect_validation_error(
        downlink_request(None, Some(spacecraft_with(mismatched))),
        &["no transmit load entry for", "sc-tx"],
    );
}

// ---------------------------------------------------------------------------
// (e') fidelity tier: the comms march is EnergyBalance-only until P7
// ---------------------------------------------------------------------------

/// The known-valid electrical fixture (values proven against the P1
/// component validation — the `power_subsystem_p3.rs` fixture).
fn electrical_fixture() -> ElectricalPowerSpec {
    let solar_cell = SolarCellSpec::new(2.69, 0.462, 2.39, 0.446, 1361.0, 301.15, 3.2e-4, -6.2e-3)
        .expect("solar cell should build");
    let array_circuit = ArrayCircuitSpec::new(20, 4).expect("array circuit should build");
    let array_thermal =
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 8000.0).expect("array thermal should build");
    let battery_cell = BatteryCellSpec::new(vec![(0.0, 3.0), (1.0, 4.2)], 0.05, 3.0, None)
        .expect("battery cell should build");
    let battery_pack = BatteryPackSpec::new(8, 2).expect("battery pack should build");
    let eps = EpsSpec::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.95,
        },
        0.98,
        0.9,
    )
    .expect("eps should build");
    ElectricalPowerSpec::new(
        solar_cell,
        array_circuit,
        Some(array_thermal),
        battery_cell,
        battery_pack,
        eps,
    )
    .expect("electrical spec should build")
}

/// P7 rule (f1'): an EXPLICIT Electrical-tier subsystem on a ground
/// downlink request is now ACCEPTED — the service selects the transmit
/// power model per fidelity tier (frozen convention 5: the closed enum
/// is consumed with an exhaustive match, never ignored) and the run
/// populates the P7 electrical channels. Locked here (frozen
/// convention 2, `to_bits` tolerance 0): the power group is present,
/// `soc` / `bus_v` carry exactly `n` samples, `battery_wh[i] = soc[i]
/// * capacity_wh` bit-exactly at every sample, and `battery_wh[0]`
/// equals the mission single home `initial_battery_wh()` bit-exactly.
#[test]
fn explicit_electrical_tier_accepted_p7() {
    let electrical = subsystem_b()
        .with_electrical(electrical_fixture())
        .expect("electrical subsystem should build");
    assert_eq!(electrical.fidelity(), PowerModelFidelity::Electrical);
    let capacity_wh = electrical.battery().capacity_wh();
    let initial_battery_wh = electrical.initial_battery_wh();

    let response = simulate_with_sun(downlink_request(Some(electrical), None));
    let telemetry = &response.telemetry;
    let n = telemetry.times_s.len();

    // The power group is PRESENT (the C7 empty-Vec-means-absent
    // convention, extended by the P7 electrical channels).
    assert!(!telemetry.battery_wh.is_empty(), "battery_wh present");
    assert!(!telemetry.load_w.is_empty(), "load_w present");
    assert!(
        !telemetry.transmit_gated.is_empty(),
        "transmit_gated present"
    );
    assert_eq!(telemetry.soc.len(), n, "soc carries exactly n samples");
    assert_eq!(telemetry.bus_v.len(), n, "bus_v carries exactly n samples");

    // Frozen convention 2: battery_wh = soc * capacity_wh, bit-exact
    // per sample (the single derivation in the electrical model).
    for i in 0..n {
        assert_eq!(
            telemetry.battery_wh[i].to_bits(),
            (telemetry.soc[i] * capacity_wh).to_bits(),
            "battery_wh[{i}] must equal soc[{i}] * capacity_wh bit-exactly"
        );
    }
    // The P3 march start state through the mission single home.
    assert_eq!(
        telemetry.battery_wh[0].to_bits(),
        initial_battery_wh.to_bits(),
        "battery_wh[0] must equal initial_battery_wh() bit-exactly"
    );
}

/// The ADOPTED `Spacecraft.power` fallback flows through the same P7
/// per-tier selection as an explicit block: a spacecraft owning an
/// Electrical-tier subsystem makes a `power: None` ground-downlink
/// request run the ELECTRICAL model (populated `soc` / `bus_v`, the
/// adopted subsystem's capacity driving the march start) — never a
/// silent legacy-math run on the wrong tier.
#[test]
fn adopted_spacecraft_electrical_tier_accepted_p7() {
    let electrical = subsystem_a()
        .with_electrical(electrical_fixture())
        .expect("electrical subsystem should build");
    let initial_battery_wh = electrical.initial_battery_wh();
    let response = simulate_with_sun(downlink_request(None, Some(spacecraft_with(electrical))));
    let telemetry = &response.telemetry;
    let n = telemetry.times_s.len();
    assert_eq!(telemetry.soc.len(), n, "soc carries exactly n samples");
    assert_eq!(telemetry.bus_v.len(), n, "bus_v carries exactly n samples");
    // Subsystem A ran through the adoption (capacity 200, initial_soc
    // 1.0 — the mission single home), pinning WHICH subsystem ran.
    assert_eq!(
        telemetry.battery_wh[0].to_bits(),
        initial_battery_wh.to_bits(),
        "the adopted spacecraft subsystem (A) must drive the march"
    );
}

/// The documented downgrade stays legal through the seam: an
/// `EnergyBalance`-tier subsystem CARRYING an electrical block (the
/// explicit `with_fidelity` downgrade) validates — the tier, not the
/// mere presence of the block, drives rule (f1').
#[test]
fn energy_balance_downgrade_with_carried_electrical_validates() {
    let downgraded = subsystem_b()
        .with_electrical(electrical_fixture())
        .expect("electrical subsystem should build")
        .with_fidelity(PowerModelFidelity::EnergyBalance)
        .expect("downgrade should validate");
    downlink_request(Some(downgraded), None)
        .validate()
        .expect("EnergyBalance-tier request with a carried electrical block must validate");
}

// ---------------------------------------------------------------------------
// (f) initial_soc plumbing through the service march
// ---------------------------------------------------------------------------

/// INITIAL-SoC KEY TEST (frozen convention 2, `to_bits` tolerance 0):
/// a capacity-128 subsystem with `with_initial_soc(0.5)` starts the
/// march at exactly 64 Wh (`battery_wh[0] == 0.5 * 128.0`, an exact
/// dyadic product), and the march thereafter follows the C7
/// closed-form recurrence — `battery_step_wh` hand-applied over the
/// telemetry's own solar/load channels reproduces the first 3 steps
/// bit-exactly (the total-eclipse fixture with a 112.5 W base load
/// makes them a non-trivial -2 Wh dyadic drain each). The DEFAULT
/// subsystem (initial_soc 1.0) starts at exactly capacity — the frozen
/// pre-P3 behavior, bit-identical.
#[test]
fn initial_soc_starts_the_march() {
    // DoD 0.75: floor 32 Wh, so the 64 Wh start sits inside the march
    // interval; base load 112.5 W = 2 Wh per 64 s step (dyadic).
    let battery = BatterySpec::new(128.0, 0.75, 1.0, 1.0).expect("battery should build");
    let half_start = PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        battery.clone(),
        LoadSpec::new(112.5, vec![("sc-tx".to_string(), TRANSMIT_LOAD_W)])
            .expect("loads should build"),
    )
    .expect("power subsystem should build")
    .with_initial_soc(0.5)
    .expect("initial_soc 0.5 should validate");

    let response = simulate_with_sun(downlink_request(Some(half_start), None));
    let telemetry = &response.telemetry;
    assert_eq!(
        telemetry.battery_wh[0].to_bits(),
        64.0_f64.to_bits(),
        "battery_wh[0] = initial_soc * capacity_wh = 0.5 * 128"
    );

    // The C7 closed-form recurrence, hand-applied over the telemetry's
    // own solar/load channels for the first 3 steps (bit-exact).
    let mut state_wh = 64.0_f64;
    for i in 0..3 {
        let net_power_w = telemetry.solar_input_w[i] - telemetry.load_w[i];
        state_wh = battery_step_wh(&battery, state_wh, net_power_w, STEP_S);
        assert_eq!(
            telemetry.battery_wh[i + 1].to_bits(),
            state_wh.to_bits(),
            "battery_wh[{}] must follow the hand-applied recurrence",
            i + 1
        );
    }
    // Non-trivial: the total-eclipse base-load drain moves the state.
    assert_eq!(
        telemetry.battery_wh[3].to_bits(),
        58.0_f64.to_bits(),
        "three 2 Wh dyadic drain steps from 64 Wh"
    );

    // The DEFAULT subsystem starts at exactly capacity (frozen pre-P3
    // behavior, bit-identical: the default initial_soc multiplies by
    // exactly 1.0).
    let default_start = simulate_with_sun(downlink_request(Some(subsystem_b()), None));
    assert_eq!(
        default_start.telemetry.battery_wh[0].to_bits(),
        128.0_f64.to_bits(),
        "the default subsystem starts FULL"
    );
}

// ---------------------------------------------------------------------------
// (g) Flow-level initial_battery_wh guards (DataFlowSim directly)
// ---------------------------------------------------------------------------

/// The `DataFlowSim` guard on `PowerFlowInput::initial_battery_wh`:
/// non-finite, below `floor_wh`, and above `capacity_wh` each reject
/// LOUDLY naming the field; exactly-floor and exactly-capacity are
/// ACCEPTED — and the exactly-floor start leaves the first step gated
/// while a window is open (the strictly-above-floor gate rule, no
/// special case).
#[test]
fn flow_level_initial_battery_guards() {
    // Floor exactly 96 Wh, capacity 128 Wh.
    let battery = BatterySpec::new(128.0, 0.25, 1.0, 1.0).expect("battery should build");
    let profile = DataGenerationProfile::ConstantRate { rate_bps: 1000.0 };
    let recorder = RecorderSpec::new(1.0e9, 1.0e6).expect("recorder should build");
    let solar = [0.0; 4];
    let drain = [1000.0; 4];
    let closed = [true; 4];
    let run = |initial_battery_wh: f64| {
        DataFlowSim::run(&DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s: STEP_S,
            drain_rate_bps: &drain,
            link_closed: &closed,
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w: 0.0,
                transmit_load_w: TRANSMIT_LOAD_W,
                initial_battery_wh,
                solar_input_w: &solar,
            }),
        })
    };

    // Rejections name the field, the value, and both bounds.
    for (bad, label) in [
        (f64::NAN, "NaN"),
        (95.0, "below floor"),
        (129.0, "above capacity"),
    ] {
        let err = run(bad)
            .expect_err(&format!("initial_battery_wh {label} must be rejected"))
            .to_string();
        for needle in ["initial_battery_wh", "floor_wh = 96", "capacity_wh = 128"] {
            assert!(
                err.contains(needle),
                "{label} error '{err}' should contain '{needle}'"
            );
        }
    }
    let below = run(95.0).expect_err("below floor").to_string();
    assert!(below.contains("95"), "the value 95 is named: {below}");

    // Exactly-floor ACCEPTED: the march starts at the floor and the
    // strictly-above-floor gate rule keeps the first (window-open,
    // data-scheduled) step gated.
    let at_floor = run(96.0).expect("exactly-floor start must be accepted");
    assert_eq!(at_floor.battery_wh[0].to_bits(), 96.0_f64.to_bits());
    assert!(
        at_floor.transmit_gated[0],
        "at exactly the floor the first open-window step is gated"
    );

    // Exactly-capacity ACCEPTED: the frozen start-full state; the first
    // step transmits (128 strictly above 96, projected 124 >= 96).
    let at_capacity = run(128.0).expect("exactly-capacity start must be accepted");
    assert_eq!(at_capacity.battery_wh[0].to_bits(), 128.0_f64.to_bits());
    assert!(
        !at_capacity.transmit_gated[0],
        "a full battery transmits the first step"
    );
}

// ---------------------------------------------------------------------------
// (h) Determinism: bit-identical replay through the P3 seam
// ---------------------------------------------------------------------------

/// Determinism (`to_bits` tolerance 0): two identical powered runs
/// through the SPACECRAFT-FALLBACK path replay bit-identically across
/// every f64 channel, gate flag, gate-event epoch, window field, and
/// summary field (no RNG anywhere in the P3 seam).
#[test]
fn determinism_bit_identical_replay() {
    let make = || downlink_request(None, Some(spacecraft_with(subsystem_b())));
    let first = simulate_with_sun(make());
    let second = simulate_with_sun(make());
    assert_gate_trips(&first);
    assert_responses_identical(&first, &second);
}
