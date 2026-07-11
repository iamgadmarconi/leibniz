//! P7 Electrical-tier comms transmit-gate integration tests.
//!
//! OWNER: p7-comms-service. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it locks the P7
//! per-tier model selection of `CommsDataFlowService` end to end:
//!
//! - Electrical-tier acceptance (validation rule (f1') now accepts BOTH
//!   tiers of the closed `PowerModelFidelity` enum);
//! - the electrical `g_effective` precompute through the SAME public
//!   single homes the standalone power service uses (`PanelSpec`,
//!   `PointingSource::attitude_first`, `evaluate_array_illumination`,
//!   `solar_irradiance_w_m2`, the CYLINDRICAL frozen comms v1 eclipse
//!   model);
//! - the populated OPTIONAL `soc` / `bus_v` telemetry channels
//!   (empty-Vec-means-absent, extending the C7 power-group convention;
//!   SoC in `[0, 1]` over FULL capacity, frozen convention 2:
//!   `battery_wh = soc * capacity_wh`);
//! - gate decisions at step START (ZOH), grid-quantized
//!   `TransmitGateEvent` runs, fully deterministic — no RNG
//!   (bit-identical replay, `to_bits` tolerance 0);
//! - the C6 / energy-tier regressions (power `None` and the
//!   EnergyBalance tier leave the electrical channels EMPTY; the (f2) /
//!   (f3) relay/uplink rejections stay verbatim).
//!
//! Fixtures are self-contained copies of the `comms_power_c7.rs` /
//! `power_precedence_p3.rs` idiom: a per-file `SpiceBackend` stub with
//! identity `sxform` whose SunSpice arm answers the sun query with a
//! fabricated fixed state, `BodyRegistry::default_solar_system()`, an
//! equatorial ground station with an X-band chain, and straight-line
//! trajectories with `FrameOrigin::CentralBody("earth")`.
//!
//! DYADIC closed-form construction (test 1/3): flat voc table (4.0 V
//! per cell, 8 series -> 32.0 V pack), ZERO internal resistance,
//! harness efficiency exactly 1.0, PPT topology at mppt efficiency
//! exactly 1.0, pack capacity 6.25 Ah x 2 parallel = 12.5 Ah, transmit
//! load 703.125 W, 64 s grid step, total eclipse (sun on -x, the flyby
//! stays inside the earth shadow cylinder): every transmit step
//! discharges the SoC by EXACTLY 1/32 (all operations dyadic-exact), so
//! from the full start the 0.75 floor (DoD limit 0.25) is reached after
//! exactly 8 transmit steps and the 9th in-window step is the first
//! gated one.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::{AccessConfig, StateProvider},
        adcs::{AttitudeSource, TelemetryAttitudeSource},
        comms::TransmitGateEvent,
        coverage::GroundStationSpec,
    },
    comms::{
        CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, ContactRequest,
        ContactSource, DataGenerationProfile, GainPattern, GroundTerminalSpec, LinkBudgetRequest,
        LinkDirection, LinkEnd, LinkSpec, RelayContactRequest, RelayPath,
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        eclipse::EclipseModel,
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
            ArrayCircuitSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec, ElectricalPowerSpec,
            EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity, PowerSubsystem, SolarArrayPointing,
            SolarArraySpec, SolarCellSpec,
        },
    },
    power::{
        ElectricalMarchInput, ElectricalModel, EpsModel, PointingSource, SolarSampleGeometry,
        TransmitPowerModel, default_panel_array,
        electrical::{BatteryPackModel, SolarArrayModel},
        electrical_march, evaluate_solar_flux_sample,
    },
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
// Ground-downlink fixtures (the C7 flyby idiom)
// ---------------------------------------------------------------------------

const GROUND_FREQUENCY_HZ: f64 = 7.15e9;
const SC_FREQUENCY_HZ: f64 = 8.425e9;
const BIT_RATE_BPS: f64 = 2.0e6;
const REQUIRED_EBN0_DB: f64 = 4.4;
const MASK_DEG: f64 = 30.0;

/// Evaluation span / step: 20 samples on the 64 s power-of-two grid.
const SPAN: (f64, f64) = (0.0, 1216.0);
const STEP_S: f64 = 64.0;
const N: usize = 20;

/// TOTAL-ECLIPSE flyby geometry (the C7 idiom): `y(t) = -3000 + 5t` km
/// with x pinned above the station; `|y|` stays below the earth radius
/// over the whole span, so under the -x sun the effective irradiance is
/// exactly 0.0 everywhere and every SoC step is dyadic-exact.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;

/// Fabricated sun placements (order 1 au): -x eclipses the flyby, +x
/// lights the overhead hover.
const SUN_NEG_X_KM: [f64; 3] = [-1.496e8, 0.0, 0.0];
const SUN_POS_X_KM: [f64; 3] = [1.496e8, 0.0, 0.0];

/// DYADIC transmit load, W: through the 32.0 V flat-voc zero-resistance
/// pack (12.5 Ah), `i = -703.125 / 32 = -21.97265625 A` and
/// `delta_soc = i * 64 / (12.5 * 3600) = -1/32` EXACTLY per transmit
/// step (every operation dyadic).
const TRANSMIT_LOAD_W: f64 = 703.125;

/// The dyadic SoC discharge per transmit step of the closed form.
const SOC_STEP: f64 = 1.0 / 32.0;

/// The gating battery: DoD limit 0.25 -> `soc_floor` exactly 0.75, so
/// the full start crosses the floor after exactly `0.25 / SOC_STEP = 8`
/// transmit steps.
const GATING_DOD_LIMIT: f64 = 0.25;
const GATING_CAPACITY_WH: f64 = 128.0;

/// Closed-form floor-crossing offset: the k-th in-window transmit step
/// (0-indexed) starts at `soc = 1 - k * SOC_STEP`; the gate needs
/// STRICTLY above the floor at step start, so step 8 (soc exactly 0.75)
/// is the first gated one.
const FLOOR_CROSSING_TRANSMIT_STEPS: usize = 8;

fn gaussian(peak_gain_dbi: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad: 0.02,
    }
}

/// Equatorial station (30 deg mask) with BOTH a transmit chain
/// (`gs-tx`) and a receive chain (`gs-rx`) on one dish.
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

/// Spacecraft subsystem with BOTH a transmit chain (`sc-tx`) and a
/// receive chain (`sc-rx`).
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

/// Straight-line flyby `[7378.137, y0 + vy*t, 0]` covering the span:
/// one mid-span pass over the station (in-window samples 4..=14 on the
/// 64 s grid), TOTAL eclipse under the -x sun.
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

/// Hovering trajectory pinned at the station zenith (elevation 90 deg
/// over the whole span): the link is closed at EVERY sample; SUNLIT
/// under the +x sun.
fn overhead_trajectory() -> Trajectory {
    knotted_trajectory(1260.0, |_t| [7378.137, 0.0, 0.0, 0.0, 0.0, 0.0])
}

/// Modem-free downlink contact search over the given trajectory.
fn contact_request(trajectory: Trajectory) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory,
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

/// Uplink variant of the contact search over the flyby.
fn uplink_contact_request() -> ContactRequest {
    let mut request = contact_request(flyby_trajectory());
    request.link.direction = LinkDirection::Uplink;
    request.link.transmitter = "gs-tx".to_string();
    request.link.receiver = "sc-rx".to_string();
    request
}

/// Recorder big enough that no in-window step ever starves and no step
/// overflows; whole bits, so the uplink integer boundary (a2') passes.
fn big_recorder() -> RecorderSpec {
    RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build")
}

/// The full DOWNLINK simulation request on the FROZEN default grid.
fn downlink_request(trajectory: Trajectory, power: Option<PowerSubsystem>) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(trajectory)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power,
        spacecraft: None,
        schedule: None,
    }
}

// ---------------------------------------------------------------------------
// Electrical subsystem fixtures (closed-form idealizations)
// ---------------------------------------------------------------------------

/// Idealized electrical spec (the plan closed-form fixture): flat voc
/// table (4.0 V per cell), ZERO internal resistance, PPT with mppt and
/// harness efficiency exactly 1.0, no thermal model. `parallel` scales
/// the pack capacity: 2 gives the dyadic 12.5 Ah gating pack, 256 the
/// oversized 1600 Ah pack whose gate never trips.
fn electrical_spec(parallel: u32) -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        SolarCellSpec::new(2.7, 0.52, 2.4, 0.5, 1361.0, 298.15, 0.0, 0.0)
            .expect("solar cell should build"),
        ArrayCircuitSpec::new(20, 10).expect("array circuit should build"),
        None,
        BatteryCellSpec::new(vec![(0.0, 4.0), (1.0, 4.0)], 0.0, 6.25, None)
            .expect("battery cell should build"),
        BatteryPackSpec::new(8, parallel).expect("battery pack should build"),
        EpsSpec::new(
            EpsTopology::PeakPowerTracking {
                mppt_efficiency: 1.0,
            },
            1.0,
            0.9,
        )
        .expect("eps should build"),
    )
    .expect("electrical spec should build")
}

/// A sun-tracking subsystem shell (unit-efficiency legacy battery
/// scalars, the given base load, the dyadic transmit load keyed to the
/// downlink transmitter).
fn subsystem_shell(
    capacity_wh: f64,
    depth_of_discharge_limit: f64,
    base_load_w: f64,
) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        BatterySpec::new(capacity_wh, depth_of_discharge_limit, 1.0, 1.0)
            .expect("battery should build"),
        LoadSpec::new(base_load_w, vec![("sc-tx".to_string(), TRANSMIT_LOAD_W)])
            .expect("loads should build"),
    )
    .expect("power subsystem should build")
}

/// The UNDER-POWERED gating subsystem of the dyadic closed form: floor
/// `soc_floor = 0.75`, zero base load, 12.5 Ah pack — the gate trips at
/// the 9th in-window transmit step.
fn gating_subsystem() -> PowerSubsystem {
    subsystem_shell(GATING_CAPACITY_WH, GATING_DOD_LIMIT, 0.0)
        .with_electrical(electrical_spec(2))
        .expect("electrical subsystem should build")
}

/// The OVERSIZED subsystem (1600 Ah pack, DoD floor 0.5): sunlit hover
/// discharge is ~1.7e-4 SoC per step — the gate never trips.
fn oversized_subsystem() -> PowerSubsystem {
    subsystem_shell(4096.0, 0.5, 25.0)
        .with_electrical(electrical_spec(256))
        .expect("electrical subsystem should build")
}

/// An EnergyBalance-tier subsystem (the C7 legacy shape; no electrical
/// block).
fn energy_subsystem() -> PowerSubsystem {
    subsystem_shell(GATING_CAPACITY_WH, GATING_DOD_LIMIT, 0.0)
}

// ---------------------------------------------------------------------------
// Bent-pipe relay fixture (the C5 idiom, for the (f2) rejection)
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

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// Simulate under the sun-capable stub and the default solar-system
/// registry (earth and sun present).
fn simulate_with_sun(request: CommsDataFlowRequest, sun_pos_km: [f64; 3]) -> CommsDataFlowResponse {
    let spice = SunSpice { sun_pos_km };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// Simulate under the plain C6 environment (no sun ephemeris, EMPTY
/// body registry) — only valid for unpowered requests.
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

/// Reconstruct the P7 comms `g_effective` series through the SAME
/// public single homes the service consumes (`default_panel_array` —
/// the frozen default single panel — `PointingSource::attitude_first`
/// with no attitude source — the analytic path — and the P7 flux
/// single home `evaluate_solar_flux_sample` under the CYLINDRICAL
/// frozen comms v1 eclipse model) on the same grid
/// `t_i = start + i * dt`.
fn reconstruct_g_effective(
    subsystem: &PowerSubsystem,
    trajectory: &Trajectory,
    sun_pos_km: [f64; 3],
) -> Vec<f64> {
    let spice = SunSpice { sun_pos_km };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let earth = bodies.get("earth").expect("earth in registry");
    let sun = bodies.get("sun").expect("sun in registry");
    let pointing = PointingSource::attitude_first(None, subsystem.solar_array().pointing());
    let panels =
        default_panel_array(subsystem.solar_array().area_m2()).expect("panel array should build");
    let mut g_effective = Vec::with_capacity(N);
    for i in 0..N {
        // Grid time as the PRODUCT (the frozen grid rule).
        let t_i = SPAN.0 + i as f64 * STEP_S;
        let state = StateProvider::state_at(trajectory, t_i, &ctx).expect("spacecraft state");
        let sun_state = sun.state_at(t_i, earth, "J2000", &ctx).expect("sun state");
        let geometry = SolarSampleGeometry {
            sc_pos_i_km: [state[0], state[1], state[2]],
            sc_vel_i_km_s: [state[3], state[4], state[5]],
            sun_pos_i_km: [sun_state[0], sun_state[1], sun_state[2]],
            occulting_body_pos_i_km: [0.0; 3],
            occulting_body_radius_km: earth.radius_km,
            sun_radius_km: sun.radius_km,
        };
        let flux = evaluate_solar_flux_sample(
            &panels,
            &pointing,
            EclipseModel::Cylindrical,
            t_i,
            &geometry,
        )
        .expect("flux sample");
        g_effective.push(flux.g_effective_w_m2);
    }
    g_effective
}

/// The march's transmit-request pattern: the drain rate is constant and
/// strictly positive in this fixture, so a step requests transmission
/// iff its start sample lies inside a RAW response window (BOTH
/// endpoints inclusive — the frozen C6 membership rule). The final
/// sample never requests (no step follows it).
fn requested_pattern(response: &CommsDataFlowResponse) -> Vec<bool> {
    let n = response.telemetry.times_s.len();
    (0..n)
        .map(|i| {
            let t_i = SPAN.0 + i as f64 * STEP_S;
            i < n - 1
                && response
                    .windows
                    .iter()
                    .any(|w| t_i >= w.start_epoch_et() && t_i <= w.end_epoch_et())
        })
        .collect()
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
// (1) The plan KEY consistency test: gate epochs match a standalone
//     replay and the dyadic closed form
// ---------------------------------------------------------------------------

/// P7 KEY TEST (plan oracle, grid-quantized, f64 `to_bits` equality on
/// epochs): the under-powered Electrical subsystem in TOTAL eclipse
/// trips the transmit gate mid-pass. An INDEPENDENT reconstruction of
/// the `g_effective` series through the same public single homes drives
/// a standalone [`ElectricalModel`] replay with the same requested
/// pattern; the comms `transmit_gate_events` epochs EQUAL the replay's
/// gate-off runs exactly, and the first gated step index equals the
/// closed-form floor crossing of the dyadic construction (8 transmit
/// steps of exactly 1/32 SoC from the full start to the 0.75 floor).
#[test]
fn p7_electrical_gate_epochs_match_standalone_replay() {
    let subsystem = gating_subsystem();
    assert_eq!(subsystem.fidelity(), PowerModelFidelity::Electrical);
    let response = simulate_with_sun(
        downlink_request(flyby_trajectory(), Some(subsystem.clone())),
        SUN_NEG_X_KM,
    );
    let telemetry = &response.telemetry;
    let n = telemetry.times_s.len();
    assert_eq!(n, N, "the frozen default grid");

    // Independent g_effective reconstruction: the total-eclipse flyby
    // zeroes it everywhere (dyadic-exact discharge steps).
    let g_effective = reconstruct_g_effective(&subsystem, &flyby_trajectory(), SUN_NEG_X_KM);
    assert!(
        g_effective.iter().all(|&g| g == 0.0),
        "the total-eclipse fixture must zero the effective irradiance"
    );

    // Standalone replay: the same public ElectricalModel single home,
    // stepped with the same requested pattern.
    let requested = requested_pattern(&response);
    assert!(
        requested.iter().any(|&r| r),
        "non-vacuous: the flyby must produce a pass"
    );
    let mut model = ElectricalModel::new(&subsystem, TRANSMIT_LOAD_W, g_effective, STEP_S)
        .expect("standalone electrical model should build");
    let mut replay_gated = Vec::with_capacity(n);
    for i in 0..n - 1 {
        let step = model.step(i, requested[i]).expect("model step");
        replay_gated.push(requested[i] && !step.transmit_allowed);
    }
    model.final_sample().expect("final sample");
    // FROZEN final-sample rule: no step follows it, never gated.
    replay_gated.push(false);

    // The comms gate flags equal the replay flags sample by sample ...
    assert_eq!(
        telemetry.transmit_gated, replay_gated,
        "comms gate flags must equal the standalone replay"
    );
    // ... and the grid-quantized event epochs are EXACTLY equal.
    let replay_events = TransmitGateEvent::from_flags(&telemetry.times_s, &replay_gated);
    assert!(
        !telemetry.transmit_gate_events.is_empty(),
        "non-vacuous: the gate must trip mid-span"
    );
    assert_eq!(
        telemetry.transmit_gate_events.len(),
        replay_events.len(),
        "gate event count"
    );
    for (i, (a, b)) in telemetry
        .transmit_gate_events
        .iter()
        .zip(&replay_events)
        .enumerate()
    {
        assert_eq!(
            a.start_et_s.to_bits(),
            b.start_et_s.to_bits(),
            "gate event {i} start epoch"
        );
        assert_eq!(
            a.end_et_s.to_bits(),
            b.end_et_s.to_bits(),
            "gate event {i} end epoch"
        );
    }

    // Closed-form dyadic floor crossing: the FIRST gated step is
    // exactly FLOOR_CROSSING_TRANSMIT_STEPS after the first in-window
    // step, where the SoC sits EXACTLY on the 0.75 floor (strictly-
    // above-floor gate rule: exactly at the floor is OFF).
    let first_requested = requested
        .iter()
        .position(|&r| r)
        .expect("a pass must exist");
    let first_gated = telemetry
        .transmit_gated
        .iter()
        .position(|&g| g)
        .expect("the gate must trip");
    assert_eq!(
        first_gated,
        first_requested + FLOOR_CROSSING_TRANSMIT_STEPS,
        "closed-form floor-crossing step index"
    );
    let soc_floor = 1.0 - GATING_DOD_LIMIT;
    assert_eq!(
        telemetry.soc[first_gated].to_bits(),
        soc_floor.to_bits(),
        "the SoC lands EXACTLY on the floor at the first gated step"
    );
    assert_eq!(
        telemetry.soc[first_gated - 1].to_bits(),
        (soc_floor + SOC_STEP).to_bits(),
        "the last allowed step starts exactly one dyadic step above the floor"
    );
    assert_eq!(
        telemetry.transmit_gate_events[0].start_et_s.to_bits(),
        telemetry.times_s[first_gated].to_bits(),
        "the event start is the grid-quantized first gated epoch"
    );
}

// ---------------------------------------------------------------------------
// (2) Electrical channels bit-identical to the standalone P6 march
// ---------------------------------------------------------------------------

/// With an oversized battery (the gate never trips) and the link closed
/// at EVERY sample (zenith hover), the comms electrical channels are a
/// pure re-expression of the standalone P6 `electrical_march` over the
/// reconstructed `g_effective` series and the telemetry's own `load_w`
/// channel: `soc` and `bus_v` bit-identical (`to_bits` tolerance 0).
#[test]
fn p7_electrical_channels_bit_identical_to_electrical_march() {
    let subsystem = oversized_subsystem();
    let response = simulate_with_sun(
        downlink_request(overhead_trajectory(), Some(subsystem.clone())),
        SUN_POS_X_KM,
    );
    let telemetry = &response.telemetry;
    let n = telemetry.times_s.len();
    assert_eq!(n, N, "the frozen default grid");
    assert!(
        telemetry.link_closed.iter().all(|&closed| closed),
        "the zenith hover must close the link at every sample"
    );
    assert!(
        telemetry.transmit_gated.iter().all(|&gated| !gated),
        "the oversized battery must never trip the gate"
    );
    assert_eq!(telemetry.soc.len(), n);
    assert_eq!(telemetry.bus_v.len(), n);

    // Reconstructed effective irradiance: sunlit, strictly positive.
    let g_effective = reconstruct_g_effective(&subsystem, &overhead_trajectory(), SUN_POS_X_KM);
    assert!(
        g_effective.iter().all(|&g| g > 0.0),
        "the sunlit fixture must illuminate the array"
    );

    // The standalone P6 electrical march over the SAME spec-to-model
    // single homes, the reconstructed irradiance, and the telemetry's
    // own load channel (base + transmit on every step, base at the
    // final sample — the recorded march loads).
    let electrical = subsystem.electrical().expect("electrical spec present");
    let array = SolarArrayModel::from_specs(electrical.solar_cell(), electrical.array_circuit())
        .expect("array model");
    let battery = BatteryPackModel::from_spec(electrical.battery_cell(), electrical.battery_pack())
        .expect("battery pack model");
    let eps = EpsModel::from_spec(electrical.eps(), subsystem.battery()).expect("eps model");
    let march = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &battery,
        eps: &eps,
        thermal: None,
        t_ref_k: electrical.solar_cell().t_ref_k(),
        g_effective_w_m2: &g_effective,
        load_w: &telemetry.load_w,
        initial_soc: subsystem.initial_soc(),
        step_s: STEP_S,
        degradation: None,
    })
    .expect("standalone electrical march");

    assert_bits_identical(&march.soc, &telemetry.soc, "soc");
    assert_bits_identical(&march.bus_v, &telemetry.bus_v, "bus_v");
}

// ---------------------------------------------------------------------------
// (3) Conservation and channel identities through gating
// ---------------------------------------------------------------------------

/// On the gating scenario, per sample: `battery_wh = soc * capacity_wh`
/// bit-exactly (frozen convention 2, the single derivation in the
/// electrical model); every gated sample has `link_closed` true and an
/// achieved downlink rate of EXACTLY `0.0` (the whole-step ZOH
/// suppression); `load_w` is the REQUESTED composition (base + transmit
/// exactly while transmitting, base otherwise); and the C6 data
/// conservation identity `generated = downlinked + dropped + fill
/// delta` holds at 1e-12 relative at every sample.
#[test]
fn p7_electrical_conservation_through_gating() {
    let subsystem = gating_subsystem();
    let capacity_wh = subsystem.battery().capacity_wh();
    let base_load_w = subsystem.loads().base_load_w();
    let response = simulate_with_sun(
        downlink_request(flyby_trajectory(), Some(subsystem)),
        SUN_NEG_X_KM,
    );
    let telemetry = &response.telemetry;
    let n = telemetry.times_s.len();
    assert!(
        telemetry.transmit_gated.iter().any(|&gated| gated),
        "non-vacuous: the fixture must exercise the gate"
    );
    let requested = requested_pattern(&response);

    for i in 0..n {
        // Frozen convention 2, bit-exact per sample.
        assert_eq!(
            telemetry.battery_wh[i].to_bits(),
            (telemetry.soc[i] * capacity_wh).to_bits(),
            "battery_wh[{i}] must equal soc[{i}] * capacity_wh bit-exactly"
        );
        // Gated means: link closed, data scheduled, power vetoed the
        // WHOLE step's drain (ZOH) — the achieved rate is exactly 0.0.
        if telemetry.transmit_gated[i] {
            assert!(
                telemetry.link_closed[i],
                "gated sample {i} must have the link closed"
            );
            assert_eq!(
                telemetry.downlink_rate_bps[i].to_bits(),
                0.0_f64.to_bits(),
                "gated sample {i} must drain exactly nothing"
            );
        }
        // REQUESTED-load composition (mirrors C7): base + transmit
        // exactly while transmitting, base otherwise (the final sample
        // never transmits — no step follows it).
        let transmitting = requested[i] && !telemetry.transmit_gated[i];
        let expected_load_w = if transmitting {
            base_load_w + TRANSMIT_LOAD_W
        } else {
            base_load_w
        };
        assert_eq!(
            telemetry.load_w[i].to_bits(),
            expected_load_w.to_bits(),
            "load_w[{i}] must be the requested composition exactly"
        );
        // The C6 conservation identity at 1e-12 relative.
        let generated = telemetry.cumulative_generated_bits[i];
        let accounted = telemetry.cumulative_downlinked_bits[i]
            + telemetry.cumulative_dropped_bits[i]
            + (telemetry.recorder_fill_bits[i] - telemetry.recorder_fill_bits[0]);
        let tolerance = 1e-12 * f64::max(1.0, generated.abs());
        assert!(
            (generated - accounted).abs() <= tolerance,
            "conservation at sample {i}: generated {generated} vs accounted {accounted}"
        );
    }
}

// ---------------------------------------------------------------------------
// (4) Energy tier: electrical channels stay EMPTY, legacy channels
//     deterministic
// ---------------------------------------------------------------------------

/// An EnergyBalance-tier powered run populates the five legacy C7
/// channels and leaves the P7 electrical channels EMPTY
/// (empty-Vec-means-absent); two identical runs are bit-identical on
/// all five legacy channels (`to_bits` tolerance 0 — determinism, no
/// RNG).
#[test]
fn p7_energy_tier_leaves_electrical_channels_empty() {
    let run = || {
        simulate_with_sun(
            downlink_request(flyby_trajectory(), Some(energy_subsystem())),
            SUN_NEG_X_KM,
        )
    };
    let first = run();
    let second = run();
    let telemetry = &first.telemetry;

    assert!(!telemetry.battery_wh.is_empty(), "battery_wh populated");
    assert!(
        !telemetry.solar_input_w.is_empty(),
        "solar_input_w populated"
    );
    assert!(!telemetry.load_w.is_empty(), "load_w populated");
    assert!(
        !telemetry.transmit_gated.is_empty(),
        "transmit_gated populated"
    );
    assert!(
        telemetry.soc.is_empty(),
        "the energy tier carries no soc channel"
    );
    assert!(
        telemetry.bus_v.is_empty(),
        "the energy tier carries no bus_v channel"
    );

    // The five legacy channels, bit-identical across identical runs.
    assert_bits_identical(
        &first.telemetry.battery_wh,
        &second.telemetry.battery_wh,
        "battery_wh",
    );
    assert_bits_identical(
        &first.telemetry.solar_input_w,
        &second.telemetry.solar_input_w,
        "solar_input_w",
    );
    assert_bits_identical(&first.telemetry.load_w, &second.telemetry.load_w, "load_w");
    assert_eq!(
        first.telemetry.transmit_gated, second.telemetry.transmit_gated,
        "transmit_gated"
    );
    assert_eq!(
        first.telemetry.transmit_gate_events.len(),
        second.telemetry.transmit_gate_events.len(),
        "gate event count"
    );
    for (i, (a, b)) in first
        .telemetry
        .transmit_gate_events
        .iter()
        .zip(&second.telemetry.transmit_gate_events)
        .enumerate()
    {
        assert_eq!(
            a.start_et_s.to_bits(),
            b.start_et_s.to_bits(),
            "gate event {i} start"
        );
        assert_eq!(
            a.end_et_s.to_bits(),
            b.end_et_s.to_bits(),
            "gate event {i} end"
        );
    }
}

// ---------------------------------------------------------------------------
// (5) Power None: the C6 shape, all seven power channels EMPTY
// ---------------------------------------------------------------------------

/// A power-less request leaves ALL SEVEN power-group channels empty
/// (the five C7 channels plus the two P7 electrical channels) — the C6
/// regression, run under the C6 baseline environment (no sun ephemeris,
/// empty registry: the power seam is demonstrably never touched).
#[test]
fn p7_power_none_unchanged_no_electrical_channels() {
    let response = simulate_c6_baseline(downlink_request(flyby_trajectory(), None));
    let telemetry = &response.telemetry;
    assert!(telemetry.battery_wh.is_empty(), "battery_wh");
    assert!(telemetry.solar_input_w.is_empty(), "solar_input_w");
    assert!(telemetry.load_w.is_empty(), "load_w");
    assert!(telemetry.transmit_gated.is_empty(), "transmit_gated");
    assert!(
        telemetry.transmit_gate_events.is_empty(),
        "transmit_gate_events"
    );
    assert!(telemetry.soc.is_empty(), "soc");
    assert!(telemetry.bus_v.is_empty(), "bus_v");
    assert!(
        !response.windows.is_empty(),
        "non-vacuous: the flyby must produce a pass"
    );
}

// ---------------------------------------------------------------------------
// (5b) Rule (f5): Electrical tier + C9 attitude source rejects loudly
// ---------------------------------------------------------------------------

/// An identity-attitude telemetry source covering the whole evaluation
/// span (bounds `(0, 1300)` contain `SPAN`, so the C9 containment rule
/// (d) of `ContactRequest::validate` passes and any rejection is
/// attributable to the power rules alone).
fn identity_attitude_source() -> Arc<dyn AttitudeSource> {
    Arc::new(
        TelemetryAttitudeSource::from_samples(
            vec![0.0, 1300.0],
            vec![[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            0.0,
        )
        .expect("attitude source should build"),
    )
}

/// Rule (f5): a powered ELECTRICAL-tier downlink request that carries a
/// C9 contact attitude source is rejected LOUDLY at the request
/// boundary — the comms power precompute evaluates the frozen default
/// single panel (placeholder normal, meaningless under true attitude),
/// so silently falling back to analytic array pointing while the RF
/// chain consumes the true attitude would violate the frozen
/// attitude-first incidence convention. The ENERGY tier keeps accepting
/// the same attitude source (the bit-frozen C7 solar math never
/// consumed attitude — regression-locked scope of the new rule).
#[test]
fn p7_electrical_attitude_source_rejected() {
    // Electrical tier + attitude: loud (f5) rejection.
    let mut contact = contact_request(flyby_trajectory());
    contact.attitude = Some(identity_attitude_source());
    let request = CommsDataFlowRequest {
        source: ContactSource::Ground(contact),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: Some(gating_subsystem()),
        spacecraft: None,
        schedule: None,
    };
    expect_validation_error(
        request,
        &[
            "Electrical fidelity tier does not support a contact attitude source",
            "attitude-first",
        ],
    );

    // Scope lock: the ENERGY tier still accepts the identical attitude
    // source (rule (f5) is Electrical-only).
    let mut contact = contact_request(flyby_trajectory());
    contact.attitude = Some(identity_attitude_source());
    let request = CommsDataFlowRequest {
        source: ContactSource::Ground(contact),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: Some(energy_subsystem()),
        spacecraft: None,
        schedule: None,
    };
    request
        .validate()
        .expect("the EnergyBalance tier must keep accepting an attitude source");
}

// ---------------------------------------------------------------------------
// (6) The (f2)/(f3) scope rejections are tier-independent
// ---------------------------------------------------------------------------

/// An Electrical-tier subsystem does NOT soften the loud v1 scope
/// rules: a relay source with a power block still rejects with the rule
/// (f2) message; an uplink ground source with a power block still
/// rejects with the rule (f3) message.
#[test]
fn p7_electrical_relay_uplink_still_rejected() {
    // (f2) Relay source.
    let relay_request = CommsDataFlowRequest {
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
        power: Some(gating_subsystem()),
        spacecraft: None,
        schedule: None,
    };
    expect_validation_error(
        relay_request,
        &[
            "power gating v1 supports ground downlink",
            "Relay source with a power block",
        ],
    );

    // (f3) Uplink ground source (whole-bit recorder passes rule (a2'),
    // so the rejection is attributable to (f3) alone).
    let uplink_request = CommsDataFlowRequest {
        source: ContactSource::Ground(uplink_contact_request()),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 4.0e6 },
        recorder: RecorderSpec::new(1.0e12, 0.0).expect("recorder should build"),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power: Some(gating_subsystem()),
        spacecraft: None,
        schedule: None,
    };
    expect_validation_error(
        uplink_request,
        &["power gating requires link.direction = downlink", "uplink"],
    );
}
