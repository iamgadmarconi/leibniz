//! N4 comms-network service public-API integration tests — the
//! milestone's DUPLEX + POWER + CONTENTION oracles, end-to-end through
//! `CommsNetworkDataFlowService`.
//!
//! OWNER: P4-network-service-integration. This file compiles as a
//! separate crate: only `pub` items of native-core are reachable, so it
//! guards the N4 re-export wiring (`Duplex`, `NetworkContentionRequest`,
//! `NetworkReceiverRequest`, `NetworkNodePowerReport`,
//! `NetworkScheduleReport`, the P3 txrx report types) and the service's
//! composition of the P1 duplex-aware lowering, the P2 power-gated
//! march, and the P3 (Tx node x Rx antenna) contention scheduler.
//!
//! ORACLES (the P4 contract; every integer assertion is exact `==`):
//! 1. FDD independent up/down conservation end-to-end (both directions
//!    move the closed-form per-step volume simultaneously);
//! 2. TDD half-duplex time-share conservation: share `s` yields exactly
//!    `floor(rate * s * step)` bits per BOTH-closed step, the full step
//!    when exactly one direction is closed, EXACT conservation;
//! 3. power-gated vs ungated delivered delta in closed form (dyadic
//!    battery/loads, total-eclipse sun placement so solar is exactly
//!    0.0 — the C7 test idiom);
//! 4. Tx-to-Rx contention no-overlap on a 3-node net with an ISL Rx
//!    antenna bottleneck (one antenna, two transmitters: the lower
//!    priority is rejected `no_free_antenna` and its edge never opens);
//! 5. contention + duplex + power COMPOSED golden — a fixed
//!    deterministic scenario with the full closed-form response pinned
//!    against committed literals;
//! 6. bit-identical replay (two runs, full-response `==`);
//! 7. N3 regression: all three routing policies still deliver the N3
//!    line-topology closed forms with the N4 fields at defaults, with
//!    empty power reports and no schedule report.
//!
//! Fixtures: the N3 STATIC hover idiom under an identity-rotation SPICE
//! stub (ECEF equals J2000, every edge RF-feasible over the WHOLE span,
//! schedules alone dictate the contact plan) extended with the C6/C7
//! fabricated sun ephemeris (target NAIF `"10"`, observer earth `"399"`)
//! placed on the -x axis so the +x hovers sit in the earth's cylindrical
//! shadow — total eclipse, solar input exactly 0.0. Integer rates and
//! steps make every `bits_per_step` product exact: fast capacity
//! 2e6 bit/s * 0.5 overhead * 60 s = 60_000_000 bits/step (half-duplex
//! shares 0.75/0.25/0.5 give 45_000_000 / 15_000_000 / 30_000_000);
//! saturating generation 4e6 bit/s * 60 s = 240_000_000 bits/step;
//! modest generation 4096 bit/s * 60 s = 245_760 bits/step. Battery
//! math is dyadic: 225 W * 60 s / 3600 s/h = 3.75 Wh per transmit step
//! against a 64 Wh battery with a 32 Wh DoD floor — exactly 8 transmit
//! steps, minimum battery exactly 34 Wh.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, GainPattern, GroundTerminalSpec, LinkBudgetRequest, LinkDirection, LinkEnd,
        LinkSpec, TxRxRejectionReason,
        crosslink::CrosslinkContactRequest,
        network::{
            BufferCapacity, BufferSpec, CommsNetworkDataFlowRequest, CommsNetworkDataFlowResponse,
            CommsNetworkDataFlowService, Duplex, NetworkContentionRequest, NetworkDemandRequest,
            NetworkEdgeContactRequest, NetworkEdgeRequest, NetworkNodeRequest,
            NetworkReceiverRequest, NodeKind, RoutingPolicyKind,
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
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
        power::{
            ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
            ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity,
            PowerSubsystem, SolarArrayPointing, SolarArraySpec, SolarCellSpec,
        },
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

// ---------------------------------------------------------------------------
// SPICE stub: identity rotations (the N3 hover idiom) + the C6/C7
// fabricated sun ephemeris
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

/// SPICE stub whose body-fixed rotation is the identity (ECEF equals
/// J2000 — a constant J2000 position hovers motionless over the
/// station) PLUS a fabricated sun ephemeris answering the
/// `CelestialBody::state_at` sun query (target NAIF `"10"`, observer
/// earth `"399"`, frame `"J2000"`) with a fixed position and zero
/// velocity — the C6/C7 power-test idiom.
struct SunHoverSpice {
    sun_pos_km: [f64; 3],
}

impl SpiceBackend for SunHoverSpice {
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
// Static hover fixture (the N3 idiom) + the closed-form constants
// ---------------------------------------------------------------------------

/// Evaluation span, TDB `et` seconds.
const SPAN: (f64, f64) = (0.0, 6000.0);

/// Contact-search sample step, seconds (also the FROZEN default march
/// grid).
const STEP_S: f64 = 60.0;

/// Number of samples on the shared grid: `(6000 - 0) / 60 + 1`.
const N_SAMPLES: usize = 101;

/// Information bit rate, bit/s (the modem-absent FROZEN fallback rate).
const BIT_RATE_BPS: f64 = 2.0e6;

/// Framing overhead factor: the marched rate is `2e6 * 0.5 = 1e6`
/// bit/s, so a full 60 s step moves exactly 60_000_000 bits.
const OVERHEAD: f64 = 0.5;

/// Full-step whole bits per closed step (`1e6 * 60`).
const FULL_STEP_BITS: u64 = 60_000_000;

/// Modest constant generation rate, bit/s: `4096 * 60 = 245_760` bits
/// per step exactly.
const GEN_RATE_BPS: f64 = 4096.0;

/// Modest generated whole bits per step.
const GEN_BITS_STEP: u64 = 245_760;

/// Saturating generation rate, bit/s: `4e6 * 60 = 240_000_000` bits per
/// step — every edge capacity below is the binding constraint.
const SATURATE_RATE_BPS: f64 = 4.0e6;

/// Saturating generated whole bits per step.
const SATURATE_BITS_STEP: u64 = 240_000_000;

/// Fabricated sun placement (order 1 au on the -x axis): every +x hover
/// sits inside the earth's cylindrical shadow (perpendicular distance
/// from the anti-sun axis well below the earth radius) — total eclipse,
/// solar input exactly 0.0 (the C7 closed-form idiom).
const SUN_ECLIPSE_POS_KM: [f64; 3] = [-1.496e8, 0.0, 0.0];

/// Transmit load, W: `225 * 60 / 3600 = 3.75` Wh per transmit step
/// (dyadic-exact with unit efficiencies).
const TX_LOAD_W: f64 = 225.0;

/// Battery capacity, Wh (dyadic; DoD 0.5 puts the floor at exactly
/// 32 Wh). In eclipse the gate holds for exactly 8 steps:
/// `64 - 3.75 k - 3.75 >= 32` iff `k <= 7`.
const BATTERY_CAPACITY_WH: f64 = 64.0;

/// Wh drained per transmitting step (`225 * 60 / 3600`, exact).
const WH_PER_TX_STEP: f64 = 3.75;

/// Transmit steps before the DoD floor gates the transmitter OFF.
const TX_STEPS: usize = 8;

/// Battery after the 8 transmit steps, Wh (`64 - 8 * 3.75`, exact) —
/// with zero solar and zero base load it never recovers.
const MIN_BATTERY_WH: f64 = 34.0;

/// Hover radius, km (about 1000 km above the equatorial station under
/// the identity rotation).
const R_HOVER_KM: f64 = 7378.137;

/// Equatorial hover phases, rad (all far above the station's 5 deg
/// mask, all inside the eclipse cylinder for the -x sun).
const THETA_A_RAD: f64 = 0.06;
const THETA_B_RAD: f64 = 0.01;

/// STATIC hover trajectory at equatorial phase `theta_rad`: constant
/// position, zero velocity, knots every 60 s over the span.
fn hover_trajectory(theta_rad: f64) -> Trajectory {
    let (s, c) = theta_rad.sin_cos();
    let times: Vec<f64> = (0..=100).map(|i| 60.0 * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for _ in &times {
        states.extend_from_slice(&[R_HOVER_KM * c, R_HOVER_KM * s, 0.0, 0.0, 0.0, 0.0]);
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

/// Equatorial ground station with BOTH a transmit ("gs-tx") and a
/// receive ("gs-rx") chain (uplink source and downlink sink).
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

/// Spacecraft with BOTH a transmit ("sc-tx") and a receive ("sc-rx")
/// chain.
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

/// Ground contact search (uplink or downlink) from the hover at
/// `theta_rad`. The hugely negative closure threshold makes the link
/// gate non-binding — the RAW windows are the full span.
fn ground_contact(theta_rad: f64, direction: LinkDirection) -> ContactRequest {
    let (transmitter, receiver) = match direction {
        LinkDirection::Downlink => ("sc-tx", "gs-rx"),
        LinkDirection::Uplink => ("gs-tx", "sc-rx"),
        LinkDirection::Crosslink => unreachable!("ground fixture has no crosslink"),
    };
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: hover_trajectory(theta_rad),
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

/// Occluder-free crosslink contact search between two hovers: always
/// visible, always closed — the RAW windows are the full span.
fn crosslink_contact(tx_theta_rad: f64, rx_theta_rad: f64) -> CrosslinkContactRequest {
    CrosslinkContactRequest {
        link: LinkSpec {
            tx: LinkEnd::SpacecraftAntenna {
                trajectory: hover_trajectory(tx_theta_rad),
                comms: spacecraft_subsystem(),
            },
            transmitter: "sc-tx".to_string(),
            rx: LinkEnd::SpacecraftAntenna {
                trajectory: hover_trajectory(rx_theta_rad),
                comms: spacecraft_subsystem(),
            },
            receiver: "sc-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: 4.4,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            modem: None,
        },
        occluders: Vec::new(),
        skimming_altitude_km: 0.0,
        closure_threshold_db: -1.0e6,
        time_span: SPAN,
        sample_step_s: STEP_S,
        central_mu_km3_s2: 0.0,
        access_config: AccessConfig::default(),
    }
}

fn finite_buffer(capacity_bits: u64) -> BufferSpec {
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), 0)
        .expect("finite buffer spec should build")
}

fn infinite_buffer() -> BufferSpec {
    BufferSpec::new(BufferCapacity::Infinite, 0).expect("infinite buffer spec should build")
}

fn node(
    id: &str,
    kind: NodeKind,
    buffers: Vec<(&str, BufferSpec)>,
    power: Option<PowerSubsystem>,
) -> NetworkNodeRequest {
    NetworkNodeRequest {
        id: id.to_string(),
        kind,
        buffers: buffers
            .into_iter()
            .map(|(destination, spec)| (destination.to_string(), spec))
            .collect(),
        power,
    }
}

fn edge(
    from: &str,
    to: &str,
    contact: NetworkEdgeContactRequest,
    schedule: Option<Vec<(f64, f64)>>,
    duplex: Duplex,
    priority: f64,
) -> NetworkEdgeRequest {
    NetworkEdgeRequest {
        from: from.to_string(),
        to: to.to_string(),
        contact,
        schedule,
        duplex,
        priority,
    }
}

fn demand(origin: &str, destination: &str, rate_bps: f64) -> NetworkDemandRequest {
    NetworkDemandRequest {
        origin: origin.to_string(),
        destination: destination.to_string(),
        generation: DataGenerationProfile::ConstantRate { rate_bps },
    }
}

fn receiver(node: &str, antenna_count: usize) -> NetworkReceiverRequest {
    NetworkReceiverRequest {
        node: node.to_string(),
        antenna_count,
        setup_s: 0.0,
        teardown_s: 0.0,
    }
}

/// Sun-tracking power subsystem with the dyadic battery (64 Wh, DoD
/// 0.5, unit efficiencies), zero base load, and the 225 W "sc-tx"
/// transmit load — 3.75 Wh per transmit step, exact.
fn power_subsystem() -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.25, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        BatterySpec::new(BATTERY_CAPACITY_WH, 0.5, 1.0, 1.0).expect("battery should build"),
        LoadSpec::new(0.0, vec![("sc-tx".to_string(), TX_LOAD_W)]).expect("loads should build"),
    )
    .expect("power subsystem should build")
}

fn simulate(request: CommsNetworkDataFlowRequest) -> CommsNetworkDataFlowResponse {
    let spice = SunHoverSpice {
        sun_pos_km: SUN_ECLIPSE_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let validated = request.validate().expect("request should validate");
    CommsNetworkDataFlowService::simulate(validated, ctx).expect("simulate should succeed")
}

// ---------------------------------------------------------------------------
// Assertion helpers
// ---------------------------------------------------------------------------

/// The EXACT network conservation identity (u64 `==`, no tolerance;
/// every fixture starts with zero initial fills) plus the shared-grid
/// scalars and the frozen final-sample rule.
fn assert_exact_conservation(response: &CommsNetworkDataFlowResponse, label: &str) {
    let summary = &response.summary;
    assert_eq!(
        summary.generated_bits,
        summary.delivered_bits + summary.in_transit_end_bits + summary.dropped_bits,
        "{label}: generated == delivered + in_transit_end + dropped must hold EXACTLY"
    );
    assert_eq!(summary.sample_count, N_SAMPLES, "{label}: sample_count");
    assert_eq!(response.times_s.len(), N_SAMPLES, "{label}: times length");
    // Grid time is start + i * dt as the PRODUCT (start = 0 here).
    for (i, &t) in response.times_s.iter().enumerate() {
        assert_eq!(t, i as f64 * STEP_S, "{label}: times_s[{i}]");
    }
    // The frozen final-sample rule: no step follows the last sample.
    for (e, edge) in response.edges.iter().enumerate() {
        assert_eq!(
            edge.transferred_bits_step[N_SAMPLES - 1],
            0,
            "{label}: edge {e} final-sample transfer"
        );
    }
}

/// Whether `t` lies inside any window, BOTH endpoints inclusive (the
/// FROZEN closure-gate rule).
fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
    windows
        .iter()
        .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
}

// ---------------------------------------------------------------------------
// Oracle 1: FDD independent up/down conservation end-to-end
// ---------------------------------------------------------------------------

/// The 2-node bidirectional net (downlink sc-to-gs + uplink gs-to-sc)
/// with per-direction demands.
fn fdd_request() -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat",
                NodeKind::Spacecraft,
                vec![
                    ("gs", finite_buffer(1 << 45)),
                    ("sat", finite_buffer(1 << 45)),
                ],
                None,
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer()), ("sat", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![
            edge(
                "sat",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                None,
                Duplex::Fdd,
                0.0,
            ),
            edge(
                "gs",
                "sat",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Uplink,
                )),
                None,
                Duplex::Fdd,
                0.0,
            ),
        ],
        demands: vec![
            demand("sat", "gs", GEN_RATE_BPS),
            demand("gs", "sat", 2048.0),
        ],
        policy: RoutingPolicyKind::Greedy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: None,
    }
}

#[test]
fn fdd_moves_both_directions_independently_with_exact_conservation() {
    /// Uplink generated whole bits per step: `2048 * 60`.
    const UP_BITS_STEP: u64 = 122_880;

    let response = simulate(fdd_request());
    assert_exact_conservation(&response, "fdd");

    // FDD: BOTH directions move their full per-step generation during
    // every step (each direction gets the FULL step time — neither
    // throttles the other; capacity 60M bits/step is non-binding).
    let down = &response.edges[0];
    let up = &response.edges[1];
    assert_eq!(down.duplex, Duplex::Fdd, "fdd: downlink duplex echo");
    assert_eq!(up.duplex, Duplex::Fdd, "fdd: uplink duplex echo");
    assert_eq!(down.direction, LinkDirection::Downlink);
    assert_eq!(up.direction, LinkDirection::Uplink);
    for i in 0..N_SAMPLES - 1 {
        assert_eq!(
            down.transferred_bits_step[i], GEN_BITS_STEP,
            "fdd: downlink transfer at step {i}"
        );
        assert_eq!(
            up.transferred_bits_step[i], UP_BITS_STEP,
            "fdd: uplink transfer at step {i}"
        );
    }

    // Per-direction conservation in closed form: everything generated
    // during steps 0..=99 is delivered the SAME step (direct edge,
    // origin pass-through, latency exactly 1 step) — nothing in
    // transit, nothing dropped.
    assert_eq!(
        response.summary.generated_bits,
        100 * (GEN_BITS_STEP + UP_BITS_STEP),
        "fdd: generated"
    );
    assert_eq!(
        response.summary.delivered_bits,
        100 * (GEN_BITS_STEP + UP_BITS_STEP),
        "fdd: delivered"
    );
    assert_eq!(response.summary.in_transit_end_bits, 0, "fdd: in transit");
    assert_eq!(response.summary.dropped_bits, 0, "fdd: dropped");

    // Per-destination latency rows (BTree order: "gs" < "sat").
    assert_eq!(response.latency.len(), 2, "fdd: two destinations");
    let gs_row = &response.latency[0];
    let sat_row = &response.latency[1];
    assert_eq!(gs_row.destination.as_str(), "gs");
    assert_eq!(gs_row.delivered_bits, 100 * GEN_BITS_STEP);
    assert_eq!(gs_row.min_latency_steps, Some(1));
    assert_eq!(gs_row.max_latency_steps, Some(1));
    assert_eq!(sat_row.destination.as_str(), "sat");
    assert_eq!(sat_row.delivered_bits, 100 * UP_BITS_STEP);
    assert_eq!(sat_row.min_latency_steps, Some(1));
    assert_eq!(sat_row.max_latency_steps, Some(1));

    // N4 neutral surfaces: no power block, no contention block.
    assert!(response.power.is_empty(), "fdd: no power reports");
    assert!(response.schedule.is_none(), "fdd: no schedule report");
}

// ---------------------------------------------------------------------------
// Oracle 2: TDD half-duplex time-share conservation
// ---------------------------------------------------------------------------

/// The FDD net switched to a HalfDuplex 0.75/0.25 pair with SATURATING
/// demands both ways, the uplink manually scheduled over samples
/// 0..=49 only (t in [0, 2970]) — so steps 0..=49 are BOTH-closed
/// (time-shared) and steps 50..=99 are downlink-only (full step).
fn tdd_request() -> CommsNetworkDataFlowRequest {
    let mut request = fdd_request();
    request.edges[0].duplex = Duplex::HalfDuplex {
        downlink_share: 0.75,
    };
    request.edges[1].duplex = Duplex::HalfDuplex {
        downlink_share: 0.25,
    };
    request.edges[1].schedule = Some(vec![(0.0, 2970.0)]);
    request.demands = vec![
        demand("sat", "gs", SATURATE_RATE_BPS),
        demand("gs", "sat", SATURATE_RATE_BPS),
    ];
    request
}

#[test]
fn tdd_half_duplex_time_share_conserves_exactly() {
    /// Downlink share 0.75 of the shared step: `1e6 * 45 s`.
    const DOWN_SHARE_BITS: u64 = 45_000_000;
    /// Uplink share 0.25 of the shared step: `1e6 * 15 s`.
    const UP_SHARE_BITS: u64 = 15_000_000;

    let response = simulate(tdd_request());
    assert_exact_conservation(&response, "tdd");

    let down = &response.edges[0];
    let up = &response.edges[1];
    assert_eq!(
        down.duplex,
        Duplex::HalfDuplex {
            downlink_share: 0.75
        },
        "tdd: downlink duplex echo"
    );

    // Steps 0..=49 (BOTH directions closed): the declaring edge's own
    // share of the step, exactly floor(rate * share * step) bits.
    // Steps 50..=99 (uplink schedule-gated OFF): the downlink gets the
    // FULL step; the uplink moves nothing.
    for i in 0..N_SAMPLES - 1 {
        let (expected_down, expected_up) = if i <= 49 {
            (DOWN_SHARE_BITS, UP_SHARE_BITS)
        } else {
            (FULL_STEP_BITS, 0)
        };
        assert_eq!(
            down.transferred_bits_step[i], expected_down,
            "tdd: downlink transfer at step {i}"
        );
        assert_eq!(
            up.transferred_bits_step[i], expected_up,
            "tdd: uplink transfer at step {i}"
        );
    }

    // Closed-form totals (saturating generation: capacity binds).
    let delivered_gs = 50 * DOWN_SHARE_BITS + 50 * FULL_STEP_BITS; // 5.25e9
    let delivered_sat = 50 * UP_SHARE_BITS; // 7.5e8
    assert_eq!(
        response.summary.generated_bits,
        2 * 100 * SATURATE_BITS_STEP,
        "tdd: generated"
    );
    assert_eq!(
        response.summary.delivered_bits,
        delivered_gs + delivered_sat,
        "tdd: delivered == the time-share closed form"
    );
    assert_eq!(response.summary.dropped_bits, 0, "tdd: no drops");
    assert_eq!(
        response.summary.in_transit_end_bits,
        2 * 100 * SATURATE_BITS_STEP - delivered_gs - delivered_sat,
        "tdd: backlog waits at the origins"
    );

    // Per-destination delivered volumes.
    assert_eq!(response.latency[0].destination.as_str(), "gs");
    assert_eq!(response.latency[0].delivered_bits, delivered_gs);
    assert_eq!(response.latency[1].destination.as_str(), "sat");
    assert_eq!(response.latency[1].delivered_bits, delivered_sat);
}

#[test]
fn half_duplex_without_reverse_edge_rejects_at_topology_build() {
    // The FROZEN reverse-pair rule surfaces through the public API: a
    // HalfDuplex downlink with NO reverse edge is a loud
    // validate_duplexes rejection at simulate time.
    let mut request = fdd_request();
    request.edges[0].duplex = Duplex::HalfDuplex {
        downlink_share: 0.5,
    };
    request.edges.remove(1);
    request.demands = vec![demand("sat", "gs", GEN_RATE_BPS)];

    let spice = SunHoverSpice {
        sun_pos_km: SUN_ECLIPSE_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let validated = request.validate().expect("request should validate");
    let err = CommsNetworkDataFlowService::simulate(validated, ctx)
        .expect_err("an unpaired HalfDuplex edge should be rejected")
        .to_string();
    for needle in ["edges[0]", "HalfDuplex", "no reverse edge"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

// ---------------------------------------------------------------------------
// Oracle 3: power-gated vs ungated delivered delta (closed form)
// ---------------------------------------------------------------------------

/// The saturated 2-node downlink net; `powered` attaches the dyadic C7
/// subsystem to the spacecraft.
fn power_request(powered: bool) -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 45))],
                powered.then(power_subsystem),
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![edge(
            "sat",
            "gs",
            NetworkEdgeContactRequest::Ground(ground_contact(THETA_B_RAD, LinkDirection::Downlink)),
            None,
            Duplex::Fdd,
            0.0,
        )],
        demands: vec![demand("sat", "gs", SATURATE_RATE_BPS)],
        policy: RoutingPolicyKind::Greedy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: None,
    }
}

#[test]
fn network_service_rejects_invalid_solar_geometry_before_power_march() {
    let spice = SunHoverSpice {
        sun_pos_km: [f64::NAN, 0.0, 0.0],
    };
    let bodies = BodyRegistry::default_solar_system();
    let context = Context::new(&spice, &bodies);
    let request = power_request(true)
        .validate()
        .expect("the request is structurally valid");

    let error = CommsNetworkDataFlowService::simulate(request, context)
        .expect_err("non-finite solar geometry must abort the network service")
        .to_string();
    for needle in [
        "powered node 'sat' solar-input sample 0",
        "sun_pos_i_km must be finite",
        "validation",
    ] {
        assert!(
            error.contains(needle),
            "error '{error}' should contain '{needle}'"
        );
    }
}

#[test]
fn power_gated_vs_ungated_delivered_delta_matches_closed_form() {
    let gated = simulate(power_request(true));
    let ungated = simulate(power_request(false));
    assert_exact_conservation(&gated, "power-gated");
    assert_exact_conservation(&ungated, "power-ungated");

    // Ungated: the saturating demand drains capacity every step.
    assert_eq!(
        ungated.summary.delivered_bits,
        100 * FULL_STEP_BITS,
        "ungated delivered"
    );
    assert!(ungated.power.is_empty(), "ungated: no power reports");

    // Gated: in total eclipse (solar exactly 0.0) the dyadic battery
    // funds exactly TX_STEPS transmit steps, then the DoD floor gates
    // the transmitter OFF forever — the delta is the remaining steps'
    // full capacity, exactly.
    assert_eq!(
        gated.summary.delivered_bits,
        TX_STEPS as u64 * FULL_STEP_BITS,
        "gated delivered == 8 transmit steps"
    );
    assert_eq!(
        ungated.summary.delivered_bits - gated.summary.delivered_bits,
        (100 - TX_STEPS as u64) * FULL_STEP_BITS,
        "power-gated delta == the suppressed steps' capacity"
    );

    // The per-step picture: full-capacity transfers during steps
    // 0..=7, zero after (the gate live-clamps whole steps — no partial
    // transfer, no new rounding point).
    let down = &gated.edges[0];
    for i in 0..N_SAMPLES - 1 {
        let expected = if i < TX_STEPS { FULL_STEP_BITS } else { 0 };
        assert_eq!(
            down.transferred_bits_step[i], expected,
            "gated downlink transfer at step {i}"
        );
    }

    // The power report (dyadic-exact battery telemetry, state at
    // sample: battery_wh[k] = 64 - 3.75 k while transmitting).
    assert_eq!(gated.power.len(), 1, "one powered node");
    let report = &gated.power[0];
    assert_eq!(report.node.as_str(), "sat");
    assert_eq!(report.battery_wh.len(), N_SAMPLES);
    assert_eq!(report.battery_wh[0], BATTERY_CAPACITY_WH, "starts FULL");
    for k in 0..=TX_STEPS {
        assert_eq!(
            report.battery_wh[k],
            BATTERY_CAPACITY_WH - WH_PER_TX_STEP * k as f64,
            "battery at sample {k}"
        );
    }
    for k in TX_STEPS..N_SAMPLES {
        assert_eq!(
            report.battery_wh[k], MIN_BATTERY_WH,
            "battery holds at the post-gate level from sample {k}"
        );
    }
    assert_eq!(report.min_battery_wh, MIN_BATTERY_WH, "min battery");
    for k in 0..N_SAMPLES {
        let expected_load = if k < TX_STEPS { TX_LOAD_W } else { 0.0 };
        assert_eq!(
            report.total_load_w[k], expected_load,
            "total load at step {k}"
        );
        let expected_suppressed = (TX_STEPS..N_SAMPLES - 1).contains(&k);
        assert_eq!(
            report.transmit_suppressed[k], expected_suppressed,
            "suppression flag at step {k}"
        );
    }
    assert_eq!(
        report.transmit_suppressed_steps,
        100 - TX_STEPS,
        "suppressed-step count"
    );
}

// ---------------------------------------------------------------------------
// Oracle 3': rule (i1') — the DOCUMENTED electrical-tier P7 deferral
// rejects LOUDLY at the network request boundary (never silently
// ignored), and the P7 per-node initial-SoC upgrade lowers a
// configured start state into the march
// ---------------------------------------------------------------------------

fn expect_validation_error(request: CommsNetworkDataFlowRequest, needles: &[&str]) {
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

/// Rule (i1'): a per-node Electrical-tier subsystem rejects loudly as
/// a DOCUMENTED P7 deferral — the network march runs the bit-frozen
/// EnergyBalance tier only (electrical-tier network power is deferred,
/// a planner decision, not a pending upgrade), and running the
/// energy-balance math would silently discard the node's configured
/// `ElectricalPowerSpec`; the message still tells the caller to select
/// `EnergyBalance` explicitly via `with_fidelity`.
#[test]
fn node_electrical_tier_rejected_documented_deferral() {
    let mut request = power_request(true);
    request.nodes[0].power = Some(
        power_subsystem()
            .with_electrical(electrical_fixture())
            .expect("electrical subsystem should build"),
    );
    expect_validation_error(
        request,
        &[
            "nodes[0].power",
            "PowerModelFidelity::Electrical",
            "EnergyBalance",
            "documented P7 deferral",
            "with_fidelity",
            "node 'sat'",
        ],
    );
}

/// The P7 per-node initial-SoC upgrade: a per-node `initial_soc` of
/// 0.75 is ACCEPTED (0.75 sits above the DoD-0.5 battery's soc_floor
/// of 0.5) and lowers to the march start state — the node's battery
/// series starts bit-exactly at the mission single home
/// `PowerSubsystem::initial_battery_wh()` (`0.75 * 64 = 48` Wh,
/// dyadic-exact; `to_bits` tolerance 0). A default-SoC (exactly 1.0)
/// run stays bit-identical to the frozen pre-P7 start-FULL behavior
/// across the battery, load, and suppression channels (the pinned
/// dyadic closed form of the oracle-3 golden).
#[test]
fn node_initial_soc_lowers_to_march_start_state() {
    // The 0.75 run: accepted, march starts at initial_battery_wh().
    let subsystem = power_subsystem()
        .with_initial_soc(0.75)
        .expect("initial_soc 0.75 should validate against the DoD-0.5 battery");
    let start_wh = subsystem.initial_battery_wh();
    assert_eq!(start_wh.to_bits(), 48.0_f64.to_bits(), "0.75 * 64, exact");
    let mut request = power_request(true);
    request.nodes[0].power = Some(subsystem);
    let partial = simulate(request);
    assert_exact_conservation(&partial, "initial-soc-0.75");
    assert_eq!(partial.power.len(), 1, "one powered node");
    assert_eq!(
        partial.power[0].battery_wh[0].to_bits(),
        start_wh.to_bits(),
        "battery series sample 0 == PowerSubsystem::initial_battery_wh(), bit-exact"
    );

    // The default-SoC (exactly 1.0) run: bit-identical to the frozen
    // pre-P7 start-FULL behavior on every power channel (the dyadic
    // closed form: 64 - 3.75 k while transmitting, parked at 34 after
    // the 8 funded transmit steps).
    let full = simulate(power_request(true));
    let report = &full.power[0];
    assert_eq!(report.battery_wh.len(), N_SAMPLES);
    for k in 0..N_SAMPLES {
        let expected_wh = if k <= TX_STEPS {
            BATTERY_CAPACITY_WH - WH_PER_TX_STEP * k as f64
        } else {
            MIN_BATTERY_WH
        };
        assert_eq!(
            report.battery_wh[k].to_bits(),
            expected_wh.to_bits(),
            "default-SoC battery at sample {k} must stay the frozen pre-P7 value"
        );
        let expected_load = if k < TX_STEPS { TX_LOAD_W } else { 0.0 };
        assert_eq!(
            report.total_load_w[k].to_bits(),
            expected_load.to_bits(),
            "default-SoC load at step {k} must stay the frozen pre-P7 value"
        );
        let expected_suppressed = (TX_STEPS..N_SAMPLES - 1).contains(&k);
        assert_eq!(
            report.transmit_suppressed[k], expected_suppressed,
            "default-SoC suppression at step {k} must stay the frozen pre-P7 value"
        );
    }
}

/// The documented downgrade stays legal at the network boundary: an
/// `EnergyBalance`-tier node subsystem CARRYING an electrical block
/// (explicit `with_fidelity` downgrade) validates — the tier, not the
/// mere presence of the block, drives rule (i1').
#[test]
fn node_energy_balance_downgrade_with_carried_electrical_validates() {
    let mut request = power_request(true);
    request.nodes[0].power = Some(
        power_subsystem()
            .with_electrical(electrical_fixture())
            .expect("electrical subsystem should build")
            .with_fidelity(PowerModelFidelity::EnergyBalance)
            .expect("downgrade should validate"),
    );
    request
        .validate()
        .expect("EnergyBalance-tier node with a carried electrical block must validate");
}

// ---------------------------------------------------------------------------
// Oracle 4: Tx-to-Rx contention no-overlap (ISL Rx antenna bottleneck)
// ---------------------------------------------------------------------------

/// The 3-node contention net: sat-a's ISL (priority 2.0) and gs's
/// uplink (priority 1.0) both target sat-b, which owns ONE antenna —
/// the frozen greedy pass grants the ISL the whole span and rejects
/// the uplink `no_free_antenna`. The downlink contends alone at gs.
fn contention_request() -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat-a",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 45))],
                None,
            ),
            node(
                "sat-b",
                NodeKind::Spacecraft,
                vec![
                    ("gs", finite_buffer(1 << 45)),
                    ("sat-b", finite_buffer(1 << 45)),
                ],
                None,
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer()), ("sat-b", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                NetworkEdgeContactRequest::Crosslink(crosslink_contact(THETA_A_RAD, THETA_B_RAD)),
                None,
                Duplex::Fdd,
                2.0,
            ),
            edge(
                "gs",
                "sat-b",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Uplink,
                )),
                None,
                Duplex::Fdd,
                1.0,
            ),
            edge(
                "sat-b",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                None,
                Duplex::Fdd,
                1.5,
            ),
        ],
        demands: vec![
            demand("sat-a", "gs", GEN_RATE_BPS),
            demand("gs", "sat-b", GEN_RATE_BPS),
        ],
        policy: RoutingPolicyKind::Greedy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: Some(NetworkContentionRequest {
            receivers: vec![receiver("sat-b", 1), receiver("gs", 1)],
            min_contact_s: None,
        }),
    }
}

#[test]
fn contention_isl_antenna_bottleneck_rejects_lower_priority_and_never_overlaps() {
    let response = simulate(contention_request());
    assert_exact_conservation(&response, "contention");

    // The schedule report: the ISL (priority 2.0) and the downlink
    // (priority 1.5, alone at gs) are placed in the frozen processing
    // order; the uplink (priority 1.0) is rejected no_free_antenna at
    // sat-b's single antenna.
    let schedule = response
        .schedule
        .as_ref()
        .expect("contention run should carry a schedule report");
    assert_eq!(schedule.strategy_id, "greedy-txrx-v1", "strategy id");
    assert_eq!(schedule.contacts.len(), 2, "two placed contacts");
    let isl_contact = &schedule.contacts[0];
    assert_eq!(isl_contact.tx_id, "sat-a");
    assert_eq!(isl_contact.rx_id, "sat-b");
    assert_eq!(isl_contact.antenna_index, 0);
    assert_eq!(isl_contact.priority, 2.0);
    assert!(!isl_contact.trimmed);
    let down_contact = &schedule.contacts[1];
    assert_eq!(down_contact.tx_id, "sat-b");
    assert_eq!(down_contact.rx_id, "gs");
    assert_eq!(down_contact.antenna_index, 0);
    assert_eq!(down_contact.priority, 1.5);
    assert_eq!(schedule.rejected.len(), 1, "one rejected opportunity");
    let rejected = &schedule.rejected[0];
    assert_eq!(rejected.opportunity.tx_id, "gs");
    assert_eq!(rejected.opportunity.rx_id, "sat-b");
    assert_eq!(rejected.reason, TxRxRejectionReason::NoFreeAntenna);
    assert_eq!(rejected.reason.as_str(), "no_free_antenna");

    // The frozen no-overlap invariant, asserted pairwise on the placed
    // contacts: no two contacts at ONE Rx node overlap strictly, and
    // no two contacts of ONE Tx node overlap strictly.
    for (i, a) in schedule.contacts.iter().enumerate() {
        for b in schedule.contacts.iter().skip(i + 1) {
            if a.rx_id == b.rx_id || a.tx_id == b.tx_id {
                let overlap = a.start_et_s < b.end_et_s && b.start_et_s < a.end_et_s;
                assert!(
                    !overlap,
                    "contacts ({}, {}) and ({}, {}) must not overlap",
                    a.tx_id, a.rx_id, b.tx_id, b.rx_id
                );
            }
        }
    }

    // The losing edge never opens: the composed gate (RAW intersected
    // with zero scheduled intervals) is empty, its closure gate is
    // false everywhere, and it moves nothing — while the winner moves
    // bits (step-level Rx exclusivity at sat-b).
    let isl = &response.edges[0];
    let uplink = &response.edges[1];
    assert!(
        uplink.closed.iter().all(|&closed| !closed),
        "rejected uplink edge is never drain-eligible"
    );
    assert!(
        uplink.transferred_bits_step.iter().all(|&bits| bits == 0),
        "rejected uplink edge moves nothing"
    );
    for i in 0..N_SAMPLES {
        assert!(
            !(uplink.transferred_bits_step[i] > 0 && isl.transferred_bits_step[i] > 0),
            "sat-b Rx exclusivity violated at step {i}"
        );
    }
    // Report windows stay RAW: the rejected edge still reports its
    // RF-feasible passes (the gate surfaces only through `closed`).
    assert_eq!(uplink.pass_count, uplink.windows.len());
    assert!(!uplink.windows.is_empty(), "RAW windows survive rejection");
    for &t in &response.times_s {
        assert!(
            in_any_window(&uplink.windows, t),
            "RAW uplink window should cover t = {t}"
        );
    }

    // Closed-form totals: the relay demand delivers cohorts 0..=98
    // (cohort 99 lands at sat-b on the final sample and stays in
    // transit); the uplink demand delivers nothing and waits at gs.
    assert_eq!(
        response.summary.generated_bits,
        2 * 100 * GEN_BITS_STEP,
        "contention: generated"
    );
    assert_eq!(
        response.summary.delivered_bits,
        99 * GEN_BITS_STEP,
        "contention: delivered == the relay path's 99 cohorts"
    );
    assert_eq!(response.summary.dropped_bits, 0, "contention: no drops");
    assert_eq!(response.latency.len(), 2);
    let gs_row = &response.latency[0];
    assert_eq!(gs_row.destination.as_str(), "gs");
    assert_eq!(gs_row.delivered_bits, 99 * GEN_BITS_STEP);
    assert_eq!(gs_row.min_latency_steps, Some(2), "two-hop relay latency");
    assert_eq!(gs_row.max_latency_steps, Some(2));
    let sat_b_row = &response.latency[1];
    assert_eq!(sat_b_row.destination.as_str(), "sat-b");
    assert_eq!(sat_b_row.delivered_bits, 0, "uplink demand starved");
    assert_eq!(sat_b_row.min_latency_steps, None);
}

// ---------------------------------------------------------------------------
// Oracle 4b: PARALLEL same-endpoint edges under contention (review fix)
// ---------------------------------------------------------------------------

/// Two PARALLEL FDD downlink edges sat -> gs (identical RF windows,
/// priorities 2.0 / 1.0) contending for gs's SINGLE antenna: the
/// greedy pass places the priority-2.0 sibling and rejects the other.
fn parallel_edge_contention_request() -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 45))],
                None,
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![
            edge(
                "sat",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                None,
                Duplex::Fdd,
                2.0,
            ),
            edge(
                "sat",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                None,
                Duplex::Fdd,
                1.0,
            ),
        ],
        demands: vec![demand("sat", "gs", GEN_RATE_BPS)],
        policy: RoutingPolicyKind::Greedy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: Some(NetworkContentionRequest {
            receivers: vec![receiver("gs", 1)],
            min_contact_s: None,
        }),
    }
}

/// REVIEW-FIX ORACLE: contacts are attributed to their originating
/// EDGE (`source_index`), never to the bare `(tx, rx)` endpoint pair —
/// a rejected parallel sibling must NOT open under the winner's placed
/// contact (one scheduled antenna slot must carry ONE contact, one Tx
/// chain must transmit on ONE edge; endpoint-pair keying would open
/// both edges and double the delivered volume against the schedule's
/// authorization).
#[test]
fn contention_parallel_same_endpoint_edges_never_alias() {
    let response = simulate(parallel_edge_contention_request());
    assert_exact_conservation(&response, "parallel contention");

    // One placed contact (the priority-2.0 sibling), one rejection —
    // both siblings share (sat, gs), only edge identity tells them
    // apart.
    let schedule = response
        .schedule
        .as_ref()
        .expect("contention run should carry a schedule report");
    assert_eq!(schedule.contacts.len(), 1, "one placed contact");
    let contact = &schedule.contacts[0];
    assert_eq!(contact.tx_id, "sat");
    assert_eq!(contact.rx_id, "gs");
    assert_eq!(contact.priority, 2.0, "the priority-2.0 sibling wins");
    assert_eq!(schedule.rejected.len(), 1, "the sibling is rejected");
    let rejected = &schedule.rejected[0];
    assert_eq!(rejected.opportunity.priority, 1.0);
    assert_eq!(rejected.reason, TxRxRejectionReason::NoFreeAntenna);

    // The REJECTED sibling never opens — same endpoints as the winner,
    // still an empty composed gate — and moves nothing, while the
    // winner carries the full flow. No step ever moves bits on both
    // parallel chains (the marched Tx-exclusivity oracle).
    let winner = &response.edges[0];
    let loser = &response.edges[1];
    assert!(
        loser.closed.iter().all(|&closed| !closed),
        "rejected parallel edge is never drain-eligible"
    );
    assert!(
        loser.transferred_bits_step.iter().all(|&bits| bits == 0),
        "rejected parallel edge moves nothing"
    );
    assert!(
        winner.transferred_bits_step.iter().any(|&bits| bits > 0),
        "the placed sibling carries the flow"
    );
    for i in 0..N_SAMPLES {
        assert!(
            !(winner.transferred_bits_step[i] > 0 && loser.transferred_bits_step[i] > 0),
            "parallel siblings both moved bits at step {i}"
        );
    }

    // Nothing double-counted: everything delivered rode the ONE placed
    // chain.
    let winner_bits: u64 = winner.transferred_bits_step.iter().sum();
    assert_eq!(
        response.summary.delivered_bits, winner_bits,
        "delivered == the single scheduled chain's marched volume"
    );
    assert_eq!(response.summary.dropped_bits, 0, "no drops");
}

/// REVIEW-FIX ORACLE: contention opportunities are derived from the
/// COMPOSED gate windows (manual C8 schedule ∩ RAW), not the RAW
/// windows — an edge with an operator blackout (`schedule:
/// Some(vec![])`, the explicit never-open manual gate) submits NO
/// opportunities, so it cannot book the antenna over time it can never
/// use and starve a feasible competitor. Reusing the Oracle 4 net with
/// the priority-2.0 ISL blacked out: the priority-1.0 uplink now wins
/// sat-b's single antenna and actually delivers.
#[test]
fn contention_blacked_out_edge_books_no_antenna_time() {
    let mut request = contention_request();
    // Manual never-open gate on the ISL (rule d3: an empty schedule is
    // explicitly valid — the edge never opens).
    request.edges[0].schedule = Some(Vec::new());
    let response = simulate(request);
    assert_exact_conservation(&response, "blackout contention");

    let schedule = response
        .schedule
        .as_ref()
        .expect("contention run should carry a schedule report");
    // The blacked-out ISL submitted NO opportunities: the uplink
    // (priority 1.0) and the downlink (priority 1.5) both place; no
    // rejections anywhere.
    assert_eq!(schedule.contacts.len(), 2, "uplink and downlink place");
    assert!(
        schedule
            .contacts
            .iter()
            .any(|contact| contact.tx_id == "gs" && contact.rx_id == "sat-b"),
        "the uplink wins the freed antenna"
    );
    assert!(
        schedule.rejected.is_empty(),
        "nothing contends against a blacked-out edge"
    );

    // The blacked-out ISL never opens and moves nothing; the uplink
    // demand actually delivers into sat-b's self-store.
    let isl = &response.edges[0];
    assert!(isl.closed.iter().all(|&closed| !closed), "ISL gate shut");
    assert!(
        isl.transferred_bits_step.iter().all(|&bits| bits == 0),
        "blacked-out ISL moves nothing"
    );
    let sat_b_row = response
        .latency
        .iter()
        .find(|row| row.destination.as_str() == "sat-b")
        .expect("sat-b latency row");
    assert!(
        sat_b_row.delivered_bits > 0,
        "the uplink demand delivers once the blackout stops squatting \
         on the antenna"
    );
}

// ---------------------------------------------------------------------------
// Oracle 5: contention + duplex + power COMPOSED golden
// ---------------------------------------------------------------------------

/// The composed N4 scenario: a HalfDuplex 0.5/0.5 ISL pair between
/// sat-a (POWERED, in eclipse) and sat-b, an Fdd downlink sat-b-to-gs,
/// contention receivers at sat-b (the ISL Rx) and gs (the downlink Rx),
/// and one saturating sat-a-to-gs demand. Every layer binds: the ISL
/// step capacity halves (30M bits), the battery funds exactly 8 ISL
/// transmit steps, and both surviving edges hold scheduled contacts.
fn composed_request() -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat-a",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 45))],
                Some(power_subsystem()),
            ),
            node(
                "sat-b",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 45))],
                None,
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                NetworkEdgeContactRequest::Crosslink(crosslink_contact(THETA_A_RAD, THETA_B_RAD)),
                None,
                Duplex::HalfDuplex {
                    downlink_share: 0.5,
                },
                2.0,
            ),
            edge(
                "sat-b",
                "sat-a",
                NetworkEdgeContactRequest::Crosslink(crosslink_contact(THETA_B_RAD, THETA_A_RAD)),
                None,
                Duplex::HalfDuplex {
                    downlink_share: 0.5,
                },
                1.0,
            ),
            edge(
                "sat-b",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                None,
                Duplex::Fdd,
                1.5,
            ),
        ],
        demands: vec![demand("sat-a", "gs", SATURATE_RATE_BPS)],
        policy: RoutingPolicyKind::Greedy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: Some(NetworkContentionRequest {
            receivers: vec![receiver("sat-b", 1), receiver("gs", 1)],
            min_contact_s: None,
        }),
    }
}

#[test]
fn composed_contention_duplex_power_golden() {
    /// HalfDuplex share 0.5 of the shared step: `1e6 * 30 s`.
    const ISL_SHARE_BITS: u64 = 30_000_000;
    /// Delivered volume: 8 powered ISL steps relayed onward.
    const DELIVERED_BITS: u64 = TX_STEPS as u64 * ISL_SHARE_BITS; // 240_000_000
    /// Generated volume: 100 saturating steps.
    const GENERATED_BITS: u64 = 100 * SATURATE_BITS_STEP; // 24_000_000_000
    /// Every delivered bit belongs to cohort 0 (240M bits, drained
    /// 30M per step): deliveries land during steps 1..=8 with
    /// latencies 2..=9, so the bit-step sum is `30M * (2 + .. + 9)`.
    const LATENCY_BIT_STEPS_SUM: u128 = 30_000_000 * 44; // 1_320_000_000

    let response = simulate(composed_request());
    assert_exact_conservation(&response, "composed");

    // --- Committed summary literals (the deterministic golden) -----
    assert_eq!(response.summary.generated_bits, GENERATED_BITS);
    assert_eq!(response.summary.delivered_bits, DELIVERED_BITS);
    assert_eq!(response.summary.dropped_bits, 0);
    assert_eq!(
        response.summary.in_transit_end_bits,
        GENERATED_BITS - DELIVERED_BITS
    );
    assert_eq!(response.summary.sample_count, N_SAMPLES);
    assert_eq!(response.summary.dropped_bits_by_destination.len(), 1);
    assert_eq!(
        response.summary.dropped_bits_by_destination[0].0.as_str(),
        "gs"
    );
    assert_eq!(response.summary.dropped_bits_by_destination[0].1, 0);

    // --- Per-edge series (closed form, every step) ------------------
    let isl = &response.edges[0];
    let isl_reverse = &response.edges[1];
    let down = &response.edges[2];
    assert_eq!(
        isl.duplex,
        Duplex::HalfDuplex {
            downlink_share: 0.5
        },
        "ISL duplex echo"
    );
    assert_eq!(down.duplex, Duplex::Fdd, "downlink duplex echo");
    for i in 0..N_SAMPLES {
        // The ISL moves its halved step capacity while the battery
        // funds it (steps 0..=7), nothing after.
        let expected_isl = if i < TX_STEPS { ISL_SHARE_BITS } else { 0 };
        assert_eq!(
            isl.transferred_bits_step[i], expected_isl,
            "ISL transfer at step {i}"
        );
        // The reverse ISL direction carries no traffic (greedy never
        // routes away from gs) but keeps the pair both-closed.
        assert_eq!(
            isl_reverse.transferred_bits_step[i], 0,
            "reverse ISL transfer at step {i}"
        );
        // The downlink relays each ISL step's arrival one step later.
        let expected_down = if (1..=TX_STEPS).contains(&i) {
            ISL_SHARE_BITS
        } else {
            0
        };
        assert_eq!(
            down.transferred_bits_step[i], expected_down,
            "downlink transfer at step {i}"
        );
    }

    // --- The schedule report (both survivors placed, none rejected) -
    let schedule = response
        .schedule
        .as_ref()
        .expect("composed run should carry a schedule report");
    assert_eq!(schedule.strategy_id, "greedy-txrx-v1");
    assert_eq!(schedule.contacts.len(), 2, "two placed contacts");
    assert_eq!(schedule.rejected.len(), 0, "no rejections");
    assert_eq!(schedule.contacts[0].tx_id, "sat-a");
    assert_eq!(schedule.contacts[0].rx_id, "sat-b");
    assert_eq!(schedule.contacts[0].start_et_s, SPAN.0);
    assert_eq!(schedule.contacts[0].end_et_s, SPAN.1);
    assert_eq!(schedule.contacts[0].priority, 2.0);
    assert_eq!(schedule.contacts[1].tx_id, "sat-b");
    assert_eq!(schedule.contacts[1].rx_id, "gs");
    assert_eq!(schedule.contacts[1].start_et_s, SPAN.0);
    assert_eq!(schedule.contacts[1].end_et_s, SPAN.1);
    // The modem-absent opportunity rates: every in-window sample rates
    // the FROZEN fallback (the raw information bit rate), exactly.
    assert_eq!(schedule.contacts[0].mean_rate_bps, BIT_RATE_BPS);
    assert_eq!(schedule.contacts[0].peak_rate_bps, BIT_RATE_BPS);

    // --- The power report (dyadic battery telemetry) ----------------
    assert_eq!(response.power.len(), 1, "one powered node");
    let report = &response.power[0];
    assert_eq!(report.node.as_str(), "sat-a");
    assert_eq!(report.min_battery_wh, MIN_BATTERY_WH);
    assert_eq!(report.transmit_suppressed_steps, 100 - TX_STEPS);
    assert_eq!(report.battery_wh[0], BATTERY_CAPACITY_WH);
    for k in 0..=TX_STEPS {
        assert_eq!(
            report.battery_wh[k],
            BATTERY_CAPACITY_WH - WH_PER_TX_STEP * k as f64,
            "battery at sample {k}"
        );
    }
    for k in 0..N_SAMPLES {
        let expected_load = if k < TX_STEPS { TX_LOAD_W } else { 0.0 };
        assert_eq!(
            report.total_load_w[k], expected_load,
            "total load at step {k}"
        );
    }

    // --- The latency row (all deliveries drain cohort 0) ------------
    assert_eq!(response.latency.len(), 1);
    let row = &response.latency[0];
    assert_eq!(row.destination.as_str(), "gs");
    assert_eq!(row.delivered_bits, DELIVERED_BITS);
    assert_eq!(row.min_latency_steps, Some(2));
    assert_eq!(row.max_latency_steps, Some(9));
    assert_eq!(row.latency_bit_steps_sum, LATENCY_BIT_STEPS_SUM);
}

// ---------------------------------------------------------------------------
// Oracle 6: bit-identical replay
// ---------------------------------------------------------------------------

#[test]
fn n4_responses_replay_bit_identically() {
    // The composed scenario exercises every N4 layer at once —
    // full-response equality covers every float channel bit-for-bit.
    let first = simulate(composed_request());
    let second = simulate(composed_request());
    assert_eq!(first, second, "composed replay must be bit-identical");

    let first = simulate(tdd_request());
    let second = simulate(tdd_request());
    assert_eq!(first, second, "TDD replay must be bit-identical");

    let first = simulate(power_request(true));
    let second = simulate(power_request(true));
    assert_eq!(first, second, "powered replay must be bit-identical");

    let first = simulate(contention_request());
    let second = simulate(contention_request());
    assert_eq!(first, second, "contention replay must be bit-identical");
}

// ---------------------------------------------------------------------------
// Oracle 7: N3 regression — all three policies with N4 fields at
// defaults
// ---------------------------------------------------------------------------

/// The N3 line oracle net verbatim (`sat-a -ISL-> sat-b -downlink->
/// gs`, ISL scheduled to samples 10..=19, downlink to 50..=59) with
/// every N4 field at its neutral default.
fn n3_line_request(policy: RoutingPolicyKind) -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            node(
                "sat-a",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 30))],
                None,
            ),
            node(
                "sat-b",
                NodeKind::Spacecraft,
                vec![("gs", finite_buffer(1 << 30))],
                None,
            ),
            node(
                "gs",
                NodeKind::GroundStation,
                vec![("gs", infinite_buffer())],
                None,
            ),
        ],
        edges: vec![
            edge(
                "sat-a",
                "sat-b",
                NetworkEdgeContactRequest::Crosslink(crosslink_contact(THETA_A_RAD, THETA_B_RAD)),
                Some(vec![(600.0, 1140.0)]),
                Duplex::Fdd,
                0.0,
            ),
            edge(
                "sat-b",
                "gs",
                NetworkEdgeContactRequest::Ground(ground_contact(
                    THETA_B_RAD,
                    LinkDirection::Downlink,
                )),
                Some(vec![(3000.0, 3540.0)]),
                Duplex::Fdd,
                0.0,
            ),
        ],
        demands: vec![demand("sat-a", "gs", GEN_RATE_BPS)],
        policy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: None,
    }
}

#[test]
fn n3_line_closed_forms_hold_under_all_policies_with_n4_defaults() {
    // The N3 closed forms (cohorts 0..=19 cross the scheduled ISL,
    // wait at sat-b, and land during downlink step 50).
    const LINE_GENERATED_BITS: u64 = 100 * GEN_BITS_STEP;
    const LINE_DELIVERED_BITS: u64 = 20 * GEN_BITS_STEP;

    for policy in [
        RoutingPolicyKind::Greedy,
        RoutingPolicyKind::MinCostMaxFlow,
        RoutingPolicyKind::ContactGraphRouting,
    ] {
        let label = format!("n3-regression/{policy:?}");
        let response = simulate(n3_line_request(policy));
        assert_exact_conservation(&response, &label);
        assert_eq!(
            response.summary.generated_bits, LINE_GENERATED_BITS,
            "{label}: generated"
        );
        assert_eq!(
            response.summary.delivered_bits, LINE_DELIVERED_BITS,
            "{label}: delivered"
        );
        assert_eq!(
            response.summary.in_transit_end_bits,
            LINE_GENERATED_BITS - LINE_DELIVERED_BITS,
            "{label}: in transit"
        );
        assert_eq!(response.summary.dropped_bits, 0, "{label}: dropped");

        // The N4 surfaces stay neutral at defaults: Fdd echo, empty
        // power reports, no schedule report.
        for (e, edge) in response.edges.iter().enumerate() {
            assert_eq!(edge.duplex, Duplex::Fdd, "{label}: edge {e} duplex echo");
        }
        assert!(response.power.is_empty(), "{label}: no power reports");
        assert!(response.schedule.is_none(), "{label}: no schedule report");
    }
}
