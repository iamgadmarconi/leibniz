//! N3 multi-hop comms-network data-flow public-API integration tests
//! — the milestone's CROSS-POLICY oracles.
//!
//! OWNER: P6-network-service-and-cross-policy-tests. This file compiles
//! as a separate crate: only `pub` items of native-core are reachable,
//! so it guards the re-export wiring of the N3 service layer
//! (`RoutingPolicyKind`, `NetworkEdgeContactRequest`,
//! `NetworkEdgeRequest`, `NetworkNodeRequest`, `NetworkDemandRequest`,
//! `CommsNetworkDataFlowRequest`, `CommsNetworkDataFlowResponse`,
//! `CommsNetworkDataFlowSummary`, `NetworkEdgeReport`,
//! `CommsNetworkDataFlowService` via `native_core::comms::network`)
//! and its composition with the landed C2/C5 contact engines, the C8
//! schedule gate, the P1 topology lowering, the P2 netflow march, and
//! all THREE P3-P5 routing policies.
//!
//! ORACLES (the P6 contract; every integer assertion is exact `==`):
//! 1. 3-node line `A -ISL-> B -downlink-> G` delivers A's data via B
//!    under ALL THREE policies with EXACT conservation
//!    (`generated == delivered + in_transit_end + dropped`, zero
//!    initial fills) and the closed-form generation-to-delivery
//!    latency (min/max/bit-step sum pinned by hand);
//! 2. max-flow delivered >= greedy delivered everywhere, STRICTLY
//!    greater on a diamond where greedy's tie-break parks the traffic
//!    behind a trickle downlink; max-flow == the hand-computed optimum
//!    on both nets;
//! 3. CGR delivers along the scheduled contact graph (bits sit at B
//!    sample-by-sample until the downlink contact opens) and == max-flow
//!    delivered on the feasible line;
//! 4. congestion/backpressure: a small B recorder pins the relay
//!    transfer EXACTLY at the free space (never one bit beyond), under
//!    all three policies;
//! 5. full-response bit-identical replay per policy (`==` on
//!    `CommsNetworkDataFlowResponse`).
//!
//! Fixtures: STATIC hover trajectories under an `IdentitySpice` stub
//! (identity rotations, so ECEF equals J2000 and a constant J2000
//! position hangs motionless over the equatorial station). Every edge
//! is then RF-feasible over the WHOLE span (hugely negative closure
//! threshold, no occluders, elevations far above the mask), so the RAW
//! windows cover every grid sample and the C8 SCHEDULES alone dictate
//! the contact plan — closed-form by construction. Integer rates and
//! steps make every `bits_per_step` product exact (the documented
//! exactness guarantee): capacity 2e6 bit/s * 0.5 overhead * 60 s =
//! 60_000_000 bits/step, generation 4096 bit/s * 60 s = 245_760
//! bits/step, trickle downlink 800 bit/s * 0.5 * 60 s = 24_000
//! bits/step.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, GainPattern, GroundTerminalSpec, LinkBudgetRequest, LinkDirection, LinkEnd,
        LinkSpec,
        crosslink::CrosslinkContactRequest,
        network::{
            BufferCapacity, BufferSpec, CommsNetworkDataFlowRequest, CommsNetworkDataFlowResponse,
            CommsNetworkDataFlowService, DeliveryLatency, Duplex, NetworkDemandRequest,
            NetworkEdgeContactRequest, NetworkEdgeRequest, NetworkNodeRequest, NodeKind,
            RoutingPolicyKind,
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
// SpiceBackend stub (self-contained copy of the comms_network_sim_n1 idiom)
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
/// J2000 and a constant J2000 position hovers motionless over the
/// station.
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
// Static hover fixture: every edge feasible over the whole span, the C8
// schedules alone dictate the contact plan
// ---------------------------------------------------------------------------

/// Evaluation span, TDB `et` seconds.
const SPAN: (f64, f64) = (0.0, 6000.0);

/// Contact-search sample step, seconds (also the FROZEN default march
/// grid).
const STEP_S: f64 = 60.0;

/// Number of samples on the shared grid: `(6000 - 0) / 60 + 1`.
const N_SAMPLES: usize = 101;

/// Information bit rate, bit/s: the modem-absent FROZEN fallback rate
/// of the fast edges.
const BIT_RATE_BPS: f64 = 2.0e6;

/// Trickle information bit rate, bit/s: the diamond's slow downlink.
const LOW_BIT_RATE_BPS: f64 = 800.0;

/// Framing overhead factor: the marched fast rate is
/// `2e6 * 0.5 = 1e6 bit/s`, so a full 60 s step moves exactly
/// 60_000_000 bits; the trickle edge moves `800 * 0.5 * 60 = 24_000`
/// bits per step (dyadic-exact products through `bits_per_step`).
const OVERHEAD: f64 = 0.5;

/// Trickle-downlink whole bits per closed step.
const LOW_CAPACITY_BITS_STEP: u64 = 24_000;

/// Constant generation rate, bit/s: `4096 * 60 = 245_760` bits per
/// step exactly.
const GEN_RATE_BPS: f64 = 4096.0;

/// Generated whole bits per step.
const GEN_BITS_STEP: u64 = 245_760;

/// Hover radius, km (about 1000 km above the equatorial station under
/// the identity rotation).
const R_HOVER_KM: f64 = 7378.137;

/// Equatorial hover phases, rad: A and B sit 0.05 rad apart (a ~369 km
/// ISL) and C on the station's other side; all three stay far above the
/// station's 5 deg mask.
const THETA_A_RAD: f64 = 0.06;
const THETA_B_RAD: f64 = 0.01;
const THETA_C_RAD: f64 = -0.04;

/// ISL schedule: grid samples 10..=19 closed (both endpoints
/// inclusive).
const ISL_SCHEDULE: (f64, f64) = (600.0, 1140.0);

/// Downlink schedule: grid samples 50..=59 closed.
const DOWNLINK_SCHEDULE: (f64, f64) = (3000.0, 3540.0);

/// STATIC hover trajectory at equatorial phase `theta_rad`: constant
/// position `R_HOVER * [cos, sin, 0]`, zero velocity, knots every 60 s
/// over the span (ECEF equals J2000 under the identity rotation, so
/// the geometry is time-invariant and every window is a full-span
/// window).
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

/// Equatorial ground station (default 5 deg mask) with an X-band
/// receive chain (the downlink sink).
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

/// Spacecraft with BOTH an X-band transmit chain (downlink/ISL source)
/// and a receive chain (ISL sink).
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

/// Modem-free downlink contact search from the hover at `theta_rad`
/// to the equatorial station. The hugely negative closure threshold
/// makes the link gate non-binding, so the RAW windows are the (always
/// satisfied) elevation windows — the full span.
fn downlink_contact(theta_rad: f64, bit_rate_bps: f64) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: hover_trajectory(theta_rad),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps,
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

/// Modem-free, occluder-free crosslink contact search between two
/// hovers: always visible, always closed — the RAW windows are the
/// full span.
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

fn spacecraft_node(id: &str, gs_buffer: BufferSpec) -> NetworkNodeRequest {
    NetworkNodeRequest {
        id: id.to_string(),
        kind: NodeKind::Spacecraft,
        buffers: vec![("gs".to_string(), gs_buffer)],
        power: None,
    }
}

fn ground_node() -> NetworkNodeRequest {
    NetworkNodeRequest {
        id: "gs".to_string(),
        kind: NodeKind::GroundStation,
        buffers: vec![("gs".to_string(), infinite_buffer())],
        power: None,
    }
}

fn isl_edge(
    from: &str,
    to: &str,
    tx_theta_rad: f64,
    rx_theta_rad: f64,
    schedule: Option<Vec<(f64, f64)>>,
) -> NetworkEdgeRequest {
    NetworkEdgeRequest {
        from: from.to_string(),
        to: to.to_string(),
        contact: NetworkEdgeContactRequest::Crosslink(crosslink_contact(
            tx_theta_rad,
            rx_theta_rad,
        )),
        schedule,
        duplex: Duplex::Fdd,
        priority: 0.0,
    }
}

fn downlink_edge(
    from: &str,
    theta_rad: f64,
    bit_rate_bps: f64,
    schedule: Option<Vec<(f64, f64)>>,
) -> NetworkEdgeRequest {
    NetworkEdgeRequest {
        from: from.to_string(),
        to: "gs".to_string(),
        contact: NetworkEdgeContactRequest::Ground(downlink_contact(theta_rad, bit_rate_bps)),
        schedule,
        duplex: Duplex::Fdd,
        priority: 0.0,
    }
}

fn demand_a_to_gs() -> NetworkDemandRequest {
    NetworkDemandRequest {
        origin: "sat-a".to_string(),
        destination: "gs".to_string(),
        generation: DataGenerationProfile::ConstantRate {
            rate_bps: GEN_RATE_BPS,
        },
    }
}

/// The 3-node LINE oracle net: `sat-a -ISL-> sat-b -downlink-> gs`.
/// The ISL contact is scheduled to samples 10..=19 and the downlink to
/// samples 50..=59 (disjoint, sequential), so A's traffic MUST
/// store-and-forward through B. `b_gs_capacity_bits` sizes B's relay
/// recorder (huge for the ample net, small for backpressure).
fn line_request(policy: RoutingPolicyKind, b_gs_capacity_bits: u64) -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            spacecraft_node("sat-a", finite_buffer(1 << 30)),
            spacecraft_node("sat-b", finite_buffer(b_gs_capacity_bits)),
            ground_node(),
        ],
        edges: vec![
            isl_edge(
                "sat-a",
                "sat-b",
                THETA_A_RAD,
                THETA_B_RAD,
                Some(vec![ISL_SCHEDULE]),
            ),
            downlink_edge(
                "sat-b",
                THETA_B_RAD,
                BIT_RATE_BPS,
                Some(vec![DOWNLINK_SCHEDULE]),
            ),
        ],
        demands: vec![demand_a_to_gs()],
        policy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: None,
    }
}

/// The DIAMOND oracle net where greedy is strictly suboptimal:
/// `sat-a -ISL-> sat-b -trickle-downlink-> gs` and
/// `sat-a -ISL-> sat-c -fast-downlink-> gs`, every edge ungated (open
/// the whole span). Greedy's frozen tie-break (equal hop distance,
/// ascending edge index, full amount fits the first edge's capacity)
/// parks ALL of A's traffic behind B's 24_000 bit/step trickle while
/// C's 60_000_000 bit/step downlink idles; max-flow routes via C.
fn diamond_request(policy: RoutingPolicyKind) -> CommsNetworkDataFlowRequest {
    CommsNetworkDataFlowRequest {
        nodes: vec![
            spacecraft_node("sat-a", finite_buffer(1 << 30)),
            spacecraft_node("sat-b", finite_buffer(1 << 30)),
            spacecraft_node("sat-c", finite_buffer(1 << 30)),
            ground_node(),
        ],
        edges: vec![
            isl_edge("sat-a", "sat-b", THETA_A_RAD, THETA_B_RAD, None),
            isl_edge("sat-a", "sat-c", THETA_A_RAD, THETA_C_RAD, None),
            downlink_edge("sat-b", THETA_B_RAD, LOW_BIT_RATE_BPS, None),
            downlink_edge("sat-c", THETA_C_RAD, BIT_RATE_BPS, None),
        ],
        demands: vec![demand_a_to_gs()],
        policy,
        sim_step_s: None,
        overhead_efficiency: OVERHEAD,
        contention: None,
    }
}

fn all_policies() -> [RoutingPolicyKind; 3] {
    [
        RoutingPolicyKind::Greedy,
        RoutingPolicyKind::MinCostMaxFlow,
        RoutingPolicyKind::ContactGraphRouting,
    ]
}

/// Fixture guard: the static hover geometry must be RF-feasible over
/// the WHOLE span in BOTH engine families — every closed-form oracle
/// below rests on this premise (the RAW windows cover every grid time,
/// so the C8 schedules alone dictate the contact plan). Asserted
/// directly against the landed C2/C5 engines, independent of the N3
/// layer.
#[test]
fn hover_fixture_is_feasible_over_the_whole_span() {
    use native_core::comms::{contacts::ContactService, crosslink::CrosslinkContactService};

    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let ground = ContactService::compute(
        downlink_contact(THETA_B_RAD, BIT_RATE_BPS),
        &[],
        ctx.clone(),
    )
    .expect("ground hover contact should compute");
    let isl = CrosslinkContactService::compute(crosslink_contact(THETA_A_RAD, THETA_B_RAD), ctx)
        .expect("hover crosslink should compute");

    for (windows, label) in [(&ground.windows, "ground"), (&isl.windows, "isl")] {
        assert!(!windows.is_empty(), "{label}: RAW windows non-empty");
        for i in 0..N_SAMPLES {
            let t = i as f64 * STEP_S;
            assert!(
                in_any_window(windows, t),
                "{label}: RAW window should cover t = {t}"
            );
        }
    }
}

fn simulate(request: CommsNetworkDataFlowRequest) -> CommsNetworkDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let validated = request.validate().expect("request should validate");
    CommsNetworkDataFlowService::simulate(validated, ctx).expect("simulate should succeed")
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

/// The EXACT network conservation identity (u64 `==`, no tolerance;
/// every fixture starts with zero initial fills, so
/// `initial_in_transit = 0`):
/// `generated == delivered + in_transit_end + dropped`, plus the
/// shared-grid scalars and the zero-drop per-destination rows of these
/// no-overflow fixtures.
fn assert_exact_conservation(response: &CommsNetworkDataFlowResponse, label: &str) {
    let summary = &response.summary;
    assert_eq!(
        summary.generated_bits,
        summary.delivered_bits + summary.in_transit_end_bits + summary.dropped_bits,
        "{label}: generated == delivered + in_transit_end + dropped must hold EXACTLY"
    );
    assert_eq!(summary.sample_count, N_SAMPLES, "{label}: sample_count");
    assert_eq!(response.times_s.len(), N_SAMPLES, "{label}: times length");
    assert_eq!(summary.dropped_bits, 0, "{label}: no overflow drop");
    for (destination, dropped) in &summary.dropped_bits_by_destination {
        assert_eq!(*dropped, 0, "{label}: dropped bits for '{destination}'");
    }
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

/// The single delivery-latency row of these one-demand fixtures
/// (destination `gs`).
fn latency_row<'a>(response: &'a CommsNetworkDataFlowResponse, label: &str) -> &'a DeliveryLatency {
    assert_eq!(
        response.latency.len(),
        1,
        "{label}: one demand destination yields one latency row"
    );
    let row = &response.latency[0];
    assert_eq!(
        row.destination.as_str(),
        "gs",
        "{label}: latency destination"
    );
    row
}

/// Fill series of one `(node, destination)` buffer.
fn fill_series<'a>(
    response: &'a CommsNetworkDataFlowResponse,
    node: &str,
    destination: &str,
    label: &str,
) -> &'a [u64] {
    response
        .buffer_series
        .iter()
        .find(|series| series.node.as_str() == node && series.destination.as_str() == destination)
        .unwrap_or_else(|| panic!("{label}: buffer series ({node}, {destination}) should exist"))
        .fill_bits
        .as_slice()
}

// ---------------------------------------------------------------------------
// Closed-form oracle values (the line net)
// ---------------------------------------------------------------------------

/// Total generated volume: one cohort per step 0..=99 (the final
/// sample never generates).
const LINE_GENERATED_BITS: u64 = 100 * GEN_BITS_STEP; // 24_576_000

/// Delivered volume: exactly the cohorts generated at steps 0..=19
/// cross the ISL (pass-through at the origin makes the step-19 cohort
/// forwardable during the contact's last step).
const LINE_DELIVERED_BITS: u64 = 20 * GEN_BITS_STEP; // 4_915_200

/// Bits stranded at A after the ISL closes: cohorts 20..=99.
const LINE_IN_TRANSIT_BITS: u64 = 80 * GEN_BITS_STEP; // 19_660_800

/// Delivery happens during step 50 (the downlink contact's first
/// sample), so cohort `g` lands with latency `51 - g` steps: min at
/// `g = 19`, max at `g = 0`, and the bit-step sum is
/// `245_760 * sum(32..=51) = 245_760 * 830`.
const LINE_MIN_LATENCY_STEPS: u64 = 32;
const LINE_MAX_LATENCY_STEPS: u64 = 51;
const LINE_LATENCY_BIT_STEPS_SUM: u128 = 245_760 * 830; // 203_980_800

// ---------------------------------------------------------------------------
// Oracle 1: the 3-node line under ALL THREE policies
// ---------------------------------------------------------------------------

#[test]
fn line_delivers_via_relay_under_all_three_policies_with_exact_conservation() {
    for policy in all_policies() {
        let label = format!("line/{policy:?}");
        let response = simulate(line_request(policy, 1 << 30));
        assert_exact_conservation(&response, &label);

        // Edge identity: the ISL direction is hard-set crosslink, the
        // ground edge direction is READ from the embedded downlink.
        assert_eq!(response.edges.len(), 2, "{label}: edge count");
        let isl = &response.edges[0];
        let down = &response.edges[1];
        assert_eq!(isl.from.as_str(), "sat-a", "{label}: isl from");
        assert_eq!(isl.to.as_str(), "sat-b", "{label}: isl to");
        assert_eq!(isl.direction, LinkDirection::Crosslink, "{label}: isl dir");
        assert_eq!(down.from.as_str(), "sat-b", "{label}: downlink from");
        assert_eq!(down.to.as_str(), "gs", "{label}: downlink to");
        assert_eq!(
            down.direction,
            LinkDirection::Downlink,
            "{label}: downlink dir"
        );

        // The hover fixture is RF-feasible everywhere: the RAW windows
        // cover every grid time (and pass_count counts them), while
        // the C8 schedule alone dictates `closed` — samples 10..=19 on
        // the ISL, 50..=59 on the downlink.
        for edge in [isl, down] {
            assert_eq!(edge.pass_count, edge.windows.len(), "{label}: pass_count");
            assert!(!edge.windows.is_empty(), "{label}: RAW windows non-empty");
            for &t in &response.times_s {
                assert!(
                    in_any_window(&edge.windows, t),
                    "{label}: RAW window should cover t = {t}"
                );
            }
        }
        for i in 0..N_SAMPLES {
            assert_eq!(
                isl.closed[i],
                (10..=19).contains(&i),
                "{label}: isl closed[{i}]"
            );
            assert_eq!(
                down.closed[i],
                (50..=59).contains(&i),
                "{label}: downlink closed[{i}]"
            );
        }

        // Conservation totals (closed form, exact ==).
        assert_eq!(
            response.summary.generated_bits, LINE_GENERATED_BITS,
            "{label}: generated"
        );
        assert_eq!(
            response.summary.delivered_bits, LINE_DELIVERED_BITS,
            "{label}: delivered"
        );
        assert_eq!(
            response.summary.in_transit_end_bits, LINE_IN_TRANSIT_BITS,
            "{label}: in transit at end"
        );

        // Generation-to-delivery latency (closed form, exact ==): all
        // delivered cohorts land during step 50 (min-cost cannot beat
        // the downlink contact's first step either).
        let latency = latency_row(&response, &label);
        assert_eq!(
            latency.delivered_bits, LINE_DELIVERED_BITS,
            "{label}: latency delivered"
        );
        assert_eq!(
            latency.min_latency_steps,
            Some(LINE_MIN_LATENCY_STEPS),
            "{label}: min latency"
        );
        assert_eq!(
            latency.max_latency_steps,
            Some(LINE_MAX_LATENCY_STEPS),
            "{label}: max latency"
        );
        assert_eq!(
            latency.latency_bit_steps_sum, LINE_LATENCY_BIT_STEPS_SUM,
            "{label}: latency bit-step sum"
        );
        let mean_s = latency
            .mean_latency_s
            .unwrap_or_else(|| panic!("{label}: mean latency should be Some"));
        assert!(
            (LINE_MIN_LATENCY_STEPS as f64 * STEP_S..=LINE_MAX_LATENCY_STEPS as f64 * STEP_S)
                .contains(&mean_s),
            "{label}: mean latency {mean_s} s within [min, max] * step"
        );

        // Every delivered bit sits at B between the contacts (the ISL
        // closes after sample 19, the downlink opens at 50) and the
        // whole delivery lands during step 50 — for EVERY policy.
        let b_fill = fill_series(&response, "sat-b", "gs", &label);
        assert_eq!(b_fill[20], LINE_DELIVERED_BITS, "{label}: B fill at 20");
        assert_eq!(b_fill[50], LINE_DELIVERED_BITS, "{label}: B fill at 50");
        assert_eq!(b_fill[51], 0, "{label}: B drained after step 50");
        assert_eq!(
            down.transferred_bits_step[50], LINE_DELIVERED_BITS,
            "{label}: downlink step-50 transfer"
        );
        let g_store = fill_series(&response, "gs", "gs", &label);
        assert_eq!(g_store[50], 0, "{label}: G store before delivery");
        assert_eq!(
            g_store[N_SAMPLES - 1],
            LINE_DELIVERED_BITS,
            "{label}: G self-store at end == delivered"
        );
        let a_fill = fill_series(&response, "sat-a", "gs", &label);
        assert_eq!(
            a_fill[N_SAMPLES - 1],
            LINE_IN_TRANSIT_BITS,
            "{label}: stranded cohorts wait at A (visible, never silent)"
        );

        // The total ISL flow equals the delivered volume (everything
        // that crossed was eventually delivered).
        let isl_total: u64 = isl.transferred_bits_step.iter().sum();
        assert_eq!(isl_total, LINE_DELIVERED_BITS, "{label}: ISL total flow");
    }
}

/// Greedy and CGR forward eagerly (the FULL forwardable amount as soon
/// as the route's contact opens), so their per-step edge series are
/// pinned in closed form: the step-10 ISL transfer carries the 11
/// accumulated cohorts (pass-through includes the step's own), then one
/// cohort per remaining contact step. (Min-cost/max-flow is
/// deliberately NOT pinned per step: with every crossing step costing
/// the same total latency, its within-contact timing is a documented
/// tie-break degeneracy — the totals and latency rows above stay
/// exact.)
#[test]
fn line_eager_policies_pin_per_step_series_in_closed_form() {
    for policy in [
        RoutingPolicyKind::Greedy,
        RoutingPolicyKind::ContactGraphRouting,
    ] {
        let label = format!("line-eager/{policy:?}");
        let response = simulate(line_request(policy, 1 << 30));
        let isl = &response.edges[0];
        for i in 0..N_SAMPLES {
            let expected = match i {
                10 => 11 * GEN_BITS_STEP,
                11..=19 => GEN_BITS_STEP,
                _ => 0,
            };
            assert_eq!(
                isl.transferred_bits_step[i], expected,
                "{label}: isl transfer at step {i}"
            );
        }
        let down = &response.edges[1];
        for i in 0..N_SAMPLES {
            let expected = if i == 50 { LINE_DELIVERED_BITS } else { 0 };
            assert_eq!(
                down.transferred_bits_step[i], expected,
                "{label}: downlink transfer at step {i}"
            );
        }
        // The origin's buffer waypoints: cohorts pile up before the
        // contact, drain through it, then strand after it closes.
        let a_fill = fill_series(&response, "sat-a", "gs", &label);
        assert_eq!(a_fill[0], 0, "{label}: A starts empty");
        assert_eq!(a_fill[10], 10 * GEN_BITS_STEP, "{label}: A fill at 10");
        assert_eq!(a_fill[11], 0, "{label}: A drained during step 10");
        assert_eq!(a_fill[20], 0, "{label}: A empty at contact end");
        assert_eq!(a_fill[21], GEN_BITS_STEP, "{label}: first stranded cohort");
    }
}

// ---------------------------------------------------------------------------
// Oracle 2: max-flow >= greedy, strictly greater on the diamond,
// == hand-computed optimum
// ---------------------------------------------------------------------------

#[test]
fn diamond_maxflow_beats_greedy_and_matches_hand_computed_optimum() {
    // Hand-computed optima (every edge open all 100 steps):
    // - greedy parks everything behind B's trickle downlink (equal hop
    //   distances, ascending edge-index tie-break, the full amount
    //   fits edge 0's capacity): B receives its first bits during step
    //   0 and drains 24_000 bits during each of steps 1..=99.
    // - max-flow routes via C: cohort g crosses A->C during step g and
    //   lands during step g+1 (latency exactly 2 steps); only the
    //   step-99 cohort cannot reach G within the grid.
    const GREEDY_DELIVERED: u64 = 99 * LOW_CAPACITY_BITS_STEP; // 2_376_000
    const MAXFLOW_DELIVERED: u64 = 99 * GEN_BITS_STEP; // 24_330_240

    let greedy = simulate(diamond_request(RoutingPolicyKind::Greedy));
    let maxflow = simulate(diamond_request(RoutingPolicyKind::MinCostMaxFlow));
    let cgr = simulate(diamond_request(RoutingPolicyKind::ContactGraphRouting));
    assert_exact_conservation(&greedy, "diamond/greedy");
    assert_exact_conservation(&maxflow, "diamond/maxflow");
    assert_exact_conservation(&cgr, "diamond/cgr");
    for response in [&greedy, &maxflow, &cgr] {
        assert_eq!(response.summary.generated_bits, LINE_GENERATED_BITS);
    }

    // Greedy: the frozen tie-break sends the full forwardable amount
    // over the lower-indexed ISL — C's fast path idles.
    assert_eq!(
        greedy.summary.delivered_bits, GREEDY_DELIVERED,
        "greedy delivered (trickle-limited)"
    );
    let greedy_via_c: u64 = greedy.edges[1].transferred_bits_step.iter().sum();
    assert_eq!(greedy_via_c, 0, "greedy never routes via C");
    let greedy_trickle = &greedy.edges[2].transferred_bits_step;
    assert_eq!(greedy_trickle[0], 0, "B has nothing forwardable at step 0");
    for (i, &bits) in greedy_trickle.iter().enumerate().take(100).skip(1) {
        assert_eq!(bits, LOW_CAPACITY_BITS_STEP, "greedy trickle at step {i}");
    }

    // CGR's earliest-arrival route table ties at arrival sample 2 for
    // both branches and breaks the tie lexicographically to the
    // lower-indexed contact sequence — the same trickle-limited
    // delivery as greedy (CGR optimizes arrival time per route, not
    // network throughput).
    assert_eq!(
        cgr.summary.delivered_bits, GREEDY_DELIVERED,
        "cgr delivered (lexicographic tie-break routes via B)"
    );

    // Max-flow: throughput-optimal, exactly the hand-computed optimum,
    // strictly greater than greedy (the milestone inequality is >=;
    // this net separates them).
    assert_eq!(
        maxflow.summary.delivered_bits, MAXFLOW_DELIVERED,
        "max-flow delivered == hand-computed optimum"
    );
    assert!(
        maxflow.summary.delivered_bits >= greedy.summary.delivered_bits,
        "max-flow >= greedy (the milestone inequality)"
    );
    assert!(
        maxflow.summary.delivered_bits > greedy.summary.delivered_bits,
        "max-flow strictly beats greedy on the diamond"
    );

    // Max-flow latency: every delivered cohort lands exactly two steps
    // after generation (one ISL hop + one downlink hop, no queueing).
    let latency = latency_row(&maxflow, "diamond/maxflow");
    assert_eq!(latency.delivered_bits, MAXFLOW_DELIVERED);
    assert_eq!(latency.min_latency_steps, Some(2), "min latency 2 steps");
    assert_eq!(latency.max_latency_steps, Some(2), "max latency 2 steps");
    assert_eq!(
        latency.latency_bit_steps_sum,
        2 * MAXFLOW_DELIVERED as u128,
        "latency sum == 2 bit-steps per delivered bit"
    );
}

// ---------------------------------------------------------------------------
// Oracle 3: CGR delivers along the scheduled contact graph and matches
// max-flow on the feasible line
// ---------------------------------------------------------------------------

#[test]
fn cgr_waits_for_scheduled_contacts_and_matches_maxflow_on_feasible_line() {
    let cgr = simulate(line_request(
        RoutingPolicyKind::ContactGraphRouting,
        1 << 30,
    ));
    let maxflow = simulate(line_request(RoutingPolicyKind::MinCostMaxFlow, 1 << 30));

    // CGR == max-flow on the feasible net (both deliver everything the
    // contact plan can carry).
    assert_eq!(
        cgr.summary.delivered_bits, maxflow.summary.delivered_bits,
        "cgr == max-flow delivered on the feasible line"
    );
    assert_eq!(cgr.summary.delivered_bits, LINE_DELIVERED_BITS);

    // Sample-by-sample store-and-forward waiting: bits sit at B from
    // the ISL contact until the downlink contact opens at step 50 —
    // asserted on EVERY sample of the CGR run.
    let b_fill = fill_series(&cgr, "sat-b", "gs", "cgr-line");
    for (i, &fill) in b_fill.iter().enumerate() {
        let expected = match i {
            // Nothing has crossed the ISL before its contact opens
            // (state-at-sample: the step-10 transfer lands at 11).
            0..=10 => 0,
            // The step-10 transfer carries cohorts 0..=10; one more
            // cohort lands per remaining contact step.
            11..=20 => (i as u64) * GEN_BITS_STEP,
            // Between the contacts every delivered bit WAITS at B.
            21..=50 => LINE_DELIVERED_BITS,
            // Drained into G during step 50.
            _ => 0,
        };
        assert_eq!(fill, expected, "cgr-line: B fill at sample {i}");
    }
}

// ---------------------------------------------------------------------------
// Oracle 4: congestion/backpressure — a small relay recorder pins the
// transfer exactly at the free space
// ---------------------------------------------------------------------------

#[test]
fn backpressure_small_relay_recorder_pins_transfers_exactly_at_free_space() {
    /// B's tiny per-destination recorder, bits (cohort 0, cohort 1,
    /// and 8_480 bits of cohort 2 fit).
    const B_CAPACITY_BITS: u64 = 500_000;
    // FIFO delivered cohorts: 245_760 @ latency 51, 245_760 @ 50, and
    // 8_480 @ 49.
    const EXPECTED_SUM: u128 = 245_760 * 51 + 245_760 * 50 + 8_480 * 49; // 25_237_280

    for policy in all_policies() {
        let label = format!("backpressure/{policy:?}");
        let response = simulate(line_request(policy, B_CAPACITY_BITS));
        assert_exact_conservation(&response, &label);

        // Exactly the free space crosses — never one bit beyond — and
        // nothing is dropped: the undelivered bits wait at A.
        assert_eq!(
            response.summary.delivered_bits, B_CAPACITY_BITS,
            "{label}: delivered == B's capacity (the hand-computed optimum \
             under backpressure)"
        );
        assert_eq!(response.summary.dropped_bits, 0, "{label}: no drops");
        assert_eq!(
            response.summary.in_transit_end_bits,
            LINE_GENERATED_BITS - B_CAPACITY_BITS,
            "{label}: undelivered bits wait in transit"
        );
        let b_fill = fill_series(&response, "sat-b", "gs", &label);
        for (i, &fill) in b_fill.iter().enumerate() {
            assert!(
                fill <= B_CAPACITY_BITS,
                "{label}: B fill {fill} at sample {i} within capacity"
            );
        }
    }

    // The eager policies pin the per-step picture: the step-10 ISL
    // transfer stops EXACTLY at B's free space, the relay stays pinned
    // (zero transfer) for the rest of the contact, and the FIFO
    // cohorts fix the latency row in closed form.
    for policy in [
        RoutingPolicyKind::Greedy,
        RoutingPolicyKind::ContactGraphRouting,
    ] {
        let label = format!("backpressure-eager/{policy:?}");
        let response = simulate(line_request(policy, B_CAPACITY_BITS));
        let isl = &response.edges[0];
        for i in 0..N_SAMPLES {
            let expected = if i == 10 { B_CAPACITY_BITS } else { 0 };
            assert_eq!(
                isl.transferred_bits_step[i], expected,
                "{label}: isl transfer at step {i} pinned at free space"
            );
        }
        assert_eq!(
            response.edges[1].transferred_bits_step[50], B_CAPACITY_BITS,
            "{label}: downlink drains the pinned relay during step 50"
        );
        let latency = latency_row(&response, &label);
        assert_eq!(latency.delivered_bits, B_CAPACITY_BITS, "{label}");
        assert_eq!(latency.min_latency_steps, Some(49), "{label}: min latency");
        assert_eq!(latency.max_latency_steps, Some(51), "{label}: max latency");
        assert_eq!(
            latency.latency_bit_steps_sum, EXPECTED_SUM,
            "{label}: FIFO cohort latency sum"
        );
    }
}

// ---------------------------------------------------------------------------
// Oracle 5: full-response bit-identical replay per policy
// ---------------------------------------------------------------------------

#[test]
fn full_response_replays_bit_identically_per_policy() {
    for policy in all_policies() {
        let first = simulate(line_request(policy, 1 << 30));
        let second = simulate(line_request(policy, 1 << 30));
        assert_eq!(
            first, second,
            "line replay must be bit-identical for {policy:?}"
        );

        let first = simulate(diamond_request(policy));
        let second = simulate(diamond_request(policy));
        assert_eq!(
            first, second,
            "diamond replay must be bit-identical for {policy:?}"
        );
    }
}

// ---------------------------------------------------------------------------
// Public-boundary validation wiring
// ---------------------------------------------------------------------------

#[test]
fn validation_rejections_surface_through_the_public_api() {
    // Mismatched sample grids reject naming the edge (the ONE shared
    // sim grid rule).
    let mut request = line_request(RoutingPolicyKind::Greedy, 1 << 30);
    if let NetworkEdgeContactRequest::Ground(contact) = &mut request.edges[1].contact {
        contact.link.sample_step_s = 30.0;
    } else {
        unreachable!("edges[1] is the ground edge");
    }
    let err = request
        .validate()
        .expect_err("mismatched grids should be rejected")
        .to_string();
    for needle in ["edges[1]", "identical sample_step_s"] {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}
