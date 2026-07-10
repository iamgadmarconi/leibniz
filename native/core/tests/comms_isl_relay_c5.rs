//! C5 inter-satellite-link + bent-pipe-relay public-API integration tests.
//!
//! OWNER: c5-transport-docs-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C5 packages (`LinkEnd` / `LinkSpec` /
//! `RelayPath` / `TransponderSpec`, the `CrosslinkContactService` and
//! `RelayContactService` families, the `intersect_windows` /
//! `intersect_all` interval home, and the `combined_cn0_dbhz` dB
//! single-home helper) and their composition with the unchanged access
//! engine (`compute_access`, `OcclusionConstraint`).
//!
//! FROZEN conventions under test:
//! - Link direction: uplink = ground to space, downlink = space to
//!   ground, crosslink = space to space (the C5-promised
//!   `LinkDirection::Crosslink` variant is delivered); every `LinkSpec`
//!   is unidirectional and ground-to-ground is rejected.
//! - Transparent-transponder composition: end-to-end C/N0 composes
//!   per-leg C/N0 in the LINEAR domain,
//!   `1/(c/n0)_total = sum over legs of 1/(c/n0)_leg`, via the
//!   single-home `combined_cn0_dbhz` — two equal legs cost exactly
//!   `10*log10(2) = 3.010299956639812` dB.
//! - Relay-window semantics: the end-to-end relay windows are the
//!   INTERSECTION of the per-leg closed windows (geometry AND per-leg
//!   closure) gated on the COMPOSED end-to-end margin, so every instant
//!   inside a relay window closes end to end (the frozen margin rule
//!   applied to the composed chain) and agrees with the per-sample
//!   margin/closed columns.
//! - Margin sign: `margin_db = achieved - required`; a link closes iff
//!   `margin_db >= closure_threshold_db` (the access switching function
//!   is `g = closure_threshold_db - margin_db`, `g < 0` = access).
//! - Determinism: no RNG anywhere in C5 — bit-identical replay of every
//!   f64 series column, every flag sequence, and every window epoch is a
//!   test invariant.
//!
//! Fixtures are self-contained copies of the `comms_contacts_c2.rs`
//! idiom: per-file `SpiceBackend` stubs (identity `sxform` so ECEF
//! equals J2000) and earth-centered J2000 knotted trajectories whose
//! per-knot states come from closures.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessConstraint, AccessPass, OcclusionConstraint, compute_access},
        coverage::GroundStationSpec,
        interval::EphemerisInterval,
    },
    comms::{
        ContactResult, GainPattern, GroundTerminalSpec, LinkDirection, LinkEnd, LinkSpec,
        RelayContactRequest, RelayContactResult, RelayLegContact, RelayPath,
        crosslink::{CrosslinkContactRequest, CrosslinkContactResult, CrosslinkContactService},
        intervals::{intersect_all, intersect_windows},
        link::units::combined_cn0_dbhz,
        relay::RelayContactService,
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
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
            TransmitterSpec, TransponderSpec,
        },
        scenario::BodyRegistryKey,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (self-contained copy of the contacts-c2 idiom)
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
/// J2000 and both the occlusion geometry and the flyby station geometry
/// have closed forms. `pxform`/`spkezr` stay unreachable.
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
// Trajectory fixtures (earth-centered J2000, knotted)
// ---------------------------------------------------------------------------

/// Earth-centered J2000 trajectory with a knot every `knot_dt_s` seconds
/// of `[0, t_end_s]` holding the given per-knot state closure.
fn knotted_trajectory(
    t_end_s: f64,
    knot_dt_s: f64,
    state_at: impl Fn(f64) -> [f64; 6],
) -> Trajectory {
    let n_knots = (t_end_s / knot_dt_s).round() as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| knot_dt_s * i as f64).collect();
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

/// Frozen circular-pair geometry (the ISL fixture): both satellites at
/// `R_ORBIT_KM`, kinematic angular rates `N_A`/`N_B` rad/s, initial
/// separation `DELTA0` rad, so the separation angle is
/// `s(t) = DELTA0 + (N_B - N_A)*t`.
const R_ORBIT_KM: f64 = 7000.0;
const N_A_RAD_S: f64 = 1.0e-3;
const N_B_RAD_S: f64 = 2.0e-3;
const DELTA0_RAD: f64 = 0.4;
const ISL_SPAN_END_S: f64 = 6000.0;
const ISL_STEP_S: f64 = 30.0;

/// Coplanar circular KINEMATIC trajectory: position
/// `R*[cos(theta), sin(theta), 0]`, velocity
/// `R*n*[-sin(theta), cos(theta), 0]` with `theta = delta0 + n*t`.
fn circular_trajectory(n_rad_s: f64, delta0_rad: f64) -> Trajectory {
    knotted_trajectory(ISL_SPAN_END_S, 60.0, |t| {
        let theta = delta0_rad + n_rad_s * t;
        let (s, c) = theta.sin_cos();
        let v = R_ORBIT_KM * n_rad_s;
        [R_ORBIT_KM * c, R_ORBIT_KM * s, 0.0, -v * s, v * c, 0.0]
    })
}

/// Straight-line flyby over `[0, 1200]` s (the relay fixture): position
/// `[7378.137, -3000 + 5t, 0]` km, velocity `[0, 5, 0]` km/s. With the
/// station ECEF `[6378.137, 0, 0]` under the identity rotation, the
/// altitude above the station is exactly 1000 km.
const RELAY_SPAN: (f64, f64) = (0.0, 1200.0);
const RELAY_STEP_S: f64 = 60.0;

fn flyby_trajectory() -> Trajectory {
    knotted_trajectory(1200.0, 60.0, |t| {
        [7378.137, -3000.0 + 5.0 * t, 0.0, 0.0, 5.0, 0.0]
    })
}

// ---------------------------------------------------------------------------
// RF-chain fixtures
// ---------------------------------------------------------------------------

const F_HZ: f64 = 8.425e9;
const POWER_W: f64 = 20.0;
const TX_LINE_LOSS_DB: f64 = 1.5;
const PEAK_GAIN_DBI: f64 = 40.0;
const TEMP_K: f64 = 300.0;
const RX_LINE_LOSS_DB: f64 = 0.5;
const BIT_RATE_BPS: f64 = 2.0e6;
const REQUIRED_EBN0_DB: f64 = 4.4;
const MASK_DEG: f64 = 30.0;

/// `10*log10(2)`, the exact two-equal-leg combination cost (plan closed
/// form).
const TEN_LOG10_2_DB: f64 = 3.010_299_956_639_812;

fn gaussian() -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi: PEAK_GAIN_DBI,
        half_power_beamwidth_rad: 0.02,
    }
}

fn antenna(name: &str) -> AntennaSpec {
    AntennaSpec::new(
        name,
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        gaussian(),
        Polarization::Rhcp,
    )
    .expect("antenna should build")
}

/// Single-antenna spacecraft chain (the ISL ends): one transmitter and
/// one receiver on `hga`.
fn isl_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![antenna("hga")])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", F_HZ, POWER_W, TX_LINE_LOSS_DB, "hga")
                .expect("transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "sc-rx",
                "hga",
                ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                RX_LINE_LOSS_DB,
            )
            .expect("receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Ground terminal at (0, 0) mirroring the relay chain (same gain/noise/
/// line losses, same power, one shared carrier), 30 degree mask.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![antenna("dish")])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("gs-tx", F_HZ, POWER_W, TX_LINE_LOSS_DB, "dish")
                .expect("ground transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                RX_LINE_LOSS_DB,
            )
            .expect("ground receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Relay node: uplink receiver on `up-ant`, downlink transmitter on
/// `down-ant` at the SAME carrier and power as the ground chain (so both
/// bent-pipe legs' budgets are identical — the symmetric premise), and
/// the junction transponder wiring `up-ant` to `down-ant` with
/// translation 0 (allowed: one shared carrier both directions).
fn relay_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![antenna("up-ant"), antenna("down-ant")])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("relay-tx", F_HZ, POWER_W, TX_LINE_LOSS_DB, "down-ant")
                .expect("relay transmitter should build"),
        ])
        .expect("transmitters should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "relay-rx",
                "up-ant",
                ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                RX_LINE_LOSS_DB,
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

fn link_spec(tx: LinkEnd, transmitter: &str, rx: LinkEnd, receiver: &str) -> LinkSpec {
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

/// The circular-pair crosslink: satellite A (phase 0, rate `N_A`)
/// transmits to satellite B (phase `DELTA0`, rate `N_B`).
fn crosslink_link_spec() -> LinkSpec {
    link_spec(
        LinkEnd::SpacecraftAntenna {
            trajectory: circular_trajectory(N_A_RAD_S, 0.0),
            comms: isl_subsystem(),
        },
        "sc-tx",
        LinkEnd::SpacecraftAntenna {
            trajectory: circular_trajectory(N_B_RAD_S, DELTA0_RAD),
            comms: isl_subsystem(),
        },
        "sc-rx",
    )
}

fn earth_occluders() -> Vec<BodyRegistryKey> {
    vec![BodyRegistryKey::new("earth").expect("earth id should build")]
}

fn crosslink_request(closure_threshold_db: f64) -> CrosslinkContactRequest {
    CrosslinkContactRequest {
        link: crosslink_link_spec(),
        occluders: earth_occluders(),
        skimming_altitude_km: 0.0,
        closure_threshold_db,
        time_span: (0.0, ISL_SPAN_END_S),
        sample_step_s: ISL_STEP_S,
        central_mu_km3_s2: 0.0,
        access_config: AccessConfig::default(),
    }
}

/// The symmetric two-leg ground-to-relay-to-ground bent pipe over the
/// flyby (both legs' budgets identical).
fn bent_pipe_path() -> RelayPath {
    let uplink = link_spec(
        LinkEnd::GroundTerminal {
            terminal: ground_terminal(),
        },
        "gs-tx",
        LinkEnd::SpacecraftAntenna {
            trajectory: flyby_trajectory(),
            comms: relay_subsystem(),
        },
        "relay-rx",
    );
    let downlink = link_spec(
        LinkEnd::SpacecraftAntenna {
            trajectory: flyby_trajectory(),
            comms: relay_subsystem(),
        },
        "relay-tx",
        LinkEnd::GroundTerminal {
            terminal: ground_terminal(),
        },
        "gs-rx",
    );
    RelayPath::new(vec![uplink, downlink], vec!["xpond".to_string()])
        .expect("bent-pipe path should build")
}

fn relay_request(closure_threshold_db: f64) -> RelayContactRequest {
    RelayContactRequest {
        path: bent_pipe_path(),
        occluders: Vec::new(),
        skimming_altitude_km: 0.0,
        closure_threshold_db,
        time_span: RELAY_SPAN,
        sample_step_s: RELAY_STEP_S,
        central_mu_km3_s2: 0.0,
        access_config: AccessConfig::default(),
    }
}

fn compute_crosslink(request: CrosslinkContactRequest) -> CrosslinkContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    CrosslinkContactService::compute(request, ctx).expect("crosslink compute should succeed")
}

fn compute_relay(request: RelayContactRequest) -> RelayContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    RelayContactService::compute(request, ctx).expect("relay compute should succeed")
}

fn ground_result(leg: &RelayLegContact) -> &ContactResult {
    match leg {
        RelayLegContact::Ground(result) => result,
        RelayLegContact::Crosslink(_) => panic!("expected a ground leg"),
    }
}

fn leg_windows(leg: &RelayLegContact) -> &[AccessPass] {
    match leg {
        RelayLegContact::Ground(result) => &result.windows,
        RelayLegContact::Crosslink(result) => &result.windows,
    }
}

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
    }
}

fn simple_window(start: f64, end: f64) -> AccessPass {
    AccessPass::interval_only(EphemerisInterval::new(start, end).unwrap())
}

// ---------------------------------------------------------------------------
// (t1) Re-export reachability
// ---------------------------------------------------------------------------

/// Every new C5 pub type/fn is reachable BOTH at its module path and via
/// the curated `comms::` root re-exports, and the two paths name the SAME
/// items (the identity coercions only compile when the types are equal).
#[test]
fn c5_reexports_reachable_at_comms_root() {
    use native_core::comms;

    // network/link.rs + network/relay.rs types.
    let _: fn(comms::LinkEnd) -> comms::network::link::LinkEnd = |x| x;
    let _: fn(comms::LinkSpec) -> comms::network::link::LinkSpec = |x| x;
    let _: fn(comms::RelayPath) -> comms::network::relay::RelayPath = |x| x;

    // crosslink.rs family.
    let _: fn(comms::CrosslinkContactRequest) -> comms::crosslink::CrosslinkContactRequest = |x| x;
    let _: fn(comms::CrosslinkContactResult) -> comms::crosslink::CrosslinkContactResult = |x| x;
    let _: fn(comms::CrosslinkSamplePoint) -> comms::crosslink::CrosslinkSamplePoint = |x| x;
    let _ = comms::CrosslinkContactService;
    let _ = comms::crosslink::CrosslinkContactService;

    // relay.rs family.
    let _: fn(comms::RelayContactRequest) -> comms::relay::RelayContactRequest = |x| x;
    let _: fn(comms::RelayContactResult) -> comms::relay::RelayContactResult = |x| x;
    let _: fn(comms::RelayLegContact) -> comms::relay::RelayLegContact = |x| x;
    let _: fn(comms::RelayEndToEndSample) -> comms::relay::RelayEndToEndSample = |x| x;
    let _ = comms::RelayContactService;
    let _ = comms::relay::RelayContactService;

    // intervals.rs functions (root re-export = module item).
    let _: fn(&[AccessPass], &[AccessPass]) -> Vec<AccessPass> = comms::intersect_windows;
    let _: fn(&[AccessPass], &[AccessPass]) -> Vec<AccessPass> =
        comms::intervals::intersect_windows;
    let _: fn(&[Vec<AccessPass>]) -> Vec<AccessPass> = comms::intersect_all;
    let _: fn(&[Vec<AccessPass>]) -> Vec<AccessPass> = comms::intervals::intersect_all;

    // units.rs single-home helper and the mission-side transponder spec.
    let _: fn(&[f64]) -> f64 = comms::link::units::combined_cn0_dbhz;
    let transponder =
        TransponderSpec::new("t", "a", "b", 0.0, 10.0).expect("transponder should build");
    assert_eq!(transponder.name(), "t");

    // The C5-promised LinkDirection variant is delivered on the closed
    // direction enum.
    assert_eq!(LinkDirection::Crosslink.as_str(), "crosslink");
}

// ---------------------------------------------------------------------------
// (t2) ISL equivalence with the unchanged access engine
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (`to_bits` tolerance 0): with a hugely negative
/// closure threshold the link gate can never be the composite max, so
/// the crosslink windows equal a direct `compute_access` run with one
/// identically-configured `OcclusionConstraint` BIT-FOR-BIT — through
/// PUBLIC paths only. Non-vacuous: at least one window AND at least one
/// blocked gap inside the span.
#[test]
fn isl_windows_bit_equal_access_windows_when_rf_unconstrained() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    let request = crosslink_request(-1.0e6);

    // Direct access-engine oracle on identical inputs (public API).
    let oracle_occlusion = OcclusionConstraint::new(
        &request.occluders,
        Frame::body_j2000("earth"),
        request.skimming_altitude_km,
    )
    .expect("oracle occlusion should build");
    let oracle_constraints: [&dyn AccessConstraint; 1] = [&oracle_occlusion];
    let tx_trajectory = circular_trajectory(N_A_RAD_S, 0.0);
    let rx_trajectory = circular_trajectory(N_B_RAD_S, DELTA0_RAD);
    let oracle_windows = compute_access(
        &tx_trajectory,
        &rx_trajectory,
        &oracle_constraints,
        request.time_span,
        request.sample_step_s,
        &request.access_config,
        &ctx,
    )
    .expect("oracle access should compute");

    let result =
        CrosslinkContactService::compute(request, ctx).expect("crosslink compute should succeed");

    assert!(!result.windows.is_empty(), "no ISL window found");
    assert_windows_bit_identical(&result.windows, &oracle_windows);

    // Non-vacuous: the pair is both visible and earth-blocked inside the
    // span.
    assert!(
        result.series.iter().any(|sample| sample.occluded),
        "no blocked sample: the equivalence would be vacuous"
    );
    assert!(
        result.series.iter().any(|sample| !sample.occluded),
        "no clear sample: the equivalence would be vacuous"
    );
    let total_window_s: f64 = result.windows.iter().map(|w| w.duration_s()).sum();
    assert!(
        total_window_s < ISL_SPAN_END_S - ISL_STEP_S,
        "windows cover the whole span ({total_window_s} s): no blocked gap"
    );
}

// ---------------------------------------------------------------------------
// (t3) Symmetric bent pipe: the plan chained-C/N0 closed form
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan chained-C/N0 closed form, 1e-9): the
/// symmetric two-leg bent pipe (identical leg budgets, mirrored chains
/// over the SAME station, translation 0) loses exactly
/// `10*log10(2) = 3.010299956639812` dB end to end — at every sample
/// where all legs are feasible the composed margin sits exactly that far
/// below one leg's margin, and the end-to-end windows bit-equal the
/// (identical) per-leg windows — through PUBLIC paths only.
#[test]
fn symmetric_bent_pipe_loses_exactly_3_010_db_via_public_api() {
    let result = compute_relay(relay_request(0.0));
    assert_eq!(result.legs.len(), 2);
    let up = ground_result(&result.legs[0]);
    let down = ground_result(&result.legs[1]);
    assert_eq!(up.series.len(), down.series.len());
    assert_eq!(result.series.len(), up.series.len());

    let mut feasible_count = 0usize;
    for (i, sample) in result.series.iter().enumerate() {
        // Symmetric premise per sample: bit-identical leg margins.
        let leg_margin_db = up.series[i].margin_db;
        assert_eq!(
            leg_margin_db.to_bits(),
            down.series[i].margin_db.to_bits(),
            "sample {i}: the legs must be exactly symmetric"
        );
        if !sample.all_legs_feasible {
            continue;
        }
        feasible_count += 1;
        let margin_err = (sample.margin_db - (leg_margin_db - TEN_LOG10_2_DB)).abs();
        assert!(
            margin_err <= 1e-9,
            "sample {i}: end-to-end margin {} vs leg {leg_margin_db} - 3.010299956639812, \
             err {margin_err}",
            sample.margin_db
        );
    }
    assert!(
        feasible_count >= 5,
        "non-vacuous: only {feasible_count} feasible samples"
    );

    // The identical per-leg windows intersect to themselves bit-for-bit.
    assert!(!result.end_to_end_windows.is_empty());
    assert_windows_bit_identical(leg_windows(&result.legs[0]), leg_windows(&result.legs[1]));
    assert_windows_bit_identical(&result.end_to_end_windows, leg_windows(&result.legs[0]));
}

// ---------------------------------------------------------------------------
// (t4) combined_cn0_dbhz closed form + edge semantics
// ---------------------------------------------------------------------------

/// The dB single-home helper: two equal legs cost exactly `10*log10(2)`
/// dB (1e-9 across five decades of C/N0), and the frozen edge semantics
/// hold — an empty slice and any `NEG_INFINITY` leg give `NEG_INFINITY`
/// (a dead leg kills the chain), while an `INFINITY` leg is transparent.
#[test]
fn combined_cn0_two_equal_legs_closed_form_and_edges() {
    for cn0_dbhz in [20.0, 45.5, 60.0, 87.25, 120.0] {
        let combined = combined_cn0_dbhz(&[cn0_dbhz, cn0_dbhz]);
        let expected = cn0_dbhz - TEN_LOG10_2_DB;
        let err = (combined - expected).abs();
        assert!(
            err <= 1e-9,
            "combined_cn0_dbhz([{cn0_dbhz}, {cn0_dbhz}]) = {combined}, expected {expected}, \
             err {err}"
        );
    }

    // Edge semantics (exact).
    assert_eq!(combined_cn0_dbhz(&[]), f64::NEG_INFINITY);
    assert_eq!(
        combined_cn0_dbhz(&[f64::NEG_INFINITY, 60.0]),
        f64::NEG_INFINITY
    );
    assert_eq!(
        combined_cn0_dbhz(&[f64::INFINITY, 60.0]).to_bits(),
        combined_cn0_dbhz(&[60.0]).to_bits()
    );
}

// ---------------------------------------------------------------------------
// (t5) Interval intersection: hand oracle + property spot checks
// ---------------------------------------------------------------------------

/// Hand-built oracle (exact epochs): partial overlap, containment,
/// disjoint pairs, and one window spanning two of the other side; plus
/// commutativity (bit-equal epochs), subset containment, idempotence,
/// and the `intersect_all` fold consistency.
#[test]
fn intersect_windows_hand_oracle_and_properties() {
    // b[0] spans a[0] and a[1]; a[2] spans b[1] and b[2]; a[3]/b[3] are
    // disjoint from everything.
    let a = vec![
        simple_window(0.0, 10.0),
        simple_window(20.0, 30.0),
        simple_window(40.0, 60.0),
        simple_window(100.0, 110.0),
    ];
    let b = vec![
        simple_window(5.0, 25.0),
        simple_window(45.0, 50.0),
        simple_window(52.0, 55.0),
        simple_window(70.0, 80.0),
    ];
    let ab = intersect_windows(&a, &b);
    let expected: [(f64, f64); 4] = [(5.0, 10.0), (20.0, 25.0), (45.0, 50.0), (52.0, 55.0)];
    assert_eq!(ab.len(), expected.len());
    for (w, (start, end)) in ab.iter().zip(expected) {
        assert_eq!(w.start_epoch_et(), start);
        assert_eq!(w.end_epoch_et(), end);
        assert_eq!(w.duration_s(), end - start);
    }

    // Commutativity: bit-equal epoch sequences.
    let ba = intersect_windows(&b, &a);
    assert_eq!(ab.len(), ba.len());
    for (x, y) in ab.iter().zip(&ba) {
        assert_eq!(x.start_epoch_et().to_bits(), y.start_epoch_et().to_bits());
        assert_eq!(x.end_epoch_et().to_bits(), y.end_epoch_et().to_bits());
    }

    // Subset: every output window is contained in exactly one window of
    // each side.
    for w in &ab {
        let in_a = a
            .iter()
            .filter(|p| {
                p.start_epoch_et() <= w.start_epoch_et() && w.end_epoch_et() <= p.end_epoch_et()
            })
            .count();
        let in_b = b
            .iter()
            .filter(|p| {
                p.start_epoch_et() <= w.start_epoch_et() && w.end_epoch_et() <= p.end_epoch_et()
            })
            .count();
        assert_eq!(in_a, 1, "subset-of-a containment count");
        assert_eq!(in_b, 1, "subset-of-b containment count");
    }

    // Idempotence + empty absorption + touching endpoints dropped.
    let aa = intersect_windows(&a, &a);
    assert_eq!(aa.len(), a.len());
    for (x, y) in aa.iter().zip(&a) {
        assert_eq!(x.start_epoch_et().to_bits(), y.start_epoch_et().to_bits());
        assert_eq!(x.end_epoch_et().to_bits(), y.end_epoch_et().to_bits());
    }
    assert!(intersect_windows(&a, &[]).is_empty());
    assert!(
        intersect_windows(&[simple_window(0.0, 10.0)], &[simple_window(10.0, 20.0)]).is_empty(),
        "touching endpoints produce a zero-length overlap and are dropped"
    );

    // intersect_all: fold consistency with the pairwise form.
    let c = vec![simple_window(7.0, 23.0)];
    let nested = intersect_windows(&ab, &c);
    let folded = intersect_all(&[a, b, c]);
    assert_eq!(folded.len(), nested.len());
    for (x, y) in folded.iter().zip(&nested) {
        assert_eq!(x.start_epoch_et().to_bits(), y.start_epoch_et().to_bits());
        assert_eq!(x.end_epoch_et().to_bits(), y.end_epoch_et().to_bits());
    }
    assert!(intersect_all(&[]).is_empty());
}

// ---------------------------------------------------------------------------
// (t6) Crosslink direction wiring
// ---------------------------------------------------------------------------

/// FROZEN direction rules through the public `LinkSpec`: space-to-space
/// derives `Crosslink` (stable transport name `"crosslink"`) and the
/// free-space crosslink spec validates, while ground-to-ground is
/// rejected at both `direction()` and `validate()`.
#[test]
fn crosslink_direction_wiring_and_ground_to_ground_rejection() {
    let crosslink = crosslink_link_spec();
    assert_eq!(
        crosslink.direction().expect("crosslink should derive"),
        LinkDirection::Crosslink
    );
    assert_eq!(
        crosslink
            .direction()
            .expect("crosslink should derive")
            .as_str(),
        "crosslink"
    );
    crosslink
        .validate()
        .expect("free-space crosslink spec should validate");

    let ground_to_ground = link_spec(
        LinkEnd::GroundTerminal {
            terminal: ground_terminal(),
        },
        "gs-tx",
        LinkEnd::GroundTerminal {
            terminal: ground_terminal(),
        },
        "gs-rx",
    );
    let err = ground_to_ground
        .direction()
        .expect_err("ground-to-ground must be rejected");
    assert!(
        err.to_string()
            .contains("ground-to-ground links are not supported"),
        "message '{err}'"
    );
    let err = ground_to_ground
        .validate()
        .expect_err("ground-to-ground must fail validation too");
    assert!(
        err.to_string()
            .contains("ground-to-ground links are not supported"),
        "message '{err}'"
    );
}

// ---------------------------------------------------------------------------
// (t7) Determinism: bit-identical replay
// ---------------------------------------------------------------------------

/// All numeric crosslink series columns plus the flags, for bit-identical
/// replay assertions.
fn crosslink_sample_bits(
    sample: &native_core::comms::CrosslinkSamplePoint,
) -> ([u64; 6], Option<u64>, Option<&'static str>, bool) {
    (
        [
            sample.t_et_s,
            sample.range_km,
            sample.range_rate_km_s,
            sample.doppler_hz,
            sample.doppler_rate_hz_s,
            sample.margin_db,
        ]
        .map(f64::to_bits),
        sample.achieved_info_rate_bps.map(f64::to_bits),
        sample.selected_modcod,
        sample.occluded,
    )
}

/// All numeric end-to-end relay series columns plus the flags.
fn relay_sample_bits(sample: &native_core::comms::RelayEndToEndSample) -> ([u64; 4], bool, bool) {
    (
        [
            sample.t_et_s,
            sample.cn0_dbhz,
            sample.ebn0_db,
            sample.margin_db,
        ]
        .map(f64::to_bits),
        sample.closed,
        sample.all_legs_feasible,
    )
}

/// MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): a crosslink
/// compute and a relay compute each replay bit-identically across every
/// f64 series column, every flag sequence, and every window epoch (no
/// RNG anywhere in C5).
#[test]
fn crosslink_and_relay_computes_replay_bit_identical() {
    // Crosslink (occluded circular pair, threshold 0).
    let first = compute_crosslink(crosslink_request(0.0));
    let second = compute_crosslink(crosslink_request(0.0));
    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(&second.series).enumerate() {
        assert_eq!(
            crosslink_sample_bits(a),
            crosslink_sample_bits(b),
            "crosslink sample {i} differs"
        );
    }
    assert_windows_bit_identical(&first.windows, &second.windows);

    // Relay (symmetric bent pipe over the flyby, threshold 0).
    let first = compute_relay(relay_request(0.0));
    let second = compute_relay(relay_request(0.0));
    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(&second.series).enumerate() {
        assert_eq!(
            relay_sample_bits(a),
            relay_sample_bits(b),
            "relay end-to-end sample {i} differs"
        );
    }
    assert_windows_bit_identical(&first.end_to_end_windows, &second.end_to_end_windows);
    assert_eq!(first.legs.len(), second.legs.len());
    for (leg_a, leg_b) in first.legs.iter().zip(&second.legs) {
        assert_windows_bit_identical(leg_windows(leg_a), leg_windows(leg_b));
    }
}
