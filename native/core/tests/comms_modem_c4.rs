//! C4 modem-layer public-API integration tests.
//!
//! OWNER: c4-transport-docs-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C4 packages (`ModemConfig` / `AcmConfig` /
//! `ModCodRegistry` / `TrackingLimits` / `DopplerTrackableConstraint`,
//! the pub `ber_for_modcod` / `frame_error_rate` / `db` / `undb` /
//! `km_to_m` helpers) and their composition with the C1/C2 services
//! (`LinkAnalysisService`, `ContactService`) and the unchanged access
//! engine.
//!
//! FROZEN conventions under test:
//! - Margin sign: `margin_db = achieved - required`; a link closes iff
//!   `margin_db >= closure_threshold_db` (the access switching function is
//!   `g = closure_threshold_db - margin_db`, `g < 0` = access).
//! - Doppler shift sign: `f_rx = f_tx * (1 - range_rate/c)` with positive
//!   range rate = opening; the Doppler rate is the EXACT analytic time
//!   derivative of that shift (relative-acceleration projection, no
//!   finite differences).
//! - ACM threshold hysteresis: STRICT inequalities, one rung per decision
//!   tick, `up_threshold_db` strictly greater than `down_threshold_db`;
//!   the ladder is ordered most-robust first.
//! - Determinism: no RNG anywhere in C4 — bit-identical replay of every
//!   f64 series column (including the new `doppler_rate_hz_s` and
//!   `achieved_info_rate_bps`), the `selected_modcod` sequence, and the
//!   window epochs is a test invariant.
//!
//! The fixture set is copied from `comms_contacts_c2.rs`: an
//! identity-`sxform` `SpiceBackend` mock (ECEF equals J2000), a
//! 30-degree-mask ground terminal at (0, 0), the spacecraft X-band chain,
//! and the straight-line flyby pinned `h = 1000` km above the station
//! sweeping `y(t) = -3000 + 5 t` km — so every window edge below has a
//! closed form.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessConstraint, AccessPass},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, ContactRequest, ContactResult, ContactService, DopplerTrackableConstraint,
        GainPattern, GroundTerminalSpec, LinkAnalysisService, LinkBudget, LinkBudgetRequest,
        LinkDirection, ModCodRegistry, ModemConfig, TrackingLimits,
        link::{
            LinkSample,
            units::{SPEED_OF_LIGHT_M_S, db, km_to_m, undb},
        },
        modem::{ber_for_modcod, frame_error_rate},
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
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (the comms_contacts_c2.rs fixture)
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
/// J2000, the rotation rate is zero (the station is inertially at rest),
/// and every geometric quantity has a closed-form oracle. `spkezr` stays
/// unreachable (earth-to-earth frame hops never translate).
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
// Fixtures: ground terminal + spacecraft chain + linear flyby (from C2)
// ---------------------------------------------------------------------------

/// Downlink carrier frequency, Hz (spacecraft transmitter).
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Earth radius anchor, km (station on the x axis under identity rotation).
const R_FIXED_KM: f64 = 6378.137;

/// Flyby geometry: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with the spacecraft
/// x pinned `FLYBY_ALT_KM` above the station under the identity rotation.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;
const FLYBY_ALT_KM: f64 = 1000.0;

fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad,
    }
}

/// Ground terminal at (0, 0) with a 30 deg elevation mask: 60 dBi Gaussian
/// dish, 100 K temperature-path receiver, zero rx line loss.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 30.0, "earth", R_FIXED_KM)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![
            AntennaSpec::new(
                "dish",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(60.0, 0.01),
                Polarization::Rhcp,
            )
            .expect("ground antenna builds"),
        ])
        .expect("antennas validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                0.0,
            )
            .expect("ground receiver builds"),
        ])
        .expect("receivers validate")
}

/// Spacecraft transmit chain: 40 dBi Gaussian HGA, X-band 20 W with 1.5 dB
/// line loss.
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(40.0, 0.02),
                Polarization::Rhcp,
            )
            .expect("spacecraft antenna builds"),
        ])
        .expect("antennas validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter builds"),
        ])
        .expect("transmitters validate")
}

/// Earth-centered J2000 trajectory with a knot every 60 s over
/// `[0, t_end_s]` holding the given per-knot state closure — knots exactly
/// on the 60 s sample grid, so grid queries reproduce the stored states
/// bit-for-bit.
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
    .expect("fixture trajectory builds")
}

/// Straight-line flyby over [0, 1200] s: position `[7378.137, y0 + vy*t,
/// 0]` km, velocity `[0, vy, 0]` km/s (linear resampling reproduces the
/// linear path exactly). Under the identity rotation the station ECEF is
/// `[6378.137, 0, 0]`, so `range = sqrt(1000^2 + y^2)` and
/// `range_rate = y*vy/range`.
fn flyby_trajectory() -> Trajectory {
    knotted_trajectory(1200.0, |t| {
        [
            R_FIXED_KM + FLYBY_ALT_KM,
            FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
            0.0,
            0.0,
            FLYBY_VY_KM_S,
            0.0,
        ]
    })
}

/// The budget the service resolves for this downlink, rebuilt from the
/// same public chain parameters (`LinkBudget::from_ends` delegates to
/// `new`, so the margin/C-N0 functions are identical).
fn flyby_budget() -> LinkBudget {
    LinkBudget::new(
        SC_FREQUENCY_HZ,
        20.0, // spacecraft tx power, W
        1.5,  // spacecraft tx line loss, dB
        gaussian(40.0, 0.02),
        Polarization::Rhcp,
        gaussian(60.0, 0.01),
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
        0.0,   // ground rx line loss, dB
        2.0e6, // bit rate, bit/s
        4.4,   // required Eb/N0, dB
    )
    .expect("flyby budget builds")
}

/// Tuned closure threshold (the C2 helper): the flyby link closes exactly
/// at ranges up to 1500 km, strictly binding inside the 30 deg elevation
/// window.
fn flyby_closure_threshold_db() -> f64 {
    let sample = LinkSample::ideal_free_space(1500.0).expect("valid free-space sample");
    flyby_budget()
        .evaluate(&sample)
        .expect("valid flyby budget evaluation")
        .margin_db
}

/// Access tuning: Brent tolerance 1e-8 s so refined crossings resolve far
/// below the 1e-6 s edge assertions.
fn tight_config() -> AccessConfig {
    AccessConfig {
        brent_tol_s: 1e-8,
        ..AccessConfig::default()
    }
}

/// Full contact request for the flyby downlink pass (tight Brent tuning).
fn flyby_contact_request(closure_threshold_db: f64, modem: Option<ModemConfig>) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: flyby_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: 2.0e6,
            required_ebn0_db: 4.4,
            time_span: (0.0, 1200.0),
            sample_step_s: 60.0,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem,
        },
        closure_threshold_db,
        access_config: tight_config(),
        attitude: None,
    }
}

/// Run one contact search with a fresh identity-rotation context.
fn compute_contacts(
    request: ContactRequest,
    extra_constraints: &[&dyn AccessConstraint],
) -> ContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    ContactService::compute(request, extra_constraints, ctx).expect("contact compute succeeds")
}

/// The 4-rung DVB-S2 ladder of the C4 plan, most-robust first.
const MODEM_LADDER_IDS: [&str; 4] = [
    "dvbs2-qpsk-1/2",
    "dvbs2-qpsk-3/4",
    "dvbs2-8psk-3/4",
    "dvbs2-16apsk-3/4",
];

/// Symbol rate tuned so the MOST ROBUST rung's modem margin at TCA (range
/// exactly 1000 km) is 12.0 dB: `db(Rs * eff0) = cn0_tca - req0 - 12`.
/// The pass sweeps ranges 1000 to 3162.28 km — a 10 dB C/N0 swing — so
/// under the (up 3.0, down -1.0) hysteresis the ladder provably walks UP
/// between the first above-mask sample and TCA (every ascending-leg
/// up-step clears the 3.0 dB threshold by at least 0.7 dB, far above f64
/// noise).
fn tuned_symbol_rate_hz() -> f64 {
    let sample = LinkSample::ideal_free_space(FLYBY_ALT_KM).expect("valid TCA sample");
    let cn0_tca_dbhz = flyby_budget()
        .evaluate(&sample)
        .expect("valid TCA budget evaluation")
        .cn0_dbhz;
    let rung0 = ModCodRegistry::find(MODEM_LADDER_IDS[0]).expect("embedded rung 0");
    undb(cn0_tca_dbhz - rung0.required_ebn0_db - 12.0) / rung0.spectral_efficiency_bits_hz
}

/// C4 modem fixture: the 4-rung DVB-S2 ladder under threshold-hysteresis
/// ACM (up 3.0 dB, down -1.0 dB — STRICT inequalities, frozen). The
/// 4.0 dB hold band clears the ladder's largest adjacent-rung margin
/// delta (~3.875 dB, qpsk-3/4 to 8psk-3/4), the frozen no-chatter build
/// requirement; a narrower band (e.g. the old down 1.0) is rejected at
/// validation as the chatter regime.
fn tuned_modem_config() -> ModemConfig {
    ModemConfig {
        symbol_rate_hz: tuned_symbol_rate_hz(),
        modcod_ids: MODEM_LADDER_IDS.iter().map(|id| id.to_string()).collect(),
        acm: AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: -1.0,
            initial_modcod_id: None,
        },
    }
}

/// Tracking limits used by the clipping/determinism tests: the shift bound
/// is hit exactly at `|range_rate| = 3.0` km/s and the rate bound exactly
/// at `rho_ddot = 0.0128` km/s^2 (`rho = 1250` km on the force-free
/// flyby); both correspond to `|y| = 750` km, i.e. t = 450 s and 750 s.
fn shift_limit_hz() -> f64 {
    SC_FREQUENCY_HZ * km_to_m(3.0) / SPEED_OF_LIGHT_M_S
}

fn rate_limit_hz_s() -> f64 {
    SC_FREQUENCY_HZ * km_to_m(0.0128) / SPEED_OF_LIGHT_M_S
}

/// Closed-form elevation-only window edges: elevation hits the 30 deg mask
/// at `|y| = 1000*sqrt(3)` km, so `t = (3000 -/+ 1000*sqrt(3)) / 5`.
fn elevation_edges_s() -> (f64, f64) {
    let y_edge_km = 1000.0 * 3.0_f64.sqrt();
    (
        (3000.0 - y_edge_km) / FLYBY_VY_KM_S,
        (3000.0 + y_edge_km) / FLYBY_VY_KM_S,
    )
}

fn assert_edge(actual: f64, expected: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= 1e-6,
        "{label}: edge {actual} vs closed form {expected}"
    );
}

// ---------------------------------------------------------------------------
// (1) Tracking-limit clipping (closed form)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (tracking-limit clipping, closed form, 1e-6 s):
/// a `DopplerTrackableConstraint` with `max_abs_doppler_hz` set EXACTLY to
/// `f * km_to_m(3.0) / c` — the shift at `|range_rate| = 3.0` km/s —
/// passed as an extra constraint to `ContactService` over the tuned flyby
/// with a hugely negative closure threshold (the link gate never binds):
/// exactly ONE window with edges 450.0 s and 750.0 s within 1e-6 s.
///
/// Derivation: `|rho_dot| = 5|y|/sqrt(1000^2 + y^2) <= 3.0` iff
/// `25 y^2 <= 9 (10^6 + y^2)` iff `|y| <= 750` km on the h 1000 km,
/// vy 5 km/s flyby — strictly inside the 30-degree elevation window
/// (`|y| <= 1000*sqrt(3)` km), so the Doppler bound alone shapes both
/// edges: `t = (3000 -/+ 750)/5 = 450 and 750 s`.
#[test]
fn milestone_tracking_limit_clips_contact_window() {
    let constraint = DopplerTrackableConstraint::new(
        SC_FREQUENCY_HZ,
        TrackingLimits {
            max_abs_doppler_hz: Some(shift_limit_hz()),
            max_abs_doppler_rate_hz_s: None,
        },
    )
    .expect("constraint builds");

    let result = compute_contacts(flyby_contact_request(-1.0e6, None), &[&constraint]);
    assert_eq!(
        result.windows.len(),
        1,
        "the shift bound must clip the pass to exactly one window, got {:?}",
        result.windows
    );
    assert_edge(
        result.windows[0].start_epoch_et(),
        450.0,
        "shift-clip start",
    );
    assert_edge(result.windows[0].end_epoch_et(), 750.0, "shift-clip end");
}

// ---------------------------------------------------------------------------
// (2) Rate-cap TCA split (closed form)
// ---------------------------------------------------------------------------

/// Rate-cap TCA split (closed form, 1e-6 s): force-free (`mu = 0`, the
/// constructor default) with `max_abs_doppler_rate_hz_s` set EXACTLY to
/// `f * km_to_m(0.0128) / c` — on the force-free flyby
/// `rho_ddot = vy^2 h^2 / rho^3 = 25e6 / rho^3` km/s^2, so the cap is hit
/// exactly at `rho = 1250` km (`1250^3 = 25e6/0.0128`), i.e.
/// `|y| = 750` km. The rate bound is VIOLATED near TCA (small rho), so
/// the elevation window splits into exactly TWO windows: inner edges
/// 450.0 and 750.0 s, outer edges equal to the elevation-only edges
/// `(3000 -/+ 1000*sqrt(3))/5` s, all within 1e-6 s.
#[test]
fn rate_cap_splits_window_at_tca() {
    let constraint = DopplerTrackableConstraint::new(
        SC_FREQUENCY_HZ,
        TrackingLimits {
            max_abs_doppler_hz: None,
            max_abs_doppler_rate_hz_s: Some(rate_limit_hz_s()),
        },
    )
    .expect("constraint builds");

    let result = compute_contacts(flyby_contact_request(-1.0e6, None), &[&constraint]);
    assert_eq!(
        result.windows.len(),
        2,
        "the rate cap must split the pass at TCA into exactly two windows, got {:?}",
        result.windows
    );
    let (elev_lo_s, elev_hi_s) = elevation_edges_s();
    assert_edge(
        result.windows[0].start_epoch_et(),
        elev_lo_s,
        "rate-cap window 0 start (elevation-only edge)",
    );
    assert_edge(
        result.windows[0].end_epoch_et(),
        450.0,
        "rate-cap window 0 end",
    );
    assert_edge(
        result.windows[1].start_epoch_et(),
        750.0,
        "rate-cap window 1 start",
    );
    assert_edge(
        result.windows[1].end_epoch_et(),
        elev_hi_s,
        "rate-cap window 1 end (elevation-only edge)",
    );
}

// ---------------------------------------------------------------------------
// (3) Huge-limits equivalence
// ---------------------------------------------------------------------------

/// Window fields as bits (start/end/duration/tca epoch/tca range/max
/// elevation).
fn window_bits(w: &AccessPass) -> [Option<u64>; 6] {
    [
        Some(w.start_epoch_et().to_bits()),
        Some(w.end_epoch_et().to_bits()),
        Some(w.duration_s().to_bits()),
        w.tca_epoch_et().map(f64::to_bits),
        w.tca_range_km().map(f64::to_bits),
        w.max_elevation_rad().map(f64::to_bits),
    ]
}

/// Huge-limits equivalence (`to_bits`, tolerance 0): limits of 1e12 give
/// a switching term of about -1e12 that can never be the composite max,
/// so the windows of the tuned flyby (binding closure threshold) are
/// bit-identical to the run WITHOUT the constraint.
#[test]
fn huge_limits_equivalent_to_no_constraint() {
    let huge = DopplerTrackableConstraint::new(
        SC_FREQUENCY_HZ,
        TrackingLimits {
            max_abs_doppler_hz: Some(1.0e12),
            max_abs_doppler_rate_hz_s: Some(1.0e12),
        },
    )
    .expect("constraint builds");

    let threshold_db = flyby_closure_threshold_db();
    let without = compute_contacts(flyby_contact_request(threshold_db, None), &[]);
    let with_huge = compute_contacts(flyby_contact_request(threshold_db, None), &[&huge]);

    assert!(
        !without.windows.is_empty(),
        "the tuned pass must have windows"
    );
    assert_eq!(without.windows.len(), with_huge.windows.len());
    for (i, (a, b)) in without
        .windows
        .iter()
        .zip(with_huge.windows.iter())
        .enumerate()
    {
        assert_eq!(
            window_bits(a),
            window_bits(b),
            "window {i} must be to_bits-identical with huge limits"
        );
        assert_eq!(a.observer_id(), b.observer_id(), "window {i} observer id");
        assert_eq!(a.target_id(), b.target_id(), "window {i} target id");
    }
}

// ---------------------------------------------------------------------------
// (4) End-to-end circular-orbit Doppler columns
// ---------------------------------------------------------------------------

/// End-to-end circular-orbit Doppler columns (1e-9 relative): a knotted
/// EXACT circular two-body orbit (knots on the 60 s sample grid) over the
/// fixed station, `mu` wired through `LinkBudgetRequest.central_mu_km3_s2`,
/// IdentitySpice — the `doppler_hz` and `doppler_rate_hz_s` series columns
/// from the PUBLIC `LinkAnalysisService` match the INDEPENDENT trig closed
/// forms `rho_dot = R0 Rs n sin(theta)/rho` and
/// `rho_ddot = (R0 Rs n^2 cos(theta) - rho_dot^2)/rho` within 1e-9
/// relative each (the shift is exactly +0.0 at theta = 0, bit-exact:
/// purely tangential geometry).
#[test]
fn circular_orbit_doppler_columns_match_trig_closed_forms() {
    const R0_KM: f64 = 7000.0;
    const MU_KM3_S2: f64 = 398600.4418;
    let n_rad_s = (MU_KM3_S2 / (R0_KM * R0_KM * R0_KM)).sqrt();

    let request = LinkBudgetRequest {
        trajectory: knotted_trajectory(600.0, |t| {
            let (s, c) = (n_rad_s * t).sin_cos();
            [
                R0_KM * c,
                R0_KM * s,
                0.0,
                -R0_KM * n_rad_s * s,
                R0_KM * n_rad_s * c,
                0.0,
            ]
        }),
        terminal: ground_terminal(),
        spacecraft_comms: spacecraft_subsystem(),
        direction: LinkDirection::Downlink,
        transmitter: "sc-tx".to_string(),
        receiver: "gs-rx".to_string(),
        bit_rate_bps: 2.0e6,
        required_ebn0_db: 4.4,
        time_span: (0.0, 600.0),
        sample_step_s: 60.0,
        rf_propagation: RfPropagationConfig::FreeSpaceOnly,
        central_mu_km3_s2: MU_KM3_S2,
        modem: None,
    };

    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let series = LinkAnalysisService::compute(request, ctx).expect("compute succeeds");
    assert_eq!(series.len(), 11, "60 s grid over [0, 600] s");

    for (i, sample) in series.samples.iter().enumerate() {
        let theta = n_rad_s * (60.0 * i as f64);
        let (s, c) = theta.sin_cos();
        let rho = (R0_KM * R0_KM + R_FIXED_KM * R_FIXED_KM - 2.0 * R0_KM * R_FIXED_KM * c).sqrt();
        let rho_dot = R0_KM * R_FIXED_KM * n_rad_s * s / rho;
        let rho_ddot = (R0_KM * R_FIXED_KM * n_rad_s * n_rad_s * c - rho_dot * rho_dot) / rho;
        let expected_shift_hz = -(SC_FREQUENCY_HZ * rho_dot * 1000.0 / 299_792_458.0);
        let expected_rate_hz_s = -(SC_FREQUENCY_HZ * rho_ddot * 1000.0 / 299_792_458.0);

        if i == 0 {
            assert_eq!(
                sample.doppler_hz.to_bits(),
                0.0_f64.to_bits(),
                "shift at theta 0 must be exactly +0.0"
            );
        } else {
            let rel = ((sample.doppler_hz - expected_shift_hz) / expected_shift_hz).abs();
            assert!(
                rel <= 1e-9,
                "sample {i}: shift {} vs trig {expected_shift_hz}, relative error {rel}",
                sample.doppler_hz
            );
        }
        let rel = ((sample.doppler_rate_hz_s - expected_rate_hz_s) / expected_rate_hz_s).abs();
        assert!(
            rel <= 1e-9,
            "sample {i}: rate {} vs trig {expected_rate_hz_s}, relative error {rel}",
            sample.doppler_rate_hz_s
        );
    }
}

// ---------------------------------------------------------------------------
// (5) ACM ladder walk + public-API recompute
// ---------------------------------------------------------------------------

/// ACM ladder walk over the tuned pass (4-rung DVB-S2 ladder, hysteresis
/// up 3.0 / down -1.0 dB): the selected ladder index at the TCA sample
/// (t = 600 s, range 1000 km) is STRICTLY GREATER than at the first
/// above-mask sample (the 10 dB C/N0 swing walks the ladder up); every
/// `achieved_info_rate_bps` BIT-EQUALS the public-API recompute
/// (`ber_for_modcod` + `frame_error_rate` at the selected MODCOD's Eb/N0
/// derived from an in-test `budget.evaluate`; `to_bits`, tolerance 0);
/// and every selected id belongs to the configured ladder.
#[test]
fn acm_ladder_walks_up_and_matches_public_recompute() {
    let symbol_rate_hz = tuned_symbol_rate_hz();
    let budget = flyby_budget();
    let result = compute_contacts(
        flyby_contact_request(flyby_closure_threshold_db(), Some(tuned_modem_config())),
        &[],
    );
    assert_eq!(result.series.len(), 21, "60 s grid over [0, 1200] s");

    let ladder_index = |id: &str| -> usize {
        MODEM_LADDER_IDS
            .iter()
            .position(|entry| *entry == id)
            .unwrap_or_else(|| panic!("selected id '{id}' must come from the configured ladder"))
    };

    for (i, sample) in result.series.iter().enumerate() {
        let id = sample.selected_modcod.expect("modem id present");
        // Ladder membership (panics inside ladder_index when absent).
        let _ = ladder_index(id);

        // In-test recompute through the PUBLIC modem API: the service's
        // C/N0 at this range (FreeSpaceOnly = ideal_free_space, bit-exact)
        // minus db(Rs * efficiency) is the selected rung's Eb/N0.
        let entry = ModCodRegistry::find(id).expect("embedded table entry");
        let link_sample = LinkSample::ideal_free_space(sample.range_km)
            .expect("computed range must make a valid free-space sample");
        let cn0_dbhz = budget
            .evaluate(&link_sample)
            .expect("valid free-space budget evaluation")
            .cn0_dbhz;
        let ebn0_db = cn0_dbhz - db(symbol_rate_hz * entry.spectral_efficiency_bits_hz);
        let fer = frame_error_rate(ber_for_modcod(entry, ebn0_db), entry.frame_bits);
        let expected_bps = symbol_rate_hz * entry.spectral_efficiency_bits_hz * (1.0 - fer);
        let achieved_bps = sample
            .achieved_info_rate_bps
            .expect("achieved rate present");
        assert_eq!(
            achieved_bps.to_bits(),
            expected_bps.to_bits(),
            "sample {i}: achieved {achieved_bps} vs public recompute {expected_bps} \
             (to_bits, tolerance 0)"
        );
    }

    // Ladder walk: strictly less robust (higher index) at TCA than at the
    // first above-mask sample.
    let first_above_mask = result
        .series
        .iter()
        .find(|s| s.above_min_elevation)
        .expect("the pass must rise above the mask");
    let tca_sample = result
        .series
        .iter()
        .find(|s| s.t_et_s == 600.0)
        .expect("the TCA sample sits on the grid");
    let idx_first = ladder_index(first_above_mask.selected_modcod.expect("id present"));
    let idx_tca = ladder_index(tca_sample.selected_modcod.expect("id present"));
    assert!(
        idx_tca > idx_first,
        "the ladder must walk up toward TCA: index {idx_tca} at TCA vs {idx_first} at the \
         first above-mask sample (t = {} s)",
        first_above_mask.t_et_s
    );
}

// ---------------------------------------------------------------------------
// (6) Determinism
// ---------------------------------------------------------------------------

/// All nine f64 series columns plus the achieved-rate column, as bits.
fn sample_bits(sample: &native_core::comms::ContactSamplePoint) -> [Option<u64>; 10] {
    [
        Some(sample.t_et_s.to_bits()),
        Some(sample.azimuth_rad.to_bits()),
        Some(sample.elevation_rad.to_bits()),
        Some(sample.range_km.to_bits()),
        Some(sample.range_rate_km_s.to_bits()),
        Some(sample.doppler_hz.to_bits()),
        Some(sample.doppler_rate_hz_s.to_bits()),
        Some(sample.margin_db.to_bits()),
        Some(sample.atmospheric_db.to_bits()),
        sample.achieved_info_rate_bps.map(f64::to_bits),
    ]
}

/// MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): two identical
/// modem-plus-tracking contact runs are bit-identical across ALL f64
/// series columns — including the new `doppler_rate_hz_s` and
/// `achieved_info_rate_bps` — with identical `selected_modcod` sequences
/// and identical window epochs (no RNG anywhere in C4).
#[test]
fn milestone_modem_tracking_runs_bit_identical() {
    let run = || {
        // The shift bound binds (clips to t in [450, 750] s); the rate
        // bound is set just above the flyby's TCA maximum
        // (rho_ddot_max = 0.025 km/s^2), so it participates without
        // emptying the pass — the [450, 750] shift window and the
        // (450, 750) rate exclusion are complementary on this geometry.
        let constraint = DopplerTrackableConstraint::new(
            SC_FREQUENCY_HZ,
            TrackingLimits {
                max_abs_doppler_hz: Some(shift_limit_hz()),
                max_abs_doppler_rate_hz_s: Some(
                    SC_FREQUENCY_HZ * km_to_m(0.03) / SPEED_OF_LIGHT_M_S,
                ),
            },
        )
        .expect("constraint builds");
        compute_contacts(
            flyby_contact_request(flyby_closure_threshold_db(), Some(tuned_modem_config())),
            &[&constraint],
        )
    };
    let first = run();
    let second = run();

    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
        assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
        assert_eq!(
            a.selected_modcod, b.selected_modcod,
            "series sample {i} selected_modcod differs"
        );
    }

    assert_eq!(first.windows.len(), second.windows.len());
    assert!(
        !first.windows.is_empty(),
        "the tracking-gated tuned pass must still have windows"
    );
    for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
        assert_eq!(window_bits(a), window_bits(b), "window {i} differs");
        assert_eq!(a.observer_id(), b.observer_id(), "window {i} observer id");
        assert_eq!(a.target_id(), b.target_id(), "window {i} target id");
    }
}
