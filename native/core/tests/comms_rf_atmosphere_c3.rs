//! C3 atmospheric RF propagation public-API integration tests.
//!
//! OWNER: c3-docs-validation-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C3 packages (`environment::rf` — the factory,
//! config enum, models, and the pub `gaseous`/`rain` math modules) and
//! their composition with the C1/C2 comms surfaces (`LinkAnalysisService`,
//! `ContactService`, `LinkClosureConstraint`).
//!
//! FROZEN conventions under test: all dB math lives in the single home
//! `comms/link/units.rs`; `margin_db = achieved - required`; the access
//! switching function is `g = closure_threshold_db - margin_db` with
//! `g < 0` = access; atmospheric loss has ONE home, `environment/rf`,
//! with the documented 5 degree elevation validity floor
//! (`ELEVATION_VALIDITY_FLOOR_RAD`) — the cosecant slant scaling is
//! clamped flat below it and the attenuation is always finite and at
//! least 0.0; the `LinkSample` seam is unchanged (C3 supplies
//! `atmospheric_db` per sample; the IdealPointing angles stay 0.0, the C9
//! seam); time is TDB `et` seconds past J2000 everywhere; everything is
//! fully deterministic (no RNG) — bit-identical replay is a test
//! invariant.
//!
//! The service-level tests define a local identity-`sxform` `SpiceBackend`
//! mock (the `comms_contacts_c2.rs` idiom) so ECEF equals J2000 and the
//! flyby geometry has closed-form oracles.

use std::f64::consts::FRAC_PI_2;

use native_core::{
    analysis::{
        access::{AccessConfig, AccessWindow},
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, ContactResult, ContactSamplePoint, ContactService, GainPattern,
        GroundTerminalSpec, LinkAnalysisService, LinkBudget, LinkBudgetRequest,
        LinkClosureConstraint, LinkDirection,
        link::{
            LinkBudgetSeries,
            budget::{LinkSample, fspl_db},
        },
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::{
            ELEVATION_VALIDITY_FLOOR_RAD, RainPolarization, RfPropagationConfig,
            build_rf_propagation, gaseous,
            rain::{rain_coefficients, rain_specific_attenuation_db_km},
        },
        spice::SpiceBackend,
    },
    mission::comms::{
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (copied from tests/comms_contacts_c2.rs, per-file idiom)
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
/// J2000, the rotation rate is zero, and every geometric quantity has a
/// closed-form oracle. `spkezr` stays unreachable (earth-to-earth frame
/// hops never translate).
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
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
// RF propagation configs (the fixed C3 test parameters)
// ---------------------------------------------------------------------------

/// Water-vapor density shared by every gaseous case, g/m^3 (the ITU
/// reference atmosphere / DSN 810-005 humidity class).
const WATER_VAPOR_DENSITY_G_M3: f64 = 7.5;

/// Gaseous-only `ItuAnalytic` config: rain rate 0.0 means the rain term is
/// exactly 0.0 (zero rain = zero rain loss), so the model output IS the
/// gaseous slant attenuation.
fn gaseous_only_config() -> RfPropagationConfig {
    RfPropagationConfig::ItuAnalytic {
        water_vapor_density_g_m3: WATER_VAPOR_DENSITY_G_M3,
        rain_rate_mm_h: 0.0,
        rain_exceedance_percent: 0.01,
        rain_height_km: 4.0,
        rain_polarization: RainPolarization::Circular,
    }
}

/// The full C3 `ItuAnalytic` test configuration (water vapor 7.5 g/m^3,
/// rain 25.0 mm/h at 0.01 percent exceedance, 4.0 km rain height,
/// circular polarization).
fn itu_config() -> RfPropagationConfig {
    RfPropagationConfig::ItuAnalytic {
        water_vapor_density_g_m3: WATER_VAPOR_DENSITY_G_M3,
        rain_rate_mm_h: 25.0,
        rain_exceedance_percent: 0.01,
        rain_height_km: 4.0,
        rain_polarization: RainPolarization::Circular,
    }
}

// ---------------------------------------------------------------------------
// Ground terminal + spacecraft chain + flyby fixtures
// (copied from tests/comms_contacts_c2.rs, per-file idiom)
// ---------------------------------------------------------------------------

/// Downlink carrier frequency, Hz (spacecraft transmitter).
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Registry Earth radius, km (station body radius default).
const R_EARTH_KM: f64 = 6378.137;

/// Flyby geometry: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with the spacecraft
/// x pinned `FLYBY_ALT_KM` above the station under the identity rotation.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;
const FLYBY_ALT_KM: f64 = 1000.0;

/// Information bit rate, bit/s, and baseline required Eb/N0, dB.
const BIT_RATE_BPS: f64 = 2.0e6;
const REQUIRED_EBN0_DB: f64 = 4.4;

fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad,
    }
}

/// Ground terminal at (0, 0) with a 30 deg elevation mask: 60 dBi Gaussian
/// dish, 100 K temperature-path receiver, zero rx line loss.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0).with_min_elevation_deg(30.0);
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

/// Earth-centered J2000 trajectory with a knot every 60 s of
/// `[0, t_end_s]` holding the given per-knot state closure (linear
/// resampling reproduces a linear path exactly, and every 60 s grid
/// sample hits a knot bit-for-bit).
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

/// Straight-line flyby over [0, 1200] s: position
/// `[7378.137, y0 + vy*t, 0]` km, velocity `[0, vy, 0]` km/s. Under the
/// identity rotation the station ECEF is `[6378.137, 0, 0]`, so
/// `range = sqrt(1000^2 + y^2)` and `elevation = asin(1000/range)` —
/// every sample is above the horizon (18.4 deg at the ends, 90 deg at
/// t = 600 s).
fn flyby_trajectory() -> Trajectory {
    knotted_trajectory(1200.0, |t| {
        [
            // 1000.0 is an exact multiple of the f64 ulp at this magnitude,
            // so this sum is 6378.137 + 1000 km with NO extra rounding.
            R_EARTH_KM + FLYBY_ALT_KM,
            FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
            0.0,
            0.0,
            FLYBY_VY_KM_S,
            0.0,
        ]
    })
}

/// Spacecraft pinned at [7378.137, 0, 0] km over [0, 600] s (1000 km above
/// the sub-station point under the identity rotation): the overhead
/// fixture, constant range 1000 km, elevation pi/2 at every sample.
fn overhead_trajectory() -> Trajectory {
    knotted_trajectory(600.0, |_| {
        [R_EARTH_KM + FLYBY_ALT_KM, 0.0, 0.0, 0.0, 0.0, 7.5]
    })
}

/// The budget the service resolves for this downlink, rebuilt from the
/// same public chain parameters (`LinkBudget::from_ends` delegates to
/// `new`, so the margin function is identical).
fn flyby_budget(required_ebn0_db: f64) -> LinkBudget {
    LinkBudget::new(
        SC_FREQUENCY_HZ,
        20.0, // spacecraft tx power, W
        1.5,  // spacecraft tx line loss, dB
        gaussian(40.0, 0.02),
        Polarization::Rhcp,
        gaussian(60.0, 0.01),
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
        0.0, // ground rx line loss, dB
        BIT_RATE_BPS,
        required_ebn0_db,
    )
    .expect("flyby budget builds")
}

/// `M0 = margin_db + fspl_db` of any evaluated breakdown (constant in
/// range under IdealPointing): `margin(r) >= T` iff `r <= r_star` with
/// `fspl_db(r_star, f) = M0 - T`.
fn m0_of(budget: &LinkBudget) -> f64 {
    let probe = budget.evaluate(&LinkSample::ideal_free_space(1000.0));
    probe.margin_db + probe.fspl_db
}

/// Required Eb/N0 tuned so the FREE-SPACE `margin(1500 km) = 0`: at
/// closure threshold 0 dB the free-space link closes iff range <=
/// 1500 km, making the link gate strictly binding inside the 30 deg
/// elevation window (whose edge range is 2000 km).
fn tuned_required_ebn0_db() -> f64 {
    let budget = flyby_budget(REQUIRED_EBN0_DB);
    REQUIRED_EBN0_DB + (m0_of(&budget) - fspl_db(1500.0, budget.frequency_hz()))
}

/// Link request over the given trajectory/span with the given required
/// Eb/N0 and RF propagation config.
fn link_request(
    trajectory: Trajectory,
    time_span: (f64, f64),
    required_ebn0_db: f64,
    rf_propagation: RfPropagationConfig,
) -> LinkBudgetRequest {
    LinkBudgetRequest {
        trajectory,
        terminal: ground_terminal(),
        spacecraft_comms: spacecraft_subsystem(),
        direction: LinkDirection::Downlink,
        transmitter: "sc-tx".to_string(),
        receiver: "gs-rx".to_string(),
        bit_rate_bps: BIT_RATE_BPS,
        required_ebn0_db,
        time_span,
        sample_step_s: 60.0,
        rf_propagation,
        central_mu_km3_s2: 0.0,
        modem: None,
    }
}

/// Flyby link request (the tuned-binding fixture) with the given RF model.
fn flyby_link_request(rf_propagation: RfPropagationConfig) -> LinkBudgetRequest {
    link_request(
        flyby_trajectory(),
        (0.0, 1200.0),
        tuned_required_ebn0_db(),
        rf_propagation,
    )
}

/// Contact request over the tuned-binding flyby fixture.
fn flyby_contact_request(
    closure_threshold_db: f64,
    rf_propagation: RfPropagationConfig,
) -> ContactRequest {
    ContactRequest {
        link: flyby_link_request(rf_propagation),
        closure_threshold_db,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// Run a link-budget pass with a fresh identity-rotation context.
fn compute_link_series(request: LinkBudgetRequest) -> LinkBudgetSeries {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    LinkAnalysisService::compute(request, ctx).expect("link compute succeeds")
}

/// Run a contact search with a fresh identity-rotation context.
fn compute_contacts(request: ContactRequest) -> ContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    ContactService::compute(request, &[], ctx).expect("contact compute succeeds")
}

/// Sum of window durations, seconds.
fn total_duration_s(windows: &[AccessWindow]) -> f64 {
    windows.iter().map(|w| w.duration_s).sum()
}

// ---------------------------------------------------------------------------
// environment/rf public-surface tests (factory + pub math modules)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (published anchors, 0.1 dB class brackets
/// enforced): zenith gaseous attenuation through the PUBLIC
/// `build_rf_propagation` factory (gaseous-only `ItuAnalytic`, rain rate
/// 0.0) brackets published reference values at water-vapor density
/// 7.5 g/m^3, with every bracket at most 0.12 dB wide (the plan's
/// 0.1 dB class oracle; independently pinned exact values live in the
/// `environment/rf/gaseous` unit tests).
///
/// Anchors: DSN 810-005 (module 105, atmospheric attenuation) gives the
/// ~0.03-0.04 dB zenith class at S-band (2.295 GHz) and the ~0.05 dB
/// class at X-band (8.420 GHz) for Goldstone-like humidity; the
/// 22.235 GHz case sits ON the ITU-R P.676 water-vapor resonance line
/// (the 22.235 GHz line of the P.676 spectroscopy), literature class
/// 0.5-0.6 dB zenith at rho = 7.5 g/m^3 (e.g. Ippolito ch. 8). The model
/// zenith value also bit-equals the pub gaseous single-home zenith
/// function (rain 0.0 adds exactly +0.0).
#[test]
fn gaseous_published_anchors_public_api() {
    let model = build_rf_propagation(&gaseous_only_config()).expect("gaseous-only model builds");

    // (frequency Hz, bracket lo dB, bracket hi dB, label) — every
    // bracket is at most 0.12 dB wide (the plan's 0.1 dB class oracle).
    let anchors = [
        (2.295e9, 0.030, 0.042, "S-band 2.295 GHz (DSN 810-005)"),
        (8.420e9, 0.040, 0.056, "X-band 8.420 GHz (DSN 810-005)"),
        (22.235e9, 0.48, 0.60, "22.235 GHz (P.676 water line)"),
    ];
    for (frequency_hz, lo_db, hi_db, label) in anchors {
        let zenith_db = model.attenuation_db(frequency_hz, FRAC_PI_2);
        assert!(
            (lo_db..=hi_db).contains(&zenith_db),
            "{label}: zenith {zenith_db} dB outside [{lo_db}, {hi_db}]",
        );
        // The factory model at zenith IS the pub gaseous single home:
        // slant at pi/2 divides by sin(pi/2) = 1.0 exactly and the zero
        // rain term adds exactly +0.0 (both bit identities).
        let expected_db =
            gaseous::gaseous_zenith_attenuation_db(frequency_hz, WATER_VAPOR_DENSITY_G_M3);
        assert_eq!(
            zenith_db.to_bits(),
            expected_db.to_bits(),
            "{label}: model zenith {zenith_db} dB vs gaseous single home {expected_db} dB",
        );
    }
}

/// MILESTONE KEY TEST (secant scaling): through the PUBLIC factory model
/// (gaseous-only), `attenuation(el) * sin(el)` recovers the zenith value
/// within 1e-12 relative for el in {10, 30, 60, 90} degrees (bit-equal at
/// 90: sin(pi/2) = 1.0 exactly), and below the 5 degree validity floor
/// the clamp is FLAT: attenuation at el = 0 and at el = -0.2 rad
/// bit-equals attenuation at exactly `ELEVATION_VALIDITY_FLOOR_RAD`.
#[test]
fn cosecant_scaling_via_model() {
    let model = build_rf_propagation(&gaseous_only_config()).expect("gaseous-only model builds");
    let frequency_hz = 8.425e9;

    let zenith_db = model.attenuation_db(frequency_hz, FRAC_PI_2);
    assert!(zenith_db > 0.0, "zenith attenuation must be positive");

    for el_deg in [10.0_f64, 30.0, 60.0, 90.0] {
        let el_rad = el_deg.to_radians();
        let slant_db = model.attenuation_db(frequency_hz, el_rad);
        let recovered_db = slant_db * el_rad.sin();
        if el_deg == 90.0 {
            // sin(pi/2) is exactly 1.0 in f64: multiplication is a bit
            // identity, so the recovered value bit-equals zenith.
            assert_eq!(
                recovered_db.to_bits(),
                zenith_db.to_bits(),
                "90 deg: slant * sin must bit-equal zenith",
            );
        } else {
            let rel = ((recovered_db - zenith_db) / zenith_db).abs();
            assert!(
                rel <= 1e-12,
                "{el_deg} deg: slant * sin = {recovered_db} dB vs zenith {zenith_db} dB, \
                 relative error {rel}",
            );
        }
    }

    // Flat clamp below the documented validity floor (bit-exact).
    let at_floor_db = model.attenuation_db(frequency_hz, ELEVATION_VALIDITY_FLOOR_RAD);
    for el_rad in [0.0, -0.2] {
        let below_db = model.attenuation_db(frequency_hz, el_rad);
        assert_eq!(
            below_db.to_bits(),
            at_floor_db.to_bits(),
            "el {el_rad} rad must bit-equal the floor value {at_floor_db} dB",
        );
    }
}

/// MILESTONE KEY TEST (k R^alpha closed form): through the pub module
/// functions `environment::rf::rain::{rain_coefficients,
/// rain_specific_attenuation_db_km}`, the specific attenuation equals the
/// raw in-test recompute `k * R^alpha` within 1e-12 relative at
/// {8.425, 12.0, 20.0} GHz for R in {12.5, 42.0} mm/h across all three
/// polarizations, and the classic published anchor — 12 GHz, horizontal,
/// 42 mm/h — lands in [1.9, 2.1] dB/km (~2 dB/km in the ITU-R P.618 /
/// Ippolito worked examples; the 0.1 dB class agreement is enforced by
/// the bracket, and independently pinned exact values live in the
/// `environment/rf/rain` unit tests).
#[test]
fn rain_k_r_alpha_public_api() {
    let polarizations = [
        RainPolarization::Horizontal,
        RainPolarization::Vertical,
        RainPolarization::Circular,
    ];
    for f_ghz in [8.425_f64, 12.0, 20.0] {
        let frequency_hz = f_ghz * 1.0e9;
        for rain_rate_mm_h in [12.5_f64, 42.0] {
            for pol in polarizations {
                let (k, alpha) = rain_coefficients(frequency_hz, pol);
                let expected = k * rain_rate_mm_h.powf(alpha);
                let actual = rain_specific_attenuation_db_km(frequency_hz, rain_rate_mm_h, pol);
                let rel = ((actual - expected) / expected).abs();
                assert!(
                    rel <= 1e-12,
                    "gamma_R at {f_ghz} GHz, R {rain_rate_mm_h} mm/h, {pol:?}: \
                     {actual} vs k R^alpha {expected}, relative error {rel}",
                );
            }
        }
    }

    // Published anchor (ITU-R P.618 / Ippolito worked examples), 0.1 dB
    // class bracket around the ~2 dB/km worked value.
    let anchor_db_km = rain_specific_attenuation_db_km(12.0e9, 42.0, RainPolarization::Horizontal);
    assert!(
        (1.9..=2.1).contains(&anchor_db_km),
        "12 GHz / horizontal / 42 mm/h anchor: {anchor_db_km} dB/km outside [1.9, 2.1]",
    );
}

/// The C3 carrier-validity guard through the PUBLIC request surface: a
/// downlink whose spacecraft transmitter carrier lies outside the
/// `ItuAnalytic` frequency-validity windows fails `validate` loudly
/// (94 GHz W-band violates the gaseous [1, 57] GHz window; 45 GHz
/// violates the rain [1, 40] GHz window while rain is active), while
/// the same carriers stay accepted under `FreeSpaceOnly` and a 45 GHz
/// gaseous-only (rain rate 0.0) request stays accepted too — the loud
/// half of the loud-validate/fail-soft split now covers the carrier.
#[test]
fn itu_carrier_outside_validity_window_rejected() {
    use native_core::runtime::validation::Validatable;

    let subsystem_at = |frequency_hz: f64| {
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
                TransmitterSpec::new("sc-tx", frequency_hz, 20.0, 1.5, "hga")
                    .expect("spacecraft transmitter builds"),
            ])
            .expect("transmitters validate")
    };
    let request_at = |frequency_hz: f64, rf_propagation: RfPropagationConfig| {
        let mut request = link_request(
            overhead_trajectory(),
            (0.0, 600.0),
            REQUIRED_EBN0_DB,
            rf_propagation,
        );
        request.spacecraft_comms = subsystem_at(frequency_hz);
        request
    };

    // (carrier Hz, config, expected message fragment)
    let rejected = [
        (94.0e9, itu_config(), "gaseous model validity window"),
        (
            94.0e9,
            gaseous_only_config(),
            "gaseous model validity window",
        ),
        (45.0e9, itu_config(), "rain model validity window"),
    ];
    for (frequency_hz, config, needle) in rejected {
        let err = request_at(frequency_hz, config)
            .validate()
            .map(|_| ())
            .expect_err("out-of-window carrier must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "carrier {frequency_hz} Hz: message '{msg}' should contain '{needle}'",
        );
    }

    // Accepted: gaseous-only 45 GHz (inside [1, 57], rain inactive) and
    // FreeSpaceOnly at both carriers (no atmospheric fit).
    request_at(45.0e9, gaseous_only_config())
        .validate()
        .expect("gaseous-only 45 GHz carrier validates");
    for frequency_hz in [45.0e9, 94.0e9] {
        request_at(frequency_hz, RfPropagationConfig::FreeSpaceOnly)
            .validate()
            .expect("free-space carrier validates");
    }
}

// ---------------------------------------------------------------------------
// C1/C2 chain composition tests (public services)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (FreeSpaceOnly C1 golden regression; plan tolerance
/// 1e-12, achieved bit-exact): `LinkAnalysisService` with
/// `rf_propagation = FreeSpaceOnly` over the overhead fixture (and the
/// flyby, which sweeps range) yields, at EVERY sample,
/// `breakdown.atmospheric_db` bit-equal to 0.0 and `margin_db` bit-equal
/// to the in-test recompute
/// `budget.evaluate(LinkSample::ideal_free_space(range)).margin_db` —
/// the C1 golden free-space budget path is unchanged.
#[test]
fn free_space_only_c1_golden_regression() {
    let budget = flyby_budget(REQUIRED_EBN0_DB);
    let cases = [
        (
            "overhead",
            link_request(
                overhead_trajectory(),
                (0.0, 600.0),
                REQUIRED_EBN0_DB,
                RfPropagationConfig::FreeSpaceOnly,
            ),
            11usize,
        ),
        (
            "flyby",
            link_request(
                flyby_trajectory(),
                (0.0, 1200.0),
                REQUIRED_EBN0_DB,
                RfPropagationConfig::FreeSpaceOnly,
            ),
            21usize,
        ),
    ];
    for (label, request, expected_len) in cases {
        let series = compute_link_series(request);
        assert_eq!(series.len(), expected_len, "{label}: sample count");
        for (i, sample) in series.samples.iter().enumerate() {
            assert_eq!(
                sample.breakdown.atmospheric_db.to_bits(),
                0.0_f64.to_bits(),
                "{label} sample {i}: atmospheric term must be exactly +0.0",
            );
            let expected_margin_db = budget
                .evaluate(&LinkSample::ideal_free_space(sample.range_km))
                .margin_db;
            assert_eq!(
                sample.breakdown.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "{label} sample {i}: margin {} dB vs C1 recompute {expected_margin_db} dB",
                sample.breakdown.margin_db,
            );
        }
    }
}

/// MILESTONE KEY TEST (atmosphere subset property): `ContactService` on
/// the tuned-binding flyby fixture, `FreeSpaceOnly` vs `ItuAnalytic`
/// (water 7.5 g/m^3, rain 25.0 mm/h, exceedance 0.01 percent, height
/// 4.0 km, circular), thresholds {-1e6 (gate never binds), 0.0
/// (tuned-binding: the free-space link closes exactly at range <=
/// 1500 km), +3.0 dB}: every atmosphere window is contained in some
/// free-space window within 1e-6 s; the total atmosphere duration never
/// exceeds the free-space total (1e-9 s slack); at least one threshold
/// strictly shrinks the total by more than 0.5 s (non-vacuous, asserted
/// via flag).
#[test]
fn atmosphere_contacts_subset_property() {
    let mut saw_strict_shrink = false;
    for threshold_db in [-1.0e6, 0.0, 3.0] {
        let free = compute_contacts(flyby_contact_request(
            threshold_db,
            RfPropagationConfig::FreeSpaceOnly,
        ));
        let atmo = compute_contacts(flyby_contact_request(threshold_db, itu_config()));

        for window in &atmo.windows {
            assert!(
                free.windows.iter().any(|f| {
                    window.start_epoch_et >= f.start_epoch_et - 1e-6
                        && window.end_epoch_et <= f.end_epoch_et + 1e-6
                }),
                "threshold {threshold_db} dB: atmosphere window [{}, {}] is not contained \
                 in any free-space window",
                window.start_epoch_et,
                window.end_epoch_et,
            );
        }

        let free_total_s = total_duration_s(&free.windows);
        let atmo_total_s = total_duration_s(&atmo.windows);
        assert!(
            atmo_total_s <= free_total_s + 1e-9,
            "threshold {threshold_db} dB: atmosphere total {atmo_total_s} s exceeds \
             free-space total {free_total_s} s",
        );
        if free_total_s - atmo_total_s > 0.5 {
            saw_strict_shrink = true;
        }
    }
    assert!(
        saw_strict_shrink,
        "no threshold strictly shrank the contact windows by more than 0.5 s",
    );
}

/// Margin-drop identity through the public `LinkAnalysisService`: two
/// requests identical except for `rf_propagation` (`FreeSpaceOnly` vs the
/// fixed `ItuAnalytic`) evaluated at identical instants — the geometry
/// columns are bit-identical, the per-sample margin difference equals the
/// `ItuAnalytic` sample's reported `atmospheric_db` within 1e-12
/// absolute, and that reported value bit-equals the public factory
/// model's recompute at (budget frequency, sample elevation). Also guards
/// the pub `LinkClosureConstraint::with_rf_propagation` builder and
/// `rf_propagation` getter round-trip.
#[test]
fn margin_drop_equals_pattern_attenuation() {
    let free = compute_link_series(flyby_link_request(RfPropagationConfig::FreeSpaceOnly));
    let atmo = compute_link_series(flyby_link_request(itu_config()));
    assert_eq!(free.len(), atmo.len());
    assert!(!atmo.is_empty());

    let budget = flyby_budget(tuned_required_ebn0_db());
    let model = build_rf_propagation(&itu_config()).expect("itu model builds");

    for (i, (f, a)) in free.samples.iter().zip(atmo.samples.iter()).enumerate() {
        // Identical geometry columns (only the chain term differs).
        assert_eq!(f.t_et_s.to_bits(), a.t_et_s.to_bits(), "sample {i} time");
        assert_eq!(
            f.elevation_rad.to_bits(),
            a.elevation_rad.to_bits(),
            "sample {i} elevation",
        );
        assert_eq!(
            f.range_km.to_bits(),
            a.range_km.to_bits(),
            "sample {i} range"
        );

        // Margin drop = the reported atmospheric term (1e-12 absolute).
        let drop_db = f.breakdown.margin_db - a.breakdown.margin_db;
        assert!(
            (drop_db - a.breakdown.atmospheric_db).abs() <= 1e-12,
            "sample {i}: margin drop {drop_db} dB vs atmospheric {} dB",
            a.breakdown.atmospheric_db,
        );

        // The reported term bit-equals the public factory model recompute.
        let expected_db = model.attenuation_db(budget.frequency_hz(), a.elevation_rad);
        assert_eq!(
            a.breakdown.atmospheric_db.to_bits(),
            expected_db.to_bits(),
            "sample {i}: reported {} dB vs factory model {expected_db} dB",
            a.breakdown.atmospheric_db,
        );
    }

    // Pub-surface guard: the C3 constraint builder + getter round-trip.
    let constraint = LinkClosureConstraint::new(budget, 0.0)
        .expect("constraint builds")
        .with_rf_propagation(itu_config())
        .expect("itu constraint builds");
    assert_eq!(constraint.rf_propagation(), itu_config());
}

/// All eight f64 columns of one contact series sample, as bits.
fn sample_bits(sample: &ContactSamplePoint) -> [u64; 8] {
    [
        sample.t_et_s,
        sample.azimuth_rad,
        sample.elevation_rad,
        sample.range_km,
        sample.range_rate_km_s,
        sample.doppler_hz,
        sample.margin_db,
        sample.atmospheric_db,
    ]
    .map(f64::to_bits)
}

/// Determinism invariant with atmosphere: two identical `ItuAnalytic`
/// `ContactService` runs are `to_bits`-identical (tolerance 0) across
/// every f64 series column — including the C3 `atmospheric_db` column —
/// and every window epoch/field (fully deterministic, no RNG anywhere in
/// the C3 chain).
#[test]
fn determinism_bit_identical_replay() {
    let first = compute_contacts(flyby_contact_request(0.0, itu_config()));
    let second = compute_contacts(flyby_contact_request(0.0, itu_config()));

    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
        assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
        assert_eq!(
            a.above_min_elevation, b.above_min_elevation,
            "series sample {i} mask flag differs",
        );
    }

    assert_eq!(first.windows.len(), second.windows.len());
    assert!(!first.windows.is_empty());
    for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
        assert_eq!(
            a.start_epoch_et.to_bits(),
            b.start_epoch_et.to_bits(),
            "window {i} start",
        );
        assert_eq!(
            a.end_epoch_et.to_bits(),
            b.end_epoch_et.to_bits(),
            "window {i} end",
        );
        assert_eq!(
            a.duration_s.to_bits(),
            b.duration_s.to_bits(),
            "window {i} duration",
        );
        assert_eq!(
            a.tca_epoch_et.to_bits(),
            b.tca_epoch_et.to_bits(),
            "window {i} tca epoch",
        );
        assert_eq!(
            a.tca_range_km.to_bits(),
            b.tca_range_km.to_bits(),
            "window {i} tca range",
        );
        assert_eq!(
            a.max_elevation_rad.map(f64::to_bits),
            b.max_elevation_rad.map(f64::to_bits),
            "window {i} max elevation",
        );
        assert_eq!(a.observer_id, b.observer_id, "window {i} observer id");
        assert_eq!(a.target_id, b.target_id, "window {i} target id");
    }
}
