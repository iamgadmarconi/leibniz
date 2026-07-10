//! C10 external-validation fixture: a DSN 810-005-style X-band link
//! budget recomputed term by term through the PUBLIC native-core API,
//! an uplink EIRP cross-check against the published 116 dBW figure, and
//! an analytic contact-window boundary oracle.
//!
//! OWNER: c10-dsn-validation. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, and no source file is
//! modified — the fixture validates the frozen C1/C2 surfaces as-is.
//!
//! FROZEN conventions under test: dB math single home
//! `comms/link/units.rs`; `margin_db = achieved - required`; range stays
//! in km with the ONE named km-to-m conversion inside FSPL; Boltzmann
//! `k = -228.599167173218 dBW/(K*Hz)` from the exact CODATA value
//! `k = 1.380649e-23 J/K`; time is TDB `et` seconds past J2000.
//!
//! SOURCES: the receive figure of merit G/T = 61.0 dB/K is the DSN
//! Telecommunications Link Design Handbook 810-005 module 104
//! representative X-band receive figure for a 70 m antenna at 45 degrees
//! elevation, and EIRP = 116 dBW is the module 101 20 kW X-band uplink
//! figure — the same values already cited by the DSS-14/DSS-43/DSS-63
//! catalog entries in `python/src/leibniz/api/mission/ground_stations.py`.
//! The closed-form antenna gain model is `eta * (pi * D / lambda)^2`
//! (`GainPattern::Parabolic`).
//!
//! Every fixture value lives in a named, unit-suffixed const so the docs
//! package can cite exact reproduction configs.

use core::f64::consts::{FRAC_PI_2, TAU};

use native_core::{
    analysis::{access::AccessConfig, coverage::GroundStationSpec},
    comms::{
        ContactRequest, ContactService, GainPattern, GroundTerminalSpec, LinkBudget,
        LinkBudgetRequest, LinkDirection, link::budget::LinkSample,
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
// Shared physical constants (independent recomputation inputs)
// ---------------------------------------------------------------------------

/// Minus the Boltzmann constant in dBW/(K*Hz): `-10*log10(1.380649e-23)`
/// from the exact CODATA `k`. ADDED in the chain identity below (the
/// production chain subtracts the negative constant).
const MINUS_BOLTZMANN_DBW_PER_K_HZ: f64 = 228.599_167_173_218;

// ---------------------------------------------------------------------------
// TEST A fixture: DSN 810-005-style X-band downlink (spacecraft to 70 m)
// ---------------------------------------------------------------------------

/// Downlink carrier, Hz (deep-space X-band downlink allocation).
const DL_FREQUENCY_HZ: f64 = 8.425e9;
/// Spacecraft transmit RF power, W.
const DL_TX_POWER_W: f64 = 20.0;
/// Spacecraft transmit line loss, dB.
const DL_TX_LINE_LOSS_DB: f64 = 1.0;
/// Spacecraft parabolic dish diameter, m.
const DL_SC_DISH_DIAMETER_M: f64 = 1.5;
/// Spacecraft dish aperture efficiency (dimensionless).
const DL_SC_APERTURE_EFFICIENCY: f64 = 0.55;
/// Ground receive composite figure of merit, dB/K (810-005 module 104
/// representative 70 m X-band figure at 45 degrees elevation).
const DL_G_OVER_T_DB_K: f64 = 61.0;
/// Ground receive line loss, dB (composite G/T already includes it).
const DL_RX_LINE_LOSS_DB: f64 = 0.0;
/// Information bit rate, bit/s.
const DL_BIT_RATE_BPS: f64 = 1.0e7;
/// Required Eb/N0, dB.
const DL_REQUIRED_EBN0_DB: f64 = 2.5;
/// Evaluated slant range, km.
const DL_RANGE_KM: f64 = 2000.0;

// Independently hand-computed expected terms (derived OUTSIDE the code
// under test from c = 299792458.0 m/s, lambda = c/f = 0.035583674540059 m,
// gain = 10*log10(eta*(pi*D/lambda)^2), FSPL = 20*log10(4*pi*d_m*f/c)):
/// `10*log10(20)` dBW.
const EXPECTED_TX_POWER_DBW: f64 = 13.010_299_956_640;
/// `10*log10(0.55*(pi*1.5/lambda)^2)` dBi.
const EXPECTED_TX_GAIN_DBI: f64 = 39.843_433_662_248;
/// `tx_power - line_loss + tx_gain` dBW.
const EXPECTED_EIRP_DBW: f64 = 51.853_733_618_888;
/// `20*log10(4*pi*2.0e6*8.425e9/c)` dB.
const EXPECTED_FSPL_DB: f64 = 176.979_781_326_031;
/// `eirp - fspl - 0 - 0 + 61.0 + 228.599167173218` dB-Hz.
const EXPECTED_CN0_DBHZ: f64 = 164.473_119_466_075;
/// `cn0 - 10*log10(1.0e7)` dB.
const EXPECTED_EBN0_DB: f64 = 94.473_119_466_075;
/// `ebn0 - 2.5` dB (FROZEN sign: margin = achieved - required).
const EXPECTED_MARGIN_DB: f64 = 91.973_119_466_075;

/// Metric `budget_term_abs_db`: the pinned constants above hold to 1e-6 dB
/// absolute because the SAME closed forms are evaluated at full f64
/// precision on both sides; the milestone acceptance bound for
/// documented-budget recomputation (plan C1 oracle) is 0.01 dB. Both
/// statements become validation-matrix rows.
const BUDGET_TERM_ABS_DB: f64 = 1e-6;
/// Chain identities on the returned breakdown (same-op recomputation).
const CHAIN_IDENTITY_ABS_DB: f64 = 1e-12;

// ---------------------------------------------------------------------------
// TEST B fixture: 70 m 20 kW X-band uplink EIRP cross-check
// ---------------------------------------------------------------------------

/// Uplink carrier, Hz (deep-space X-band uplink allocation).
const UL_FREQUENCY_HZ: f64 = 7.15e9;
/// Ground transmit RF power, W (the 810-005 module 101 20 kW figure).
const UL_TX_POWER_W: f64 = 20_000.0;
/// Ground transmit line loss, dB.
const UL_TX_LINE_LOSS_DB: f64 = 0.0;
/// Ground parabolic dish diameter, m (70 m DSN aperture).
const UL_DISH_DIAMETER_M: f64 = 70.0;
/// Fitted illumination efficiency for the 70 m X-band uplink
/// configuration (the eta that reproduces the published 116 dBW EIRP
/// through the closed-form gain model within 0.1 dB).
///
/// CIRCULARITY GUARD: because eta was fitted THROUGH the model under
/// test to the published figure, the EIRP agreement alone cannot detect
/// a systematic gain-model error (the fit would absorb it). The test
/// therefore also (i) pins the free parameter to the physically
/// documented DSN illumination-efficiency band
/// [`UL_APERTURE_EFFICIENCY_BAND`] — bounding any error absorbable at
/// fitting time to the band width, about +0.46/-0.79 dB around 0.72 —
/// and (ii) checks the eta-INDEPENDENT model identity `gain(eta = 1) =
/// 20*log10(pi*D*f/c)` against a raw-f64 recomputation, which any
/// multiplicative gain-model defect (a wrong beam-efficiency factor,
/// a wrong lambda conversion, ...) fails regardless of the fit.
const UL_APERTURE_EFFICIENCY: f64 = 0.72;
/// Physically documented DSN large-reflector illumination-efficiency
/// band (810-005 module 104 X-band figures for the 70 m sit near 0.7;
/// the band brackets published 34/70 m X-band values). BOTH the fitted
/// eta and the eta IMPLIED by the published EIRP through first
/// principles must lie inside it.
const UL_APERTURE_EFFICIENCY_BAND: (f64, f64) = (0.60, 0.80);
/// The PUBLISHED 810-005 module 101 EIRP figure, dBW (external value).
const UL_PUBLISHED_EIRP_DBW: f64 = 116.0;
/// Consistency bound against the published figure, dB (metric
/// `eirp_external_abs_db`): a CONSISTENCY cross-check (the closed-form
/// model with a physically plausible fitted eta reproduces the
/// published figure), NOT an independent external validation of the
/// gain model — see the circularity guard on
/// [`UL_APERTURE_EFFICIENCY`].
const UL_EIRP_EXTERNAL_ABS_DB: f64 = 0.1;
/// Bound on the eta-independent `gain(eta = 1)` model identity, dB.
const UL_UNIT_ETA_GAIN_ABS_DB: f64 = 1e-9;
/// Leibniz-side pinned regression baseline, dBW: with
/// lambda = 0.041929015105 m the closed-form gain is 72.967989995944 dBi
/// and the power term is 43.010299956640 dBW.
const PINNED_UL_EIRP_DBW: f64 = 115.978_289_952_583;
/// Speed of light, m/s (raw-f64 independent recomputation input).
const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;

// ---------------------------------------------------------------------------
// TEST C fixture: analytic circular zenith pass and 10 deg mask boundary
// ---------------------------------------------------------------------------

/// Two-body gravitational parameter, km^3/s^2.
const MU_EARTH_KM3_S2: f64 = 398_600.441_8;
/// Circular orbit radius, km.
const ORBIT_RADIUS_KM: f64 = 7000.0;
/// Spherical body radius, km (station parent body).
const BODY_RADIUS_KM: f64 = 6378.137;
/// Station elevation mask, degrees.
const ELEVATION_MASK_DEG: f64 = 10.0;
/// Trajectory knot spacing, s.
const TRAJECTORY_KNOT_STEP_S: f64 = 10.0;
/// Access/series sampling step, s.
const CONTACT_SAMPLE_STEP_S: f64 = 10.0;
/// Required Eb/N0, dB: hugely negative so the link-closure gate never
/// binds and the contact windows equal the elevation-only windows (the
/// plan C2 equivalence oracle).
const NEVER_BINDING_REQUIRED_EBN0_DB: f64 = -100.0;
/// Closure threshold, dB (link closes iff margin >= threshold).
const CLOSURE_THRESHOLD_DB: f64 = 0.0;
/// Interior Brent tolerance, s: an order tighter than the 1e-3 s
/// milestone metric bound so the boundary assertion measures geometry
/// (trajectory interpolation + constraint math), not root-polish slack.
const CONTACT_BRENT_TOL_S: f64 = 1e-6;
/// In-test bisection tolerance for the closed-form central angle, rad.
const BISECTION_TOL_RAD: f64 = 1e-12;
/// Milestone metric `contact_boundary_abs_s`: window edges against the
/// independently bisected closed form (1e-3 s = the default access-engine
/// Brent tolerance the matrix row documents).
const CONTACT_BOUNDARY_ABS_S: f64 = 1e-3;
/// Duration bound, s (two independently refined edges).
const CONTACT_DURATION_ABS_S: f64 = 2e-3;

/// Leibniz-side PINNED boundary epochs, `et` s — the
/// pending-external-comparison baseline (STK/GMAT access could not be run
/// in this environment; the docs package registers the row). Printed by
/// the test and asserted within the interior Brent tolerance.
const PINNED_WINDOW_START_ET_S: f64 = 2_652.104_208_448_895_4;
const PINNED_WINDOW_END_ET_S: f64 = 3_176.412_429_210_546_6;
/// Regression-pin bound, s (the interior Brent tolerance).
const PINNED_WINDOW_ABS_S: f64 = 1e-6;

// ---------------------------------------------------------------------------
// RF end fixtures (mission spec constructors, single home mission/comms.rs)
// ---------------------------------------------------------------------------

/// Spacecraft dish: 1.5 m parabola, eta 0.55, RHCP.
fn sc_dish_antenna() -> AntennaSpec {
    AntennaSpec::new(
        "sc-hga",
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: DL_SC_DISH_DIAMETER_M,
            aperture_efficiency: DL_SC_APERTURE_EFFICIENCY,
        },
        Polarization::Rhcp,
    )
    .expect("spacecraft antenna builds")
}

/// Spacecraft X-band transmitter: 20 W, 1.0 dB line loss, on `sc-hga`.
fn sc_transmitter() -> TransmitterSpec {
    TransmitterSpec::new(
        "sc-tx",
        DL_FREQUENCY_HZ,
        DL_TX_POWER_W,
        DL_TX_LINE_LOSS_DB,
        "sc-hga",
    )
    .expect("spacecraft transmitter builds")
}

/// Ground dish: 70 m parabola, eta 0.72, RHCP (both ends RHCP so the
/// polarization mismatch is exactly 0.0 dB).
fn ground_dish_antenna() -> AntennaSpec {
    AntennaSpec::new(
        "dss-dish",
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: UL_DISH_DIAMETER_M,
            aperture_efficiency: UL_APERTURE_EFFICIENCY,
        },
        Polarization::Rhcp,
    )
    .expect("ground antenna builds")
}

/// Ground receiver: composite G/T 61.0 dB/K, zero receive line loss.
fn ground_receiver() -> ReceiverSpec {
    ReceiverSpec::new(
        "dss-rx",
        "dss-dish",
        ReceiverNoise::GOverT {
            g_over_t_db_k: DL_G_OVER_T_DB_K,
        },
        DL_RX_LINE_LOSS_DB,
    )
    .expect("ground receiver builds")
}

// ---------------------------------------------------------------------------
// TEST A: per-term downlink budget recomputation
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (metric `budget_term_abs_db`): every term of the
/// evaluated X-band downlink chain matches an independently hand-computed
/// constant within 1e-6 dB absolute, and the chain identities hold on the
/// returned breakdown within 1e-12 dB. Includes a negative control: a
/// 1 km range perturbation must move `fspl_db` (guards against a fixture
/// evaluating a cached constant).
#[test]
fn dsn_810_005_style_xband_downlink_budget_terms() {
    let budget = LinkBudget::from_ends(
        &sc_transmitter(),
        &sc_dish_antenna(),
        &ground_receiver(),
        &ground_dish_antenna(),
        DL_BIT_RATE_BPS,
        DL_REQUIRED_EBN0_DB,
    )
    .expect("downlink budget builds from resolved ends");

    let sample = LinkSample::new(DL_RANGE_KM, 0.0, 0.0, 0.0).expect("valid downlink budget sample");
    let b = budget
        .evaluate(&sample)
        .expect("valid downlink budget evaluation");

    // Echoed inputs pass through exactly.
    assert_eq!(b.frequency_hz, DL_FREQUENCY_HZ);
    assert_eq!(b.bit_rate_bps, DL_BIT_RATE_BPS);
    assert_eq!(b.range_km, DL_RANGE_KM);
    assert_eq!(b.required_ebn0_db, DL_REQUIRED_EBN0_DB);
    assert_eq!(b.atmospheric_db, 0.0);
    assert_eq!(b.rx_line_loss_db, DL_RX_LINE_LOSS_DB);

    // Per-term recomputation, metric budget_term_abs_db: 1e-6 dB absolute
    // against constants derived outside the code under test (the 0.01 dB
    // milestone acceptance bound for documented-budget recomputation —
    // the plan C1 oracle — is thus cleared by four orders of magnitude;
    // both bounds become validation-matrix rows).
    let term_cases = [
        ("tx_power_dbw", b.tx_power_dbw, EXPECTED_TX_POWER_DBW),
        ("tx_line_loss_db", b.tx_line_loss_db, DL_TX_LINE_LOSS_DB),
        ("tx_gain_dbi", b.tx_gain_dbi, EXPECTED_TX_GAIN_DBI),
        ("eirp_dbw", b.eirp_dbw, EXPECTED_EIRP_DBW),
        ("fspl_db", b.fspl_db, EXPECTED_FSPL_DB),
        ("polarization_db", b.polarization_db, 0.0),
        ("g_over_t_db_k", b.g_over_t_db_k, DL_G_OVER_T_DB_K),
        ("cn0_dbhz", b.cn0_dbhz, EXPECTED_CN0_DBHZ),
        ("ebn0_db", b.ebn0_db, EXPECTED_EBN0_DB),
        ("margin_db", b.margin_db, EXPECTED_MARGIN_DB),
    ];
    for (name, got, expected) in term_cases {
        let abs = (got - expected).abs();
        assert!(
            abs <= BUDGET_TERM_ABS_DB,
            "{name}: got {got}, expected {expected}, abs err {abs} dB"
        );
    }

    // Chain identities on the returned breakdown (1e-12 dB).
    let identity_cases = [
        (
            "eirp = tx_power - line_loss + tx_gain",
            b.eirp_dbw,
            b.tx_power_dbw - b.tx_line_loss_db + b.tx_gain_dbi,
        ),
        (
            "cn0 = eirp - fspl - atm - pol + G/T - k",
            b.cn0_dbhz,
            b.eirp_dbw - b.fspl_db - b.atmospheric_db - b.polarization_db
                + b.g_over_t_db_k
                + MINUS_BOLTZMANN_DBW_PER_K_HZ,
        ),
        (
            "ebn0 = cn0 - 10*log10(rate)",
            b.ebn0_db,
            b.cn0_dbhz - 10.0 * DL_BIT_RATE_BPS.log10(),
        ),
        (
            "margin = ebn0 - required",
            b.margin_db,
            b.ebn0_db - DL_REQUIRED_EBN0_DB,
        ),
    ];
    for (name, got, expected) in identity_cases {
        let abs = (got - expected).abs();
        assert!(
            abs <= CHAIN_IDENTITY_ABS_DB,
            "chain identity '{name}': got {got}, expected {expected}, abs err {abs} dB"
        );
    }

    // Negative control: perturbing the range by 1 km must change fspl_db
    // by exactly 20*log10(2001/2000) (raw-f64 independent recomputation),
    // proving the fixture evaluates the live chain, not a cached constant.
    let perturbed_sample =
        LinkSample::new(DL_RANGE_KM + 1.0, 0.0, 0.0, 0.0).expect("valid perturbed budget sample");
    let perturbed = budget
        .evaluate(&perturbed_sample)
        .expect("valid perturbed budget evaluation");
    let fspl_delta_db = perturbed.fspl_db - b.fspl_db;
    let expected_delta_db = 20.0 * ((DL_RANGE_KM + 1.0) / DL_RANGE_KM).log10();
    assert!(
        fspl_delta_db > 1e-3,
        "1 km range perturbation left fspl_db unchanged ({fspl_delta_db} dB)"
    );
    assert!(
        (fspl_delta_db - expected_delta_db).abs() <= 1e-9,
        "fspl delta {fspl_delta_db} dB vs raw-f64 closed form {expected_delta_db} dB"
    );
}

// ---------------------------------------------------------------------------
// TEST B: uplink EIRP cross-check against the published 116 dBW
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (metric `eirp_external_abs_db`): the 70 m 20 kW
/// X-band uplink EIRP recomputed through the public chain lands within
/// 0.1 dB of the PUBLISHED 810-005 module 101 figure of 116 dBW, and
/// equals the Leibniz-side pinned regression baseline within 1e-6 dB.
///
/// Because the aperture efficiency was FITTED to the published figure
/// through the model under test, the EIRP agreement is a CONSISTENCY
/// cross-check plus regression pin, not an independent gain-model
/// validation. Two extra assertions break the circularity (see the
/// [`UL_APERTURE_EFFICIENCY`] guard): the fitted AND the
/// independently implied eta must lie in the physically documented
/// band, and the eta-independent identity `gain(eta = 1) =
/// 20*log10(pi*D*f/c)` must hold against a raw-f64 recomputation.
#[test]
fn dsn_810_005_uplink_eirp_cross_check() {
    // (a) Independent eta anchor — raw f64 first principles, NO code
    // under test: the maximum-theoretical (eta = 1) aperture gain and
    // the eta the PUBLISHED figure implies through it.
    let g_max_dbi = 20.0
        * (core::f64::consts::PI * UL_DISH_DIAMETER_M * UL_FREQUENCY_HZ / SPEED_OF_LIGHT_M_S)
            .log10();
    let p_dbw = 10.0 * UL_TX_POWER_W.log10();
    let implied_eta_db = UL_PUBLISHED_EIRP_DBW - (p_dbw - UL_TX_LINE_LOSS_DB) - g_max_dbi;
    let implied_eta = 10.0_f64.powf(implied_eta_db / 10.0);
    let (eta_lo, eta_hi) = UL_APERTURE_EFFICIENCY_BAND;
    assert!(
        implied_eta >= eta_lo && implied_eta <= eta_hi,
        "eta implied by the published {UL_PUBLISHED_EIRP_DBW} dBW figure is {implied_eta}: \
         outside the physically documented band [{eta_lo}, {eta_hi}] — the published anchor \
         and the first-principles aperture math disagree"
    );
    assert!(
        UL_APERTURE_EFFICIENCY >= eta_lo && UL_APERTURE_EFFICIENCY <= eta_hi,
        "fitted eta {UL_APERTURE_EFFICIENCY} is outside the physically documented band \
         [{eta_lo}, {eta_hi}]: the fit is absorbing a gain-model error instead of \
         representing a plausible illumination efficiency"
    );

    // (b) Eta-INDEPENDENT gain-model identity: at eta = 1 the model
    // under test must reproduce the raw-f64 maximum aperture gain. Any
    // multiplicative defect in the closed-form gain — exactly the class
    // of error the eta fit could silently absorb — fails here.
    let unit_eta_gain_dbi = GainPattern::Parabolic {
        diameter_m: UL_DISH_DIAMETER_M,
        aperture_efficiency: 1.0,
    }
    .gain_dbi(0.0, UL_FREQUENCY_HZ)
    .expect("valid unit-efficiency gain evaluation");
    let unit_eta_abs_db = (unit_eta_gain_dbi - g_max_dbi).abs();
    assert!(
        unit_eta_abs_db <= UL_UNIT_ETA_GAIN_ABS_DB,
        "gain(eta = 1) {unit_eta_gain_dbi} dBi vs the raw-f64 closed form {g_max_dbi} dBi: \
         abs err {unit_eta_abs_db} dB — the parabolic gain model deviates from \
         eta * (pi*D/lambda)^2 independently of the fitted eta"
    );
    let ground_transmitter = TransmitterSpec::new(
        "dss-tx",
        UL_FREQUENCY_HZ,
        UL_TX_POWER_W,
        UL_TX_LINE_LOSS_DB,
        "dss-dish",
    )
    .expect("ground transmitter builds");
    // Spacecraft receiving end: EIRP is the quantity under test, so any
    // valid receiver noise model works (temperature path, 300 K).
    let sc_receiver = ReceiverSpec::new(
        "sc-rx",
        "sc-hga",
        ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
        0.0,
    )
    .expect("spacecraft receiver builds");

    let budget = LinkBudget::from_ends(
        &ground_transmitter,
        &ground_dish_antenna(),
        &sc_receiver,
        &sc_dish_antenna(),
        1.0e5,
        10.0,
    )
    .expect("uplink budget builds from resolved ends");

    // Any finite range: EIRP is range-independent by construction.
    let sample = LinkSample::new(40_000.0, 0.0, 0.0, 0.0).expect("valid uplink budget sample");
    let b = budget
        .evaluate(&sample)
        .expect("valid uplink budget evaluation");

    // Consistency cross-check against the published figure, metric
    // eirp_external_abs_db (regression-pin semantics: eta was fitted to
    // this figure, so agreement is meaningful only TOGETHER WITH the
    // band and unit-eta assertions above).
    let external_abs_db = (b.eirp_dbw - UL_PUBLISHED_EIRP_DBW).abs();
    assert!(
        external_abs_db <= UL_EIRP_EXTERNAL_ABS_DB,
        "uplink EIRP {} dBW vs published {UL_PUBLISHED_EIRP_DBW} dBW: abs err {external_abs_db} \
         dB exceeds {UL_EIRP_EXTERNAL_ABS_DB} dB",
        b.eirp_dbw
    );

    // Leibniz-side regression pin (1e-6 dB).
    let pin_abs_db = (b.eirp_dbw - PINNED_UL_EIRP_DBW).abs();
    assert!(
        pin_abs_db <= BUDGET_TERM_ABS_DB,
        "uplink EIRP {} dBW vs pinned baseline {PINNED_UL_EIRP_DBW} dBW: abs err {pin_abs_db} dB",
        b.eirp_dbw
    );
}

// ---------------------------------------------------------------------------
// TEST C: contact-window boundary against the analytic closed form
// ---------------------------------------------------------------------------

/// Identity-rotation SPICE mock (copied from `comms_contacts_c2.rs`):
/// ECEF equals J2000, zero rotation rate, everything else unreachable.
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
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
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

/// Circular mean motion `n = sqrt(mu/a^3)`, rad/s.
fn mean_motion_rad_s() -> f64 {
    (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM.powi(3)).sqrt()
}

/// Elevation seen from the (lat 0, lon 0) station toward a spacecraft at
/// radius `a` and central angle `psi` from the station zenith, on a
/// spherical body of radius `Re` (independent closed form):
/// `tan(el) = (cos(psi) - Re/a) / sin(psi)`.
fn elevation_rad_at_central_angle(psi_rad: f64) -> f64 {
    ((psi_rad.cos() - BODY_RADIUS_KM / ORBIT_RADIUS_KM) / psi_rad.sin()).atan()
}

/// Solve `elevation(psi_star) = mask` by bisection to 1e-12 rad — the
/// independent in-test recomputation of the contact-boundary central
/// angle. Elevation is strictly decreasing in `psi` on `(0, pi/2]`
/// (`d(el)/d(psi)` has sign `Re/a * cos(psi) - 1 < 0`), so the bracket
/// `[~0, pi/2]` (elevation ~ +pi/2 down to below 0) is valid.
fn bisect_boundary_central_angle_rad() -> f64 {
    let mask_rad = ELEVATION_MASK_DEG.to_radians();
    let mut lo = 1e-9;
    let mut hi = FRAC_PI_2;
    assert!(elevation_rad_at_central_angle(lo) > mask_rad);
    assert!(elevation_rad_at_central_angle(hi) < mask_rad);
    while hi - lo > BISECTION_TOL_RAD {
        let mid = 0.5 * (lo + hi);
        if elevation_rad_at_central_angle(mid) > mask_rad {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Analytic circular equatorial prograde two-body trajectory passing
/// exactly through the station zenith at pass-center time
/// `t_c = period/2`: `r(t) = a*[cos(psi), sin(psi), 0]` km with
/// `psi(t) = n*(t - t_c)`, knots every 10 s covering one orbital period.
/// Exact state derivatives `[v, -n^2 * r]` are supplied so `sample_at`
/// uses cubic Hermite interpolation (resample error O(h^4), about 2.5e-7
/// km at these knots) and the interpolated boundary crossing stays well
/// inside the 1e-3 s metric bound.
fn zenith_pass_trajectory() -> Trajectory {
    let n_rad_s = mean_motion_rad_s();
    let period_s = TAU / n_rad_s;
    let t_center_s = 0.5 * period_s;
    let knot_count = (period_s / TRAJECTORY_KNOT_STEP_S).ceil() as usize;
    let times: Vec<f64> = (0..=knot_count)
        .map(|i| TRAJECTORY_KNOT_STEP_S * i as f64)
        .collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    let mut derivatives = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        let psi = n_rad_s * (t - t_center_s);
        let (s, c) = psi.sin_cos();
        let r = [ORBIT_RADIUS_KM * c, ORBIT_RADIUS_KM * s, 0.0];
        let v = [
            -ORBIT_RADIUS_KM * n_rad_s * s,
            ORBIT_RADIUS_KM * n_rad_s * c,
            0.0,
        ];
        states.extend_from_slice(&[r[0], r[1], r[2], v[0], v[1], v[2]]);
        // d(state)/dt = [v, a] with the two-body a = -mu/r^3 * r = -n^2 r.
        let nn = n_rad_s * n_rad_s;
        derivatives.extend_from_slice(&[v[0], v[1], v[2], -nn * r[0], -nn * r[1], -nn * r[2]]);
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
        Some(derivatives),
    )
    .expect("zenith-pass trajectory builds")
}

/// MILESTONE KEY TEST (metric `contact_boundary_abs_s`): the single
/// contact window over one orbital period matches the closed-form
/// boundary epochs `t_c -+ psi_star/n` (psi_star bisected IN THE TEST to
/// 1e-12 rad) within 1e-3 s, and its duration within 2e-3 s. The RF chain
/// margin is enormous (required Eb/N0 of -100 dB) so link closure never
/// binds: contacts equal elevation-only windows (the plan C2 equivalence
/// oracle).
#[test]
fn contact_boundary_matches_analytic_closed_form() {
    let n_rad_s = mean_motion_rad_s();
    let period_s = TAU / n_rad_s;
    let t_center_s = 0.5 * period_s;

    let station = GroundStationSpec::new(
        "dss-sim",
        0.0,
        0.0,
        0.0,
        ELEVATION_MASK_DEG,
        "earth",
        BODY_RADIUS_KM,
    )
    .expect("test ground station should be valid");
    let terminal = GroundTerminalSpec::new(station)
        .with_antennas(vec![ground_dish_antenna()])
        .expect("ground antennas validate")
        .with_receivers(vec![ground_receiver()])
        .expect("ground receivers validate");
    let spacecraft_comms = CommsSubsystem::new()
        .with_antennas(vec![sc_dish_antenna()])
        .expect("spacecraft antennas validate")
        .with_transmitters(vec![sc_transmitter()])
        .expect("spacecraft transmitters validate");

    let request = ContactRequest {
        link: LinkBudgetRequest {
            trajectory: zenith_pass_trajectory(),
            terminal,
            spacecraft_comms,
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "dss-rx".to_string(),
            bit_rate_bps: DL_BIT_RATE_BPS,
            required_ebn0_db: NEVER_BINDING_REQUIRED_EBN0_DB,
            time_span: (0.0, period_s),
            sample_step_s: CONTACT_SAMPLE_STEP_S,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: MU_EARTH_KM3_S2,
            modem: None,
        },
        closure_threshold_db: CLOSURE_THRESHOLD_DB,
        access_config: AccessConfig {
            brent_tol_s: CONTACT_BRENT_TOL_S,
            ..AccessConfig::default()
        },
        attitude: None,
    };

    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let result = ContactService::compute(request, &[], ctx).expect("contact compute succeeds");

    assert_eq!(
        result.windows.len(),
        1,
        "one zenith pass per orbital period must yield exactly one window, got {}",
        result.windows.len()
    );
    let window = &result.windows[0];

    // Non-vacuous never-binding gate: every above-mask series sample
    // carries an enormous margin (far above the 0 dB closure threshold),
    // so the window edges are shaped by elevation alone.
    let mut above_mask_samples = 0usize;
    for sample in result
        .series
        .iter()
        .filter(|sample| sample.above_min_elevation)
    {
        above_mask_samples += 1;
        assert!(
            sample.margin_db > 100.0,
            "sample at t = {} s: margin {} dB is not enormous — the link gate could bind",
            sample.t_et_s,
            sample.margin_db
        );
    }
    assert!(above_mask_samples > 0, "no series sample cleared the mask");

    // Independent closed form: psi_star bisected in the test, boundary
    // epochs t_c -+ psi_star/n.
    let psi_star_rad = bisect_boundary_central_angle_rad();
    let half_pass_s = psi_star_rad / n_rad_s;
    let expected_start_et_s = t_center_s - half_pass_s;
    let expected_end_et_s = t_center_s + half_pass_s;
    let expected_duration_s = 2.0 * half_pass_s;

    // Print-and-pin: the Leibniz-side baseline pending external
    // comparison (STK/GMAT access could not be run in this environment).
    println!(
        "contact window: start_et_s = {:?}, end_et_s = {:?}, duration_s = {:?} \
         (closed form: {expected_start_et_s:?}, {expected_end_et_s:?}, {expected_duration_s:?})",
        window.start_epoch_et(),
        window.end_epoch_et(),
        window.duration_s()
    );

    let start_abs_s = (window.start_epoch_et() - expected_start_et_s).abs();
    assert!(
        start_abs_s <= CONTACT_BOUNDARY_ABS_S,
        "window start {} vs closed form {expected_start_et_s}: abs err {start_abs_s} s",
        window.start_epoch_et()
    );
    let end_abs_s = (window.end_epoch_et() - expected_end_et_s).abs();
    assert!(
        end_abs_s <= CONTACT_BOUNDARY_ABS_S,
        "window end {} vs closed form {expected_end_et_s}: abs err {end_abs_s} s",
        window.end_epoch_et()
    );
    let duration_abs_s = (window.duration_s() - expected_duration_s).abs();
    assert!(
        duration_abs_s <= CONTACT_DURATION_ABS_S,
        "window duration {} vs closed form {expected_duration_s}: abs err {duration_abs_s} s",
        window.duration_s()
    );

    // Leibniz-side pinned baseline (regression pin at the interior Brent
    // tolerance; pending external comparison — see the pinned consts).
    let start_pin_abs_s = (window.start_epoch_et() - PINNED_WINDOW_START_ET_S).abs();
    assert!(
        start_pin_abs_s <= PINNED_WINDOW_ABS_S,
        "window start {} vs pinned baseline {PINNED_WINDOW_START_ET_S}: abs err {start_pin_abs_s} s",
        window.start_epoch_et()
    );
    let end_pin_abs_s = (window.end_epoch_et() - PINNED_WINDOW_END_ET_S).abs();
    assert!(
        end_pin_abs_s <= PINNED_WINDOW_ABS_S,
        "window end {} vs pinned baseline {PINNED_WINDOW_END_ET_S}: abs err {end_pin_abs_s} s",
        window.end_epoch_et()
    );
}
