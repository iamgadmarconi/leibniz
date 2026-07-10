//! C1 static link-budget public-API integration tests.
//!
//! OWNER: c1-docs-validation-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C1 packages (link-budget chain, polarization
//! mismatch home, pass-evaluation service).
//!
//! FROZEN conventions under test: dB math single home
//! `comms/link/units.rs`; ONE named km-to-m conversion (`km_to_m`) inside
//! FSPL; `margin_db = achieved - required`; the IdealPointing seam
//! (`LinkSample::ideal_free_space` = zero off-boresight at both ends and a
//! 0.0 dB atmospheric placeholder, the injection point for C3 atmospheric
//! loss and C9 attitude-driven angles); and the breakdown-per-term test
//! surface (every chain step is a named `LinkBudgetBreakdown` field).
//!
//! The golden-budget tests are pure domain math: no SPICE backend and no
//! `Context`. Only the service smoke test defines a local `SpiceBackend`
//! mock (the trait at `environment/spice/api.rs:3` is `pub`).

use std::f64::consts::FRAC_PI_2;

use native_core::{
    analysis::coverage::GroundStationSpec,
    comms::{
        GainPattern, GroundTerminalSpec, LinkAnalysisService, LinkBudget, LinkBudgetBreakdown,
        LinkBudgetRequest, LinkDirection,
        link::{
            budget::{LinkSample, fspl_db},
            polarization::CIRCULAR_LINEAR_MISMATCH_LOSS_DB,
            units::{BOLTZMANN_DBW_PER_K_HZ, db},
        },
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
// Shared fixtures
// ---------------------------------------------------------------------------

/// Golden case A carrier frequency, Hz (X-band downlink).
const CASE_A_FREQUENCY_HZ: f64 = 8.425e9;

/// Golden case A spacecraft transmit Gaussian half-power beamwidth, rad.
/// Case A evaluates on boresight (gain = the 27.0 dBi peak regardless of
/// HPBW); `ideal_pointing_seam` reuses this constant at HPBW/2.
const CASE_A_TX_HPBW_RAD: f64 = 0.05;

/// Per-term golden tolerance: 0.01 dB absolute (hand values documented to
/// 4 decimals).
const GOLDEN_TOL_DB: f64 = 0.01;

/// Golden case A: X-band LEO spacecraft into a 34 m DSS-like ground
/// aperture, temperature-path receiver, both ends RHCP.
fn case_a_budget() -> LinkBudget {
    LinkBudget::new(
        CASE_A_FREQUENCY_HZ,
        20.0, // tx power, W
        1.5,  // tx line loss, dB
        GainPattern::Gaussian {
            peak_gain_dbi: 27.0,
            half_power_beamwidth_rad: CASE_A_TX_HPBW_RAD,
        },
        Polarization::Rhcp,
        GainPattern::Parabolic {
            diameter_m: 34.0,
            aperture_efficiency: 0.7,
        },
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 21.0 },
        0.2,   // rx line loss, dB
        1.0e6, // bit rate, bit/s
        4.4,   // required Eb/N0, dB
    )
    .expect("case A budget builds")
}

/// Golden case B: S-band ground transmitter (RHCP Gaussian) into an
/// isotropic linear spacecraft antenna with a composite G/T figure.
fn case_b_budget(rx_line_loss_db: f64) -> LinkBudget {
    LinkBudget::new(
        2.2e9, // frequency, Hz
        100.0, // tx power, W (exactly 20.0 dBW)
        1.0,   // tx line loss, dB
        GainPattern::Gaussian {
            peak_gain_dbi: 15.0,
            half_power_beamwidth_rad: 0.5,
        },
        Polarization::Rhcp,
        GainPattern::Isotropic,
        Polarization::Linear,
        ReceiverNoise::GOverT {
            g_over_t_db_k: -13.0,
        },
        rx_line_loss_db,
        9600.0, // bit rate, bit/s
        9.6,    // required Eb/N0, dB
    )
    .expect("case B budget builds")
}

/// Assert one dB term of a golden breakdown against its documented hand
/// value within the 0.01 dB golden tolerance.
fn assert_db_term(term: &str, actual: f64, documented: f64) {
    assert!(
        (actual - documented).abs() <= GOLDEN_TOL_DB,
        "{term}: got {actual}, hand value {documented}"
    );
}

// ---------------------------------------------------------------------------
// Golden budgets (per-term hand derivations)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: golden case A — X-band LEO to 34 m DSS-like,
/// temperature-path receiver. Every intermediate term of the breakdown is
/// asserted to 0.01 dB against the hand derivation below.
///
/// Hand derivation (c = 299792458 m/s, Boltzmann −228.5992 dBW/(K·Hz)):
///   tx_power_dbw = 10·log10(20)          = 13.0103
///   eirp_dbw     = 13.0103 − 1.5 + 27.0  = 38.5103
///     (Gaussian tx gain on boresight = the 27.0 dBi peak exactly)
///   fspl_db      = 20·log10(4π·d_m·f/c) with d_m = 2.0e6 m:
///     4π·2.0e6 = 2.51327412e7; ×8.425e9 = 2.11743345e17;
///     ÷299792458 = 7.06298973e8; 20·log10 = 20·8.84898907 = 176.9798
///   atmospheric_db = 0.0 exactly (C3 free-space placeholder)
///   polarization_db = 0.0 exactly (RHCP into RHCP)
///   rx_gain_dbi  = 10·log10(0.7·(π·34/λ)²), λ = c/f = 0.0355837 m:
///     π·34 = 106.814150; ÷0.0355837 = 3001.7699; squared = 9.01062e6;
///     ×0.7 = 6.30744e6; 10·log10 = 67.9985
///   g_over_t_db_k = 67.9985 − 0.2 − 10·log10(21)
///                 = 67.9985 − 0.2 − 13.2222 = 54.5764
///   cn0_dbhz     = 38.5103 − 176.9798 − 0.0 − 0.0 + 54.5764 + 228.5992
///                = 144.7060  (Boltzmann −228.599167 subtracted as a
///                  negative constant, i.e. added)
///   ebn0_db      = 144.7060 − 10·log10(1e6) = 144.7060 − 60.0 = 84.7060
///   margin_db    = 84.7060 − 4.4 = 80.3060
#[test]
fn golden_case_a_xband_leo_to_dss_34m() {
    let sample = LinkSample::ideal_free_space(2000.0).expect("valid free-space sample");
    let breakdown = case_a_budget()
        .evaluate(&sample)
        .expect("valid case A budget evaluation");

    // Echoed inputs are exact.
    assert_eq!(breakdown.frequency_hz, 8.425e9);
    assert_eq!(breakdown.bit_rate_bps, 1.0e6);
    assert_eq!(breakdown.range_km, 2000.0);
    assert_eq!(breakdown.tx_off_boresight_rad, 0.0);
    assert_eq!(breakdown.rx_off_boresight_rad, 0.0);
    assert_eq!(breakdown.tx_line_loss_db, 1.5);
    assert_eq!(breakdown.rx_line_loss_db, 0.2);
    assert_eq!(breakdown.required_ebn0_db, 4.4);

    // Zero-loss terms are exact (tolerance 0): the C3 atmospheric
    // placeholder and the RHCP/RHCP polarization match.
    assert_eq!(breakdown.atmospheric_db, 0.0);
    assert_eq!(breakdown.polarization_db, 0.0);

    // Every dB chain term against its documented hand value, 0.01 dB.
    assert_db_term("tx_power_dbw", breakdown.tx_power_dbw, 13.0103);
    assert_db_term("tx_gain_dbi", breakdown.tx_gain_dbi, 27.0);
    assert_db_term("eirp_dbw", breakdown.eirp_dbw, 38.5103);
    assert_db_term("fspl_db", breakdown.fspl_db, 176.9798);
    assert_db_term("rx_gain_dbi", breakdown.rx_gain_dbi, 67.9985);
    assert_db_term("g_over_t_db_k", breakdown.g_over_t_db_k, 54.5764);
    assert_db_term("cn0_dbhz", breakdown.cn0_dbhz, 144.7060);
    assert_db_term("ebn0_db", breakdown.ebn0_db, 84.7060);
    assert_db_term("margin_db", breakdown.margin_db, 80.3060);
}

/// MILESTONE KEY TEST: golden case B — S-band uplink, composite G/T path
/// plus circular-to-linear polarization mismatch, same 0.01 dB discipline.
///
/// Hand derivation:
///   tx_power_dbw = 10·log10(100) = 20.0 exactly
///   eirp_dbw     = 20.0 − 1.0 + 15.0 = 34.0 (every term exact, so the
///     assertion is 1e-9, not the golden 0.01 dB)
///   fspl_db      = 20·log10(4π·d_m·f/c) with d_m = 1.5e6 m:
///     4π·1.5e6 = 1.88495559e7; ×2.2e9 = 4.14690230e16;
///     ÷299792458 = 1.38325964e8; 20·log10 = 20·8.14090310 = 162.8181
///   polarization_db = 3.0 exactly (RHCP into linear = the exported
///     CIRCULAR_LINEAR_MISMATCH_LOSS_DB constant)
///   g_over_t_db_k = −13.0 exactly: the composite GOverT figure is used
///     DIRECTLY (rx line loss NOT re-applied — proven by the companion
///     assertion below)
///   cn0_dbhz     = 34.0 − 162.8181 − 0.0 − 3.0 − 13.0 + 228.5992
///                = 83.7811
///   ebn0_db      = 83.7811 − 10·log10(9600) = 83.7811 − 39.8227
///                = 43.9584
///   margin_db    = 43.9584 − 9.6 = 34.3584
#[test]
fn golden_case_b_sband_uplink_composite_g_over_t() {
    let sample = LinkSample::ideal_free_space(1500.0).expect("valid free-space sample");
    let breakdown = case_b_budget(0.7)
        .evaluate(&sample)
        .expect("valid case B budget evaluation");

    // EIRP terms are all exact: assert within 1e-9.
    assert!(
        (breakdown.tx_power_dbw - 20.0).abs() <= 1e-9,
        "tx_power_dbw: got {}",
        breakdown.tx_power_dbw
    );
    assert!(
        (breakdown.eirp_dbw - 34.0).abs() <= 1e-9,
        "eirp_dbw: got {}",
        breakdown.eirp_dbw
    );

    // Polarization mismatch: exactly the exported constant (tolerance 0).
    assert_eq!(breakdown.polarization_db, CIRCULAR_LINEAR_MISMATCH_LOSS_DB);
    assert_eq!(breakdown.polarization_db, 3.0);

    // Composite G/T path: the figure is used directly (tolerance 0); the
    // isotropic rx gain is echoed as informational 0.0.
    assert_eq!(breakdown.g_over_t_db_k, -13.0);
    assert_eq!(breakdown.rx_gain_dbi, 0.0);
    assert_eq!(breakdown.atmospheric_db, 0.0);

    // Golden dB terms, 0.01 dB.
    assert_db_term("fspl_db", breakdown.fspl_db, 162.8181);
    assert_db_term("cn0_dbhz", breakdown.cn0_dbhz, 83.7811);
    assert_db_term("ebn0_db", breakdown.ebn0_db, 43.9584);
    assert_db_term("margin_db", breakdown.margin_db, 34.3584);

    // Companion assertion: in GOverT mode the rx line loss is echoed only
    // — C/N0 with 0.7 dB rx line loss is IDENTICAL to 0.0 (the composite
    // figure already includes it).
    let no_line_loss = case_b_budget(0.0)
        .evaluate(&sample)
        .expect("valid no-line-loss budget evaluation");
    assert_eq!(breakdown.cn0_dbhz, no_line_loss.cn0_dbhz);
    assert_eq!(breakdown.rx_line_loss_db, 0.7);
    assert_eq!(no_line_loss.rx_line_loss_db, 0.0);
}

// ---------------------------------------------------------------------------
// Chain self-consistency through the pub surface
// ---------------------------------------------------------------------------

/// From case A's public breakdown fields alone, recompute C/N0 as
/// `eirp − fspl − atmospheric − polarization + g_over_t − Boltzmann` and
/// assert it matches the reported `cn0_dbhz` within 1e-12; likewise
/// `ebn0 = cn0 − db(bit rate)` and `margin = ebn0 − required` — the frozen
/// chain order is reconstructible from the public per-term surface.
#[test]
fn breakdown_terms_sum_identity() {
    let sample = LinkSample::ideal_free_space(2000.0).expect("valid free-space sample");
    let b: LinkBudgetBreakdown = case_a_budget()
        .evaluate(&sample)
        .expect("valid case A budget evaluation");

    let cn0_recomputed = b.eirp_dbw - b.fspl_db - b.atmospheric_db - b.polarization_db
        + b.g_over_t_db_k
        - BOLTZMANN_DBW_PER_K_HZ;
    assert!(
        (cn0_recomputed - b.cn0_dbhz).abs() <= 1e-12,
        "cn0 identity: recomputed {cn0_recomputed}, reported {}",
        b.cn0_dbhz
    );

    let ebn0_recomputed = b.cn0_dbhz - db(b.bit_rate_bps);
    assert!(
        (ebn0_recomputed - b.ebn0_db).abs() <= 1e-12,
        "ebn0 identity: recomputed {ebn0_recomputed}, reported {}",
        b.ebn0_db
    );

    let margin_recomputed = b.ebn0_db - b.required_ebn0_db;
    assert!(
        (margin_recomputed - b.margin_db).abs() <= 1e-12,
        "margin identity: recomputed {margin_recomputed}, reported {}",
        b.margin_db
    );
}

/// The C9 injection seam is live: the same case A budget evaluated with a
/// `LinkSample` whose tx off-boresight angle is half the Gaussian HPBW
/// loses exactly 3.0 dB of tx gain (the frozen C0 Gaussian oracle:
/// `12·(1/2)² = 3.0` exact) and the margin drops by 3.0 dB within 1e-12.
#[test]
fn ideal_pointing_seam() {
    let budget = case_a_budget();
    let aligned = LinkSample::ideal_free_space(2000.0).expect("valid aligned sample");
    let off_boresight = LinkSample::new(2000.0, CASE_A_TX_HPBW_RAD / 2.0, 0.0, 0.0)
        .expect("valid off-boresight sample");

    let a = budget
        .evaluate(&aligned)
        .expect("valid aligned budget evaluation");
    let b = budget
        .evaluate(&off_boresight)
        .expect("valid off-boresight budget evaluation");
    assert_eq!(a.tx_gain_dbi - b.tx_gain_dbi, 3.0);
    assert!(
        (a.margin_db - b.margin_db - 3.0).abs() <= 1e-12,
        "margin drop: aligned {}, off-boresight {}",
        a.margin_db,
        b.margin_db
    );
}

// ---------------------------------------------------------------------------
// Service smoke test through the public surface
// ---------------------------------------------------------------------------

/// Identity 6x6 matrix for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// Local `SpiceBackend` mock (the trait is `pub`): the body-fixed frame
/// resolves to IAU_EARTH with an identity rotation, so ECEF equals J2000
/// and the geometry has a closed-form oracle; everything else is
/// unreachable from this test.
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        unimplemented!()
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unimplemented!()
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

/// Two-knot trajectory pinned at [7378.137, 0, 0] km J2000 over
/// [0, 600] s (1000 km above the (0, 0) station under the identity
/// rotation), epoch_et Some(0.0).
fn overhead_trajectory() -> Trajectory {
    let times = vec![0.0, 600.0];
    let mut states = Vec::with_capacity(times.len() * 6);
    for _ in 0..times.len() {
        states.extend_from_slice(&[7378.137, 0.0, 0.0, 0.0, 0.0, 0.0]);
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
    .expect("smoke trajectory builds")
}

/// The service through the PUBLIC re-export
/// (`native_core::comms::LinkAnalysisService::compute`): a downlink over
/// the pinned overhead pass yields 11 samples on the 60 s grid, zenith
/// geometry (elevation π/2 within 1e-12, range 1000 km within 1e-9), and
/// a margin matching a hand chain recomputed from the public helpers
/// within 1e-9.
#[test]
fn service_public_surface_smoke() {
    // Geometry-only station at (0, 0) plus a receive chain (case A's
    // 34 m temperature-path ground end).
    let terminal = GroundTerminalSpec::new(
        GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid"),
    )
    .with_antennas(vec![
        AntennaSpec::new(
            "dish",
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            GainPattern::Parabolic {
                diameter_m: 34.0,
                aperture_efficiency: 0.7,
            },
            Polarization::Rhcp,
        )
        .expect("ground antenna builds"),
    ])
    .expect("antennas validate")
    .with_receivers(vec![
        ReceiverSpec::new(
            "gs-rx",
            "dish",
            ReceiverNoise::SystemNoiseTemperature { temp_k: 21.0 },
            0.2,
        )
        .expect("ground receiver builds"),
    ])
    .expect("receivers validate");

    // Spacecraft transmit chain (case A's X-band end).
    let spacecraft_comms = CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                GainPattern::Gaussian {
                    peak_gain_dbi: 27.0,
                    half_power_beamwidth_rad: CASE_A_TX_HPBW_RAD,
                },
                Polarization::Rhcp,
            )
            .expect("spacecraft antenna builds"),
        ])
        .expect("antennas validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", CASE_A_FREQUENCY_HZ, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter builds"),
        ])
        .expect("transmitters validate");

    let request = LinkBudgetRequest {
        trajectory: overhead_trajectory(),
        terminal,
        spacecraft_comms,
        direction: LinkDirection::Downlink,
        transmitter: "sc-tx".to_string(),
        receiver: "gs-rx".to_string(),
        bit_rate_bps: 1.0e6,
        required_ebn0_db: 4.4,
        time_span: (0.0, 600.0),
        sample_step_s: 60.0,
        rf_propagation: RfPropagationConfig::FreeSpaceOnly,
        central_mu_km3_s2: 0.0,
        modem: None,
    };

    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let series = LinkAnalysisService::compute(request, ctx).expect("compute succeeds");

    // 11 samples on the deterministic 60 s grid over [0, 600] s.
    assert_eq!(series.len(), 11);

    // Hand chain at range exactly 1000 km, recomputed from the public
    // helpers (db, fspl_db, GainPattern::gain_dbi on boresight).
    let eirp_dbw = db(20.0) - 1.5 + 27.0;
    let rx_gain_dbi = GainPattern::Parabolic {
        diameter_m: 34.0,
        aperture_efficiency: 0.7,
    }
    .gain_dbi(0.0, CASE_A_FREQUENCY_HZ)
    .expect("valid parabolic gain evaluation");
    let g_over_t_db_k = rx_gain_dbi - 0.2 - db(21.0);
    let cn0_dbhz = eirp_dbw
        - fspl_db(1000.0, CASE_A_FREQUENCY_HZ).expect("valid free-space path loss")
        + g_over_t_db_k
        - BOLTZMANN_DBW_PER_K_HZ;
    let expected_margin_db = cn0_dbhz - db(1.0e6) - 4.4;

    for (i, sample) in series.samples.iter().enumerate() {
        assert!(
            (sample.range_km - 1000.0).abs() <= 1e-9,
            "sample {i} range {}",
            sample.range_km
        );
        assert!(
            (sample.elevation_rad - FRAC_PI_2).abs() <= 1e-12,
            "sample {i} elevation {}",
            sample.elevation_rad
        );
        assert!(
            (sample.breakdown.margin_db - expected_margin_db).abs() <= 1e-9,
            "sample {i} margin {} vs hand {expected_margin_db}",
            sample.breakdown.margin_db
        );
    }
}
