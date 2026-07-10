//! C0 comms-foundations public-API integration tests.
//!
//! OWNER: c0-docs-validation-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C0 packages (dB units home, gain patterns,
//! topocentric single home, RF hardware specs, ground terminal).
//!
//! FROZEN conventions under test: dB math single home
//! `comms/link/units.rs` (frequencies Hz, power W, range km with ONE named
//! km-to-m conversion inside FSPL); antenna frame `{position_b,
//! boresight_b, reference_b}` body-frame unit vectors; topocentric math
//! single home `environment/frames/topocentric.rs` with
//! `analysis/coverage/station.rs` delegating (no duplicate ENU math);
//! azimuth from North toward East wrapped into [0, 2*PI).
//!
//! Pure geometry and validated specs: no SPICE backend and no `Context`
//! are needed anywhere in this file.

use std::f64::consts::PI;

use native_core::{
    analysis::coverage::{GroundStationSpec, compute_elevation_series},
    comms::{
        GainPattern, GroundTerminalSpec,
        link::units::{BOLTZMANN_DBW_PER_K_HZ, BOLTZMANN_J_PER_K, SPEED_OF_LIGHT_M_S, db, undb},
    },
    environment::frames::topocentric::TopocentricFrame,
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
        spacecraft::{PhysicalProperties, Spacecraft},
    },
};

// ---------------------------------------------------------------------------
// Shared fixtures
// ---------------------------------------------------------------------------

const EARTH_R_KM: f64 = 6378.137;

/// PhysicalProperties fixture matching the existing integration-test style
/// (mass 500 kg, area 12 m^2, cd 2.2, cr 1.3).
fn physical_properties() -> PhysicalProperties {
    PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties build")
}

/// Spacecraft high-gain antenna: 1.2 m parabolic dish, 60% efficiency.
fn hga() -> AntennaSpec {
    AntennaSpec::new(
        "hga",
        [0.1, 0.0, 1.2],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: 1.2,
            aperture_efficiency: 0.6,
        },
        Polarization::Rhcp,
    )
    .expect("hga antenna builds")
}

/// The plan-frozen Vallado Ex 4-1 site (lat 39.007 deg, lon -104.883 deg,
/// alt 2.187 km) used by both topocentric integration tests.
fn vallado_station() -> GroundStationSpec {
    GroundStationSpec::new(
        "vallado-ex41",
        39.007,
        -104.883,
        2.187,
        5.0,
        "earth",
        EARTH_R_KM,
    )
    .expect("Vallado test station should be valid")
}

/// 20 satellite ECEF points on a synthetic arc (same construction for the
/// delegation and azimuth tests).
fn synthetic_arc() -> Vec<[f64; 3]> {
    (0..20)
        .map(|k| {
            let a = 0.31 * k as f64;
            [7000.0 * a.cos(), 7000.0 * a.sin(), 1500.0 * (0.5 * a).sin()]
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Spacecraft / terminal composition
// ---------------------------------------------------------------------------

/// Build a Spacecraft with a CommsSubsystem (one antenna, one transmitter,
/// one receiver) attached via `with_comms`; assert getters and name lookups
/// through the public API.
#[test]
fn end_to_end_spacecraft_comms() {
    let subsystem = CommsSubsystem::new()
        .with_antennas(vec![hga()])
        .expect("antennas validate")
        .with_transmitters(vec![
            TransmitterSpec::new("tx-x", 8.4e9, 25.0, 1.0, "hga").expect("transmitter builds"),
        ])
        .expect("transmitters validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "rx-x",
                "hga",
                ReceiverNoise::GOverT {
                    g_over_t_db_k: 12.5,
                },
                0.5,
            )
            .expect("receiver builds"),
        ])
        .expect("receivers validate");

    let plain = Spacecraft::new(physical_properties()).expect("spacecraft builds");
    assert!(plain.comms().is_none());

    let spacecraft = Spacecraft::new(physical_properties())
        .expect("spacecraft builds")
        .with_comms(subsystem)
        .expect("comms subsystem attaches");
    let comms = spacecraft.comms().expect("comms subsystem present");

    // Collection getters.
    assert_eq!(comms.antennas().len(), 1);
    assert_eq!(comms.transmitters().len(), 1);
    assert_eq!(comms.receivers().len(), 1);

    // Name lookups resolve.
    let antenna = comms.antenna("hga").expect("antenna lookup by name");
    assert_eq!(antenna.name(), "hga");
    assert_eq!(antenna.position_b(), [0.1, 0.0, 1.2]);
    assert_eq!(antenna.boresight_b(), [0.0, 0.0, 1.0]);
    assert_eq!(antenna.reference_b(), [1.0, 0.0, 0.0]);
    assert_eq!(antenna.polarization(), Polarization::Rhcp);
    assert_eq!(
        antenna.pattern(),
        &GainPattern::Parabolic {
            diameter_m: 1.2,
            aperture_efficiency: 0.6,
        }
    );

    let transmitter = comms.transmitter("tx-x").expect("transmitter lookup");
    assert_eq!(transmitter.name(), "tx-x");
    assert_eq!(transmitter.frequency_hz(), 8.4e9);
    assert_eq!(transmitter.rf_power_w(), 25.0);
    assert_eq!(transmitter.line_loss_db(), 1.0);
    assert_eq!(transmitter.antenna(), "hga");

    let receiver = comms.receiver("rx-x").expect("receiver lookup");
    assert_eq!(receiver.name(), "rx-x");
    assert_eq!(receiver.antenna(), "hga");
    assert_eq!(receiver.line_loss_db(), 0.5);
    assert_eq!(
        receiver.noise(),
        ReceiverNoise::GOverT {
            g_over_t_db_k: 12.5,
        }
    );

    // Unknown names return None.
    assert!(comms.antenna("missing").is_none());
    assert!(comms.transmitter("missing").is_none());
    assert!(comms.receiver("missing").is_none());
}

/// GroundTerminalSpec composes GroundStationSpec DSS-14 with a 70 m
/// parabolic receive chain and validates Ok.
#[test]
fn ground_terminal_composes_dss14() {
    let station =
        GroundStationSpec::new("DSS-14", 35.4260, -116.8899, 0.0, 5.0, "earth", EARTH_R_KM)
            .expect("DSS-14 test station should be valid");
    let dish = AntennaSpec::new(
        "dss14-70m",
        [0.0, 0.0, 20.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: 70.0,
            aperture_efficiency: 0.55,
        },
        Polarization::Rhcp,
    )
    .expect("70 m dish builds");
    let receiver = ReceiverSpec::new(
        "x-down",
        "dss14-70m",
        ReceiverNoise::GOverT {
            g_over_t_db_k: 61.3,
        },
        0.2,
    )
    .expect("ground receiver builds");

    let terminal = GroundTerminalSpec::new(station)
        .with_antennas(vec![dish])
        .expect("antennas validate")
        .with_receivers(vec![receiver])
        .expect("receivers validate");

    assert!(terminal.validate().is_ok());
    assert_eq!(terminal.station().id(), "DSS-14");
    assert_eq!(terminal.antennas().len(), 1);
    assert!(terminal.transmitters().is_empty());
    assert!(terminal.antenna("dss14-70m").is_some());
    assert!(terminal.receiver("x-down").is_some());
    assert!(terminal.transmitter("x-down").is_none());
}

// ---------------------------------------------------------------------------
// Topocentric single home
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: `compute_elevation_series` from `analysis::coverage`
/// must equal the elevation from the `environment::frames::topocentric`
/// `azelrange` within 1e-14 for every point on the synthetic arc — proving
/// station.rs delegates to the single home and no duplicate ENU math
/// survives.
#[test]
fn topocentric_matches_coverage_delegation() {
    let station = vallado_station();
    let frame = TopocentricFrame::from_geodetic_spherical(
        station.lat_rad(),
        station.lon_rad(),
        station.alt_km(),
        EARTH_R_KM,
    );
    let arc = synthetic_arc();

    let elevations =
        compute_elevation_series(&station, &arc).expect("test elevation series should compute");
    assert_eq!(elevations.len(), arc.len());
    for (pos, el) in arc.iter().zip(&elevations) {
        let aer = frame.azelrange(*pos);
        assert!(
            (aer.elevation_rad - el).abs() < 1e-14,
            "elevation mismatch at {pos:?}: topocentric {} vs coverage {}",
            aer.elevation_rad,
            el
        );
    }
}

/// Azimuth is now computed in the production path (the gap C0 fixes):
/// every azimuth on the arc is finite and wrapped into [0, 2*PI), and the
/// azimuth changes strictly monotonically across a short pass segment.
#[test]
fn azimuth_now_computed_in_production_path() {
    let station = vallado_station();
    let frame = TopocentricFrame::from_geodetic_spherical(
        station.lat_rad(),
        station.lon_rad(),
        station.alt_km(),
        EARTH_R_KM,
    );
    let arc = synthetic_arc();

    let azimuths: Vec<f64> = arc
        .iter()
        .map(|p| frame.azelrange(*p).azimuth_rad)
        .collect();
    for (k, az) in azimuths.iter().enumerate() {
        assert!(az.is_finite(), "azimuth at sample {k} is not finite");
        assert!(
            (0.0..2.0 * PI).contains(az),
            "azimuth at sample {k} not wrapped into [0, 2*PI): {az}"
        );
    }

    // Samples 5..=13 of this arc form a wrap-free pass segment with
    // strictly decreasing azimuth (target sweeps NW -> SW of the site).
    let segment = &azimuths[5..=13];
    for pair in segment.windows(2) {
        assert!(
            pair[1] < pair[0],
            "azimuth not strictly monotonic across the pass segment: {} then {}",
            pair[0],
            pair[1]
        );
    }
}

// ---------------------------------------------------------------------------
// Key oracles re-run at the integration seam (re-export wiring guard)
// ---------------------------------------------------------------------------

/// Re-run the C0 package-level oracles through the public crate API:
/// db/undb round trip (1e-14 relative over a decade sweep), the Boltzmann
/// dB constant, the exact Gaussian -3 dB point, the parabolic closed-form
/// peak gain (1e-12), and tabulated knot exactness.
#[test]
fn key_oracles_via_public_api() {
    // db/undb round trip across 60 decades, 1e-14 relative.
    for e in -30..=30 {
        let x = 10f64.powi(e);
        let rt = undb(db(x));
        let rel = ((rt - x) / x).abs();
        assert!(rel <= 1e-14, "undb(db({x})) = {rt}, rel err {rel}");
    }

    // Boltzmann constant in dBW/(K*Hz) is db(k) within 1e-12.
    assert!((db(BOLTZMANN_J_PER_K) - BOLTZMANN_DBW_PER_K_HZ).abs() <= 1e-12);

    // Gaussian pattern: exactly peak - 3.0 dB at half the HPBW (bit-exact).
    let hpbw = 2.0_f64.to_radians();
    let gaussian = GainPattern::Gaussian {
        peak_gain_dbi: 30.0,
        half_power_beamwidth_rad: hpbw,
    };
    assert_eq!(
        gaussian
            .gain_dbi(hpbw / 2.0, 8.4e9)
            .expect("valid Gaussian gain evaluation"),
        27.0
    );

    // Parabolic boresight gain equals 10*log10(eta*(PI*D/lambda)^2)
    // recomputed in-test, within 1e-12.
    let (diameter_m, eta, f_hz) = (1.2, 0.6, 8.4e9);
    let parabolic = GainPattern::Parabolic {
        diameter_m,
        aperture_efficiency: eta,
    };
    let lambda_m = SPEED_OF_LIGHT_M_S / f_hz;
    let expected_dbi = 10.0 * (eta * (PI * diameter_m / lambda_m).powi(2)).log10();
    let got_dbi = parabolic
        .gain_dbi(0.0, f_hz)
        .expect("valid parabolic gain evaluation");
    assert!(
        (got_dbi - expected_dbi).abs() <= 1e-12,
        "parabolic peak gain: got {got_dbi}, expected {expected_dbi}"
    );

    // Tabulated pattern returns the stored gain bit-exactly at every knot.
    let tabulated = GainPattern::Tabulated {
        points: vec![(0.0, 20.0), (0.1, 15.0), (PI, -10.0)],
    };
    tabulated.validate().expect("tabulated pattern validates");
    assert_eq!(
        tabulated
            .gain_dbi(0.0, f_hz)
            .expect("valid tabulated knot evaluation"),
        20.0
    );
    assert_eq!(
        tabulated
            .gain_dbi(0.1, f_hz)
            .expect("valid tabulated knot evaluation"),
        15.0
    );
    assert_eq!(
        tabulated
            .gain_dbi(PI, f_hz)
            .expect("valid tabulated knot evaluation"),
        -10.0
    );
}
