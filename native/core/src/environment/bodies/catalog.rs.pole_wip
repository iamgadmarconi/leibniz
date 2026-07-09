//! Static body catalog — solar system bodies with physical parameters.
//!
//! Data is numerically identical to Python's `_RAW_BODIES` in
//! `python/leibniz/catalog/bodies.py`.

use super::{AtmosphereParams, BodyPhysicalData, CelestialBody, EphemerisSource};

/// Return all default solar system bodies.
pub fn default_bodies() -> Vec<CelestialBody> {
    vec![
        // ---------------------------------------------------------------
        // Sun
        // ---------------------------------------------------------------
        CelestialBody {
            key: "sun".into(),
            name: "Sun".into(),
            naif_id: 10,
            mu_km3_s2: 132712440041.94,
            radius_km: 695700.0,
            physical: BodyPhysicalData::default(),
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Inner planets
        // ---------------------------------------------------------------
        CelestialBody {
            key: "mercury".into(),
            name: "Mercury".into(),
            naif_id: 1,
            mu_km3_s2: 22031.868551,
            radius_km: 2439.7,
            physical: BodyPhysicalData {
                semi_major_axis_km: 57909050.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 200.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "venus".into(),
            name: "Venus".into(),
            naif_id: 2,
            mu_km3_s2: 324858.592,
            radius_km: 6051.8,
            physical: BodyPhysicalData {
                semi_major_axis_km: 108208000.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 300.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "earth".into(),
            name: "Earth".into(),
            naif_id: 399,
            mu_km3_s2: 398600.435507,
            radius_km: 6378.137,
            physical: BodyPhysicalData {
                j2: 1.08262668e-3,
                j3: -2.53265648e-6,
                j4: -1.61962159e-6,
                pole_ra_deg: 0.0,
                // IAU/WGCCRE J2000 EQUATORIAL pole: (RA 0.0, Dec +90.0). The
                // previous 66.56 was the pole's ECLIPTIC latitude (90 - 23.44
                // obliquity), which tilted the zonal-harmonics symmetry axis
                // 23.44 deg off the true pole and produced spurious secular
                // inclination drift under J2.
                pole_dec_deg: 90.0,
                rotation_rate_rad_s: 7.2921159e-5,
                semi_major_axis_km: 149597870.7,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 200.0,
                atmosphere: Some(AtmosphereParams {
                    rho0: 1.225,
                    h0_km: 0.0,
                    scale_h_km: 8.5,
                }),
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "moon".into(),
            name: "Moon".into(),
            naif_id: 301,
            mu_km3_s2: 4902.800066,
            radius_km: 1737.4,
            physical: BodyPhysicalData {
                j2: 2.0323e-4,
                pole_ra_deg: 270.0,
                pole_dec_deg: 66.54,
                rotation_rate_rad_s: 2.6617e-6,
                semi_major_axis_km: 384400.0,
                orbital_parent_key: Some("earth".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Mars system
        // ---------------------------------------------------------------
        CelestialBody {
            key: "mars".into(),
            name: "Mars".into(),
            naif_id: 4,
            mu_km3_s2: 42828.375816,
            radius_km: 3396.19,
            physical: BodyPhysicalData {
                j2: 1.95545e-3,
                j3: 3.145e-5,
                pole_ra_deg: 317.68,
                pole_dec_deg: 52.89,
                rotation_rate_rad_s: 7.0882e-5,
                semi_major_axis_km: 227939200.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 200.0,
                atmosphere: Some(AtmosphereParams {
                    rho0: 0.020,
                    h0_km: 0.0,
                    scale_h_km: 11.1,
                }),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "phobos".into(),
            name: "Phobos".into(),
            naif_id: 401,
            mu_km3_s2: 7.087546066894452e-4,
            radius_km: 11.2,
            physical: BodyPhysicalData {
                j2: 1.476e-5,
                j3: 1.092e-6,
                j4: 1.075e-6,
                pole_ra_deg: 256.22,
                pole_dec_deg: 64.47,
                rotation_rate_rad_s: 1.014e-5,
                semi_major_axis_km: 9376.0,
                orbital_parent_key: Some("mars".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "deimos".into(),
            name: "Deimos".into(),
            naif_id: 402,
            mu_km3_s2: 9.615569648120313e-5,
            radius_km: 6.3,
            physical: BodyPhysicalData {
                j2: 1.476e-5,
                j3: 1.092e-6,
                j4: 1.075e-6,
                pole_ra_deg: 256.22,
                pole_dec_deg: 64.47,
                rotation_rate_rad_s: 1.014e-5,
                semi_major_axis_km: 23463.0,
                orbital_parent_key: Some("mars".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Jupiter system
        // ---------------------------------------------------------------
        CelestialBody {
            key: "jupiter".into(),
            name: "Jupiter".into(),
            naif_id: 599,
            mu_km3_s2: 126686531.9003704,
            radius_km: 69911.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 778479000.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "io".into(),
            name: "Io".into(),
            naif_id: 501,
            mu_km3_s2: 5959.915466180539,
            radius_km: 1821.5,
            physical: BodyPhysicalData {
                semi_major_axis_km: 421700.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "europa".into(),
            name: "Europa".into(),
            naif_id: 502,
            mu_km3_s2: 3202.712099607295,
            radius_km: 1560.8,
            physical: BodyPhysicalData {
                j2: 1.476e-5,
                j3: 1.092e-6,
                j4: 1.075e-6,
                pole_ra_deg: 256.22,
                pole_dec_deg: 64.47,
                semi_major_axis_km: 671100.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "ganymede".into(),
            name: "Ganymede".into(),
            naif_id: 503,
            mu_km3_s2: 9887.832752719638,
            radius_km: 2631.2,
            physical: BodyPhysicalData {
                j2: 1.476e-5,
                j3: 1.092e-6,
                j4: 1.075e-6,
                pole_ra_deg: 256.22,
                pole_dec_deg: 64.47,
                rotation_rate_rad_s: 1.014e-5,
                semi_major_axis_km: 1070400.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "callisto".into(),
            name: "Callisto".into(),
            naif_id: 504,
            mu_km3_s2: 7179.283402579837,
            radius_km: 2410.3,
            physical: BodyPhysicalData {
                j2: 1.476e-5,
                j3: 1.092e-6,
                j4: 1.075e-6,
                pole_ra_deg: 256.22,
                pole_dec_deg: 64.47,
                rotation_rate_rad_s: 1.014e-5,
                semi_major_axis_km: 1882700.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "amalthea".into(),
            name: "Amalthea".into(),
            naif_id: 505,
            mu_km3_s2: 0.1645634534798259,
            radius_km: 87.3,
            physical: BodyPhysicalData {
                semi_major_axis_km: 181366.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "himalia".into(),
            name: "Himalia".into(),
            naif_id: 506,
            mu_km3_s2: 0.1515524299611265,
            radius_km: 85.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 129000000.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "thebe".into(),
            name: "Thebe".into(),
            naif_id: 514,
            mu_km3_s2: 0.030148,
            radius_km: 49.7,
            physical: BodyPhysicalData {
                semi_major_axis_km: 129000000.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "adrastea".into(),
            name: "Adrastea".into(),
            naif_id: 515,
            mu_km3_s2: 0.000139,
            radius_km: 8.3,
            physical: BodyPhysicalData {
                semi_major_axis_km: 129000000.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "metis".into(),
            name: "Metis".into(),
            naif_id: 516,
            mu_km3_s2: 0.002501,
            radius_km: 22.3,
            physical: BodyPhysicalData {
                semi_major_axis_km: 128000000.0,
                orbital_parent_key: Some("jupiter".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Saturn system
        // ---------------------------------------------------------------
        CelestialBody {
            key: "saturn".into(),
            name: "Saturn".into(),
            naif_id: 699,
            mu_km3_s2: 37931206.23436167,
            radius_km: 58232.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 1432090000.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 60000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "mimas".into(),
            name: "Mimas".into(),
            naif_id: 601,
            mu_km3_s2: 2.503488768152587,
            radius_km: 198.2,
            physical: BodyPhysicalData {
                semi_major_axis_km: 185539.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "enceladus".into(),
            name: "Enceladus".into(),
            naif_id: 602,
            mu_km3_s2: 7.210366688598896,
            radius_km: 252.1,
            physical: BodyPhysicalData {
                semi_major_axis_km: 238042.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "tethys".into(),
            name: "Tethys".into(),
            naif_id: 603,
            mu_km3_s2: 41.21352885489587,
            radius_km: 531.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 294672.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "dione".into(),
            name: "Dione".into(),
            naif_id: 604,
            mu_km3_s2: 73.11607172482067,
            radius_km: 561.4,
            physical: BodyPhysicalData {
                semi_major_axis_km: 377415.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "rhea".into(),
            name: "Rhea".into(),
            naif_id: 605,
            mu_km3_s2: 153.9417519146563,
            radius_km: 763.5,
            physical: BodyPhysicalData {
                semi_major_axis_km: 527068.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "titan".into(),
            name: "Titan".into(),
            naif_id: 606,
            mu_km3_s2: 8978.137095521046,
            radius_km: 2574.8,
            physical: BodyPhysicalData {
                semi_major_axis_km: 1221870.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "hyperion".into(),
            name: "Hyperion".into(),
            naif_id: 607,
            mu_km3_s2: 0.3704913747932265,
            radius_km: 138.6,
            physical: BodyPhysicalData {
                semi_major_axis_km: 1353570000.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "iapetus".into(),
            name: "Iapetus".into(),
            naif_id: 608,
            mu_km3_s2: 120.5151060137642,
            radius_km: 734.5,
            physical: BodyPhysicalData {
                semi_major_axis_km: 3560820.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "phoebe".into(),
            name: "Phoebe".into(),
            naif_id: 609,
            mu_km3_s2: 0.5547860052791678,
            radius_km: 106.6,
            physical: BodyPhysicalData {
                semi_major_axis_km: 1221870000.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "helene".into(),
            name: "Helene".into(),
            naif_id: 612,
            mu_km3_s2: 0.0004757419551776972,
            radius_km: 18.5,
            physical: BodyPhysicalData {
                semi_major_axis_km: 1221870000.0,
                orbital_parent_key: Some("saturn".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Uranus system
        // ---------------------------------------------------------------
        CelestialBody {
            key: "uranus".into(),
            name: "Uranus".into(),
            naif_id: 799,
            mu_km3_s2: 5793951.256527211,
            radius_km: 25362.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 2870972200.0,
                orbital_parent_key: Some("sun".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "ariel".into(),
            name: "Ariel".into(),
            naif_id: 701,
            mu_km3_s2: 83.46344431770477,
            radius_km: 578.9,
            physical: BodyPhysicalData {
                semi_major_axis_km: 190900.0,
                orbital_parent_key: Some("uranus".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "umbriel".into(),
            name: "Umbriel".into(),
            naif_id: 702,
            mu_km3_s2: 85.09338094489388,
            radius_km: 584.7,
            physical: BodyPhysicalData {
                semi_major_axis_km: 266000.0,
                orbital_parent_key: Some("uranus".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "titania".into(),
            name: "Titania".into(),
            naif_id: 703,
            mu_km3_s2: 226.9437003741248,
            radius_km: 788.9,
            physical: BodyPhysicalData {
                semi_major_axis_km: 436300.0,
                orbital_parent_key: Some("uranus".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "oberon".into(),
            name: "Oberon".into(),
            naif_id: 704,
            mu_km3_s2: 205.3234302535623,
            radius_km: 761.4,
            physical: BodyPhysicalData {
                semi_major_axis_km: 583500.0,
                orbital_parent_key: Some("uranus".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "miranda".into(),
            name: "Miranda".into(),
            naif_id: 705,
            mu_km3_s2: 4.319516899232100,
            radius_km: 235.8,
            physical: BodyPhysicalData {
                semi_major_axis_km: 129390.0,
                orbital_parent_key: Some("uranus".into()),
                min_flyby_altitude_km: 100000.0,
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "puck".into(),
            name: "Puck".into(),
            naif_id: 715,
            mu_km3_s2: 0.001,
            radius_km: 77.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("uranus".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Neptune system
        // ---------------------------------------------------------------
        CelestialBody {
            key: "neptune".into(),
            name: "Neptune".into(),
            naif_id: 899,
            mu_km3_s2: 6835103.145462294,
            radius_km: 24622.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "triton".into(),
            name: "Triton".into(),
            naif_id: 801,
            mu_km3_s2: 1428.495462910464,
            radius_km: 1352.6,
            physical: BodyPhysicalData {
                semi_major_axis_km: 354759.0,
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "nereid".into(),
            name: "Nereid".into(),
            naif_id: 802,
            mu_km3_s2: 0.001,
            radius_km: 170.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "naiad".into(),
            name: "Naiad".into(),
            naif_id: 803,
            mu_km3_s2: 0.008530281246540886,
            radius_km: 29.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "thalassa".into(),
            name: "Thalassa".into(),
            naif_id: 804,
            mu_km3_s2: 0.02358873197992170,
            radius_km: 40.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "despina".into(),
            name: "Despina".into(),
            naif_id: 805,
            mu_km3_s2: 0.1167318403814998,
            radius_km: 74.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "galatea".into(),
            name: "Galatea".into(),
            naif_id: 806,
            mu_km3_s2: 0.1898985039060690,
            radius_km: 79.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "larissa".into(),
            name: "Larissa".into(),
            naif_id: 807,
            mu_km3_s2: 0.2548437405693583,
            radius_km: 96.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "proteus".into(),
            name: "Proteus".into(),
            naif_id: 808,
            mu_km3_s2: 2.583422379120727,
            radius_km: 209.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("neptune".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        // ---------------------------------------------------------------
        // Pluto
        // ---------------------------------------------------------------
        CelestialBody {
            key: "pluto".into(),
            name: "Pluto".into(),
            naif_id: 999,
            mu_km3_s2: 869.6138177608748,
            radius_km: 1188.3,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
    ]
}

// -----------------------------------------------------------------------
// Asteroids
// -----------------------------------------------------------------------

/// Gravitational parameter overrides (km³/s²) for asteroids with known mu.
fn asteroid_mu(num: i32) -> f64 {
    match num {
        1 => 62.628888644409926,
        2 => 13.66587814596742,
        3 => 1.920570700202588,
        4 => 17.28823287917151,
        7 => 1.13987232321841,
        10 => 5.625147645385228,
        15 => 2.023020987109828,
        16 => 1.5896582441709421,
        31 => 1.079371457703356,
        52 => 2.683035924282179,
        65 => 0.9381057563915132,
        87 => 2.168232073699691,
        88 => 1.18980770881219,
        107 => 1.4437384031866,
        433 => 0.0004463,
        511 => 3.894483148170564,
        704 => 2.830409639329984,
        _ => 0.0,
    }
}

/// Radius overrides (km) for asteroids with measured radii.
fn asteroid_radius(num: i32) -> f64 {
    match num {
        1 => 473.5333333333333,
        4 => 266.0,
        16 => 116.66666666666667,
        21 => 53.0,
        52 => 159.66666666666666,
        433 => 9.333333333333334,
        511 => 151.33333333333334,
        _ => 50.0,
    }
}

/// Registry key for an asteroid. Uses lowercase display name, with `ast_`
/// prefix for names that collide with existing moon keys.
fn asteroid_key(num: i32, name: &str) -> String {
    // These asteroid names collide with planet/moon keys already in the registry.
    const CONFLICTING: &[i32] = &[9, 52, 74, 85, 106]; // Metis, Europa, Galatea, Io, Dione
    let lower = name.to_ascii_lowercase().replace(' ', "_");
    if CONFLICTING.contains(&num) {
        format!("ast_{lower}")
    } else {
        lower
    }
}

/// Return all default asteroid bodies.
///
/// Data from Python `python/leibniz/catalog/asteroids.py`.
/// NAIF ID = 2 000 000 + asteroid number.
pub fn default_asteroids() -> Vec<CelestialBody> {
    let entries: &[(i32, &str)] = &[
        (1, "Ceres"),
        (2, "Pallas"),
        (3, "Juno"),
        (4, "Vesta"),
        (5, "Astraea"),
        (6, "Hebe"),
        (7, "Iris"),
        (8, "Flora"),
        (9, "Metis"),
        (10, "Hygiea"),
        (11, "Parthenope"),
        (12, "Victoria"),
        (13, "Egeria"),
        (14, "Irene"),
        (15, "Eunomia"),
        (16, "Psyche"),
        (17, "Thetis"),
        (18, "Melpomene"),
        (19, "Fortuna"),
        (20, "Massalia"),
        (21, "Lutetia"),
        (22, "Kalliope"),
        (23, "Thalia"),
        (24, "Themis"),
        (25, "Phocaea"),
        (26, "Proserpina"),
        (27, "Euterpe"),
        (28, "Bellona"),
        (29, "Amphitrite"),
        (30, "Urania"),
        (31, "Euphrosyne"),
        (32, "Pomona"),
        (34, "Circe"),
        (35, "Leukothea"),
        (36, "Atalante"),
        (37, "Fides"),
        (38, "Leda"),
        (39, "Laetitia"),
        (40, "Harmonia"),
        (41, "Daphne"),
        (42, "Isis"),
        (43, "Ariadne"),
        (44, "Nysa"),
        (45, "Eugenia"),
        (46, "Hestia"),
        (47, "Aglaja"),
        (48, "Doris"),
        (49, "Pales"),
        (50, "Virginia"),
        (51, "Nemausa"),
        (52, "Europa"),
        (53, "Kalypso"),
        (54, "Alexandra"),
        (56, "Melete"),
        (57, "Mnemosyne"),
        (58, "Concordia"),
        (59, "Elpis"),
        (62, "Erato"),
        (63, "Ausonia"),
        (65, "Cybele"),
        (68, "Leto"),
        (69, "Hesperia"),
        (70, "Panopaea"),
        (71, "Niobe"),
        (72, "Feronia"),
        (74, "Galatea"),
        (75, "Eurydike"),
        (76, "Freia"),
        (77, "Frigga"),
        (78, "Diana"),
        (80, "Sappho"),
        (81, "Terpsichore"),
        (83, "Beatrix"),
        (84, "Klio"),
        (85, "Io"),
        (86, "Semele"),
        (87, "Sylvia"),
        (88, "Thisbe"),
        (89, "Julia"),
        (90, "Antiope"),
        (91, "Aegina"),
        (92, "Undina"),
        (93, "Minerva"),
        (94, "Aurora"),
        (95, "Arethusa"),
        (96, "Aegle"),
        (97, "Klotho"),
        (98, "Ianthe"),
        (99, "Dike"),
        (102, "Miriam"),
        (103, "Hera"),
        (104, "Klymene"),
        (105, "Artemis"),
        (106, "Dione"),
        (107, "Camilla"),
        (109, "Felicitas"),
        (110, "Lydia"),
        (111, "Ate"),
        (112, "Iphigenia"),
        (114, "Kassandra"),
        (115, "Thyra"),
        (117, "Lomia"),
        (120, "Lachesis"),
        (121, "Hermione"),
        (124, "Alkeste"),
        (127, "Johanna"),
        (128, "Nemesis"),
        (129, "Antigone"),
        (130, "Elektra"),
        (134, "Sophrosyne"),
        (135, "Hertha"),
        (137, "Meliboea"),
        (139, "Juewa"),
        (140, "Siwa"),
        (141, "Lumen"),
        (143, "Adria"),
        (144, "Vibilia"),
        (145, "Adeona"),
        (146, "Lucina"),
        (147, "Protogeneia"),
        (148, "Gallia"),
        (150, "Nuwa"),
        (154, "Bertha"),
        (156, "Xanthippe"),
        (159, "Aemilia"),
        (160, "Una"),
        (162, "Laurentia"),
        (163, "Erigone"),
        (164, "Eva"),
        (165, "Loreley"),
        (168, "Sibylla"),
        (171, "Ophelia"),
        (173, "Ino"),
        (175, "Andromache"),
        (176, "Iduna"),
        (181, "Eucharis"),
        (185, "Eunike"),
        (187, "Lamberta"),
        (191, "Kolga"),
        (192, "Nausikaa"),
        (194, "Prokne"),
        (195, "Eurykleia"),
        (196, "Philomela"),
        (200, "Dynamene"),
        (201, "Penelope"),
        (203, "Pompeja"),
        (205, "Martha"),
        (206, "Hersilia"),
        (209, "Dido"),
        (210, "Isabella"),
        (211, "Isolda"),
        (212, "Medea"),
        (213, "Lilaea"),
        (216, "Kleopatra"),
        (221, "Eos"),
        (224, "Oceana"),
        (225, "Henrietta"),
        (230, "Athamantis"),
        (233, "Asterope"),
        (236, "Honoria"),
        (238, "Hypatia"),
        (240, "Vanadis"),
        (241, "Germania"),
        (247, "Eukrate"),
        (250, "Bettina"),
        (259, "Aletheia"),
        (266, "Aline"),
        (268, "Adorea"),
        (275, "Sapientia"),
        (276, "Adelheid"),
        (283, "Emma"),
        (287, "Nephthys"),
        (303, "Josephina"),
        (304, "Olga"),
        (308, "Polyxo"),
        (313, "Chaldaea"),
        (322, "Phaeo"),
        (324, "Bamberga"),
        (326, "Tamara"),
        (328, "Gudrun"),
        (329, "Svea"),
        (334, "Chicago"),
        (335, "Roberta"),
        (336, "Lacadiera"),
        (337, "Devosa"),
        (338, "Budrosa"),
        (344, "Desiderata"),
        (345, "Tercidina"),
        (346, "Hermentaria"),
        (347, "Pariana"),
        (349, "Dembowska"),
        (350, "Ornamenta"),
        (354, "Eleonora"),
        (356, "Liguria"),
        (357, "Ninina"),
        (358, "Apollonia"),
        (360, "Carlova"),
        (362, "Havnia"),
        (363, "Padua"),
        (365, "Corduba"),
        (366, "Vincentina"),
        (369, "Aeria"),
        (372, "Palma"),
        (373, "Melusina"),
        (375, "Ursula"),
        (377, "Campania"),
        (381, "Mirra"),
        (385, "Ilmatar"),
        (386, "Siegena"),
        (387, "Aquitania"),
        (388, "Charybdis"),
        (389, "Industria"),
        (393, "Lampetia"),
        (404, "Arsinoe"),
        (405, "Thia"),
        (407, "Arachne"),
        (409, "Aspasia"),
        (410, "Chloris"),
        (412, "Elisabetha"),
        (416, "Vaticana"),
        (419, "Aurelia"),
        (420, "Bertholda"),
        (423, "Diotima"),
        (424, "Gratia"),
        (426, "Hippo"),
        (431, "Nephele"),
        (433, "Eros"),
        (442, "Eichsfeldia"),
        (444, "Gyptis"),
        (449, "Hamburga"),
        (451, "Patientia"),
        (454, "Mathesis"),
        (455, "Bruchsalia"),
        (466, "Tisiphone"),
        (469, "Argentina"),
        (471, "Papagena"),
        (476, "Hedwig"),
        (481, "Emita"),
        (488, "Kreusa"),
        (489, "Comacina"),
        (490, "Veritas"),
        (491, "Carina"),
        (498, "Tokio"),
        (505, "Cava"),
        (506, "Marion"),
        (508, "Princetonia"),
        (511, "Davida"),
        (514, "Armida"),
        (521, "Brixia"),
        (532, "Herculina"),
        (535, "Montague"),
        (536, "Merapi"),
        (545, "Messalina"),
        (554, "Peraga"),
        (566, "Stereoskopia"),
        (568, "Cheruskia"),
        (595, "Polyxena"),
        (596, "Scheila"),
        (602, "Marianna"),
        (618, "Elfriede"),
        (626, "Notburga"),
        (635, "Vundtia"),
        (654, "Zelinda"),
        (663, "Gerlinde"),
        (674, "Rachele"),
        (683, "Lanzia"),
        (690, "Wratislavia"),
        (691, "Lehigh"),
        (694, "Ekard"),
        (702, "Alauda"),
        (704, "Interamnia"),
        (705, "Nimu\u{00EB}"),
        (709, "Fringilla"),
        (712, "Liviana"),
        (713, "Luscinia"),
        (739, "Mandeville"),
        (740, "Cantabia"),
        (747, "Winchester"),
        (751, "Faina"),
        (762, "Pulcova"),
        (769, "Tatjana"),
        (772, "Tanete"),
        (773, "Irmintraud"),
        (776, "Berbericia"),
        (780, "Armenia"),
        (788, "Hohensteina"),
        (790, "Pretoria"),
        (791, "Ani"),
        (804, "Hispania"),
        (814, "Tauris"),
        (849, "Ara"),
        (895, "Helio"),
        (909, "Ulla"),
        (914, "Palisana"),
        (980, "Anacostia"),
        (1015, "Christa"),
        (1021, "Flammario"),
        (1036, "Ganymed"),
        (1093, "Freda"),
        (1467, "Mashona"),
    ];

    entries
        .iter()
        .map(|&(num, name)| CelestialBody {
            key: asteroid_key(num, name),
            name: name.to_string(),
            naif_id: 2_000_000 + num,
            mu_km3_s2: asteroid_mu(num),
            radius_km: asteroid_radius(num),
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        })
        .collect()
}

// -----------------------------------------------------------------------
// Comets
// -----------------------------------------------------------------------

/// Return all default comet bodies.
///
/// Data from Python `python/leibniz/catalog/comets.py`.
pub fn default_comets() -> Vec<CelestialBody> {
    vec![
        CelestialBody {
            key: "halley".into(),
            name: "1P/Halley".into(),
            naif_id: 1_000_036,
            mu_km3_s2: 0.0,
            radius_km: 5.5,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "encke".into(),
            name: "2P/Encke".into(),
            naif_id: 1_000_025,
            mu_km3_s2: 0.0,
            radius_km: 2.4,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "67p".into(),
            name: "67P/Churyumov-Gerasimenko".into(),
            naif_id: 1_000_012,
            mu_km3_s2: 6.65e-4,
            radius_km: 2.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "tempel1".into(),
            name: "9P/Tempel 1".into(),
            naif_id: 1_000_093,
            mu_km3_s2: 0.0,
            radius_km: 3.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "wild2".into(),
            name: "81P/Wild 2".into(),
            naif_id: 1_000_107,
            mu_km3_s2: 0.0,
            radius_km: 2.7,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        CelestialBody {
            key: "borrelly".into(),
            name: "19P/Borrelly".into(),
            naif_id: 1_000_005,
            mu_km3_s2: 0.0,
            radius_km: 4.0,
            physical: BodyPhysicalData {
                orbital_parent_key: Some("sun".into()),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_body_count() {
        let bodies = default_bodies();
        assert_eq!(bodies.len(), 46);
    }

    #[test]
    fn catalog_keys_are_lowercase() {
        for body in default_bodies() {
            assert_eq!(
                body.key,
                body.key.to_ascii_lowercase(),
                "Body key '{}' is not lowercase",
                body.key
            );
        }
    }

    #[test]
    fn catalog_no_duplicate_keys() {
        let bodies = default_bodies();
        let mut seen = std::collections::HashSet::new();
        for body in &bodies {
            assert!(seen.insert(&body.key), "Duplicate key: {}", body.key);
        }
    }

    #[test]
    fn catalog_no_duplicate_naif_ids() {
        let bodies = default_bodies();
        let mut seen = std::collections::HashSet::new();
        for body in &bodies {
            assert!(
                seen.insert(body.naif_id),
                "Duplicate NAIF ID: {} ({})",
                body.naif_id,
                body.key
            );
        }
    }

    #[test]
    fn catalog_parent_keys_exist() {
        let bodies = default_bodies();
        let keys: std::collections::HashSet<&str> = bodies.iter().map(|b| b.key.as_str()).collect();
        for body in &bodies {
            if let Some(parent) = &body.physical.orbital_parent_key {
                assert!(
                    keys.contains(parent.as_str()),
                    "Body '{}' has parent '{}' which is not in catalog",
                    body.key,
                    parent
                );
            }
        }
    }

    #[test]
    fn catalog_numerical_match_python_earth() {
        let bodies = default_bodies();
        let earth = bodies.iter().find(|b| b.key == "earth").unwrap();
        assert_eq!(earth.naif_id, 399);
        assert_eq!(earth.mu_km3_s2, 398600.435507);
        assert_eq!(earth.radius_km, 6378.137);
        assert_eq!(earth.physical.j2, 1.08262668e-3);
        assert_eq!(earth.physical.j3, -2.53265648e-6);
        assert_eq!(earth.physical.j4, -1.61962159e-6);
        assert_eq!(earth.physical.rotation_rate_rad_s, 7.2921159e-5);
        let atmo = earth.physical.atmosphere.as_ref().unwrap();
        assert_eq!(atmo.rho0, 1.225);
        assert_eq!(atmo.h0_km, 0.0);
        assert_eq!(atmo.scale_h_km, 8.5);
    }

    #[test]
    fn catalog_numerical_match_python_jupiter() {
        let bodies = default_bodies();
        let jupiter = bodies.iter().find(|b| b.key == "jupiter").unwrap();
        assert_eq!(jupiter.naif_id, 599);
        assert_eq!(jupiter.mu_km3_s2, 126686531.9003704);
        assert_eq!(jupiter.radius_km, 69911.0);
        assert_eq!(jupiter.physical.min_flyby_altitude_km, 100000.0);
    }

    // -- Asteroid tests -------------------------------------------------------

    #[test]
    fn asteroid_count() {
        assert_eq!(default_asteroids().len(), 300);
    }

    #[test]
    fn asteroid_keys_unique() {
        let bodies = default_asteroids();
        let mut seen = std::collections::HashSet::new();
        for b in &bodies {
            assert!(seen.insert(&b.key), "Duplicate asteroid key: {}", b.key);
        }
    }

    #[test]
    fn asteroid_naif_ids_unique() {
        let bodies = default_asteroids();
        let mut seen = std::collections::HashSet::new();
        for b in &bodies {
            assert!(
                seen.insert(b.naif_id),
                "Duplicate asteroid NAIF ID: {} ({})",
                b.naif_id,
                b.key
            );
        }
    }

    #[test]
    fn asteroid_ceres_data() {
        let bodies = default_asteroids();
        let ceres = bodies.iter().find(|b| b.key == "ceres").unwrap();
        assert_eq!(ceres.naif_id, 2_000_001);
        assert!((ceres.mu_km3_s2 - 62.628888644409926).abs() < 1e-10);
        assert!((ceres.radius_km - 473.5333333333333).abs() < 1e-8);
        assert_eq!(ceres.physical.orbital_parent_key.as_deref(), Some("sun"));
    }

    #[test]
    fn asteroid_eros_data() {
        let bodies = default_asteroids();
        let eros = bodies.iter().find(|b| b.key == "eros").unwrap();
        assert_eq!(eros.naif_id, 2_000_433);
        assert!((eros.mu_km3_s2 - 0.0004463).abs() < 1e-10);
        assert!((eros.radius_km - 9.333333333333334).abs() < 1e-8);
    }

    #[test]
    fn asteroid_conflicting_keys_prefixed() {
        let bodies = default_asteroids();
        // These asteroids share names with moons — keys get ast_ prefix
        assert!(bodies.iter().any(|b| b.key == "ast_metis")); // 9 Metis
        assert!(bodies.iter().any(|b| b.key == "ast_europa")); // 52 Europa
        assert!(bodies.iter().any(|b| b.key == "ast_galatea")); // 74 Galatea
        assert!(bodies.iter().any(|b| b.key == "ast_io")); // 85 Io
        assert!(bodies.iter().any(|b| b.key == "ast_dione")); // 106 Dione
    }

    #[test]
    fn asteroid_no_conflict_with_planets() {
        let planets = default_bodies();
        let planet_keys: std::collections::HashSet<&str> =
            planets.iter().map(|b| b.key.as_str()).collect();
        for b in default_asteroids() {
            assert!(
                !planet_keys.contains(b.key.as_str()),
                "Asteroid key '{}' conflicts with a planet/moon key",
                b.key
            );
        }
    }

    // -- Comet tests ----------------------------------------------------------

    #[test]
    fn comet_count() {
        assert_eq!(default_comets().len(), 6);
    }

    #[test]
    fn comet_halley_data() {
        let comets = default_comets();
        let halley = comets.iter().find(|b| b.key == "halley").unwrap();
        assert_eq!(halley.naif_id, 1_000_036);
        assert_eq!(halley.mu_km3_s2, 0.0);
        assert!((halley.radius_km - 5.5).abs() < 1e-10);
    }

    #[test]
    fn comet_67p_data() {
        let comets = default_comets();
        let c67p = comets.iter().find(|b| b.key == "67p").unwrap();
        assert_eq!(c67p.naif_id, 1_000_012);
        assert!((c67p.mu_km3_s2 - 6.65e-4).abs() < 1e-10);
        assert!((c67p.radius_km - 2.0).abs() < 1e-10);
    }
}
