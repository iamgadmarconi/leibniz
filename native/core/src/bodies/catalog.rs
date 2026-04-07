//! Static body catalog — solar system bodies with physical parameters.
//!
//! Data is numerically identical to Python's `_RAW_BODIES` in
//! `python/leibniz/catalog/bodies.py`.

use super::{AtmosphereParams, BodyPhysicalData, CelestialBody};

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
                pole_dec_deg: 66.56,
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
}
