use std::f64::consts::FRAC_PI_2;

use crate::{
    environment::frames::topocentric::{self, TopocentricFrame},
    math::numerics::math::sub3,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated, require_finite, require_in_open_interval},
    },
};

// Single home for ENU/topocentric math is `environment/frames/topocentric.rs`;
// these re-exports keep existing import paths working with zero duplication.
pub use crate::environment::frames::topocentric::{
    geodetic_to_ecef_spherical, surface_normal_spherical,
};

/// Ground station specification for access and visibility analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct GroundStationSpec {
    pub id: String,
    /// Geodetic latitude in radians.
    pub lat_rad: f64,
    /// Geodetic longitude in radians (east-positive).
    pub lon_rad: f64,
    /// Altitude above the reference sphere in km.
    pub alt_km: f64,
    /// Minimum elevation angle above the local horizon for visibility.
    pub min_elevation_rad: f64,
    /// Name of the parent body (lowercase catalog key, e.g. "earth").
    pub body_name: String,
    /// Equatorial radius of the parent body in km.
    pub body_radius_km: f64,
}

impl GroundStationSpec {
    /// Create a ground station from geodetic coordinates in degrees.
    ///
    /// Defaults: altitude = 0 km, minimum elevation = 5°.
    pub fn new(id: impl Into<String>, lat_deg: f64, lon_deg: f64) -> Self {
        Self {
            id: id.into(),
            lat_rad: lat_deg.to_radians(),
            lon_rad: lon_deg.to_radians(),
            alt_km: 0.0,
            min_elevation_rad: 5.0_f64.to_radians(),
            body_name: "earth".to_string(),
            body_radius_km: 6378.137,
        }
    }

    /// Set the altitude above the reference sphere.
    pub fn with_altitude(mut self, alt_km: f64) -> Self {
        self.alt_km = alt_km;
        self
    }

    /// Set the minimum elevation mask in degrees.
    pub fn with_min_elevation_deg(mut self, deg: f64) -> Self {
        self.min_elevation_rad = deg.to_radians();
        self
    }

    /// Set the parent body (name and equatorial radius).
    pub fn with_body(mut self, name: impl Into<String>, radius_km: f64) -> Self {
        self.body_name = name.into();
        self.body_radius_km = radius_km;
        self
    }
}

impl Validatable for GroundStationSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // Latitude: closed interval [-PI/2, PI/2] (poles are valid locations)
        if !self.lat_rad.is_finite() || self.lat_rad < -FRAC_PI_2 || self.lat_rad > FRAC_PI_2 {
            return Err(LeibnizError::validation(
                "lat_rad must be finite and in [-PI/2, PI/2]",
            ));
        }
        require_finite(self.lon_rad, "lon_rad")?;
        if !self.alt_km.is_finite() || self.alt_km < 0.0 {
            return Err(LeibnizError::validation("alt_km must be finite and >= 0"));
        }
        require_in_open_interval(
            self.min_elevation_rad,
            -FRAC_PI_2,
            FRAC_PI_2,
            "min_elevation_rad",
        )?;
        // A zero radius puts the site at the body center, a negative one at
        // the antipode with an inverted ENU basis, and NaN flows to NaN site
        // ECEF — all silently wrong geometry, so reject here.
        if !self.body_radius_km.is_finite() || self.body_radius_km <= 0.0 {
            return Err(LeibnizError::validation(
                "body_radius_km must be finite and > 0",
            ));
        }
        Ok(Validated::new(self))
    }
}

// ---------------------------------------------------------------------------
// ENU geometry — thin delegation to `environment/frames/topocentric.rs`
// (Vallado Algorithm 27, ESA Navipedia). No rotation math lives here.
// ---------------------------------------------------------------------------

/// Precomputed station topocentric frame to avoid redundant sin/cos in loops.
///
/// Shared with [`crate::analysis::access::constraint::ElevationConstraint`] so
/// the ENU convention lives in exactly one place: [`TopocentricFrame`].
pub(crate) struct StationGeometry {
    pub(crate) ecef: [f64; 3],
    frame: TopocentricFrame,
}

impl StationGeometry {
    pub(crate) fn from_spec(station: &GroundStationSpec, body_radius_km: f64) -> Self {
        let frame = topocentric_from_spec(station, body_radius_km);
        Self {
            ecef: frame.ecef_km(),
            frame,
        }
    }
}

/// Build the public [`TopocentricFrame`] for a ground station spec.
///
/// Convenience for consumers (e.g. the comms link chain) that need the full
/// az/el/range interface rather than elevation alone.
pub(crate) fn topocentric_from_spec(
    station: &GroundStationSpec,
    body_radius_km: f64,
) -> TopocentricFrame {
    TopocentricFrame::from_geodetic_spherical(
        station.lat_rad,
        station.lon_rad,
        station.alt_km,
        body_radius_km,
    )
}

/// Rotate an ECEF range vector into the ENU (East-North-Up) frame.
#[inline]
pub(crate) fn ecef_to_enu(range_ecef: [f64; 3], sg: &StationGeometry) -> [f64; 3] {
    sg.frame.ecef_to_enu(range_ecef)
}

/// Elevation angle from ENU components (radians, −π/2 to +π/2).
#[inline]
pub(crate) fn elevation_from_enu(enu: [f64; 3]) -> f64 {
    topocentric::elevation_from_enu(enu)
}

/// Compute elevation for a satellite at `sat_ecef` as seen from a station.
#[inline]
pub(crate) fn compute_elevation(sat_ecef: [f64; 3], sg: &StationGeometry) -> f64 {
    let range = sub3(sat_ecef, sg.ecef);
    elevation_from_enu(ecef_to_enu(range, sg))
}

/// Compute elevation angle at each trajectory timestep.
///
/// Returns one elevation value (radians) per position sample.
pub fn compute_elevation_series(
    station: &GroundStationSpec,
    positions_body_fixed: &[[f64; 3]],
    body_radius_km: f64,
) -> Vec<f64> {
    let sg = StationGeometry::from_spec(station, body_radius_km);
    positions_body_fixed
        .iter()
        .map(|pos| compute_elevation(*pos, &sg))
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    const TOL: f64 = 1e-10;
    const EARTH_R: f64 = 6378.137;

    #[test]
    fn new_converts_degrees_to_radians() {
        let gs = GroundStationSpec::new("test", 35.0, -117.0);
        assert!((gs.lat_rad - 35.0_f64.to_radians()).abs() < TOL);
        assert!((gs.lon_rad - (-117.0_f64).to_radians()).abs() < TOL);
    }

    #[test]
    fn default_elevation_is_five_degrees() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0);
        assert!((gs.min_elevation_rad - 5.0_f64.to_radians()).abs() < TOL);
    }

    #[test]
    fn with_altitude_sets_alt() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0).with_altitude(1.0);
        assert!((gs.alt_km - 1.0).abs() < TOL);
    }

    #[test]
    fn with_min_elevation_sets_radians() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0).with_min_elevation_deg(10.0);
        assert!((gs.min_elevation_rad - 10.0_f64.to_radians()).abs() < TOL);
    }

    #[test]
    fn validates_valid_station() {
        let gs = GroundStationSpec::new("DSS-14", 35.426, -116.890);
        assert!(gs.validate().is_ok());
    }

    #[test]
    fn rejects_latitude_out_of_range() {
        let gs = GroundStationSpec::new("bad", 100.0, 0.0);
        assert!(gs.validate().is_err());
    }

    #[test]
    fn accepts_pole_latitude() {
        let gs = GroundStationSpec::new("south-pole", 90.0, 0.0);
        assert!(gs.validate().is_ok());
    }

    #[test]
    fn rejects_negative_altitude() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0).with_altitude(-1.0);
        assert!(gs.validate().is_err());
    }

    #[test]
    fn rejects_nan_longitude() {
        let mut gs = GroundStationSpec::new("test", 0.0, 0.0);
        gs.lon_rad = f64::NAN;
        assert!(gs.validate().is_err());
    }

    #[test]
    fn rejects_degenerate_body_radius() {
        for bad in [0.0, -6378.137, f64::NAN, f64::INFINITY] {
            let gs = GroundStationSpec::new("test", 0.0, 0.0).with_body("earth", bad);
            let err = gs
                .validate()
                .map(drop)
                .expect_err("degenerate body radius must be rejected");
            assert!(
                err.to_string().contains("body_radius_km"),
                "message should name body_radius_km, got: {err}"
            );
        }
    }

    #[test]
    fn geodetic_to_ecef_equator_zero_longitude() {
        let pos = geodetic_to_ecef_spherical(0.0, 0.0, 0.0, EARTH_R);
        assert!((pos[0] - EARTH_R).abs() < TOL);
        assert!(pos[1].abs() < TOL);
        assert!(pos[2].abs() < TOL);
    }

    #[test]
    fn geodetic_to_ecef_north_pole() {
        let pos = geodetic_to_ecef_spherical(FRAC_PI_2, 0.0, 0.0, EARTH_R);
        assert!(pos[0].abs() < TOL);
        assert!(pos[1].abs() < TOL);
        assert!((pos[2] - EARTH_R).abs() < TOL);
    }

    #[test]
    fn geodetic_to_ecef_with_altitude() {
        let pos = geodetic_to_ecef_spherical(0.0, 0.0, 100.0, EARTH_R);
        assert!((pos[0] - (EARTH_R + 100.0)).abs() < TOL);
        assert!(pos[1].abs() < TOL);
        assert!(pos[2].abs() < TOL);
    }

    #[test]
    fn geodetic_to_ecef_south_pole() {
        let pos = geodetic_to_ecef_spherical(-FRAC_PI_2, 0.0, 0.0, EARTH_R);
        assert!(pos[0].abs() < TOL);
        assert!(pos[1].abs() < TOL);
        assert!((pos[2] - (-EARTH_R)).abs() < TOL);
    }

    #[test]
    fn geodetic_to_ecef_longitude_90() {
        let pos = geodetic_to_ecef_spherical(0.0, PI / 2.0, 0.0, EARTH_R);
        assert!(pos[0].abs() < TOL);
        assert!((pos[1] - EARTH_R).abs() < TOL);
        assert!(pos[2].abs() < TOL);
    }

    #[test]
    fn surface_normal_equator() {
        let n = surface_normal_spherical(0.0, 0.0);
        assert!((n[0] - 1.0).abs() < TOL);
        assert!(n[1].abs() < TOL);
        assert!(n[2].abs() < TOL);
    }

    #[test]
    fn surface_normal_north_pole() {
        let n = surface_normal_spherical(FRAC_PI_2, 0.0);
        assert!(n[0].abs() < TOL);
        assert!(n[1].abs() < TOL);
        assert!((n[2] - 1.0).abs() < TOL);
    }

    /// Proves station.rs delegates to the topocentric single home with no
    /// duplicate or diverging math.
    #[test]
    fn delegation_equivalence() {
        let station = GroundStationSpec::new("del", 38.4, -76.1).with_altitude(0.42);
        let frame = topocentric_from_spec(&station, EARTH_R);
        let sat_points: Vec<[f64; 3]> = (0..10)
            .map(|k| {
                let a = 0.37 * k as f64;
                [
                    7000.0 * a.cos(),
                    7000.0 * a.sin(),
                    1500.0 * (a * 0.5).sin(),
                ]
            })
            .collect();
        let elevations = compute_elevation_series(&station, &sat_points, EARTH_R);
        for (pos, el) in sat_points.iter().zip(&elevations) {
            let aer = frame.azelrange(*pos);
            assert!(
                (aer.elevation_rad - el).abs() < 1e-14,
                "elevation mismatch: {} vs {}",
                aer.elevation_rad,
                el
            );
        }
    }

    #[test]
    fn compute_elevation_series_matches_manual() {
        let station = GroundStationSpec::new("eq", 0.0, 0.0).with_min_elevation_deg(0.0);
        let positions = vec![
            [EARTH_R + 500.0, 0.0, 0.0], // directly overhead
            [0.0, EARTH_R + 500.0, 0.0], // 90 deg east
        ];
        let elevations = compute_elevation_series(&station, &positions, EARTH_R);
        assert_eq!(elevations.len(), 2);
        assert!(
            (elevations[0] - FRAC_PI_2).abs() < 1e-6,
            "overhead should be ~90 deg"
        );
        assert!(elevations[1] < 0.2, "90 deg away should have low elevation");
    }
}
