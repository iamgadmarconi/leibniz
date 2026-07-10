use std::f64::consts::PI;

// Single home for ENU/topocentric math is `environment/frames/topocentric.rs`;
// these re-exports keep existing import paths working with zero duplication.
pub use crate::environment::frames::topocentric::{
    geodetic_to_ecef_spherical, surface_normal_spherical,
};
use crate::{
    analysis::budget::AnalysisBudget,
    environment::{
        bodies::{BodyRegistryKey, IntoBodyRegistryKey},
        frames::{
            Frame,
            topocentric::{self, TopocentricFrame},
        },
    },
    math::numerics::math::sub3,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Validated body-fixed geodetic location shared by station and surface-point
/// domain values.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BodyFixedLocation {
    lat_rad: f64,
    lon_rad: f64,
    alt_km: f64,
    body_name: BodyRegistryKey,
    body_radius_km: f64,
}

impl BodyFixedLocation {
    pub(crate) fn new(
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
        body_name: impl IntoBodyRegistryKey,
        body_radius_km: f64,
    ) -> LeibnizResult<Self> {
        if !lat_deg.is_finite() || !(-90.0..=90.0).contains(&lat_deg) {
            return Err(LeibnizError::validation(
                "lat_deg must be finite and in [-90, 90]",
            ));
        }
        if !lon_deg.is_finite() || !(-180.0..=180.0).contains(&lon_deg) {
            return Err(LeibnizError::validation(
                "lon_deg must be finite and in [-180, 180]",
            ));
        }
        if !alt_km.is_finite() || alt_km < 0.0 {
            return Err(LeibnizError::validation(
                "alt_km must be finite and greater than or equal to zero",
            ));
        }
        if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
            return Err(LeibnizError::validation(
                "body_radius_km must be finite and greater than zero",
            ));
        }
        if !(body_radius_km + alt_km).is_finite() {
            return Err(LeibnizError::validation(
                "body_radius_km + alt_km must be finite",
            ));
        }

        // +180 and -180 describe the same meridian. Store one canonical
        // representation so equality and serialized getters cannot disagree.
        let lon_rad = if lon_deg == 180.0 {
            -PI
        } else {
            lon_deg.to_radians()
        };
        Ok(Self {
            lat_rad: lat_deg.to_radians(),
            lon_rad,
            alt_km,
            body_name: body_name.into_body_registry_key(),
            body_radius_km,
        })
    }

    pub(crate) fn lat_rad(&self) -> f64 {
        self.lat_rad
    }

    pub(crate) fn lon_rad(&self) -> f64 {
        self.lon_rad
    }

    pub(crate) fn alt_km(&self) -> f64 {
        self.alt_km
    }

    pub(crate) fn body_name(&self) -> &BodyRegistryKey {
        &self.body_name
    }

    pub(crate) fn body_radius_km(&self) -> f64 {
        self.body_radius_km
    }

    pub(crate) fn frame(&self) -> Frame {
        Frame::body_j2000(&self.body_name)
    }
}

/// Ground station specification for access and visibility analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct GroundStationSpec {
    id: String,
    location: BodyFixedLocation,
    min_elevation_rad: f64,
}

impl GroundStationSpec {
    /// Create a fully specified, validated ground station.
    ///
    /// # Errors
    ///
    /// Rejects an empty identity, non-finite values, latitude outside
    /// `[-90, 90]`, longitude outside `[-180, 180]`, negative altitude,
    /// non-positive body radius, or elevation mask outside `(-90, 90)`.
    #[allow(
        clippy::too_many_arguments,
        reason = "The validated station boundary keeps each physical coordinate and body field explicit."
    )]
    pub fn new(
        id: impl Into<String>,
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
        min_elevation_deg: f64,
        body_name: impl IntoBodyRegistryKey,
        body_radius_km: f64,
    ) -> LeibnizResult<Self> {
        let id = id.into();
        let id = id.trim();
        if id.is_empty() {
            return Err(LeibnizError::validation(
                "ground station id must be non-empty",
            ));
        }
        if id.chars().any(char::is_control) {
            return Err(LeibnizError::validation(
                "ground station id must not contain control characters",
            ));
        }
        if !min_elevation_deg.is_finite() || min_elevation_deg <= -90.0 || min_elevation_deg >= 90.0
        {
            return Err(LeibnizError::validation(
                "min_elevation_deg must be finite and in (-90, 90)",
            ));
        }
        Ok(Self {
            id: id.to_owned(),
            location: BodyFixedLocation::new(lat_deg, lon_deg, alt_km, body_name, body_radius_km)?,
            min_elevation_rad: min_elevation_deg.to_radians(),
        })
    }

    pub fn id(&self) -> &str {
        &self.id
    }

    pub fn lat_rad(&self) -> f64 {
        self.location.lat_rad()
    }

    pub fn lon_rad(&self) -> f64 {
        self.location.lon_rad()
    }

    pub fn alt_km(&self) -> f64 {
        self.location.alt_km()
    }

    pub fn min_elevation_rad(&self) -> f64 {
        self.min_elevation_rad
    }

    pub fn body_name(&self) -> &BodyRegistryKey {
        self.location.body_name()
    }

    pub fn body_radius_km(&self) -> f64 {
        self.location.body_radius_km()
    }

    pub fn frame(&self) -> Frame {
        self.location.frame()
    }
}

impl Validatable for GroundStationSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // Construction is the only field-writing path; this adapter remains
        // for generic request types that uniformly consume `Validated<T>`.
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
    pub(crate) fn from_spec(station: &GroundStationSpec) -> Self {
        let frame = topocentric_from_spec(station);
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
pub(crate) fn topocentric_from_spec(station: &GroundStationSpec) -> TopocentricFrame {
    TopocentricFrame::from_geodetic_spherical(
        station.lat_rad(),
        station.lon_rad(),
        station.alt_km(),
        station.body_radius_km(),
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
) -> LeibnizResult<Vec<f64>> {
    compute_elevation_series_with_budget(station, positions_body_fixed, AnalysisBudget::default())
}

/// Compute elevation angles under an explicit checked resource budget.
pub fn compute_elevation_series_with_budget(
    station: &GroundStationSpec,
    positions_body_fixed: &[[f64; 3]],
    budget: AnalysisBudget,
) -> LeibnizResult<Vec<f64>> {
    budget.validate_sample_count(positions_body_fixed.len())?;
    let sg = StationGeometry::from_spec(station);
    Ok(positions_body_fixed
        .iter()
        .map(|pos| compute_elevation(*pos, &sg))
        .collect())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    const TOL: f64 = 1e-10;
    const EARTH_R: f64 = 6378.137;

    fn station(id: &str, lat_deg: f64, lon_deg: f64) -> GroundStationSpec {
        GroundStationSpec::new(id, lat_deg, lon_deg, 0.0, 5.0, "earth", EARTH_R)
            .expect("test station must be valid")
    }

    #[test]
    fn new_converts_degrees_to_radians() {
        let gs = station("test", 35.0, -117.0);
        assert!((gs.lat_rad() - 35.0_f64.to_radians()).abs() < TOL);
        assert!((gs.lon_rad() - (-117.0_f64).to_radians()).abs() < TOL);
    }

    #[test]
    fn constructor_stores_explicit_elevation() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0, 0.0, 12.0, "earth", EARTH_R).unwrap();
        assert!((gs.min_elevation_rad() - 12.0_f64.to_radians()).abs() < TOL);
    }

    #[test]
    fn constructor_stores_explicit_altitude() {
        let gs = GroundStationSpec::new("test", 0.0, 0.0, 1.0, 5.0, "earth", EARTH_R).unwrap();
        assert!((gs.alt_km() - 1.0).abs() < TOL);
    }

    #[test]
    fn constructor_canonicalizes_positive_antimeridian() {
        let gs = station("test", 0.0, 180.0);
        assert_eq!(gs.lon_rad(), -PI);
    }

    #[test]
    fn validates_valid_station() {
        let gs = station("DSS-14", 35.426, -116.890);
        assert!(gs.validate().is_ok());
    }

    #[test]
    fn validation_canonicalizes_body_registry_identity() {
        let station =
            GroundStationSpec::new("test", 0.0, 0.0, 0.0, 5.0, "  Earth\t Orbit ", EARTH_R)
                .expect("body identity should canonicalize");

        assert_eq!(station.body_name().as_str(), "earth_orbit");
    }

    #[test]
    fn body_identity_is_validated_before_station_construction() {
        let error = BodyRegistryKey::new(" \t ")
            .expect_err("empty body identity must fail before entering a station");

        assert!(error.to_string().contains("non-empty"));
    }

    #[test]
    fn rejects_latitude_out_of_range() {
        assert!(GroundStationSpec::new("bad", 100.0, 0.0, 0.0, 5.0, "earth", EARTH_R).is_err());
    }

    #[test]
    fn accepts_pole_latitude() {
        assert!(
            GroundStationSpec::new("south-pole", 90.0, 0.0, 0.0, 5.0, "earth", EARTH_R,).is_ok()
        );
    }

    #[test]
    fn rejects_negative_altitude() {
        assert!(GroundStationSpec::new("test", 0.0, 0.0, -1.0, 5.0, "earth", EARTH_R).is_err());
    }

    #[test]
    fn rejects_nan_longitude() {
        assert!(GroundStationSpec::new("test", 0.0, f64::NAN, 0.0, 5.0, "earth", EARTH_R).is_err());
    }

    #[test]
    fn rejects_degenerate_body_radius() {
        for bad in [0.0, -6378.137, f64::NAN, f64::INFINITY] {
            let err = GroundStationSpec::new("test", 0.0, 0.0, 0.0, 5.0, "earth", bad)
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
        let station =
            GroundStationSpec::new("del", 38.4, -76.1, 0.42, 5.0, "earth", EARTH_R).unwrap();
        let frame = topocentric_from_spec(&station);
        let sat_points: Vec<[f64; 3]> = (0..10)
            .map(|k| {
                let a = 0.37 * k as f64;
                [7000.0 * a.cos(), 7000.0 * a.sin(), 1500.0 * (a * 0.5).sin()]
            })
            .collect();
        let elevations = compute_elevation_series(&station, &sat_points).unwrap();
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
        let station = GroundStationSpec::new("eq", 0.0, 0.0, 0.0, 0.0, "earth", EARTH_R).unwrap();
        let positions = vec![
            [EARTH_R + 500.0, 0.0, 0.0], // directly overhead
            [0.0, EARTH_R + 500.0, 0.0], // 90 deg east
        ];
        let elevations = compute_elevation_series(&station, &positions).unwrap();
        assert_eq!(elevations.len(), 2);
        assert!(
            (elevations[0] - FRAC_PI_2).abs() < 1e-6,
            "overhead should be ~90 deg"
        );
        assert!(elevations[1] < 0.2, "90 deg away should have low elevation");
    }

    #[test]
    fn compute_elevation_series_applies_an_explicit_lower_budget() {
        let station = GroundStationSpec::new("eq", 0.0, 0.0, 0.0, 0.0, "earth", EARTH_R).unwrap();
        let defaults = AnalysisBudget::default();
        let lower = AnalysisBudget::new(
            1,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();

        let error = compute_elevation_series_with_budget(
            &station,
            &[[EARTH_R + 500.0, 0.0, 0.0]; 2],
            lower,
        )
        .expect_err("two samples must exceed an explicit one-sample budget");

        assert!(error.to_string().contains("supported limit of 1"));
    }
}
