use std::f64::consts::{FRAC_PI_2, PI};

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// A geodetic point on a body's surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeodeticPoint {
    lat_rad: f64,
    lon_rad: f64,
}

impl GeodeticPoint {
    /// Create a normalized geodetic point in radians.
    pub fn new(lat_rad: f64, lon_rad: f64) -> LeibnizResult<Self> {
        if !lat_rad.is_finite() || !(-FRAC_PI_2..=FRAC_PI_2).contains(&lat_rad) {
            return Err(LeibnizError::validation(
                "geodetic latitude must be finite and in [-PI/2, PI/2]",
            ));
        }
        if !lon_rad.is_finite() || !(-PI..=PI).contains(&lon_rad) {
            return Err(LeibnizError::validation(
                "geodetic longitude must be finite and in [-PI, PI]",
            ));
        }
        Ok(Self {
            lat_rad,
            lon_rad: if lon_rad == PI { -PI } else { lon_rad },
        })
    }

    /// Geodetic latitude in radians.
    pub fn lat_rad(self) -> f64 {
        self.lat_rad
    }

    /// Canonical geodetic longitude in radians, in `[-PI, PI)`.
    pub fn lon_rad(self) -> f64 {
        self.lon_rad
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geodetic_point_rejects_nonfinite_or_out_of_domain_coordinates() {
        for latitude in [
            f64::NEG_INFINITY,
            -FRAC_PI_2 - 1.0e-12,
            FRAC_PI_2 + 1.0e-12,
            f64::INFINITY,
            f64::NAN,
        ] {
            assert!(GeodeticPoint::new(latitude, 0.0).is_err());
        }
        for longitude in [
            f64::NEG_INFINITY,
            -PI - 1.0e-12,
            PI + 1.0e-12,
            f64::INFINITY,
            f64::NAN,
        ] {
            assert!(GeodeticPoint::new(0.0, longitude).is_err());
        }
    }

    #[test]
    fn geodetic_point_accepts_closed_latitude_bounds_and_canonicalizes_positive_pi() {
        assert_eq!(
            GeodeticPoint::new(-FRAC_PI_2, -PI).unwrap(),
            GeodeticPoint::new(-FRAC_PI_2, PI).unwrap()
        );
        assert_eq!(GeodeticPoint::new(FRAC_PI_2, PI).unwrap().lon_rad(), -PI);
    }
}

/// Instantaneous sensor footprint projected onto a body surface.
#[derive(Debug, Clone)]
pub struct Footprint {
    /// Epoch of this footprint snapshot (seconds from propagation t0).
    pub epoch_s: f64,
    /// Sub-sensor ground point.
    pub center: GeodeticPoint,
    /// Footprint boundary polygon vertices.
    pub boundary: Vec<GeodeticPoint>,
    /// Ground area covered by the footprint.
    pub area_km2: f64,
}

/// Compact swath representation over a time series.
///
/// Uses a columnar (struct-of-arrays) layout for cache-friendly access
/// and efficient serialisation, matching the `Terminator` pattern.
#[derive(Debug, Clone)]
pub struct SwathStrip {
    pub epochs: Vec<f64>,
    pub center_lat: Vec<f64>,
    pub center_lon: Vec<f64>,
    pub left_lat: Vec<f64>,
    pub left_lon: Vec<f64>,
    pub right_lat: Vec<f64>,
    pub right_lon: Vec<f64>,
    pub swath_width_km: Vec<f64>,
}

/// Columnar result from a footprint series computation.
///
/// Each index `i` corresponds to one valid footprint. Ecliptic boundary
/// coordinates are populated only when aligned frame-basis and body-center
/// samples are both supplied.
#[derive(Debug, Clone)]
pub struct FootprintSeries {
    pub epochs: Vec<f64>,
    pub centers_lat_deg: Vec<f64>,
    pub centers_lon_deg: Vec<f64>,
    pub areas_km2: Vec<f64>,
    /// Per-footprint boundary in body-fixed lat/lon (degrees).
    pub boundaries_lat_deg: Vec<Vec<f64>>,
    pub boundaries_lon_deg: Vec<Vec<f64>>,
    /// Per-footprint boundary in absolute ecliptic (inertial) Cartesian km.
    /// Absent when no aligned frame-basis/body-center series was provided.
    pub boundaries_ecl_km: Option<Vec<Vec<[f64; 3]>>>,
    /// Original trajectory indices for each footprint (for frame basis lookup).
    pub source_indices: Vec<usize>,
}

impl FootprintSeries {
    /// Validate the columnar row contract before transport serialization.
    pub fn validate_alignment(&self) -> LeibnizResult<()> {
        let expected = self.epochs.len();
        for (label, actual) in [
            ("centers_lat_deg", self.centers_lat_deg.len()),
            ("centers_lon_deg", self.centers_lon_deg.len()),
            ("areas_km2", self.areas_km2.len()),
            ("boundaries_lat_deg", self.boundaries_lat_deg.len()),
            ("boundaries_lon_deg", self.boundaries_lon_deg.len()),
            ("source_indices", self.source_indices.len()),
        ] {
            if actual != expected {
                return Err(LeibnizError::dimension_mismatch(label, expected, actual));
            }
        }
        if let Some(ecliptic) = &self.boundaries_ecl_km
            && ecliptic.len() != expected
        {
            return Err(LeibnizError::dimension_mismatch(
                "boundaries_ecl_km",
                expected,
                ecliptic.len(),
            ));
        }
        for row in 0..expected {
            let vertices = self.boundaries_lat_deg[row].len();
            if self.boundaries_lon_deg[row].len() != vertices {
                return Err(LeibnizError::dimension_mismatch(
                    format!("boundaries_lon_deg[{row}]"),
                    vertices,
                    self.boundaries_lon_deg[row].len(),
                ));
            }
            if let Some(ecliptic) = &self.boundaries_ecl_km
                && ecliptic[row].len() != vertices
            {
                return Err(LeibnizError::dimension_mismatch(
                    format!("boundaries_ecl_km[{row}]"),
                    vertices,
                    ecliptic[row].len(),
                ));
            }
        }
        Ok(())
    }
}
