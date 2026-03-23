/// A geodetic point on a body's surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfacePoint {
    pub lat_rad: f64,
    pub lon_rad: f64,
}

/// A single ground station visibility pass for a spacecraft.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessWindow {
    pub station_id: String,
    /// Acquisition of signal epoch (seconds from propagation t0).
    pub aos_epoch_s: f64,
    /// Loss of signal epoch (seconds from propagation t0).
    pub los_epoch_s: f64,
    /// Time of closest approach / maximum elevation epoch.
    pub tca_epoch_s: f64,
    /// Peak elevation angle during the pass.
    pub max_elevation_rad: f64,
    /// Azimuth at acquisition of signal.
    pub aos_azimuth_rad: f64,
    /// Azimuth at loss of signal.
    pub los_azimuth_rad: f64,
    /// Slant range at time of closest approach.
    pub tca_range_km: f64,
}

impl AccessWindow {
    /// Duration of the access window in seconds.
    pub fn duration_s(&self) -> f64 {
        self.los_epoch_s - self.aos_epoch_s
    }
}

/// Instantaneous sensor footprint projected onto a body surface.
#[derive(Debug, Clone)]
pub struct Footprint {
    /// Epoch of this footprint snapshot (seconds from propagation t0).
    pub epoch_s: f64,
    /// Sub-sensor ground point.
    pub center: SurfacePoint,
    /// Footprint boundary polygon vertices.
    pub boundary: Vec<SurfacePoint>,
    /// Ground area covered by the footprint.
    pub area_km2: f64,
}

/// Compact swath representation over a time series.
///
/// Uses a columnar (struct-of-arrays) layout for cache-friendly access
/// and efficient serialisation, matching the `GroundTrackTerminator` pattern.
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
/// Each index `i` corresponds to one valid footprint.  Ecliptic boundary
/// coordinates are optionally populated when a frame basis is supplied.
#[derive(Debug, Clone)]
pub struct FootprintSeries {
    pub epochs: Vec<f64>,
    pub centers_lat_deg: Vec<f64>,
    pub centers_lon_deg: Vec<f64>,
    pub areas_km2: Vec<f64>,
    /// Per-footprint boundary in body-fixed lat/lon (degrees).
    pub boundaries_lat_deg: Vec<Vec<f64>>,
    pub boundaries_lon_deg: Vec<Vec<f64>>,
    /// Per-footprint boundary in ecliptic (inertial) Cartesian km.
    /// Absent when no frame basis was provided.
    pub boundaries_ecl_km: Option<Vec<Vec<[f64; 3]>>>,
    /// Original trajectory indices for each footprint (for frame basis lookup).
    pub source_indices: Vec<usize>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn access_window_duration_returns_los_minus_aos() {
        let w = AccessWindow {
            station_id: "DSS-14".into(),
            aos_epoch_s: 100.0,
            los_epoch_s: 700.0,
            tca_epoch_s: 400.0,
            max_elevation_rad: 0.5,
            aos_azimuth_rad: 1.0,
            los_azimuth_rad: 2.0,
            tca_range_km: 500.0,
        };
        assert!((w.duration_s() - 600.0).abs() < 1e-12);
    }
}
