use std::f64::consts::TAU;

use crate::{
    coverage::{
        station::{GroundStationSpec, geodetic_to_ecef_spherical},
        types::AccessWindow,
    },
    numerics::{
        math::{norm3, sub3},
        rootfinding,
    },
};

/// Algorithm tuning parameters for access window detection.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessConfig {
    /// Brent root-finder tolerance for AOS/LOS epoch (seconds).
    pub brent_tol_s: f64,
    /// Maximum Brent iterations for AOS/LOS refinement.
    pub brent_max_iter: usize,
    /// Golden section tolerance for TCA epoch (seconds).
    pub tca_tol_s: f64,
    /// Maximum golden section iterations for TCA search.
    pub tca_max_iter: usize,
}

impl Default for AccessConfig {
    fn default() -> Self {
        Self {
            brent_tol_s: 1e-3,
            brent_max_iter: 50,
            tca_tol_s: 1.0,
            tca_max_iter: 50,
        }
    }
}

/// Precomputed station constants to avoid redundant trig in the inner loop.
struct StationGeometry {
    ecef: [f64; 3],
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
    min_elevation_rad: f64,
}

impl StationGeometry {
    fn from_spec(station: &GroundStationSpec, body_radius_km: f64) -> Self {
        let (sin_lat, cos_lat) = station.lat_rad.sin_cos();
        let (sin_lon, cos_lon) = station.lon_rad.sin_cos();
        Self {
            ecef: geodetic_to_ecef_spherical(
                station.lat_rad,
                station.lon_rad,
                station.alt_km,
                body_radius_km,
            ),
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
            min_elevation_rad: station.min_elevation_rad,
        }
    }
}

// ---------------------------------------------------------------------------
// Geometric primitives (ENU convention — Vallado Algorithm 27, ESA Navipedia)
// ---------------------------------------------------------------------------

/// Rotate an ECEF range vector into the ENU (East-North-Up) frame.
#[inline]
fn ecef_to_enu(range_ecef: [f64; 3], sg: &StationGeometry) -> [f64; 3] {
    let [dx, dy, dz] = range_ecef;
    let e = -sg.sin_lon * dx + sg.cos_lon * dy;
    let n = -sg.sin_lat * sg.cos_lon * dx - sg.sin_lat * sg.sin_lon * dy + sg.cos_lat * dz;
    let u = sg.cos_lat * sg.cos_lon * dx + sg.cos_lat * sg.sin_lon * dy + sg.sin_lat * dz;
    [e, n, u]
}

/// Elevation angle from ENU components (radians, −π/2 to +π/2).
#[inline]
fn elevation_from_enu(enu: [f64; 3]) -> f64 {
    let [e, n, u] = enu;
    u.atan2((e * e + n * n).sqrt())
}

/// Azimuth from ENU components (radians, 0 to 2π, clockwise from North).
#[inline]
fn azimuth_from_enu(enu: [f64; 3]) -> f64 {
    let [e, n, _] = enu;
    let az = e.atan2(n);
    if az < 0.0 { az + TAU } else { az }
}

/// Compute elevation for a satellite at `sat_ecef` as seen from a station.
#[inline]
fn compute_elevation(sat_ecef: [f64; 3], sg: &StationGeometry) -> f64 {
    let range = sub3(sat_ecef, sg.ecef);
    let enu = ecef_to_enu(range, sg);
    elevation_from_enu(enu)
}

/// Compute azimuth and slant range for a satellite at `sat_ecef`.
#[inline]
fn compute_az_range(sat_ecef: [f64; 3], sg: &StationGeometry) -> (f64, f64) {
    let range = sub3(sat_ecef, sg.ecef);
    let enu = ecef_to_enu(range, sg);
    (azimuth_from_enu(enu), norm3(range))
}

/// Linearly interpolate a body-fixed position between two trajectory samples.
#[inline]
fn lerp_pos(pos_lo: [f64; 3], pos_hi: [f64; 3], f: f64) -> [f64; 3] {
    let g = 1.0 - f;
    [
        g * pos_lo[0] + f * pos_hi[0],
        g * pos_lo[1] + f * pos_hi[1],
        g * pos_lo[2] + f * pos_hi[2],
    ]
}

/// Elevation at an arbitrary time between two trajectory samples.
fn elevation_at(
    t: f64,
    t_lo: f64,
    t_hi: f64,
    pos_lo: [f64; 3],
    pos_hi: [f64; 3],
    sg: &StationGeometry,
) -> f64 {
    let dt = t_hi - t_lo;
    let f = if dt.abs() < f64::EPSILON {
        0.0
    } else {
        (t - t_lo) / dt
    };
    compute_elevation(lerp_pos(pos_lo, pos_hi, f), sg)
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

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

/// Find all access windows for a satellite trajectory as seen from a ground station.
///
/// # Arguments
/// * `station` — ground station specification (lat/lon/alt/min_elevation)
/// * `positions_body_fixed` — satellite positions in body-fixed ECEF (km), one per timestep
/// * `times` — epoch of each position sample (seconds from propagation t₀, monotonically increasing)
/// * `body_radius_km` — reference body radius for geodetic-to-ECEF conversion
/// * `config` — algorithm tuning parameters
///
/// Positions and times must have the same length.
pub fn find_access_windows(
    station: &GroundStationSpec,
    positions_body_fixed: &[[f64; 3]],
    times: &[f64],
    body_radius_km: f64,
    config: &AccessConfig,
) -> Vec<AccessWindow> {
    let n = positions_body_fixed.len();
    if n == 0 || n != times.len() {
        return Vec::new();
    }

    let sg = StationGeometry::from_spec(station, body_radius_km);

    // Phase 1: evaluate elevation at every trajectory timestep
    let elevations: Vec<f64> = positions_body_fixed
        .iter()
        .map(|pos| compute_elevation(*pos, &sg))
        .collect();

    let min_el = sg.min_elevation_rad;

    // Phase 2: scan for threshold crossings and collect raw (AOS, LOS) brackets
    let mut windows = Vec::new();
    let mut aos_pending: Option<f64> = None;

    // Handle already-visible at start
    if elevations[0] >= min_el {
        aos_pending = Some(times[0]);
    }

    for i in 0..n - 1 {
        let g_curr = elevations[i] - min_el;
        let g_next = elevations[i + 1] - min_el;

        if g_curr < 0.0 && g_next >= 0.0 {
            // Rising crossing — AOS bracketed in [i, i+1]
            let t_aos = refine_crossing(
                times[i],
                times[i + 1],
                positions_body_fixed[i],
                positions_body_fixed[i + 1],
                &sg,
                config,
            );
            aos_pending = Some(t_aos);
        } else if g_curr >= 0.0 && g_next < 0.0 {
            // Setting crossing — LOS bracketed in [i, i+1]
            if let Some(t_aos) = aos_pending.take() {
                let t_los = refine_crossing(
                    times[i],
                    times[i + 1],
                    positions_body_fixed[i],
                    positions_body_fixed[i + 1],
                    &sg,
                    config,
                );
                let window = build_window(
                    &station.id,
                    t_aos,
                    t_los,
                    times,
                    positions_body_fixed,
                    &sg,
                    config,
                );
                windows.push(window);
            }
        }
    }

    // Handle still-visible at end (open pass)
    if let Some(t_aos) = aos_pending {
        let t_los = times[n - 1];
        let window = build_window(
            &station.id,
            t_aos,
            t_los,
            times,
            positions_body_fixed,
            &sg,
            config,
        );
        windows.push(window);
    }

    windows
}

/// Find access windows across multiple ground stations.
///
/// Calls `find_access_windows` for each station, concatenates results sorted by AOS epoch.
pub fn find_access_windows_multi(
    stations: &[GroundStationSpec],
    positions_body_fixed: &[[f64; 3]],
    times: &[f64],
    body_radius_km: f64,
    config: &AccessConfig,
) -> Vec<AccessWindow> {
    let mut all: Vec<AccessWindow> = stations
        .iter()
        .flat_map(|s| find_access_windows(s, positions_body_fixed, times, body_radius_km, config))
        .collect();
    all.sort_by(|a, b| a.aos_epoch_s.total_cmp(&b.aos_epoch_s));
    all
}

/// Aggregate statistics for a set of access windows.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessSummary {
    pub total_access_time_s: f64,
    pub max_gap_s: f64,
    pub mean_gap_s: f64,
    pub num_passes: usize,
}

/// Compute aggregate statistics from access windows (assumed sorted by AOS).
pub fn summarise_access(windows: &[AccessWindow], total_span_s: f64) -> AccessSummary {
    if windows.is_empty() {
        return AccessSummary {
            total_access_time_s: 0.0,
            max_gap_s: total_span_s,
            mean_gap_s: total_span_s,
            num_passes: 0,
        };
    }

    let total_access: f64 = windows.iter().map(|w| w.duration_s()).sum();

    let mut max_gap = 0.0_f64;
    let mut gap_sum = 0.0;
    let mut gap_count = 0usize;

    for pair in windows.windows(2) {
        let gap = pair[1].aos_epoch_s - pair[0].los_epoch_s;
        if gap > 0.0 {
            max_gap = max_gap.max(gap);
            gap_sum += gap;
            gap_count += 1;
        }
    }

    let mean_gap = if gap_count > 0 {
        gap_sum / gap_count as f64
    } else {
        0.0
    };

    AccessSummary {
        total_access_time_s: total_access,
        max_gap_s: max_gap,
        mean_gap_s: mean_gap,
        num_passes: windows.len(),
    }
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

/// Refine a threshold crossing using Brent's method with position interpolation.
fn refine_crossing(
    t_lo: f64,
    t_hi: f64,
    pos_lo: [f64; 3],
    pos_hi: [f64; 3],
    sg: &StationGeometry,
    config: &AccessConfig,
) -> f64 {
    let min_el = sg.min_elevation_rad;
    let result = rootfinding::brent(
        &mut |t| elevation_at(t, t_lo, t_hi, pos_lo, pos_hi, sg) - min_el,
        t_lo,
        t_hi,
        config.brent_tol_s,
        config.brent_max_iter,
    );
    result.unwrap_or(0.5 * (t_lo + t_hi))
}

/// Build a complete AccessWindow for a pass bounded by [t_aos, t_los].
///
/// Finds TCA via golden section, computes azimuth at AOS/LOS and range at TCA.
fn build_window(
    station_id: &str,
    t_aos: f64,
    t_los: f64,
    times: &[f64],
    positions: &[[f64; 3]],
    sg: &StationGeometry,
    config: &AccessConfig,
) -> AccessWindow {
    // Find the trajectory segment indices that bracket the pass for interpolation
    let i_aos = find_segment(times, t_aos);
    let i_los = find_segment(times, t_los);

    // Compute azimuth at AOS
    let pos_aos = interpolate_at(t_aos, times, positions, i_aos);
    let (az_aos, _) = compute_az_range(pos_aos, sg);

    // Compute azimuth at LOS
    let pos_los = interpolate_at(t_los, times, positions, i_los);
    let (az_los, _) = compute_az_range(pos_los, sg);

    // Find TCA (maximum elevation) via golden section search
    let t_tca = rootfinding::golden_section_max(
        &mut |t| {
            let seg = find_segment(times, t);
            let pos = interpolate_at(t, times, positions, seg);
            compute_elevation(pos, sg)
        },
        t_aos,
        t_los,
        config.tca_tol_s,
        config.tca_max_iter,
    );

    let pos_tca = interpolate_at(t_tca, times, positions, find_segment(times, t_tca));
    let max_el = compute_elevation(pos_tca, sg);
    let (_, tca_range) = compute_az_range(pos_tca, sg);

    AccessWindow {
        station_id: station_id.to_string(),
        aos_epoch_s: t_aos,
        los_epoch_s: t_los,
        tca_epoch_s: t_tca,
        max_elevation_rad: max_el,
        aos_azimuth_rad: az_aos,
        los_azimuth_rad: az_los,
        tca_range_km: tca_range,
    }
}

/// Find the trajectory segment index such that `times[i] <= t <= times[i+1]`.
/// Clamps to valid range.
fn find_segment(times: &[f64], t: f64) -> usize {
    if times.len() < 2 {
        return 0;
    }
    let last = times.len() - 2;
    match times.binary_search_by(|v| v.total_cmp(&t)) {
        Ok(i) => i.min(last),
        Err(i) => {
            if i == 0 {
                0
            } else {
                (i - 1).min(last)
            }
        }
    }
}

/// Interpolate body-fixed position at time `t` within segment `seg`.
fn interpolate_at(t: f64, times: &[f64], positions: &[[f64; 3]], seg: usize) -> [f64; 3] {
    let t_lo = times[seg];
    let t_hi = times[seg + 1];
    let dt = t_hi - t_lo;
    let f = if dt.abs() < f64::EPSILON {
        0.0
    } else {
        ((t - t_lo) / dt).clamp(0.0, 1.0)
    };
    lerp_pos(positions[seg], positions[seg + 1], f)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    const TOL: f64 = 1e-6;
    const EARTH_R: f64 = 6378.137;

    fn station_at_equator() -> GroundStationSpec {
        GroundStationSpec {
            id: "eq".into(),
            lat_rad: 0.0,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 0.0_f64.to_radians(),
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        }
    }

    // --- ENU geometry tests ---

    #[test]
    fn enu_satellite_directly_overhead() {
        let sg = StationGeometry::from_spec(&station_at_equator(), EARTH_R);
        // Satellite 500 km above the station (along +X in ECEF for equator/0-lon)
        let sat = [EARTH_R + 500.0, 0.0, 0.0];
        let range = sub3(sat, sg.ecef);
        let enu = ecef_to_enu(range, &sg);

        assert!(enu[0].abs() < TOL, "E should be ~0: {}", enu[0]);
        assert!(enu[1].abs() < TOL, "N should be ~0: {}", enu[1]);
        assert!((enu[2] - 500.0).abs() < TOL, "U should be ~500: {}", enu[2]);
    }

    #[test]
    fn elevation_at_zenith_is_90_degrees() {
        let sg = StationGeometry::from_spec(&station_at_equator(), EARTH_R);
        let sat = [EARTH_R + 500.0, 0.0, 0.0];
        let el = compute_elevation(sat, &sg);
        assert!((el - FRAC_PI_2).abs() < TOL);
    }

    #[test]
    fn elevation_decreases_with_angular_distance() {
        let sg = StationGeometry::from_spec(&station_at_equator(), EARTH_R);
        let r = EARTH_R + 500.0;
        // Satellite at 10° longitude offset (near overhead)
        let theta_near = 10.0_f64.to_radians();
        let sat_near = [r * theta_near.cos(), r * theta_near.sin(), 0.0];
        let el_near = compute_elevation(sat_near, &sg);
        // Satellite at 60° longitude offset (well off to the side)
        let theta_far = 60.0_f64.to_radians();
        let sat_far = [r * theta_far.cos(), r * theta_far.sin(), 0.0];
        let el_far = compute_elevation(sat_far, &sg);

        assert!(
            el_near > el_far,
            "closer satellite should have higher elevation"
        );
        assert!(el_near > 0.0, "10° offset at 500km should be above horizon");
    }

    #[test]
    fn azimuth_north_is_zero() {
        let sg = StationGeometry::from_spec(&station_at_equator(), EARTH_R);
        // Satellite due north: at same lon, slightly higher latitude
        let lat = 10.0_f64.to_radians();
        let r = EARTH_R + 500.0;
        let sat = [r * lat.cos(), 0.0, r * lat.sin()];
        let range = sub3(sat, sg.ecef);
        let enu = ecef_to_enu(range, &sg);
        let az = azimuth_from_enu(enu);
        // Azimuth should be near 0 (north)
        assert!(
            az < 0.1 || az > TAU - 0.1,
            "az should be ~0 (north): {}",
            az
        );
    }

    #[test]
    fn azimuth_east_is_half_pi() {
        let sg = StationGeometry::from_spec(&station_at_equator(), EARTH_R);
        // Satellite due east: small positive longitude, same latitude
        let lon = 1.0_f64.to_radians();
        let r = EARTH_R + 500.0;
        let sat = [r * lon.cos(), r * lon.sin(), 0.0];
        let range = sub3(sat, sg.ecef);
        let enu = ecef_to_enu(range, &sg);
        let az = azimuth_from_enu(enu);
        assert!(
            (az - FRAC_PI_2).abs() < 0.1,
            "az should be ~π/2 (east): {}",
            az
        );
    }

    // --- Golden section tests ---

    #[test]
    fn golden_section_finds_peak_of_quadratic() {
        let peak = crate::numerics::rootfinding::golden_section_max(
            &mut |x| -(x - 5.0) * (x - 5.0),
            0.0,
            10.0,
            1e-8,
            100,
        );
        assert!((peak - 5.0).abs() < 1e-6);
    }

    #[test]
    fn golden_section_finds_peak_of_sine() {
        let peak = rootfinding::golden_section_max(&mut |x| x.sin(), 0.0, PI, 1e-8, 100);
        assert!((peak - FRAC_PI_2).abs() < 1e-6);
    }

    // --- Access window tests ---

    /// Generate a synthetic trajectory: satellite on a circular orbit in the
    /// equatorial plane at `alt_km`, with the body rotating underneath.
    fn synthetic_equatorial_orbit(
        alt_km: f64,
        n_points: usize,
        duration_s: f64,
    ) -> (Vec<[f64; 3]>, Vec<f64>) {
        let r = EARTH_R + alt_km;
        let mu = 398600.4418;
        let omega_sat = (mu / (r * r * r)).sqrt(); // orbital angular velocity
        let omega_earth = 7.2921159e-5; // Earth rotation rate

        let mut positions = Vec::with_capacity(n_points);
        let mut times = Vec::with_capacity(n_points);

        for i in 0..n_points {
            let t = duration_s * i as f64 / (n_points - 1) as f64;
            // In body-fixed frame, satellite angle = (omega_sat - omega_earth) * t
            let theta = (omega_sat - omega_earth) * t;
            positions.push([r * theta.cos(), r * theta.sin(), 0.0]);
            times.push(t);
        }

        (positions, times)
    }

    #[test]
    fn no_windows_when_never_visible() {
        // Station at North Pole, satellite in equatorial orbit — never visible
        let station = GroundStationSpec {
            id: "pole".into(),
            lat_rad: FRAC_PI_2,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 5.0_f64.to_radians(),
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        };
        let (pos, times) = synthetic_equatorial_orbit(500.0, 1000, 5400.0);
        let windows =
            find_access_windows(&station, &pos, &times, EARTH_R, &AccessConfig::default());
        assert!(windows.is_empty());
    }

    #[test]
    fn single_pass_detected() {
        // Station at equator, satellite passes overhead in equatorial orbit
        let station = GroundStationSpec {
            id: "eq".into(),
            lat_rad: 0.0,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 5.0_f64.to_radians(),
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        };
        // Short arc: satellite starts west, passes over station, goes east
        let (pos, times) = synthetic_equatorial_orbit(500.0, 500, 3000.0);
        let windows =
            find_access_windows(&station, &pos, &times, EARTH_R, &AccessConfig::default());

        assert!(!windows.is_empty(), "should detect at least one pass");
        let w = &windows[0];
        assert!(w.duration_s() > 0.0);
        assert!(w.max_elevation_rad > 5.0_f64.to_radians());
        assert!(w.tca_epoch_s > w.aos_epoch_s);
        assert!(w.tca_epoch_s < w.los_epoch_s);
    }

    #[test]
    fn already_visible_at_start() {
        // Station directly under the satellite at t=0
        let station = GroundStationSpec {
            id: "eq".into(),
            lat_rad: 0.0,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 5.0_f64.to_radians(),
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        };
        let (pos, times) = synthetic_equatorial_orbit(500.0, 500, 3000.0);

        // Verify the satellite is indeed visible at start
        let sg = StationGeometry::from_spec(&station, EARTH_R);
        let el_0 = compute_elevation(pos[0], &sg);
        assert!(
            el_0 > station.min_elevation_rad,
            "satellite should be visible at start, el={el_0}"
        );

        let windows =
            find_access_windows(&station, &pos, &times, EARTH_R, &AccessConfig::default());
        assert!(!windows.is_empty());
        assert!(
            (windows[0].aos_epoch_s - times[0]).abs() < 1.0,
            "AOS should be at or near t_start"
        );
    }

    #[test]
    fn always_visible_single_window() {
        // Satellite always above min elevation — very short arc near zenith
        let station = GroundStationSpec {
            id: "eq".into(),
            lat_rad: 0.0,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 0.0,
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        };
        let r = EARTH_R + 500.0;
        let n = 100;
        let duration = 60.0; // 60 seconds — very short arc
        let mut positions = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = duration * i as f64 / (n - 1) as f64;
            // Tiny angular motion: ~0.004 rad/s (LEO rate) for 60s = 0.24 rad total
            let theta = 0.004 * t;
            positions.push([r * theta.cos(), r * theta.sin(), 0.0]);
            times.push(t);
        }

        // Verify all elevations are positive
        let sg = StationGeometry::from_spec(&station, EARTH_R);
        let all_visible = positions.iter().all(|p| compute_elevation(*p, &sg) > 0.0);
        assert!(
            all_visible,
            "all samples should be above horizon for this arc"
        );

        let windows = find_access_windows(
            &station,
            &positions,
            &times,
            EARTH_R,
            &AccessConfig::default(),
        );
        assert_eq!(windows.len(), 1, "should be exactly one continuous window");
        let w = &windows[0];
        assert!((w.aos_epoch_s - times[0]).abs() < 1.0);
        assert!((w.los_epoch_s - times[n - 1]).abs() < 1.0);
    }

    #[test]
    fn multiple_passes_detected() {
        // Long arc: multiple orbits, station at equator
        let station = GroundStationSpec {
            id: "eq".into(),
            lat_rad: 0.0,
            lon_rad: 0.0,
            alt_km: 0.0,
            min_elevation_rad: 5.0_f64.to_radians(),
            body_name: "earth".into(),
            body_radius_km: EARTH_R,
        };
        // ~3 orbits at 500 km LEO (~5700s period)
        let (pos, times) = synthetic_equatorial_orbit(500.0, 5000, 17100.0);
        let windows =
            find_access_windows(&station, &pos, &times, EARTH_R, &AccessConfig::default());

        // Earth rotates ~65 deg in 17100s, satellite covers ~3 orbits
        // Should have multiple passes (exact count depends on geometry)
        assert!(
            windows.len() >= 2,
            "should detect multiple passes over 3 orbits, got {}",
            windows.len()
        );

        // Windows should be sorted by AOS
        for pair in windows.windows(2) {
            assert!(pair[0].aos_epoch_s < pair[1].aos_epoch_s);
        }
    }

    #[test]
    fn access_summary_computes_stats() {
        let windows = vec![
            AccessWindow {
                station_id: "a".into(),
                aos_epoch_s: 100.0,
                los_epoch_s: 400.0,
                tca_epoch_s: 250.0,
                max_elevation_rad: 0.5,
                aos_azimuth_rad: 0.0,
                los_azimuth_rad: 1.0,
                tca_range_km: 500.0,
            },
            AccessWindow {
                station_id: "a".into(),
                aos_epoch_s: 1000.0,
                los_epoch_s: 1200.0,
                tca_epoch_s: 1100.0,
                max_elevation_rad: 0.3,
                aos_azimuth_rad: 0.0,
                los_azimuth_rad: 1.0,
                tca_range_km: 700.0,
            },
        ];

        let summary = summarise_access(&windows, 2000.0);
        assert_eq!(summary.num_passes, 2);
        assert!((summary.total_access_time_s - 500.0).abs() < 1e-10);
        assert!((summary.max_gap_s - 600.0).abs() < 1e-10);
        assert!((summary.mean_gap_s - 600.0).abs() < 1e-10);
    }

    #[test]
    fn access_summary_empty_windows() {
        let summary = summarise_access(&[], 3600.0);
        assert_eq!(summary.num_passes, 0);
        assert!((summary.total_access_time_s).abs() < 1e-10);
        assert!((summary.max_gap_s - 3600.0).abs() < 1e-10);
    }

    #[test]
    fn compute_elevation_series_matches_manual() {
        let station = station_at_equator();
        let positions = vec![
            [EARTH_R + 500.0, 0.0, 0.0], // directly overhead
            [0.0, EARTH_R + 500.0, 0.0], // 90 deg east
        ];
        let elevations = compute_elevation_series(&station, &positions, EARTH_R);
        assert_eq!(elevations.len(), 2);
        assert!(
            (elevations[0] - FRAC_PI_2).abs() < TOL,
            "overhead should be ~90 deg"
        );
        assert!(elevations[1] < 0.2, "90 deg away should have low elevation");
    }

    #[test]
    fn find_segment_returns_correct_index() {
        let times = [0.0, 10.0, 20.0, 30.0, 40.0];
        assert_eq!(find_segment(&times, 5.0), 0);
        assert_eq!(find_segment(&times, 15.0), 1);
        assert_eq!(find_segment(&times, 35.0), 3);
        assert_eq!(find_segment(&times, 0.0), 0);
        assert_eq!(find_segment(&times, 40.0), 3);
    }
}
