//! Public topocentric (ENU) frame math: az/el/range and rates.
//!
//! Single home for ENU/topocentric math (frozen convention);
//! `analysis/coverage/station.rs` delegates here — no duplicate ENU math.
//! Spherical geodesy (Vallado Algorithm 27 family). Ranges are km,
//! angles rad, rates per second; azimuth measured from North toward East.
//! Infrastructure layer: raw floats and arrays only, no analysis imports.

use crate::math::numerics::math::{dot3, norm3, sub3};

/// Range below which the target is considered coincident with the site (km).
///
/// At or below this range azimuth/elevation are undefined; the fail-soft
/// convention (mirroring `environment/eclipse`) returns all-zero outputs
/// rather than panicking or producing NaN.
const DEGENERATE_RANGE_KM: f64 = 1e-12;

/// Azimuth/elevation/range of a target as seen from a topocentric frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AzElRange {
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub range_km: f64,
}

/// Azimuth/elevation/range plus their time derivatives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AzElRangeRates {
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub range_km: f64,
    pub azimuth_rate_rad_s: f64,
    pub elevation_rate_rad_s: f64,
    pub range_rate_km_s: f64,
}

/// A body-fixed topocentric (East-North-Up) frame anchored at a surface site.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TopocentricFrame {
    ecef_km: [f64; 3],
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl TopocentricFrame {
    /// Build from geodetic coordinates on a spherical body.
    pub fn from_geodetic_spherical(
        lat_rad: f64,
        lon_rad: f64,
        alt_km: f64,
        body_radius_km: f64,
    ) -> Self {
        Self::from_ecef_and_geodetic(
            geodetic_to_ecef_spherical(lat_rad, lon_rad, alt_km, body_radius_km),
            lat_rad,
            lon_rad,
        )
    }

    /// Build from a known body-fixed position plus geodetic lat/lon.
    ///
    /// The site ECEF is supplied directly (e.g. from an oblate model or a
    /// published worked example); `lat_rad`/`lon_rad` only set the ENU
    /// rotation.
    pub fn from_ecef_and_geodetic(ecef_km: [f64; 3], lat_rad: f64, lon_rad: f64) -> Self {
        let (sin_lat, cos_lat) = lat_rad.sin_cos();
        let (sin_lon, cos_lon) = lon_rad.sin_cos();
        Self {
            ecef_km,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        }
    }

    /// Body-fixed position of the frame origin (km).
    pub fn ecef_km(&self) -> [f64; 3] {
        self.ecef_km
    }

    /// ENU basis rows `[east, north, up]` expressed in the body-fixed frame.
    pub fn enu_basis(&self) -> [[f64; 3]; 3] {
        [
            [-self.sin_lon, self.cos_lon, 0.0],
            [
                -self.sin_lat * self.cos_lon,
                -self.sin_lat * self.sin_lon,
                self.cos_lat,
            ],
            [
                self.cos_lat * self.cos_lon,
                self.cos_lat * self.sin_lon,
                self.sin_lat,
            ],
        ]
    }

    /// Rotate a body-fixed vector into East-North-Up components.
    ///
    /// Pure rotation: applies to relative position and velocity vectors alike.
    pub fn ecef_to_enu(&self, vec_ecef: [f64; 3]) -> [f64; 3] {
        let [dx, dy, dz] = vec_ecef;
        let e = -self.sin_lon * dx + self.cos_lon * dy;
        let n = -self.sin_lat * self.cos_lon * dx - self.sin_lat * self.sin_lon * dy
            + self.cos_lat * dz;
        let u =
            self.cos_lat * self.cos_lon * dx + self.cos_lat * self.sin_lon * dy + self.sin_lat * dz;
        [e, n, u]
    }

    /// Azimuth/elevation/range of a body-fixed target position.
    ///
    /// Azimuth is measured from North toward East (0 = north, π/2 = east),
    /// wrapped into `[0, 2π)`.
    ///
    /// Degenerate handling (fail-soft, never panics):
    /// - zenith/nadir (zero horizontal component): azimuth = 0.0;
    /// - range below 1e-12 km: all fields 0.0.
    pub fn azelrange(&self, target_ecef_km: [f64; 3]) -> AzElRange {
        let rho_ecef = sub3(target_ecef_km, self.ecef_km);
        let enu = self.ecef_to_enu(rho_ecef);
        let range_km = norm3(enu);
        if range_km < DEGENERATE_RANGE_KM {
            return AzElRange {
                azimuth_rad: 0.0,
                elevation_rad: 0.0,
                range_km: 0.0,
            };
        }
        let [e, n, _] = enu;
        AzElRange {
            azimuth_rad: azimuth_from_en(e, n),
            elevation_rad: elevation_from_enu(enu),
            range_km,
        }
    }

    /// Azimuth/elevation/range and their rates from body-fixed position
    /// and velocity of the target.
    ///
    /// The site is fixed in the body-fixed frame, so the relative velocity is
    /// the target's body-fixed velocity. Range-rate sign: positive = opening
    /// (range increasing), the convention Doppler consumes.
    ///
    /// Degenerate handling (fail-soft, never panics):
    /// - zenith/nadir (zero horizontal component): azimuth, azimuth rate and
    ///   elevation rate are 0.0;
    /// - range below 1e-12 km: all six fields 0.0.
    pub fn azelrange_with_rates(
        &self,
        target_ecef_km: [f64; 3],
        target_vel_ecef_km_s: [f64; 3],
    ) -> AzElRangeRates {
        let rho_ecef = sub3(target_ecef_km, self.ecef_km);
        let enu = self.ecef_to_enu(rho_ecef);
        let range_km = norm3(enu);
        if range_km < DEGENERATE_RANGE_KM {
            return AzElRangeRates {
                azimuth_rad: 0.0,
                elevation_rad: 0.0,
                range_km: 0.0,
                azimuth_rate_rad_s: 0.0,
                elevation_rate_rad_s: 0.0,
                range_rate_km_s: 0.0,
            };
        }
        let denu = self.ecef_to_enu(target_vel_ecef_km_s);
        let [e, n, _] = enu;
        let [de, dn, du] = denu;
        let elevation_rad = elevation_from_enu(enu);
        let range_rate_km_s = dot3(enu, denu) / range_km;
        let horiz2 = e * e + n * n;
        let (azimuth_rate_rad_s, elevation_rate_rad_s) = if horiz2 == 0.0 {
            (0.0, 0.0)
        } else {
            (
                (de * n - e * dn) / horiz2,
                (du - range_rate_km_s * elevation_rad.sin()) / horiz2.sqrt(),
            )
        };
        AzElRangeRates {
            azimuth_rad: azimuth_from_en(e, n),
            elevation_rad,
            range_km,
            azimuth_rate_rad_s,
            elevation_rate_rad_s,
            range_rate_km_s,
        }
    }
}

/// Azimuth from East/North components: 0 = north, π/2 = east, in `[0, 2π)`.
///
/// Zenith/nadir degenerate case (zero horizontal magnitude) returns 0.0.
fn azimuth_from_en(e: f64, n: f64) -> f64 {
    if e.hypot(n) == 0.0 {
        return 0.0;
    }
    let two_pi = 2.0 * std::f64::consts::PI;
    let az = e.atan2(n);
    let az = if az < 0.0 { az + two_pi } else { az };
    // For a tiny-negative `az`, `az + two_pi` can round up to exactly `two_pi`
    // in f64; fold that back so the result stays in the half-open `[0, 2π)`.
    if az >= two_pi { az - two_pi } else { az }
}

/// Geodetic to body-fixed cartesian on a spherical body (km).
///
/// Returns `[x, y, z]` in the same unit as `body_radius_km` and `alt_km`.
pub fn geodetic_to_ecef_spherical(
    lat_rad: f64,
    lon_rad: f64,
    alt_km: f64,
    body_radius_km: f64,
) -> [f64; 3] {
    let r = body_radius_km + alt_km;
    let (slat, clat) = lat_rad.sin_cos();
    let (slon, clon) = lon_rad.sin_cos();
    [r * clat * clon, r * clat * slon, r * slat]
}

/// Outward surface normal (unit vector) on a spherical body.
///
/// Equivalent to the normalised ECEF position vector (altitude-independent).
pub fn surface_normal_spherical(lat_rad: f64, lon_rad: f64) -> [f64; 3] {
    let (slat, clat) = lat_rad.sin_cos();
    let (slon, clon) = lon_rad.sin_cos();
    [clat * clon, clat * slon, slat]
}

/// Elevation angle (rad, −π/2 to +π/2) of an East-North-Up relative-position
/// vector.
pub fn elevation_from_enu(enu: [f64; 3]) -> f64 {
    let [e, n, u] = enu;
    u.atan2((e * e + n * n).sqrt())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::math::numerics::math::cross3;

    const EARTH_R: f64 = 6378.137;

    /// Multiply the transpose of a row-basis matrix by a vector
    /// (ENU components back to ECEF).
    fn basis_transpose_mul(basis: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
        [
            basis[0][0] * v[0] + basis[1][0] * v[1] + basis[2][0] * v[2],
            basis[0][1] * v[0] + basis[1][1] * v[1] + basis[2][1] * v[2],
            basis[0][2] * v[0] + basis[1][2] * v[1] + basis[2][2] * v[2],
        ]
    }

    /// Absolute-geographic oracle at NONZERO latitude.
    ///
    /// The Vallado round-trip below reconstructs its target through the
    /// production `enu_basis()` transpose, so any orthonormal basis error
    /// (e.g. a latitude-sign flip, which is still orthonormal/right-handed)
    /// cancels exactly and escapes detection. The cardinal-direction test
    /// only pins the basis at lat 0, where such a flip is invisible. This
    /// test pins azimuth AND elevation to hand-derived truth at lat 39°, so a
    /// φ → −φ error in the ENU basis fails it.
    ///
    /// Geometry: site at (39°N, 0°). A target displaced purely along ECEF +z
    /// from the site lies due north on the sky (E = 0 ⇒ az = 0), and its
    /// up/north split gives elevation = latitude exactly. A sign-flipped basis
    /// would instead report elevation = −latitude.
    #[test]
    fn absolute_azel_at_nonzero_latitude() {
        let lat = 39.0_f64.to_radians();
        let frame = TopocentricFrame::from_geodetic_spherical(lat, 0.0, 0.0, EARTH_R);
        let site = frame.ecef_km();
        let out = frame.azelrange([site[0], site[1], site[2] + 100.0]);
        assert!(
            out.azimuth_rad.abs() < 1e-12,
            "azimuth: {}",
            out.azimuth_rad
        );
        assert!(
            (out.elevation_rad - lat).abs() < 1e-12,
            "elevation {} should equal latitude {}",
            out.elevation_rad,
            lat
        );
    }

    /// Azimuth must stay in the half-open range `[0, 2π)` even when the raw
    /// `atan2` is a tiny negative whose `+ 2π` wrap rounds up to exactly `2π`.
    #[test]
    fn azimuth_stays_below_two_pi_for_tiny_negative() {
        let frame = TopocentricFrame::from_geodetic_spherical(0.0, 0.0, 0.0, EARTH_R);
        let site = frame.ecef_km();
        // Due north with a hair of west: raw atan2 ≈ -1e-16.
        let out = frame.azelrange([site[0], site[1] - 1e-14, site[2] + 100.0]);
        let two_pi = 2.0 * PI;
        assert!(
            out.azimuth_rad >= 0.0 && out.azimuth_rad < two_pi,
            "azimuth {} out of [0, 2π)",
            out.azimuth_rad
        );
    }

    /// MILESTONE KEY TEST (Vallado Algorithm 27 family, Ex 4-1 numbers).
    ///
    /// Independently implements the inverse mapping (Vallado Alg 28) from the
    /// published razel worked-example values, then feeds the reconstructed
    /// ECEF state forward through `azelrange_with_rates` and recovers all six
    /// values. NOTE: because the target is reconstructed through the
    /// production `enu_basis()` transpose, this is a self-consistency inverse
    /// round-trip — it validates the razel⇄ENU algebra and the rate product
    /// rule, but NOT the absolute ENU orientation. `absolute_azel_at_nonzero_latitude`
    /// and `hand_cases_cardinal_directions` pin the basis to geographic truth.
    #[test]
    fn vallado_razel_worked_example_round_trip() {
        let lat = 39.007_f64.to_radians();
        let lon = (-104.883_f64).to_radians();
        let alt_km = 2.187;
        let frame = TopocentricFrame::from_geodetic_spherical(lat, lon, alt_km, EARTH_R);

        let rho = 604.68; // km
        let az = 205.6_f64.to_radians();
        let el = 30.7_f64.to_radians();
        let rho_dot = 2.08; // km/s
        let az_dot = 0.15_f64.to_radians(); // rad/s
        let el_dot = 0.17_f64.to_radians(); // rad/s

        // Inverse mapping (Alg 28): razel to ENU.
        let (sin_az, cos_az) = az.sin_cos();
        let (sin_el, cos_el) = el.sin_cos();
        let enu = [rho * cos_el * sin_az, rho * cos_el * cos_az, rho * sin_el];
        // Product rule for the ENU velocity.
        let denu = [
            rho_dot * cos_el * sin_az - rho * el_dot * sin_el * sin_az
                + rho * az_dot * cos_el * cos_az,
            rho_dot * cos_el * cos_az
                - rho * el_dot * sin_el * cos_az
                - rho * az_dot * cos_el * sin_az,
            rho_dot * sin_el + rho * el_dot * cos_el,
        ];

        let basis = frame.enu_basis();
        let site = frame.ecef_km();
        let rho_ecef = basis_transpose_mul(basis, enu);
        let target_ecef = [
            site[0] + rho_ecef[0],
            site[1] + rho_ecef[1],
            site[2] + rho_ecef[2],
        ];
        let target_vel = basis_transpose_mul(basis, denu);

        let out = frame.azelrange_with_rates(target_ecef, target_vel);
        assert!(
            (out.range_km - rho).abs() < 1e-12,
            "range: {}",
            out.range_km
        );
        assert!(
            (out.azimuth_rad - az).abs() < 1e-12,
            "azimuth: {}",
            out.azimuth_rad
        );
        assert!(
            (out.elevation_rad - el).abs() < 1e-12,
            "elevation: {}",
            out.elevation_rad
        );
        assert!(
            (out.range_rate_km_s - rho_dot).abs() < 1e-12,
            "range rate: {}",
            out.range_rate_km_s
        );
        assert!(
            (out.azimuth_rate_rad_s - az_dot).abs() < 1e-12,
            "azimuth rate: {}",
            out.azimuth_rate_rad_s
        );
        assert!(
            (out.elevation_rate_rad_s - el_dot).abs() < 1e-12,
            "elevation rate: {}",
            out.elevation_rate_rad_s
        );
    }

    #[test]
    fn hand_cases_cardinal_directions() {
        // Site on the +x axis: east = +y, north = +z, up = +x.
        let frame = TopocentricFrame::from_geodetic_spherical(0.0, 0.0, 0.0, EARTH_R);
        let site = frame.ecef_km();

        // Target displaced +z: due north, on the horizon.
        let north = frame.azelrange([site[0], site[1], site[2] + 100.0]);
        assert!(north.azimuth_rad.abs() < 1e-12);
        assert!(north.elevation_rad.abs() < 1e-12);

        // Target displaced +y: due east.
        let east = frame.azelrange([site[0], site[1] + 100.0, site[2]]);
        assert!((east.azimuth_rad - FRAC_PI_2).abs() < 1e-12);

        // Target displaced -y: due west, wrapped into [0, 2 PI).
        let west = frame.azelrange([site[0], site[1] - 100.0, site[2]]);
        assert!((west.azimuth_rad - 3.0 * FRAC_PI_2).abs() < 1e-12);

        // Radially outward: zenith degenerate path.
        let zenith =
            frame.azelrange_with_rates([site[0] + 500.0, site[1], site[2]], [0.1, 0.2, 0.3]);
        assert!((zenith.elevation_rad - FRAC_PI_2).abs() < 1e-12);
        assert_eq!(zenith.azimuth_rad, 0.0);
        assert_eq!(zenith.azimuth_rate_rad_s, 0.0);
    }

    /// MILESTONE KEY TEST: analytic rates vs central finite differences of the
    /// azelrange series along a synthetic circular ECEF track.
    #[test]
    fn rates_match_central_finite_differences() {
        let frame =
            TopocentricFrame::from_geodetic_spherical(45.0_f64.to_radians(), 0.0, 0.0, EARTH_R);
        let w = 0.001; // rad/s
        let r = 7000.0; // km
        let dt = 0.1;
        let n_steps: i64 = 8000; // t in [-400, 400] s
        let t_at = |k: i64| -400.0 + (k as f64) * dt;
        let pos = |t: f64| [r * (w * t).cos(), r * (w * t).sin(), 0.0];
        let vel = |t: f64| [-r * w * (w * t).sin(), r * w * (w * t).cos(), 0.0];

        let series: Vec<AzElRange> = (0..=n_steps)
            .map(|k| frame.azelrange(pos(t_at(k))))
            .collect();

        let tol = 1e-6;
        for k in 1..n_steps {
            let t = t_at(k);
            let out = frame.azelrange_with_rates(pos(t), vel(t));

            // Unwrap azimuth jumps larger than PI across the bracket.
            let mut az_prev = series[(k - 1) as usize].azimuth_rad;
            let mut az_next = series[(k + 1) as usize].azimuth_rad;
            if az_next - az_prev > PI {
                az_next -= 2.0 * PI;
            } else if az_next - az_prev < -PI {
                az_prev -= 2.0 * PI;
            }
            let az_rate_fd = (az_next - az_prev) / (2.0 * dt);
            let el_rate_fd = (series[(k + 1) as usize].elevation_rad
                - series[(k - 1) as usize].elevation_rad)
                / (2.0 * dt);
            let range_rate_fd = (series[(k + 1) as usize].range_km
                - series[(k - 1) as usize].range_km)
                / (2.0 * dt);

            assert!(
                (out.azimuth_rate_rad_s - az_rate_fd).abs() < tol,
                "azimuth rate at t={t}: analytic {} vs fd {}",
                out.azimuth_rate_rad_s,
                az_rate_fd
            );
            assert!(
                (out.elevation_rate_rad_s - el_rate_fd).abs() < tol,
                "elevation rate at t={t}: analytic {} vs fd {}",
                out.elevation_rate_rad_s,
                el_rate_fd
            );
            assert!(
                (out.range_rate_km_s - range_rate_fd).abs() < tol,
                "range rate at t={t}: analytic {} vs fd {}",
                out.range_rate_km_s,
                range_rate_fd
            );
        }
    }

    #[test]
    fn enu_basis_orthonormal() {
        let frame = TopocentricFrame::from_geodetic_spherical(
            37.3_f64.to_radians(),
            (-121.9_f64).to_radians(),
            0.0,
            EARTH_R,
        );
        let [e, n, u] = frame.enu_basis();
        let tol = 1e-15;
        assert!((norm3(e) - 1.0).abs() < tol);
        assert!((norm3(n) - 1.0).abs() < tol);
        assert!((norm3(u) - 1.0).abs() < tol);
        assert!(dot3(e, n).abs() < tol);
        assert!(dot3(e, u).abs() < tol);
        assert!(dot3(n, u).abs() < tol);
        let e_cross_n = cross3(e, n);
        for i in 0..3 {
            assert!((e_cross_n[i] - u[i]).abs() < tol);
        }
    }

    #[test]
    fn from_ecef_and_geodetic_matches_spherical() {
        let lat = 12.5_f64.to_radians();
        let lon = 77.6_f64.to_radians();
        let alt_km = 0.9;
        let a = TopocentricFrame::from_geodetic_spherical(lat, lon, alt_km, EARTH_R);
        let b = TopocentricFrame::from_ecef_and_geodetic(
            geodetic_to_ecef_spherical(lat, lon, alt_km, EARTH_R),
            lat,
            lon,
        );
        let targets = [
            [7000.0, 100.0, 200.0],
            [0.0, 7000.0, 0.0],
            [-4000.0, 3000.0, 5000.0],
        ];
        for target in targets {
            let ra = a.azelrange(target);
            let rb = b.azelrange(target);
            assert!((ra.azimuth_rad - rb.azimuth_rad).abs() < 1e-15);
            assert!((ra.elevation_rad - rb.elevation_rad).abs() < 1e-15);
            assert!((ra.range_km - rb.range_km).abs() < 1e-15);
        }
    }

    #[test]
    fn degenerate_zero_range_is_all_zero() {
        let frame = TopocentricFrame::from_geodetic_spherical(0.3, 1.1, 0.0, EARTH_R);
        let site = frame.ecef_km();
        let aer = frame.azelrange(site);
        assert_eq!(
            aer,
            AzElRange {
                azimuth_rad: 0.0,
                elevation_rad: 0.0,
                range_km: 0.0
            }
        );
        let rates = frame.azelrange_with_rates(site, [1.0, 2.0, 3.0]);
        assert_eq!(rates.range_km, 0.0);
        assert_eq!(rates.azimuth_rad, 0.0);
        assert_eq!(rates.elevation_rad, 0.0);
        assert_eq!(rates.azimuth_rate_rad_s, 0.0);
        assert_eq!(rates.elevation_rate_rad_s, 0.0);
        assert_eq!(rates.range_rate_km_s, 0.0);
    }
}
