//! Coverage Analysis — ground track, footprint, and access concepts.
//!
//! Demonstrates:
//!   - Computing ground tracks from a propagated trajectory
//!   - Sensor footprint geometry
//!   - Ground station visibility (elevation mask)
//!   - Combining Walker sizing with coverage analysis
//!
//! Run with: `cargo run --example 10_coverage_analysis`

use std::f64::consts::PI;

use native_core::{
    environment::bodies::BodyRegistry,
    mission::constellation::walker::{earth_central_angle, size_walker},
};

fn ground_track_from_eci(
    x: f64,
    y: f64,
    z: f64,
    gmst_rad: f64,
    body_radius_km: f64,
) -> (f64, f64, f64) {
    let r = (x * x + y * y + z * z).sqrt();
    let lat = (z / r).asin().to_degrees();
    let lon_eci = y.atan2(x);
    let lon = (lon_eci - gmst_rad).to_degrees();
    // Normalize to [-180, 180]
    let lon = ((lon + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    let alt = r - body_radius_km;
    (lat, lon, alt)
}

fn elevation_angle(
    station_lat_deg: f64,
    station_lon_deg: f64,
    station_alt_km: f64,
    sat_lat_deg: f64,
    sat_lon_deg: f64,
    sat_alt_km: f64,
    body_radius_km: f64,
) -> f64 {
    let lat1 = station_lat_deg.to_radians();
    let lon1 = station_lon_deg.to_radians();
    let lat2 = sat_lat_deg.to_radians();
    let lon2 = sat_lon_deg.to_radians();

    // Angular separation using spherical law of cosines
    let cos_theta = lat1.sin() * lat2.sin() + lat1.cos() * lat2.cos() * (lon2 - lon1).cos();
    let theta = cos_theta.clamp(-1.0, 1.0).acos();

    if theta < 1e-10 {
        return 90.0; // directly overhead
    }

    let r_station = body_radius_km + station_alt_km;
    let r_sat = body_radius_km + sat_alt_km;

    // Elevation from station's local horizontal
    let el = ((r_sat * theta.cos() - r_station) / (r_sat * theta.sin())).atan();
    el.to_degrees()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let bodies = BodyRegistry::default_solar_system();
    let earth = bodies.get("earth").expect("earth in registry");
    let r_eq = earth.radius_km;
    let omega_earth = earth.physical.rotation_rate_rad_s;

    // ── 1. Sensor footprint geometry ───────────────────────────────────
    println!("=== Sensor Footprint Geometry ===\n");

    let altitude = 500.0; // km
    let half_angle_deg: f64 = 30.0; // sensor half-cone angle

    let rho = (r_eq / (r_eq + altitude)).asin(); // Earth angular radius from satellite
    let eta = half_angle_deg.to_radians(); // sensor half-cone angle

    // Nadir angle (angle at Earth center subtended by footprint edge)
    let lambda = (PI - eta - rho).max(0.0);
    let footprint_radius_km = r_eq * lambda;
    let footprint_area_km2 = 2.0 * PI * r_eq * r_eq * (1.0 - lambda.cos());

    println!(
        "Altitude: {:.0} km, Sensor half-angle: {:.1}°",
        altitude, half_angle_deg
    );
    println!("  Earth angular radius (rho): {:.2}°", rho.to_degrees());
    println!("  Nadir angle (lambda):       {:.2}°", lambda.to_degrees());
    println!(
        "  Footprint radius:           {:.1} km",
        footprint_radius_km
    );
    println!(
        "  Footprint area:             {:.0} km²",
        footprint_area_km2
    );

    // ── 2. Ground track simulation (synthetic orbit) ───────────────────
    println!("\n=== Ground Track (Synthetic ISS-like Orbit) ===\n");

    let r0 = r_eq + 400.0;
    let v0 = (earth.mu_km3_s2 / r0).sqrt();
    let inc = 51.6_f64.to_radians();
    let period = 2.0 * PI * (r0.powi(3) / earth.mu_km3_s2).sqrt();

    println!(
        "Orbit: {:.0} km altitude, {:.1}° inc, period={:.1} min",
        400.0,
        51.6,
        period / 60.0
    );

    // Simulate 3 orbits worth of ground track points
    let n_points = 100;
    let t_span = 3.0 * period;
    println!(
        "\nGround track (sampled every {:.1} min):",
        t_span / n_points as f64 / 60.0
    );
    println!(
        "{:>8} {:>8} {:>8} {:>8}",
        "t(min)", "lat(°)", "lon(°)", "alt(km)"
    );
    println!("{}", "-".repeat(36));

    for i in (0..n_points).step_by(10) {
        let t = i as f64 * t_span / (n_points - 1) as f64;
        let mean_motion = v0 / r0;
        let angle = mean_motion * t;

        // Simplified circular orbit in ECI
        let x = r0 * angle.cos();
        let y = r0 * angle.sin() * inc.cos();
        let z = r0 * angle.sin() * inc.sin();

        let gmst = omega_earth * t;
        let (lat, lon, alt) = ground_track_from_eci(x, y, z, gmst, r_eq);

        println!("{:>8.1} {:>8.2} {:>8.2} {:>8.1}", t / 60.0, lat, lon, alt);
    }

    // ── 3. Ground station visibility ───────────────────────────────────
    println!("\n=== Ground Station Visibility ===\n");

    // DSN stations
    let stations = [
        ("Goldstone", 35.4267, -116.89, 0.9),
        ("Canberra", -35.4017, 148.98, 0.7),
        ("Madrid", 40.4317, -4.2486, 0.7),
    ];

    let min_elevation = 5.0; // degrees

    println!("Station visibility for a satellite at (lat=0°, lon=0°, alt=500km):");
    println!(
        "{:12} {:>8} {:>8} {:>10} {:>8}",
        "Station", "lat(°)", "lon(°)", "el(°)", "Visible"
    );
    println!("{}", "-".repeat(52));

    for (name, lat, lon, alt) in &stations {
        let el = elevation_angle(*lat, *lon, *alt, 0.0, 0.0, 500.0, r_eq);
        let visible = el >= min_elevation;
        println!(
            "{:12} {:>8.2} {:>8.2} {:>10.2} {:>8}",
            name,
            lat,
            lon,
            el,
            if visible { "YES" } else { "no" }
        );
    }

    // ── 4. Coverage metrics with Walker sizing ─────────────────────────
    println!("\n=== Coverage Design ===\n");

    let altitudes = [500.0, 700.0, 1000.0, 1200.0];
    let min_el: f64 = 10.0;
    let inc_deg = 86.4;

    println!(
        "{:>8} {:>8} {:>8} {:>6} {:>6} {:>6}",
        "Alt(km)", "theta(°)", "street°", "T", "P", "S"
    );
    println!("{}", "-".repeat(50));

    for alt in &altitudes {
        let _theta = earth_central_angle(*alt, min_el.to_radians(), r_eq)?;
        let result = size_walker(*alt, min_el, inc_deg, r_eq)?;
        println!(
            "{:>8.0} {:>8.2} {:>8.2} {:>6} {:>6} {:>6}",
            alt,
            result.theta_deg,
            result.theta_street_deg,
            result.min_t,
            result.min_p,
            result.min_s,
        );
    }

    println!("\nHigher altitude → larger footprint → fewer satellites needed.");

    Ok(())
}
