//! Body Registry — exploring the celestial body catalog.
//!
//! Demonstrates:
//!   - Loading the default solar system catalog
//!   - Querying body physical properties
//!   - Computing sphere of influence
//!   - Inferring central bodies for transfers
//!   - Registering custom bodies
//!
//! Run with: `cargo run --example 08_body_registry`

use native_core::environment::bodies::{
    BodyPhysicalData, BodyRegistry, BodyRegistryKey, CelestialBody, EphemerisSource,
    RegistrationPolicy,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let registry = BodyRegistry::default_solar_system();

    // ── 1. Catalog overview ────────────────────────────────────────────
    println!("=== Solar System Catalog ===\n");
    println!("Total bodies registered: {}", registry.len());

    // ── 2. Planet properties ───────────────────────────────────────────
    println!("\n--- Major bodies ---");
    println!(
        "{:12} {:>6} {:>15} {:>10} {:>10} {:>10}",
        "Body", "NAIF", "mu (km³/s²)", "R (km)", "J2", "rot (°/hr)"
    );
    println!("{}", "-".repeat(70));

    let planet_names = [
        "sun", "mercury", "venus", "earth", "mars", "jupiter", "saturn", "uranus", "neptune",
        "pluto",
    ];

    for name in &planet_names {
        if let Some(body) = registry.get(name) {
            println!(
                "{:12} {:>6} {:>15.4} {:>10.2} {:>10.2e} {:>10.4}",
                body.name,
                body.naif_id,
                body.mu_km3_s2,
                body.radius_km,
                body.physical.j2,
                body.physical.rotation_rate_rad_s.to_degrees() * 3600.0,
            );
        }
    }

    // ── 3. Earth's moons and properties ────────────────────────────────
    println!("\n--- Earth details ---");
    let earth = registry.get("earth").expect("earth in registry");
    println!("  Gravitational parameter: {:.6} km³/s²", earth.mu_km3_s2);
    println!("  Mean equatorial radius:  {:.3} km", earth.radius_km);
    println!("  J2: {:.10e}", earth.physical.j2);
    println!("  J3: {:.10e}", earth.physical.j3);
    println!("  J4: {:.10e}", earth.physical.j4);
    println!(
        "  Rotation rate: {:.10e} rad/s ({:.6}°/hr)",
        earth.physical.rotation_rate_rad_s,
        earth.physical.rotation_rate_rad_s.to_degrees() * 3600.0,
    );
    println!(
        "  Pole RA/Dec: {:.4}° / {:.4}°",
        earth.physical.pole_ra_deg, earth.physical.pole_dec_deg
    );

    if let Some(atm) = &earth.physical.atmosphere {
        println!("  Atmosphere model:");
        println!("    rho0 = {:.4e} kg/m³", atm.rho0);
        println!("    h0   = {:.1} km", atm.h0_km);
        println!("    H    = {:.1} km", atm.scale_h_km);
    }

    // ── 4. Moon ────────────────────────────────────────────────────────
    let moon = registry.get("moon").expect("moon in registry");
    println!("\n--- Moon ---");
    println!("  mu: {:.6} km³/s²", moon.mu_km3_s2);
    println!("  Radius: {:.2} km", moon.radius_km);
    println!("  Parent: {:?}", moon.physical.orbital_parent_key);
    println!(
        "  Semi-major axis: {:.1} km",
        moon.physical.semi_major_axis_km
    );
    println!("  SOI: {:.1} km", moon.soi_km(earth)?);
    println!("  Min flyby radius: {:.1} km", moon.min_flyby_radius_km());

    // ── 5. Sphere of influence ─────────────────────────────────────────
    println!("\n--- Sphere of Influence (via registry) ---");
    let soi_bodies = ["mercury", "venus", "earth", "mars", "jupiter", "saturn"];
    for name in &soi_bodies {
        match registry.soi_km(*name)? {
            Some(soi) => println!(
                "  {:10} SOI = {:>12.1} km ({:.4} AU)",
                name,
                soi,
                soi / 149597870.7
            ),
            None => println!("  {name:10} SOI = unavailable (no orbital parent)"),
        }
    }

    // ── 6. Central body inference for transfers ────────────────────────
    println!("\n--- Central body inference ---");
    let pairs = [
        ("earth", "mars"),
        ("earth", "moon"),
        ("moon", "earth"),
        ("io", "europa"),
        ("mars", "phobos"),
    ];
    for (dep, arr) in &pairs {
        let departure = BodyRegistryKey::new(dep)?;
        let arrival = BodyRegistryKey::new(arr)?;
        let central = registry.infer_central_body(&departure, &arrival);
        println!("  {} → {} : central body = {}", dep, arr, central);
    }

    // ── 7. Register a custom body ──────────────────────────────────────
    println!("\n--- Custom body registration ---");
    let mut custom_registry = registry.clone();
    custom_registry.register(
        CelestialBody {
            key: BodyRegistryKey::from_static("apophis"),
            name: "99942 Apophis".to_string(),
            naif_id: 2099942,
            mu_km3_s2: 1.96e-9,
            radius_km: 0.185,
            physical: BodyPhysicalData {
                semi_major_axis_km: 137_990_000.0, // ~0.922 AU
                orbital_parent_key: Some(BodyRegistryKey::from_static("sun")),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        },
        RegistrationPolicy::RejectExisting,
    )?;
    let apophis = custom_registry.get("apophis").unwrap();
    println!(
        "  Registered '{}' (NAIF {}): mu={:.2e} km³/s², R={:.3} km",
        apophis.name, apophis.naif_id, apophis.mu_km3_s2, apophis.radius_km
    );
    match custom_registry.soi_km("apophis")? {
        Some(soi) => println!("  SOI: {soi:.6} km"),
        None => println!("  SOI: unavailable (no orbital parent)"),
    }
    println!("  Catalog now has {} bodies", custom_registry.len());

    Ok(())
}
