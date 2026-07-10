//! Constellation Design — Walker sizing, J2 secular rates, and repeat ground tracks.
//!
//! Demonstrates:
//!   - Walker / Streets-of-Coverage constellation sizing
//!   - J2 secular precession rates (RAAN, AOP, mean anomaly)
//!   - Repeat ground track orbit SMA computation
//!   - Sun-synchronous orbit verification
//!
//! Run with: `cargo run --example 06_constellation_design`

use std::f64::consts::PI;

use native_core::{
    environment::bodies::BodyRegistry,
    mission::constellation::{
        cgt::{bezout_subcycles, rgt_sma_j2, size_cgt},
        secular::{j2_secular_rates, nodal_day, nodal_period},
        walker::size_walker,
    },
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let bodies = BodyRegistry::default_solar_system();
    let earth = bodies.get("earth").expect("earth in registry");
    let mu = earth.mu_km3_s2;
    let j2 = earth.physical.j2;
    let r_eq = earth.radius_km;
    let omega_earth = earth.physical.rotation_rate_rad_s;

    // ── 1. Walker sizing for LEO coverage ──────────────────────────────
    println!("=== Walker Constellation Sizing ===\n");
    let altitude = 780.0; // km
    let elevation = 5.0; // deg minimum elevation
    let inclination = 86.4; // deg (near-polar)

    let result = size_walker(altitude, elevation, inclination, r_eq)?;
    println!(
        "Orbit: {:.0} km altitude, {:.1}° inclination",
        altitude, inclination
    );
    println!("Minimum elevation: {:.1}°", elevation);
    println!("  Earth central angle:  {:.2}°", result.theta_deg);
    println!("  Street half-width:    {:.2}°", result.theta_street_deg);
    println!("  Minimum T (total):    {}", result.min_t);
    println!("  Minimum P (planes):   {}", result.min_p);
    println!("  Minimum S (per plane):{}", result.min_s);
    println!("  Candidates:");
    for c in result.candidates.iter().take(5) {
        println!("    T={}, P={}, F={}, S={}", c.t, c.p, c.f, c.s);
    }

    // GPS-like altitude comparison
    let result_gps = size_walker(20200.0, 5.0, 55.0, r_eq)?;
    println!("\nGPS-like ({:.0} km, {:.1}° inc):", 20200.0, 55.0);
    println!(
        "  T={}, P={}, S={}",
        result_gps.min_t, result_gps.min_p, result_gps.min_s
    );

    // ── 2. J2 secular rates ────────────────────────────────────────────
    println!("\n=== J2 Secular Rates ===\n");

    let orbits = [
        ("ISS-like (400 km, 51.6°)", 400.0, 51.6),
        ("SSO (700 km, 98.2°)", 700.0, 98.2),
        ("GPS (20200 km, 55°)", 20200.0, 55.0),
        ("Polar LEO (780 km, 90°)", 780.0, 90.0),
    ];

    println!(
        "{:30}  {:>10} {:>10} {:>10}",
        "Orbit", "dΩ/dt", "dω/dt", "dM₀/dt"
    );
    println!(
        "{:30}  {:>10} {:>10} {:>10}",
        "", "(°/day)", "(°/day)", "(°/day)"
    );
    println!("{}", "-".repeat(64));

    for (name, alt, inc_deg) in &orbits {
        let a = r_eq + alt;
        let i = (*inc_deg as f64).to_radians();
        let (d_omega, d_aop, d_m0) = j2_secular_rates(a, 0.0, i, mu, j2, r_eq);

        println!(
            "{:30}  {:>10.4} {:>10.4} {:>10.4}",
            name,
            d_omega.to_degrees() * 86400.0,
            d_aop.to_degrees() * 86400.0,
            d_m0.to_degrees() * 86400.0,
        );
    }

    // ── 3. Sun-synchronous orbit verification ──────────────────────────
    println!("\n=== Sun-Synchronous Orbit ===\n");

    // SSO requires RAAN rate = 360°/365.25 days ≈ 0.9856°/day (prograde)
    let required_rate = 2.0 * PI / (365.25 * 86400.0); // rad/s
    let alt_sso = 700.0;
    let a_sso = r_eq + alt_sso;

    // Find SSO inclination: dOmega/dt = required_rate
    // dOmega/dt = -3/2 * n * J2 * (R/p)^2 * cos(i)
    let n_sso = (mu / a_sso.powi(3)).sqrt();
    let re_p2 = (r_eq / a_sso).powi(2);
    let cos_i_sso = -required_rate / (1.5 * n_sso * j2 * re_p2);
    let i_sso = cos_i_sso.acos();

    println!("At {:.0} km altitude:", alt_sso);
    println!(
        "  Required RAAN rate: {:.6}°/day",
        required_rate.to_degrees() * 86400.0
    );
    println!("  SSO inclination:    {:.4}°", i_sso.to_degrees());

    let (actual_rate, _, _) = j2_secular_rates(a_sso, 0.0, i_sso, mu, j2, r_eq);
    println!(
        "  Actual RAAN rate:   {:.6}°/day",
        actual_rate.to_degrees() * 86400.0
    );

    // ── 4. Nodal period and day ────────────────────────────────────────
    println!("\n=== Nodal Period ===\n");
    let a_iss = r_eq + 400.0;
    let i_iss = 51.6_f64.to_radians();
    let t_kep = 2.0 * PI * (a_iss.powi(3) / mu).sqrt();
    let t_nod = nodal_period(a_iss, 0.0, i_iss, mu, j2, r_eq);
    let t_day = nodal_day(a_iss, 0.0, i_iss, mu, j2, r_eq, omega_earth);

    println!("ISS orbit (400 km, 51.6°):");
    println!(
        "  Keplerian period:  {:.2} s ({:.2} min)",
        t_kep,
        t_kep / 60.0
    );
    println!(
        "  Nodal period:      {:.2} s ({:.2} min)",
        t_nod,
        t_nod / 60.0
    );
    println!(
        "  Nodal day:         {:.2} s ({:.2} hr)",
        t_day,
        t_day / 3600.0
    );

    // ── 5. Repeat ground track orbit (Landsat-like) ────────────────────
    println!("\n=== Repeat Ground Track Orbit ===\n");

    let rgt = rgt_sma_j2(233, 16, 98.2, mu, j2, r_eq, omega_earth, 0.0)?;
    println!("Landsat-7 (233 rev / 16 days, i=98.2°):");
    println!("  Converged:         {}", rgt.converged);
    println!("  SMA:               {:.2} km", rgt.sma_km);
    println!("  Altitude:          {:.2} km", rgt.altitude_km);
    println!("  Keplerian SMA:     {:.2} km", rgt.keplerian_sma_km);
    println!("  J2 correction:     {:.4} km", rgt.j2_correction_km);
    println!("  Nodal period:      {:.2} s", rgt.nodal_period_s);

    // Subcycle table
    let subcycles = bezout_subcycles(233, 16)?;
    println!("\n  Subcycle table (first 5 of {}):", subcycles.len());
    for entry in subcycles.iter().take(5) {
        println!(
            "    k={:>3}, d={:>3} days, spacing={:.2}°",
            entry.k, entry.days, entry.spacing_deg
        );
    }

    // ── 6. CGT constellation sizing ────────────────────────────────────
    println!("\n=== CGT Sizing ===\n");
    let cgt = size_cgt(
        233,
        16,
        98.2,
        2.0,
        Some(2.0),
        mu,
        j2,
        r_eq,
        omega_earth,
        0.0,
    )?;
    println!(
        "RGT params: R={}, D={}, K={}, K'={}",
        cgt.rgt.r, cgt.rgt.d, cgt.rgt.k, cgt.rgt.k_prime
    );
    println!("Ground track spacing: {:.4}°", cgt.ground_track_spacing_deg);
    match cgt.single_sat_revisit_days {
        Some(days) => println!("Single-sat revisit:   {days:.1} days"),
        None => println!("Single-sat revisit:   unavailable for this track geometry"),
    }
    if let Some(scaling) = &cgt.constellation_scaling {
        println!("To achieve ≤2-day MRT: {} satellites", scaling.n_sat);
        println!(
            "  Effective spacing:   {:.4}°",
            scaling.effective_spacing_deg
        );
        println!(
            "  Achieved revisit:    {:.1} days",
            scaling.achieved_revisit_days
        );
    }

    Ok(())
}
