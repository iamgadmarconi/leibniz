//! Lambert Solver — transfer trajectory between two positions.
//!
//! Demonstrates:
//!   - Solving the Lambert boundary-value problem
//!   - Computing departure and arrival velocities
//!   - Comparing short-way and long-way solutions
//!   - Computing delta-V from circular parking orbits
//!
//! Run with: `cargo run --example 03_lambert_solver`

use native_core::dynamics::transfers::lambert::{
    LambertRequest, LambertService,
    types::{MultiRevBranch, TransferPath},
};

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mu_earth = 398600.435507; // km³/s²

    // ── 1. Define departure and arrival positions ──────────────────────
    let r1 = [5000.0, 10000.0, 2100.0]; // km
    let r2 = [-14600.0, 2500.0, 7000.0]; // km
    let tof = 3600.0; // seconds

    println!("Lambert Problem");
    println!(
        "  Departure: [{:.1}, {:.1}, {:.1}] km  (|r1| = {:.1} km)",
        r1[0],
        r1[1],
        r1[2],
        norm3(r1)
    );
    println!(
        "  Arrival:   [{:.1}, {:.1}, {:.1}] km  (|r2| = {:.1} km)",
        r2[0],
        r2[1],
        r2[2],
        norm3(r2)
    );
    println!("  TOF:       {:.0} s ({:.1} min)", tof, tof / 60.0);

    // ── 2. Solve short-way transfer ────────────────────────────────────
    let request_short = LambertRequest {
        r1,
        r2,
        tof_seconds: tof,
        revolutions: 0,
        mu: mu_earth,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    };

    let solution_short = LambertService::solve(request_short)?;
    let short_v1 = solution_short.v1();
    let short_v2 = solution_short.v2();
    let short_extrema = solution_short.extremal_distances();
    println!("\n--- Short-way solution ---");
    println!(
        "  v1 = [{:.6}, {:.6}, {:.6}] km/s  (|v1| = {:.4} km/s)",
        short_v1[0],
        short_v1[1],
        short_v1[2],
        norm3(short_v1)
    );
    println!(
        "  v2 = [{:.6}, {:.6}, {:.6}] km/s  (|v2| = {:.4} km/s)",
        short_v2[0],
        short_v2[1],
        short_v2[2],
        norm3(short_v2)
    );
    println!(
        "  Extremal distances: [{:.1}, {:.1}] km",
        short_extrema[0], short_extrema[1]
    );
    println!("  Solver: {:?}", solution_short.solver());

    // ── 3. Solve long-way transfer ─────────────────────────────────────
    let request_long = LambertRequest {
        r1,
        r2,
        tof_seconds: tof,
        revolutions: 0,
        mu: mu_earth,
        prograde: true,
        path: TransferPath::LongWay,
        branch: MultiRevBranch::Right,
    };

    let solution_long = LambertService::solve(request_long)?;
    let long_v1 = solution_long.v1();
    let long_v2 = solution_long.v2();
    println!("\n--- Long-way solution ---");
    println!(
        "  v1 = [{:.6}, {:.6}, {:.6}] km/s  (|v1| = {:.4} km/s)",
        long_v1[0],
        long_v1[1],
        long_v1[2],
        norm3(long_v1)
    );
    println!(
        "  v2 = [{:.6}, {:.6}, {:.6}] km/s  (|v2| = {:.4} km/s)",
        long_v2[0],
        long_v2[1],
        long_v2[2],
        norm3(long_v2)
    );

    // ── 4. Delta-V from circular parking orbits ────────────────────────
    println!("\n--- Delta-V from circular orbits ---");
    let v_circ_dep = (mu_earth / norm3(r1)).sqrt();
    let v_circ_arr = (mu_earth / norm3(r2)).sqrt();

    println!("  Circular velocity at r1: {:.4} km/s", v_circ_dep);
    println!("  Circular velocity at r2: {:.4} km/s", v_circ_arr);
    println!(
        "  Excess speed at departure: {:.4} km/s",
        (norm3(short_v1) - v_circ_dep).abs()
    );
    println!(
        "  Excess speed at arrival:   {:.4} km/s",
        (norm3(short_v2) - v_circ_arr).abs()
    );

    // ── 5. Circular orbit verification ─────────────────────────────────
    println!("\n--- Circular orbit verification ---");
    let radius: f64 = 7000.0;
    let tof_quarter = std::f64::consts::FRAC_PI_2 * (radius.powi(3) / mu_earth).sqrt();
    let request_circ = LambertRequest {
        r1: [radius, 0.0, 0.0],
        r2: [0.0, radius, 0.0],
        tof_seconds: tof_quarter,
        revolutions: 0,
        mu: mu_earth,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    };
    let sol_circ = LambertService::solve(request_circ)?;
    let v_expected = (mu_earth / radius).sqrt();
    println!(
        "  Quarter-orbit at r={:.0} km: |v1|={:.6}, expected={:.6} km/s",
        radius,
        norm3(sol_circ.v1()),
        v_expected
    );
    println!(
        "  Velocity error: {:.2e} km/s",
        (norm3(sol_circ.v1()) - v_expected).abs()
    );

    Ok(())
}
