//! Getting Started — two-body propagation and orbital elements.
//!
//! Demonstrates:
//!   - Setting up a two-body scenario around Earth
//!   - Propagating a LEO spacecraft for one orbit
//!   - Inspecting the trajectory output
//!   - Computing Keplerian orbital elements from Cartesian state
//!
//! Run with: `cargo run --example 01_getting_started`

use std::f64::consts::PI;

use leibniz_examples::{NullSpice, default_bodies, run_single_spacecraft};
use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, NativeEventConfig, PropagationOptions},
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::context::Context,
    simulation::LaneDynamicsSpec,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. Runtime context ─────────────────────────────────────────────
    let spice = NullSpice;
    let bodies = default_bodies();
    let ctx = Context::new(&spice, &bodies);

    let earth = bodies
        .get("earth")
        .expect("earth should be in the registry");
    println!("Earth  mu = {:.4} km³/s²", earth.mu_km3_s2);
    println!("       R  = {:.2} km", earth.radius_km);

    // ── 2. Scenario: two-body around Earth ─────────────────────────────
    let scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )?;

    // ── 3. Spacecraft and initial state ────────────────────────────────
    let spacecraft = Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.5)?)?;

    // Circular LEO at ~300 km altitude, 28.5° inclination
    let r0 = earth.radius_km + 300.0;
    let v0 = (earth.mu_km3_s2 / r0).sqrt();
    let inc = 28.5_f64.to_radians();

    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [r0, 0.0, 0.0],
        [0.0, v0 * inc.cos(), v0 * inc.sin()],
    )?;

    // ── 4. Propagate for one orbital period ────────────────────────────
    let period = 2.0 * PI * (r0.powi(3) / earth.mu_km3_s2).sqrt();
    println!(
        "\nOrbital period: {:.1} s  ({:.1} min)",
        period,
        period / 60.0
    );

    let n_points = 500;
    let t_eval: Vec<f64> = (0..n_points)
        .map(|i| i as f64 * period / (n_points - 1) as f64)
        .collect();

    let integrator = IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 8,
        rtol: 1e-12,
        atol: 1e-12,
        max_step: f64::INFINITY,
        min_step: 1e-14,
        max_steps: 10_000_000,
    };

    let options = PropagationOptions::new(
        t_eval,
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, Default::default()),
        DiagnosticsOptions::default(),
    )?;

    let run = run_single_spacecraft(
        "spacecraft",
        spacecraft,
        state,
        scenario,
        options,
        LaneDynamicsSpec::scenario(),
        ctx,
    )?;
    let traj = run.trajectory_analysis().trajectory("spacecraft")?;
    println!("Trajectory: {} points, dim={}", traj.n_points(), traj.dim());

    // ── 5. Inspect first and last states ───────────────────────────────
    let first = traj.state_at_index(0)?;
    let last = traj.state_at_index(traj.n_points() - 1)?;
    println!(
        "First state: [{:.4}, {:.4}, {:.4}, {:.4}, {:.4}, {:.4}]",
        first[0], first[1], first[2], first[3], first[4], first[5]
    );
    println!(
        "Last state:  [{:.4}, {:.4}, {:.4}, {:.4}, {:.4}, {:.4}]",
        last[0], last[1], last[2], last[3], last[4], last[5]
    );

    // ── 6. Compute Keplerian elements from the initial Cartesian state ─
    let mu = earth.mu_km3_s2;
    let r_vec = [first[0], first[1], first[2]];
    let v_vec = [first[3], first[4], first[5]];
    let r_mag = (r_vec[0] * r_vec[0] + r_vec[1] * r_vec[1] + r_vec[2] * r_vec[2]).sqrt();
    let v_mag = (v_vec[0] * v_vec[0] + v_vec[1] * v_vec[1] + v_vec[2] * v_vec[2]).sqrt();

    // Vis-viva → semi-major axis
    let energy = v_mag * v_mag / 2.0 - mu / r_mag;
    let sma = -mu / (2.0 * energy);

    // Angular momentum vector
    let h = [
        r_vec[1] * v_vec[2] - r_vec[2] * v_vec[1],
        r_vec[2] * v_vec[0] - r_vec[0] * v_vec[2],
        r_vec[0] * v_vec[1] - r_vec[1] * v_vec[0],
    ];
    let h_mag = (h[0] * h[0] + h[1] * h[1] + h[2] * h[2]).sqrt();
    let inclination = (h[2] / h_mag).acos().to_degrees();

    // Eccentricity
    let e_vec = [
        (v_vec[1] * h[2] - v_vec[2] * h[1]) / mu - r_vec[0] / r_mag,
        (v_vec[2] * h[0] - v_vec[0] * h[2]) / mu - r_vec[1] / r_mag,
        (v_vec[0] * h[1] - v_vec[1] * h[0]) / mu - r_vec[2] / r_mag,
    ];
    let ecc = (e_vec[0] * e_vec[0] + e_vec[1] * e_vec[1] + e_vec[2] * e_vec[2]).sqrt();

    println!("\n--- Keplerian elements (initial state) ---");
    println!("  a   = {:.2} km", sma);
    println!("  e   = {:.8}", ecc);
    println!("  i   = {:.2} deg", inclination);

    // Verify orbit closure: last state should match first
    let pos_diff = ((last[0] - first[0]).powi(2)
        + (last[1] - first[1]).powi(2)
        + (last[2] - first[2]).powi(2))
    .sqrt();
    println!(
        "\nOrbit closure error: {:.2e} km (should be near zero)",
        pos_diff
    );

    Ok(())
}
