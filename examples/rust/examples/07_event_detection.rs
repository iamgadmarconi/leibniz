//! Event Detection — propagation with terminal event conditions.
//!
//! Demonstrates:
//!   - Plane-crossing events (detecting when a state component crosses a value)
//!   - Sphere-crossing events (detecting when altitude crosses a threshold)
//!   - Event options: direction, terminal flag, tolerances
//!   - Inspecting event outcomes
//!
//! Run with: `cargo run --example 07_event_detection`

use std::f64::consts::PI;

use leibniz_examples::{NullSpice, default_bodies, run_single_spacecraft};
use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{
            DiagnosticsOptions, NativeEventConfig, PropagationOptions, events::EventOptions,
        },
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::context::Context,
    simulation::LaneDynamicsSpec,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let spice = NullSpice;
    let bodies = default_bodies();
    let ctx = Context::new(&spice, &bodies);
    let earth = bodies.get("earth").expect("earth in registry");
    let mu = earth.mu_km3_s2;

    let scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )?;
    let spacecraft = Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.5)?)?;

    let integrator = IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 8,
        rtol: 1e-12,
        atol: 1e-12,
        max_step: f64::INFINITY,
        min_step: 1e-14,
        max_steps: 10_000_000,
    };

    // ── 1. Plane-crossing event: detect y=0 crossing (ascending node) ──
    println!("=== Plane-Crossing Event: Ascending Node Detection ===\n");

    let r0 = earth.radius_km + 400.0;
    let v0 = (mu / r0).sqrt();
    let inc = 45.0_f64.to_radians();

    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [r0, 0.0, 0.0],
        [0.0, v0 * inc.cos(), v0 * inc.sin()],
    )?;

    let period = 2.0 * PI * (r0.powi(3) / mu).sqrt();
    let t_eval: Vec<f64> = (0..1000).map(|i| i as f64 * 2.0 * period / 999.0).collect();

    // Detect when z-component (index 2) crosses zero from negative to positive
    let event_options = EventOptions {
        direction: 1, // ascending: negative → positive
        terminal: true,
        xtol: 1e-12,
        gtol: 1e-12,
    };

    let options = PropagationOptions::new(
        t_eval,
        integrator,
        NativeEventConfig::from_parts(
            Some("plane_crossing"),
            2,   // z-component
            0.0, // crossing value
            event_options,
        ),
        DiagnosticsOptions::default(),
    )?;

    let plane_run = run_single_spacecraft(
        "plane-crossing",
        spacecraft.clone(),
        state.clone(),
        scenario.clone(),
        options,
        LaneDynamicsSpec::scenario(),
        ctx.clone(),
    )?;
    let plane_trajectory = plane_run
        .trajectory_analysis()
        .trajectory("plane-crossing")?;

    if let Some(event) = plane_run
        .spacecraft_by_id("plane-crossing")
        .and_then(|spacecraft| spacecraft.event())
    {
        println!(
            "  Event detected at t = {:.4} s ({:.2} min)",
            event.time,
            event.time / 60.0
        );
        println!("  State at event: z = {:.6e} km", event.state[2]);
        println!("  Edge: {:?}", event.edge);
        println!("  Switching function value: {:.2e}", event.value);
        println!(
            "  Trajectory points until event: {}",
            plane_trajectory.n_points()
        );
    } else {
        println!("  No event detected (unexpected for 2 orbits with inclined orbit)");
    }

    // ── 2. Sphere-crossing event: detect altitude threshold ────────────
    println!("\n=== Sphere-Crossing Event: Altitude Threshold ===\n");

    // Eccentric orbit
    let r_peri = earth.radius_km + 300.0;
    let r_apo = earth.radius_km + 1000.0;
    let a_ecc = (r_peri + r_apo) / 2.0;
    let v_peri = (mu * (2.0 / r_peri - 1.0 / a_ecc)).sqrt();

    let state_ecc = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [r_peri, 0.0, 0.0],
        [0.0, v_peri, 0.0],
    )?;

    let period_ecc = 2.0 * PI * (a_ecc.powi(3) / mu).sqrt();
    let t_eval_ecc: Vec<f64> = (0..1000).map(|i| i as f64 * period_ecc / 999.0).collect();

    // Detect when orbit crosses 600 km altitude (from below)
    let target_radius = earth.radius_km + 600.0;
    let sphere_event_options = EventOptions {
        direction: 1, // outward crossing
        terminal: true,
        xtol: 1e-12,
        gtol: 1e-12,
    };

    let options_sphere = PropagationOptions::new(
        t_eval_ecc,
        integrator,
        NativeEventConfig::from_parts(
            Some("sphere_crossing"),
            0,
            target_radius,
            sphere_event_options,
        ),
        DiagnosticsOptions::default(),
    )?;

    let sphere_run = run_single_spacecraft(
        "sphere-crossing",
        spacecraft.clone(),
        state_ecc,
        scenario.clone(),
        options_sphere,
        LaneDynamicsSpec::scenario(),
        ctx.clone(),
    )?;

    if let Some(event) = sphere_run
        .spacecraft_by_id("sphere-crossing")
        .and_then(|spacecraft| spacecraft.event())
    {
        let r_event =
            (event.state[0].powi(2) + event.state[1].powi(2) + event.state[2].powi(2)).sqrt();
        let alt_event = r_event - earth.radius_km;
        println!(
            "  Target altitude: {:.0} km (r = {:.2} km)",
            600.0, target_radius
        );
        println!("  Event detected at t = {:.4} s", event.time);
        println!(
            "  Radius at event: {:.6} km (altitude = {:.4} km)",
            r_event, alt_event
        );
        println!("  Edge: {:?}", event.edge);
        println!("  Error: {:.2e} km", (r_event - target_radius).abs());
    } else {
        println!("  No sphere-crossing event detected");
    }

    // ── 3. Non-terminal event (count crossings) ────────────────────────
    println!("\n=== Non-Terminal Event: Count Crossings ===\n");
    println!("  (Non-terminal events let propagation continue past the crossing.)");
    println!("  In this API, terminal=false still reports the first detected event,");
    println!("  but the trajectory extends to the full time span.");

    let t_eval_full: Vec<f64> = (0..1000).map(|i| i as f64 * 2.0 * period / 999.0).collect();

    let non_terminal_options = EventOptions {
        direction: 0, // either direction
        terminal: false,
        xtol: 1e-12,
        gtol: 1e-12,
    };

    let options_nt = PropagationOptions::new(
        t_eval_full,
        integrator,
        NativeEventConfig::from_parts(Some("plane_crossing"), 2, 0.0, non_terminal_options),
        DiagnosticsOptions::default(),
    )?;

    let non_terminal_run = run_single_spacecraft(
        "non-terminal",
        spacecraft,
        state,
        scenario,
        options_nt,
        LaneDynamicsSpec::scenario(),
        ctx,
    )?;
    let non_terminal_trajectory = non_terminal_run
        .trajectory_analysis()
        .trajectory("non-terminal")?;
    println!(
        "  Trajectory spans {} points over {:.1} s",
        non_terminal_trajectory.n_points(),
        non_terminal_trajectory.times().last().unwrap_or(&0.0)
    );
    if let Some(event) = non_terminal_run
        .spacecraft_by_id("non-terminal")
        .and_then(|spacecraft| spacecraft.event())
    {
        println!("  First event at t = {:.4} s", event.time);
    }

    Ok(())
}
