//! Orbital Maneuvers — impulsive burns with event triggers.
//!
//! Demonstrates:
//!   - Creating an impulsive burn (Hohmann-like apoapsis raise)
//!   - Attaching a maneuver plan to lane dynamics
//!   - Inspecting the maneuver execution report
//!
//! Run with: `cargo run --example 02_orbital_maneuvers`

use std::f64::consts::PI;

use leibniz_examples::{NullSpice, default_bodies, run_single_spacecraft};
use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::{BurnFrame, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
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
    let spice = NullSpice;
    let bodies = default_bodies();
    let ctx = Context::new(&spice, &bodies);
    let earth = bodies.get("earth").expect("earth in registry");
    let mu = earth.mu_km3_s2;

    // ── 1. Initial circular orbit at 300 km ────────────────────────────
    let r0 = earth.radius_km + 300.0;
    let v0 = (mu / r0).sqrt();

    let scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )?;

    let spacecraft = Spacecraft::new(PhysicalProperties::new(1000.0, 20.0, 2.2, 1.5)?)?;
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [r0, 0.0, 0.0],
        [0.0, v0, 0.0],
    )?;

    // ── 2. Compute Hohmann transfer delta-Vs ───────────────────────────
    let r_target = earth.radius_km + 800.0; // raise apoapsis to 800 km
    let a_transfer = (r0 + r_target) / 2.0;
    let dv1 = (mu * (2.0 / r0 - 1.0 / a_transfer)).sqrt() - v0;
    let dv2 = (mu / r_target).sqrt() - (mu * (2.0 / r_target - 1.0 / a_transfer)).sqrt();

    println!(
        "Hohmann transfer: {:.2} km → {:.2} km altitude",
        r0 - earth.radius_km,
        r_target - earth.radius_km
    );
    println!("  dV1 (prograde at periapsis): {:.4} km/s", dv1);
    println!("  dV2 (prograde at apoapsis):  {:.4} km/s", dv2);
    println!("  Total dV:                    {:.4} km/s", dv1 + dv2);

    // ── 3. Build maneuver plan ─────────────────────────────────────────
    // First burn: at epoch 0 (we start at periapsis), prograde in VNB frame
    let burn1 = ManeuverCommand::Impulsive(ImpulsiveBurnSpec::with_frame(
        0.0,
        [dv1, 0.0, 0.0],
        BurnFrame::Vnb,
    ));

    // Second burn: at apoapsis (half period of transfer orbit)
    let t_transfer_half = PI * (a_transfer.powi(3) / mu).sqrt();
    let burn2 = ManeuverCommand::Impulsive(ImpulsiveBurnSpec::with_frame(
        t_transfer_half,
        [dv2, 0.0, 0.0],
        BurnFrame::Vnb,
    ));

    let plan = ManeuverPlan::new(vec![burn1, burn2])?;

    // ── 4. Propagate with maneuver plan ────────────────────────────────
    let period_final = 2.0 * PI * (r_target.powi(3) / mu).sqrt();
    let t_end = t_transfer_half + period_final;
    let n_points = 1000;
    let t_eval: Vec<f64> = (0..n_points)
        .map(|i| i as f64 * t_end / (n_points - 1) as f64)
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
        LaneDynamicsSpec::scenario().with_maneuver_plan(plan.into_inner()),
        ctx,
    )?;
    let traj = run.trajectory_analysis().trajectory("spacecraft")?;

    // ── 5. Inspect results ─────────────────────────────────────────────
    println!("\nTrajectory: {} points", traj.n_points());

    if let Some(report) = run
        .spacecraft_by_id("spacecraft")
        .and_then(|spacecraft| spacecraft.maneuver_report())
    {
        println!("\n--- Maneuver execution report ---");
        println!(
            "  Total executed dV: {:.4} km/s",
            report.executed_delta_v_mps / 1000.0
        );
        println!("  Unresolved commands: {}", report.unresolved_command_count);
        for (i, outcome) in report.outcomes.iter().enumerate() {
            println!(
                "  Burn {}: status={:?}, dV={:.4} km/s",
                i + 1,
                outcome.status,
                outcome
                    .total_delta_v_magnitude()
                    .map(|dv| dv / 1000.0)
                    .unwrap_or(0.0)
            );
        }
    }

    // Check final orbit radius
    let last = traj.state_at_index(traj.n_points() - 1)?;
    let r_final = (last[0] * last[0] + last[1] * last[1] + last[2] * last[2]).sqrt();
    let v_final = (last[3] * last[3] + last[4] * last[4] + last[5] * last[5]).sqrt();
    let energy_final = v_final * v_final / 2.0 - mu / r_final;
    let sma_final = -mu / (2.0 * energy_final);
    println!(
        "\nFinal orbit: a = {:.2} km  (target = {:.2} km)",
        sma_final, r_target
    );

    Ok(())
}
