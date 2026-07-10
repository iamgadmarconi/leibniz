//! CR3BP Analysis — Circular Restricted Three-Body Problem.
//!
//! Demonstrates:
//!   - Looking up named CR3BP systems (Earth-Moon, Sun-Jupiter, …)
//!   - Building dynamic systems from body registry data
//!   - System parameters: mass ratio, distance/time/velocity scales
//!   - Generating a Lyapunov orbit family around L1
//!
//! Run with: `cargo run --example 04_cr3bp_analysis`

use leibniz_examples::{NullSpice, default_bodies};
use native_core::{
    dynamics::cr3bp::{
        Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpPeriodicOrbitFamily, Cr3bpZenith,
        OrbitFamilySeedRequest, list_named_systems, named_system,
        service::{Cr3bpOrbitFamilyRequest, Cr3bpOrbitFamilyTarget, Cr3bpService},
    },
    runtime::context::Context,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. List all named CR3BP systems ────────────────────────────────
    let systems = list_named_systems();
    println!("Available CR3BP systems ({}):", systems.len());
    for sys in &systems {
        println!(
            "  {:20}  mu={:.12e}  L*={:.1} km  T*={:.1} s",
            format!("{}-{}", sys.primary, sys.secondary),
            sys.mu,
            sys.distance_scale_km,
            sys.time_scale_s(),
        );
    }

    // ── 2. Earth-Moon system in detail ─────────────────────────────────
    let em = named_system("earth_moon")?;
    println!("\n--- Earth-Moon system ---");
    println!("  mu (mass ratio):     {:.15}", em.mu);
    println!("  Distance scale:      {:.1} km", em.distance_scale_km);
    println!(
        "  Time scale:          {:.4} s ({:.2} days)",
        em.time_scale_s(),
        em.time_scale_s() / 86400.0
    );
    println!(
        "  Velocity scale:      {:.6} km/s",
        em.velocity_scale_km_s()
    );
    println!("  mu_Earth:            {:.6} km³/s²", em.mu_primary);
    println!("  mu_Moon:             {:.6} km³/s²", em.mu_secondary);

    // ── 3. Build a dynamic system from the body registry ───────────────
    let bodies = default_bodies();
    let mars = bodies.get("mars").expect("mars should be in the registry");
    let phobos = bodies
        .get("phobos")
        .expect("phobos should be in the registry");
    let mars_phobos = Cr3bpDynamicSystem::from_bodies(mars, phobos, 9376.0)
        .expect("Mars-Phobos CR3BP system should be valid");
    println!("\n--- Mars-Phobos (from registry) ---");
    println!("  mu = {:.12e}", mars_phobos.mu.raw());
    println!("  L* = {:.1} km", mars_phobos.distance_scale_km);
    println!("  T* = {:.4} s", mars_phobos.time_scale_s());

    // ── 4. Also build from Context (which checks the named registry first)
    let spice = NullSpice;
    let ctx = Context::new(&spice, &bodies);
    let em_from_registry = Cr3bpDynamicSystem::from_registry("earth", "moon", &ctx)?;
    println!(
        "\nEarth-Moon from_registry matches named: {}",
        (em_from_registry.mu.raw() - em.mu).abs() < 1e-12
    );

    // ── 5. Generate a Lyapunov orbit family around L1 ──────────────────
    println!("\n--- L1 Lyapunov orbit family ---");
    let system = Cr3bpDynamicSystem::from_static(&em)?;
    let request = Cr3bpOrbitFamilyRequest {
        system: system.clone(),
        seed: OrbitFamilySeedRequest {
            mu: system.mu.raw(),
            family: Cr3bpPeriodicOrbitFamily::Lyapunov,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: Some(0.01),
            amplitude_y: None,
            amplitude_z: None,
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        },
        target: Cr3bpOrbitFamilyTarget::Auto,
        target_parameter: None,
        step_size: 0.02,
        max_members: 5,
        propagation_steps: 64,
    };

    let result = Cr3bpService::generate_orbit_family(request, ctx)?;
    println!("  Generated {} family members", result.members.len());
    for (i, member) in result.members.iter().enumerate() {
        let traj = &member.trajectory;
        println!(
            "    Member {}: {} points, Jacobi={:.8}",
            i + 1,
            traj.n_points(),
            member.jacobi,
        );
    }

    Ok(())
}
