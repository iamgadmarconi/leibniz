//! Frame Transforms — CR3BP rotating ↔ inertial conversions.
//!
//! Demonstrates:
//!   - Converting state vectors between synodic (rotating) and inertial frames
//!   - Jacobi constant computation and conservation verification
//!   - Effective potential in the CR3BP
//!   - Nondimensional ↔ dimensional unit conversion
//!
//! Run with: `cargo run --example 09_frame_transforms`

use std::f64::consts::PI;

use native_core::{
    dynamics::cr3bp::named_system,
    environment::coordinates::cr3bp::{
        crtbp_energy, energy_to_jacobi, inertial_to_rotating, rotating_to_inertial,
    },
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let em = named_system("earth_moon")?;
    let mu = em.mu;

    println!("=== CR3BP Frame Transforms (Earth-Moon) ===\n");
    println!("Mass ratio mu = {:.15}", mu);

    // ── 1. L1 approximate position (between Earth and Moon) ────────────
    // L1 is approximately at x = 1 - (mu/3)^(1/3) in nondimensional units
    let x_l1 = 1.0 - (mu / 3.0).cbrt();
    println!("\nApproximate L1 position: x = {:.8} (nondim)", x_l1);
    println!(
        "  In km: {:.1} km from Earth-Moon barycenter",
        x_l1 * em.distance_scale_km
    );
    println!(
        "  Distance from Moon: {:.1} km",
        (1.0 - mu - x_l1) * em.distance_scale_km
    );

    // ── 2. Rotating → Inertial transform ───────────────────────────────
    println!("\n--- Rotating → Inertial transform ---");

    // A state near L1 in the rotating frame
    let state_rot = [x_l1, 0.0, 0.0, 0.0, 0.01, 0.0]; // small y-velocity

    println!(
        "  Rotating: pos=[{:.6}, {:.6}, {:.6}], vel=[{:.6}, {:.6}, {:.6}]",
        state_rot[0], state_rot[1], state_rot[2], state_rot[3], state_rot[4], state_rot[5],
    );

    // Transform at t=0 (frames coincide)
    let state_iner_t0 = rotating_to_inertial(&state_rot, 0.0);
    println!(
        "  Inertial (t=0): pos=[{:.6}, {:.6}, {:.6}], vel=[{:.6}, {:.6}, {:.6}]",
        state_iner_t0[0],
        state_iner_t0[1],
        state_iner_t0[2],
        state_iner_t0[3],
        state_iner_t0[4],
        state_iner_t0[5],
    );

    // Transform at t=π/2 (frames rotated 90°)
    let state_iner_t90 = rotating_to_inertial(&state_rot, PI / 2.0);
    println!(
        "  Inertial (t=π/2): pos=[{:.6}, {:.6}, {:.6}], vel=[{:.6}, {:.6}, {:.6}]",
        state_iner_t90[0],
        state_iner_t90[1],
        state_iner_t90[2],
        state_iner_t90[3],
        state_iner_t90[4],
        state_iner_t90[5],
    );

    // ── 3. Round-trip verification ─────────────────────────────────────
    println!("\n--- Round-trip verification ---");
    let t_test = 1.234; // arbitrary time
    let state_inertial = rotating_to_inertial(&state_rot, t_test);
    let state_back = inertial_to_rotating(&state_inertial, t_test);

    let pos_err = ((state_rot[0] - state_back[0]).powi(2)
        + (state_rot[1] - state_back[1]).powi(2)
        + (state_rot[2] - state_back[2]).powi(2))
    .sqrt();
    let vel_err = ((state_rot[3] - state_back[3]).powi(2)
        + (state_rot[4] - state_back[4]).powi(2)
        + (state_rot[5] - state_back[5]).powi(2))
    .sqrt();

    println!("  At t = {:.3}:", t_test);
    println!("  Position round-trip error: {:.2e}", pos_err);
    println!("  Velocity round-trip error: {:.2e}", vel_err);

    // ── 4. Jacobi constant ─────────────────────────────────────────────
    println!("\n--- Jacobi Constant ---");

    let cj = energy_to_jacobi(crtbp_energy(&state_rot, mu));
    println!("  State near L1: C_J = {:.10}", cj);

    // Perturb velocity slightly and check Jacobi constant changes
    let state_perturbed = [x_l1, 0.0, 0.0, 0.0, 0.05, 0.0];
    let cj_perturbed = energy_to_jacobi(crtbp_energy(&state_perturbed, mu));
    println!("  Perturbed (vy=0.05): C_J = {:.10}", cj_perturbed);
    println!(
        "  Higher velocity → lower Jacobi constant: {}",
        cj_perturbed < cj
    );

    // ── 5. Unit conversion ─────────────────────────────────────────────
    println!("\n--- Unit Conversion ---");
    println!("  Distance scale (L*): {:.1} km", em.distance_scale_km);
    println!(
        "  Time scale (T*):     {:.4} s ({:.4} days)",
        em.time_scale_s(),
        em.time_scale_s() / 86400.0
    );
    println!(
        "  Velocity scale (V*): {:.6} km/s",
        em.velocity_scale_km_s()
    );

    // Convert the L1 state to dimensional units
    println!("\n  L1 state in dimensional units:");
    println!("    x  = {:.1} km", state_rot[0] * em.distance_scale_km);
    println!(
        "    vy = {:.6} km/s",
        state_rot[4] * em.velocity_scale_km_s()
    );

    // Moon position in nondimensional and dimensional units
    let x_moon = 1.0 - mu;
    println!(
        "\n  Moon position: x_nd = {:.10}, x_km = {:.1} km",
        x_moon,
        x_moon * em.distance_scale_km
    );

    Ok(())
}
