//! Perturbation Models — comparing Keplerian vs J2-perturbed orbits.
//!
//! Demonstrates:
//!   - Setting up perturbation declarations (J2 zonal gravity)
//!   - Propagating two scenarios and comparing results
//!   - Observing RAAN precession and SMA drift from J2
//!
//! Run with: `cargo run --example 05_perturbations`

use leibniz_examples::{NullSpice, default_bodies, run_single_spacecraft};
use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, NativeEventConfig, PropagationOptions},
    },
    mission::scenario::{
        BodyRegistryKey, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec,
    },
    mission::spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    runtime::context::Context,
    simulation::LaneDynamicsSpec,
};

fn orbital_elements(state: &[f64], mu: f64) -> (f64, f64, f64) {
    let r = (state[0] * state[0] + state[1] * state[1] + state[2] * state[2]).sqrt();
    let v = (state[3] * state[3] + state[4] * state[4] + state[5] * state[5]).sqrt();
    let sma = -mu / (v * v - 2.0 * mu / r);

    let h = [
        state[1] * state[5] - state[2] * state[4],
        state[2] * state[3] - state[0] * state[5],
        state[0] * state[4] - state[1] * state[3],
    ];
    let h_mag = (h[0] * h[0] + h[1] * h[1] + h[2] * h[2]).sqrt();
    let inc = (h[2] / h_mag).acos().to_degrees();

    let n = [-h[1], h[0], 0.0];
    let n_mag = (n[0] * n[0] + n[1] * n[1]).sqrt();
    let raan = if n_mag > 1e-10 {
        let cos_raan = n[0] / n_mag;
        let raan_rad = cos_raan.acos();
        if n[1] >= 0.0 {
            raan_rad.to_degrees()
        } else {
            360.0 - raan_rad.to_degrees()
        }
    } else {
        0.0
    };

    (sma, inc, raan)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let spice = NullSpice;
    let bodies = default_bodies();
    let ctx = Context::new(&spice, &bodies);
    let earth = bodies.get("earth").expect("earth in registry");
    let mu = earth.mu_km3_s2;

    // ── 1. Common orbit: LEO at 400 km, 51.6° (ISS-like) ──────────────
    let r0 = earth.radius_km + 400.0;
    let v0 = (mu / r0).sqrt();
    let inc = 51.6_f64.to_radians();

    let physical = PhysicalProperties::new(420000.0, 2500.0, 2.2, 1.5)?;
    let initial_state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [r0, 0.0, 0.0],
        [0.0, v0 * inc.cos(), v0 * inc.sin()],
    )?;

    // Propagate for 7 days
    let t_end = 7.0 * 86400.0;
    let n_points = 2000;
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

    // ── 2. Keplerian (two-body) propagation ────────────────────────────
    let scenario_kep = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )?;

    let options_kep = PropagationOptions::new(
        t_eval.clone(),
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, Default::default()),
        DiagnosticsOptions::default(),
    )?;

    let run_kep = run_single_spacecraft(
        "keplerian",
        Spacecraft::new(physical.clone())?,
        initial_state.clone(),
        scenario_kep,
        options_kep,
        LaneDynamicsSpec::scenario(),
        ctx.clone(),
    )?;

    // ── 3. J2-perturbed propagation ────────────────────────────────────
    let scenario_j2 = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: BodyRegistryKey::new("earth")?,
            degree: 2,
        })],
    )?;

    let options_j2 = PropagationOptions::new(
        t_eval.clone(),
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, Default::default()),
        DiagnosticsOptions::default(),
    )?;

    let run_j2 = run_single_spacecraft(
        "j2",
        Spacecraft::new(physical)?,
        initial_state,
        scenario_j2,
        options_j2,
        LaneDynamicsSpec::scenario(),
        ctx,
    )?;

    // ── 4. Compare results ─────────────────────────────────────────────
    println!("--- Keplerian vs J2 comparison over 7 days ---\n");
    println!(
        "{:>8}  {:>12} {:>8} {:>8}  {:>12} {:>8} {:>8}",
        "Day", "SMA(kep)", "i(kep)", "Ω(kep)", "SMA(J2)", "i(J2)", "Ω(J2)"
    );
    println!("{}", "-".repeat(80));

    let traj_kep = run_kep.trajectory_analysis().trajectory("keplerian")?;
    let traj_j2 = run_j2.trajectory_analysis().trajectory("j2")?;

    for day in 0..=7 {
        let idx = ((day as f64 / 7.0) * (n_points - 1) as f64) as usize;
        let idx = idx.min(traj_kep.n_points() - 1);

        let state_kep = traj_kep.state_at_index(idx)?;
        let state_j2 = traj_j2.state_at_index(idx)?;

        let (sma_k, inc_k, raan_k) = orbital_elements(state_kep, mu);
        let (sma_j, inc_j, raan_j) = orbital_elements(state_j2, mu);

        println!(
            "{:>8}  {:>12.2} {:>8.3} {:>8.3}  {:>12.2} {:>8.3} {:>8.3}",
            day, sma_k, inc_k, raan_k, sma_j, inc_j, raan_j
        );
    }

    // ── 5. Summary of J2 effects ───────────────────────────────────────
    let last_kep = traj_kep.state_at_index(traj_kep.n_points() - 1)?;
    let last_j2 = traj_j2.state_at_index(traj_j2.n_points() - 1)?;

    let (_, _, raan_kep_final) = orbital_elements(last_kep, mu);
    let (_, _, raan_j2_final) = orbital_elements(last_j2, mu);
    let raan_drift = raan_j2_final - raan_kep_final;

    println!("\n--- J2 effects after 7 days ---");
    println!("  RAAN drift: {:.4}°", raan_drift);
    println!("  RAAN drift rate: {:.4}°/day", raan_drift / 7.0);

    // Analytical J2 RAAN rate for comparison
    let n = (mu / r0.powi(3)).sqrt();
    let p = r0; // circular orbit: p = a
    let re_p2 = (earth.radius_km / p).powi(2);
    let analytical_raan_rate = -1.5 * n * earth.physical.j2 * re_p2 * inc.cos(); // rad/s
    let analytical_raan_deg_per_day = analytical_raan_rate.to_degrees() * 86400.0;
    println!(
        "  Analytical J2 RAAN rate: {:.4}°/day",
        analytical_raan_deg_per_day
    );

    Ok(())
}
