/// Analytical initial guesses for objective-based optimization.
///
/// Good seeds dramatically improve convergence. These functions compute
/// approximate delta-V vectors using closed-form solutions, which the
/// optimizer then refines.
use std::f64::consts::PI;

use crate::{
    dynamics::transfers::kepler::{TrueAnomalyOrbitalElements, ic2par_true_anomaly},
    math::numerics::math::{cross3, norm3, normalize3, position, scale3, split_pos_vel},
    mission::objectives::types::{ElementTarget, OrbitalElement, PlanningContext},
};

fn is_angular_idx(idx: usize) -> bool {
    matches!(idx, 2..=5)
}

fn angular_diff(target: f64, current: f64) -> f64 {
    let diff = target - current;
    let wrapped = (diff + PI).rem_euclid(2.0 * PI) - PI;
    if wrapped.is_nan() { diff } else { wrapped }
}

fn coe_value(elements: &TrueAnomalyOrbitalElements, idx: usize) -> f64 {
    match idx {
        0 => elements.sma,
        1 => elements.ecc,
        2 => elements.inc,
        3 => elements.raan,
        4 => elements.aop,
        5 => elements.true_anomaly,
        _ => unreachable!("COE index {idx} out of range"),
    }
}

/// Map an OrbitalElement to its COE index (0–4), or None if not a COE element.
fn element_to_coe_idx(element: &OrbitalElement) -> Option<usize> {
    match element {
        OrbitalElement::SemiMajorAxis => Some(0),
        OrbitalElement::Eccentricity => Some(1),
        OrbitalElement::Inclination => Some(2),
        OrbitalElement::Raan => Some(3),
        OrbitalElement::ArgPeriapsis => Some(4),
        _ => None,
    }
}

/// Returns (dv_inertial, optimal_burn_time) using GVE analysis.
///
/// Returns `None` when the target element isn't suitable for GVE seeding
/// (e.g., equinoctial elements, or degenerate cases like AoP for near-circular).
pub(crate) fn seed_element_target_gve(
    ctx: &PlanningContext,
    target: &ElementTarget,
) -> Option<([f64; 3], f64)> {
    let idx = element_to_coe_idx(&target.element)?;

    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_true_anomaly(r, v, ctx.mu);

    // Degeneracy checks
    if idx == 4 && el.ecc < 1e-4 {
        return None;
    } // AoP undefined for near-circular
    if idx == 3 && el.inc.sin() < 1e-4 {
        return None;
    } // RAAN undefined for near-equatorial

    let current_value = coe_value(&el, idx);
    let delta = if is_angular_idx(idx) {
        angular_diff(target.value, current_value)
    } else {
        target.value - current_value
    };

    if delta.abs() < 1e-12 {
        return None;
    }

    let seed = crate::dynamics::gve::optimal_burn_location(&el.to_array(), ctx.mu, idx, delta, 360);

    if seed.dv_magnitude < 1e-12 {
        return None;
    }

    Some((seed.dv_inertial, seed.coast_time))
}

/// Multi-element combined seed at GVE-optimal location for primary target.
pub(crate) fn seed_multi_element_gve(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
) -> Option<([f64; 3], f64)> {
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_true_anomaly(r, v, ctx.mu);

    let mut gve_targets = Vec::new();
    for target in targets {
        let idx = match element_to_coe_idx(&target.element) {
            Some(i) => i,
            None => continue,
        };
        let current_value = coe_value(&el, idx);
        let delta = if is_angular_idx(idx) {
            angular_diff(target.value, current_value)
        } else {
            target.value - current_value
        };
        if delta.abs() > 1e-12 {
            gve_targets.push((idx, delta));
        }
    }

    if gve_targets.is_empty() {
        return None;
    }

    let seed = crate::dynamics::gve::multi_element_burn_seed(&el.to_array(), ctx.mu, &gve_targets);

    if seed.dv_magnitude < 1e-12 {
        return None;
    }

    Some((seed.dv_inertial, seed.coast_time))
}

/// Seed for element targeting: compute an approximate delta-V to move a single
/// element toward its target value.
///
/// Tries GVE-aware seeding first for better direction guidance, falling back
/// to heuristics when GVE degenerates.
pub(crate) fn seed_element_target(ctx: &PlanningContext, target: &ElementTarget) -> [f64; 3] {
    // Try GVE-aware seed first
    if let Some((dv, _)) = seed_element_target_gve(ctx, target) {
        return dv;
    }

    // Fallback to heuristic seeding
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_true_anomaly(r, v, ctx.mu);
    let v_mag = norm3(v);

    match target.element {
        OrbitalElement::SemiMajorAxis => {
            // vis-viva: v² = μ(2/r - 1/a)
            // Δv ≈ v_new - v_current along velocity direction
            let r_mag = norm3(r);
            let v_current = v_mag;
            let v_needed_sq = ctx.mu * (2.0 / r_mag - 1.0 / target.value);
            if v_needed_sq <= 0.0 {
                return [0.0; 3];
            }
            let v_needed = v_needed_sq.sqrt();
            let dv_mag = v_needed - v_current;
            if let Some(v_hat) = normalize3(v) {
                scale3(v_hat, dv_mag)
            } else {
                [dv_mag, 0.0, 0.0]
            }
        }
        OrbitalElement::Eccentricity => {
            // Approximate: change in eccentricity via tangential burn
            let a = el.sma;
            let e_current = el.ecc;
            let de = target.value - e_current;
            // Rough scaling: Δv ≈ v_circ · |Δe| / 2
            let v_circ = (ctx.mu / a).sqrt();
            let dv_mag = v_circ * de.abs() / 2.0;
            if let Some(v_hat) = normalize3(v) {
                scale3(v_hat, dv_mag * de.signum())
            } else {
                [0.0; 3]
            }
        }
        OrbitalElement::Inclination => {
            // Plane change: Δv = 2·v·sin(Δi/2) in the cross-track direction
            let di = target.value - el.inc; // radians
            let dv_mag = 2.0 * v_mag * (di / 2.0).sin().abs();
            let h = cross3(r, v);
            if let Some(h_hat) = normalize3(h) {
                // Normal to the orbit plane
                scale3(h_hat, if di > 0.0 { dv_mag } else { -dv_mag })
            } else {
                [0.0, 0.0, dv_mag]
            }
        }
        OrbitalElement::Raan => {
            // RAAN change is a plane rotation. The angle between the two
            // orbital planes depends on both the RAAN difference and the
            // inclination: θ = acos(cos²i + sin²i·cos(ΔΩ)).
            // Seed with an out-of-plane burn scaled by θ.
            let d_raan = target.value - el.raan; // radians
            let inc = el.inc;
            let cos_theta = inc.cos() * inc.cos() + inc.sin() * inc.sin() * d_raan.cos();
            let theta = cos_theta.clamp(-1.0, 1.0).acos();
            let dv_mag = 2.0 * v_mag * (theta / 2.0).sin();
            let h = cross3(r, v);
            if let Some(h_hat) = normalize3(h) {
                scale3(h_hat, if d_raan > 0.0 { dv_mag } else { -dv_mag })
            } else {
                [0.0, 0.0, dv_mag]
            }
        }
        OrbitalElement::ArgPeriapsis => {
            // Rotating the line of apsides requires an in-plane component
            // perpendicular to the radial direction. Approximate the Δv
            // from the angular change scaled by eccentricity and velocity.
            let d_aop = target.value - el.aop; // radians
            let e = el.ecc;
            // For near-circular orbits AoP is ill-defined; use a small seed
            let dv_mag = if e > 1.0e-4 {
                v_mag * e * d_aop.abs().min(std::f64::consts::PI) / 2.0
            } else {
                v_mag * 0.01
            };
            if let Some(v_hat) = normalize3(v) {
                // Tangential seed — optimizer will refine direction
                scale3(v_hat, dv_mag * d_aop.signum())
            } else {
                [dv_mag, 0.0, 0.0]
            }
        }
        _ => {
            // For other elements, start with zero (let optimizer find it)
            [0.0; 3]
        }
    }
}

/// Seed for escape burn: compute tangential burn magnitude from vis-viva.
pub(crate) fn seed_escape(ctx: &PlanningContext, c3: f64) -> [f64; 3] {
    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let v_current = norm3(v);

    // At current radius, need v² = v_esc² + c3 = 2μ/r + c3
    let v_needed_sq = 2.0 * ctx.mu / r_mag + c3;
    if v_needed_sq <= 0.0 {
        return [0.0; 3];
    }
    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - v_current;

    if let Some(v_hat) = normalize3(v) {
        scale3(v_hat, dv_mag)
    } else {
        [dv_mag, 0.0, 0.0]
    }
}

/// Compute the circular velocity at the current radius.
pub(crate) fn circular_velocity(ctx: &PlanningContext) -> f64 {
    let r = position(&ctx.state);
    (ctx.mu / norm3(r)).sqrt()
}
