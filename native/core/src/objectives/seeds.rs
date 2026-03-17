/// Analytical initial guesses for objective-based optimization.
///
/// Good seeds dramatically improve convergence. These functions compute
/// approximate delta-V vectors using closed-form solutions, which the
/// optimizer then refines.
use crate::math::{cross3, norm3, normalize3, scale3};
use crate::objectives::types::{ElementTarget, OrbitalElement, PlanningContext};
use crate::transfers::kepler::ic2par_ta;

/// Seed for element targeting: compute an approximate delta-V to move a single
/// element toward its target value.
pub fn seed_element_target(ctx: &PlanningContext, target: &ElementTarget) -> [f64; 3] {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
    let el = ic2par_ta(r, v, ctx.mu);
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
            let a = el[0];
            let e_current = el[1];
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
            let di = target.value - el[2]; // radians
            let dv_mag = 2.0 * v_mag * (di / 2.0).sin().abs();
            let h = cross3(r, v);
            if let Some(h_hat) = normalize3(h) {
                // Normal to the orbit plane
                scale3(h_hat, if di > 0.0 { dv_mag } else { -dv_mag })
            } else {
                [0.0, 0.0, dv_mag]
            }
        }
        _ => {
            // For other elements, start with zero (let optimizer find it)
            [0.0; 3]
        }
    }
}

/// Seed for escape burn: compute tangential burn magnitude from vis-viva.
pub fn seed_escape(ctx: &PlanningContext, c3: f64) -> [f64; 3] {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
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
pub fn circular_velocity(ctx: &PlanningContext) -> f64 {
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    (ctx.mu / norm3(r)).sqrt()
}
