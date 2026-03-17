/// Element-targeting optimization problem.
///
/// Finds minimum-Δv burn(s) to change the current orbit so that specified
/// orbital elements match their target values.
use std::f64::consts::PI;

use crate::dynamics::DynamicsModel;
use crate::errors::LeibnizResult;
use crate::integrators::IntegratorConfig;
use crate::maneuvers::types::ImpulsiveBurnSpec;
use crate::math::norm3;
use crate::objectives::seeds::seed_element_target;
use crate::objectives::types::{ElementTarget, OrbitalElement, PlanningContext, StepResult};
use crate::optimization::types::{Bounds, SqpOptions};
use crate::optimization::{LocalSolver, NlpProblem, SqpSolver};
use crate::propagation::EventOptions;
use crate::transfers::kepler::ic2par_ta;

use crate::maneuvers::sequence::propagate_with_maneuvers;

const PROPAGATION_STEPS: usize = 100;
const INFEASIBLE_PENALTY: f64 = 1.0e10;

/// Extract the value of an orbital element from a Keplerian element array
/// [a, e, i, Ω, ω, ν] (angles in radians).
fn element_value(el: &[f64; 6], target: &ElementTarget) -> f64 {
    match target.element {
        OrbitalElement::SemiMajorAxis => el[0],
        OrbitalElement::Eccentricity => el[1],
        OrbitalElement::Inclination => el[2],
        OrbitalElement::Raan => el[3],
        OrbitalElement::ArgPeriapsis => el[4],
        OrbitalElement::TrueAnomaly => el[5],
        OrbitalElement::SemiLatusRectum => el[0] * (1.0 - el[1] * el[1]),
        // Equinoctial elements
        OrbitalElement::H => el[1] * (el[4] + el[3]).sin(),
        OrbitalElement::K => el[1] * (el[4] + el[3]).cos(),
        OrbitalElement::P => (el[2] / 2.0).tan() * el[3].sin(),
        OrbitalElement::Q => (el[2] / 2.0).tan() * el[3].cos(),
    }
}

/// Compute the constraint residual for an angular element, handling wrap-around.
fn angular_residual(current: f64, target: f64) -> f64 {
    let diff = current - target;
    // Wrap to [-π, π]
    let wrapped = (diff + PI) % (2.0 * PI) - PI;
    if wrapped.is_nan() { diff } else { wrapped }
}

fn is_angular(element: &OrbitalElement) -> bool {
    matches!(
        element,
        OrbitalElement::Inclination
            | OrbitalElement::Raan
            | OrbitalElement::ArgPeriapsis
            | OrbitalElement::TrueAnomaly
    )
}

/// Build and solve an element-targeting NLP.
///
/// Decision variables: `[t_burn, dvx, dvy, dvz]` per burn.
/// The delta-v components are in the **inertial frame** — they are passed
/// directly to `ImpulsiveBurnSpec::new()` which defaults to `BurnFrame::Inertial`,
/// and `propagate_with_maneuvers` applies them without frame conversion.
///
/// Objective: minimize total Δv.
/// Equality constraints: target elements must match.
pub fn solve_element_targeting(
    model: &dyn DynamicsModel,
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    max_burns: usize,
    integrator: IntegratorConfig,
) -> LeibnizResult<StepResult> {
    let n_burns = max_burns;
    let n_vars = 4 * n_burns; // [t, dvx, dvy, dvz] per burn
    let n_constraints = targets.len();

    // Propagation window: at least 1 orbit
    let r = [ctx.state[0], ctx.state[1], ctx.state[2]];
    let v = [ctx.state[3], ctx.state[4], ctx.state[5]];
    let el = ic2par_ta(r, v, ctx.mu);
    let period = 2.0 * PI * (el[0].abs().powi(3) / ctx.mu).sqrt();
    let t_end = period * (n_burns as f64 + 1.0);

    // Initial guess: burn at t=0 with analytical seed
    let mut x0 = vec![0.0; n_vars];
    if !targets.is_empty() {
        let seed = seed_element_target(ctx, &targets[0]);
        x0[1] = seed[0];
        x0[2] = seed[1];
        x0[3] = seed[2];
    }
    // Space additional burns evenly
    for i in 1..n_burns {
        x0[4 * i] = period * i as f64 / n_burns as f64;
    }

    // Bounds
    let mut bounds = Vec::with_capacity(n_vars);
    for _ in 0..n_burns {
        bounds.push(Bounds::new(0.0, t_end));
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
    }

    // Owned copies for closures
    let y0 = ctx.state.to_vec();
    let mu = ctx.mu;
    let targets_owned = targets.to_vec();

    // Objective: total Δv (with NaN guard)
    let objective = move |x: &[f64]| -> f64 {
        let val: f64 = (0..n_burns)
            .map(|i| norm3([x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
            .sum();
        if val.is_finite() {
            val
        } else {
            INFEASIBLE_PENALTY
        }
    };

    // Equality constraints: element residuals
    let y0_c = y0.clone();
    let targets_c = targets_owned.clone();
    let constraints = move |x: &[f64]| -> Vec<f64> {
        let burns: Vec<ImpulsiveBurnSpec> = (0..n_burns)
            .map(|i| ImpulsiveBurnSpec::new(x[4 * i], [x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
            .collect();

        match propagate_with_maneuvers(
            model,
            &y0_c,
            &burns,
            [0.0, t_end],
            integrator,
            PROPAGATION_STEPS,
            None,
            EventOptions::default(),
        ) {
            Ok(traj) => {
                let fs = &traj.final_state;
                let r_f = [fs[0], fs[1], fs[2]];
                let v_f = [fs[3], fs[4], fs[5]];

                // Guard: if propagation produced NaN, treat as infeasible
                if !r_f.iter().chain(v_f.iter()).all(|x| x.is_finite()) {
                    return vec![INFEASIBLE_PENALTY; n_constraints];
                }

                let el_f = ic2par_ta(r_f, v_f, mu);

                targets_c
                    .iter()
                    .map(|t| {
                        let current = element_value(&el_f, t);
                        // Guard: if element extraction produced NaN, treat as infeasible
                        if !current.is_finite() {
                            return INFEASIBLE_PENALTY;
                        }
                        if is_angular(&t.element) {
                            angular_residual(current, t.value)
                        } else {
                            current - t.value
                        }
                    })
                    .collect()
            }
            Err(_) => vec![INFEASIBLE_PENALTY; n_constraints],
        }
    };

    let mut problem = NlpProblem {
        n: n_vars,
        f: Box::new(objective),
        c_eq: Box::new(constraints),
        m_eq: n_constraints,
        c_ineq: Box::new(|_: &[f64]| vec![]),
        m_ineq: 0,
        bounds,
    };

    let solver = SqpSolver {
        options: SqpOptions {
            max_iterations: 200,
            finite_diff_step: 1.0e-6,
            ..SqpOptions::default()
        },
    };

    let result = solver.solve_local(&mut problem, &x0);

    // NLP burn epochs are relative to [0, t_end]. Offset by ctx.epoch
    // so they sit on the global simulation timeline.
    let burns: Vec<ImpulsiveBurnSpec> = (0..n_burns)
        .map(|i| {
            ImpulsiveBurnSpec::new(
                ctx.epoch + result.x[4 * i],
                [
                    result.x[4 * i + 1],
                    result.x[4 * i + 2],
                    result.x[4 * i + 3],
                ],
            )
        })
        .filter(|b| b.magnitude() > 1.0e-10)
        .collect();

    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    // Propagate to get final state
    let final_state = if !burns.is_empty() {
        match propagate_with_maneuvers(
            model,
            &ctx.state,
            &burns,
            [0.0, t_end],
            integrator,
            PROPAGATION_STEPS,
            None,
            EventOptions::default(),
        ) {
            Ok(traj) => {
                let fs = &traj.final_state;
                [fs[0], fs[1], fs[2], fs[3], fs[4], fs[5]]
            }
            Err(_) => ctx.state,
        }
    } else {
        ctx.state
    };

    Ok(StepResult {
        label: format!("Element targeting ({} targets)", targets.len()),
        burns,
        delta_v: total_dv,
        final_state,
        final_epoch: ctx.epoch + t_end,
    })
}
