/// Element-targeting optimization problem.
///
/// Finds minimum-Δv burn(s) to change the current orbit so that specified
/// orbital elements match their target values.
use std::f64::consts::PI;

use crate::dynamics::DynamicsModel;
use crate::errors::LeibnizResult;
use crate::integrators::IntegratorConfig;
use crate::maneuvers::sequence::propagate_with_maneuvers;
use crate::maneuvers::types::ImpulsiveBurnSpec;
use crate::math::{join_state, norm3, orbital_period, position, split_pos_vel, velocity};
use crate::objectives::seeds::seed_element_target;
use crate::objectives::types::{
    ElementTarget, OrbitalElement, PlanningContext, SolverStrategy, StepResult,
};
use crate::optimization::de::{DeOptions, solve_de};
use crate::optimization::mbh::MbhOptions;
use crate::optimization::types::{Bounds, OptimizationResult, SqpOptions};
use crate::optimization::{LocalSolver, MbhSolver, NlpProblem, SqpSolver};
use crate::propagation::EventOptions;
use crate::transfers::kepler::ic2par_ta;

const PROPAGATION_STEPS: usize = 100;
const INFEASIBLE_PENALTY: f64 = 1.0e10;

// ---------------------------------------------------------------------------
// Element helpers
// ---------------------------------------------------------------------------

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
        OrbitalElement::H => el[1] * (el[4] + el[3]).sin(),
        OrbitalElement::K => el[1] * (el[4] + el[3]).cos(),
        OrbitalElement::P => (el[2] / 2.0).tan() * el[3].sin(),
        OrbitalElement::Q => (el[2] / 2.0).tan() * el[3].cos(),
    }
}

/// Constraint residual for an angular element, wrapped to [-π, π].
fn angular_residual(current: f64, target: f64) -> f64 {
    let diff = current - target;
    let wrapped = (diff + PI).rem_euclid(2.0 * PI) - PI;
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

// ---------------------------------------------------------------------------
// Initial guess construction
// ---------------------------------------------------------------------------

/// Build the initial guess vector for the NLP.
fn build_initial_guess(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
) -> Vec<f64> {
    let n_vars = 4 * n_burns;
    let mut x0 = vec![0.0; n_vars];

    let has_inc = targets
        .iter()
        .any(|t| t.element == OrbitalElement::Inclination);
    let has_raan = targets.iter().any(|t| t.element == OrbitalElement::Raan);

    if has_inc && has_raan && n_burns >= 2 {
        // 2-burn plane change: inclination seed at t=0, RAAN correction at T/2
        let Some(inc_target) = targets
            .iter()
            .find(|t| t.element == OrbitalElement::Inclination)
        else {
            return x0;
        };
        let seed = seed_element_target(ctx, inc_target);
        x0[1] = seed[0];
        x0[2] = seed[1];
        x0[3] = seed[2];
        x0[4] = period * 0.5;
    } else if has_inc && has_raan {
        // Single-burn fallback: seed from inclination only
        let Some(inc_target) = targets
            .iter()
            .find(|t| t.element == OrbitalElement::Inclination)
        else {
            return x0;
        };
        let seed = seed_element_target(ctx, inc_target);
        x0[1] = seed[0];
        x0[2] = seed[1];
        x0[3] = seed[2];
    } else if !targets.is_empty() {
        let seed = seed_element_target(ctx, &targets[0]);
        x0[1] = seed[0];
        x0[2] = seed[1];
        x0[3] = seed[2];
    }

    // Space additional burns evenly
    for i in 1..n_burns {
        if x0[4 * i].abs() < 1e-10 {
            x0[4 * i] = period * i as f64 / n_burns as f64;
        }
    }

    x0
}

/// Build the box bounds for the NLP.
fn build_bounds(n_burns: usize, t_end: f64) -> Vec<Bounds> {
    let mut bounds = Vec::with_capacity(4 * n_burns);
    for _ in 0..n_burns {
        bounds.push(Bounds::new(0.0, t_end));
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
    }
    bounds
}

// ---------------------------------------------------------------------------
// NLP problem construction
// ---------------------------------------------------------------------------

/// Build the NLP problem (objective + equality constraints).
fn build_nlp<'a>(
    model: &'a dyn DynamicsModel,
    y0: &[f64],
    targets: &[ElementTarget],
    n_burns: usize,
    t_end: f64,
    mu: f64,
    integrator: IntegratorConfig,
    bounds: Vec<Bounds>,
) -> NlpProblem<'a> {
    let n_constraints = targets.len();
    let y0_obj = y0.to_vec();
    let y0_con = y0.to_vec();
    let targets_con = targets.to_vec();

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

    let constraints = move |x: &[f64]| -> Vec<f64> {
        let burns: Vec<ImpulsiveBurnSpec> = (0..n_burns)
            .map(|i| ImpulsiveBurnSpec::new(x[4 * i], [x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
            .collect();

        let traj = match propagate_with_maneuvers(
            model,
            &y0_con,
            &burns,
            [0.0, t_end],
            integrator,
            PROPAGATION_STEPS,
            None,
            EventOptions::default(),
        ) {
            Ok(t) => t,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };

        let fs = &traj.final_state;
        let (r_f, v_f) = split_pos_vel(fs);
        if !r_f.iter().chain(v_f.iter()).all(|x| x.is_finite()) {
            return vec![INFEASIBLE_PENALTY; n_constraints];
        }

        let el_f = ic2par_ta(r_f, v_f, mu);
        targets_con
            .iter()
            .map(|t| {
                let current = element_value(&el_f, t);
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
    };

    NlpProblem {
        n: 4 * n_burns,
        f: Box::new(objective),
        c_eq: Box::new(constraints),
        m_eq: n_constraints,
        c_ineq: Box::new(|_: &[f64]| vec![]),
        m_ineq: 0,
        bounds,
    }
}

// ---------------------------------------------------------------------------
// Solver dispatch
// ---------------------------------------------------------------------------

/// Shared SQP options for element targeting problems.
fn element_sqp_options() -> SqpOptions {
    SqpOptions {
        max_iterations: 200,
        // Larger step: variables span very different scales (burn times
        // ~16000 s vs delta-v ~40 km/s). Further scaled per-variable by
        // the bounds range in `scaled_step`.
        finite_diff_step: 1.0e-4,
        ..SqpOptions::default()
    }
}

/// Select the best result from multiple SQP runs (feasibility-first).
fn best_of_candidates(
    sqp: &SqpSolver,
    problem: &mut NlpProblem<'_>,
    candidates: &[&[f64]],
) -> OptimizationResult {
    let mut best = sqp.solve_local(problem, candidates[0]);
    let mut best_cv: f64 = best.constraints.iter().map(|c| c.abs()).sum();

    for candidate in &candidates[1..] {
        let res = sqp.solve_local(problem, candidate);
        let cv: f64 = res.constraints.iter().map(|c| c.abs()).sum();
        let is_better = if cv < 1e-4 && best_cv < 1e-4 {
            res.f < best.f
        } else {
            cv < best_cv
        };
        if is_better {
            best = res;
            best_cv = cv;
        }
    }
    best
}

/// Dispatch to the appropriate solver based on strategy.
fn dispatch_solver(
    strategy: SolverStrategy,
    problem: &mut NlpProblem<'_>,
    x0: &[f64],
    bounds: &[Bounds],
) -> OptimizationResult {
    let sqp_opts = element_sqp_options();

    match strategy {
        SolverStrategy::Global => {
            // DE explores with a penalized objective, then SQP refines the
            // top candidates plus the analytical seed.
            let penalty_weight = 1.0e4;
            let de_objective = {
                let f = &mut *problem.f;
                let c = &mut *problem.c_eq;
                move |x: &[f64]| -> f64 {
                    let fval = f(x);
                    let cvals = c(x);
                    let violation: f64 = cvals.iter().map(|ci| ci * ci).sum();
                    fval + penalty_weight * violation
                }
            };
            let de_result = solve_de(
                de_objective,
                bounds,
                &DeOptions {
                    generations: 500,
                    seed: 42,
                    ..DeOptions::default()
                },
            );
            let sqp = SqpSolver { options: sqp_opts };
            let x0_vec = x0.to_vec();
            let mut candidates: Vec<&[f64]> = de_result
                .population
                .iter()
                .take(3)
                .map(|v| v.as_slice())
                .collect();
            candidates.push(&x0_vec);
            best_of_candidates(&sqp, problem, &candidates)
        }

        SolverStrategy::Hybrid => {
            let sqp = SqpSolver { options: sqp_opts };
            let mbh = MbhSolver {
                options: MbhOptions {
                    stop: 5,
                    perturb: 0.05,
                    seed: 42,
                    ..MbhOptions::default()
                },
                inner: &sqp,
            };
            mbh.solve_local(problem, x0)
        }

        _ => {
            let sqp = SqpSolver { options: sqp_opts };
            sqp.solve_local(problem, x0)
        }
    }
}

// ---------------------------------------------------------------------------
// Result extraction
// ---------------------------------------------------------------------------

/// Convert optimizer result into burns and propagate final state.
fn extract_result(
    result: &OptimizationResult,
    model: &dyn DynamicsModel,
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    t_end: f64,
    integrator: IntegratorConfig,
) -> StepResult {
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

    let final_state = if !burns.is_empty() {
        propagate_with_maneuvers(
            model,
            &ctx.state,
            &burns,
            [0.0, t_end],
            integrator,
            PROPAGATION_STEPS,
            None,
            EventOptions::default(),
        )
        .map(|traj| {
            let fs = &traj.final_state;
            join_state(position(fs), velocity(fs))
        })
        .unwrap_or(ctx.state)
    } else {
        ctx.state
    };

    StepResult {
        label: format!("Element targeting ({} targets)", targets.len()),
        burns,
        delta_v: total_dv,
        final_state,
        final_epoch: ctx.epoch + t_end,
    }
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Build and solve an element-targeting NLP.
///
/// Decision variables: `[t_burn, dvx, dvy, dvz]` per burn.
/// Objective: minimize total Δv.
/// Equality constraints: target elements must match.
pub fn solve_element_targeting(
    model: &dyn DynamicsModel,
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    max_burns: usize,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_ta(r, v, ctx.mu);
    let period = orbital_period(el[0].abs(), ctx.mu);
    let t_end = period * (max_burns as f64 + 1.0);

    let x0 = build_initial_guess(ctx, targets, max_burns, period);
    let bounds = build_bounds(max_burns, t_end);
    let mut problem = build_nlp(
        model,
        &ctx.state,
        targets,
        max_burns,
        t_end,
        ctx.mu,
        integrator,
        bounds.clone(),
    );

    let result = dispatch_solver(strategy, &mut problem, &x0, &bounds);

    Ok(extract_result(
        &result, model, ctx, targets, max_burns, t_end, integrator,
    ))
}
