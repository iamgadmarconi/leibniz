/// Element-targeting optimization problem.
///
/// Finds minimum-Δv burn(s) to change the current orbit so that specified
/// orbital elements match their target values.
use std::f64::consts::{PI, TAU};

use crate::{
    errors::LeibnizResult,
    integrators::IntegratorConfig,
    maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
    numerics::math::{join_state, norm3, orbital_period, position, split_pos_vel, velocity},
    objectives::{
        planner::build_dynamics_model,
        seeds::{seed_element_target, seed_element_target_gve, seed_multi_element_gve},
        types::{ElementTarget, OrbitalElement, PlanningContext, SolverStrategy, StepResult},
    },
    optimization::{
        LocalSolver, MbhSolver, NlpProblem, SqpSolver,
        de::{DeOptions, solve_de},
        mbh::MbhOptions,
        types::{Bounds, OptimizationResult, SqpOptions},
    },
    propagation::{EventOptions, PropagationService, request::NativeEventConfig},
    transfers::kepler::ic2par_ta,
};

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
///
/// Returns (x0, optimal_burn_time) where optimal_burn_time is the GVE-derived
/// coast time to the best burn location (if available).
fn build_initial_guess(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
) -> (Vec<f64>, Option<f64>) {
    let n_vars = 4 * n_burns;
    let mut x0 = vec![0.0; n_vars];
    let mut optimal_burn_time = None;

    let (r_ig, v_ig) = split_pos_vel(&ctx.state);
    let el_ig = ic2par_ta(r_ig, v_ig, ctx.mu);
    let primary = targets.iter().max_by(|a, b| {
        let da = (element_value(&el_ig, a) - a.value).abs();
        let db = (element_value(&el_ig, b) - b.value).abs();
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });

    // Try GVE seed for burn timing
    let gve_result = seed_multi_element_gve(ctx, targets)
        .or_else(|| primary.and_then(|t| seed_element_target_gve(ctx, t)));

    if let Some(target) = primary {
        let seed = seed_element_target(ctx, target);
        let seed_mag = norm3(seed);
        let burn_time = gve_result.as_ref().map(|(_, t)| *t);
        optimal_burn_time = burn_time;

        if seed_mag > 1.0e-10 && seed_mag.is_finite() && n_burns >= 2 {
            let t0 = burn_time.unwrap_or(period * 0.25);
            let t1 = t0 + period * 0.5;
            x0[0] = t0.min(period * 2.0);
            x0[1] = seed[0] * 0.5;
            x0[2] = seed[1] * 0.5;
            x0[3] = seed[2] * 0.5;
            x0[4] = t1.min(period * 2.0);
            x0[5] = seed[0] * 0.5;
            x0[6] = seed[1] * 0.5;
            x0[7] = seed[2] * 0.5;
        } else if seed_mag > 1.0e-10 && seed_mag.is_finite() {
            x0[0] = burn_time.unwrap_or(0.0);
            x0[1] = seed[0];
            x0[2] = seed[1];
            x0[3] = seed[2];
        }
    }

    // Space additional burns evenly
    for i in 1..n_burns {
        if x0[4 * i].abs() < 1e-10 {
            x0[4 * i] = period * i as f64 / n_burns as f64;
        }
    }

    (x0, optimal_burn_time)
}

/// Build the box bounds for the NLP.
///
/// `burn_time_window`: optional (center, half_width) to narrow burn 0's epoch bounds.
fn build_bounds(n_burns: usize, t_end: f64, burn_time_window: Option<(f64, f64)>) -> Vec<Bounds> {
    let mut bounds = Vec::with_capacity(4 * n_burns);
    for i in 0..n_burns {
        if i == 0 {
            if let Some((center, half_width)) = burn_time_window {
                bounds.push(Bounds::new(
                    (center - half_width).max(0.0),
                    (center + half_width).min(t_end),
                ));
            } else {
                bounds.push(Bounds::new(0.0, t_end));
            }
        } else {
            bounds.push(Bounds::new(0.0, t_end));
        }
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
        bounds.push(Bounds::new(-20.0, 20.0));
    }
    bounds
}

// ---------------------------------------------------------------------------
// Multi-start candidate generation
// ---------------------------------------------------------------------------

/// Generate physically distinct initial guesses based on target element types.
fn generate_multistart_candidates(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
    _t_end: f64,
) -> Vec<Vec<f64>> {
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_ta(r, v, ctx.mu);
    let mut candidates = Vec::new();

    let primary = targets.iter().max_by(|a, b| {
        let da = (element_value(&el, a) - a.value).abs();
        let db = (element_value(&el, b) - b.value).abs();
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });

    match primary.map(|t| t.element) {
        Some(OrbitalElement::Inclination) | Some(OrbitalElement::Raan) => {
            // Ascending node seed (u=0 → ν = -ω mod 2π)
            let nu_asc = (-el[4]).rem_euclid(TAU);
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, nu_asc) {
                candidates.push(c);
            }
            // Descending node seed (u=π → ν = π-ω mod 2π)
            let nu_desc = (PI - el[4]).rem_euclid(TAU);
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, nu_desc) {
                candidates.push(c);
            }
        }
        Some(OrbitalElement::SemiMajorAxis)
        | Some(OrbitalElement::Eccentricity)
        | Some(OrbitalElement::ArgPeriapsis) => {
            // Periapsis seed (ν=0)
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, 0.0) {
                candidates.push(c);
            }
            // Apoapsis seed (ν=π)
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, PI) {
                candidates.push(c);
            }
        }
        _ => {}
    }

    // For large RAAN or inclination changes, add bi-elliptic 3-burn candidate
    if let Some(primary_target) = primary {
        let current_val = element_value(&el, primary_target);
        let delta = if is_angular(&primary_target.element) {
            angular_residual(current_val, primary_target.value).abs()
        } else {
            (current_val - primary_target.value).abs()
        };
        let is_large_angular = matches!(
            primary_target.element,
            OrbitalElement::Raan | OrbitalElement::Inclination
        ) && delta > PI / 3.0;

        if is_large_angular
            && n_burns >= 3
            && let Some(c) = make_bielliptic_candidate(&el, ctx, targets, n_burns, period)
        {
            candidates.push(c);
        }
    }

    candidates
}

/// Build a candidate initial guess with the first burn at a specific true anomaly.
fn make_candidate_at_nu(
    el: &[f64; 6],
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
    target_nu: f64,
) -> Option<Vec<f64>> {
    let coast = crate::gve::coast_time_to_nu(el[0], el[1], el[5], target_nu, ctx.mu);
    let burn_state = [el[0], el[1], el[2], el[3], el[4], target_nu];
    let b = crate::gve::kernel::gve_matrix(&burn_state, ctx.mu, crate::gve::ElementSet::COE)?;

    let mut dv_rtn = [0.0; 3];
    for target in targets {
        let (idx, current) = match target.element {
            OrbitalElement::SemiMajorAxis => (0, el[0]),
            OrbitalElement::Eccentricity => (1, el[1]),
            OrbitalElement::Inclination => (2, el[2]),
            OrbitalElement::Raan => (3, el[3]),
            OrbitalElement::ArgPeriapsis => (4, el[4]),
            _ => continue,
        };
        let delta = if is_angular(&target.element) {
            -angular_residual(current, target.value)
        } else {
            target.value - current
        };
        let row = b[idx];
        let rnorm_sq = row[0] * row[0] + row[1] * row[1] + row[2] * row[2];
        if rnorm_sq > 1e-30 {
            let scale = delta / rnorm_sq;
            dv_rtn[0] += row[0] * scale;
            dv_rtn[1] += row[1] * scale;
            dv_rtn[2] += row[2] * scale;
        }
    }

    let dv_inertial = crate::gve::rtn_to_inertial(&burn_state, dv_rtn, ctx.mu);
    let dv_mag = norm3(dv_inertial);
    if dv_mag < 1e-12 || !dv_mag.is_finite() {
        return None;
    }

    let mut x0 = vec![0.0; 4 * n_burns];
    if n_burns >= 2 {
        x0[0] = coast;
        x0[1] = dv_inertial[0] * 0.5;
        x0[2] = dv_inertial[1] * 0.5;
        x0[3] = dv_inertial[2] * 0.5;
        x0[4] = coast + period * 0.5;
        x0[5] = dv_inertial[0] * 0.5;
        x0[6] = dv_inertial[1] * 0.5;
        x0[7] = dv_inertial[2] * 0.5;
        for i in 2..n_burns {
            x0[4 * i] = period * i as f64 / n_burns as f64;
        }
    } else {
        x0[0] = coast;
        x0[1] = dv_inertial[0];
        x0[2] = dv_inertial[1];
        x0[3] = dv_inertial[2];
    }

    // Guard: reject candidates with NaN/Inf (GVE singularities for e≈0)
    if x0.iter().any(|v| !v.is_finite()) {
        return None;
    }

    Some(x0)
}

/// Build a 3-burn bi-elliptic candidate for large plane changes.
fn make_bielliptic_candidate(
    el: &[f64; 6],
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
) -> Option<Vec<f64>> {
    let a = el[0];
    let v_circ = (ctx.mu / a).sqrt();

    // Raise apoapsis to 3x current SMA
    let r_high = 3.0 * a;
    let a_transfer = (a + r_high) / 2.0;
    let v_at_peri = (ctx.mu * (2.0 / a - 1.0 / a_transfer)).sqrt();
    let dv1_mag = v_at_peri - v_circ;

    let t_transfer_half = PI * (a_transfer.powi(3) / ctx.mu).sqrt();
    let v_at_apo = (ctx.mu * (2.0 / r_high - 1.0 / a_transfer)).sqrt();

    let plane_angle: f64 = targets
        .iter()
        .filter_map(|t| match t.element {
            OrbitalElement::Inclination => Some((t.value - el[2]).abs()),
            OrbitalElement::Raan => {
                let d = angular_residual(el[3], t.value).abs();
                Some(d * el[2].sin())
            }
            _ => None,
        })
        .sum::<f64>()
        .min(PI);

    let dv2_mag = 2.0 * v_at_apo * (plane_angle / 2.0).sin();
    let dv3_mag = dv1_mag.abs();

    let (_r, v) = split_pos_vel(&ctx.state);
    let v_hat = crate::numerics::math::normalize3(v)?;
    let h = crate::numerics::math::cross3(position(&ctx.state), v);
    let n_hat = crate::numerics::math::normalize3(h)?;

    let mut x0 = vec![0.0; 4 * n_burns];
    // Burn 1: tangential raise
    x0[0] = 0.0;
    x0[1] = v_hat[0] * dv1_mag;
    x0[2] = v_hat[1] * dv1_mag;
    x0[3] = v_hat[2] * dv1_mag;
    // Burn 2: plane change at raised apoapsis
    x0[4] = t_transfer_half;
    x0[5] = n_hat[0] * dv2_mag;
    x0[6] = n_hat[1] * dv2_mag;
    x0[7] = n_hat[2] * dv2_mag;
    // Burn 3: lower back
    x0[8] = 2.0 * t_transfer_half;
    x0[9] = -v_hat[0] * dv3_mag;
    x0[10] = -v_hat[1] * dv3_mag;
    x0[11] = -v_hat[2] * dv3_mag;
    for i in 3..n_burns {
        x0[4 * i] = period * i as f64 / n_burns as f64;
    }

    if x0.iter().any(|v| !v.is_finite()) {
        return None;
    }

    Some(x0)
}

// ---------------------------------------------------------------------------
// NLP problem construction
// ---------------------------------------------------------------------------

/// Build the NLP problem (objective + equality constraints).
fn build_nlp(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    t_end: f64,
    integrator: IntegratorConfig,
    bounds: Vec<Bounds>,
) -> NlpProblem<'static> {
    let n_constraints = targets.len();
    let ctx_con = ctx.clone();
    let targets_con = targets.to_vec();

    let objective = move |x: &[f64]| -> f64 {
        if x.iter().any(|v| !v.is_finite()) {
            return INFEASIBLE_PENALTY;
        }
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
        if x.iter().any(|v| !v.is_finite()) {
            return vec![INFEASIBLE_PENALTY; n_constraints];
        }
        let burns: Vec<ImpulsiveBurnSpec> = (0..n_burns)
            .map(|i| ImpulsiveBurnSpec::new(x[4 * i], [x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
            .collect();

        let model = match build_dynamics_model(&ctx_con) {
            Ok(model) => model,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
        let plan =
            match ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect()) {
                Ok(validated) => validated.into_inner(),
                Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
            };
        let response = match PropagationService::prepare_custom_model(
            model,
            ctx_con.state.to_vec(),
            crate::maneuvers::segment::linspace(0.0, t_end, PROPAGATION_STEPS),
            integrator,
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            crate::propagation::DiagnosticsOptions::default(),
            plan,
        )
        .and_then(PropagationService::run)
        {
            Ok(response) => response,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };

        let fs = match response
            .trajectory
            .state_at_index(response.trajectory.n_points().saturating_sub(1))
        {
            Ok(state) => state,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
        let (r_f, v_f) = split_pos_vel(fs);
        if !r_f.iter().chain(v_f.iter()).all(|x| x.is_finite()) {
            return vec![INFEASIBLE_PENALTY; n_constraints];
        }

        let el_f = ic2par_ta(r_f, v_f, ctx_con.mu);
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
        .filter(|b| {
            b.magnitude() > 1.0e-10
                && b.epoch().is_some_and(|e| e.is_finite())
                && b.delta_v.iter().all(|v| v.is_finite())
        })
        .collect();

    let total_dv: f64 = burns.iter().map(|b| b.magnitude()).sum();

    let final_state = if !burns.is_empty() {
        let model = build_dynamics_model(ctx);
        model
            .and_then(|model| {
                let plan = ManeuverPlan::new(
                    burns
                        .clone()
                        .into_iter()
                        .map(ManeuverCommand::Impulsive)
                        .collect(),
                )?
                .into_inner();
                PropagationService::prepare_custom_model(
                    model,
                    ctx.state.to_vec(),
                    crate::maneuvers::segment::linspace(0.0, t_end, PROPAGATION_STEPS),
                    integrator,
                    NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                    crate::propagation::DiagnosticsOptions::default(),
                    plan,
                )
                .and_then(PropagationService::run)
            })
            .and_then(|response| {
                let fs = response
                    .trajectory
                    .state_at_index(response.trajectory.n_points().saturating_sub(1))?;
                Ok(join_state(position(fs), velocity(fs)))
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
        metadata: None,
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

    let (x0, optimal_burn_time) = build_initial_guess(ctx, targets, max_burns, period);
    let burn_window = optimal_burn_time.map(|t| (t, period * 0.15));
    let bounds = build_bounds(max_burns, t_end, burn_window);
    let mut problem = build_nlp(ctx, targets, max_burns, t_end, integrator, bounds.clone());

    // Generate multi-start candidates from GVE analysis
    let multistart = generate_multistart_candidates(ctx, targets, max_burns, period, t_end);

    let result = match strategy {
        SolverStrategy::Local | SolverStrategy::Auto => {
            let sqp = SqpSolver {
                options: element_sqp_options(),
            };
            let mut all: Vec<&[f64]> = multistart.iter().map(|c| c.as_slice()).collect();
            all.push(&x0);
            if all.len() > 1 {
                best_of_candidates(&sqp, &mut problem, &all)
            } else {
                sqp.solve_local(&mut problem, &x0)
            }
        }
        SolverStrategy::Global => {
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
                &bounds,
                &DeOptions {
                    generations: 500,
                    seed: 42,
                    ..DeOptions::default()
                },
            );
            let sqp = SqpSolver {
                options: element_sqp_options(),
            };
            let x0_vec = x0.to_vec();
            let mut candidates: Vec<&[f64]> = de_result
                .population
                .iter()
                .take(3)
                .map(|v| v.as_slice())
                .collect();
            candidates.push(&x0_vec);
            for c in &multistart {
                candidates.push(c.as_slice());
            }
            best_of_candidates(&sqp, &mut problem, &candidates)
        }
        SolverStrategy::Hybrid => {
            let sqp = SqpSolver {
                options: element_sqp_options(),
            };
            let mbh = MbhSolver {
                options: MbhOptions {
                    stop: 5,
                    perturb: 0.05,
                    seed: 42,
                    ..MbhOptions::default()
                },
                inner: &sqp,
            };
            mbh.solve_local(&mut problem, &x0)
        }
        _ => {
            let sqp = SqpSolver {
                options: element_sqp_options(),
            };
            sqp.solve_local(&mut problem, &x0)
        }
    };

    Ok(extract_result(
        &result, ctx, targets, max_burns, t_end, integrator,
    ))
}

// ---------------------------------------------------------------------------
// Primer-in-the-loop NLP re-solve
// ---------------------------------------------------------------------------

/// Iteratively re-solve element targeting with primer-guided burn count changes.
///
/// Starting from an initial solution, analyzes primer vectors to detect Lawden
/// violations, then adjusts the burn count (add/remove) and re-solves the NLP.
/// Accepts only improvements; aborts if delta-v exceeds 2x initial.
pub fn solve_element_targeting_with_primer_loop(
    ctx: &PlanningContext,
    targets: &[ElementTarget],
    initial_result: &StepResult,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
    max_primer_iterations: usize,
) -> LeibnizResult<StepResult> {
    use crate::maneuvers::primer::{
        PrimerAnalysisSpec, analyze_primer, violations_to_burn_mutations,
    };

    let mut best = initial_result.clone();
    let initial_dv = initial_result.delta_v;

    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_ta(r, v, ctx.mu);
    let period = orbital_period(el[0].abs(), ctx.mu);

    let analysis_spec = PrimerAnalysisSpec {
        mu: Some(ctx.mu),
        steps_per_arc: 200,
        integrator,
        unit_tol: 1e-4,
        fd_step: 1.0,
    };

    for _iter in 0..max_primer_iterations {
        if best.burns.len() < 2 {
            break;
        }

        // Determine time span
        let first_epoch = best
            .burns
            .first()
            .and_then(|b| b.epoch())
            .unwrap_or(ctx.epoch);
        let last_epoch = best
            .burns
            .last()
            .and_then(|b| b.epoch())
            .unwrap_or(ctx.epoch);
        let t_end_prop = last_epoch + (last_epoch - first_epoch).max(1.0) * 0.01 + 1.0;
        let t_span = [ctx.epoch, t_end_prop];

        // Propagate and analyze
        let propagation_model = build_dynamics_model(ctx)?;
        let plan = ManeuverPlan::new(
            best.burns
                .clone()
                .into_iter()
                .map(ManeuverCommand::Impulsive)
                .collect(),
        )?
        .into_inner();
        let trajectory = PropagationService::propagate_maneuver_plan_with_custom_model(
            propagation_model,
            ctx.state.to_vec(),
            plan,
            t_span,
            integrator,
            200,
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )?;

        let analysis_model = build_dynamics_model(ctx)?;
        let analysis = analyze_primer(analysis_model.as_ref(), &trajectory, &analysis_spec)?;

        if analysis.is_optimal {
            return Ok(best);
        }

        // Extract structured mutations
        let mutations = violations_to_burn_mutations(&analysis);

        // Compute new burn count
        let added = mutations.additions.len();
        let removed = mutations.removals.len();
        let n_burns = (best.burns.len() + added).saturating_sub(removed).max(1);

        // Build warm-start from current solution + mutations
        let t_end = period * (n_burns as f64 + 1.0);
        let mut warm_x0 = Vec::with_capacity(4 * n_burns);

        for (i, burn) in best.burns.iter().enumerate() {
            if mutations.removals.contains(&i) {
                continue;
            }
            let mut t = burn.epoch().unwrap_or(ctx.epoch) - ctx.epoch;

            // Apply time shifts
            for &(shift_idx, shift) in &mutations.time_shifts {
                if shift_idx == i {
                    t = (t + shift).max(0.0);
                }
            }

            warm_x0.push(t);
            warm_x0.push(burn.delta_v[0]);
            warm_x0.push(burn.delta_v[1]);
            warm_x0.push(burn.delta_v[2]);
        }

        // Add new burns from primer violations
        for &(time, direction) in &mutations.additions {
            let t = (time - ctx.epoch).max(0.0);
            let dv_mag = 0.01;
            warm_x0.push(t);
            warm_x0.push(direction[0] * dv_mag);
            warm_x0.push(direction[1] * dv_mag);
            warm_x0.push(direction[2] * dv_mag);
        }

        warm_x0.resize(4 * n_burns, 0.0);

        // Space unset burns evenly
        for i in 0..n_burns {
            let base = 4 * i;
            if warm_x0[base].abs() < 1e-10
                && warm_x0[base + 1].abs() < 1e-10
                && warm_x0[base + 2].abs() < 1e-10
                && warm_x0[base + 3].abs() < 1e-10
            {
                warm_x0[base] = period * (i as f64 + 1.0) / (n_burns as f64 + 1.0);
            }
        }

        // Build and solve new NLP
        let bounds = build_bounds(n_burns, t_end, None);
        let mut problem = build_nlp(ctx, targets, n_burns, t_end, integrator, bounds.clone());

        let result = dispatch_solver(strategy, &mut problem, &warm_x0, &bounds);
        let step = extract_result(&result, ctx, targets, n_burns, t_end, integrator);

        // Guard: abort if dv > 2x initial
        if step.delta_v > 2.0 * initial_dv {
            break;
        }

        // Accept if improved
        if step.delta_v < best.delta_v - 1e-10 {
            best = step;
        } else {
            break;
        }
    }

    Ok(best)
}
