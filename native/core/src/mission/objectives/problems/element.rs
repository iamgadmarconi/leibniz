/// Element-targeting optimization problem.
///
/// Finds minimum-Δv burn(s) to change the current orbit so that specified
/// orbital elements match their target values.
use std::f64::consts::{PI, TAU};

use crate::{
    dynamics::{
        integrators::IntegratorConfig,
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        transfers::kepler::ic2par_ta,
    },
    math::{
        numerics::math::{elliptic_orbital_period, join_state, norm3, position, split_pos_vel},
        optimization::{
            MbhSolver, NlpProblem, NlpSolver, SqpSolver,
            de::{DeOptions, solve_de},
            mbh::MbhOptions,
            types::{Bounds, OptimizationResult, SqpOptions, TerminationReason},
        },
    },
    mission::objectives::{
        planner::{build_dynamics_model, propagate_planning_plan},
        seeds::{seed_element_target, seed_element_target_gve, seed_multi_element_gve},
        types::{
            ELEMENT_DE_POPULATION_PER_DECISION, ELEMENT_GLOBAL_FINALISTS,
            ELEMENT_GLOBAL_GENERATIONS, ELEMENT_HYBRID_MAX_HOPS, ELEMENT_LOCAL_ITERATIONS,
            ELEMENT_MAX_GEOMETRY_WARM_STARTS, ElementTarget, ObjectiveTreeBudget, OrbitalElement,
            PreparedPlanningContext, SolverStrategy, StepResult,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

const PROPAGATION_STEPS: usize = 100;
const INFEASIBLE_PENALTY: f64 = 1.0e10;

fn validate_element_targeting_work(
    n_burns: usize,
    target_count: usize,
    strategy: SolverStrategy,
) -> LeibnizResult<usize> {
    ObjectiveTreeBudget::element_solver_work(n_burns, target_count, strategy)
        .map(|(decision_count, _)| decision_count)
}

fn element_targeting_period(elements: &[f64; 6], mu: f64) -> LeibnizResult<f64> {
    if elements.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "element targeting requires finite elliptic initial osculating elements",
        ));
    }
    elliptic_orbital_period(elements[0], elements[1], mu).map_err(|error| {
        LeibnizError::validation(format!(
            "element targeting requires a finite elliptic initial orbit: {error}"
        ))
    })
}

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
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    decision_count: usize,
    period: f64,
) -> LeibnizResult<(Vec<f64>, Option<f64>)> {
    let mut x0 = vec![0.0; decision_count];
    let mut optimal_burn_time = None;

    let (r_ig, v_ig) = split_pos_vel(&ctx.state);
    let el_ig = ic2par_ta(r_ig, v_ig, ctx.mu())?;
    let primary = targets.iter().max_by(|a, b| {
        let da = (element_value(&el_ig, a) - a.value).abs();
        let db = (element_value(&el_ig, b) - b.value).abs();
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });

    // Try GVE seed for burn timing
    let gve_result = match seed_multi_element_gve(ctx, targets)? {
        Some(seed) => Some(seed),
        None => match primary {
            Some(target) => seed_element_target_gve(ctx, target)?,
            None => None,
        },
    };

    if let Some(target) = primary {
        let burn_time = gve_result.as_ref().map(|(_, t)| *t);
        optimal_burn_time = burn_time;
        if let Some(seed) = seed_element_target(ctx, target)? {
            let seed_mag = norm3(seed);
            if !seed_mag.is_finite() {
                return Err(LeibnizError::validation(
                    "element initial guess produced non-finite delta-v",
                ));
            }
            if seed_mag > 1.0e-10 && n_burns >= 2 {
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
            } else if seed_mag > 1.0e-10 {
                x0[0] = burn_time.unwrap_or(0.0);
                x0[1] = seed[0];
                x0[2] = seed[1];
                x0[3] = seed[2];
            }
        }
    }

    // Space additional burns evenly
    for i in 1..n_burns {
        if x0[4 * i].abs() < 1e-10 {
            x0[4 * i] = period * i as f64 / n_burns as f64;
        }
    }

    Ok((x0, optimal_burn_time))
}

/// Build the box bounds for the NLP.
///
/// `burn_time_window`: optional (center, half_width) to narrow burn 0's epoch bounds.
fn build_bounds(
    n_burns: usize,
    decision_count: usize,
    t_end: f64,
    burn_time_window: Option<(f64, f64)>,
) -> Vec<Bounds> {
    let mut bounds = Vec::with_capacity(decision_count);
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
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
    _t_end: f64,
) -> LeibnizResult<Vec<Vec<f64>>> {
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_ta(r, v, ctx.mu())?;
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
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, nu_asc)? {
                candidates.push(c);
            }
            // Descending node seed (u=π → ν = π-ω mod 2π)
            let nu_desc = (PI - el[4]).rem_euclid(TAU);
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, nu_desc)? {
                candidates.push(c);
            }
        }
        Some(OrbitalElement::SemiMajorAxis)
        | Some(OrbitalElement::Eccentricity)
        | Some(OrbitalElement::ArgPeriapsis) => {
            // Periapsis seed (ν=0)
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, 0.0)? {
                candidates.push(c);
            }
            // Apoapsis seed (ν=π)
            if let Some(c) = make_candidate_at_nu(&el, ctx, targets, n_burns, period, PI)? {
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
            && let Some(c) = make_bielliptic_candidate(&el, ctx, targets, n_burns, period)?
        {
            candidates.push(c);
        }
    }

    if candidates.len() > ELEMENT_MAX_GEOMETRY_WARM_STARTS {
        return Err(LeibnizError::validation(format!(
            "element targeting generated {} warm starts, exceeding the budgeted maximum {ELEMENT_MAX_GEOMETRY_WARM_STARTS}",
            candidates.len()
        )));
    }
    Ok(candidates)
}

/// Build a candidate initial guess with the first burn at a specific true anomaly.
fn make_candidate_at_nu(
    el: &[f64; 6],
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
    target_nu: f64,
) -> LeibnizResult<Option<Vec<f64>>> {
    let coast = crate::dynamics::gve::coast_time_to_nu(el[0], el[1], el[5], target_nu, ctx.mu())?;
    let burn_state = [el[0], el[1], el[2], el[3], el[4], target_nu];
    let b = crate::dynamics::gve::kernel::gve_matrix(
        &burn_state,
        ctx.mu(),
        crate::dynamics::gve::ElementSet::COE,
    )
    .ok_or_else(|| LeibnizError::validation("GVE matrix is undefined for seed orbit"))?;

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

    let dv_inertial = crate::dynamics::gve::rtn_to_inertial(&burn_state, dv_rtn, ctx.mu())?;
    let dv_mag = norm3(dv_inertial);
    if dv_mag < 1e-12 || !dv_mag.is_finite() {
        if !dv_mag.is_finite() {
            return Err(LeibnizError::validation(
                "GVE candidate produced non-finite delta-v",
            ));
        }
        return Ok(None);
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
        return Err(LeibnizError::validation(
            "GVE candidate contains non-finite decision variables",
        ));
    }

    Ok(Some(x0))
}

/// Build a 3-burn bi-elliptic candidate for large plane changes.
fn make_bielliptic_candidate(
    el: &[f64; 6],
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    period: f64,
) -> LeibnizResult<Option<Vec<f64>>> {
    let a = el[0];
    let v_circ = (ctx.mu() / a).sqrt();

    // Raise apoapsis to 3x current SMA
    let r_high = 3.0 * a;
    let a_transfer = (a + r_high) / 2.0;
    let v_at_peri = (ctx.mu() * (2.0 / a - 1.0 / a_transfer)).sqrt();
    let dv1_mag = v_at_peri - v_circ;

    let t_transfer_half = PI * (a_transfer.powi(3) / ctx.mu()).sqrt();
    let v_at_apo = (ctx.mu() * (2.0 / r_high - 1.0 / a_transfer)).sqrt();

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
    let v_hat = crate::math::numerics::math::normalize3(v).ok_or_else(|| {
        LeibnizError::validation("bi-elliptic seed requires finite non-zero velocity")
    })?;
    let h = crate::math::numerics::math::cross3(position(&ctx.state), v);
    let n_hat = crate::math::numerics::math::normalize3(h).ok_or_else(|| {
        LeibnizError::validation("bi-elliptic seed requires finite non-zero angular momentum")
    })?;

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
        return Err(LeibnizError::validation(
            "bi-elliptic seed contains non-finite decision variables",
        ));
    }

    Ok(Some(x0))
}

// ---------------------------------------------------------------------------
// NLP problem construction
// ---------------------------------------------------------------------------

/// Build the NLP problem (objective + equality constraints).
fn build_nlp(
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    decision_count: usize,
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
        let burns: Vec<_> = (0..n_burns)
            .map(|i| {
                ImpulsiveBurnSpec::new(
                    ctx_con.epoch + x[4 * i],
                    [x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]],
                )
            })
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
        let propagation = match propagate_planning_plan(
            model.as_ref(),
            &ctx_con.state,
            &plan,
            [ctx_con.epoch, ctx_con.epoch + t_end],
            integrator,
            PROPAGATION_STEPS,
            &ctx_con,
        ) {
            Ok(propagation) => propagation,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
        let response = propagation.response();

        let final_state = match response.trajectory.final_state() {
            Ok(state) => state,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
        let (r_f, v_f) = match final_state.translational_components() {
            Ok(components) => components,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
        if !r_f.iter().chain(v_f.iter()).all(|x| x.is_finite()) {
            return vec![INFEASIBLE_PENALTY; n_constraints];
        }

        let el_f = match ic2par_ta(r_f, v_f, ctx_con.mu()) {
            Ok(elements) => elements,
            Err(_) => return vec![INFEASIBLE_PENALTY; n_constraints],
        };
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
        n: decision_count,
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
        max_iterations: ELEMENT_LOCAL_ITERATIONS,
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
) -> LeibnizResult<OptimizationResult> {
    let mut best = sqp.solve_local(problem, candidates[0])?;
    let mut best_cv: f64 = best.constraints.iter().map(|c| c.abs()).sum();

    for candidate in &candidates[1..] {
        let res = sqp.solve_local(problem, candidate)?;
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
    Ok(best)
}

/// Dispatch to the appropriate solver based on strategy.
///
/// `extra_candidates` are appended (after the analytical seed `x0`) to the SQP
/// refinement candidate list used by the `Global` strategy; they are ignored by
/// the other strategies. Callers with no additional warm starts pass `&[]`.
fn dispatch_solver(
    strategy: SolverStrategy,
    problem: &mut NlpProblem<'_>,
    x0: &[f64],
    bounds: &[Bounds],
    extra_candidates: &[&[f64]],
) -> LeibnizResult<OptimizationResult> {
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
                    generations: ELEMENT_GLOBAL_GENERATIONS,
                    population_size: bounds
                        .len()
                        .saturating_mul(ELEMENT_DE_POPULATION_PER_DECISION),
                    seed: 42,
                    ..DeOptions::default()
                },
            )?;
            let sqp = SqpSolver { options: sqp_opts };
            let x0_vec = x0.to_vec();
            let mut candidates: Vec<&[f64]> = de_result
                .population
                .iter()
                .take(ELEMENT_GLOBAL_FINALISTS)
                .map(|v| v.as_slice())
                .collect();
            candidates.push(&x0_vec);
            candidates.extend_from_slice(extra_candidates);
            best_of_candidates(&sqp, problem, &candidates)
        }

        SolverStrategy::Hybrid => {
            let sqp = SqpSolver { options: sqp_opts };
            let mbh = MbhSolver {
                options: MbhOptions {
                    stop: 5,
                    max_hops: ELEMENT_HYBRID_MAX_HOPS,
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
    strategy: SolverStrategy,
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    n_burns: usize,
    t_end: f64,
    integrator: IntegratorConfig,
) -> LeibnizResult<StepResult> {
    validate_optimizer_result(result, strategy, n_burns, targets.len())?;

    let burns: Vec<_> = (0..n_burns)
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
        .collect();
    let plan = ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())?
        .into_inner();
    let model = build_dynamics_model(ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "element targeting canonical replay model construction failed: {error}"
        ))
    })?;
    let propagation = propagate_planning_plan(
        model.as_ref(),
        &ctx.state,
        &plan,
        [ctx.epoch, ctx.epoch + t_end],
        integrator,
        PROPAGATION_STEPS,
        ctx,
    )
    .map_err(|error| {
        LeibnizError::runtime(format!(
            "element targeting canonical replay failed: {error}"
        ))
    })?;
    require_complete_replay(propagation.response(), propagation.execution_plan())?;
    let state = propagation
        .response()
        .trajectory
        .final_state()
        .map_err(|error| {
            LeibnizError::runtime(format!(
                "element targeting canonical replay returned no final state: {error}"
            ))
        })?;
    let (position, velocity) = state.translational_components()?;
    let final_state = join_state(position, velocity);
    validate_replayed_targets(&final_state, targets, ctx.mu())?;

    Ok(StepResult::from_plan(
        format!("Element targeting ({} targets)", targets.len()),
        plan,
        final_state,
        ctx.epoch + t_end,
        None,
    ))
}

fn validate_optimizer_result(
    result: &OptimizationResult,
    strategy: SolverStrategy,
    n_burns: usize,
    target_count: usize,
) -> LeibnizResult<()> {
    let successful_termination = result.termination == TerminationReason::Converged
        || (strategy == SolverStrategy::Hybrid
            && matches!(
                result.termination,
                TerminationReason::Stagnated | TerminationReason::MaxIterations
            ));
    if !successful_termination {
        return Err(LeibnizError::runtime(format!(
            "element optimizer did not converge: {:?}",
            result.termination
        )));
    }
    let expected_decisions = 4 * n_burns;
    if result.x.len() != expected_decisions {
        return Err(LeibnizError::dimension_mismatch(
            "element optimizer decision vector",
            expected_decisions,
            result.x.len(),
        ));
    }
    if result.x.iter().any(|value| !value.is_finite()) || !result.f.is_finite() {
        return Err(LeibnizError::runtime(
            "element optimizer returned non-finite decisions or objective",
        ));
    }
    if result.constraints.len() != target_count {
        return Err(LeibnizError::dimension_mismatch(
            "element optimizer residual vector",
            target_count,
            result.constraints.len(),
        ));
    }
    let tolerance = element_sqp_options().constraint_tolerance;
    if result
        .constraints
        .iter()
        .any(|residual| !residual.is_finite() || residual.abs() > tolerance)
    {
        return Err(LeibnizError::runtime(format!(
            "element optimizer residuals exceed tolerance {tolerance:e}"
        )));
    }
    Ok(())
}

fn require_complete_replay(
    response: &crate::dynamics::propagation::PropagationResponse,
    plan: &ManeuverPlan,
) -> LeibnizResult<()> {
    let report = response.maneuver_report.as_ref().ok_or_else(|| {
        LeibnizError::runtime("element targeting canonical replay omitted its maneuver report")
    })?;
    if report.outcomes.len() != plan.len()
        || report
            .outcomes
            .iter()
            .any(|outcome| !outcome.is_completed())
    {
        return Err(LeibnizError::runtime(
            "element targeting canonical replay did not execute every decision burn",
        ));
    }
    Ok(())
}

pub(crate) fn validate_replayed_targets(
    state: &[f64; 6],
    targets: &[ElementTarget],
    mu: f64,
) -> LeibnizResult<()> {
    if state.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(
            "element targeting canonical replay returned a non-finite state",
        ));
    }
    let (position, velocity) = split_pos_vel(state);
    let elements = ic2par_ta(position, velocity, mu)?;
    let tolerance = element_sqp_options().constraint_tolerance;
    for target in targets {
        let current = element_value(&elements, target);
        let residual = if is_angular(&target.element) {
            angular_residual(current, target.value)
        } else {
            current - target.value
        };
        if !residual.is_finite() || residual.abs() > tolerance {
            return Err(LeibnizError::runtime(format!(
                "element targeting canonical replay residual for {:?} is {residual:e}, exceeding tolerance {tolerance:e}",
                target.element
            )));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Build and solve an element-targeting NLP.
///
/// Decision variables: `[t_burn, dvx, dvy, dvz]` per burn.
/// Objective: minimize total Δv.
/// Equality constraints: target elements must match.
pub(crate) fn solve_element_targeting(
    ctx: &PreparedPlanningContext,
    targets: &[ElementTarget],
    max_burns: usize,
    integrator: IntegratorConfig,
    strategy: SolverStrategy,
) -> LeibnizResult<StepResult> {
    let decision_count = validate_element_targeting_work(max_burns, targets.len(), strategy)?;
    let (r, v) = split_pos_vel(&ctx.state);
    let el = ic2par_ta(r, v, ctx.mu())?;
    let period = element_targeting_period(&el, ctx.mu())?;
    build_dynamics_model(ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "element targeting model construction failed before optimization: {error}"
        ))
    })?;
    let t_end = period * (max_burns as f64 + 1.0);

    let (x0, optimal_burn_time) =
        build_initial_guess(ctx, targets, max_burns, decision_count, period)?;
    let burn_window = optimal_burn_time.map(|t| (t, period * 0.15));
    let bounds = build_bounds(max_burns, decision_count, t_end, burn_window);
    let mut problem = build_nlp(
        ctx,
        targets,
        max_burns,
        decision_count,
        t_end,
        integrator,
        bounds.clone(),
    );

    // Generate multi-start candidates from GVE analysis
    let multistart = generate_multistart_candidates(ctx, targets, max_burns, period, t_end)?;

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
        // Global/Hybrid/default share their solver configuration with
        // `dispatch_solver`; the multi-start candidates are threaded in as extra
        // SQP warm starts (used only by the Global strategy).
        _ => {
            let extra: Vec<&[f64]> = multistart.iter().map(|c| c.as_slice()).collect();
            dispatch_solver(strategy, &mut problem, &x0, &bounds, &extra)
        }
    }?;

    extract_result(
        &result, strategy, ctx, targets, max_burns, t_end, integrator,
    )
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        element_targeting_period, extract_result, solve_element_targeting,
        validate_element_targeting_work, validate_optimizer_result,
    };
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::{IntegratorConfig, IntegratorMethod},
            transfers::kepler::ic2par_ta,
        },
        math::{
            numerics::math::split_pos_vel,
            optimization::{OptimizationResult, TerminationReason},
        },
        mission::objectives::types::{
            ElementTarget, OrbitalElement, PreparedPlanningContext, SolverStrategy, TimeWindow,
        },
        runtime::units::GravitationalParameterKm3S2,
    };

    const MU: f64 = 398_600.441_8;

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn test_context(state: [f64; 6]) -> PreparedPlanningContext {
        let environment: Arc<dyn EnvironmentQuery> = Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: grav(MU) },
            None,
            Vec::new(),
            None,
            None,
            None,
        ));
        PreparedPlanningContext::new(
            state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-11,
                atol: 1.0e-13,
                max_step: 10.0,
                min_step: 1.0e-8,
                max_steps: 10_000,
            },
            TimeWindow::new(0.0, 10.0).unwrap(),
            ModelSpec::TwoBody { mu: grav(MU) },
            0.0,
            environment,
        )
        .expect("two-body element context should be internally consistent")
    }

    fn optimizer_result(
        x: Vec<f64>,
        constraints: Vec<f64>,
        termination: TerminationReason,
    ) -> OptimizationResult {
        OptimizationResult {
            x,
            f: 0.0,
            constraints,
            iterations: 1,
            f_evals: 1,
            termination,
        }
    }

    #[test]
    fn element_optimizer_requires_success_finite_cardinality_residual_and_replay() {
        let context = test_context([7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]);
        let (position, velocity) = split_pos_vel(&context.state);
        let initial_elements = ic2par_ta(position, velocity, context.mu()).unwrap();
        let target =
            ElementTarget::new(OrbitalElement::SemiMajorAxis, initial_elements[0]).unwrap();

        let nonconverged = optimizer_result(
            vec![0.5, 0.0, 0.0, 0.0],
            vec![0.0],
            TerminationReason::MaxIterations,
        );
        assert!(validate_optimizer_result(&nonconverged, SolverStrategy::Local, 1, 1).is_err());

        let short = optimizer_result(vec![0.5, 0.0, 0.0], vec![0.0], TerminationReason::Converged);
        assert!(validate_optimizer_result(&short, SolverStrategy::Local, 1, 1).is_err());

        let nonfinite = optimizer_result(
            vec![0.5, f64::NAN, 0.0, 0.0],
            vec![0.0],
            TerminationReason::Converged,
        );
        assert!(validate_optimizer_result(&nonfinite, SolverStrategy::Local, 1, 1).is_err());

        let infeasible = optimizer_result(
            vec![0.5, 0.0, 0.0, 0.0],
            vec![1.0e-3],
            TerminationReason::Converged,
        );
        assert!(validate_optimizer_result(&infeasible, SolverStrategy::Local, 1, 1).is_err());

        let outside_replay = optimizer_result(
            vec![2.0, 0.0, 0.0, 0.0],
            vec![0.0],
            TerminationReason::Converged,
        );
        let replay_error = extract_result(
            &outside_replay,
            SolverStrategy::Local,
            &context,
            &[target],
            1,
            1.0,
            context.integrator,
        )
        .expect_err("an unevaluated decision burn must not become a successful step");
        assert!(
            replay_error
                .to_string()
                .contains("execute every decision burn")
        );

        let valid = optimizer_result(
            vec![0.5, 0.0, 0.0, 0.0],
            vec![0.0],
            TerminationReason::Converged,
        );
        let step = extract_result(
            &valid,
            SolverStrategy::Local,
            &context,
            &[target],
            1,
            1.0,
            context.integrator,
        )
        .expect("a feasible full decision should succeed only after canonical replay");
        assert_eq!(step.command_count(), 1);
        assert_ne!(step.final_state, context.state);
        assert!(step.final_state.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn hybrid_accepts_a_feasible_successful_mbh_completion() {
        for termination in [
            TerminationReason::Stagnated,
            TerminationReason::MaxIterations,
        ] {
            let feasible = optimizer_result(vec![0.5, 0.0, 0.0, 0.0], vec![0.0], termination);
            validate_optimizer_result(&feasible, SolverStrategy::Hybrid, 1, 1)
                .expect("normal MBH completion with a feasible candidate must satisfy Hybrid");

            assert!(
                validate_optimizer_result(&feasible, SolverStrategy::Local, 1, 1).is_err(),
                "local SQP must still require its own Converged termination"
            );
        }

        let infeasible = optimizer_result(
            vec![0.5, 0.0, 0.0, 0.0],
            vec![1.0e-3],
            TerminationReason::Stagnated,
        );
        assert!(validate_optimizer_result(&infeasible, SolverStrategy::Hybrid, 1, 1).is_err());

        let failed = optimizer_result(
            vec![0.5, 0.0, 0.0, 0.0],
            vec![0.0],
            TerminationReason::NumericalFailure,
        );
        assert!(validate_optimizer_result(&failed, SolverStrategy::Hybrid, 1, 1).is_err());
    }

    #[test]
    fn period_dependent_planning_rejects_hyperbolic_or_nonfinite_geometry() {
        for invalid in [
            [-7_000.0, 1.2, 0.0, 0.0, 0.0, 0.0],
            [7_000.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [f64::NAN, 0.1, 0.0, 0.0, 0.0, 0.0],
        ] {
            assert!(element_targeting_period(&invalid, MU).is_err());
        }

        let hyperbolic = test_context([7_000.0, 0.0, 0.0, 0.0, 12.0, 0.0]);
        let target = ElementTarget::new(OrbitalElement::SemiMajorAxis, 8_000.0).unwrap();
        let error = solve_element_targeting(
            &hyperbolic,
            &[target],
            1,
            hyperbolic.integrator,
            SolverStrategy::Local,
        )
        .expect_err("hyperbolic geometry must fail before optimizer setup");
        assert!(
            error.to_string().contains("elliptic"),
            "unexpected rejection: {error}"
        );
    }

    #[test]
    fn element_targeting_burn_budget_rejects_unbounded_decision_work_before_allocation() {
        assert!(validate_element_targeting_work(usize::MAX, 1, SolverStrategy::Local).is_err());
        assert!(
            validate_element_targeting_work(
                crate::mission::objectives::types::MAX_OBJECTIVE_BURNS as usize + 1,
                1,
                SolverStrategy::Hybrid,
            )
            .is_err()
        );

        let context = test_context([7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]);
        let target = ElementTarget::new(OrbitalElement::SemiMajorAxis, 8_000.0).unwrap();
        let error = solve_element_targeting(
            &context,
            &[target],
            usize::MAX,
            context.integrator,
            SolverStrategy::Global,
        )
        .expect_err("unbounded burn work must fail before optimizer setup");
        assert!(error.to_string().contains("decision burns"));
    }
}
