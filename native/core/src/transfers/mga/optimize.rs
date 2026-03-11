/// MGADSM optimizer: DE global search + SQP local refinement.
///
/// Provides both a local-only path (SQP with a given initial guess) and a
/// global path (jDE across the full search space, top-K refinement with SQP).
use std::f64::consts::PI;

use crate::optimization::de::{self, DeOptions};
use crate::optimization::{self, Bounds, NlpProblem, SqpOptions};
use crate::transfers::lambert::helpers::norm3;

use super::model;
use super::types::{
    BodyEphemerisTable, MgaDsmResult, MgaDsmVariables, MgaOptimizeOptions, SequenceSpec,
};

/// Bounds specification for the MGADSM optimizer.
#[derive(Debug, Clone)]
pub struct MgaBounds {
    /// Launch epoch bounds (ET seconds).
    pub t0_bounds: [f64; 2],
    /// Minimum / maximum time of flight per leg (seconds).
    pub tof_bounds: [f64; 2],
    /// Total TOF bounds (seconds). If set, enforced as a constraint.
    pub total_tof_bounds: Option<[f64; 2]>,
}

/// Options for the global MGA optimizer.
#[derive(Debug, Clone)]
pub struct MgaGlobalOptions {
    /// DE population size. 0 = auto (15 * n_vars).
    pub population_size: usize,
    /// DE generations.
    pub generations: usize,
    /// Number of top DE solutions to refine with SQP.
    pub sqp_refinement_count: usize,
    /// DE random seed.
    pub seed: u64,
}

impl Default for MgaGlobalOptions {
    fn default() -> Self {
        Self {
            population_size: 0,
            generations: 500,
            sqp_refinement_count: 5,
            seed: 0,
        }
    }
}

/// Build box bounds for the MGADSM decision vector.
fn build_bounds(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    mga_bounds: &MgaBounds,
) -> Vec<Bounds> {
    let n_flybys = sequence.n_flybys();
    let n_legs = sequence.n_legs();
    let n_vars = MgaDsmVariables::n_variables(n_flybys);

    let mut bounds = Vec::with_capacity(n_vars);
    bounds.push(Bounds::new(
        mga_bounds.t0_bounds[0],
        mga_bounds.t0_bounds[1],
    ));

    for _ in 0..n_legs {
        bounds.push(Bounds::new(
            mga_bounds.tof_bounds[0],
            mga_bounds.tof_bounds[1],
        ));
    }

    for i in 0..n_flybys {
        let flyby_body_idx = sequence.body_indices[i + 1];
        let body = &ephemeris[flyby_body_idx];
        let r_p_min = body.radius_km + body.min_flyby_altitude_km;
        let r_p_max = body.radius_km * 100.0;
        bounds.push(Bounds::new(r_p_min, r_p_max));
    }

    for _ in 0..n_flybys {
        bounds.push(Bounds::new(-PI, PI));
    }

    for _ in 0..n_legs {
        bounds.push(Bounds::new(0.01, 0.99));
    }

    for _ in 0..n_legs {
        bounds.push(Bounds::new(-5.0, 5.0));
        bounds.push(Bounds::new(-5.0, 5.0));
        bounds.push(Bounds::new(-5.0, 5.0));
    }

    bounds
}

/// Build the objective closure for DE: total dV with penalty for infeasible
/// trajectories and constraint violations.
fn build_de_objective(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
) -> impl FnMut(&[f64]) -> f64 {
    let seq = sequence.clone();
    let eph = ephemeris.to_vec();
    let opts = options.clone();
    let n_fb = sequence.n_flybys();
    let max_c3 = options.max_c3;
    let max_arr_vinf = options.max_arrival_vinf;

    move |x: &[f64]| {
        let vars = MgaDsmVariables::from_flat(x, n_fb);
        let result = model::evaluate(&vars, &seq, &eph, &opts);
        if !result.feasible {
            return 1.0e8;
        }
        let mut cost = result.total_dv;

        // Penalty for constraint violations (exterior penalty method)
        if let Some(c3_max) = max_c3 {
            if !result.legs.is_empty() {
                let vinf = norm3(result.legs[0].v_inf_dep);
                let c3 = vinf * vinf;
                if c3 > c3_max {
                    cost += 1000.0 * (c3 - c3_max);
                }
            }
        }
        if let Some(vinf_max) = max_arr_vinf {
            if !result.legs.is_empty() {
                let vinf = norm3(result.legs.last().unwrap().v_inf_arr);
                if vinf > vinf_max {
                    cost += 1000.0 * (vinf - vinf_max);
                }
            }
        }

        cost
    }
}

/// Global MGADSM optimization using DE + SQP refinement.
///
/// 1. Run jDE across the full search space to find promising basins.
/// 2. Take the top-K solutions from DE.
/// 3. Refine each with SQP.
/// 4. Return all results ranked by total dV.
pub fn optimize_sequence_global(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    global_opts: &MgaGlobalOptions,
) -> Vec<MgaDsmResult> {
    let n_flybys = sequence.n_flybys();
    let bounds = build_bounds(sequence, ephemeris, mga_bounds);

    // Phase 1: DE global search
    let objective = build_de_objective(sequence, ephemeris, options);
    let de_opts = DeOptions {
        generations: global_opts.generations,
        population_size: global_opts.population_size,
        seed: global_opts.seed,
        self_adaptive: true,
        ..Default::default()
    };

    let de_result = de::solve_de(objective, &bounds, &de_opts);

    // Extract top-K distinct individuals from the DE final population.
    // The population is already sorted ascending by fitness in DeResult.
    let k = global_opts
        .sqp_refinement_count
        .min(de_result.population.len());
    let candidates: Vec<Vec<f64>> = de_result.population[..k].to_vec();

    // Phase 2: SQP refinement of each candidate
    let sqp_opts = SqpOptions {
        max_iterations: 150,
        finite_diff_step: 1.0e-5,
        ..Default::default()
    };

    let mut results: Vec<MgaDsmResult> = Vec::new();

    for candidate in &candidates {
        let seq = sequence.clone();
        let eph = ephemeris.to_vec();
        let opts = options.clone();
        let n_fb = n_flybys;
        let max_c3 = options.max_c3;
        let max_arr_vinf = options.max_arrival_vinf;

        let mut problem = NlpProblem {
            n: candidate.len(),
            f: Box::new({
                let seq = seq.clone();
                let eph = eph.clone();
                let opts = opts.clone();
                move |x: &[f64]| {
                    let vars = MgaDsmVariables::from_flat(x, n_fb);
                    let result = model::evaluate(&vars, &seq, &eph, &opts);
                    if result.feasible {
                        result.total_dv
                    } else {
                        1.0e6
                    }
                }
            }),
            c_eq: Box::new(|_x: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: {
                let seq2 = seq.clone();
                let eph2 = eph.clone();
                let opts2 = opts.clone();

                let mut ineq_fns: Vec<Box<dyn Fn(&MgaDsmResult) -> f64>> = Vec::new();
                if let Some(c3_max) = max_c3 {
                    ineq_fns.push(Box::new(move |r: &MgaDsmResult| {
                        if r.legs.is_empty() {
                            return 1.0e6;
                        }
                        let vinf = norm3(r.legs[0].v_inf_dep);
                        vinf * vinf - c3_max
                    }));
                }
                if let Some(vinf_max) = max_arr_vinf {
                    ineq_fns.push(Box::new(move |r: &MgaDsmResult| {
                        if r.legs.is_empty() {
                            return 1.0e6;
                        }
                        norm3(r.legs.last().unwrap().v_inf_arr) - vinf_max
                    }));
                }
                let m_ineq = ineq_fns.len();

                Box::new(move |x: &[f64]| -> Vec<f64> {
                    if m_ineq == 0 {
                        return vec![];
                    }
                    let vars = MgaDsmVariables::from_flat(x, n_fb);
                    let result = model::evaluate(&vars, &seq2, &eph2, &opts2);
                    ineq_fns.iter().map(|f| f(&result)).collect()
                })
            },
            m_ineq: {
                let mut m = 0;
                if options.max_c3.is_some() {
                    m += 1;
                }
                if options.max_arrival_vinf.is_some() {
                    m += 1;
                }
                m
            },
            bounds: bounds.clone(),
        };

        let opt_result = optimization::solve(&mut problem, candidate, &sqp_opts);
        let final_vars = MgaDsmVariables::from_flat(&opt_result.x, n_flybys);
        let trajectory = model::evaluate(&final_vars, sequence, ephemeris, options);
        results.push(trajectory);
    }

    // Sort by total_dv, feasible first
    results.sort_by(|a, b| match (a.feasible, b.feasible) {
        (true, false) => std::cmp::Ordering::Less,
        (false, true) => std::cmp::Ordering::Greater,
        _ => a
            .total_dv
            .partial_cmp(&b.total_dv)
            .unwrap_or(std::cmp::Ordering::Equal),
    });

    results
}

/// Local-only MGADSM optimization using SQP (legacy interface).
pub fn optimize_sequence(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    x0: Option<&[f64]>,
) -> MgaDsmResult {
    let n_flybys = sequence.n_flybys();
    let bounds = build_bounds(sequence, ephemeris, mga_bounds);

    let initial_guess = if let Some(x0_provided) = x0 {
        x0_provided.to_vec()
    } else {
        build_initial_guess(sequence, &bounds, mga_bounds)
    };

    let seq = sequence.clone();
    let eph = ephemeris.to_vec();
    let opts = options.clone();
    let n_fb = n_flybys;
    let max_c3 = options.max_c3;
    let max_arr_vinf = options.max_arrival_vinf;

    let mut problem = NlpProblem {
        n: initial_guess.len(),
        f: Box::new({
            let seq = seq.clone();
            let eph = eph.clone();
            let opts = opts.clone();
            move |x: &[f64]| {
                let vars = MgaDsmVariables::from_flat(x, n_fb);
                let result = model::evaluate(&vars, &seq, &eph, &opts);
                if result.feasible {
                    result.total_dv
                } else {
                    1.0e6
                }
            }
        }),
        c_eq: Box::new(|_x: &[f64]| vec![]),
        m_eq: 0,
        c_ineq: {
            let seq2 = seq.clone();
            let eph2 = eph.clone();
            let opts2 = opts.clone();

            let mut ineq_fns: Vec<Box<dyn Fn(&MgaDsmResult) -> f64>> = Vec::new();
            if let Some(c3_max) = max_c3 {
                ineq_fns.push(Box::new(move |r: &MgaDsmResult| {
                    if r.legs.is_empty() {
                        return 1.0e6;
                    }
                    let vinf = norm3(r.legs[0].v_inf_dep);
                    vinf * vinf - c3_max
                }));
            }
            if let Some(vinf_max) = max_arr_vinf {
                ineq_fns.push(Box::new(move |r: &MgaDsmResult| {
                    if r.legs.is_empty() {
                        return 1.0e6;
                    }
                    norm3(r.legs.last().unwrap().v_inf_arr) - vinf_max
                }));
            }
            let m_ineq = ineq_fns.len();

            Box::new(move |x: &[f64]| -> Vec<f64> {
                if m_ineq == 0 {
                    return vec![];
                }
                let vars = MgaDsmVariables::from_flat(x, n_fb);
                let result = model::evaluate(&vars, &seq2, &eph2, &opts2);
                ineq_fns.iter().map(|f| f(&result)).collect()
            })
        },
        m_ineq: {
            let mut m = 0;
            if options.max_c3.is_some() {
                m += 1;
            }
            if options.max_arrival_vinf.is_some() {
                m += 1;
            }
            m
        },
        bounds,
    };

    let sqp_opts = SqpOptions {
        max_iterations: 150,
        finite_diff_step: 1.0e-5,
        ..Default::default()
    };

    let opt_result = optimization::solve(&mut problem, &initial_guess, &sqp_opts);
    let final_vars = MgaDsmVariables::from_flat(&opt_result.x, n_flybys);
    model::evaluate(&final_vars, sequence, ephemeris, options)
}

fn build_initial_guess(
    sequence: &SequenceSpec,
    bounds: &[Bounds],
    mga_bounds: &MgaBounds,
) -> Vec<f64> {
    let n_flybys = sequence.n_flybys();
    let n_legs = sequence.n_legs();
    let n_vars = MgaDsmVariables::n_variables(n_flybys);
    let mut x0 = vec![0.0; n_vars];

    let mut idx = 0;
    x0[idx] = (mga_bounds.t0_bounds[0] + mga_bounds.t0_bounds[1]) * 0.5;
    idx += 1;
    for _ in 0..n_legs {
        x0[idx] = (mga_bounds.tof_bounds[0] + mga_bounds.tof_bounds[1]) * 0.5;
        idx += 1;
    }
    for i in 0..n_flybys {
        let bi = 1 + n_legs + i;
        x0[idx] = (bounds[bi].lower + bounds[bi].upper) * 0.5;
        idx += 1;
    }
    for _ in 0..n_flybys {
        x0[idx] = 0.0;
        idx += 1;
    }
    for _ in 0..n_legs {
        x0[idx] = 0.5;
        idx += 1;
    }
    for _ in 0..n_legs * 3 {
        x0[idx] = 0.0;
        idx += 1;
    }

    x0
}
