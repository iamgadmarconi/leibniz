/// MGADSM optimizer: DE global search + SQP local refinement wrapped around
/// an outer discrete search over Lambert families.
use std::f64::consts::PI;

use crate::optimization::de::{self, DeOptions};
use crate::optimization::{self, Bounds, NlpProblem, SqpOptions};
use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

use super::model;
use super::types::{
    BodyEphemerisTable, LambertFamily, MgaDsmResult, MgaDsmVariables, MgaOptimizeOptions,
    SequenceSpec,
};

/// Bounds specification for the MGADSM optimizer.
#[derive(Debug, Clone)]
pub struct MgaBounds {
    /// Launch epoch bounds (ET seconds).
    pub t0_bounds: [f64; 2],
    /// Launch hyperbolic excess magnitude bounds (km/s).
    pub launch_vinf_bounds: [f64; 2],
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

/// Aggregate result for the discrete-family search.
#[derive(Debug, Clone)]
pub struct MgaOptimizationResult {
    pub results: Vec<MgaDsmResult>,
    pub f_evals: usize,
    pub family_assignments_considered: usize,
    pub converged: bool,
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
    bounds.push(Bounds::new(
        mga_bounds.launch_vinf_bounds[0],
        mga_bounds.launch_vinf_bounds[1],
    ));
    bounds.push(Bounds::new(0.0, 1.0));
    bounds.push(Bounds::new(0.0, 1.0));

    for _ in 0..n_legs {
        bounds.push(Bounds::new(
            mga_bounds.tof_bounds[0],
            mga_bounds.tof_bounds[1],
        ));
    }
    for _ in 0..n_legs {
        bounds.push(Bounds::new(0.01, 0.99));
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

    bounds
}

fn enumerate_leg_families(options: &MgaOptimizeOptions) -> Vec<LambertFamily> {
    let search = &options.family_search;
    let mut families = Vec::new();

    if search.allow_short_way {
        families.push(LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        });
    }
    if search.allow_long_way {
        families.push(LambertFamily {
            revolutions: 0,
            path: TransferPath::LongWay,
            branch: MultiRevBranch::Right,
        });
    }

    for revolutions in 1..=search.max_revolutions {
        for path in [TransferPath::ShortWay, TransferPath::LongWay] {
            let path_allowed = match path {
                TransferPath::ShortWay => search.allow_short_way,
                TransferPath::LongWay => search.allow_long_way,
            };
            if !path_allowed {
                continue;
            }
            for branch in [MultiRevBranch::Right, MultiRevBranch::Left] {
                let branch_allowed = match branch {
                    MultiRevBranch::Right => search.allow_right_branch,
                    MultiRevBranch::Left => search.allow_left_branch,
                };
                if branch_allowed {
                    families.push(LambertFamily {
                        revolutions,
                        path,
                        branch,
                    });
                }
            }
        }
    }

    families
}

fn enumerate_family_assignments(
    n_legs: usize,
    leg_families: &[LambertFamily],
    max_assignments: usize,
) -> Vec<Vec<LambertFamily>> {
    let limit = max_assignments.max(1);
    let mut assignments = Vec::new();
    let mut current = Vec::with_capacity(n_legs);
    enumerate_family_assignments_recursive(
        n_legs,
        leg_families,
        limit,
        &mut current,
        &mut assignments,
    );
    assignments
}

fn enumerate_family_assignments_recursive(
    n_legs: usize,
    leg_families: &[LambertFamily],
    max_assignments: usize,
    current: &mut Vec<LambertFamily>,
    assignments: &mut Vec<Vec<LambertFamily>>,
) {
    if assignments.len() >= max_assignments {
        return;
    }
    if current.len() == n_legs {
        assignments.push(current.clone());
        return;
    }
    for family in leg_families {
        if assignments.len() >= max_assignments {
            return;
        }
        current.push(*family);
        enumerate_family_assignments_recursive(
            n_legs,
            leg_families,
            max_assignments,
            current,
            assignments,
        );
        current.pop();
    }
}

fn total_tof_seconds(result: &MgaDsmResult) -> f64 {
    result.decision.tof.iter().sum()
}

fn build_de_objective(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    family_assignment: Vec<LambertFamily>,
    total_tof_bounds: Option<[f64; 2]>,
) -> impl FnMut(&[f64]) -> f64 {
    let seq = sequence.clone();
    let eph = ephemeris.to_vec();
    let opts = options.clone();
    let n_fb = sequence.n_flybys();

    move |x: &[f64]| {
        let vars = MgaDsmVariables::from_flat(x, n_fb);
        let result = model::evaluate(&vars, &seq, &eph, &opts, &family_assignment);
        if !result.feasible {
            return 1.0e8;
        }

        let mut cost = result.total_dv;
        if let Some(c3_max) = opts.max_c3 {
            if result.c3_departure > c3_max {
                cost += 1000.0 * (result.c3_departure - c3_max);
            }
        }
        if let Some(vinf_max) = opts.max_arrival_vinf {
            if result.v_inf_arrival > vinf_max {
                cost += 1000.0 * (result.v_inf_arrival - vinf_max);
            }
        }
        if let Some([tof_lo, tof_hi]) = total_tof_bounds {
            let total_tof = total_tof_seconds(&result);
            if tof_lo.is_finite() && total_tof < tof_lo {
                cost += 1000.0 * (tof_lo - total_tof);
            }
            if tof_hi.is_finite() && total_tof > tof_hi {
                cost += 1000.0 * (total_tof - tof_hi);
            }
        }
        cost
    }
}

fn inequality_constraint_count(
    options: &MgaOptimizeOptions,
    total_tof_bounds: Option<[f64; 2]>,
) -> usize {
    let mut m = 0;
    if options.max_c3.is_some() {
        m += 1;
    }
    if options.max_arrival_vinf.is_some() {
        m += 1;
    }
    if let Some([tof_lo, tof_hi]) = total_tof_bounds {
        if tof_lo.is_finite() {
            m += 1;
        }
        if tof_hi.is_finite() {
            m += 1;
        }
    }
    m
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
    x0[idx] = (mga_bounds.launch_vinf_bounds[0] + mga_bounds.launch_vinf_bounds[1]) * 0.5;
    idx += 1;
    x0[idx] = 0.5;
    idx += 1;
    x0[idx] = 0.5;
    idx += 1;

    for _ in 0..n_legs {
        x0[idx] = (mga_bounds.tof_bounds[0] + mga_bounds.tof_bounds[1]) * 0.5;
        idx += 1;
    }
    for _ in 0..n_legs {
        x0[idx] = 0.5;
        idx += 1;
    }
    for i in 0..n_flybys {
        let bi = 4 + 2 * n_legs + i;
        x0[idx] = (bounds[bi].lower + bounds[bi].upper) * 0.5;
        idx += 1;
    }
    for _ in 0..n_flybys {
        x0[idx] = 0.0;
        idx += 1;
    }

    x0
}

/// Global MGADSM optimization using discrete family search + DE + SQP refinement.
pub fn optimize_sequence_global(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    global_opts: &MgaGlobalOptions,
) -> MgaOptimizationResult {
    let n_flybys = sequence.n_flybys();
    let leg_families = enumerate_leg_families(options);
    if leg_families.is_empty() {
        return MgaOptimizationResult {
            results: vec![],
            f_evals: 0,
            family_assignments_considered: 0,
            converged: false,
        };
    }

    let family_assignments = enumerate_family_assignments(
        sequence.n_legs(),
        &leg_families,
        options.family_search.max_family_combinations,
    );
    let bounds = build_bounds(sequence, ephemeris, mga_bounds);
    let sqp_opts = SqpOptions {
        max_iterations: 150,
        finite_diff_step: 1.0e-5,
        ..Default::default()
    };

    let mut results = Vec::new();
    let mut total_f_evals = 0usize;

    for family_assignment in &family_assignments {
        let objective = build_de_objective(
            sequence,
            ephemeris,
            options,
            family_assignment.clone(),
            mga_bounds.total_tof_bounds,
        );
        let de_opts = DeOptions {
            generations: global_opts.generations,
            population_size: global_opts.population_size,
            seed: global_opts.seed,
            self_adaptive: true,
            ..Default::default()
        };
        let de_result = de::solve_de(objective, &bounds, &de_opts);
        total_f_evals += de_result.f_evals;

        let k = global_opts
            .sqp_refinement_count
            .min(de_result.population.len());
        let candidates: Vec<Vec<f64>> = de_result.population[..k].to_vec();

        for candidate in &candidates {
            let seq = sequence.clone();
            let eph = ephemeris.to_vec();
            let opts = options.clone();
            let n_fb = n_flybys;
            let total_tof_bounds = mga_bounds.total_tof_bounds;
            let family_assignment = family_assignment.clone();
            let m_ineq = inequality_constraint_count(options, total_tof_bounds);

            let mut problem = NlpProblem {
                n: candidate.len(),
                f: Box::new({
                    let seq = seq.clone();
                    let eph = eph.clone();
                    let opts = opts.clone();
                    let families = family_assignment.clone();
                    move |x: &[f64]| {
                        let vars = MgaDsmVariables::from_flat(x, n_fb);
                        let result = model::evaluate(&vars, &seq, &eph, &opts, &families);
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
                    let families = family_assignment.clone();
                    Box::new(move |x: &[f64]| -> Vec<f64> {
                        if m_ineq == 0 {
                            return vec![];
                        }
                        let vars = MgaDsmVariables::from_flat(x, n_fb);
                        let result = model::evaluate(&vars, &seq2, &eph2, &opts2, &families);
                        let mut constraints = Vec::with_capacity(m_ineq);
                        if let Some(c3_max) = opts2.max_c3 {
                            constraints.push(result.c3_departure - c3_max);
                        }
                        if let Some(vinf_max) = opts2.max_arrival_vinf {
                            constraints.push(result.v_inf_arrival - vinf_max);
                        }
                        if let Some([tof_lo, tof_hi]) = total_tof_bounds {
                            let total_tof = total_tof_seconds(&result);
                            if tof_lo.is_finite() {
                                constraints.push(tof_lo - total_tof);
                            }
                            if tof_hi.is_finite() {
                                constraints.push(total_tof - tof_hi);
                            }
                        }
                        constraints
                    })
                },
                m_ineq,
                bounds: bounds.clone(),
            };

            let opt_result = optimization::solve(&mut problem, candidate, &sqp_opts);
            total_f_evals += opt_result.f_evals;
            let final_vars = MgaDsmVariables::from_flat(&opt_result.x, n_flybys);
            let trajectory = model::evaluate(
                &final_vars,
                sequence,
                ephemeris,
                options,
                family_assignment.as_slice(),
            );
            results.push(trajectory);
        }
    }

    results.sort_by(|a, b| match (a.feasible, b.feasible) {
        (true, false) => std::cmp::Ordering::Less,
        (false, true) => std::cmp::Ordering::Greater,
        _ => a
            .total_dv
            .partial_cmp(&b.total_dv)
            .unwrap_or(std::cmp::Ordering::Equal),
    });

    MgaOptimizationResult {
        converged: results.iter().any(|result| result.feasible),
        results,
        f_evals: total_f_evals,
        family_assignments_considered: family_assignments.len(),
    }
}

/// Local-only MGADSM optimization using SQP for the first admissible family assignment.
pub fn optimize_sequence(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    x0: Option<&[f64]>,
) -> MgaDsmResult {
    let bounds = build_bounds(sequence, ephemeris, mga_bounds);
    let leg_families = enumerate_leg_families(options);
    let Some(family_assignment) = enumerate_family_assignments(sequence.n_legs(), &leg_families, 1)
        .into_iter()
        .next()
    else {
        let fallback = MgaDsmVariables {
            t0: mga_bounds.t0_bounds[0],
            launch_vinf: mga_bounds.launch_vinf_bounds[0],
            launch_dir_u: 0.5,
            launch_dir_v: 0.5,
            tof: vec![mga_bounds.tof_bounds[0]; sequence.n_legs()],
            alpha: vec![0.5; sequence.n_legs()],
            rp: vec![0.0; sequence.n_flybys()],
            gamma: vec![0.0; sequence.n_flybys()],
        };
        return model::evaluate(&fallback, sequence, ephemeris, options, &[]);
    };

    let initial_guess = if let Some(x0_provided) = x0 {
        x0_provided.to_vec()
    } else {
        build_initial_guess(sequence, &bounds, mga_bounds)
    };

    let seq = sequence.clone();
    let eph = ephemeris.to_vec();
    let opts = options.clone();
    let n_fb = sequence.n_flybys();
    let total_tof_bounds = mga_bounds.total_tof_bounds;
    let m_ineq = inequality_constraint_count(options, total_tof_bounds);
    let family_assignment_f = family_assignment.clone();

    let mut problem = NlpProblem {
        n: initial_guess.len(),
        f: Box::new({
            let seq = seq.clone();
            let eph = eph.clone();
            let opts = opts.clone();
            let families = family_assignment_f.clone();
            move |x: &[f64]| {
                let vars = MgaDsmVariables::from_flat(x, n_fb);
                let result = model::evaluate(&vars, &seq, &eph, &opts, &families);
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
            let families = family_assignment.clone();
            Box::new(move |x: &[f64]| -> Vec<f64> {
                if m_ineq == 0 {
                    return vec![];
                }
                let vars = MgaDsmVariables::from_flat(x, n_fb);
                let result = model::evaluate(&vars, &seq2, &eph2, &opts2, &families);
                let mut constraints = Vec::with_capacity(m_ineq);
                if let Some(c3_max) = opts2.max_c3 {
                    constraints.push(result.c3_departure - c3_max);
                }
                if let Some(vinf_max) = opts2.max_arrival_vinf {
                    constraints.push(result.v_inf_arrival - vinf_max);
                }
                if let Some([tof_lo, tof_hi]) = total_tof_bounds {
                    let total_tof = total_tof_seconds(&result);
                    if tof_lo.is_finite() {
                        constraints.push(tof_lo - total_tof);
                    }
                    if tof_hi.is_finite() {
                        constraints.push(total_tof - tof_hi);
                    }
                }
                constraints
            })
        },
        m_ineq,
        bounds,
    };

    let sqp_opts = SqpOptions {
        max_iterations: 150,
        finite_diff_step: 1.0e-5,
        ..Default::default()
    };
    let opt_result = optimization::solve(&mut problem, &initial_guess, &sqp_opts);
    let final_vars = MgaDsmVariables::from_flat(&opt_result.x, sequence.n_flybys());
    model::evaluate(
        &final_vars,
        sequence,
        ephemeris,
        options,
        family_assignment.as_slice(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn family_enumeration_respects_multi_rev_search_space() {
        let options = MgaOptimizeOptions {
            family_search: super::super::types::MgaFamilySearchOptions {
                max_revolutions: 1,
                allow_short_way: true,
                allow_long_way: true,
                allow_right_branch: true,
                allow_left_branch: true,
                max_family_combinations: 64,
            },
            ..Default::default()
        };
        let families = enumerate_leg_families(&options);
        assert_eq!(
            families.len(),
            6,
            "expected 2 zero-rev families and 4 one-rev families",
        );
    }

    #[test]
    fn family_assignment_product_is_bounded() {
        let families = vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::LongWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 1,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ];
        let assignments = enumerate_family_assignments(3, &families, 10);
        assert_eq!(assignments.len(), 10);
        assert!(assignments.iter().all(|assignment| assignment.len() == 3));
    }
}
