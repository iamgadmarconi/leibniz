/// MGA-family optimizer with separate problem-definition and algorithm-selection
/// layers, inspired by the Pagmo "problem + algorithm" split.
use crate::optimization::de::{self, DeOptions};
use crate::optimization::mbh::{solve_mbh, MbhOptions};
use crate::optimization::{
    self, solve_problem_de, solve_problem_mbh, solve_problem_sqp, NlpProblem, SqpOptions,
};
use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

use super::problem::{
    MgaConstraintDefinition, MgaLambertMode, MgaProblemDefinition, MgaVariableBounds,
    SharedStateProvider, TableStateProvider,
};
use super::types::{
    BodyEphemerisTable, LambertFamily, MgaOptimizeOptions, MgaResult, MgaTrajectoryModel,
    SequenceSpec,
};

/// Legacy uniform-bounds input retained as a convenience wrapper.
#[derive(Debug, Clone)]
pub struct MgaBounds {
    pub t0_bounds: [f64; 2],
    pub launch_vinf_bounds: [f64; 2],
    pub tof_bounds: [f64; 2],
    pub total_tof_bounds: Option<[f64; 2]>,
}

/// Legacy global options retained as a convenience wrapper.
#[derive(Debug, Clone)]
pub struct MgaGlobalOptions {
    pub population_size: usize,
    pub generations: usize,
    pub enable_sqp_refinement: bool,
    pub sqp_refinement_count: usize,
    pub seed: u64,
}

impl Default for MgaGlobalOptions {
    fn default() -> Self {
        Self {
            population_size: 0,
            generations: 500,
            enable_sqp_refinement: false,
            sqp_refinement_count: 5,
            seed: 0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct MgaFamilySearchOptions {
    pub max_revolutions: usize,
    pub allow_short_way: bool,
    pub allow_long_way: bool,
    pub allow_right_branch: bool,
    pub allow_left_branch: bool,
    pub max_family_combinations: usize,
}

impl Default for MgaFamilySearchOptions {
    fn default() -> Self {
        Self {
            max_revolutions: 0,
            allow_short_way: true,
            allow_long_way: false,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 256,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaAlgorithmKind {
    JdeSqp,
    MbhSqp,
    Sqp,
}

impl MgaAlgorithmKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::JdeSqp => "jde_sqp",
            Self::MbhSqp => "mbh_sqp",
            Self::Sqp => "sqp",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "jde_sqp" | "de_sqp" | "global" => Some(Self::JdeSqp),
            "mbh_sqp" | "mbh" => Some(Self::MbhSqp),
            "sqp" | "local" => Some(Self::Sqp),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct MgaAlgorithmOptions {
    pub kind: MgaAlgorithmKind,
    pub family_search: MgaFamilySearchOptions,
    pub de_options: DeOptions,
    pub sqp_options: SqpOptions,
    pub enable_sqp_refinement: bool,
    pub sqp_refinement_count: usize,
    pub mbh_options: MbhOptions,
}

impl Default for MgaAlgorithmOptions {
    fn default() -> Self {
        let sqp_options = SqpOptions {
            max_iterations: 150,
            finite_diff_step: 1.0e-5,
            ..Default::default()
        };
        Self {
            kind: MgaAlgorithmKind::JdeSqp,
            family_search: MgaFamilySearchOptions::default(),
            de_options: DeOptions {
                generations: 500,
                population_size: 0,
                seed: 0,
                self_adaptive: true,
                ..Default::default()
            },
            sqp_options: sqp_options.clone(),
            enable_sqp_refinement: false,
            sqp_refinement_count: 5,
            mbh_options: MbhOptions {
                stop: 5,
                perturb: 0.01,
                sqp_options,
                seed: 0,
            },
        }
    }
}

#[derive(Debug, Clone)]
pub struct MgaOptimizationResult {
    pub results: Vec<MgaResult>,
    pub f_evals: usize,
    pub family_assignments_considered: usize,
    pub converged: bool,
    pub algorithm_used: String,
}

fn enumerate_leg_families(search: &MgaFamilySearchOptions) -> Vec<LambertFamily> {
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

fn build_nlp_problem(problem: MgaProblemDefinition) -> NlpProblem<'static> {
    let n = problem.n_variables();
    let bounds = problem.flat_bounds();
    let m_ineq = problem.constraints.n_inequality_constraints();

    let problem_f = problem.clone();
    let problem_ineq = problem.clone();

    NlpProblem {
        n,
        f: Box::new(move |x: &[f64]| {
            let result = problem_f.evaluate_flat(x);
            if result.feasible {
                result.total_dv + problem_f.constraints.penalty_cost(&result)
            } else {
                1.0e6
            }
        }),
        c_eq: Box::new(|_x: &[f64]| vec![]),
        m_eq: 0,
        c_ineq: Box::new(move |x: &[f64]| -> Vec<f64> {
            if m_ineq == 0 {
                return vec![];
            }
            let result = problem_ineq.evaluate_flat(x);
            problem_ineq.constraints.values(&result)
        }),
        m_ineq,
        bounds,
    }
}

fn evaluate_candidate(problem: &MgaProblemDefinition, x: &[f64]) -> MgaResult {
    problem.evaluate_flat(x)
}

fn optimize_family_with_jde_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
) -> (Vec<MgaResult>, usize) {
    let mut total_f_evals = 0usize;
    let de_result = solve_problem_de(problem, &options.de_options);
    total_f_evals += de_result.f_evals;

    let k = options
        .sqp_refinement_count
        .max(1)
        .min(de_result.population.len());
    let candidates: Vec<Vec<f64>> = de_result.population[..k].to_vec();
    let mut results = Vec::with_capacity(candidates.len());

    for candidate in &candidates {
        if options.enable_sqp_refinement {
            let opt_result = solve_problem_sqp(problem, &options.sqp_options, Some(candidate));
            total_f_evals += opt_result.f_evals;
            results.push(evaluate_candidate(problem, &opt_result.x));
        } else {
            results.push(evaluate_candidate(problem, candidate));
        }
    }

    (results, total_f_evals)
}

fn optimize_family_with_mbh_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
) -> (MgaResult, usize) {
    let mut mbh_options = options.mbh_options.clone();
    mbh_options.sqp_options = options.sqp_options.clone();
    let mbh_result = solve_problem_mbh(problem, &mbh_options, None);
    (
        evaluate_candidate(problem, &mbh_result.x),
        mbh_result.f_evals,
    )
}

fn optimize_family_with_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
    x0: Option<&[f64]>,
) -> (MgaResult, usize) {
    let opt_result = solve_problem_sqp(problem, &options.sqp_options, x0);
    (
        evaluate_candidate(problem, &opt_result.x),
        opt_result.f_evals,
    )
}

pub fn optimize_problem_with_provider(
    problem: &MgaProblemDefinition,
    algorithm: &MgaAlgorithmOptions,
) -> MgaOptimizationResult {
    let leg_families = enumerate_leg_families(&algorithm.family_search);
    if leg_families.is_empty() {
        return MgaOptimizationResult {
            results: vec![],
            f_evals: 0,
            family_assignments_considered: 0,
            converged: false,
            algorithm_used: algorithm.kind.as_str().to_string(),
        };
    }

    let family_assignments = enumerate_family_assignments(
        problem.kernel.sequence.n_legs(),
        &leg_families,
        algorithm.family_search.max_family_combinations,
    );

    let mut results = Vec::new();
    let mut total_f_evals = 0usize;

    for family_assignment in &family_assignments {
        let mut family_problem = problem.clone();
        family_problem.kernel.lambert_mode =
            MgaLambertMode::AssignedFamilies(family_assignment.clone());
        match algorithm.kind {
            MgaAlgorithmKind::JdeSqp => {
                let (mut family_results, f_evals) =
                    optimize_family_with_jde_sqp(&family_problem, algorithm);
                total_f_evals += f_evals;
                results.append(&mut family_results);
            }
            MgaAlgorithmKind::MbhSqp => {
                let (result, f_evals) = optimize_family_with_mbh_sqp(&family_problem, algorithm);
                total_f_evals += f_evals;
                results.push(result);
            }
            MgaAlgorithmKind::Sqp => {
                let (result, f_evals) = optimize_family_with_sqp(&family_problem, algorithm, None);
                total_f_evals += f_evals;
                results.push(result);
            }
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
        algorithm_used: algorithm.kind.as_str().to_string(),
    }
}

pub fn optimize_problem(
    problem: &MgaProblemDefinition,
    ephemeris: &[BodyEphemerisTable],
    algorithm: &MgaAlgorithmOptions,
) -> MgaOptimizationResult {
    let provider: SharedStateProvider =
        std::sync::Arc::new(TableStateProvider::new(ephemeris.to_vec()));
    let mut owned_problem = problem.clone();
    owned_problem.provider = provider;
    optimize_problem_with_provider(&owned_problem, algorithm)
}

pub fn optimize_sequence_global(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    global_opts: &MgaGlobalOptions,
) -> MgaOptimizationResult {
    let variable_bounds = MgaVariableBounds::for_sequence(
        MgaTrajectoryModel::Mgadsm,
        sequence,
        ephemeris,
        mga_bounds.t0_bounds,
        mga_bounds.launch_vinf_bounds,
        [0.0, 1.0],
        [0.0, 1.0],
        mga_bounds.tof_bounds,
        None,
        None,
        None,
        None,
    )
    .expect("legacy uniform MGADSM bounds should be valid");
    let kernel = (sequence.clone(), options.clone()).into();
    let provider: SharedStateProvider =
        std::sync::Arc::new(TableStateProvider::new(ephemeris.to_vec()));
    let problem = MgaProblemDefinition::new(
        kernel,
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds: mga_bounds.total_tof_bounds,
            max_c3: None,
            max_arrival_vinf: None,
        },
        provider.clone(),
    )
    .expect("legacy MGADSM problem definition should be valid");
    let algorithm = MgaAlgorithmOptions {
        kind: MgaAlgorithmKind::JdeSqp,
        family_search: MgaFamilySearchOptions {
            max_revolutions: 0,
            allow_short_way: true,
            allow_long_way: false,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 1,
        },
        de_options: DeOptions {
            generations: global_opts.generations,
            population_size: global_opts.population_size,
            seed: global_opts.seed,
            self_adaptive: true,
            ..Default::default()
        },
        enable_sqp_refinement: global_opts.enable_sqp_refinement,
        sqp_refinement_count: global_opts.sqp_refinement_count,
        ..Default::default()
    };
    optimize_problem_with_provider(&problem, &algorithm)
}

pub fn optimize_sequence(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    mga_bounds: &MgaBounds,
    x0: Option<&[f64]>,
) -> MgaResult {
    let variable_bounds = MgaVariableBounds::for_sequence(
        MgaTrajectoryModel::Mgadsm,
        sequence,
        ephemeris,
        mga_bounds.t0_bounds,
        mga_bounds.launch_vinf_bounds,
        [0.0, 1.0],
        [0.0, 1.0],
        mga_bounds.tof_bounds,
        None,
        None,
        None,
        None,
    )
    .expect("legacy uniform MGADSM bounds should be valid");
    let kernel = (sequence.clone(), options.clone()).into();
    let provider: SharedStateProvider =
        std::sync::Arc::new(TableStateProvider::new(ephemeris.to_vec()));
    let problem = MgaProblemDefinition::new(
        kernel,
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds: mga_bounds.total_tof_bounds,
            max_c3: None,
            max_arrival_vinf: None,
        },
        provider.clone(),
    )
    .expect("legacy MGADSM problem definition should be valid");
    let leg_families = enumerate_leg_families(&MgaFamilySearchOptions {
        max_revolutions: 0,
        allow_short_way: true,
        allow_long_way: false,
        allow_right_branch: true,
        allow_left_branch: true,
        max_family_combinations: 1,
    });
    let Some(family_assignment) =
        enumerate_family_assignments(problem.kernel.sequence.n_legs(), &leg_families, 1)
            .into_iter()
            .next()
    else {
        let fallback = problem.initial_guess();
        return problem.evaluate_flat(&fallback);
    };
    let algorithm = MgaAlgorithmOptions {
        kind: MgaAlgorithmKind::Sqp,
        family_search: MgaFamilySearchOptions {
            max_revolutions: 0,
            allow_short_way: true,
            allow_long_way: false,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 1,
        },
        ..Default::default()
    };
    let mut local_problem = problem.clone();
    local_problem.kernel.lambert_mode = MgaLambertMode::AssignedFamilies(family_assignment);
    let (result, _f_evals) = optimize_family_with_sqp(&local_problem, &algorithm, x0);
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::optimization::Bounds;
    use crate::transfers::mga::{
        MgaConstraintDefinition, MgaProblemDefinition, MgaTrajectoryModel,
    };

    fn test_body(body_id: &str, mu: f64, radius_km: f64) -> BodyEphemerisTable {
        BodyEphemerisTable {
            body_id: body_id.to_string(),
            mu,
            radius_km,
            min_flyby_altitude_km: 250.0,
            times_et: vec![0.0, 1.0],
            positions: vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            velocities: vec![0.0, 1.0, 0.0, 0.0, 1.0, 0.0],
        }
    }

    #[test]
    fn family_enumeration_respects_multi_rev_search_space() {
        let families = enumerate_leg_families(&MgaFamilySearchOptions {
            max_revolutions: 1,
            allow_short_way: true,
            allow_long_way: true,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 64,
        });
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

    #[test]
    fn plain_mga_problem_uses_timing_only_layout() {
        let ephemeris = vec![
            test_body("earth", 398_600.435507, 6_378.1363),
            test_body("venus", 324_858.592, 6_051.8),
            test_body("mars", 42_828.375214, 3_396.19),
        ];
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let variable_bounds = MgaVariableBounds::for_sequence(
            MgaTrajectoryModel::Mga,
            &sequence,
            &ephemeris,
            [0.0, 10.0],
            [0.0, 8.0],
            [0.0, 1.0],
            [0.0, 1.0],
            [10.0, 400.0],
            None,
            None,
            None,
            None,
        )
        .unwrap();
        let provider: SharedStateProvider = std::sync::Arc::new(TableStateProvider::new(ephemeris));
        let problem = MgaProblemDefinition::new(
            (
                sequence,
                MgaOptimizeOptions {
                    trajectory_model: MgaTrajectoryModel::Mga,
                    ..Default::default()
                },
            )
                .into(),
            variable_bounds,
            MgaConstraintDefinition::default(),
            provider,
        )
        .unwrap();
        assert_eq!(problem.n_variables(), 3, "expected t0 plus two TOFs");
        assert_eq!(problem.flat_bounds().len(), 3);
        assert_eq!(problem.initial_guess().len(), 3);
    }
}
