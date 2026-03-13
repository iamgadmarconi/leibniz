/// Core MGA-family optimizer orchestration.
use crate::optimization::de::DeOptions;
use crate::optimization::mbh::MbhOptions;
use crate::optimization::{SqpOptions, solve_problem_de, solve_problem_mbh, solve_problem_sqp};

use super::ephemeris::BodyEphemerisTable;
use super::family::{
    MgaFamilySearchOptions, MgaLambertMode, enumerate_family_assignments, enumerate_leg_families,
};
use super::problem::MgaProblemDefinition;
use super::provider::{SharedStateProvider, TableStateProvider};
use super::results::MgaResult;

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

pub(crate) fn optimize_family_with_sqp(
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

#[cfg(test)]
#[path = "optimize_tests.rs"]
mod tests;
