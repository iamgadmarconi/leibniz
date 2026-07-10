use super::{
    domain::{MgaMissionMode, MgaTrajectoryModel},
    family::{
        MgaFamilySearchOptions, MgaLambertMode, enumerate_family_assignments,
        enumerate_leg_families,
    },
    problem::MgaProblemDefinition,
    results::MgaResult,
    variables::MgaVariableLayout,
};
/// Core MGA-family optimizer orchestration.
use crate::math::optimization::de::DeOptions;
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    math::optimization::{
        Bounds, OptimizationProblem, OptimizationResult, SqpOptions, SqpSolver, TerminationReason,
        budget::OptimizationWorkBudget, mbh::MbhOptions, solve_problem_de, solve_problem_mbh,
        solve_problem_sqp, types::validate_result_payload,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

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

/// Aggregate termination of every solver run needed by an MGA family search.
///
/// This status is intentionally independent of whether any physically feasible
/// candidate was found. `Mixed` means different family assignments or
/// refinement stages ended for different reasons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaOptimizationTermination {
    Converged,
    MaxIterations,
    StepTooSmall,
    NumericalFailure,
    Stagnated,
    Mixed,
}

impl MgaOptimizationTermination {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Converged => "converged",
            Self::MaxIterations => "max_iterations",
            Self::StepTooSmall => "step_too_small",
            Self::NumericalFailure => "numerical_failure",
            Self::Stagnated => "stagnated",
            Self::Mixed => "mixed",
        }
    }

    pub const fn is_converged(self) -> bool {
        matches!(self, Self::Converged)
    }

    fn from_reason(reason: TerminationReason) -> Self {
        match reason {
            TerminationReason::Converged => Self::Converged,
            TerminationReason::MaxIterations => Self::MaxIterations,
            TerminationReason::StepTooSmall => Self::StepTooSmall,
            TerminationReason::NumericalFailure => Self::NumericalFailure,
            TerminationReason::Stagnated => Self::Stagnated,
        }
    }

    fn aggregate(reasons: &[TerminationReason]) -> LeibnizResult<Self> {
        let Some(first) = reasons.first().copied() else {
            return Err(LeibnizError::runtime(
                "MGA optimizer produced no solver termination status",
            ));
        };
        if reasons.iter().all(|reason| *reason == first) {
            Ok(Self::from_reason(first))
        } else {
            Ok(Self::Mixed)
        }
    }

    pub(crate) fn aggregate_statuses(statuses: &[Self]) -> LeibnizResult<Self> {
        let Some(first) = statuses.first().copied() else {
            return Err(LeibnizError::runtime(
                "MGA optimizer produced no aggregate termination status",
            ));
        };
        if statuses.iter().all(|status| *status == first) {
            Ok(first)
        } else {
            Ok(Self::Mixed)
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
            sqp_options: SqpOptions {
                max_iterations: 150,
                finite_diff_step: 1.0e-5,
                ..Default::default()
            },
            enable_sqp_refinement: false,
            sqp_refinement_count: 5,
            mbh_options: MbhOptions {
                stop: 5,
                max_hops: MbhOptions::default().max_hops,
                perturb: 0.01,
                constraint_tolerance: 1.0e-6,
                seed: 0,
            },
        }
    }
}

impl MgaAlgorithmOptions {
    pub fn validate(&self, problem: &MgaProblemDefinition) -> LeibnizResult<()> {
        MgaOperationPlan::for_problem(problem, self).map(|_| ())
    }

    /// Constraint tolerance used to decide which evaluated trajectories may
    /// be published as feasible. This is a property of the complete algorithm
    /// run and does not depend on whether an optional solver stage executes.
    fn publication_constraint_tolerance(&self) -> f64 {
        match self.kind {
            MgaAlgorithmKind::JdeSqp | MgaAlgorithmKind::Sqp => {
                self.sqp_options.constraint_tolerance
            }
            MgaAlgorithmKind::MbhSqp => self.mbh_options.constraint_tolerance,
        }
    }
}

/// Complete bounded shape of one MGA optimization operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct MgaOperationShape {
    n_legs: usize,
    n_variables: usize,
    n_inequality_constraints: usize,
}

impl MgaOperationShape {
    pub(crate) fn for_named_sequence(
        n_legs: usize,
        trajectory_model: MgaTrajectoryModel,
        mission_mode: MgaMissionMode,
        n_inequality_constraints: usize,
    ) -> LeibnizResult<Self> {
        let n_flybys = n_legs.saturating_sub(1);
        let turning_events = if matches!(mission_mode, MgaMissionMode::TimeToAus) {
            n_flybys.saturating_add(1)
        } else {
            n_flybys
        };
        let layout = match trajectory_model {
            MgaTrajectoryModel::Mga => MgaVariableLayout::new(trajectory_model, n_legs, 0, 0),
            MgaTrajectoryModel::Mgadsm => {
                MgaVariableLayout::new(trajectory_model, n_legs, turning_events, turning_events)
            }
        };
        Ok(Self {
            n_legs,
            n_variables: layout?.n_variables(),
            n_inequality_constraints,
        })
    }

    fn for_problem(problem: &MgaProblemDefinition) -> Self {
        Self {
            n_legs: problem.kernel.sequence.n_legs(),
            n_variables: problem.n_variables(),
            n_inequality_constraints: problem.constraints.n_inequality_constraints(),
        }
    }
}

/// Single authoritative preflight for family enumeration, solver work,
/// refinements, basin hops, and result materialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct MgaOperationPlan {
    family_assignment_count: usize,
    max_result_count: usize,
    solver_work_limit: usize,
}

impl MgaOperationPlan {
    pub(crate) fn preflight(
        shape: MgaOperationShape,
        options: &MgaAlgorithmOptions,
    ) -> LeibnizResult<Self> {
        let publication_tolerance = options.publication_constraint_tolerance();
        if !publication_tolerance.is_finite() || publication_tolerance < 0.0 {
            return Err(LeibnizError::validation(format!(
                "MGA publication constraint tolerance must be finite and nonnegative, got {publication_tolerance}"
            )));
        }
        if options.family_search.max_family_combinations == 0 {
            return Err(LeibnizError::validation(
                "MGA max_family_combinations must be positive",
            ));
        }
        if !options.family_search.allow_short_way && !options.family_search.allow_long_way {
            return Err(LeibnizError::validation(
                "MGA family search must enable short-way or long-way transfers",
            ));
        }
        let budget = TransferWorkBudget::default();
        budget.validate_recursion_depth("MGA sequence leg count", shape.n_legs)?;
        let enabled_path_count = usize::from(options.family_search.allow_short_way)
            + usize::from(options.family_search.allow_long_way);
        let enabled_branch_count = usize::from(options.family_search.allow_right_branch)
            + usize::from(options.family_search.allow_left_branch);
        let family_count = budget.checked_lambert_family_count(
            options.family_search.max_revolutions,
            enabled_path_count,
            enabled_branch_count,
        )?;
        let family_assignment_count = budget.checked_family_assignment_count(
            shape.n_legs,
            family_count,
            options.family_search.max_family_combinations,
        )?;
        budget.checked_family_assignment_work(
            shape.n_legs,
            family_count,
            options.family_search.max_family_combinations,
        )?;

        let (max_result_count, solver_work_limit) = match options.kind {
            MgaAlgorithmKind::JdeSqp => {
                if options.sqp_refinement_count == 0 {
                    return Err(LeibnizError::validation(
                        "MGA sqp_refinement_count must be positive",
                    ));
                }
                budget.validate_axis_count(
                    "MGA differential-evolution generation count",
                    options.de_options.generations,
                    1,
                )?;
                let population_size = options
                    .de_options
                    .validated_population_size_for_dimension(shape.n_variables)?;
                let de_work = OptimizationWorkBudget::default().de_work(
                    shape.n_variables,
                    population_size,
                    options.de_options.generations,
                )?;
                let de_work_units = budget.checked_solver_work(
                    "MGA differential-evolution solve",
                    &[
                        ("family assignment count", family_assignment_count),
                        ("evaluations per DE solve", de_work.evaluations()),
                    ],
                )?;
                let results_per_assignment = options.sqp_refinement_count.min(population_size);
                let max_result_count =
                    checked_result_count(budget, family_assignment_count, results_per_assignment)?;
                let refinement_work_units = if options.enable_sqp_refinement {
                    let sqp_work = options.sqp_options.work_for_problem(
                        shape.n_variables,
                        0,
                        shape.n_inequality_constraints,
                    )?;
                    budget.checked_solver_work(
                        "MGA SQP refinement work",
                        &[
                            ("family assignment count", family_assignment_count),
                            ("refinements per assignment", results_per_assignment),
                            ("evaluations per SQP solve", sqp_work.evaluations()),
                        ],
                    )?
                } else {
                    0
                };
                let total = checked_work_sum(
                    budget,
                    "MGA JDE/SQP aggregate solve",
                    &[de_work_units, refinement_work_units, max_result_count],
                )?;
                (max_result_count, total)
            }
            MgaAlgorithmKind::MbhSqp => {
                let sqp_solver = SqpSolver {
                    options: options.sqp_options.clone(),
                };
                let mbh_work = options.mbh_options.work_for_problem(
                    &sqp_solver,
                    shape.n_variables,
                    0,
                    shape.n_inequality_constraints,
                )?;
                let inner_work_units = budget.checked_solver_work(
                    "MGA MBH/SQP solve",
                    &[
                        ("family assignment count", family_assignment_count),
                        ("evaluations per MBH solve", mbh_work.evaluations()),
                    ],
                )?;
                let max_result_count = checked_result_count(budget, family_assignment_count, 1)?;
                let total = checked_work_sum(
                    budget,
                    "MGA MBH/SQP aggregate solve",
                    &[inner_work_units, max_result_count],
                )?;
                (max_result_count, total)
            }
            MgaAlgorithmKind::Sqp => {
                let sqp_work = options.sqp_options.work_for_problem(
                    shape.n_variables,
                    0,
                    shape.n_inequality_constraints,
                )?;
                let inner_work_units = budget.checked_solver_work(
                    "MGA SQP solve",
                    &[
                        ("family assignment count", family_assignment_count),
                        ("evaluations per SQP solve", sqp_work.evaluations()),
                    ],
                )?;
                let max_result_count = checked_result_count(budget, family_assignment_count, 1)?;
                let total = checked_work_sum(
                    budget,
                    "MGA SQP aggregate solve",
                    &[inner_work_units, max_result_count],
                )?;
                (max_result_count, total)
            }
        };

        Ok(Self {
            family_assignment_count,
            max_result_count,
            solver_work_limit,
        })
    }

    fn for_problem(
        problem: &MgaProblemDefinition,
        options: &MgaAlgorithmOptions,
    ) -> LeibnizResult<Self> {
        let plan = Self::preflight(MgaOperationShape::for_problem(problem), options)?;
        if matches!(options.kind, MgaAlgorithmKind::JdeSqp) {
            options
                .de_options
                .validated_population_size(&problem.flat_bounds())?;
        }
        Ok(plan)
    }

    pub(crate) const fn family_assignment_count(self) -> usize {
        self.family_assignment_count
    }

    pub(crate) const fn max_result_count(self) -> usize {
        self.max_result_count
    }

    const fn solver_work_limit(self) -> usize {
        self.solver_work_limit
    }
}

fn checked_result_count(
    budget: TransferWorkBudget,
    family_assignment_count: usize,
    results_per_assignment: usize,
) -> LeibnizResult<usize> {
    let result_count = family_assignment_count
        .checked_mul(results_per_assignment)
        .ok_or_else(|| LeibnizError::validation("MGA result-count arithmetic overflow"))?;
    budget.validate_result_count("MGA optimization result count", result_count)?;
    Ok(result_count)
}

fn checked_work_sum(
    budget: TransferWorkBudget,
    label: &str,
    terms: &[usize],
) -> LeibnizResult<usize> {
    let total = terms.iter().try_fold(0usize, |sum, term| {
        sum.checked_add(*term)
            .ok_or_else(|| LeibnizError::validation("MGA work-unit arithmetic overflow"))
    })?;
    budget.checked_solver_work(label, &[("aggregate solver work", total)])
}

#[derive(Debug, Clone)]
pub struct MgaOptimizationResult {
    pub results: Vec<MgaResult>,
    pub f_evals: usize,
    pub family_assignments_considered: usize,
    pub has_feasible_solution: bool,
    pub termination: MgaOptimizationTermination,
    /// Aggregate outer MBH stop across family assignments, or `None` for a
    /// non-MBH algorithm.
    pub mbh_outer_termination: Option<MgaOptimizationTermination>,
    /// Aggregate termination of the inner solve that produced each retained
    /// MBH incumbent, or `None` for a non-MBH algorithm.
    pub mbh_incumbent_termination: Option<MgaOptimizationTermination>,
    pub converged: bool,
    pub algorithm_used: String,
}

struct FamilyOptimization {
    results: Vec<MgaResult>,
    f_evals: usize,
    terminations: Vec<TerminationReason>,
    mbh_outer_termination: Option<TerminationReason>,
    mbh_incumbent_termination: Option<TerminationReason>,
}

/// Unconstrained DE view over MGA's explicitly feasibility-ranked objective.
///
/// Generic DE intentionally rejects constrained [`OptimizationProblem`]s. MGA
/// owns a separate global-search policy: physically valid candidates are
/// ranked lexicographically by constraint feasibility before objective value,
/// while the later SQP/refinement and result gates still consume the real
/// inequality surface from [`MgaProblemDefinition`].
struct MgaDeObjectiveView<'a> {
    problem: &'a MgaProblemDefinition,
}

impl MgaDeObjectiveView<'_> {
    fn rank_result(&self, result: &MgaResult) -> f64 {
        if !result.is_feasible() || validate_feasible_result(self.problem, result).is_err() {
            return 4.0;
        }
        let constraints = self.problem.constraints.values(result);
        if constraints.len() != self.problem.constraints.n_inequality_constraints() {
            return 4.0;
        }
        feasibility_rank(result.total_delta_v(), &constraints)
    }
}

fn feasibility_rank(objective: f64, constraints: &[f64]) -> f64 {
    if !objective.is_finite()
        || objective < 0.0
        || constraints.iter().any(|value| !value.is_finite())
    {
        return 4.0;
    }
    let violation = constraints.iter().map(|value| value.max(0.0)).sum::<f64>();
    if !violation.is_finite() {
        return 4.0;
    }
    if violation > 0.0 {
        return 2.0 + bounded_nonnegative_rank(violation);
    }
    bounded_nonnegative_rank(objective)
}

fn bounded_nonnegative_rank(value: f64) -> f64 {
    value / (1.0 + value)
}

impl OptimizationProblem for MgaDeObjectiveView<'_> {
    fn dimension(&self) -> usize {
        self.problem.n_variables()
    }

    fn bounds(&self) -> Vec<Bounds> {
        self.problem.flat_bounds()
    }

    fn initial_guess(&self) -> Vec<f64> {
        self.problem.initial_guess()
    }

    fn objective(&self, x: &[f64]) -> f64 {
        match self.problem.evaluate_flat(x) {
            Ok(result) => self.rank_result(&result),
            Err(_) => 4.0,
        }
    }
}

fn validate_optimizer_candidate(
    problem: &MgaProblemDefinition,
    result: &OptimizationResult,
    label: &str,
) -> LeibnizResult<()> {
    validate_result_payload(
        result,
        problem.n_variables(),
        0,
        problem.constraints.n_inequality_constraints(),
        &problem.flat_bounds(),
        label,
    )
}

struct EvaluatedCandidate {
    result: MgaResult,
    constraint_violation: f64,
}

fn evaluate_candidate(
    problem: &MgaProblemDefinition,
    x: &[f64],
    constraint_tolerance: f64,
) -> LeibnizResult<EvaluatedCandidate> {
    let mut result = problem.evaluate_flat(x)?;
    let physically_feasible = result.is_feasible();
    validate_feasible_result(problem, &result)?;
    let constraint_violation = if physically_feasible {
        candidate_constraint_violation(problem, &result, constraint_tolerance)?
    } else {
        f64::INFINITY
    };
    result.feasible = physically_feasible && constraint_violation == 0.0;
    Ok(EvaluatedCandidate {
        result,
        constraint_violation,
    })
}

#[cfg(test)]
fn candidate_satisfies_constraints(
    problem: &MgaProblemDefinition,
    result: &MgaResult,
    tolerance: f64,
) -> LeibnizResult<bool> {
    if !result.is_feasible() {
        return Ok(false);
    }
    Ok(candidate_constraint_violation(problem, result, tolerance)? == 0.0)
}

fn candidate_constraint_violation(
    problem: &MgaProblemDefinition,
    result: &MgaResult,
    tolerance: f64,
) -> LeibnizResult<f64> {
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(LeibnizError::validation(format!(
            "MGA constraint tolerance must be finite and nonnegative, got {tolerance}"
        )));
    }
    let constraints = problem.constraints.values(result);
    let expected = problem.constraints.n_inequality_constraints();
    if constraints.len() != expected {
        return Err(LeibnizError::dimension_mismatch(
            "MGA evaluated constraint vector",
            expected,
            constraints.len(),
        ));
    }
    if constraints.iter().any(|constraint| !constraint.is_finite()) {
        return Err(LeibnizError::runtime(
            "MGA evaluated constraint vector contains non-finite values",
        ));
    }
    constraints
        .iter()
        .filter(|constraint| **constraint > tolerance)
        .try_fold(0.0, |violation, constraint| {
            let next = violation + constraint;
            next.is_finite().then_some(next).ok_or_else(|| {
                LeibnizError::runtime("MGA aggregate constraint violation overflowed")
            })
        })
}

fn prefer_candidate(candidate: EvaluatedCandidate, incumbent: EvaluatedCandidate) -> MgaResult {
    match (
        candidate.result.is_feasible(),
        incumbent.result.is_feasible(),
    ) {
        (true, false) => candidate.result,
        (false, true) => incumbent.result,
        (false, false) if candidate.constraint_violation < incumbent.constraint_violation => {
            candidate.result
        }
        (true, true) if candidate.result.total_delta_v() < incumbent.result.total_delta_v() => {
            candidate.result
        }
        _ => incumbent.result,
    }
}

fn validate_feasible_result(
    problem: &MgaProblemDefinition,
    result: &MgaResult,
) -> LeibnizResult<()> {
    if !result.is_feasible() {
        return Ok(());
    }
    let n_legs = problem.kernel.n_legs();
    let n_flybys = problem.kernel.n_flybys();
    let expected_encounters = n_legs
        .checked_add(1)
        .ok_or_else(|| LeibnizError::runtime("MGA feasible-result encounter count overflows"))?;
    let expected_breakdown = problem
        .kernel
        .sequence
        .body_indices
        .len()
        .checked_add(1)
        .ok_or_else(|| LeibnizError::runtime("MGA feasible-result breakdown count overflows"))?;
    for (label, expected, actual) in [
        ("legs", n_legs, result.legs.len()),
        ("flybys", n_flybys, result.flybys.len()),
        (
            "encounter epochs",
            expected_encounters,
            result.encounter_epochs.len(),
        ),
        (
            "delta-v breakdown",
            expected_breakdown,
            result.dv_breakdown.len(),
        ),
        ("relative velocity", n_flybys, result.vrelin_vec.len()),
        ("decision TOF", n_legs, result.decision.tof.len()),
    ] {
        if actual != expected {
            return Err(LeibnizError::dimension_mismatch(
                format!("MGA feasible-result {label}"),
                expected,
                actual,
            ));
        }
    }

    let layout = problem.variable_layout();
    for (label, expected, actual) in [
        (
            "decision alpha",
            layout.n_alpha(),
            result.decision.alpha.len(),
        ),
        (
            "decision periapsis",
            layout.n_rp(),
            result.decision.rp.len(),
        ),
        (
            "decision gamma",
            layout.n_gamma(),
            result.decision.gamma.len(),
        ),
    ] {
        if actual != expected {
            return Err(LeibnizError::dimension_mismatch(
                format!("MGA feasible-result {label}"),
                expected,
                actual,
            ));
        }
    }

    let scalars = [
        result.total_dv,
        result.onboard_dv,
        result.departure_dv,
        result.arrival_dv,
        result.total_dsm_dv,
        result.total_flyby_dv,
        result.launch_vinf,
        result.c3_departure,
        result.v_inf_arrival,
        result.t0,
        result.decision.t0.raw(),
        result.decision.launch_vinf.raw(),
        result.decision.launch_dir_u,
        result.decision.launch_dir_v,
    ];
    let nested_values_are_finite = result
        .encounter_epochs
        .iter()
        .all(|value| value.is_finite())
        && result.dv_breakdown.iter().all(|value| value.is_finite())
        && result.vrelin_vec.iter().all(|value| value.is_finite())
        && result.departure_state.iter().all(|value| value.is_finite())
        && result.arrival_state.iter().all(|value| value.is_finite())
        && result.decision.tof.iter().all(|value| value.is_finite())
        && result.decision.alpha.iter().all(|value| value.is_finite())
        && result.decision.rp.iter().all(|value| value.is_finite())
        && result.decision.gamma.iter().all(|value| value.is_finite())
        && result.legs.iter().all(|leg| {
            [
                leg.departure_epoch,
                leg.arrival_epoch,
                leg.dsm_epoch,
                leg.tof_seconds,
                leg.alpha,
                leg.dsm_dv_mag,
            ]
            .iter()
            .all(|value| value.is_finite())
                && leg.departure_state.iter().all(|value| value.is_finite())
                && leg.dsm_state_pre.iter().all(|value| value.is_finite())
                && leg.dsm_state_post.iter().all(|value| value.is_finite())
                && leg.arrival_state.iter().all(|value| value.is_finite())
                && leg.v_inf_dep.iter().all(|value| value.is_finite())
                && leg.v_inf_arr.iter().all(|value| value.is_finite())
                && leg.dsm_delta_v.iter().all(|value| value.is_finite())
        })
        && result.flybys.iter().all(|flyby| {
            [
                flyby.epoch,
                flyby.periapsis_radius,
                flyby.gamma,
                flyby.delta_v,
                flyby.turning_angle,
                flyby.eccentricity,
                flyby.semi_major_axis,
                flyby.impact_parameter,
            ]
            .iter()
            .all(|value| value.is_finite())
                && flyby.body_state.iter().all(|value| value.is_finite())
                && flyby.v_inf_in.iter().all(|value| value.is_finite())
                && flyby.v_inf_out.iter().all(|value| value.is_finite())
        });
    let members_are_feasible = result.legs.iter().all(|leg| leg.feasible)
        && result.flybys.iter().all(|flyby| flyby.feasible);
    if scalars.iter().any(|value| !value.is_finite())
        || !nested_values_are_finite
        || !members_are_feasible
    {
        return Err(LeibnizError::runtime(
            "MGA feasible result contains invalid scalar, state, decision, or member-feasibility data",
        ));
    }
    Ok(())
}

fn optimize_family_with_jde_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
) -> LeibnizResult<FamilyOptimization> {
    // Candidate publication is an MGA result policy, not a side effect of
    // whether optional SQP refinement ran. Use one tolerance for the original
    // DE incumbent and any refined decision so an unchanged decision cannot
    // change feasibility when refinement is toggled.
    let publication_constraint_tolerance = options.publication_constraint_tolerance();
    let mut total_f_evals = 0usize;
    let de_problem = MgaDeObjectiveView { problem };
    let de_result = solve_problem_de(&de_problem, &options.de_options)?;
    total_f_evals = total_f_evals
        .checked_add(de_result.f_evals)
        .ok_or_else(|| LeibnizError::runtime("MGA optimizer evaluation count overflowed"))?;

    let k = options.sqp_refinement_count.min(de_result.population.len());
    let candidates = &de_result.population[..k];
    let mut results = Vec::with_capacity(candidates.len());
    let mut terminations = vec![de_result.termination];

    for candidate in candidates {
        let incumbent = evaluate_candidate(problem, candidate, publication_constraint_tolerance)?;
        if options.enable_sqp_refinement {
            let opt_result = solve_problem_sqp(problem, &options.sqp_options, Some(candidate))?;
            total_f_evals = total_f_evals
                .checked_add(opt_result.f_evals)
                .ok_or_else(|| {
                    LeibnizError::runtime("MGA optimizer evaluation count overflowed")
                })?;
            terminations.push(opt_result.termination);
            validate_optimizer_candidate(problem, &opt_result, "MGA SQP refinement")?;
            let refined =
                evaluate_candidate(problem, &opt_result.x, publication_constraint_tolerance)?;
            results.push(prefer_candidate(refined, incumbent));
        } else {
            results.push(incumbent.result);
        }
    }

    Ok(FamilyOptimization {
        results,
        f_evals: total_f_evals,
        terminations,
        mbh_outer_termination: None,
        mbh_incumbent_termination: None,
    })
}

fn optimize_family_with_mbh_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
) -> LeibnizResult<FamilyOptimization> {
    let sqp = SqpSolver {
        options: options.sqp_options.clone(),
    };
    let mbh_result = solve_problem_mbh(problem, &sqp, &options.mbh_options, None)?;
    if mbh_result.x.len() != problem.n_variables()
        || !mbh_result.f.is_finite()
        || !mbh_result.constraint_violation.is_finite()
        || mbh_result.constraint_violation < 0.0
        || mbh_result.x.iter().any(|value| !value.is_finite())
    {
        return Err(LeibnizError::runtime(
            "MGA MBH returned malformed best-candidate data",
        ));
    }
    let evaluated = evaluate_candidate(
        problem,
        &mbh_result.x,
        options.publication_constraint_tolerance(),
    )?;
    Ok(FamilyOptimization {
        results: vec![evaluated.result],
        f_evals: mbh_result.f_evals,
        terminations: vec![mbh_result.termination, mbh_result.incumbent_termination],
        mbh_outer_termination: Some(mbh_result.termination),
        mbh_incumbent_termination: Some(mbh_result.incumbent_termination),
    })
}

fn optimize_family_with_sqp(
    problem: &MgaProblemDefinition,
    options: &MgaAlgorithmOptions,
    x0: Option<&[f64]>,
) -> LeibnizResult<FamilyOptimization> {
    let opt_result = solve_problem_sqp(problem, &options.sqp_options, x0)?;
    let f_evals = opt_result.f_evals;
    validate_optimizer_candidate(problem, &opt_result, "MGA SQP solve")?;
    let evaluated = evaluate_candidate(
        problem,
        &opt_result.x,
        options.publication_constraint_tolerance(),
    )?;
    Ok(FamilyOptimization {
        results: vec![evaluated.result],
        f_evals,
        terminations: vec![opt_result.termination],
        mbh_outer_termination: None,
        mbh_incumbent_termination: None,
    })
}

pub fn optimize_problem_with_provider(
    problem: &MgaProblemDefinition,
    algorithm: &MgaAlgorithmOptions,
) -> LeibnizResult<MgaOptimizationResult> {
    let plan = MgaOperationPlan::for_problem(problem, algorithm)?;
    let leg_families = enumerate_leg_families(&algorithm.family_search)?;
    if leg_families.is_empty() {
        return Err(LeibnizError::validation(
            "MGA family search produced no Lambert families",
        ));
    }

    let family_assignments = enumerate_family_assignments(
        problem.kernel.sequence.n_legs(),
        &leg_families,
        algorithm.family_search.max_family_combinations,
    )?;
    if family_assignments.len() != plan.family_assignment_count() {
        return Err(LeibnizError::runtime(format!(
            "MGA family enumeration produced {} assignments after preflight planned {}",
            family_assignments.len(),
            plan.family_assignment_count()
        )));
    }

    let mut results = Vec::new();
    let mut total_f_evals = 0usize;
    let mut solver_terminations = Vec::new();
    let mut mbh_outer_terminations = Vec::new();
    let mut mbh_incumbent_terminations = Vec::new();

    for family_assignment in &family_assignments {
        let mut family_problem = problem.clone();
        family_problem.kernel.lambert_mode =
            MgaLambertMode::AssignedFamilies(family_assignment.clone());
        let mut family = match algorithm.kind {
            MgaAlgorithmKind::JdeSqp => optimize_family_with_jde_sqp(&family_problem, algorithm)?,
            MgaAlgorithmKind::MbhSqp => optimize_family_with_mbh_sqp(&family_problem, algorithm)?,
            MgaAlgorithmKind::Sqp => optimize_family_with_sqp(&family_problem, algorithm, None)?,
        };
        total_f_evals = total_f_evals.checked_add(family.f_evals).ok_or_else(|| {
            LeibnizError::runtime("MGA optimizer total evaluation count overflowed")
        })?;
        solver_terminations.append(&mut family.terminations);
        mbh_outer_terminations.extend(family.mbh_outer_termination);
        mbh_incumbent_terminations.extend(family.mbh_incumbent_termination);
        results.append(&mut family.results);
        if results.len() > plan.max_result_count() {
            return Err(LeibnizError::runtime(format!(
                "MGA optimizer produced {} results after preflight planned at most {}",
                results.len(),
                plan.max_result_count()
            )));
        }
    }

    if total_f_evals > plan.solver_work_limit() {
        return Err(LeibnizError::runtime(format!(
            "MGA optimizer reported {total_f_evals} objective-evaluation work units after preflight planned at most {}",
            plan.solver_work_limit()
        )));
    }

    results.sort_by(|a, b| match (a.is_feasible(), b.is_feasible()) {
        (true, false) => std::cmp::Ordering::Less,
        (false, true) => std::cmp::Ordering::Greater,
        _ => a.total_delta_v().total_cmp(&b.total_delta_v()),
    });

    let termination = MgaOptimizationTermination::aggregate(&solver_terminations)?;
    let mbh_outer_termination = (!mbh_outer_terminations.is_empty())
        .then(|| MgaOptimizationTermination::aggregate(&mbh_outer_terminations))
        .transpose()?;
    let mbh_incumbent_termination = (!mbh_incumbent_terminations.is_empty())
        .then(|| MgaOptimizationTermination::aggregate(&mbh_incumbent_terminations))
        .transpose()?;
    let has_feasible_solution = results.iter().any(MgaResult::is_feasible);
    Ok(MgaOptimizationResult {
        converged: termination.is_converged(),
        termination,
        mbh_outer_termination,
        mbh_incumbent_termination,
        has_feasible_solution,
        results,
        f_evals: total_f_evals,
        family_assignments_considered: family_assignments.len(),
        algorithm_used: algorithm.kind.as_str().to_string(),
    })
}

#[cfg(test)]
#[path = "optimize_tests.rs"]
mod tests;
