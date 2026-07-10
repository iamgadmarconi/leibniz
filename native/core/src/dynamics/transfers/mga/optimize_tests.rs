use super::{
    super::{
        bounds::MgaVariableBounds,
        domain::MgaOptimizeOptions,
        ephemeris::BodyEphemerisTable,
        family::{LambertFamily, enumerate_family_assignments, enumerate_leg_families},
        provider::{SharedStateProvider, TableStateProvider},
        sequence::SequenceSpec,
    },
    *,
};
use crate::{
    dynamics::transfers::{
        lambert::types::{MultiRevBranch, TransferPath},
        mga::{MgaConstraintDefinition, MgaProblemDefinition, MgaTrajectoryModel},
    },
    environment::bodies::BodyRegistryKey,
};

fn test_body(body_id: &str, mu: f64, radius_km: f64) -> BodyEphemerisTable {
    BodyEphemerisTable::new(
        BodyRegistryKey::new(body_id).expect("test body key must be valid"),
        mu,
        radius_km,
        250.0,
        vec![0.0, 1.0],
        vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        vec![0.0, 1.0, 0.0, 0.0, 1.0, 0.0],
    )
    .expect("synthetic ephemeris table must validate")
}

fn plain_mga_problem() -> MgaProblemDefinition {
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
    MgaProblemDefinition::new(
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
    .unwrap()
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
    })
    .expect("bounded family search should succeed");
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
    let assignments = enumerate_family_assignments(3, &families, 10)
        .expect("bounded family assignments should succeed");
    assert_eq!(assignments.len(), 10);
    assert!(assignments.iter().all(|assignment| assignment.len() == 3));
}

#[test]
fn plain_mga_problem_uses_timing_only_layout() {
    let problem = plain_mga_problem();
    assert_eq!(problem.n_variables(), 3, "expected t0 plus two TOFs");
    assert_eq!(problem.flat_bounds().len(), 3);
    assert_eq!(problem.initial_guess().len(), 3);
}

#[test]
fn h072_mga_rejects_invalid_decisions_and_optimizer_results() {
    let problem = plain_mga_problem();
    let x = problem.initial_guess();
    for invalid in [
        x[..x.len() - 1].to_vec(),
        {
            let mut extra = x.clone();
            extra.push(0.0);
            extra
        },
        {
            let mut nonfinite = x.clone();
            nonfinite[0] = f64::NAN;
            nonfinite
        },
        {
            let mut outside = x.clone();
            outside[0] = problem.flat_bounds()[0].upper + 1.0;
            outside
        },
    ] {
        assert!(problem.evaluate_flat(&invalid).is_err());
    }

    let failed = OptimizationResult {
        x: x.clone(),
        f: 0.0,
        constraints: vec![],
        iterations: 1,
        f_evals: 1,
        termination: TerminationReason::MaxIterations,
    };
    assert!(validate_optimizer_candidate(&problem, &failed, 1.0e-6, "H072 test").is_err());

    let malformed = OptimizationResult {
        termination: TerminationReason::Converged,
        x: vec![f64::NAN; problem.n_variables()],
        ..failed
    };
    assert!(validate_optimizer_candidate(&problem, &malformed, 1.0e-6, "H072 test").is_err());
}

#[test]
fn h072_optimizer_failure_cannot_be_upgraded_by_physical_feasibility() {
    let problem = plain_mga_problem();
    let mut physically_feasible = problem
        .evaluate_flat(&problem.initial_guess())
        .expect("the test decision has exact finite in-bound shape");
    physically_feasible.feasible = true;
    assert!(!candidate_establishes_convergence(
        false,
        &physically_feasible
    ));
    assert!(candidate_establishes_convergence(
        true,
        &physically_feasible
    ));

    let mut constrained_problem = problem.clone();
    constrained_problem.constraints.total_tof_bounds = Some([0.0, 1.0]);
    assert!(
        !candidate_satisfies_constraints(&constrained_problem, &physically_feasible, 0.0,)
            .expect("finite MGA constraints must be evaluable")
    );

    let options = MgaAlgorithmOptions {
        de_options: DeOptions {
            generations: 1,
            population_size: 6,
            xtol: 0.0,
            ftol: 0.0,
            seed: 17,
            ..Default::default()
        },
        enable_sqp_refinement: false,
        sqp_refinement_count: 2,
        ..Default::default()
    };
    let outcome = optimize_family_with_jde_sqp(&problem, &options)
        .expect("a finite DE run that reaches its limit should remain reportable");
    assert!(outcome.results.is_empty());
    assert!(!outcome.has_converged_feasible);
    assert!(outcome.f_evals > 0);
}

#[test]
fn constrained_jde_uses_explicit_feasibility_ranked_mga_view() {
    let feasible_rank = feasibility_rank(10.0, &[-1.0, 0.0]);
    let infeasible_rank = feasibility_rank(0.1, &[1.0, -1.0]);

    assert!((0.0..=1.0).contains(&feasible_rank));
    assert!((2.0..3.0).contains(&infeasible_rank));
    assert!(feasible_rank < infeasible_rank);

    let mut infeasible_problem = plain_mga_problem();
    infeasible_problem.constraints.total_tof_bounds = Some([1.0e9, f64::INFINITY]);
    let infeasible_view = MgaDeObjectiveView {
        problem: &infeasible_problem,
    };

    let options = DeOptions {
        generations: 1,
        population_size: 6,
        seed: 17,
        ..Default::default()
    };
    assert!(
        solve_problem_de(&infeasible_problem, &options)
            .expect_err("generic DE must continue rejecting constrained problems")
            .to_string()
            .contains("raw objective solver cannot solve a constrained")
    );
    solve_problem_de(&infeasible_view, &options)
        .expect("the explicit unconstrained MGA DE view must pass generic preflight");
}

#[test]
fn constrained_jde_reports_impossible_constraint_candidates_as_infeasible() {
    let mut problem = plain_mga_problem();
    problem.constraints.total_tof_bounds = Some([0.0, 1.0]);
    let options = MgaAlgorithmOptions {
        de_options: DeOptions {
            generations: 1,
            population_size: 6,
            xtol: 1.0e100,
            ftol: 1.0e100,
            seed: 17,
            ..Default::default()
        },
        enable_sqp_refinement: false,
        sqp_refinement_count: 2,
        ..Default::default()
    };

    let outcome = optimize_family_with_jde_sqp(&problem, &options)
        .expect("constrained MGA JDE must use its explicit feasibility-ranked view");
    assert!(!outcome.results.is_empty());
    assert!(outcome.results.iter().all(|result| !result.is_feasible()));
    assert!(!outcome.has_converged_feasible);
}

#[test]
fn h070_h072_algorithm_options_are_validated_without_clamping() {
    let problem = plain_mga_problem();
    let invalid_options = [
        MgaAlgorithmOptions {
            family_search: MgaFamilySearchOptions {
                max_family_combinations: 0,
                ..Default::default()
            },
            ..Default::default()
        },
        MgaAlgorithmOptions {
            de_options: DeOptions {
                variant: 10,
                population_size: 5,
                ..Default::default()
            },
            ..Default::default()
        },
        MgaAlgorithmOptions {
            kind: MgaAlgorithmKind::Sqp,
            sqp_options: SqpOptions {
                max_iterations: 0,
                ..Default::default()
            },
            ..Default::default()
        },
    ];
    for options in invalid_options {
        assert!(options.validate(&problem).is_err());
    }

    let families = enumerate_leg_families(&MgaFamilySearchOptions::default())
        .expect("default family search should succeed");
    assert!(
        enumerate_family_assignments(2, &families, 0)
            .expect("zero assignment limit should remain an empty result")
            .is_empty()
    );
}

#[test]
fn mga_operation_plan_has_exact_bounded_default_work_and_results() {
    let problem = plain_mga_problem();
    let plan = MgaOperationPlan::for_problem(&problem, &MgaAlgorithmOptions::default())
        .expect("the bounded default MGA operation must preflight");

    assert_eq!(
        (
            plan.family_assignment_count(),
            plan.max_result_count(),
            plan.solver_evaluation_limit(),
        ),
        (1, 5, 22_550),
    );
}

#[test]
fn mga_operation_plan_rejects_unbounded_mbh_inner_solve_work() {
    let shape = MgaOperationShape::for_named_sequence(
        1,
        MgaTrajectoryModel::Mga,
        MgaMissionMode::Rendezvous,
        0,
    )
    .unwrap();
    let options = MgaAlgorithmOptions {
        kind: MgaAlgorithmKind::MbhSqp,
        sqp_options: SqpOptions {
            max_iterations: 1,
            max_line_search_steps: 1,
            ..Default::default()
        },
        mbh_options: MbhOptions {
            max_hops: 5_000_000,
            ..Default::default()
        },
        ..Default::default()
    };

    let error = MgaOperationPlan::preflight(shape, &options)
        .expect_err("MBH hops times inner-SQP work must be bounded before execution");
    assert!(
        error
            .to_string()
            .contains("monotonic basin hopping max_hops")
    );
}

#[test]
fn mga_operation_plan_rejects_unbounded_jde_sqp_refinement_work() {
    let shape = MgaOperationShape::for_named_sequence(
        1,
        MgaTrajectoryModel::Mga,
        MgaMissionMode::Rendezvous,
        0,
    )
    .unwrap();
    let options = MgaAlgorithmOptions {
        de_options: DeOptions {
            generations: 1,
            population_size: 6,
            ..Default::default()
        },
        enable_sqp_refinement: true,
        sqp_refinement_count: 1,
        sqp_options: SqpOptions {
            max_iterations: 10_000_000,
            max_line_search_steps: 1,
            ..Default::default()
        },
        ..Default::default()
    };

    let error = MgaOperationPlan::preflight(shape, &options)
        .expect_err("JDE refinement count times SQP work must be bounded before execution");
    assert!(error.to_string().contains("SQP iteration count"));
}

#[test]
fn mga_operation_plan_rejects_unbounded_sqp_family_assignment_work() {
    let shape = MgaOperationShape::for_named_sequence(
        7,
        MgaTrajectoryModel::Mga,
        MgaMissionMode::Rendezvous,
        0,
    )
    .unwrap();
    let options = MgaAlgorithmOptions {
        kind: MgaAlgorithmKind::Sqp,
        family_search: MgaFamilySearchOptions {
            max_revolutions: 1,
            allow_short_way: true,
            allow_long_way: true,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 20_000,
        },
        sqp_options: SqpOptions {
            max_iterations: 60,
            ..Default::default()
        },
        ..Default::default()
    };

    let error = MgaOperationPlan::preflight(shape, &options)
        .expect_err("family assignments times per-SQP work must be bounded before execution");
    assert!(error.to_string().contains("MGA SQP solve"));
}

#[test]
fn mga_operation_plan_rejects_unbounded_jde_result_materialization() {
    let shape = MgaOperationShape::for_named_sequence(
        7,
        MgaTrajectoryModel::Mga,
        MgaMissionMode::Rendezvous,
        0,
    )
    .unwrap();
    let options = MgaAlgorithmOptions {
        family_search: MgaFamilySearchOptions {
            max_revolutions: 1,
            allow_short_way: true,
            allow_long_way: true,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 100_000,
        },
        de_options: DeOptions {
            generations: 1,
            population_size: 6,
            ..Default::default()
        },
        enable_sqp_refinement: false,
        sqp_refinement_count: 2,
        ..Default::default()
    };

    let error = MgaOperationPlan::preflight(shape, &options)
        .expect_err("JDE results per assignment must respect the result ceiling");
    assert!(error.to_string().contains("result count"));
}
