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
use crate::dynamics::transfers::{
    lambert::types::{MultiRevBranch, TransferPath},
    mga::{MgaConstraintDefinition, MgaProblemDefinition, MgaTrajectoryModel},
};

fn test_body(body_id: &str, mu: f64, radius_km: f64) -> BodyEphemerisTable {
    BodyEphemerisTable {
        body_id: body_id.to_string(),
        mu,
        radius_km,
        soi_radius_km: radius_km * 100.0,
        min_flyby_altitude_km: 250.0,
        times: vec![0.0, 1.0],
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
