use super::{
    super::{
        domain::MgaMissionMode,
        ephemeris::BodyEphemerisTable,
        family::MgaLambertMode,
        problem::{MgaEvaluationWorkspace, MgaKernelProblem},
        variables::MgaVariables,
    },
    *,
};
use crate::{
    dynamics::transfers::{
        lambert::types::{MultiRevBranch, TransferPath},
        mga::{
            LambertFamily, MgaOptimizeOptions, MgaTrajectoryModel, SequenceSpec, TableStateProvider,
        },
    },
    environment::bodies::BodyRegistryKey,
    math::numerics::math::norm3,
    runtime::units::{EpochS, PeriapsisRadiusKm, TimeOfFlightS, VelocityKmS},
};

const DAY: f64 = 86_400.0;
const MU_SUN: f64 = 132_712_440_041.94;

fn circular_table(
    body_id: &str,
    semi_major_axis_km: f64,
    phase_rad: f64,
    mu_body: f64,
    radius_km: f64,
    min_flyby_altitude_km: f64,
) -> BodyEphemerisTable {
    let n_samples = 600usize;
    let t_end = 600.0 * DAY;
    let omega = (MU_SUN / semi_major_axis_km.powi(3)).sqrt();
    let mut times = Vec::with_capacity(n_samples);
    let mut positions = Vec::with_capacity(n_samples * 3);
    let mut velocities = Vec::with_capacity(n_samples * 3);

    for idx in 0..n_samples {
        let t = t_end * idx as f64 / (n_samples - 1) as f64;
        let theta = phase_rad + omega * t;
        let v = (MU_SUN / semi_major_axis_km).sqrt();
        times.push(t);
        positions.extend_from_slice(&[
            semi_major_axis_km * theta.cos(),
            semi_major_axis_km * theta.sin(),
            0.0,
        ]);
        velocities.extend_from_slice(&[-v * theta.sin(), v * theta.cos(), 0.0]);
    }

    BodyEphemerisTable::new(
        BodyRegistryKey::new(body_id).expect("test body key must be valid"),
        mu_body,
        radius_km,
        min_flyby_altitude_km,
        times,
        positions,
        velocities,
    )
    .expect("synthetic ephemeris table must validate")
}

fn test_ephemeris() -> Vec<BodyEphemerisTable> {
    vec![
        circular_table(
            "earth",
            149_597_870.7,
            0.1,
            398_600.435507,
            6_378.1363,
            250.0,
        ),
        circular_table("venus", 108_208_000.0, 0.9, 324_858.592, 6_051.8, 250.0),
        circular_table("mars", 227_939_200.0, 1.8, 42_828.375214, 3_396.19, 250.0),
    ]
}

#[test]
fn unpowered_flyby_preserves_vinf_in_full_model() {
    let ephemeris = test_ephemeris();
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 1, 2],
    };
    let vars = MgaVariables {
        t0: EpochS::new(20.0 * DAY),
        launch_vinf: VelocityKmS::new(3.5),
        launch_dir_u: 0.25,
        launch_dir_v: 0.65,
        tof: vec![
            TimeOfFlightS::new(130.0 * DAY),
            TimeOfFlightS::new(240.0 * DAY),
        ],
        alpha: vec![0.35, 0.5],
        rp: vec![PeriapsisRadiusKm::new(7_500.0)],
        gamma: vec![0.45],
    };
    let kernel = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&kernel);
    let result = evaluate(&vars, &kernel, &provider, &mut workspace, None);
    assert!(result.feasible, "trajectory should be feasible");
    assert_eq!(result.flybys.len(), 1);
    let flyby = &result.flybys[0];
    assert!(
        (norm3(flyby.v_inf_in) - norm3(flyby.v_inf_out)).abs() < 1.0e-8,
        "expected |v_inf_in| ~= |v_inf_out|, got {} vs {}",
        norm3(flyby.v_inf_in),
        norm3(flyby.v_inf_out),
    );
}

#[test]
fn total_mode_adds_launch_vinf_to_objective() {
    let ephemeris = test_ephemeris();
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 2],
    };
    let vars = MgaVariables {
        t0: EpochS::new(15.0 * DAY),
        launch_vinf: VelocityKmS::new(2.8),
        launch_dir_u: 0.15,
        launch_dir_v: 0.55,
        tof: vec![TimeOfFlightS::new(250.0 * DAY)],
        alpha: vec![0.45],
        rp: vec![],
        gamma: vec![],
    };
    let insertion_problem = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        }]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::OrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };
    let total_problem = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        }]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };

    let mut insertion_workspace = MgaEvaluationWorkspace::for_problem(&insertion_problem);
    let insertion = evaluate(
        &vars,
        &insertion_problem,
        &provider,
        &mut insertion_workspace,
        None,
    );
    let mut total_workspace = MgaEvaluationWorkspace::for_problem(&total_problem);
    let total = evaluate(&vars, &total_problem, &provider, &mut total_workspace, None);

    assert!(
        insertion.feasible && total.feasible,
        "both mission modes should evaluate"
    );
    assert!(
        ((total.total_dv - insertion.total_dv) - vars.launch_vinf.raw()).abs() < 1.0e-8,
        "expected total-mode objective to add launch v_inf",
    );
    assert!((total.onboard_dv - insertion.onboard_dv).abs() < 1.0e-8);
}

#[test]
fn asteroid_target_mode_uses_rendezvous_arrival_cost() {
    let mut ephemeris = test_ephemeris();
    ephemeris.push(circular_table(
        "ast_433",
        240_000_000.0,
        2.2,
        0.0004463,
        9.0,
        5.0,
    ));
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 3],
    };
    let vars = MgaVariables {
        t0: EpochS::new(18.0 * DAY),
        launch_vinf: VelocityKmS::new(2.2),
        launch_dir_u: 0.2,
        launch_dir_v: 0.4,
        tof: vec![TimeOfFlightS::new(280.0 * DAY)],
        alpha: vec![0.55],
        rp: vec![],
        gamma: vec![],
    };
    let problem = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        }]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::AsteroidTarget,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
    let result = evaluate(&vars, &problem, &provider, &mut workspace, None);

    assert!(
        result.feasible,
        "asteroid target trajectory should be feasible"
    );
    assert!(
        (result.arrival_dv - result.v_inf_arrival).abs() < 1.0e-8,
        "asteroid target arrival cost should equal rendezvous speed",
    );
}

#[test]
fn dv_breakdown_starts_with_launch_vinf() {
    let ephemeris = test_ephemeris();
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 1, 2],
    };
    let vars = MgaVariables {
        t0: EpochS::new(20.0 * DAY),
        launch_vinf: VelocityKmS::new(3.1),
        launch_dir_u: 0.2,
        launch_dir_v: 0.6,
        tof: vec![
            TimeOfFlightS::new(110.0 * DAY),
            TimeOfFlightS::new(210.0 * DAY),
        ],
        alpha: vec![0.3, 0.4],
        rp: vec![PeriapsisRadiusKm::new(7_500.0)],
        gamma: vec![0.25],
    };
    let problem = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
    let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
    assert!(result.feasible);
    assert_eq!(result.dv_breakdown.len(), sequence.body_indices.len() + 1);
    assert!((result.dv_breakdown[0] - vars.launch_vinf.raw()).abs() < 1.0e-12);
}

#[test]
fn workspace_tracks_vrelin_per_flyby() {
    let ephemeris = test_ephemeris();
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 1, 2],
    };
    let vars = MgaVariables {
        t0: EpochS::new(20.0 * DAY),
        launch_vinf: VelocityKmS::new(3.4),
        launch_dir_u: 0.22,
        launch_dir_v: 0.62,
        tof: vec![
            TimeOfFlightS::new(120.0 * DAY),
            TimeOfFlightS::new(220.0 * DAY),
        ],
        alpha: vec![0.33, 0.44],
        rp: vec![PeriapsisRadiusKm::new(8_000.0)],
        gamma: vec![0.3],
    };
    let problem = MgaKernelProblem {
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
    let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
    assert!(result.feasible);
    assert_eq!(result.vrelin_vec.len(), 1);
    assert!(result.vrelin_vec[0] > 0.0);
}

#[test]
fn time2aus_mode_evaluates_with_terminal_flyby_variables() {
    let mut ephemeris = test_ephemeris();
    ephemeris.push(circular_table(
        "jupiter",
        778_547_200.0,
        2.4,
        126_686_531.9003704,
        71_492.0,
        500.0,
    ));
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 0, 3],
    };
    let vars = MgaVariables {
        t0: EpochS::new(12.0 * DAY),
        launch_vinf: VelocityKmS::new(2.5),
        launch_dir_u: 0.2,
        launch_dir_v: 0.55,
        tof: vec![
            TimeOfFlightS::new(160.0 * DAY),
            TimeOfFlightS::new(320.0 * DAY),
        ],
        alpha: vec![0.35, 0.45],
        rp: vec![
            PeriapsisRadiusKm::new(7_200.0),
            PeriapsisRadiusKm::new(80_000.0),
        ],
        gamma: vec![0.2, 0.1],
    };
    let problem = MgaKernelProblem {
        time_to_aus: Some(super::super::problem::MgaTimeToAusConfig {
            au_distance: 10.0,
            dv_total_limit: 10.0,
            dv_onboard_limit: 5.0,
        }),
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TimeToAus,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
    let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
    assert!(result.feasible);
    assert!(result.total_dv.is_finite());
}

#[test]
fn plain_mga_evaluates_without_dsm_variables() {
    let ephemeris = test_ephemeris();
    let provider = TableStateProvider::new(ephemeris.clone());
    let sequence = SequenceSpec {
        body_indices: vec![0, 1, 2],
    };
    let vars = MgaVariables {
        t0: EpochS::new(20.0 * DAY),
        launch_vinf: VelocityKmS::new(0.0),
        launch_dir_u: 0.0,
        launch_dir_v: 0.0,
        tof: vec![
            TimeOfFlightS::new(120.0 * DAY),
            TimeOfFlightS::new(220.0 * DAY),
        ],
        alpha: vec![],
        rp: vec![],
        gamma: vec![],
    };
    let problem = MgaKernelProblem {
        trajectory_model: MgaTrajectoryModel::Mga,
        lambert_mode: MgaLambertMode::AssignedFamilies(vec![
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
            LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            },
        ]),
        ..(
            sequence.clone(),
            MgaOptimizeOptions {
                trajectory_model: MgaTrajectoryModel::Mga,
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
        )
            .into()
    };
    let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
    let result = evaluate(&vars, &problem, &provider, &mut workspace, Some(10.0));
    assert!(result.feasible);
    assert_eq!(result.trajectory_model, MgaTrajectoryModel::Mga);
    assert_eq!(result.total_dsm_dv, 0.0);
    assert!(result.total_flyby_dv >= 0.0);
    assert_eq!(result.flybys.len(), 1);
    assert_eq!(result.flybys[0].delta_v, result.total_flyby_dv);
}
