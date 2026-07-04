//! M7 batch AOCS simulation sweep integration tests.
//!
//! OWNER: adcs-batch-service. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! MILESTONE KEY invariant (tolerance 0): a seed sweep run through
//! [`BatchAocsSimulationService`] is bit-identical across repeated runs and
//! across thread counts (`Some(1)`, `Some(2)`, `None`), and each sweep item
//! is bit-identical to the same request run alone through
//! [`AocsSimulationService::simulate`]. This holds because the simulation
//! service takes no `Context` and shares no mutable state: each request
//! carries its own master seed and all RNG substreams derive from it via
//! `math/rng.rs`.

use native_core::{
    adcs::{
        AdcsBatchItemResult, AocsEnvironmentSpec, AocsSimulationRequest, AocsSimulationResponse,
        AocsSimulationService, BatchAocsSimulationResponse, BatchAocsSimulationService,
        ControllerConfig, EstimatorConfig, GuidanceModeConfig, MAX_ADCS_BATCH_SIZE, ModeTimeline,
        ModeTimelineEntry, PdGains, SensorSuiteSpec, WheelAllocatorConfig,
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    math::numerics::quaternion::QUAT_IDENTITY,
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
};

// ---------------------------------------------------------------------------
// Shared fixture (plan-frozen M7 batch scenario)
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;

/// Attitude-only rigid body: inertia diag [10, 10, 8] kg*m^2, three
/// body-axis wheels (0.2 N*m, 50 N*m*s, 0.05 kg*m^2), Kepler reference
/// orbit, identity inertial hold, quaternion-feedback PD, 10 ticks at
/// 1.0 s.
fn fixture_request(seed: u64) -> AocsSimulationRequest {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds");
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let actuators = ActuatorSuiteSpec {
        reaction_wheels: axes
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect(),
        magnetorquers: Vec::new(),
        magnetic_field: None,
        rcs: None,
        cmgs: Vec::new(),
    };
    AocsSimulationRequest {
        rigid_body: RigidBodySpec {
            mass_properties,
            layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
            torques: Vec::new(),
            reference_orbit: Some(ReferenceOrbit::Kepler {
                mu_km3_s2: MU_EARTH_KM3_S2,
                r0_km: [7000.0, 0.0, 0.0],
                v0_km_s: [0.0, 7.546053, 0.0],
            }),
            actuators: Some(actuators),
        },
        q0_bi: QUAT_IDENTITY,
        omega0_b_rad_s: [0.01, -0.005, 0.02],
        wheel_momenta0_nms: vec![0.0; 3],
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 10,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance: ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])
        .expect("timeline builds"),
        controller: ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.02, 0.02, 0.016],
                kd_nms_per_rad: [0.4, 0.4, 0.32],
            },
        },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        integrator: AocsSimulationRequest::default_integrator(),
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        coupled: None,
        seed,
    }
}

// ---------------------------------------------------------------------------
// Bit-identity helpers (tolerance 0: compare via f64::to_bits)
// ---------------------------------------------------------------------------

fn assert_bits_eq_f64(a: &[f64], b: &[f64], channel: &str, item: usize) {
    assert_eq!(a.len(), b.len(), "item {item}: {channel} length mismatch");
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "item {item}: {channel}[{i}] differs: {x} vs {y}",
        );
    }
}

fn assert_bits_eq_quat(a: &[[f64; 4]], b: &[[f64; 4]], channel: &str, item: usize) {
    assert_eq!(a.len(), b.len(), "item {item}: {channel} length mismatch");
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        for k in 0..4 {
            assert_eq!(
                x[k].to_bits(),
                y[k].to_bits(),
                "item {item}: {channel}[{i}][{k}] differs",
            );
        }
    }
}

fn assert_bits_eq_vec3(a: &[[f64; 3]], b: &[[f64; 3]], channel: &str, item: usize) {
    assert_eq!(a.len(), b.len(), "item {item}: {channel} length mismatch");
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        for k in 0..3 {
            assert_eq!(
                x[k].to_bits(),
                y[k].to_bits(),
                "item {item}: {channel}[{i}][{k}] differs",
            );
        }
    }
}

/// Assert two simulation responses are bit-identical on every telemetry
/// channel and on the final flat state (the MILESTONE KEY tolerance-0
/// comparison).
fn assert_responses_bit_identical(
    a: &AocsSimulationResponse,
    b: &AocsSimulationResponse,
    item: usize,
) {
    let ta = &a.telemetry;
    let tb = &b.telemetry;
    assert_bits_eq_f64(&ta.times_s, &tb.times_s, "times_s", item);
    assert_bits_eq_quat(&ta.q_true_bi, &tb.q_true_bi, "q_true_bi", item);
    assert_bits_eq_quat(&ta.q_ref_bi, &tb.q_ref_bi, "q_ref_bi", item);
    assert_bits_eq_vec3(
        &ta.omega_true_b_rad_s,
        &tb.omega_true_b_rad_s,
        "omega_true_b_rad_s",
        item,
    );
    assert_bits_eq_vec3(
        &ta.torque_cmd_b_nm,
        &tb.torque_cmd_b_nm,
        "torque_cmd_b_nm",
        item,
    );
    assert_bits_eq_vec3(
        &ta.torque_achieved_b_nm,
        &tb.torque_achieved_b_nm,
        "torque_achieved_b_nm",
        item,
    );
    assert_bits_eq_f64(
        &ta.wheel_momentum_nms,
        &tb.wheel_momentum_nms,
        "wheel_momentum_nms",
        item,
    );
    assert_bits_eq_f64(
        &ta.wheel_torque_nm,
        &tb.wheel_torque_nm,
        "wheel_torque_nm",
        item,
    );
    assert_bits_eq_f64(
        &a.final_state_flat,
        &b.final_state_flat,
        "final_state_flat",
        item,
    );
}

fn expect_ok(result: &AdcsBatchItemResult, item: usize) -> &AocsSimulationResponse {
    match result {
        AdcsBatchItemResult::Ok(response) => response,
        AdcsBatchItemResult::Err(error) => panic!("item {item} failed: {error}"),
    }
}

fn run_batch(seeds: &[u64], max_threads: Option<usize>) -> BatchAocsSimulationResponse {
    BatchAocsSimulationService::run_with_parallelism(
        seeds.iter().map(|&seed| fixture_request(seed)).collect(),
        max_threads,
    )
    .expect("batch succeeds")
}

// ---------------------------------------------------------------------------
// 1. MILESTONE KEY: sweep determinism, tolerance 0
// ---------------------------------------------------------------------------

#[test]
fn milestone_key_seed_sweep_is_bit_identical_across_runs_and_thread_counts() {
    let seeds = [1_u64, 2, 3, 4];

    // Same batch run twice via run(): every pair of Ok responses must be
    // bit-identical on every telemetry channel and the final state.
    let first =
        BatchAocsSimulationService::run(seeds.iter().map(|&seed| fixture_request(seed)).collect())
            .expect("first run succeeds");
    let second =
        BatchAocsSimulationService::run(seeds.iter().map(|&seed| fixture_request(seed)).collect())
            .expect("second run succeeds");
    assert_eq!(first.results.len(), seeds.len());
    assert_eq!(second.results.len(), seeds.len());
    for item in 0..seeds.len() {
        assert_responses_bit_identical(
            expect_ok(&first.results[item], item),
            expect_ok(&second.results[item], item),
            item,
        );
    }

    // Parallel equals sequential exactly: Some(1) vs None per-item
    // bit-identity.
    let sequential = run_batch(&seeds, Some(1));
    let parallel = run_batch(&seeds, None);
    assert_eq!(sequential.results.len(), seeds.len());
    assert_eq!(parallel.results.len(), seeds.len());
    for item in 0..seeds.len() {
        assert_responses_bit_identical(
            expect_ok(&sequential.results[item], item),
            expect_ok(&parallel.results[item], item),
            item,
        );
    }
}

// ---------------------------------------------------------------------------
// 2. Order preservation
// ---------------------------------------------------------------------------

#[test]
fn results_preserve_input_order() {
    let seeds = [11_u64, 22, 33];
    let resp = run_batch(&seeds, None);
    assert_eq!(resp.results.len(), seeds.len());
    for (k, &seed) in seeds.iter().enumerate() {
        assert_eq!(
            expect_ok(&resp.results[k], k).seed,
            seed,
            "results[{k}] must map back to the {k}-th request seed",
        );
    }
}

// ---------------------------------------------------------------------------
// 3. Failure isolation
// ---------------------------------------------------------------------------

#[test]
fn per_item_failures_are_captured_without_aborting_the_batch() {
    let mut invalid = fixture_request(2);
    invalid.tick_count = 0; // rejected by request validation

    let resp =
        BatchAocsSimulationService::run(vec![fixture_request(1), invalid, fixture_request(3)])
            .expect("batch run itself succeeds");

    assert_eq!(resp.results.len(), 3);
    assert!(resp.results[0].is_ok(), "item 0 must succeed");
    assert!(
        matches!(
            resp.results[1],
            AdcsBatchItemResult::Err(LeibnizError::Validation(_))
        ),
        "item 1 must be a captured validation error",
    );
    assert!(resp.results[2].is_ok(), "item 2 must succeed");
    assert_eq!(resp.success_count(), 2);
    assert_eq!(resp.failure_count(), 1);
}

// ---------------------------------------------------------------------------
// 4. Empty batch
// ---------------------------------------------------------------------------

#[test]
fn empty_batch_returns_empty_results() {
    let resp = BatchAocsSimulationService::run(Vec::new()).expect("empty batch succeeds");
    assert!(resp.results.is_empty());
    assert_eq!(resp.success_count(), 0);
    assert_eq!(resp.failure_count(), 0);
}

// ---------------------------------------------------------------------------
// 5. Oversize batch
// ---------------------------------------------------------------------------

#[test]
fn oversize_batch_is_rejected_with_the_limit_in_the_message() {
    let request = fixture_request(1);
    let requests: Vec<AocsSimulationRequest> = (0..MAX_ADCS_BATCH_SIZE + 1)
        .map(|_| request.clone())
        .collect();
    let err = BatchAocsSimulationService::run(requests).expect_err("oversized batch must fail");
    assert!(matches!(err, LeibnizError::Validation(_)));
    let message = err.to_string();
    assert!(
        message.contains(&MAX_ADCS_BATCH_SIZE.to_string()),
        "error must name the limit {MAX_ADCS_BATCH_SIZE}: {message}",
    );
}

// ---------------------------------------------------------------------------
// 6. Thread configuration
// ---------------------------------------------------------------------------

#[test]
fn bounded_pool_matches_sequential_and_zero_threads_is_rejected() {
    let seeds = [5_u64, 6, 7];
    let one = run_batch(&seeds, Some(1));
    let two = run_batch(&seeds, Some(2));
    assert_eq!(one.results.len(), two.results.len());
    for item in 0..seeds.len() {
        assert_responses_bit_identical(
            expect_ok(&one.results[item], item),
            expect_ok(&two.results[item], item),
            item,
        );
    }

    let err = BatchAocsSimulationService::run_with_parallelism(vec![fixture_request(1)], Some(0))
        .expect_err("Some(0) must fail");
    assert!(matches!(err, LeibnizError::Validation(_)));
    assert!(
        err.to_string().contains("max_threads"),
        "error must name max_threads: {err}",
    );
}

// ---------------------------------------------------------------------------
// 7. Sweep-vs-single equivalence
// ---------------------------------------------------------------------------

#[test]
fn sweep_items_are_bit_identical_to_single_simulations() {
    let seeds = [101_u64, 202, 303];
    let batch = run_batch(&seeds, None);
    assert_eq!(batch.results.len(), seeds.len());
    for (k, &seed) in seeds.iter().enumerate() {
        let single = AocsSimulationService::simulate(fixture_request(seed))
            .expect("single simulation succeeds");
        assert_responses_bit_identical(expect_ok(&batch.results[k], k), &single, k);
    }
}
