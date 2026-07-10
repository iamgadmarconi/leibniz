//! K7 barrier-snapshot performance benchmark + always-on correctness pin.
//!
//! WHAT THIS FILE ACTUALLY ENFORCES: determinism/bit-identity is CI-enforced
//! on every default-mode run (`sequential_and_parallel_bit_identical_at_scale`,
//! `replay_is_bit_identical_at_scale`). The PERFORMANCE claim is weaker:
//! parity within 10%, not a speedup — the parity gate runs only under
//! `LEIBNIZ_BENCH_STRICT=1`, against hardcoded baselines valid on one
//! benchmark machine, and the recorded matched-lineage medians put POST-K7
//! ~1.7% SLOWER than PRE-K7 (integrator-dominated workload; record below).
//!
//! Baseline record (median of 5 timed `Simulation::run` calls after 1
//! warm-up per mode, dev profile, benchmark machine, 6P+12E cores).
//!
//!   MATCHED LINEAGE COMPARISON (2026-07-08): THIS harness was run against
//!   the PRE-K7 kernel at commit 4a7e30c1 (tree exported via `git archive`,
//!   identical Cargo.lock/toolchain) and against the POST-K7 tree,
//!   alternating processes within one session on an otherwise-idle machine
//!   (two passes per lineage):
//!
//!     sequential      (Some(1)): PRE 381.7 / 383.4 ms   POST 387.7 / 389.7 ms  (~ +1.6%)
//!     parallel pinned (Some(4)): PRE 197.4 / 198.1 ms   POST 201.0 / 203.8 ms  (~ +1.8%)
//!     parallel default (None):   reported only, never gated — see the note.
//!
//!   PLAN K7 GATE (at least parity, sequential AND parallel): met by both
//!   gated modes (well inside the 1.10x strict headroom). No absolute win
//!   materializes on this workload: it is integrator-dominated, so the COW
//!   snapshot saving is bounded by the small per-barrier latest maps. The
//!   pinned 4-thread pool runs the 10-lane workload ~1.9x faster than
//!   sequential in BOTH lineages.
//!
//!   DEFAULT-POOL (None) NOTE: the default 18-thread global pool is NOT a
//!   valid lineage comparator inside this multi-mode test process. Observed
//!   per-process medians: 253.3-280.0 ms PRE vs 358.8-369.4 ms POST (5
//!   processes each, 2026-07-08) — which LOOKS like a POST regression. But
//!   ISOLATED matched probes (fresh process, 100 consecutive `None` runs,
//!   `isolated_default_pool_probe` under /usr/bin/time) measured PRE 35.66 s
//!   vs POST 35.63 s wall (356 ms/run, instruction counts equal to 0.4%) at
//!   the default width, and 25.4 s PRE vs 25.7 s POST (+1.3%) at
//!   RAYON_NUM_THREADS=10 — i.e. NO K7 parallel-path regression exists at
//!   matched isolated configurations. The in-benchmark spread is a
//!   scheduler placement/mode-ordering artifact of the asymmetric machine,
//!   worst at pool widths far above the 10-lane job count, which is why the
//!   gated parallel mode pins the pool width instead.
//!
//!   STRICT RUN OUTCOME: `LEIBNIZ_BENCH_STRICT=1` executed on 2026-07-08 —
//!   PASSED (sequential median 389.3 ms vs bound 1.10 * 381.7 = 419.9 ms;
//!   pinned parallel median 201.3 ms vs bound 1.10 * 197.4 = 217.1 ms).
//!
//! The WORKLOAD is FROZEN (see the constants block): before/after wall-time
//! comparability requires bit-identical specs. Do not alter lane geometry,
//! integrator settings, tick counts, or seeds.
//!
//! This file compiles as its own crate: only `pub` items of native-core are
//! reachable. FROZEN conventions restated: quaternions are scalar-first
//! Hamilton [qw, qx, qy, qz] body-to-inertial; translational units km, km/s;
//! grid times are always the anchored expression t_start + n*dt (asserted at
//! tolerance zero via `f64::to_bits`).

use std::time::Instant;

use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, ModeTimeline,
        ModeTimelineEntry, PdGains, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::torques::TorqueModelConfig,
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::quaternion::{quat_angle, quat_error, quat_from_axis_angle},
    mission::{
        attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::{
        AdcsSpacecraftConfig, LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation,
        SimulationRun, SimulationSpec, SpacecraftComponentSpec,
    },
};

// ---------------------------------------------------------------------------
// FROZEN workload constants — do NOT change (before/after comparability).
// ---------------------------------------------------------------------------

/// FROZEN: Earth GM, km^3/s^2 (matches kernel_dynamics_k2.rs).
const MU_EARTH_KM3_S2: f64 = 398600.4418;
/// FROZEN: circular ring radius, km.
const RING_RADIUS_KM: f64 = 7000.0;
/// FROZEN: number of command-free two-body ring lanes.
const RING_LANE_COUNT: usize = 8;
/// FROZEN: number of ADCS live-input lanes.
const ADCS_LANE_COUNT: usize = 2;
/// FROZEN: shared control grid step, s.
const CONTROL_DT_S: f64 = 2.0;
/// FROZEN: shared control tick count (t_end = 0.0 + 900 * 2.0 = 1800 s).
const TICK_COUNT: usize = 900;
/// FROZEN: simulation end time, s (t_eval = [0.0, T_END_S]).
const T_END_S: f64 = 1800.0;
/// FROZEN: ADCS FSW RNG seed (m5 fixture value).
const ADCS_SEED: u64 = 42;

/// FROZEN: rayon pool width for the PINNED parallel timing mode. A fixed pool
/// width is the only way to compare parallel wall times across lineages on
/// the asymmetric (6P+12E core) benchmark machine: the default global pool
/// (18 threads for 10 lanes) is scheduler-placement bimodal, so it is
/// reported but never gated. Width 4 keeps the two heavy ADCS lanes plus ring
/// batches on P-cores and matches the earlier RAYON_NUM_THREADS=4 probe.
const PINNED_POOL_WIDTH: usize = 4;

/// PRE-K7 sequential (Some(1)) median wall time in ms, measured at commit
/// 4a7e30c1 (the pre-COW kernel) with THIS harness (1 warm-up + 5 timed runs,
/// dev profile, 2026-07-08, benchmark machine; lower of two passes — the
/// stricter bound). Bound for the env-gated parity assertion
/// (LEIBNIZ_BENCH_STRICT=1).
pub const PRE_K7_SEQUENTIAL_MS: f64 = 381.7;

/// PRE-K7 pinned-parallel (Some(PINNED_POOL_WIDTH)) median wall time in ms,
/// measured at commit 4a7e30c1 with THIS harness in the same session as
/// PRE_K7_SEQUENTIAL_MS (lower of two passes) — the matched-configuration
/// parallel baseline the strict gate compares against.
pub const PRE_K7_PARALLEL_PINNED_MS: f64 = 197.4;

// ---------------------------------------------------------------------------
// Per-file SPICE stub (two-body scenario: ephemeris never resolved).
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct NoOpSpice;

impl SpiceBackend for NoOpSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime(
            "NoOpSpice does not provide ephemeris states",
        ))
    }
}

// ---------------------------------------------------------------------------
// FROZEN workload fixtures (scenario/options per kernel_dynamics_k2.rs:120-147;
// ADCS lanes per m5_closed_loop_adcs_on_lane_dynamics).
// ---------------------------------------------------------------------------

fn earth_two_body_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth").expect("earth id is valid")),
        vec![BodyRegistryKey::new("earth").expect("earth id is valid")],
        Vec::new(),
    )
    .expect("scenario validates")
}

fn options() -> PropagationOptions {
    PropagationOptions::new(
        vec![0.0, T_END_S],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-9,
            atol: 1.0e-9,
            max_step: 60.0,
            min_step: 1.0e-6,
            // Keep the ten-lane benchmark inside the aggregate force-stage
            // ceiling while retaining orders of magnitude of step headroom.
            max_steps: 50_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("options validate")
}

/// One command-free two-body ring lane at angle 2*pi*i/RING_LANE_COUNT:
/// circular orbit, position on the ring, tangential velocity sqrt(mu/r).
fn ring_lane(index: usize) -> SimulatedSpacecraft {
    let theta = 2.0 * std::f64::consts::PI * index as f64 / RING_LANE_COUNT as f64;
    let (sin_t, cos_t) = theta.sin_cos();
    let v = (MU_EARTH_KM3_S2 / RING_RADIUS_KM).sqrt();
    let spacecraft =
        Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0).expect("props build"))
            .expect("spacecraft builds");
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [RING_RADIUS_KM * cos_t, RING_RADIUS_KM * sin_t, 0.0],
        [-v * sin_t, v * cos_t, 0.0],
    )
    .expect("translational state builds");
    // Empty component vec + lane dynamics: the compiler synthesizes the single
    // "trajectory" dynamics component (command-free run mode).
    SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new(format!("ring-{index}")).expect("id valid"),
        spacecraft,
        state,
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2),
    )
    .expect("ring dynamics lane validates")
}

/// m5 closed-loop ADCS fixtures (kernel_dynamics_k2.rs): 10/10/8 kg*m^2
/// diagonal inertia, three orthogonal 0.2 N*m / 50 N*m*s / 0.05 kg*m^2 wheels.
fn adcs_mass_properties() -> MassProperties {
    MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

fn adcs_wheels() -> Vec<ReactionWheelSpec> {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .iter()
        .enumerate()
        .map(|(index, &axis)| {
            ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                .expect("wheel spec builds")
        })
        .collect()
}

/// m5 quaternion-feedback PD gains (omega_n ~ 0.1 rad/s, zeta ~ 1).
fn pd_gains() -> PdGains {
    PdGains {
        kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
        kd_nms_per_rad: [1.99, 1.99, 1.59],
    }
}

/// One ADCS live-input lane: coupled rigid body on the 7000 km circular
/// orbit, inertial-hold PD (PerfectNav, seed 42), gravity-gradient truth
/// torque on the lane dynamics. Initial 0.05 rad offset about +z.
///
/// Quaternions are scalar-first Hamilton [qw, qx, qy, qz], body-to-inertial.
fn adcs_lane(index: usize) -> SimulatedSpacecraft {
    let attitude = AttitudeSubsystem::new(adcs_mass_properties())
        .with_reaction_wheels(adcs_wheels())
        .expect("attitude subsystem builds");
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build"),
    )
    .expect("spacecraft builds")
    .with_attitude(attitude)
    .expect("attitude attaches");

    let q0 = quat_from_axis_angle([0.0, 0.0, 1.0], 0.05).expect("q0 builds");
    let v = (MU_EARTH_KM3_S2 / RING_RADIUS_KM).sqrt();
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds"),
        Some(([RING_RADIUS_KM, 0.0, 0.0], [0.0, v, 0.0])),
        None,
        q0,
        [0.0; 3],
        vec![0.0; 3],
        Vec::new(),
    )
    .expect("coupled rigid-body state builds");

    let guidance = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::InertialHold {
            q_ri: [1.0, 0.0, 0.0, 0.0],
        },
    }])
    .expect("timeline builds");
    let config = AdcsSpacecraftConfig {
        control_dt_s: CONTROL_DT_S,
        tick_count: TICK_COUNT,
        estimator: EstimatorConfig::PerfectNav,
        environment: AocsEnvironmentSpec::default(),
        guidance,
        controller: ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: ADCS_SEED,
    };

    SimulatedSpacecraft::new(
        SimulatedObjectId::new(format!("adcs-{index}")).expect("id valid"),
        spacecraft,
        state,
        vec![SpacecraftComponentSpec::adcs("adcs", config.into()).expect("adcs component builds")],
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2).with_torques(vec![
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            },
        ]),
    )
    .expect("spacecraft with two-body + GG dynamics validates")
}

/// FROZEN 10-lane workload: 8 command-free two-body ring lanes + 2 ADCS
/// live-input lanes on the shared 2 s / 900-tick control grid.
fn workload_objects() -> Vec<SimulatedSpacecraft> {
    let mut objects = Vec::with_capacity(RING_LANE_COUNT + ADCS_LANE_COUNT);
    for index in 0..RING_LANE_COUNT {
        objects.push(ring_lane(index));
    }
    for index in 0..ADCS_LANE_COUNT {
        objects.push(adcs_lane(index));
    }
    objects
}

fn run_workload(parallelism: Option<usize>) -> SimulationRun {
    let spec = SimulationSpec::new(earth_two_body_scenario(), workload_objects(), options())
        .expect("simulation spec validates");
    let spice = NoOpSpice;
    let bodies = BodyRegistry::default_solar_system();
    Simulation::run(spec, Context::new(&spice, &bodies), parallelism)
        .expect("K7 benchmark workload runs")
}

/// 1 warm-up + `TIMED_RUNS` timed runs; returns (median ms, last run).
fn time_mode(label: &str, parallelism: Option<usize>) -> (f64, SimulationRun) {
    const TIMED_RUNS: usize = 5;
    let mut last = run_workload(parallelism); // warm-up
    let mut samples_ms = Vec::with_capacity(TIMED_RUNS);
    for _ in 0..TIMED_RUNS {
        let start = Instant::now();
        last = run_workload(parallelism);
        samples_ms.push(start.elapsed().as_secs_f64() * 1.0e3);
    }
    samples_ms.sort_by(f64::total_cmp);
    let median_ms = samples_ms[TIMED_RUNS / 2];
    println!("K7 snapshot benchmark [{label}]: median {median_ms:.1} ms (samples {samples_ms:?})");
    (median_ms, last)
}

/// Minimal always-on correctness pin so this file is a valid test: 10 lanes,
/// and every lane's terminal object-state sample lands bit-exactly on the
/// anchored grid endpoint t_start + n*dt = 0.0 + 900.0 * 2.0 (FROZEN anchored
/// grid expression; determinism pinned via `f64::to_bits`, tolerance zero).
fn assert_workload_invariants(run: &SimulationRun) {
    assert_eq!(
        run.spacecraft().len(),
        RING_LANE_COUNT + ADCS_LANE_COUNT,
        "workload must produce exactly 10 lane results"
    );
    let expected_terminal_s: f64 = 0.0 + 900.0 * 2.0;
    for sat in run.spacecraft() {
        let samples = sat.object_state_samples();
        let terminal = samples.last().expect("object-state history is populated");
        assert_eq!(
            terminal.time_s.to_bits(),
            expected_terminal_s.to_bits(),
            "lane {}: terminal object-state time {} s must be bit-identical to \
             the anchored grid endpoint {} s",
            sat.id().as_str(),
            terminal.time_s,
            expected_terminal_s,
        );
    }
}

/// Bit-identity comparator over the authoritative kernel trace: for every
/// lane, the `object_state_samples` histories must have equal length and every
/// sample's `time_s` plus every component of the flat state vector must agree
/// via `f64::to_bits` (tolerance 0 — determinism is a frozen test invariant;
/// any torn or same-phase read under rayon breaks bit-identity).
fn assert_runs_bit_identical(left: &SimulationRun, right: &SimulationRun, label: &str) {
    assert_eq!(
        left.spacecraft().len(),
        right.spacecraft().len(),
        "{label}: lane counts must match"
    );
    for left_sat in left.spacecraft() {
        let id = left_sat.id().as_str();
        let right_sat = right
            .spacecraft_by_id(id)
            .unwrap_or_else(|| panic!("{label}: lane {id} missing from right run"));
        let left_samples = left_sat.object_state_samples();
        let right_samples = right_sat.object_state_samples();
        assert_eq!(
            left_samples.len(),
            right_samples.len(),
            "{label}: lane {id} object-state history lengths must match"
        );
        for (left_sample, right_sample) in left_samples.iter().zip(&right_samples) {
            assert_eq!(
                left_sample.time_s.to_bits(),
                right_sample.time_s.to_bits(),
                "{label}: lane {id} sample {} time must be bit-identical",
                left_sample.sample_index,
            );
            // Flat-state access idiom per unified_engine_refactor.rs terminal
            // pins: compare the full flat state vector entry-for-entry.
            let left_vector = left_sample.state.to_state_vector();
            let right_vector = right_sample.state.to_state_vector();
            assert_eq!(
                left_vector.len(),
                right_vector.len(),
                "{label}: lane {id} sample {} state vector lengths must match",
                left_sample.sample_index,
            );
            for (component, (left_value, right_value)) in
                left_vector.iter().zip(&right_vector).enumerate()
            {
                assert_eq!(
                    left_value.to_bits(),
                    right_value.to_bits(),
                    "{label}: lane {id} sample {} state component {component} \
                     must be bit-identical ({left_value} vs {right_value})",
                    left_sample.sample_index,
                );
            }
        }
    }
}

/// MILESTONE KEY TEST (K7): the 10-lane workload runs to completion in all
/// three timing modes and reports the median wall times (visible with
/// `--nocapture`): sequential `Some(1)`, PINNED parallel
/// `Some(PINNED_POOL_WIDTH)` (the gated, lineage-comparable parallel
/// configuration), and default-pool parallel `None` (reported only — the
/// 18-thread global pool is placement-bimodal on the asymmetric benchmark
/// machine and cannot be compared across processes). Always-on invariants:
/// exactly 10 lane results, every terminal object-state sample bit-exact on
/// the anchored grid endpoint. When `LEIBNIZ_BENCH_STRICT=1`, additionally
/// asserts the plan K7 parity gate for BOTH gated modes: the sequential
/// median at most 1.10 x `PRE_K7_SEQUENTIAL_MS` AND the pinned-parallel
/// median at most 1.10 x `PRE_K7_PARALLEL_PINNED_MS` (matched-configuration
/// PRE-K7 baselines measured with this exact harness; 10 percent headroom
/// absorbs run-to-run OS jitter on an otherwise-idle machine). Wall-time
/// asserts are flaky on shared machines, so the strict gate is env-opt-in
/// only. To be explicit about what this buys: the gate is a machine-local,
/// opt-in parity-within-10% check — NOT a CI-enforced performance guarantee
/// and NOT evidence of a speedup; the recorded matched-lineage medians show
/// POST-K7 ~1.7% slower than PRE-K7 on this integrator-dominated workload
/// (see the module header). Determinism/bit-identity is what CI enforces.
#[test]
fn benchmark_constellation_reports_wall_time() {
    let (sequential_ms, sequential_run) = time_mode("sequential Some(1)", Some(1));
    assert_workload_invariants(&sequential_run);

    let (parallel_pinned_ms, pinned_run) = time_mode(
        "parallel pinned Some(PINNED_POOL_WIDTH)",
        Some(PINNED_POOL_WIDTH),
    );
    assert_workload_invariants(&pinned_run);

    let (_parallel_default_ms, parallel_run) = time_mode("parallel default None", None);
    assert_workload_invariants(&parallel_run);

    if std::env::var("LEIBNIZ_BENCH_STRICT").as_deref() == Ok("1") {
        let sequential_bound_ms = 1.10 * PRE_K7_SEQUENTIAL_MS;
        assert!(
            sequential_ms <= sequential_bound_ms,
            "K7 parity gate (sequential): median {sequential_ms:.1} ms exceeds \
             1.10 x PRE-K7 baseline {PRE_K7_SEQUENTIAL_MS:.1} ms = {sequential_bound_ms:.1} ms",
        );
        let pinned_bound_ms = 1.10 * PRE_K7_PARALLEL_PINNED_MS;
        assert!(
            parallel_pinned_ms <= pinned_bound_ms,
            "K7 parity gate (pinned parallel, {PINNED_POOL_WIDTH} threads): median \
             {parallel_pinned_ms:.1} ms exceeds 1.10 x PRE-K7 baseline \
             {PRE_K7_PARALLEL_PINNED_MS:.1} ms = {pinned_bound_ms:.1} ms",
        );
    }
}

/// MILESTONE KEY TEST (K7): one sequential (`Some(1)`) run vs one parallel
/// (`None`) run — the at-scale barrier-semantics regression pin. Any torn or
/// same-phase read under rayon would break bit-identity on the authoritative
/// object-state trace (`f64::to_bits`, tolerance 0).
#[test]
fn sequential_and_parallel_bit_identical_at_scale() {
    let sequential = run_workload(Some(1));
    let parallel = run_workload(None);
    assert_workload_invariants(&sequential);
    assert_runs_bit_identical(&sequential, &parallel, "sequential-vs-parallel");
}

/// K7 measurement tool, `#[ignore]`d (opt-in via `-- --ignored --exact`):
/// 100 consecutive default-pool (`None`) runs in a FRESH process, for
/// isolated matched lineage comparison under `/usr/bin/time -l` (wall,
/// user/sys CPU, instructions retired). This is the configuration that
/// established the default-pool parity record in the module header — the
/// multi-mode `benchmark_constellation_reports_wall_time` process is NOT a
/// valid default-pool comparator (see the DEFAULT-POOL note). Also honors
/// `RAYON_NUM_THREADS` for width sweeps.
#[test]
#[ignore]
fn isolated_default_pool_probe() {
    for _ in 0..100 {
        let run = run_workload(None);
        assert_eq!(run.spacecraft().len(), RING_LANE_COUNT + ADCS_LANE_COUNT);
    }
}

/// K7: two independent sequential runs of independently built specs are
/// bit-identical (`f64::to_bits`, tolerance 0) — seeded-RNG replay
/// determinism at the 10-lane scale.
#[test]
fn replay_is_bit_identical_at_scale() {
    let first = run_workload(Some(1));
    let second = run_workload(Some(1));
    assert_runs_bit_identical(&first, &second, "replay");
}

/// K7: both ADCS lanes carry an `AocsComponentRunResponse` payload and the
/// terminal pointing error of the inertial hold converges below 1e-3 rad —
/// the same physical justification as kernel_dynamics_k2.rs m5: the PD loop
/// drives the 0.05 rad initial offset down to a gravity-gradient disturbance
/// floor near 7e-5 rad, an order of magnitude under the bound. Proves the
/// benchmark exercises real Control-phase barrier reads, not idle lanes.
#[test]
fn adcs_lanes_converge() {
    let run = run_workload(Some(1));
    for index in 0..ADCS_LANE_COUNT {
        let id = format!("adcs-{index}");
        let sat = run
            .spacecraft_by_id(&id)
            .unwrap_or_else(|| panic!("lane {id} missing from run"));
        let response = sat
            .adcs_component("adcs")
            .unwrap_or_else(|| panic!("lane {id}: AocsComponentRunResponse payload present"));
        let view = &response.telemetry;
        let last = view.len() - 1;
        let pointing_err_rad = quat_angle(quat_error(view.q_ref_bi[last], view.q_true_bi[last]));
        assert!(
            pointing_err_rad < 1.0e-3,
            "lane {id}: terminal pointing error {pointing_err_rad} rad must \
             converge below 1e-3 rad",
        );
    }
}
