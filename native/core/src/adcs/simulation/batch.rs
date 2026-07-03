//! Batch closed-loop AOCS simulation sweep runner (M7), mirroring the
//! frozen rayon precedents `BatchPropagationService`
//! (`dynamics/propagation/batch.rs`) and `CoverageBatchService`
//! (`analysis/coverage/batch.rs`): per-item failures are captured in the
//! per-item result enum, input order is preserved (rayon's indexed
//! `collect` preserves input order), and the whole run is wrapped in
//! `run_observed("adcs.batch", ...)`. Application layer; no serde, no
//! PyO3.
//!
//! # Determinism contract (test invariant)
//!
//! [`AocsSimulationService::simulate`] takes no `Context` and shares no
//! mutable state between items; each [`AocsSimulationRequest`] carries its
//! own master `seed`, and every RNG substream derives from that seed via
//! `math/rng.rs` (`SeededRng::substream`). Results are therefore
//! bit-identical regardless of thread count, thread scheduling, or batch
//! composition — a sweep item is bit-identical to the same request run
//! alone through `AocsSimulationService::simulate`.
//!
//! # Why there is no scenario grouping
//!
//! The plan's "scenario-grouped" note is inherited from the propagation
//! batch (`dynamics/propagation/batch.rs`), which partitions requests by
//! shared `ScenarioSpec` so grouped items can share one resolved SPICE
//! environment (`SharedPropagationContext`). AOCS simulations take no
//! `Context` and resolve no shared environment — each request is fully
//! self-contained — so grouping would be a no-op here and is deliberately
//! omitted.

use std::time::Instant;

use rayon::prelude::*;

use super::{
    request::AocsSimulationRequest,
    service::{AocsSimulationResponse, AocsSimulationService},
};
use crate::runtime::{
    errors::{LeibnizError, LeibnizResult},
    observability::run_observed,
};

/// Maximum number of items in a single ADCS simulation batch. Each item is
/// a full closed-loop simulation — far heavier than one propagation —
/// hence smaller than propagation's `MAX_BATCH_SIZE` (100_000).
pub const MAX_ADCS_BATCH_SIZE: usize = 10_000;

/// Result for one item within an ADCS batch (failures captured, never
/// propagated across items).
#[expect(
    clippy::large_enum_variant,
    reason = "Ok path is the hot path; boxing adds indirection"
)]
pub enum AdcsBatchItemResult {
    Ok(AocsSimulationResponse),
    Err(LeibnizError),
}

impl AdcsBatchItemResult {
    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(_))
    }

    pub fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }
}

/// Response from a batch of closed-loop AOCS simulations.
pub struct BatchAocsSimulationResponse {
    /// Per-item results in the same order as the input requests.
    pub results: Vec<AdcsBatchItemResult>,
    /// Wall-clock time for the entire batch in milliseconds.
    pub wall_time_ms: u64,
}

impl std::fmt::Debug for BatchAocsSimulationResponse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BatchAocsSimulationResponse")
            .field("n_results", &self.results.len())
            .field("wall_time_ms", &self.wall_time_ms)
            .finish()
    }
}

impl BatchAocsSimulationResponse {
    /// Number of items that completed successfully.
    pub fn success_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_ok()).count()
    }

    /// Number of items that failed.
    pub fn failure_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_err()).count()
    }
}

/// Batch AOCS simulation sweep service (rayon).
///
/// Runs N independent closed-loop simulations in parallel using a
/// work-stealing thread pool. Each item is fully independent — no shared
/// mutable state — so individual failures are captured as
/// [`AdcsBatchItemResult::Err`] without aborting the batch, and input
/// order is preserved.
///
/// Use cases:
/// - **Monte Carlo**: same scenario, many seeds (sensor-noise dispersion)
/// - **Trade studies**: gain / actuator / integrator parameter sweeps
/// - **Initial-condition sweeps**: many initial attitudes or rates
pub struct BatchAocsSimulationService;

impl BatchAocsSimulationService {
    /// Run a batch of closed-loop simulations using the global rayon pool.
    ///
    /// # Errors
    /// Returns a [`LeibnizError`] only for whole-batch conditions (size
    /// above [`MAX_ADCS_BATCH_SIZE`]); per-item simulation errors are
    /// captured in the returned [`BatchAocsSimulationResponse`].
    pub fn run(requests: Vec<AocsSimulationRequest>) -> LeibnizResult<BatchAocsSimulationResponse> {
        Self::run_with_parallelism(requests, None)
    }

    /// Run a batch with an explicit thread cap (`Some(1)` = sequential,
    /// `None` = the global rayon pool).
    ///
    /// # Errors
    /// Returns a [`LeibnizError`] if the batch exceeds
    /// [`MAX_ADCS_BATCH_SIZE`], if `max_threads` is `Some(0)`, or if
    /// constructing the bounded rayon thread pool fails. Per-item
    /// simulation errors are reported in the returned
    /// [`BatchAocsSimulationResponse`], not via this `Err`.
    pub fn run_with_parallelism(
        requests: Vec<AocsSimulationRequest>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchAocsSimulationResponse> {
        run_observed("adcs.batch", || Self::run_inner(requests, max_threads))
    }

    fn run_inner(
        requests: Vec<AocsSimulationRequest>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchAocsSimulationResponse> {
        let started = Instant::now();

        if requests.is_empty() {
            return Ok(BatchAocsSimulationResponse {
                results: Vec::new(),
                wall_time_ms: started.elapsed().as_millis() as u64,
            });
        }
        if requests.len() > MAX_ADCS_BATCH_SIZE {
            return Err(LeibnizError::validation(format!(
                "adcs batch size ({}) exceeds the supported limit of {MAX_ADCS_BATCH_SIZE}",
                requests.len()
            )));
        }
        if max_threads == Some(0) {
            return Err(LeibnizError::validation(
                "adcs batch: max_threads must be at least 1 (Some(0) is invalid; \
                 use None for the global rayon pool)",
            ));
        }

        let run_one = |request: AocsSimulationRequest| -> AdcsBatchItemResult {
            match AocsSimulationService::simulate(request) {
                Ok(response) => AdcsBatchItemResult::Ok(response),
                Err(error) => AdcsBatchItemResult::Err(error),
            }
        };

        let results: Vec<AdcsBatchItemResult> = match max_threads {
            Some(1) => requests.into_iter().map(run_one).collect(),
            Some(n) => {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(n)
                    .build()
                    .map_err(|e| {
                        LeibnizError::Runtime(format!("failed to create thread pool: {e}"))
                    })?;
                pool.install(|| requests.into_par_iter().map(run_one).collect())
            }
            None => requests.into_par_iter().map(run_one).collect(),
        };

        let wall_time_ms = started.elapsed().as_millis() as u64;

        Ok(BatchAocsSimulationResponse {
            results,
            wall_time_ms,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            allocation::WheelAllocatorConfig,
            control::{ControllerConfig, PdGains},
            guidance::{GuidanceModeConfig, ModeTimeline, ModeTimelineEntry},
            sensors::{AocsEnvironmentSpec, SensorSuiteSpec},
            simulation::request::EstimatorConfig,
        },
        dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::attitude::{MassProperties, ReactionWheelSpec},
        runtime::rigid_body_layout::RigidBodyLayout,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    /// Plan-frozen M7 batch fixture: attitude-only rigid body, inertia
    /// diag [10, 10, 8], three body-axis wheels (0.2 N*m, 50 N*m*s,
    /// 0.05 kg*m^2), Kepler reference orbit, identity inertial-hold
    /// guidance, quaternion-feedback PD.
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

    #[test]
    fn item_result_helpers_report_ok_and_err() {
        let err = AdcsBatchItemResult::Err(LeibnizError::validation("boom"));
        assert!(err.is_err());
        assert!(!err.is_ok());

        let resp = BatchAocsSimulationResponse {
            results: vec![err],
            wall_time_ms: 0,
        };
        assert_eq!(resp.success_count(), 0);
        assert_eq!(resp.failure_count(), 1);
    }

    #[test]
    fn empty_batch_returns_immediately() {
        let resp = BatchAocsSimulationService::run(Vec::new()).expect("empty batch succeeds");
        assert!(resp.results.is_empty());
        assert_eq!(resp.success_count(), 0);
        assert_eq!(resp.failure_count(), 0);
    }

    #[test]
    fn oversize_batch_is_rejected_naming_the_limit() {
        let requests: Vec<AocsSimulationRequest> = (0..MAX_ADCS_BATCH_SIZE + 1)
            .map(|_| fixture_request(1))
            .collect();
        let err = BatchAocsSimulationService::run(requests).expect_err("oversized batch fails");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(
            err.to_string().contains("10000"),
            "error must name the limit: {err}"
        );
    }

    #[test]
    fn zero_max_threads_is_rejected_naming_max_threads() {
        let err =
            BatchAocsSimulationService::run_with_parallelism(vec![fixture_request(1)], Some(0))
                .expect_err("Some(0) fails");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(
            err.to_string().contains("max_threads"),
            "error must name max_threads: {err}"
        );
    }

    #[test]
    fn per_item_failure_is_captured_not_propagated() {
        let mut bad = fixture_request(2);
        bad.tick_count = 0; // invalid: request validation rejects it
        let resp = BatchAocsSimulationService::run(vec![fixture_request(1), bad])
            .expect("batch itself succeeds");
        assert_eq!(resp.results.len(), 2);
        assert!(resp.results[0].is_ok());
        assert!(matches!(
            resp.results[1],
            AdcsBatchItemResult::Err(LeibnizError::Validation(_))
        ));
        assert_eq!(resp.success_count(), 1);
        assert_eq!(resp.failure_count(), 1);
    }
}
