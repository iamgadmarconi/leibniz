use std::time::Instant;

use rayon::prelude::*;

use super::{
    footprint::{FootprintConfig, FootprintSeriesRequest, compute_footprint_series},
    sample_series::CoverageSampleSeries,
    sensor::ValidatedSensorSpec,
    types::FootprintSeries,
};
use crate::{
    analysis::budget::AnalysisBudget,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        parallelism::ParallelismLimit,
    },
};

/// Maximum number of items in a single sensor coverage batch.
pub const MAX_BATCH_COVERAGE_SIZE: usize = 1_000;

// ---------------------------------------------------------------------------
// Batch item types
// ---------------------------------------------------------------------------

/// One spacecraft's raw footprint-rendering request within a batch.
pub struct CoverageBatchItem {
    /// Validated body-fixed trajectory and optional projection samples.
    pub samples: CoverageSampleSeries,
    /// Sensor specification for this spacecraft.
    pub sensor: ValidatedSensorSpec,
    /// Reference body radius in km.
    pub body_radius_km: f64,
    /// Stride for footprint series (every Nth timestep).
    pub footprint_stride: usize,
    /// Footprint rendering config.
    pub footprint_config: FootprintConfig,
}

/// Result for one item within a batch.
#[expect(
    clippy::large_enum_variant,
    reason = "Ok path is the hot path; boxing adds indirection"
)]
pub enum CoverageBatchItemResult {
    Ok(CoverageItemResponse),
    Err(LeibnizError),
}

impl CoverageBatchItemResult {
    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(_))
    }

    pub fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }
}

/// Successful result for one spacecraft's coverage analysis.
pub struct CoverageItemResponse {
    /// Footprint series with optional ecliptic-frame boundaries.
    pub footprint_series: FootprintSeries,
}

// ---------------------------------------------------------------------------
// Batch response
// ---------------------------------------------------------------------------

/// Response from a batch sensor coverage analysis.
pub struct CoverageBatchResponse {
    /// Per-item results in the same order as input.
    pub results: Vec<CoverageBatchItemResult>,
    /// Wall-clock time for the entire batch in milliseconds.
    pub wall_time_ms: u64,
}

impl std::fmt::Debug for CoverageBatchResponse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CoverageBatchResponse")
            .field("n_results", &self.results.len())
            .field("wall_time_ms", &self.wall_time_ms)
            .finish()
    }
}

impl CoverageBatchResponse {
    pub fn success_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_ok()).count()
    }

    pub fn failure_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_err()).count()
    }
}

// ---------------------------------------------------------------------------
// Service
// ---------------------------------------------------------------------------

/// Batch sensor coverage service.
///
/// Runs footprint-series analysis for N spacecraft in parallel using rayon.
/// Coverage grids require scenario/provider authority and therefore enter
/// through the canonical access-based coverage kernel instead of this raw
/// body-fixed rendering batch. Each item is independent; individual failures
/// are captured without aborting the batch.
pub struct CoverageBatchService;

impl CoverageBatchService {
    /// Run a batch of sensor footprint analyses using the global rayon pool.
    pub fn run(items: Vec<CoverageBatchItem>) -> LeibnizResult<CoverageBatchResponse> {
        Self::run_with_parallelism(items, None)
    }

    /// Run a batch under an explicit checked analysis budget.
    pub fn run_with_budget(
        items: Vec<CoverageBatchItem>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<CoverageBatchResponse> {
        Self::run_with_parallelism_and_budget(items, None, budget)
    }

    pub fn run_with_parallelism(
        items: Vec<CoverageBatchItem>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<CoverageBatchResponse> {
        Self::run_with_parallelism_and_budget(items, max_threads, AnalysisBudget::default())
    }

    /// Run a batch with explicit parallelism and checked resource limits.
    pub fn run_with_parallelism_and_budget(
        items: Vec<CoverageBatchItem>,
        max_threads: Option<usize>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<CoverageBatchResponse> {
        let parallelism = ParallelismLimit::new(max_threads)?;
        if items.is_empty() {
            return Ok(CoverageBatchResponse {
                results: Vec::new(),
                wall_time_ms: 0,
            });
        }
        if items.len() > MAX_BATCH_COVERAGE_SIZE {
            return Err(LeibnizError::validation(format!(
                "batch coverage size ({}) exceeds the supported limit of {MAX_BATCH_COVERAGE_SIZE}",
                items.len()
            )));
        }
        let mut total_samples = 0usize;
        let mut total_work = 0usize;
        let mut total_footprint_vertices = 0usize;
        for item in &items {
            let sample_count = item.samples.len();
            total_samples = total_samples.checked_add(sample_count).ok_or_else(|| {
                LeibnizError::validation("batch coverage sample-count arithmetic overflow")
            })?;
            let footprint_vertices = item.footprint_config.checked_series_vertices_with_budget(
                sample_count,
                item.footprint_stride,
                budget,
            )?;
            total_footprint_vertices = total_footprint_vertices
                .checked_add(footprint_vertices)
                .ok_or_else(|| {
                    LeibnizError::validation("batch footprint vertex-count arithmetic overflow")
                })?;
            total_work = total_work.checked_add(footprint_vertices).ok_or_else(|| {
                LeibnizError::validation("batch coverage total-work arithmetic overflow")
            })?;
        }
        budget.validate_sample_count(total_samples)?;
        budget.checked_total_work(&[("batch work", total_work)])?;
        budget.validate_footprint_vertices(total_footprint_vertices)?;

        let max_threads = parallelism.effective_for_work_items(items.len());
        run_observed("coverage.batch", || {
            Self::run_inner(items, max_threads, budget)
        })
    }

    fn run_inner(
        items: Vec<CoverageBatchItem>,
        max_threads: Option<usize>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<CoverageBatchResponse> {
        let started = Instant::now();

        let run_one = |item: CoverageBatchItem| -> CoverageBatchItemResult {
            match Self::process_item(item, budget) {
                Ok(resp) => CoverageBatchItemResult::Ok(resp),
                Err(e) => CoverageBatchItemResult::Err(e),
            }
        };

        let results: Vec<CoverageBatchItemResult> = match max_threads {
            Some(1) => items.into_iter().map(run_one).collect(),
            Some(n) => {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(n)
                    .build()
                    .map_err(|e| {
                        LeibnizError::Runtime(format!("failed to create thread pool: {e}"))
                    })?;
                pool.install(|| items.into_par_iter().map(run_one).collect())
            }
            None => items.into_par_iter().map(run_one).collect(),
        };

        let wall_time_ms = started.elapsed().as_millis() as u64;

        Ok(CoverageBatchResponse {
            results,
            wall_time_ms,
        })
    }

    fn process_item(
        item: CoverageBatchItem,
        budget: AnalysisBudget,
    ) -> LeibnizResult<CoverageItemResponse> {
        let sensor = item.sensor;

        let footprint_request = FootprintSeriesRequest::new_with_budget(
            &sensor,
            &item.samples,
            item.body_radius_km,
            item.footprint_stride,
            &item.footprint_config,
            budget,
        )?;
        let footprint_series = compute_footprint_series(&footprint_request)?;

        Ok(CoverageItemResponse { footprint_series })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{
            budget::{MAX_FOOTPRINT_BOUNDARY_POINTS, MAX_FOOTPRINT_VERTICES},
            coverage::sensor::{SensorSpec, ValidatedSensorSpec},
        },
        runtime::validation::Validatable,
    };

    fn circular_sensor() -> ValidatedSensorSpec {
        SensorSpec::circular("test", 0.5).validate().unwrap()
    }

    fn make_item(alt_km: f64, n_points: usize) -> CoverageBatchItem {
        let r = 6378.137 + alt_km;
        let omega = (398600.4418 / (r * r * r)).sqrt();
        let omega_earth = 7.2921159e-5;
        let duration = 5400.0;

        let mut positions = Vec::with_capacity(n_points);
        let mut velocities = Vec::with_capacity(n_points);
        let mut times = Vec::with_capacity(n_points);

        for i in 0..n_points {
            let t = duration * i as f64 / (n_points - 1) as f64;
            let theta = (omega - omega_earth) * t;
            let (s, c) = theta.sin_cos();
            positions.push([r * c, r * s, 0.0]);
            velocities.push([-r * omega * s, r * omega * c, 0.0]);
            times.push(t);
        }

        CoverageBatchItem {
            samples: CoverageSampleSeries::without_projection(positions, velocities, times)
                .unwrap(),
            sensor: circular_sensor(),
            body_radius_km: 6378.137,
            footprint_stride: 50,
            footprint_config: FootprintConfig::default(),
        }
    }

    #[test]
    fn batch_empty_returns_immediately() {
        let resp = CoverageBatchService::run(vec![]).unwrap();
        assert_eq!(resp.results.len(), 0);
        assert_eq!(resp.wall_time_ms, 0);
    }

    #[test]
    fn batch_rejects_zero_parallelism_even_when_empty() {
        let error = CoverageBatchService::run_with_parallelism(vec![], Some(0))
            .expect_err("zero parallelism must be rejected before the empty fast path");
        assert!(error.to_string().contains("max_threads"));
    }

    #[test]
    fn batch_single_item_produces_footprints() {
        let resp = CoverageBatchService::run(vec![make_item(500.0, 200)]).unwrap();
        assert_eq!(resp.results.len(), 1);
        assert_eq!(resp.success_count(), 1);
        match &resp.results[0] {
            CoverageBatchItemResult::Ok(r) => {
                assert!(
                    !r.footprint_series.epochs.is_empty(),
                    "should produce footprints"
                );
            }
            CoverageBatchItemResult::Err(e) => panic!("item failed: {e}"),
        }
    }

    #[test]
    fn batch_multiple_items_preserves_order() {
        let items = vec![
            make_item(500.0, 100),
            make_item(800.0, 100),
            make_item(1200.0, 100),
        ];
        let resp = CoverageBatchService::run(items).unwrap();
        assert_eq!(resp.results.len(), 3);
        assert_eq!(resp.success_count(), 3);
    }

    #[test]
    fn explicit_batch_budget_controls_preflight_and_item_execution() {
        let defaults = AnalysisBudget::default();
        let low = AnalysisBudget::new(
            2,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        CoverageBatchService::run_with_budget(vec![make_item(500.0, 3)], low)
            .expect_err("a two-sample aggregate ceiling must reject a three-row batch");

        let exact = AnalysisBudget::new(
            3,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        let response = CoverageBatchService::run_with_budget(vec![make_item(500.0, 3)], exact)
            .expect("the exact custom batch sample ceiling must run");
        assert_eq!(response.success_count(), 1);
    }

    #[test]
    fn batch_sequential_matches_parallel() {
        let make = || vec![make_item(500.0, 100), make_item(800.0, 100)];

        let seq = CoverageBatchService::run_with_parallelism(make(), Some(1)).unwrap();
        let par = CoverageBatchService::run_with_parallelism(make(), None).unwrap();

        assert_eq!(seq.results.len(), par.results.len());
        for (i, (s, p)) in seq.results.iter().zip(par.results.iter()).enumerate() {
            let s_fp = match s {
                CoverageBatchItemResult::Ok(r) => r.footprint_series.epochs.len(),
                _ => panic!("seq item {i} failed"),
            };
            let p_fp = match p {
                CoverageBatchItemResult::Ok(r) => r.footprint_series.epochs.len(),
                _ => panic!("par item {i} failed"),
            };
            assert_eq!(s_fp, p_fp, "item {i}: footprint count mismatch");
        }
    }

    #[test]
    fn batch_rejects_oversized() {
        let items: Vec<CoverageBatchItem> = (0..MAX_BATCH_COVERAGE_SIZE + 1)
            .map(|_| make_item(500.0, 10))
            .collect();
        let err = CoverageBatchService::run(items).expect_err("oversized batch should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn batch_rejects_aggregate_footprint_vertices_before_item_work() {
        let sample_count = MAX_FOOTPRINT_VERTICES / MAX_FOOTPRINT_BOUNDARY_POINTS + 1;
        let mut item = make_item(500.0, sample_count);
        item.footprint_stride = 1;
        item.footprint_config =
            FootprintConfig::from_boundary_points(MAX_FOOTPRINT_BOUNDARY_POINTS).unwrap();

        let error = CoverageBatchService::run(vec![item])
            .expect_err("aggregate footprint vertex limit must fail before item processing")
            .to_string();

        assert!(error.contains("vertex count"), "unexpected error: {error}");
    }

    #[test]
    fn invalid_sensor_is_rejected_before_batch_item_construction() {
        let bad_sensor = SensorSpec {
            id: "bad".into(),
            fov: crate::analysis::coverage::FovGeometry::Circular {
                half_angle_rad: -1.0,
            },
            pointing: crate::analysis::coverage::PointingMode::Nadir,
            constraints: Default::default(),
        };
        assert!(bad_sensor.validate().is_err());
    }
}
