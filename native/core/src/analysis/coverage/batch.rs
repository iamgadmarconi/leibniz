use std::time::Instant;

use rayon::prelude::*;

use super::{
    footprint::{FootprintConfig, compute_footprint_series_ecl},
    grid::{CoverageGridSpec, CoverageResult, compute_coverage_grid},
    sensor::SensorSpec,
    types::FootprintSeries,
};
use crate::{
    analysis::observability::run_observed,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::Validatable,
    },
};

/// Maximum number of items in a single sensor coverage batch.
pub const MAX_BATCH_COVERAGE_SIZE: usize = 1_000;

// ---------------------------------------------------------------------------
// Batch item types
// ---------------------------------------------------------------------------

/// One spacecraft's coverage analysis request within a batch.
pub struct CoverageBatchItem {
    /// Body-fixed positions, one per timestep.
    pub positions_bf: Vec<[f64; 3]>,
    /// Body-fixed velocities, one per timestep.
    pub velocities_bf: Vec<[f64; 3]>,
    /// Epoch of each timestep (seconds from propagation t0).
    pub times: Vec<f64>,
    /// Sensor specification for this spacecraft.
    pub sensor: SensorSpec,
    /// Reference body radius in km.
    pub body_radius_km: f64,
    /// Stride for footprint series (every Nth timestep).
    pub footprint_stride: usize,
    /// Footprint rendering config.
    pub footprint_config: FootprintConfig,
    /// Coverage grid specification (None = skip grid analysis).
    pub grid_spec: Option<CoverageGridSpec>,
    /// Body-fixed → ecliptic rotation bases per timestep (for 3D footprint rendering).
    /// Each entry is a 3×3 rotation matrix (rows = ecliptic axes expressed in body-fixed).
    pub frame_basis: Option<Vec<[[f64; 3]; 3]>>,
    /// Body centre position in ecliptic coordinates per timestep.
    pub body_center_ecl: Option<Vec<[f64; 3]>>,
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
    /// Coverage grid analysis (if grid_spec was provided).
    pub grid: Option<CoverageResult>,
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
/// Runs footprint series + optional coverage grid analysis for N spacecraft
/// in parallel using rayon. Each item is independent — individual failures
/// are captured without aborting the batch.
pub struct CoverageBatchService;

impl CoverageBatchService {
    /// Run a batch of sensor coverage analyses using the global rayon pool.
    pub fn run(items: Vec<CoverageBatchItem>) -> LeibnizResult<CoverageBatchResponse> {
        Self::run_with_parallelism(items, None)
    }

    pub fn run_with_parallelism(
        items: Vec<CoverageBatchItem>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<CoverageBatchResponse> {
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

        run_observed("coverage.batch", || Self::run_inner(items, max_threads))
    }

    fn run_inner(
        items: Vec<CoverageBatchItem>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<CoverageBatchResponse> {
        let started = Instant::now();

        let run_one = |item: CoverageBatchItem| -> CoverageBatchItemResult {
            match Self::process_item(item) {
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

    fn process_item(item: CoverageBatchItem) -> LeibnizResult<CoverageItemResponse> {
        let sensor = item.sensor.validate()?.into_inner();

        let footprint_series = compute_footprint_series_ecl(
            &sensor,
            &item.positions_bf,
            &item.velocities_bf,
            &item.times,
            item.body_radius_km,
            item.footprint_stride,
            &item.footprint_config,
            item.frame_basis.as_deref(),
            item.body_center_ecl.as_deref(),
        );

        let grid = match item.grid_spec {
            Some(spec) => {
                let validated_spec = spec.validate()?.into_inner();
                Some(compute_coverage_grid(
                    &sensor,
                    &item.positions_bf,
                    &item.velocities_bf,
                    &item.times,
                    item.body_radius_km,
                    &validated_spec,
                ))
            }
            None => None,
        };

        Ok(CoverageItemResponse {
            footprint_series,
            grid,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::coverage::sensor::{FovGeometry, ObservationConstraints, PointingMode};

    fn circular_sensor() -> SensorSpec {
        SensorSpec::circular("test", 0.5) // ~28.6° half-angle
    }

    fn make_item(alt_km: f64, n_points: usize, with_grid: bool) -> CoverageBatchItem {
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
            positions_bf: positions,
            velocities_bf: velocities,
            times,
            sensor: circular_sensor(),
            body_radius_km: 6378.137,
            footprint_stride: 50,
            footprint_config: FootprintConfig::default(),
            grid_spec: if with_grid {
                Some(CoverageGridSpec {
                    resolution_deg: 5.0,
                    ..Default::default()
                })
            } else {
                None
            },
            frame_basis: None,
            body_center_ecl: None,
        }
    }

    #[test]
    fn batch_empty_returns_immediately() {
        let resp = CoverageBatchService::run(vec![]).unwrap();
        assert_eq!(resp.results.len(), 0);
        assert_eq!(resp.wall_time_ms, 0);
    }

    #[test]
    fn batch_single_item_produces_footprints() {
        let resp = CoverageBatchService::run(vec![make_item(500.0, 200, false)]).unwrap();
        assert_eq!(resp.results.len(), 1);
        assert_eq!(resp.success_count(), 1);
        match &resp.results[0] {
            CoverageBatchItemResult::Ok(r) => {
                assert!(
                    !r.footprint_series.epochs.is_empty(),
                    "should produce footprints"
                );
                assert!(r.grid.is_none());
            }
            CoverageBatchItemResult::Err(e) => panic!("item failed: {e}"),
        }
    }

    #[test]
    fn batch_single_item_with_grid() {
        let resp = CoverageBatchService::run(vec![make_item(500.0, 200, true)]).unwrap();
        match &resp.results[0] {
            CoverageBatchItemResult::Ok(r) => {
                assert!(r.grid.is_some(), "should produce grid");
            }
            CoverageBatchItemResult::Err(e) => panic!("item failed: {e}"),
        }
    }

    #[test]
    fn batch_multiple_items_preserves_order() {
        let items = vec![
            make_item(500.0, 100, false),
            make_item(800.0, 100, false),
            make_item(1200.0, 100, false),
        ];
        let resp = CoverageBatchService::run(items).unwrap();
        assert_eq!(resp.results.len(), 3);
        assert_eq!(resp.success_count(), 3);
    }

    #[test]
    fn batch_sequential_matches_parallel() {
        let make = || vec![make_item(500.0, 100, true), make_item(800.0, 100, true)];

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
            .map(|_| make_item(500.0, 10, false))
            .collect();
        let err = CoverageBatchService::run(items).expect_err("oversized batch should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn batch_captures_individual_failures() {
        let mut bad_item = make_item(500.0, 100, false);
        bad_item.sensor = SensorSpec {
            id: "bad".into(),
            fov: FovGeometry::Circular {
                half_angle_rad: -1.0,
            }, // invalid
            pointing: PointingMode::Nadir,
            constraints: ObservationConstraints::default(),
        };

        let items = vec![
            make_item(500.0, 100, false), // good
            bad_item,                     // bad
            make_item(800.0, 100, false), // good
        ];

        let resp = CoverageBatchService::run(items).unwrap();
        assert_eq!(resp.results.len(), 3);
        assert!(resp.results[0].is_ok());
        assert!(resp.results[1].is_err()); // bad item captured, not propagated
        assert!(resp.results[2].is_ok());
        assert_eq!(resp.success_count(), 2);
        assert_eq!(resp.failure_count(), 1);
    }
}
