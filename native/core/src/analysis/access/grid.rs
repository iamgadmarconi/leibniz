//! Access-based coverage grid computation.
//!
//! Rewrites coverage grid analysis to use [`compute_access()`] instead of
//! requiring pre-transformed body-fixed position arrays.  For each grid cell
//! a [`SurfacePoint`] is generated and `compute_access()` is called per
//! asset, with the resulting windows merged to produce per-cell figures of
//! merit (passes, dwell, revisit, gap).
//!
//! The grid is embarrassingly parallel — cells are evaluated via rayon
//! `par_iter`.

use std::sync::Arc;

use rayon::prelude::*;

use crate::{
    analysis::{
        access::{
            computation::{AccessConfig, AccessWindow, compute_access},
            constraint::{AccessConstraint, FovConstraint, SurfaceHorizonConstraint},
            provider::{BatchedSurfacePoint, StateProvider, SurfacePoint},
        },
        coverage::{
            grid::{CoverageCell, CoverageGridSpec, CoverageResult, CoverageSummary},
            sensor::SensorSpec,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validatable,
    },
};

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute a coverage grid using access primitives.
///
/// Instead of requiring pre-transformed body-fixed trajectory arrays, this
/// function generates a [`SurfacePoint`] for every grid cell and calls
/// [`compute_access()`] per (asset, cell) pair.  Multiple assets contribute
/// by merging their windows before computing figures of merit.
///
/// # Arguments
///
/// * `assets` — each entry is a `(StateProvider, SensorSpec)` pair
///   representing one spacecraft/sensor combination.
/// * `body_name` — name of the central body (e.g. `"earth"`).
/// * `body_radius_km` — equatorial radius of the central body.
/// * `grid_spec` — lat/lon bounds and resolution for the coverage grid.
/// * `constraints` — additional access constraints applied to every asset
///   (e.g. range, elevation, line-of-sight).  The per-sensor FOV constraint
///   is added automatically.
/// * `time_span` — `(start_et, end_et)` bounding the analysis interval.
/// * `sample_step_s` — sample interval in seconds for the coarse access search.
pub fn compute_coverage_grid(
    assets: &[(Box<dyn StateProvider>, SensorSpec)],
    body_name: &str,
    body_radius_km: f64,
    grid_spec: &CoverageGridSpec,
    constraints: &[Box<dyn AccessConstraint>],
    time_span: (f64, f64),
    sample_step_s: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<CoverageResult> {
    // --- 1. Validate inputs ---
    let _validated_grid = grid_spec.clone().validate()?;

    if time_span.1 <= time_span.0 {
        return Err(LeibnizError::validation(
            "time_span end must be after start",
        ));
    }
    if sample_step_s <= 0.0 || !sample_step_s.is_finite() {
        return Err(LeibnizError::validation(
            "sample_step_s must be positive and finite",
        ));
    }
    if assets.is_empty() {
        return Err(LeibnizError::validation("at least one asset is required"));
    }
    if body_radius_km <= 0.0 || !body_radius_km.is_finite() {
        return Err(LeibnizError::validation(
            "body_radius_km must be positive and finite",
        ));
    }

    let n_lat = grid_spec.n_lat();
    let n_lon = grid_spec.n_lon();
    let n_cells = n_lat * n_lon;

    if n_cells == 0 {
        return Ok(empty_result(n_lat, n_lon, grid_spec));
    }

    // --- 2. Generate grid points ---
    let grid_points: Vec<(f64, f64)> = (0..n_lat)
        .flat_map(|i| {
            let lat_deg = grid_spec.lat_bounds_deg[0] + (i as f64 + 0.5) * grid_spec.resolution_deg;
            (0..n_lon).map(move |j| {
                let lon_deg =
                    grid_spec.lon_bounds_deg[0] + (j as f64 + 0.5) * grid_spec.resolution_deg;
                (lat_deg, lon_deg)
            })
        })
        .collect();

    // Pre-build per-asset FOV constraints so we can reference them by index.
    let fov_constraints: Vec<FovConstraint> = assets
        .iter()
        .map(|(_, sensor)| FovConstraint::from_sensor(sensor))
        .collect();

    // --- 2b. Precompute body_fixed → J2000 rotations on the uniform sample
    // grid.  Every cell on the same body shares this cache; without it,
    // each cell would issue its own SPICE sxform calls per sample step
    // (≈1M serialized lock acquisitions for a 90×180 globe at 30s sampling
    // — the exact bottleneck this batch path was added to dissolve).
    //
    // If the SPICE backend can't satisfy the batched lookup (NullSpice in
    // unit tests, missing kernels at runtime), fall through to per-cell
    // uncached `SurfacePoint`s.  The per-cell `compute_access` already
    // swallows SPICE errors silently, so the result is consistent with
    // the legacy behaviour.
    let n_samples = ((time_span.1 - time_span.0) / sample_step_s).ceil() as usize + 1;
    let sample_times_vec: Vec<f64> = (0..n_samples)
        .map(|i| (time_span.0 + i as f64 * sample_step_s).min(time_span.1))
        .collect();
    let cache: Option<(Arc<Vec<f64>>, Arc<Vec<[[f64; 3]; 3]>>)> = ctx
        .spice()
        .validate_body_fixed_frame(body_name)
        .and_then(|frame| ctx.spice().pxform_batch(&frame, "J2000", &sample_times_vec))
        .ok()
        .map(|rotations| (Arc::new(sample_times_vec), Arc::new(rotations)));

    // --- 3. Parallel per-cell computation ---
    let cells: Vec<CoverageCell> = grid_points
        .par_iter()
        .map(|&(lat_deg, lon_deg)| {
            // Box the provider so the same `&dyn StateProvider` reference
            // works whether or not the rotation cache is available.
            let point: Box<dyn StateProvider> = match &cache {
                Some((times, rotations)) => Box::new(BatchedSurfacePoint::new(
                    lat_deg,
                    lon_deg,
                    0.0,
                    body_name,
                    body_radius_km,
                    Arc::clone(times),
                    sample_step_s,
                    Arc::clone(rotations),
                )),
                None => Box::new(SurfacePoint::new(
                    lat_deg,
                    lon_deg,
                    0.0,
                    body_name,
                    body_radius_km,
                )),
            };

            // Collect windows from all assets
            let mut all_windows: Vec<AccessWindow> = Vec::new();
            let horizon = SurfaceHorizonConstraint::new();

            for (asset_idx, (provider, _sensor)) in assets.iter().enumerate() {
                // Per-asset constraints = FOV + local surface horizon + global constraints.
                let fov = &fov_constraints[asset_idx];
                let mut per_asset: Vec<&dyn AccessConstraint> =
                    Vec::with_capacity(2 + constraints.len());
                per_asset.push(fov as &dyn AccessConstraint);
                per_asset.push(&horizon as &dyn AccessConstraint);
                for c in constraints.iter() {
                    per_asset.push(c.as_ref());
                }

                // Best-effort: if one asset fails for this cell (e.g. SPICE
                // kernel gap or out-of-bounds epoch), we still collect coverage
                // from the remaining assets.  This mirrors CoverageBatchService,
                // which captures per-item failures without aborting the batch.
                if let Ok(windows) = compute_access(
                    provider.as_ref(),
                    point.as_ref(),
                    &per_asset,
                    time_span,
                    sample_step_s,
                    &AccessConfig::default(),
                    ctx,
                ) {
                    all_windows.extend(windows);
                }
            }

            // Merge overlapping windows across assets
            let merged = merge_windows(all_windows);

            // Compute figures of merit
            windows_to_cell(lat_deg, lon_deg, &merged)
        })
        .collect();

    // --- 4. Assemble result with summary statistics ---
    let summary = build_summary(&cells);

    Ok(CoverageResult {
        cells,
        n_lat,
        n_lon,
        summary,
    })
}

// ---------------------------------------------------------------------------
// Window merging
// ---------------------------------------------------------------------------

/// Merge overlapping or adjacent access windows.
///
/// 1. Sort by `start_epoch_et`.
/// 2. Walk forward: if the next window starts before the current ends, extend
///    the current window.
fn merge_windows(mut windows: Vec<AccessWindow>) -> Vec<AccessWindow> {
    if windows.len() <= 1 {
        return windows;
    }

    windows.sort_by(|a, b| a.start_epoch_et.total_cmp(&b.start_epoch_et));

    let mut iter = windows.into_iter();
    // SAFETY: len > 1 checked above, so next() always succeeds.
    let mut current = iter.next().unwrap();
    let mut merged: Vec<AccessWindow> = Vec::new();

    for w in iter {
        if w.start_epoch_et <= current.end_epoch_et {
            // Overlapping or adjacent — extend.
            // tca/range fields retain the earlier window's values;
            // they are not meaningful for merged multi-asset windows.
            if w.end_epoch_et > current.end_epoch_et {
                current.end_epoch_et = w.end_epoch_et;
                current.duration_s = current.end_epoch_et - current.start_epoch_et;
            }
        } else {
            merged.push(current);
            current = w;
        }
    }
    merged.push(current);

    merged
}

// ---------------------------------------------------------------------------
// Figures of merit
// ---------------------------------------------------------------------------

/// Convert merged windows into a [`CoverageCell`].
///
/// Metrics match `CellScan::to_cell` in `coverage/grid.rs`:
/// - `num_passes` = number of merged windows
/// - `total_dwell_s` = sum of window durations
/// - `mean_revisit_s` = mean gap between consecutive windows (0 if < 2 passes)
/// - `max_gap_s` = largest gap between consecutive windows (0 if < 2 passes)
fn windows_to_cell(lat_deg: f64, lon_deg: f64, windows: &[AccessWindow]) -> CoverageCell {
    let num_passes = windows.len() as u32;
    let total_dwell_s: f64 = windows.iter().map(|w| w.duration_s).sum();

    let (mean_revisit_s, max_gap_s) = if windows.len() >= 2 {
        let mut gap_sum = 0.0_f64;
        let mut gap_max = 0.0_f64;
        let mut gap_count = 0_u32;

        for pair in windows.windows(2) {
            let gap = pair[1].start_epoch_et - pair[0].end_epoch_et;
            if gap > 0.0 {
                gap_sum += gap;
                gap_max = gap_max.max(gap);
                gap_count += 1;
            }
        }

        let mean = if gap_count > 0 {
            gap_sum / gap_count as f64
        } else {
            0.0
        };
        (mean, gap_max)
    } else {
        (0.0, 0.0)
    };

    CoverageCell {
        lat_deg,
        lon_deg,
        num_passes,
        total_dwell_s,
        mean_revisit_s,
        max_gap_s,
    }
}

// ---------------------------------------------------------------------------
// Summary statistics
// ---------------------------------------------------------------------------

/// Build area-weighted summary, matching `build_result()` in `coverage/grid.rs`.
fn build_summary(cells: &[CoverageCell]) -> CoverageSummary {
    let n_cells = cells.len();
    let mut weight_sum = 0.0_f64;
    let mut covered_weight = 0.0_f64;
    let mut revisit_weight_sum = 0.0_f64;
    let mut revisit_weighted = 0.0_f64;
    let mut max_gap = 0.0_f64;
    let mut total_passes = 0_u32;
    let mut n_covered = 0_usize;

    for cell in cells {
        let w = cell.lat_deg.to_radians().cos().abs();
        weight_sum += w;

        if cell.num_passes > 0 {
            covered_weight += w;
            n_covered += 1;
        }

        total_passes += cell.num_passes;
        max_gap = max_gap.max(cell.max_gap_s);

        if cell.mean_revisit_s > 0.0 {
            revisit_weighted += w * cell.mean_revisit_s;
            revisit_weight_sum += w;
        }
    }

    let coverage_fraction = if weight_sum > 0.0 {
        covered_weight / weight_sum
    } else {
        0.0
    };

    let mean_revisit_s = if revisit_weight_sum > 0.0 {
        revisit_weighted / revisit_weight_sum
    } else {
        0.0
    };

    CoverageSummary {
        coverage_fraction,
        mean_revisit_s,
        max_gap_s: max_gap,
        total_passes,
        n_cells,
        n_covered_cells: n_covered,
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn empty_result(n_lat: usize, n_lon: usize, spec: &CoverageGridSpec) -> CoverageResult {
    let mut cells = Vec::with_capacity(n_lat * n_lon);
    for i in 0..n_lat {
        let lat = spec.lat_bounds_deg[0] + (i as f64 + 0.5) * spec.resolution_deg;
        for j in 0..n_lon {
            let lon = spec.lon_bounds_deg[0] + (j as f64 + 0.5) * spec.resolution_deg;
            cells.push(CoverageCell {
                lat_deg: lat,
                lon_deg: lon,
                num_passes: 0,
                total_dwell_s: 0.0,
                mean_revisit_s: 0.0,
                max_gap_s: 0.0,
            });
        }
    }
    CoverageResult {
        cells,
        n_lat,
        n_lon,
        summary: CoverageSummary {
            coverage_fraction: 0.0,
            mean_revisit_s: 0.0,
            max_gap_s: 0.0,
            total_passes: 0,
            n_cells: n_lat * n_lon,
            n_covered_cells: 0,
        },
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::access::constraint::RangeConstraint,
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::context::Context,
    };

    /// Stub SPICE that returns errors — safe for tests where SPICE calls may
    /// be triggered indirectly (e.g. SurfacePoint via frame rotations).
    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            Err(crate::runtime::errors::LeibnizError::runtime("stub"))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Err(crate::runtime::errors::LeibnizError::runtime("stub"))
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Err(crate::runtime::errors::LeibnizError::runtime("stub"))
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            Err(crate::runtime::errors::LeibnizError::runtime("stub"))
        }
    }

    struct IdentitySpice;
    impl SpiceBackend for IdentitySpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            Err(crate::runtime::errors::LeibnizError::runtime("unused"))
        }
    }

    fn test_ctx() -> (NullSpice, BodyRegistry) {
        (NullSpice, BodyRegistry::new())
    }

    fn identity_ctx() -> (IdentitySpice, BodyRegistry) {
        (IdentitySpice, BodyRegistry::new())
    }

    // -------------------------------------------------------------------
    // Mock providers
    // -------------------------------------------------------------------

    /// Provider at a fixed position (never moves).
    struct FixedProvider {
        state: [f64; 6],
    }

    impl StateProvider for FixedProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// Build a simple nadir-pointing circular sensor with a given half-angle.
    fn test_sensor(half_angle_rad: f64) -> SensorSpec {
        SensorSpec::circular("test", half_angle_rad)
    }

    /// Build a range-only constraint as a boxed trait object.
    fn range_constraint(max_km: f64) -> Box<dyn AccessConstraint> {
        Box::new(RangeConstraint::new(max_km))
    }

    /// Build a single asset from a fixed provider and a sensor.
    fn fixed_asset(state: [f64; 6], half_angle_rad: f64) -> (Box<dyn StateProvider>, SensorSpec) {
        (
            Box::new(FixedProvider { state }),
            test_sensor(half_angle_rad),
        )
    }

    fn fixed_asset_with_sensor(
        state: [f64; 6],
        sensor: SensorSpec,
    ) -> (Box<dyn StateProvider>, SensorSpec) {
        (Box::new(FixedProvider { state }), sensor)
    }

    // -------------------------------------------------------------------
    // 1. Single asset, single pass
    // -------------------------------------------------------------------

    #[test]
    fn single_asset_single_pass() {
        // Verify figures of merit for a single access window.
        let windows = vec![AccessWindow {
            start_epoch_et: 50.0,
            end_epoch_et: 150.0,
            duration_s: 100.0,
            tca_epoch_et: 100.0,
            tca_range_km: 0.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }];

        let cell = windows_to_cell(0.0, 0.0, &windows);
        assert_eq!(cell.num_passes, 1);
        assert!((cell.total_dwell_s - 100.0).abs() < 1e-10);
        assert!((cell.mean_revisit_s).abs() < 1e-10);
        assert!((cell.max_gap_s).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 2. No access
    // -------------------------------------------------------------------

    #[test]
    fn no_access_empty_windows() {
        let cell = windows_to_cell(45.0, 90.0, &[]);
        assert_eq!(cell.num_passes, 0);
        assert!((cell.total_dwell_s).abs() < 1e-10);
        assert!((cell.mean_revisit_s).abs() < 1e-10);
        assert!((cell.max_gap_s).abs() < 1e-10);
        assert!((cell.lat_deg - 45.0).abs() < 1e-10);
        assert!((cell.lon_deg - 90.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 3. Full coverage — always in access
    // -------------------------------------------------------------------

    #[test]
    fn full_coverage_single_window() {
        let windows = vec![AccessWindow {
            start_epoch_et: 0.0,
            end_epoch_et: 1000.0,
            duration_s: 1000.0,
            tca_epoch_et: 500.0,
            tca_range_km: 100.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }];
        let cell = windows_to_cell(0.0, 0.0, &windows);
        assert_eq!(cell.num_passes, 1);
        assert!((cell.total_dwell_s - 1000.0).abs() < 1e-10);
        assert!((cell.mean_revisit_s).abs() < 1e-10);
        assert!((cell.max_gap_s).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 4. Multiple assets, window merging
    // -------------------------------------------------------------------

    #[test]
    fn multiple_assets_window_merging() {
        // Asset A: access from 0..100
        // Asset B: access from 80..200 (overlaps with A)
        // Asset C: access from 300..400 (separate)
        let windows = vec![
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 100.0,
                duration_s: 100.0,
                tca_epoch_et: 50.0,
                tca_range_km: 50.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 80.0,
                end_epoch_et: 200.0,
                duration_s: 120.0,
                tca_epoch_et: 140.0,
                tca_range_km: 40.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 300.0,
                end_epoch_et: 400.0,
                duration_s: 100.0,
                tca_epoch_et: 350.0,
                tca_range_km: 60.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];

        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 2, "overlapping windows should merge");
        // Merged window 1: 0..200
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[0].end_epoch_et - 200.0).abs() < 1e-10);
        // Merged window 2: 300..400
        assert!((merged[1].start_epoch_et - 300.0).abs() < 1e-10);
        assert!((merged[1].end_epoch_et - 400.0).abs() < 1e-10);

        // Verify cell metrics from merged windows
        let cell = windows_to_cell(0.0, 0.0, &merged);
        assert_eq!(cell.num_passes, 2);
        assert!((cell.total_dwell_s - 300.0).abs() < 1e-10); // 200 + 100
        // Gap between window 1 and 2: 300 - 200 = 100
        assert!((cell.mean_revisit_s - 100.0).abs() < 1e-10);
        assert!((cell.max_gap_s - 100.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 5. Grid dimensions match spec
    // -------------------------------------------------------------------

    #[test]
    fn grid_dimensions_match_spec() {
        let spec = CoverageGridSpec::region(-10.0, 10.0, -20.0, 20.0, 5.0);
        let n_lat = spec.n_lat();
        let n_lon = spec.n_lon();
        assert_eq!(n_lat, 4); // 20 / 5 = 4
        assert_eq!(n_lon, 8); // 40 / 5 = 8

        let result = empty_result(n_lat, n_lon, &spec);
        assert_eq!(result.n_lat, 4);
        assert_eq!(result.n_lon, 8);
        assert_eq!(result.cells.len(), 32);

        // Verify cell centers
        let first = &result.cells[0];
        assert!((first.lat_deg - (-10.0 + 2.5)).abs() < 1e-10); // -7.5
        assert!((first.lon_deg - (-20.0 + 2.5)).abs() < 1e-10); // -17.5
    }

    // -------------------------------------------------------------------
    // 6. Empty grid (zero cells)
    // -------------------------------------------------------------------

    #[test]
    fn empty_grid_zero_area() {
        // n_lat = ceil(0/1.0) = 0 (degenerate, but validation would
        // catch this in production). Test the empty_result path.
        let spec = CoverageGridSpec::region(0.0, 0.0, 0.0, 0.0, 1.0);
        // This would fail validation (lat_bounds[0] >= lat_bounds[1]),
        // but we can test empty_result directly.
        let result = empty_result(0, 0, &spec);
        assert_eq!(result.n_lat, 0);
        assert_eq!(result.n_lon, 0);
        assert!(result.cells.is_empty());
        assert!((result.summary.coverage_fraction).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 7. Edge: single cell grid
    // -------------------------------------------------------------------

    #[test]
    fn single_cell_grid() {
        let spec = CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, 1.0);
        let n_lat = 1;
        let n_lon = 1;
        let result = empty_result(n_lat, n_lon, &spec);
        assert_eq!(result.cells.len(), 1);
        assert!((result.cells[0].lat_deg - 0.5).abs() < 1e-10);
        assert!((result.cells[0].lon_deg - 0.5).abs() < 1e-10);
    }

    #[test]
    fn coverage_grid_rejects_antipodal_circular_fov_surface_point() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset(
            [body_radius + altitude, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, 170.0, 190.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .expect("coverage grid should compute");

        assert_eq!(result.cells.len(), 1);
        assert_eq!(result.cells[0].num_passes, 0);
    }

    #[test]
    fn coverage_grid_rejects_antipodal_rectangular_fov_surface_point() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let sensor = SensorSpec::rectangular(
            "rect",
            10.0_f64.to_radians(),
            10.0_f64.to_radians(),
        );
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset_with_sensor(
            [body_radius + altitude, 0.0, 0.0, 0.0, 7.5, 0.0],
            sensor,
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, 170.0, 190.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .expect("coverage grid should compute");

        assert_eq!(result.cells.len(), 1);
        assert_eq!(result.cells[0].num_passes, 0);
    }

    #[test]
    fn coverage_grid_keeps_subsatellite_surface_point_visible() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset(
            [body_radius + altitude, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .expect("coverage grid should compute");

        assert_eq!(result.cells.len(), 1);
        assert_eq!(result.cells[0].num_passes, 1);
    }

    // -------------------------------------------------------------------
    // 8. Figures of merit accuracy
    // -------------------------------------------------------------------

    #[test]
    fn figures_of_merit_multiple_passes() {
        // 3 passes with known gaps
        let windows = vec![
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 50.0,
                duration_s: 50.0,
                tca_epoch_et: 25.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 100.0,
                end_epoch_et: 200.0,
                duration_s: 100.0,
                tca_epoch_et: 150.0,
                tca_range_km: 20.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 500.0,
                end_epoch_et: 550.0,
                duration_s: 50.0,
                tca_epoch_et: 525.0,
                tca_range_km: 15.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];

        let cell = windows_to_cell(30.0, 60.0, &windows);
        assert_eq!(cell.num_passes, 3);
        assert!((cell.total_dwell_s - 200.0).abs() < 1e-10); // 50 + 100 + 50
        // Gaps: 100-50=50, 500-200=300.  Mean = (50+300)/2 = 175
        assert!((cell.mean_revisit_s - 175.0).abs() < 1e-10);
        assert!((cell.max_gap_s - 300.0).abs() < 1e-10);
        assert!((cell.lat_deg - 30.0).abs() < 1e-10);
        assert!((cell.lon_deg - 60.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // 9. Validation rejects bad inputs
    // -------------------------------------------------------------------

    #[test]
    fn rejects_invalid_time_span() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        // End before start
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (200.0, 100.0),
            1.0,
            &ctx,
        );
        assert!(result.is_err());

        // Equal start and end
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (100.0, 100.0),
            1.0,
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_empty_assets() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            1.0,
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_invalid_sample_step() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        // Zero step
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            0.0,
            &ctx,
        );
        assert!(result.is_err());

        // Negative step
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            -1.0,
            &ctx,
        );
        assert!(result.is_err());

        // Non-finite step
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            f64::NAN,
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_invalid_grid_spec() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        // lat_min > lat_max
        let grid_spec = CoverageGridSpec::region(50.0, 10.0, 0.0, 10.0, 1.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            1.0,
            &ctx,
        );
        assert!(result.is_err());
    }

    // -------------------------------------------------------------------
    // Window merge edge cases
    // -------------------------------------------------------------------

    #[test]
    fn merge_single_window() {
        let w = AccessWindow {
            start_epoch_et: 10.0,
            end_epoch_et: 20.0,
            duration_s: 10.0,
            tca_epoch_et: 15.0,
            tca_range_km: 5.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        };
        let merged = merge_windows(vec![w.clone()]);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et - 10.0).abs() < 1e-10);
    }

    #[test]
    fn merge_empty_windows() {
        let merged = merge_windows(vec![]);
        assert!(merged.is_empty());
    }

    #[test]
    fn merge_adjacent_windows_touching() {
        // Window A ends at 100, Window B starts at 100 — should merge
        let windows = vec![
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 100.0,
                duration_s: 100.0,
                tca_epoch_et: 50.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 100.0,
                end_epoch_et: 200.0,
                duration_s: 100.0,
                tca_epoch_et: 150.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[0].end_epoch_et - 200.0).abs() < 1e-10);
        assert!((merged[0].duration_s - 200.0).abs() < 1e-10);
    }

    #[test]
    fn merge_unsorted_windows() {
        // Windows given out of order; merge should sort first
        let windows = vec![
            AccessWindow {
                start_epoch_et: 300.0,
                end_epoch_et: 400.0,
                duration_s: 100.0,
                tca_epoch_et: 350.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 50.0,
                duration_s: 50.0,
                tca_epoch_et: 25.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[1].start_epoch_et - 300.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // Summary statistics
    // -------------------------------------------------------------------

    #[test]
    fn summary_all_covered() {
        let cells = vec![CoverageCell {
            lat_deg: 5.0,
            lon_deg: 5.0,
            num_passes: 3,
            total_dwell_s: 300.0,
            mean_revisit_s: 100.0,
            max_gap_s: 150.0,
        }];
        let summary = build_summary(&cells);
        assert!((summary.coverage_fraction - 1.0).abs() < 1e-10);
        assert_eq!(summary.n_cells, 1);
        assert_eq!(summary.n_covered_cells, 1);
        assert_eq!(summary.total_passes, 3);
        assert!((summary.max_gap_s - 150.0).abs() < 1e-10);
    }

    #[test]
    fn summary_no_coverage() {
        let cells = vec![CoverageCell {
            lat_deg: 5.0,
            lon_deg: 5.0,
            num_passes: 0,
            total_dwell_s: 0.0,
            mean_revisit_s: 0.0,
            max_gap_s: 0.0,
        }];
        let summary = build_summary(&cells);
        assert!((summary.coverage_fraction).abs() < 1e-10);
        assert_eq!(summary.n_covered_cells, 0);
        assert_eq!(summary.total_passes, 0);
    }

    #[test]
    fn summary_partial_coverage_area_weighted() {
        // Two cells: one at equator (cos(0) = 1.0), one at 60 deg (cos(60) = 0.5)
        // Cell i=0: lat = 0 + 0.5*10 = 5 deg, covered
        // Cell i=5: lat = 0 + 5.5*10 = 55 deg, not covered
        // We construct 9 cells, only first is covered
        let n_lat = 9;
        let mut cells = Vec::new();
        for i in 0..n_lat {
            let lat_deg = 0.0 + (i as f64 + 0.5) * 10.0;
            cells.push(CoverageCell {
                lat_deg,
                lon_deg: 5.0,
                num_passes: if i == 0 { 1 } else { 0 },
                total_dwell_s: if i == 0 { 100.0 } else { 0.0 },
                mean_revisit_s: 0.0,
                max_gap_s: 0.0,
            });
        }
        let summary = build_summary(&cells);
        assert_eq!(summary.n_cells, 9);
        assert_eq!(summary.n_covered_cells, 1);
        // coverage_fraction = cos(5 deg) / sum(cos(lat_i) for all cells)
        let w_covered = 5.0_f64.to_radians().cos();
        let w_total: f64 = (0..9)
            .map(|i| ((i as f64 + 0.5) * 10.0).to_radians().cos())
            .sum();
        let expected_frac = w_covered / w_total;
        assert!(
            (summary.coverage_fraction - expected_frac).abs() < 1e-10,
            "expected {expected_frac}, got {}",
            summary.coverage_fraction,
        );
    }

    // -------------------------------------------------------------------
    // Integration test: end-to-end with mock providers via range constraint
    // -------------------------------------------------------------------

    #[test]
    fn end_to_end_range_only() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Use a FixedProvider "satellite" at [500, 0, 0] and a range constraint.
        // The grid has one cell at (0, 0). The SurfacePoint at (0,0) on a body
        // of radius ~0 would be near the origin [0,0,0].
        // Since SurfacePoint.state_at() requires SPICE, we directly test the
        // internal functions instead.

        // Verify compute_coverage_grid validates and returns the right grid
        // structure even when SPICE isn't available (cells will have 0 passes
        // because SurfacePoint.state_at fails).
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> =
            vec![fixed_asset([500.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.5)];
        let grid_spec = CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, 1.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(1000.0)];

        // This will likely produce 0 passes because SurfacePoint needs SPICE,
        // but the function should not panic and should return a valid grid.
        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            10.0,
            &ctx,
        );
        assert!(result.is_ok());
        let r = result.unwrap();
        assert_eq!(r.n_lat, 1);
        assert_eq!(r.n_lon, 1);
        assert_eq!(r.cells.len(), 1);
        // Cell center should be at (0.5, 0.5) deg
        assert!((r.cells[0].lat_deg - 0.5).abs() < 1e-10);
        assert!((r.cells[0].lon_deg - 0.5).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // Merge duration is updated correctly
    // -------------------------------------------------------------------

    #[test]
    fn merge_updates_duration_on_extend() {
        // Window A: 0..100, Window B: 50..300 (extends A)
        let windows = vec![
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 100.0,
                duration_s: 100.0,
                tca_epoch_et: 50.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 50.0,
                end_epoch_et: 300.0,
                duration_s: 250.0,
                tca_epoch_et: 175.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[0].end_epoch_et - 300.0).abs() < 1e-10);
        assert!((merged[0].duration_s - 300.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // Coverage with zero-gap consecutive windows
    // -------------------------------------------------------------------

    #[test]
    fn consecutive_windows_zero_gap_mean_revisit() {
        // Two windows with no gap between them (adjacent, touching)
        // After merge they become one window, so revisit = 0.
        let windows = vec![
            AccessWindow {
                start_epoch_et: 0.0,
                end_epoch_et: 100.0,
                duration_s: 100.0,
                tca_epoch_et: 50.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
            AccessWindow {
                start_epoch_et: 100.0,
                end_epoch_et: 200.0,
                duration_s: 100.0,
                tca_epoch_et: 150.0,
                tca_range_km: 10.0,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            },
        ];
        let merged = merge_windows(windows);
        let cell = windows_to_cell(0.0, 0.0, &merged);
        assert_eq!(cell.num_passes, 1); // merged into one
        assert!((cell.total_dwell_s - 200.0).abs() < 1e-10);
        assert!((cell.mean_revisit_s).abs() < 1e-10);
    }
}
