//! Access-based coverage grid computation.
//!
//! Builds per-cell access windows by sampling each asset's switching function
//! `g(t)` over `[time_span.0, time_span.1]` at `sample_step_s`, detecting
//! sign-change crossings, refining each with Brent's method, and merging
//! overlapping windows from multiple assets before reducing to per-cell
//! coverage metrics (passes, dwell, revisit, gap).
//!
//! ## Performance
//!
//! For a global 1° grid (~64k cells) over a 24h LEO run at 30s sampling, the
//! naive cell × sample × asset matrix is ~170M switching-function evaluations
//! — most of them on cells the satellite never sees. The hot path is shaped
//! to avoid that:
//!
//! - **Observer-state hoist** — the trajectory state at each sample time is
//!   the same for every cell. Compute once per asset before [`par_iter`] and
//!   reuse, eliminating ~`n_cells×` redundant trajectory interpolation.
//! - **Spatial cap cull** — per sample, precompute sub-satellite
//!   `(lat_s, lon_s)` and footprint half-angle `λ` from the sensor's
//!   bounding FOV. In the per-cell loop, cells outside the cap of half-angle
//!   `λ` cannot satisfy the FOV constraint at this sample — short-circuit to
//!   `g = +∞` without entering the constraint chain.
//! - **SoA cell trig cache** — cell `sin/cos(lat)`, `sin/cos(lon)` live in
//!   parallel `Vec<f64>` slices for autovec-friendly inner loops.
//! - **Per-asset constraint slice hoist** — the `Vec<&dyn AccessConstraint>`
//!   built per asset is identical across cells; build once outside
//!   [`par_iter`].
//! - **No per-cell heap allocation** — the cell's body-fixed ECEF position
//!   and target J2000 state are computed inline from the SoA cache and the
//!   rotation cache, with no `Box<dyn StateProvider>` per cell.
//!
//! Brent refinement is preserved for sub-second window-edge accuracy. During
//! refinement only, observer state and rotation matrix are linearly
//! interpolated from the precomputed sample arrays — sub-step linearisation
//! over a 30s bracket is well within the rotational and orbital regularity
//! Brent assumes.

use std::sync::Arc;

use rayon::prelude::*;

use crate::{
    analysis::{
        access::{
            computation::{AccessConfig, AccessWindow, MAX_ACCESS_SAMPLES, refine_crossing},
            constraint::{AccessConstraint, FovConstraint, sensor_observation_constraints},
            provider::StateProvider,
        },
        coverage::{
            footprint::circular_footprint_angular_radius,
            grid::{CoverageCell, CoverageGridSpec, CoverageResult},
            scan::{self, CellTrigCache},
            sensor::SensorSpec,
        },
    },
    math::numerics::{
        interpolation::lerp_mat3,
        math::{mul_mat3_vec3, transpose_mul_mat3_vec3},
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

/// Compute a coverage grid from access primitives.
///
/// Generates a [`SurfacePoint`](super::provider::SurfacePoint)-equivalent
/// observation target for every grid cell and computes per-asset access
/// windows via [`compute_access`](super::computation::compute_access)-style
/// sampling. Multi-asset coverage merges windows before metric reduction.
///
/// # Arguments
///
/// * `assets` — one `(StateProvider, SensorSpec)` per spacecraft/sensor.
/// * `body_name` — central body key (e.g. `"earth"`).
/// * `body_radius_km` — equatorial radius of the central body.
/// * `grid_spec` — lat/lon bounds and resolution for the coverage grid.
/// * `constraints` — global access constraints applied to every asset.
///   Per-sensor constraints are added automatically: the [`FovConstraint`]
///   plus any constraints implied by the sensor's `ObservationConstraints`
///   (`max_range_km`, `min_solar_exclusion_rad`, `illumination`) via
///   [`sensor_observation_constraints`].
/// * `time_span` — `(start_et, end_et)` bounding the analysis interval.
/// * `sample_step_s` — sample interval in seconds for the coarse search.
#[allow(clippy::too_many_arguments)]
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
        return Ok(scan::empty_result(n_lat, n_lon, grid_spec));
    }

    // --- 2. Sample timeline ---
    let raw_n_samples = ((time_span.1 - time_span.0) / sample_step_s).ceil() + 1.0;
    if !raw_n_samples.is_finite() || raw_n_samples > MAX_ACCESS_SAMPLES as f64 {
        return Err(LeibnizError::validation(format!(
            "coverage grid sample count exceeds limit: reduce time_span or increase \
             sample_step_s (max {MAX_ACCESS_SAMPLES})"
        )));
    }
    let n_samples = raw_n_samples as usize;
    let sample_times: Vec<f64> = (0..n_samples)
        .map(|i| (time_span.0 + i as f64 * sample_step_s).min(time_span.1))
        .collect();

    // --- 3. Body-fixed → J2000 rotation cache (one entry per sample) ---
    //
    // Required for two things in the hot path:
    //   (a) the cell target J2000 state (rotation · cell_ecef) at each sample, and
    //   (b) the sub-satellite point used by the spatial cap cull
    //       (J2000 → body-fixed via rotation transpose, then geocentric lat/lon).
    //
    // If the SPICE backend can't satisfy the batched lookup (no kernels, stub
    // backend in tests), we have no body-fixed→J2000 link and the access
    // computation cannot proceed — return an empty result, matching the
    // pre-rewrite "all cells fail silently" semantics.
    let rotations: Arc<Vec<[[f64; 3]; 3]>> = match ctx
        .spice()
        .validate_body_fixed_frame(body_name)
        .and_then(|frame| ctx.spice().pxform_batch(&frame, "J2000", &sample_times))
    {
        Ok(r) => Arc::new(r),
        Err(_) => return Ok(scan::empty_result(n_lat, n_lon, grid_spec)),
    };

    // --- 4. Per-asset FOV + observation constraints + bounding half-angles ---
    let fov_constraints: Vec<FovConstraint> = assets
        .iter()
        .map(|(_, sensor)| FovConstraint::from_sensor(sensor))
        .collect();
    // Sensor ObservationConstraints become part of the constraint chain here:
    // max_range_km → RangeConstraint, min_solar_exclusion_rad →
    // AngularSeparationConstraint (vs the Sun), illumination → IlluminationConstraint.
    let observation_constraints: Vec<Vec<Box<dyn AccessConstraint>>> = assets
        .iter()
        .map(|(_, sensor)| sensor_observation_constraints(sensor, body_name))
        .collect();
    let bounding_half_angles: Vec<f64> = assets
        .iter()
        .map(|(_, sensor)| sensor.fov.max_half_angle_rad())
        .collect();

    // --- 5. Per-asset constraint slice hoist ---
    //
    // Identical for every cell — build once. Lifetimes: each slice borrows
    // from `fov_constraints`, `observation_constraints`, and `constraints`,
    // all alive for the duration of this function and therefore the par_iter
    // scope.
    let asset_constraints: Vec<Vec<&dyn AccessConstraint>> = (0..assets.len())
        .map(|asset_idx| {
            let observation = &observation_constraints[asset_idx];
            let mut v: Vec<&dyn AccessConstraint> =
                Vec::with_capacity(1 + observation.len() + constraints.len());
            v.push(&fov_constraints[asset_idx] as &dyn AccessConstraint);
            for c in observation.iter() {
                v.push(c.as_ref());
            }
            for c in constraints.iter() {
                v.push(c.as_ref());
            }
            v
        })
        .collect();

    // --- 6. Observer states per (asset, sample) ---
    //
    // The trajectory state at sample time `t` is identical for every cell;
    // hoisting this out of the per-cell loop is the single biggest win
    // documented in the module doc-comment.
    //
    // On per-sample provider failure we record `[NaN; 6]`; the cull/g eval
    // detects NaN and treats it as +∞ (no access at that sample). This
    // matches the pre-rewrite per-cell error swallowing.
    let obs_states: Vec<Vec<[f64; 6]>> = assets
        .iter()
        .map(|(provider, _)| {
            sample_times
                .iter()
                .map(|&t| provider.state_at(t, ctx).unwrap_or([f64::NAN; 6]))
                .collect()
        })
        .collect();

    // --- 7. Per-asset, per-sample sub-satellite cache for spatial cull ---
    let sat_caches: Vec<Vec<SatSampleCache>> = (0..assets.len())
        .map(|asset_idx| {
            build_sat_cache(
                &obs_states[asset_idx],
                &rotations,
                bounding_half_angles[asset_idx],
                body_radius_km,
            )
        })
        .collect();

    // --- 8. SoA cell trig cache ---
    let cells = CellTrigCache::from_spec(grid_spec);
    debug_assert_eq!(cells.n_cells, n_cells);
    debug_assert_eq!(cells.n_lat, n_lat);
    debug_assert_eq!(cells.n_lon, n_lon);

    // --- 9. Parallel per-cell scan ---
    let config = AccessConfig::default();
    let coverage_cells: Vec<CoverageCell> = (0..cells.n_cells)
        .into_par_iter()
        .map(|cell_idx| {
            scan_cell(
                cell_idx,
                &cells,
                grid_spec,
                body_radius_km,
                &sample_times,
                &rotations,
                &obs_states,
                &asset_constraints,
                &sat_caches,
                &config,
                ctx,
            )
        })
        .collect();

    // --- 10. Aggregate ---
    let summary = scan::build_summary(&coverage_cells);
    Ok(CoverageResult {
        cells: coverage_cells,
        n_lat,
        n_lon,
        summary,
    })
}

// ---------------------------------------------------------------------------
// Per-sample sub-satellite cache (spatial cull)
// ---------------------------------------------------------------------------

/// Per-sample geometry derived once for spatial culling.
///
/// `valid` is `false` when the observer state at this sample is non-finite
/// (provider failure, sub-surface altitude) — the cell loop treats these as
/// `g = +∞` without further computation.
#[derive(Clone, Copy)]
struct SatSampleCache {
    sin_lat_s: f64,
    cos_lat_s: f64,
    sin_lon_s: f64,
    cos_lon_s: f64,
    cos_lambda: f64,
    valid: bool,
}

impl SatSampleCache {
    const INVALID: Self = Self {
        sin_lat_s: 0.0,
        cos_lat_s: 0.0,
        sin_lon_s: 0.0,
        cos_lon_s: 0.0,
        cos_lambda: 0.0,
        valid: false,
    };
}

/// Build per-sample [`SatSampleCache`] for a single asset.
///
/// Transforms each observer J2000 position to body-fixed via the cached
/// rotation transpose, derives the geocentric sub-satellite latitude/longitude,
/// and the bounding cap half-angle `λ` from the sensor's worst-case FOV.
fn build_sat_cache(
    obs: &[[f64; 6]],
    rotations: &[[[f64; 3]; 3]],
    bounding_half_angle: f64,
    body_radius_km: f64,
) -> Vec<SatSampleCache> {
    debug_assert_eq!(obs.len(), rotations.len());
    obs.iter()
        .zip(rotations.iter())
        .map(|(state, rot)| {
            // Reject NaN/Inf observer states up front.
            if !state.iter().take(3).all(|v| v.is_finite()) {
                return SatSampleCache::INVALID;
            }
            let r_j2000 = [state[0], state[1], state[2]];
            // body_fixed = R^T · J2000 (R rows are the body-fixed basis in J2000).
            let r_bf = transpose_mul_mat3_vec3(rot, r_j2000);
            let (lat_s, lon_s, r_s) = scan::sub_satellite_point(r_bf);
            let altitude = r_s - body_radius_km;
            if altitude < 0.0 {
                return SatSampleCache::INVALID;
            }
            let lambda =
                circular_footprint_angular_radius(bounding_half_angle, altitude, body_radius_km);
            let (sin_lat_s, cos_lat_s) = lat_s.sin_cos();
            let (sin_lon_s, cos_lon_s) = lon_s.sin_cos();
            SatSampleCache {
                sin_lat_s,
                cos_lat_s,
                sin_lon_s,
                cos_lon_s,
                cos_lambda: lambda.cos(),
                valid: true,
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Per-cell scan
// ---------------------------------------------------------------------------

/// Scan a single cell across all assets and reduce to a [`CoverageCell`].
///
/// Streams `g(t)` once across the sample grid: each sample is evaluated with
/// the spatial cap short-circuit, the previous value is kept on the stack to
/// detect sign changes, and crossings refine inline via [`refine_at_segment`].
/// No `Vec<f64>` for `g_values` — at 64k cells × 3000 samples the materialised
/// vector would generate ~1.5 GB of transient allocation across the par_iter.
#[allow(clippy::too_many_arguments)]
fn scan_cell(
    cell_idx: usize,
    cells: &CellTrigCache,
    grid_spec: &CoverageGridSpec,
    body_radius_km: f64,
    sample_times: &[f64],
    rotations: &[[[f64; 3]; 3]],
    obs_states: &[Vec<[f64; 6]>],
    asset_constraints: &[Vec<&dyn AccessConstraint>],
    sat_caches: &[Vec<SatSampleCache>],
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> CoverageCell {
    let cell_ecef = cells.cell_ecef(cell_idx, body_radius_km);
    let i = cell_idx / cells.n_lon;
    let j = cell_idx % cells.n_lon;
    let lat_deg = grid_spec.lat_bounds_deg[0] + (i as f64 + 0.5) * grid_spec.resolution_deg;
    let lon_deg = grid_spec.lon_bounds_deg[0] + (j as f64 + 0.5) * grid_spec.resolution_deg;

    let cell_sin_lat = cells.sin_lat[cell_idx];
    let cell_cos_lat = cells.cos_lat[cell_idx];
    let cell_sin_lon = cells.sin_lon[cell_idx];
    let cell_cos_lon = cells.cos_lon[cell_idx];

    // Most cells see zero passes once the spatial cap cull fires — pre-size for
    // a typical sub-polar LEO ground-track count to avoid early reallocations
    // for the cells that do see passes.
    let mut all_windows: Vec<AccessWindow> = Vec::with_capacity(8);
    let n_samples = sample_times.len();
    debug_assert!(n_samples >= 1);

    for (obs, (constraints, sat)) in obs_states
        .iter()
        .zip(asset_constraints.iter().zip(sat_caches.iter()))
    {
        let constraints: &[&dyn AccessConstraint] = constraints;

        // Sample-grid g, with spatial cap short-circuit.
        let g_at_sample = |sample_idx: usize| -> f64 {
            let s = sat[sample_idx];
            if !s.valid {
                return f64::INFINITY;
            }
            // Cap test: does this cell lie within the satellite's bounding
            // footprint at this sample?  cos(d) >= cos(lambda) iff inside.
            if !scan::inside_circular_cap(
                s.sin_lat_s,
                s.cos_lat_s,
                s.sin_lon_s,
                s.cos_lon_s,
                cell_sin_lat,
                cell_cos_lat,
                cell_sin_lon,
                cell_cos_lon,
                s.cos_lambda,
            ) {
                return f64::INFINITY;
            }
            // Inside the bounding cap — evaluate the constraint chain.
            let tgt = target_state(rotations[sample_idx], cell_ecef);
            constraints
                .iter()
                .map(|c| c.g(sample_times[sample_idx], &obs[sample_idx], &tgt, ctx))
                .fold(f64::NEG_INFINITY, f64::max)
        };

        // Streaming sign-change detection: only `g_prev` is kept on the stack.
        let mut g_prev = g_at_sample(0);
        let mut access_start: Option<f64> = if g_prev < 0.0 {
            Some(sample_times[0])
        } else {
            None
        };
        for idx in 1..n_samples {
            let g_curr = g_at_sample(idx);
            if g_prev >= 0.0 && g_curr < 0.0 {
                let t_start = refine_at_segment(
                    idx - 1,
                    sample_times,
                    obs,
                    rotations,
                    constraints,
                    cell_ecef,
                    config,
                    ctx,
                );
                access_start = Some(t_start);
            } else if g_prev < 0.0
                && g_curr >= 0.0
                && let Some(t_start) = access_start.take()
            {
                let t_end = refine_at_segment(
                    idx - 1,
                    sample_times,
                    obs,
                    rotations,
                    constraints,
                    cell_ecef,
                    config,
                    ctx,
                );
                all_windows.push(simple_window(t_start, t_end));
            }
            g_prev = g_curr;
        }
        if let Some(t_start) = access_start {
            all_windows.push(simple_window(t_start, sample_times[n_samples - 1]));
        }
    }

    // Merge overlapping windows across assets, then reduce to cell metrics.
    let merged = merge_windows(all_windows);
    windows_to_cell(lat_deg, lon_deg, &merged)
}

// ---------------------------------------------------------------------------
// Math helpers — kept inline so the cell loop monomorphises tightly.
// ---------------------------------------------------------------------------

/// Cell J2000 state from cached body-fixed→J2000 rotation and the cell ECEF.
///
/// Velocity is zeroed: no constraint used by the grid path consumes target
/// velocity. (Body rotation is implicit in the per-sample rotation; the
/// FOV/range/LOS constraints only read the position triplet.)
#[inline]
fn target_state(rot: [[f64; 3]; 3], ecef: [f64; 3]) -> [f64; 6] {
    let p = mul_mat3_vec3(rot, ecef);
    [p[0], p[1], p[2], 0.0, 0.0, 0.0]
}

/// Brent-refine a sign-change crossing in segment `seg`
/// (between `sample_times[seg]` and `sample_times[seg+1]`).
///
/// The bracket is known to the caller, so we skip the binary search the
/// general `compute_access` does in favour of a direct fractional offset.
/// Inside Brent, observer state and rotation are linearly interpolated from
/// the precomputed sample arrays — sub-step linearisation over a 30s bracket
/// is well within the rotational and orbital regularity Brent assumes.
#[allow(clippy::too_many_arguments)]
fn refine_at_segment(
    seg: usize,
    sample_times: &[f64],
    obs: &[[f64; 6]],
    rotations: &[[[f64; 3]; 3]],
    constraints: &[&dyn AccessConstraint],
    cell_ecef: [f64; 3],
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> f64 {
    let t_lo = sample_times[seg];
    let t_hi = sample_times[seg + 1];
    let span = t_hi - t_lo;
    let g = |t: f64| -> f64 {
        let frac = if span > 0.0 { (t - t_lo) / span } else { 0.0 };
        let obs_t = lerp_state6(obs[seg], obs[seg + 1], frac);
        let rot_t = lerp_mat3(&rotations[seg], &rotations[seg + 1], frac);
        let tgt = target_state(rot_t, cell_ecef);
        constraints
            .iter()
            .map(|c| c.g(t, &obs_t, &tgt, ctx))
            .fold(f64::NEG_INFINITY, f64::max)
    };
    refine_crossing(&g, t_lo, t_hi, config)
}

#[inline]
fn lerp_state6(a: [f64; 6], b: [f64; 6], frac: f64) -> [f64; 6] {
    [
        a[0] + (b[0] - a[0]) * frac,
        a[1] + (b[1] - a[1]) * frac,
        a[2] + (b[2] - a[2]) * frac,
        a[3] + (b[3] - a[3]) * frac,
        a[4] + (b[4] - a[4]) * frac,
        a[5] + (b[5] - a[5]) * frac,
    ]
}

/// Build a minimal [`AccessWindow`] for the grid path.
///
/// `tca_*` fields are not consumed by [`windows_to_cell`] — set to the bracket
/// midpoint and zero range as placeholders.  Going through golden-section TCA
/// search per crossing would re-introduce the per-cell SPICE cost we just
/// hoisted out.
#[inline]
fn simple_window(t_start: f64, t_end: f64) -> AccessWindow {
    AccessWindow {
        start_epoch_et: t_start,
        end_epoch_et: t_end,
        duration_s: t_end - t_start,
        tca_epoch_et: 0.5 * (t_start + t_end),
        tca_range_km: 0.0,
        max_elevation_rad: None,
        observer_id: None,
        target_id: None,
    }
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
/// Metrics match `CellScan::to_cell` in [`super::super::coverage::grid`]:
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

    /// Stub SPICE that returns errors — coverage_grid early-returns to an
    /// empty result without exercising per-cell access.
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
        fn pxform_batch(&self, _: &str, _: &str, ets: &[f64]) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
            Ok(vec![
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                ets.len()
            ])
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

    fn test_sensor(half_angle_rad: f64) -> SensorSpec {
        SensorSpec::circular("test", half_angle_rad)
    }

    fn range_constraint(max_km: f64) -> Box<dyn AccessConstraint> {
        Box::new(RangeConstraint::new(max_km))
    }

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
    // Window merge tests (independent of grid orchestration)
    // -------------------------------------------------------------------

    #[test]
    fn merge_single_window() {
        let merged = merge_windows(vec![simple_window(10.0, 20.0)]);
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
        let windows = vec![simple_window(0.0, 100.0), simple_window(100.0, 200.0)];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[0].end_epoch_et - 200.0).abs() < 1e-10);
        assert!((merged[0].duration_s - 200.0).abs() < 1e-10);
    }

    #[test]
    fn merge_unsorted_windows() {
        let windows = vec![simple_window(300.0, 400.0), simple_window(0.0, 50.0)];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].start_epoch_et).abs() < 1e-10);
        assert!((merged[1].start_epoch_et - 300.0).abs() < 1e-10);
    }

    #[test]
    fn merge_overlapping_extends_duration() {
        let windows = vec![simple_window(0.0, 100.0), simple_window(50.0, 300.0)];
        let merged = merge_windows(windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].end_epoch_et - 300.0).abs() < 1e-10);
        assert!((merged[0].duration_s - 300.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // windows_to_cell figures of merit
    // -------------------------------------------------------------------

    #[test]
    fn no_access_returns_zeroed_cell() {
        let cell = windows_to_cell(45.0, 90.0, &[]);
        assert_eq!(cell.num_passes, 0);
        assert!((cell.total_dwell_s).abs() < 1e-10);
        assert!((cell.mean_revisit_s).abs() < 1e-10);
        assert!((cell.max_gap_s).abs() < 1e-10);
        assert!((cell.lat_deg - 45.0).abs() < 1e-10);
        assert!((cell.lon_deg - 90.0).abs() < 1e-10);
    }

    #[test]
    fn three_passes_compute_mean_and_max_gap() {
        let windows = vec![
            simple_window(0.0, 50.0),
            simple_window(100.0, 200.0),
            simple_window(500.0, 550.0),
        ];
        let cell = windows_to_cell(30.0, 60.0, &windows);
        assert_eq!(cell.num_passes, 3);
        assert!((cell.total_dwell_s - 200.0).abs() < 1e-10);
        // Gaps: 100-50=50, 500-200=300.  Mean = (50+300)/2 = 175.
        assert!((cell.mean_revisit_s - 175.0).abs() < 1e-10);
        assert!((cell.max_gap_s - 300.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // lerp helpers
    // -------------------------------------------------------------------

    #[test]
    fn lerp_state6_endpoints() {
        let a = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let b = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
        assert_eq!(lerp_state6(a, b, 0.0), a);
        assert_eq!(lerp_state6(a, b, 1.0), b);
    }

    // -------------------------------------------------------------------
    // Top-level validation
    // -------------------------------------------------------------------

    #[test]
    fn rejects_invalid_time_span() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        // End before start.
        assert!(
            compute_coverage_grid(
                &assets,
                "earth",
                6378.0,
                &grid_spec,
                &constraints,
                (200.0, 100.0),
                1.0,
                &ctx,
            )
            .is_err()
        );

        // Equal start and end.
        assert!(
            compute_coverage_grid(
                &assets,
                "earth",
                6378.0,
                &grid_spec,
                &constraints,
                (100.0, 100.0),
                1.0,
                &ctx,
            )
            .is_err()
        );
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

        for step in [0.0, -1.0, f64::NAN] {
            let result = compute_coverage_grid(
                &assets,
                "earth",
                6378.0,
                &grid_spec,
                &constraints,
                (0.0, 100.0),
                step,
                &ctx,
            );
            assert!(result.is_err(), "expected error for sample_step_s={step}");
        }
    }

    #[test]
    fn rejects_pathological_sample_count() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            6378.0,
            &grid_spec,
            &constraints,
            (0.0, 31_536_000.0),
            0.01,
            &ctx,
        );
        assert!(
            result.is_err(),
            "pathological sample counts must fail validation instead of allocating"
        );
    }

    #[test]
    fn rejects_invalid_grid_spec() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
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

    #[test]
    fn rejects_invalid_body_radius() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset([0.0; 6], 0.5)];
        let grid_spec = CoverageGridSpec::default();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(500.0)];

        for r in [0.0, -1.0, f64::INFINITY, f64::NAN] {
            let result = compute_coverage_grid(
                &assets,
                "earth",
                r,
                &grid_spec,
                &constraints,
                (0.0, 100.0),
                1.0,
                &ctx,
            );
            assert!(result.is_err(), "expected error for body_radius_km={r}");
        }
    }

    // -------------------------------------------------------------------
    // End-to-end with stub SPICE — early-returns to empty result.
    // -------------------------------------------------------------------

    #[test]
    fn end_to_end_no_spice_returns_empty_grid() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> =
            vec![fixed_asset([500.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.5)];
        let grid_spec = CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, 1.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(1000.0)];

        let r = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            10.0,
            &ctx,
        )
        .unwrap();
        assert_eq!(r.n_lat, 1);
        assert_eq!(r.n_lon, 1);
        assert_eq!(r.cells.len(), 1);
        assert!((r.cells[0].lat_deg - 0.5).abs() < 1e-10);
        assert!((r.cells[0].lon_deg - 0.5).abs() < 1e-10);
        assert_eq!(r.cells[0].num_passes, 0);
    }

    #[test]
    fn coverage_grid_keeps_subsatellite_circular_fov_surface_point_visible() {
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
    fn coverage_grid_keeps_subsatellite_rectangular_fov_surface_point_visible() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let sensor = SensorSpec::rectangular("rect", 10.0_f64.to_radians(), 10.0_f64.to_radians());
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset_with_sensor(
            [body_radius + altitude, 0.0, 0.0, 0.0, 7.5, 0.0],
            sensor,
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

    #[test]
    fn coverage_grid_rejects_antipodal_rectangular_fov_surface_point() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let sensor = SensorSpec::rectangular("rect", 10.0_f64.to_radians(), 10.0_f64.to_radians());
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

    // -------------------------------------------------------------------
    // Sensor ObservationConstraints wiring
    // -------------------------------------------------------------------

    #[test]
    fn sensor_max_range_filters_coverage() {
        use crate::analysis::coverage::sensor::ObservationConstraints;

        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let altitude = 500.0;
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let run = |max_range_km: Option<f64>| {
            let sensor =
                test_sensor(10.0_f64.to_radians()).with_constraints(ObservationConstraints {
                    max_range_km,
                    ..Default::default()
                });
            let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset_with_sensor(
                [body_radius + altitude, 0.0, 0.0, 0.0, 7.5, 0.0],
                sensor,
            )];
            compute_coverage_grid(
                &assets,
                "earth",
                body_radius,
                &grid_spec,
                &constraints,
                (0.0, 60.0),
                60.0,
                &ctx,
            )
            .expect("coverage grid should compute")
        };

        // Baseline: the sub-satellite cell is visible without a range limit.
        assert_eq!(run(None).cells[0].num_passes, 1);
        // Slant range to the sub-satellite cell is ~500 km: a 100 km limit
        // must now filter the pass (previously silently ignored).
        assert_eq!(run(Some(100.0)).cells[0].num_passes, 0);
        // A generous limit keeps the pass.
        assert_eq!(run(Some(1000.0)).cells[0].num_passes, 1);
    }

    #[test]
    fn sensor_illumination_requirement_fails_safe_without_sun_ephemeris() {
        use crate::analysis::coverage::sensor::{IlluminationRequirement, ObservationConstraints};

        // IdentitySpice has no Sun ephemeris and the registry is empty, so an
        // illumination requirement must fail safe to "no access" — proving the
        // requirement is consumed by the constraint chain (it used to be
        // silently ignored, yielding a pass).
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let sensor = test_sensor(10.0_f64.to_radians()).with_constraints(ObservationConstraints {
            illumination: IlluminationRequirement::Sunlit,
            ..Default::default()
        });
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset_with_sensor(
            [body_radius + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            sensor,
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

        assert_eq!(result.cells[0].num_passes, 0);
    }

    // -------------------------------------------------------------------
    // SatSampleCache invalid path
    // -------------------------------------------------------------------

    #[test]
    fn sat_cache_marks_nan_observer_invalid() {
        let obs = vec![[f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(&obs, &rotations, 0.5, 6378.0);
        assert!(!cache[0].valid);
    }

    #[test]
    fn sat_cache_marks_subsurface_observer_invalid() {
        // Observer below surface (radius < body_radius) — altitude < 0.
        let obs = vec![[100.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(&obs, &rotations, 0.5, 6378.0);
        assert!(!cache[0].valid);
    }

    #[test]
    fn sat_cache_valid_for_leo_observer() {
        // Observer at 7000 km along +X in J2000 — body-fixed via identity rotation
        // gives sub-satellite at lat=0, lon=0 (since pos = [7000, 0, 0]).
        let obs = vec![[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(&obs, &rotations, 0.3, 6378.0);
        assert!(cache[0].valid);
        // sin(lat=0) = 0, cos(lat=0) = 1
        assert!(cache[0].sin_lat_s.abs() < 1e-10);
        assert!((cache[0].cos_lat_s - 1.0).abs() < 1e-10);
        // sin(lon=0) = 0, cos(lon=0) = 1
        assert!(cache[0].sin_lon_s.abs() < 1e-10);
        assert!((cache[0].cos_lon_s - 1.0).abs() < 1e-10);
    }
}
