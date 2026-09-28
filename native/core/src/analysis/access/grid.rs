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
//! - **Spatial cap cull** — per sample, intersect the actual sensor boresight
//!   with the body and derive a proof-backed cap enclosing the circular cone
//!   around it. If that proof is unavailable, scan the whole grid. Cells
//!   outside a proven cap cannot satisfy the FOV constraint at this sample —
//!   short-circuit to `g = +∞` without entering the constraint chain.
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
            computation::{AccessConfig, ValidatedAccessConfig},
            constraint::{
                AccessConstraint, ConstraintWork, FovConstraint, FramedEndpointStates,
                SurfaceHorizonConstraint, checked_constraint_value_in_frame,
                sensor_observation_constraints,
            },
            provider::{AlignedStateProvider, StateProvider, validate_provider_time_span},
            switching::{SwitchingEvaluation, find_switching_windows},
        },
        budget::{AnalysisBudget, SampleGrid},
        coverage::{
            grid::{CoverageCell, CoverageGridSpec, CoverageResult},
            scan::{self, CellTrigCache},
            sensor::ValidatedSensorSpec,
        },
        interval::{EphemerisInterval, coalesce_connected_intervals},
    },
    environment::{
        bodies::IntoBodyRegistryKey,
        frames::{Frame, LocalOrbitalBasis},
    },
    math::numerics::{
        interpolation::lerp_mat3,
        math::{mul_mat3_vec3, transpose_mul_mat3_vec3},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute a coverage grid from access primitives.
///
/// Generates a [`BodySurfacePoint`](super::provider::BodySurfacePoint)-equivalent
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
///   and surface-horizon visibility, plus any constraints implied by the
///   sensor's `ObservationConstraints` (`max_range_km`,
///   `min_solar_exclusion_rad`, `illumination`) via
///   [`sensor_observation_constraints`].
/// * `time_span` — `(start_et, end_et)` bounding the analysis interval.
/// * `sample_step_s` — sample interval in seconds for the coarse search.
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
pub fn compute_coverage_grid(
    assets: &[(Box<dyn StateProvider>, ValidatedSensorSpec)],
    body_name: impl IntoBodyRegistryKey,
    body_radius_km: f64,
    grid_spec: &CoverageGridSpec,
    constraints: &[Box<dyn AccessConstraint>],
    time_span: (f64, f64),
    sample_step_s: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<CoverageResult> {
    compute_coverage_grid_with_budget(
        assets,
        body_name,
        body_radius_km,
        grid_spec,
        constraints,
        time_span,
        sample_step_s,
        AnalysisBudget::default(),
        ctx,
    )
}

/// Compute a coverage grid under an explicit checked resource budget.
#[expect(
    clippy::too_many_arguments,
    reason = "The explicit budget is part of the public request contract; grouping the domain inputs would obscure their meaning."
)]
pub fn compute_coverage_grid_with_budget(
    assets: &[(Box<dyn StateProvider>, ValidatedSensorSpec)],
    body_name: impl IntoBodyRegistryKey,
    body_radius_km: f64,
    grid_spec: &CoverageGridSpec,
    constraints: &[Box<dyn AccessConstraint>],
    time_span: (f64, f64),
    sample_step_s: f64,
    budget: AnalysisBudget,
    ctx: &Context<'_>,
) -> LeibnizResult<CoverageResult> {
    let body_name = body_name.into_body_registry_key();
    // --- 1. Validate all work-shaping inputs before allocation/provider use ---
    if assets.is_empty() {
        return Err(LeibnizError::validation("at least one asset is required"));
    }
    if body_radius_km <= 0.0 || !body_radius_km.is_finite() {
        return Err(LeibnizError::validation(
            "body_radius_km must be positive and finite",
        ));
    }
    let dimensions = grid_spec.dimensions_with_budget(budget)?;
    let sample_grid = SampleGrid::with_budget(time_span, sample_step_s, budget)?;
    let supplied_work =
        ConstraintWork::sum(constraints.iter().map(|constraint| constraint.as_ref()))?;
    let constraint_work =
        ConstraintWork::for_coverage(assets.iter().map(|(_, sensor)| sensor), supplied_work)?;
    budget.checked_total_work(&[
        ("samples", sample_grid.sample_count()),
        ("cells", dimensions.n_cells()),
        (
            "constraint leaf evaluations per cell",
            constraint_work.leaf_evaluations(),
        ),
    ])?;
    let config = AccessConfig::default().validate_with_budget(budget)?;
    let n_lat = dimensions.n_lat();
    let n_lon = dimensions.n_lon();
    let n_cells = dimensions.n_cells();

    // Coverage cell states are body-centered J2000. Require every asset to
    // cover the complete interval before any interpolation can clamp, then
    // route every state through the same authoritative frame transformer.
    let coverage_frame = Frame::body_j2000(&body_name);
    let aligned_providers: Vec<AlignedStateProvider<'_>> = assets
        .iter()
        .enumerate()
        .map(|(asset_index, (provider, _))| {
            let role = format!("coverage asset {asset_index}");
            validate_provider_time_span(&role, provider.as_ref(), time_span)?;
            AlignedStateProvider::new(role, provider.as_ref(), coverage_frame.clone())
        })
        .collect::<LeibnizResult<_>>()?;

    // --- 2. Sample timeline ---
    let sample_times = sample_grid.materialize()?;

    // --- 3. Body-fixed → J2000 rotation cache (one entry per sample) ---
    //
    // Required for two things in the hot path:
    //   (a) the cell target J2000 state (rotation · cell_ecef) at each sample, and
    //   (b) the observer and actual boresight body-fixed vectors used to prove
    //       each optional surface-cap cull.
    //
    // A body-fixed→J2000 link is infrastructure, not a visibility condition.
    // Missing capability or transform data therefore aborts the calculation
    // instead of producing a successful empty CoverageResult.
    let rotations: Arc<Vec<[[f64; 3]; 3]>> = Arc::new(
        ctx.spice()
            .validate_body_fixed_frame(body_name.as_str())
            .and_then(|frame| ctx.spice().pxform_batch(&frame, "J2000", &sample_times))
            .map_err(|error| {
                LeibnizError::runtime(format!(
                    "coverage body-fixed frame transform failed for '{}': {error}",
                    body_name.as_str()
                ))
            })?,
    );

    // --- 4. Per-asset FOV + observation constraints ---
    let fov_constraints: Vec<FovConstraint> = assets
        .iter()
        .map(|(_, sensor)| FovConstraint::from_sensor(sensor))
        .collect();
    // Sensor ObservationConstraints become part of the constraint chain here:
    // max_range_km → RangeConstraint, min_solar_exclusion_rad →
    // AngularSeparationConstraint (vs the Sun), illumination → IlluminationConstraint.
    let observation_constraints: Vec<Vec<Box<dyn AccessConstraint>>> = assets
        .iter()
        .map(|(_, sensor)| sensor_observation_constraints(sensor, &body_name))
        .collect::<LeibnizResult<_>>()?;
    // --- 5. Per-asset constraint slice hoist ---
    //
    // Identical for every cell — build once. Lifetimes: each slice borrows
    // from `fov_constraints`, `observation_constraints`, and `constraints`,
    // all alive for the duration of this function and therefore the par_iter
    // scope.
    // Surface visibility is exact domain geometry. It must remain in the
    // constraint chain even when a spatial-cap proof is unavailable, rather
    // than being an accidental side effect of culling.
    let surface_horizon = SurfaceHorizonConstraint::new();
    let asset_constraints: Vec<Vec<&dyn AccessConstraint>> = (0..assets.len())
        .map(|asset_idx| {
            let observation = &observation_constraints[asset_idx];
            let mut v: Vec<&dyn AccessConstraint> =
                Vec::with_capacity(2 + observation.len() + constraints.len());
            v.push(&fov_constraints[asset_idx] as &dyn AccessConstraint);
            v.push(&surface_horizon as &dyn AccessConstraint);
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
    // Provider failures abort before the per-cell parallel scan; no synthetic
    // state may enter either coarse evaluation or edge refinement.
    let obs_states: Vec<Vec<[f64; 6]>> = aligned_providers
        .iter()
        .enumerate()
        .map(|(asset_index, provider)| {
            sample_times
                .iter()
                .enumerate()
                .map(|(sample_index, &epoch_et)| {
                    provider.state_at(epoch_et, ctx).map_err(|error| {
                        LeibnizError::runtime(format!(
                            "coverage asset {asset_index} state provider failed at sample {sample_index} (epoch {epoch_et}): {error}"
                        ))
                    })
                })
                .collect::<LeibnizResult<Vec<_>>>()
        })
        .collect::<LeibnizResult<Vec<_>>>()?;

    // --- 7. Per-asset, per-sample proof cache for spatial culling ---
    let sat_caches: Vec<Vec<SatSampleCache>> = (0..assets.len())
        .map(|asset_idx| {
            build_sat_cache(
                &obs_states[asset_idx],
                &rotations,
                &assets[asset_idx].1,
                body_radius_km,
                asset_idx,
            )
        })
        .collect::<LeibnizResult<Vec<_>>>()?;

    // --- 8. SoA cell trig cache ---
    let cells = CellTrigCache::from_spec(grid_spec, dimensions);
    debug_assert_eq!(cells.n_cells, n_cells);
    debug_assert_eq!(cells.n_lat, n_lat);
    debug_assert_eq!(cells.n_lon, n_lon);

    // --- 9. Parallel per-cell scan ---
    let coverage_cells: Vec<CoverageCell> = (0..cells.n_cells)
        .into_par_iter()
        .map(|cell_idx| {
            scan_cell(
                cell_idx,
                &cells,
                grid_spec,
                body_radius_km,
                sample_grid,
                &sample_times,
                &rotations,
                &obs_states,
                &asset_constraints,
                &sat_caches,
                &coverage_frame,
                &config,
                ctx,
            )
        })
        .collect::<LeibnizResult<Vec<_>>>()?;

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
// Per-sample proof cache (spatial culling)
// ---------------------------------------------------------------------------

/// Per-sample proof object for spatial culling.
#[derive(Clone, Copy)]
struct SatSampleCache {
    cap: Option<scan::ConservativeSurfaceCap>,
}

impl SatSampleCache {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    #[inline]
    fn may_contain(self, sin_lat: f64, cos_lat: f64, sin_lon: f64, cos_lon: f64) -> bool {
        self.cap
            .is_none_or(|cap| cap.contains_trig(sin_lat, cos_lat, sin_lon, cos_lon))
    }
}

/// Build per-sample [`SatSampleCache`] for a single asset.
///
/// Transforms each observer and its actual sensor boresight to body-fixed,
/// then asks the shared geometry oracle for a conservative surface cap. A
/// missing cap is an intentional no-cull fallback, never an empty footprint.
fn build_sat_cache(
    obs: &[[f64; 6]],
    rotations: &[[[f64; 3]; 3]],
    sensor: &ValidatedSensorSpec,
    body_radius_km: f64,
    asset_index: usize,
) -> LeibnizResult<Vec<SatSampleCache>> {
    debug_assert_eq!(obs.len(), rotations.len());
    obs.iter()
        .zip(rotations.iter())
        .enumerate()
        .map(|(sample_index, (state, rot))| {
            if !state.iter().all(|value| value.is_finite()) {
                return Err(LeibnizError::runtime(format!(
                    "coverage asset {asset_index} returned a non-finite state at sample {sample_index}"
                )));
            }
            let r_j2000 = [state[0], state[1], state[2]];
            let v_j2000 = [state[3], state[4], state[5]];
            // body_fixed = R^T · J2000 (R rows are the body-fixed basis in J2000).
            let r_bf = transpose_mul_mat3_vec3(rot, r_j2000);
            let (_, _, r_s) = scan::sub_satellite_point(r_bf);
            let altitude = r_s - body_radius_km;
            if !r_bf.iter().all(|value| value.is_finite()) || !altitude.is_finite() {
                return Err(LeibnizError::runtime(format!(
                    "coverage asset {asset_index} produced non-finite body-fixed geometry at sample {sample_index}"
                )));
            }
            if altitude < 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "coverage asset {asset_index} is below the reference surface at sample {sample_index}"
                )));
            }

            let basis = LocalOrbitalBasis::rsw(r_j2000, v_j2000)?;
            let boresight_lvlh = sensor.pointing.sensor_to_lvlh().apply([-1.0, 0.0, 0.0]);
            let boresight_j2000 = basis.local_to_source(boresight_lvlh);
            let boresight_bf = transpose_mul_mat3_vec3(rot, boresight_j2000);
            Ok(SatSampleCache {
                cap: scan::conservative_surface_cap(
                    r_bf,
                    boresight_bf,
                    sensor.fov.max_half_angle_rad(),
                    body_radius_km,
                ),
            })
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Per-cell scan
// ---------------------------------------------------------------------------

/// Scan a single cell across all assets and reduce to a [`CoverageCell`].
///
/// The shared switching finder streams `g(t)` once across the sample grid.
/// Indexed samples retain the spatial cap short-circuit; segment evaluations
/// interpolate cached state/rotation in O(1). No `Vec<f64>` for `g_values` —
/// at 64k cells x 3000 samples the materialized vector would generate about
/// 1.5 GB of transient allocation across the parallel iterator.
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
fn scan_cell(
    cell_idx: usize,
    cells: &CellTrigCache,
    grid_spec: &CoverageGridSpec,
    body_radius_km: f64,
    sample_grid: SampleGrid,
    sample_times: &[f64],
    rotations: &[[[f64; 3]; 3]],
    obs_states: &[Vec<[f64; 6]>],
    asset_constraints: &[Vec<&dyn AccessConstraint>],
    sat_caches: &[Vec<SatSampleCache>],
    coverage_frame: &Frame,
    config: &ValidatedAccessConfig,
    ctx: &Context<'_>,
) -> LeibnizResult<CoverageCell> {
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
    let mut all_windows: Vec<EphemerisInterval> = Vec::with_capacity(8);
    debug_assert!(!sample_times.is_empty());

    for (obs, (constraints, sat)) in obs_states
        .iter()
        .zip(asset_constraints.iter().zip(sat_caches.iter()))
    {
        let constraints: &[&dyn AccessConstraint] = constraints;

        let windows = find_switching_windows(
            sample_grid,
            config,
            |point| match point {
                SwitchingEvaluation::Sample { index, epoch_et } => {
                    let sample = sat[index];
                    if !sample.may_contain(cell_sin_lat, cell_cos_lat, cell_sin_lon, cell_cos_lon) {
                        Ok(f64::INFINITY)
                    } else {
                        let target = target_state(rotations[index], cell_ecef);
                        composite_g(
                            epoch_et,
                            &obs[index],
                            &target,
                            constraints,
                            coverage_frame,
                            ctx,
                        )
                    }
                }
                SwitchingEvaluation::Segment { index, epoch_et } => interpolated_g(
                    index,
                    epoch_et,
                    sample_times,
                    obs,
                    rotations,
                    constraints,
                    cell_ecef,
                    coverage_frame,
                    ctx,
                ),
            },
            Ok,
        )?;
        all_windows.extend(windows);
    }

    // Merge overlapping windows across assets, then reduce to cell metrics.
    let merged = coalesce_connected_intervals(&all_windows);
    Ok(scan::cell_from_windows(lat_deg, lon_deg, &merged))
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

/// Evaluate the switching function inside a known coarse segment by linearly
/// interpolating the precomputed observer state and body rotation.
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
fn interpolated_g(
    seg: usize,
    epoch_et: f64,
    sample_times: &[f64],
    obs: &[[f64; 6]],
    rotations: &[[[f64; 3]; 3]],
    constraints: &[&dyn AccessConstraint],
    cell_ecef: [f64; 3],
    coverage_frame: &Frame,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let t_lo = sample_times[seg];
    let t_hi = sample_times[seg + 1];
    let span = t_hi - t_lo;
    let frac = if span > 0.0 {
        (epoch_et - t_lo) / span
    } else {
        0.0
    };
    let observer = lerp_state6(obs[seg], obs[seg + 1], frac);
    let rotation = lerp_mat3(&rotations[seg], &rotations[seg + 1], frac);
    let target = target_state(rotation, cell_ecef);
    composite_g(
        epoch_et,
        &observer,
        &target,
        constraints,
        coverage_frame,
        ctx,
    )
}

#[inline]
fn composite_g(
    epoch_et: f64,
    observer: &[f64; 6],
    target: &[f64; 6],
    constraints: &[&dyn AccessConstraint],
    coverage_frame: &Frame,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    // Coverage normalizes every asset/cell endpoint into `coverage_frame`
    // (body-centered J2000). Frame-sensitive leaves — angular separation /
    // illumination against a Sun-centered `celestial_body("sun")` provider,
    // LOS/occlusion authored in another origin — must see that same frame via
    // `g_in_frame`. Calling bare `g()` silently mixes origins (same failure
    // class as the access-window path before it switched to framed evaluation).
    constraints
        .iter()
        .enumerate()
        .try_fold(-f64::MAX, |g, (index, constraint)| {
            checked_constraint_value_in_frame(
                *constraint,
                index,
                "coverage constraint",
                epoch_et,
                FramedEndpointStates::new(observer, target, coverage_frame),
                ctx,
            )
            .map(|constraint_g| g.max(constraint_g))
        })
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

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{
            access::constraint::{
                AngularSeparationConstraint, CompositeConstraint, FovConstraint, RangeConstraint,
                SurfaceHorizonConstraint,
            },
            budget::MAX_ANALYSIS_SAMPLES,
            coverage::sensor::{PointingMode, SensorSpec as RawSensorSpec, ValidatedSensorSpec},
        },
        environment::{
            bodies::BodyRegistry,
            frames::Frame,
            spice::{SpiceBackend, SpiceCapabilities},
        },
        runtime::{context::Context, validation::Validatable},
    };

    type SensorSpec = ValidatedSensorSpec;

    fn access_interval(start_epoch_et: f64, end_epoch_et: f64) -> EphemerisInterval {
        EphemerisInterval::new(start_epoch_et, end_epoch_et).unwrap()
    }

    /// Stub SPICE that returns errors.
    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::ALL
        }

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
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::ALL
        }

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

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    struct ErrorProvider;

    impl StateProvider for ErrorProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime("coverage ephemeris unavailable"))
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    struct PanicProvider;

    impl StateProvider for PanicProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            panic!("provider evaluation must not run after shared-grid validation fails")
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    struct BoundedProvider {
        state: [f64; 6],
        bounds: (f64, f64),
    }

    impl StateProvider for BoundedProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            self.bounds
        }
    }

    struct AssetWindowConstraint {
        radius_split_km: f64,
        inner_asset_windows: Vec<(f64, f64)>,
        outer_asset_windows: Vec<(f64, f64)>,
    }

    impl AssetWindowConstraint {
        fn window_value(epoch_et: f64, windows: &[(f64, f64)]) -> f64 {
            windows
                .iter()
                .map(|&(start, end)| (epoch_et - start) * (epoch_et - end))
                .reduce(f64::min)
                .unwrap_or(1.0)
        }
    }

    impl AccessConstraint for AssetWindowConstraint {
        fn g(
            &self,
            epoch_et: f64,
            observer: &[f64; 6],
            _target: &[f64; 6],
            _ctx: &Context<'_>,
        ) -> LeibnizResult<f64> {
            let windows = if observer[0] < self.radius_split_km {
                &self.inner_asset_windows
            } else {
                &self.outer_asset_windows
            };
            Ok(Self::window_value(epoch_et, windows))
        }

        fn name(&self) -> &str {
            "asset-window"
        }
    }

    fn test_sensor(half_angle_rad: f64) -> SensorSpec {
        RawSensorSpec::circular("test", half_angle_rad)
            .validate()
            .unwrap()
    }

    fn range_constraint(max_km: f64) -> Box<dyn AccessConstraint> {
        Box::new(RangeConstraint::new(max_km).unwrap())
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

    fn two_windowed_assets(
        body_radius_km: f64,
        reverse_order: bool,
    ) -> Vec<(Box<dyn StateProvider>, SensorSpec)> {
        let inner = fixed_asset(
            [body_radius_km + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        );
        let outer = fixed_asset(
            [body_radius_km + 600.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        );
        if reverse_order {
            vec![outer, inner]
        } else {
            vec![inner, outer]
        }
    }

    fn compute_windowed_multi_asset_grid(
        inner_asset_windows: &[(f64, f64)],
        outer_asset_windows: &[(f64, f64)],
        time_span: (f64, f64),
        reverse_order: bool,
    ) -> CoverageResult {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius_km = 6378.137;
        let assets = two_windowed_assets(body_radius_km, reverse_order);
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![Box::new(AssetWindowConstraint {
            radius_split_km: body_radius_km + 550.0,
            inner_asset_windows: inner_asset_windows.to_vec(),
            outer_asset_windows: outer_asset_windows.to_vec(),
        })];

        compute_coverage_grid(
            &assets,
            "earth",
            body_radius_km,
            &grid_spec,
            &constraints,
            time_span,
            5.0,
            &ctx,
        )
        .expect("canonical multi-asset coverage grid should compute")
    }

    // -------------------------------------------------------------------
    // Window merge tests (independent of grid orchestration)
    // -------------------------------------------------------------------

    #[test]
    fn merge_single_window() {
        let merged = coalesce_connected_intervals(&[access_interval(10.0, 20.0)]);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et() - 10.0).abs() < 1e-10);
    }

    #[test]
    fn merge_empty_windows() {
        let merged = coalesce_connected_intervals(&[]);
        assert!(merged.is_empty());
    }

    #[test]
    fn merge_adjacent_windows_touching() {
        let windows = vec![access_interval(0.0, 100.0), access_interval(100.0, 200.0)];
        let merged = coalesce_connected_intervals(&windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].start_epoch_et()).abs() < 1e-10);
        assert!((merged[0].end_epoch_et() - 200.0).abs() < 1e-10);
        assert!((merged[0].duration_s() - 200.0).abs() < 1e-10);
    }

    #[test]
    fn merge_unsorted_windows() {
        let windows = vec![access_interval(300.0, 400.0), access_interval(0.0, 50.0)];
        let merged = coalesce_connected_intervals(&windows);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].start_epoch_et()).abs() < 1e-10);
        assert!((merged[1].start_epoch_et() - 300.0).abs() < 1e-10);
    }

    #[test]
    fn merge_overlapping_extends_duration() {
        let windows = vec![access_interval(0.0, 100.0), access_interval(50.0, 300.0)];
        let merged = coalesce_connected_intervals(&windows);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].end_epoch_et() - 300.0).abs() < 1e-10);
        assert!((merged[0].duration_s() - 300.0).abs() < 1e-10);
    }

    // -------------------------------------------------------------------
    // windows_to_cell figures of merit
    // -------------------------------------------------------------------

    #[test]
    fn no_access_returns_zeroed_cell() {
        let cell = scan::cell_from_windows(45.0, 90.0, &[]);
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
            access_interval(0.0, 50.0),
            access_interval(100.0, 200.0),
            access_interval(500.0, 550.0),
        ];
        let cell = scan::cell_from_windows(30.0, 60.0, &windows);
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
    // Failure versus completed no-visibility semantics.
    // -------------------------------------------------------------------

    #[test]
    fn provider_failure_is_error_not_empty_coverage() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> =
            vec![fixed_asset([500.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.5)];
        let grid_spec = CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, 1.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(1000.0)];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, 100.0),
            10.0,
            &ctx,
        )
        .unwrap_err();
        assert!(
            error
                .to_string()
                .contains("coverage body-fixed frame transform failed")
        );
    }

    #[test]
    fn successful_no_visibility_is_the_only_empty_coverage_result() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset(
            [body_radius + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![range_constraint(1.0)];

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
        .expect("valid no-visibility calculation should succeed");

        assert_eq!(result.cells[0].num_passes, 0);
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
    fn coverage_grid_detects_window_narrower_than_sample_step() {
        struct TimeDipConstraint;

        impl AccessConstraint for TimeDipConstraint {
            fn g(
                &self,
                epoch_et: f64,
                _observer: &[f64; 6],
                _target: &[f64; 6],
                _ctx: &Context<'_>,
            ) -> LeibnizResult<f64> {
                Ok((epoch_et - 100.0).powi(2) - 25.0)
            }

            fn name(&self) -> &str {
                "time-dip"
            }
        }

        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset(
            [body_radius + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![Box::new(TimeDipConstraint)];

        let result = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 200.0),
            40.0,
            &ctx,
        )
        .expect("shared finder must recover the sub-sample grid window");

        assert_eq!(result.cells.len(), 1);
        assert_eq!(result.cells[0].num_passes, 1);
        assert!((result.cells[0].total_dwell_s - 10.0).abs() < 0.01);
    }

    #[test]
    fn coverage_grid_propagates_asset_provider_failure() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> =
            vec![(Box::new(ErrorProvider), test_sensor(0.5))];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .unwrap_err();

        let message = error.to_string();
        assert!(message.contains("coverage asset 0 state provider failed"));
        assert!(message.contains("coverage ephemeris unavailable"));
    }

    // -------------------------------------------------------------------
    // Canonical multi-asset union semantics.
    // -------------------------------------------------------------------

    #[test]
    fn simultaneous_visibility_is_unioned_once_and_is_asset_order_independent() {
        let forward = compute_windowed_multi_asset_grid(&[(0.0, 20.0)], &[], (0.0, 20.0), false);
        let reversed = compute_windowed_multi_asset_grid(&[(0.0, 20.0)], &[], (0.0, 20.0), true);

        assert_eq!(forward, reversed);
        assert_eq!(forward.cells[0].num_passes, 1);
        assert_eq!(forward.cells[0].total_dwell_s, 20.0);
    }

    #[test]
    fn overlapping_asset_passes_coalesce_through_canonical_coverage_grid() {
        let result =
            compute_windowed_multi_asset_grid(&[(0.0, 30.0)], &[(20.0, 40.0)], (0.0, 50.0), false);

        assert_eq!(result.cells[0].num_passes, 1);
        assert_eq!(result.cells[0].total_dwell_s, 40.0);
        assert_eq!(result.cells[0].mean_revisit_s, 0.0);
    }

    #[test]
    fn disjoint_asset_passes_remain_separate_through_canonical_coverage_grid() {
        let result =
            compute_windowed_multi_asset_grid(&[(0.0, 10.0)], &[(20.0, 30.0)], (0.0, 40.0), false);

        assert_eq!(result.cells[0].num_passes, 2);
        assert_eq!(result.cells[0].total_dwell_s, 20.0);
        assert_eq!(result.cells[0].mean_revisit_s, 10.0);
        assert_eq!(result.cells[0].max_gap_s, 10.0);
    }

    #[test]
    fn multi_asset_shared_grid_validation_fails_before_provider_evaluation() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![
            (Box::new(PanicProvider), test_sensor(0.5)),
            (Box::new(PanicProvider), test_sensor(0.5)),
        ];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, 20.0),
            0.0,
            &ctx,
        )
        .unwrap_err();

        assert!(error.to_string().contains("sample step"));
    }

    #[test]
    fn coverage_recursive_constraint_leaf_count_is_rejected_before_provider_evaluation() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> =
            vec![(Box::new(PanicProvider), test_sensor(0.5))];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let children: Vec<Box<dyn AccessConstraint>> = (0..3_999)
            .map(|_| {
                Box::new(RangeConstraint::new(1.0).expect("range must be valid"))
                    as Box<dyn AccessConstraint>
            })
            .collect();
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![Box::new(
            CompositeConstraint::and(children).expect("flat composite must be valid"),
        )];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            6378.137,
            &grid_spec,
            &constraints,
            (0.0, (MAX_ANALYSIS_SAMPLES - 1) as f64),
            1.0,
            &ctx,
        )
        .expect_err("all built-in and supplied leaves must exceed the request-shape cap");

        assert!(
            error.to_string().contains("constraint leaf count"),
            "{error}"
        );
    }

    #[test]
    fn multi_asset_provider_span_validation_returns_error_without_sampling() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius_km = 6378.137;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![
            fixed_asset([body_radius_km + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.5),
            (
                Box::new(BoundedProvider {
                    state: [body_radius_km + 600.0, 0.0, 0.0, 0.0, 7.5, 0.0],
                    bounds: (0.0, 10.0),
                }),
                test_sensor(0.5),
            ),
        ];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            body_radius_km,
            &grid_spec,
            &constraints,
            (0.0, 20.0),
            5.0,
            &ctx,
        )
        .unwrap_err();

        assert!(
            error
                .to_string()
                .contains("coverage asset 1 provider bounds")
        );
    }

    #[test]
    fn multi_asset_provider_failure_aborts_without_partial_coverage() {
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius_km = 6378.137;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![
            fixed_asset([body_radius_km + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.5),
            (Box::new(ErrorProvider), test_sensor(0.5)),
        ];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            body_radius_km,
            &grid_spec,
            &constraints,
            (0.0, 20.0),
            5.0,
            &ctx,
        )
        .unwrap_err();

        let message = error.to_string();
        assert!(message.contains("coverage asset 1 state provider failed"));
        assert!(message.contains("coverage ephemeris unavailable"));
    }

    #[test]
    fn coverage_grid_rejects_nan_constraint_after_valid_built_in_siblings() {
        struct NaNConstraint;

        impl AccessConstraint for NaNConstraint {
            fn g(
                &self,
                _epoch_et: f64,
                _observer: &[f64; 6],
                _target: &[f64; 6],
                _ctx: &Context<'_>,
            ) -> LeibnizResult<f64> {
                Ok(f64::NAN)
            }

            fn name(&self) -> &str {
                "nan-grid-constraint"
            }
        }

        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset(
            [body_radius + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            10.0_f64.to_radians(),
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![Box::new(NaNConstraint)];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        let message = error.to_string();
        assert!(message.contains("coverage constraint 2 ('nan-grid-constraint')"));
        assert!(message.contains("NaN"));
        assert!(message.contains("epoch 0"));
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
        let sensor =
            RawSensorSpec::rectangular("rect", 10.0_f64.to_radians(), 10.0_f64.to_radians())
                .validate()
                .unwrap();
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
        let sensor =
            RawSensorSpec::rectangular("rect", 10.0_f64.to_radians(), 10.0_f64.to_radians())
                .validate()
                .unwrap();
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
            let sensor = RawSensorSpec::circular("test", 10.0_f64.to_radians())
                .with_constraints(ObservationConstraints {
                    max_range_km,
                    ..Default::default()
                })
                .validate()
                .unwrap();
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
    fn sensor_illumination_requirement_propagates_missing_sun_ephemeris() {
        use crate::analysis::coverage::sensor::{IlluminationRequirement, ObservationConstraints};

        // IdentitySpice has no Sun ephemeris and the registry is empty, so an
        // illumination requirement must fail loudly, proving the requirement
        // is consumed by the constraint chain.
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let body_radius = 6378.137;
        let sensor = RawSensorSpec::circular("test", 10.0_f64.to_radians())
            .with_constraints(ObservationConstraints {
                illumination: IlluminationRequirement::Sunlit,
                ..Default::default()
            })
            .validate()
            .unwrap();
        let assets: Vec<(Box<dyn StateProvider>, SensorSpec)> = vec![fixed_asset_with_sensor(
            [body_radius + 500.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            sensor,
        )];
        let grid_spec = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0);
        let constraints: Vec<Box<dyn AccessConstraint>> = vec![];

        let error = compute_coverage_grid(
            &assets,
            "earth",
            body_radius,
            &grid_spec,
            &constraints,
            (0.0, 60.0),
            60.0,
            &ctx,
        )
        .unwrap_err();

        assert!(error.to_string().contains("sun not found in body registry"));
    }

    // -------------------------------------------------------------------
    // SatSampleCache validation
    // -------------------------------------------------------------------

    #[test]
    fn sat_cache_rejects_nan_observer() {
        let obs = vec![[f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        assert!(build_sat_cache(&obs, &rotations, &test_sensor(0.5), 6378.0, 0).is_err());
    }

    #[test]
    fn sat_cache_rejects_subsurface_observer() {
        // Observer below surface (radius < body_radius) — altitude < 0.
        let obs = vec![[100.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        assert!(build_sat_cache(&obs, &rotations, &test_sensor(0.5), 6378.0, 0).is_err());
    }

    #[test]
    fn sat_cache_valid_for_leo_observer() {
        // Observer at 7000 km along +X in J2000 — body-fixed via identity rotation
        // gives sub-satellite at lat=0, lon=0 (since pos = [7000, 0, 0]).
        let obs = vec![[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]];
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(&obs, &rotations, &test_sensor(0.3), 6378.0, 0).unwrap();
        let cap = cache[0].cap.expect("nadir LEO geometry must be provable");
        let (sin_lat, cos_lat) = 0.0_f64.sin_cos();
        let (sin_lon, cos_lon) = 0.0_f64.sin_cos();
        assert!(cap.contains_trig(sin_lat, cos_lat, sin_lon, cos_lon));
    }

    fn assert_culled_and_no_cull_oracles_agree(
        label: &str,
        observer: [f64; 6],
        sensor: &SensorSpec,
    ) {
        let body_radius = 6378.137;
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(&[observer], &rotations, sensor, body_radius, 0).unwrap()[0];
        assert!(
            cache.cap.is_some(),
            "{label}: fixture must exercise culling"
        );

        let spec = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 1.0);
        let dimensions = spec.dimensions().unwrap();
        let cells = CellTrigCache::from_spec(&spec, dimensions);
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovConstraint::from_sensor(sensor);
        let horizon = SurfaceHorizonConstraint::new();
        let mut visible_count = 0_usize;

        for cell_index in 0..cells.n_cells {
            let position = cells.cell_ecef(cell_index, body_radius);
            let target = [position[0], position[1], position[2], 0.0, 0.0, 0.0];
            let visible_without_cull = fov.g(0.0, &observer, &target, &ctx).unwrap() <= 0.0
                && horizon.g(0.0, &observer, &target, &ctx).unwrap() <= 0.0;
            let retained = cache.may_contain(
                cells.sin_lat[cell_index],
                cells.cos_lat[cell_index],
                cells.sin_lon[cell_index],
                cells.cos_lon[cell_index],
            );
            let visible_with_cull = retained && visible_without_cull;
            assert_eq!(
                visible_with_cull, visible_without_cull,
                "{label}: conservative cap discarded cell {cell_index}"
            );
            visible_count += usize::from(visible_without_cull);
        }

        assert!(
            visible_count > 0,
            "{label}: oracle fixture saw no surface cells"
        );
    }

    #[test]
    fn access_grid_culling_matches_no_cull_oracle_for_required_geometries() {
        let radius = 6378.137 + 500.0;
        let off_nadir = RawSensorSpec::circular("off-nadir", 15.0_f64.to_radians())
            .with_pointing(PointingMode::OffNadir {
                roll_rad: 0.0,
                pitch_rad: -25.0_f64.to_radians(),
            })
            .validate()
            .unwrap();
        assert_culled_and_no_cull_oracles_agree(
            "off-nadir",
            [radius, 0.0, 0.0, 0.0, 7.5, 0.0],
            &off_nadir,
        );

        let rectangular =
            RawSensorSpec::rectangular("rectangular", 18.0_f64.to_radians(), 32.0_f64.to_radians())
                .validate()
                .unwrap();
        assert_culled_and_no_cull_oracles_agree(
            "rectangular",
            [radius, 0.0, 0.0, 0.0, 7.5, 0.0],
            &rectangular,
        );

        let polar = test_sensor(12.0_f64.to_radians());
        assert_culled_and_no_cull_oracles_agree("polar", [0.0, 0.0, radius, 7.5, 0.0, 0.0], &polar);

        let longitude = 179.0_f64.to_radians();
        let (sin_lon, cos_lon) = longitude.sin_cos();
        let antimeridian = test_sensor(12.0_f64.to_radians());
        assert_culled_and_no_cull_oracles_agree(
            "antimeridian",
            [
                radius * cos_lon,
                radius * sin_lon,
                0.0,
                -7.5 * sin_lon,
                7.5 * cos_lon,
                0.0,
            ],
            &antimeridian,
        );
    }

    #[test]
    fn access_grid_disables_culling_when_boresight_intercept_is_unprovable() {
        let radius = 6378.137 + 500.0;
        let sensor = RawSensorSpec::circular("limb", 25.0_f64.to_radians())
            .with_pointing(PointingMode::OffNadir {
                roll_rad: 0.0,
                pitch_rad: -80.0_f64.to_radians(),
            })
            .validate()
            .unwrap();
        let rotations = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let cache = build_sat_cache(
            &[[radius, 0.0, 0.0, 0.0, 7.5, 0.0]],
            &rotations,
            &sensor,
            6378.137,
            0,
        )
        .unwrap()[0];

        assert!(cache.cap.is_none());

        let spec = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 1.0);
        let dimensions = spec.dimensions().unwrap();
        let cells = CellTrigCache::from_spec(&spec, dimensions);
        let observer = [radius, 0.0, 0.0, 0.0, 7.5, 0.0];
        let (spice, bodies) = identity_ctx();
        let ctx = Context::new(&spice, &bodies);
        let fov = FovConstraint::from_sensor(&sensor);
        let horizon = SurfaceHorizonConstraint::new();
        let visible_count = (0..cells.n_cells)
            .filter(|&cell_index| {
                assert!(cache.may_contain(
                    cells.sin_lat[cell_index],
                    cells.cos_lat[cell_index],
                    cells.sin_lon[cell_index],
                    cells.cos_lon[cell_index],
                ));
                let position = cells.cell_ecef(cell_index, 6378.137);
                let target = [position[0], position[1], position[2], 0.0, 0.0, 0.0];
                fov.g(0.0, &observer, &target, &ctx).unwrap() <= 0.0
                    && horizon.g(0.0, &observer, &target, &ctx).unwrap() <= 0.0
            })
            .count();
        assert!(
            visible_count > 0,
            "an intersecting FOV edge must still be scanned"
        );
    }

    /// Coverage endpoints are body-centered J2000. A Sun-centered exclusion
    /// provider (`celestial_body("sun")` returns the Sun at the origin) must
    /// be realigned through `g_in_frame`; bare `g()` treats the Sun as the
    /// Earth center and can falsely exclude nadir-looking geometry.
    #[test]
    fn composite_g_aligns_sun_centered_angular_separation_to_coverage_frame() {
        struct HeliocentricSpice;
        impl SpiceBackend for HeliocentricSpice {
            fn capabilities(&self) -> SpiceCapabilities {
                SpiceCapabilities::ALL
            }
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
                let mut transform = [[0.0; 6]; 6];
                for (index, row) in transform.iter_mut().enumerate() {
                    row[index] = 1.0;
                }
                Ok(transform)
            }
            fn spkezr(
                &self,
                target: &str,
                _et: f64,
                _frame: &str,
                _abcorr: &str,
                observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                let state_of = |body: &str| -> [f64; 6] {
                    match body {
                        "EARTH" => [150_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "SUN" | "SSB" => [0.0; 6],
                        _ => [0.0; 6],
                    }
                };
                let t = state_of(target);
                let o = state_of(observer);
                Ok([
                    t[0] - o[0],
                    t[1] - o[1],
                    t[2] - o[2],
                    t[3] - o[3],
                    t[4] - o[4],
                    t[5] - o[5],
                ])
            }
        }

        struct SunCenteredSun;
        impl StateProvider for SunCenteredSun {
            fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
                Ok([0.0; 6])
            }
            fn frame(&self) -> Frame {
                Frame::sun_j2000()
            }
            fn time_bounds(&self) -> (f64, f64) {
                (f64::NEG_INFINITY, f64::INFINITY)
            }
        }

        let spice = HeliocentricSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let exclusion = AngularSeparationConstraint::new(
            Box::new(SunCenteredSun),
            30.0_f64.to_radians(),
        )
        .unwrap();
        // Nadir look along -Y; true Sun (Earth-relative) is along -X → ~90°
        // separation (allowed). Unaligned g() puts the Sun at the origin so
        // "to_sun" collapses onto -Y and falsely reports ~0° separation.
        let observer = [0.0, 7000.0, 0.0, 0.0, 0.0, 0.0];
        let target = [0.0, 6378.0, 0.0, 0.0, 0.0, 0.0];
        let coverage_frame = Frame::body_j2000("earth");

        let wrong = exclusion
            .g(0.0, &observer, &target, &ctx)
            .expect("unaligned g should still evaluate");
        assert!(
            wrong > 0.0,
            "bare g on a Sun-centered provider must falsely exclude, got {wrong}"
        );

        let constraints: [&dyn AccessConstraint; 1] = [&exclusion];
        let aligned = composite_g(
            0.0,
            &observer,
            &target,
            &constraints,
            &coverage_frame,
            &ctx,
        )
        .expect("framed coverage evaluation should succeed");
        assert!(
            aligned < 0.0,
            "composite_g must realign the Sun into the coverage frame so a \
             90° nadir/sun geometry clears a 30° exclusion, got {aligned}"
        );
    }
}
