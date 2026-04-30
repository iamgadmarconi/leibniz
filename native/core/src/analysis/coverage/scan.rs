//! Shared utilities for coverage grid scans.
//!
//! Both the footprint-scan implementation in [`super::grid`] and the
//! access-primitive implementation in [`crate::analysis::access::grid`] share
//! cell construction, area-weighted summary statistics, and spatial culling
//! against the satellite footprint. This module hosts those primitives so the
//! two paths agree on shape and semantics.

use crate::{
    analysis::coverage::grid::{CoverageCell, CoverageGridSpec, CoverageResult, CoverageSummary},
    math::numerics::math::norm3,
};

// ---------------------------------------------------------------------------
// Cell geometry
// ---------------------------------------------------------------------------

/// Sub-satellite point (geocentric) from a body-fixed ECEF position.
///
/// Returns `(lat_rad, lon_rad, r)` where `r = ||pos||`.
#[inline]
pub(crate) fn sub_satellite_point(pos: [f64; 3]) -> (f64, f64, f64) {
    let r = norm3(pos);
    let lat = if r > 1e-15 { (pos[2] / r).asin() } else { 0.0 };
    let lon = pos[1].atan2(pos[0]);
    (lat, lon, r)
}

/// Iterate `(lat_deg, lon_deg)` cell centers in row-major order
/// (latitude outer, longitude inner) — same as
/// [`CoverageResult::cells`](super::grid::CoverageResult).
pub(crate) fn cell_centers(spec: &CoverageGridSpec) -> impl Iterator<Item = (f64, f64)> + '_ {
    let n_lat = spec.n_lat();
    let n_lon = spec.n_lon();
    (0..n_lat).flat_map(move |i| {
        let lat_deg = spec.lat_bounds_deg[0] + (i as f64 + 0.5) * spec.resolution_deg;
        (0..n_lon).map(move |j| {
            let lon_deg = spec.lon_bounds_deg[0] + (j as f64 + 0.5) * spec.resolution_deg;
            (lat_deg, lon_deg)
        })
    })
}

// ---------------------------------------------------------------------------
// Result builders
// ---------------------------------------------------------------------------

/// Build a [`CoverageResult`] with no passes — used as the early-exit value
/// when a grid has zero cells or no usable trajectory data.
pub(crate) fn empty_result(n_lat: usize, n_lon: usize, spec: &CoverageGridSpec) -> CoverageResult {
    let cells: Vec<CoverageCell> = cell_centers(spec)
        .map(|(lat_deg, lon_deg)| CoverageCell {
            lat_deg,
            lon_deg,
            num_passes: 0,
            total_dwell_s: 0.0,
            mean_revisit_s: 0.0,
            max_gap_s: 0.0,
        })
        .collect();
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

/// Aggregate per-cell metrics into a [`CoverageSummary`].
///
/// Coverage fraction and mean revisit are area-weighted by `cos(lat)` to
/// approximate spherical surface area; `max_gap` and `total_passes` are simple
/// reductions across cells.
pub(crate) fn build_summary(cells: &[CoverageCell]) -> CoverageSummary {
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
// Spatial culling
// ---------------------------------------------------------------------------

/// Cell-index window covering the spherical cap of half-angle `lambda`
/// centered at sub-satellite `(lat_s, lon_s)` (radians).
///
/// Returns half-open `(i_min, i_max, j_min, j_max)` in row/col indices.
/// Latitude bounds are exact; longitude bounds use the secant inflation
/// `lambda / cos(lat_s)` to bound the longitude range at the satellite
/// latitude. The actual cosine-distance test is the canonical visibility
/// check downstream — this is a coarse pre-filter to skip cells that cannot
/// possibly be inside the cap.
#[inline]
pub(crate) fn spatial_window(
    lat_s: f64,
    lon_s: f64,
    lambda: f64,
    spec: &CoverageGridSpec,
) -> (usize, usize, usize, usize) {
    let n_lat = spec.n_lat();
    let n_lon = spec.n_lon();
    let res_rad = spec.resolution_deg.to_radians();
    let lat_min_rad = spec.lat_bounds_deg[0].to_radians();
    let lon_min_rad = spec.lon_bounds_deg[0].to_radians();

    // Both ends clamped to `[0, n]` so the resulting half-open range is always
    // well-formed — when the cap lies entirely outside the grid the bounds
    // collapse to an empty interval rather than `i_min > i_max`.
    let i_min = ((lat_s - lambda - lat_min_rad) / res_rad)
        .floor()
        .clamp(0.0, n_lat as f64) as usize;
    let i_max = ((lat_s + lambda - lat_min_rad) / res_rad)
        .ceil()
        .clamp(0.0, n_lat as f64) as usize;
    // Clamp at 1e-10 instead of cos(epsilon) so polar satellites still get a
    // valid (typically full-globe) longitude range rather than NaN.
    let cos_lat_s_clamped = lat_s.cos().max(1e-10);
    let lon_half = lambda / cos_lat_s_clamped;
    let j_min = ((lon_s - lon_half - lon_min_rad) / res_rad)
        .floor()
        .clamp(0.0, n_lon as f64) as usize;
    let j_max = ((lon_s + lon_half - lon_min_rad) / res_rad)
        .ceil()
        .clamp(0.0, n_lon as f64) as usize;

    (i_min, i_max, j_min, j_max)
}

// ---------------------------------------------------------------------------
// SoA cell trig cache
// ---------------------------------------------------------------------------

/// Structure-of-arrays cache of per-cell trigonometric values.
///
/// The per-sample inner loops (cap test, ECEF computation) hammer the same
/// `sin(lat)`, `cos(lat)`, `sin(lon)`, `cos(lon)` values for every cell. A SoA
/// layout lets the compiler vectorise the inner loop on slices of `f64`, and
/// keeps each lane in L1/L2 even at high cell counts (60k cells × 6 fields ≈
/// 2.7 MB total — fits comfortably in a 9950X3D's L3).
pub(crate) struct CellTrigCache {
    pub n_cells: usize,
    pub n_lat: usize,
    pub n_lon: usize,
    /// `sin(lat_rad)`.
    pub sin_lat: Vec<f64>,
    /// `cos(lat_rad)`.
    pub cos_lat: Vec<f64>,
    /// `sin(lon_rad)`.
    pub sin_lon: Vec<f64>,
    /// `cos(lon_rad)`.
    pub cos_lon: Vec<f64>,
}

impl CellTrigCache {
    /// Build a SoA trig cache for every cell defined by `spec`.
    ///
    /// `lat_rad` / `lon_rad` are not stored — every consumer needs `(lat_deg,
    /// lon_deg)` for output formatting, which is cheaper to derive from
    /// `(cell_idx, spec)` than to keep two extra `Vec<f64>`s alive.
    pub fn from_spec(spec: &CoverageGridSpec) -> Self {
        let n_lat = spec.n_lat();
        let n_lon = spec.n_lon();
        let n_cells = n_lat * n_lon;
        let mut sin_lat = Vec::with_capacity(n_cells);
        let mut cos_lat = Vec::with_capacity(n_cells);
        let mut sin_lon = Vec::with_capacity(n_cells);
        let mut cos_lon = Vec::with_capacity(n_cells);
        for (lat_deg, lon_deg) in cell_centers(spec) {
            let (sl, cl) = lat_deg.to_radians().sin_cos();
            let (sg, cg) = lon_deg.to_radians().sin_cos();
            sin_lat.push(sl);
            cos_lat.push(cl);
            sin_lon.push(sg);
            cos_lon.push(cg);
        }
        Self {
            n_cells,
            n_lat,
            n_lon,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        }
    }

    /// Body-fixed ECEF position of cell `idx` on a sphere of `body_radius_km`.
    ///
    /// `[r·cos(lat)·cos(lon), r·cos(lat)·sin(lon), r·sin(lat)]`.
    #[inline]
    pub fn cell_ecef(&self, idx: usize, body_radius_km: f64) -> [f64; 3] {
        let cl = self.cos_lat[idx];
        let sl = self.sin_lat[idx];
        let cg = self.cos_lon[idx];
        let sg = self.sin_lon[idx];
        [
            body_radius_km * cl * cg,
            body_radius_km * cl * sg,
            body_radius_km * sl,
        ]
    }
}

// ---------------------------------------------------------------------------
// Cosine-distance cap test
// ---------------------------------------------------------------------------

/// Test whether a cell at `(sin_lat_c, cos_lat_c, sin_lon_c, cos_lon_c)` is
/// inside the spherical cap of half-angle `acos(cos_lambda)` centered at the
/// sub-satellite point `(sin_lat_s, cos_lat_s, sin_lon_s, cos_lon_s)`.
///
/// `cos(d) = sin_lat_s · sin_lat_c + cos_lat_s · cos_lat_c · cos(lon_c − lon_s)`,
/// expanded as `cos(lon_c − lon_s) = cos_lon_c · cos_lon_s + sin_lon_c · sin_lon_s`
/// to avoid the `cos` call inside the hot loop. Returns `true` when
/// `cos(d) >= cos_lambda` (cell inside the cap).
//
// Eight scalar `f64` inputs because this is the inlined inner of an autovec-
// friendly loop — wrapping into `Cell { ... }` defeats the optimisation
// (LLVM has to prove each load is non-aliasing, which it can't through a
// borrow). Long arg list is the price.
#[allow(clippy::too_many_arguments)]
#[inline]
pub(crate) fn inside_circular_cap(
    sin_lat_s: f64,
    cos_lat_s: f64,
    sin_lon_s: f64,
    cos_lon_s: f64,
    sin_lat_c: f64,
    cos_lat_c: f64,
    sin_lon_c: f64,
    cos_lon_c: f64,
    cos_lambda: f64,
) -> bool {
    let cos_dlon = cos_lon_c * cos_lon_s + sin_lon_c * sin_lon_s;
    let cos_d = sin_lat_s * sin_lat_c + cos_lat_s * cos_lat_c * cos_dlon;
    cos_d >= cos_lambda
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cell_centers_match_spec_bounds() {
        let spec = CoverageGridSpec::region(-10.0, 10.0, -20.0, 20.0, 5.0);
        let centers: Vec<_> = cell_centers(&spec).collect();
        assert_eq!(centers.len(), spec.n_lat() * spec.n_lon());
        // First cell is at lat=-7.5, lon=-17.5
        assert!((centers[0].0 - (-7.5)).abs() < 1e-10);
        assert!((centers[0].1 - (-17.5)).abs() < 1e-10);
    }

    #[test]
    fn empty_result_has_zero_summary() {
        let spec = CoverageGridSpec::default();
        let r = empty_result(spec.n_lat(), spec.n_lon(), &spec);
        assert_eq!(r.summary.total_passes, 0);
        assert_eq!(r.summary.n_covered_cells, 0);
        assert!((r.summary.coverage_fraction).abs() < 1e-15);
        assert_eq!(r.cells.len(), spec.n_lat() * spec.n_lon());
    }

    #[test]
    fn build_summary_area_weights_partial_coverage() {
        // Two cells: one at equator (cos=1.0, covered), one at 60° (cos=0.5, uncovered).
        let cells = vec![
            CoverageCell {
                lat_deg: 0.0,
                lon_deg: 0.0,
                num_passes: 1,
                total_dwell_s: 100.0,
                mean_revisit_s: 0.0,
                max_gap_s: 0.0,
            },
            CoverageCell {
                lat_deg: 60.0,
                lon_deg: 0.0,
                num_passes: 0,
                total_dwell_s: 0.0,
                mean_revisit_s: 0.0,
                max_gap_s: 0.0,
            },
        ];
        let s = build_summary(&cells);
        let w_covered = 0.0_f64.cos();
        let w_total = w_covered + 60.0_f64.to_radians().cos();
        assert!((s.coverage_fraction - w_covered / w_total).abs() < 1e-12);
        assert_eq!(s.total_passes, 1);
        assert_eq!(s.n_covered_cells, 1);
    }

    #[test]
    fn spatial_window_clamps_to_grid_bounds() {
        let spec = CoverageGridSpec::region(-10.0, 10.0, -20.0, 20.0, 5.0);
        // Sub-satellite well outside the grid — window should clamp to bounds.
        let (i_min, i_max, j_min, j_max) =
            spatial_window(45.0_f64.to_radians(), 90.0_f64.to_radians(), 0.1, &spec);
        assert!(i_max <= spec.n_lat());
        assert!(j_max <= spec.n_lon());
        assert!(i_min <= i_max);
        assert!(j_min <= j_max);
    }

    #[test]
    fn cell_trig_cache_round_trips_to_ecef() {
        let spec = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 30.0);
        let cache = CellTrigCache::from_spec(&spec);
        assert_eq!(cache.n_cells, spec.n_lat() * spec.n_lon());
        // ECEF magnitude must equal body radius for any cell.
        let r = 6378.137;
        for idx in 0..cache.n_cells {
            let p = cache.cell_ecef(idx, r);
            let mag = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!(
                (mag - r).abs() < 1e-9,
                "cell {idx} ECEF magnitude {mag} != {r}"
            );
        }
    }

    #[test]
    fn inside_circular_cap_at_center() {
        let (sl, cl) = 0.0_f64.sin_cos();
        let (sg, cg) = 0.0_f64.sin_cos();
        // 1° cap, cell at center => inside.
        let cos_lambda = (1.0_f64.to_radians()).cos();
        assert!(inside_circular_cap(
            sl, cl, sg, cg, sl, cl, sg, cg, cos_lambda
        ));
    }

    #[test]
    fn inside_circular_cap_far_outside() {
        let (sl_s, cl_s) = 0.0_f64.sin_cos();
        let (sg_s, cg_s) = 0.0_f64.sin_cos();
        let (sl_c, cl_c) = 1.0_f64.sin_cos(); // ~57° lat
        let (sg_c, cg_c) = 0.0_f64.sin_cos();
        let cos_lambda = (5.0_f64.to_radians()).cos();
        assert!(!inside_circular_cap(
            sl_s, cl_s, sg_s, cg_s, sl_c, cl_c, sg_c, cg_c, cos_lambda
        ));
    }
}
