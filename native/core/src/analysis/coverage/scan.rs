//! Shared utilities for coverage grid scans.
//!
//! The access-primitive coverage kernel owns visibility and pass construction.
//! This module owns its reusable cell geometry, the sole pass-to-cell and
//! summary reducers, and proof-backed spatial culling against the satellite
//! footprint.

#[cfg(test)]
use std::f64::consts::TAU;
use std::f64::consts::{FRAC_PI_2, PI};

use crate::{
    analysis::{
        budget::CoverageGridDimensions,
        coverage::grid::{CoverageCell, CoverageGridSpec, CoverageSummary},
        interval::EphemerisInterval,
    },
    math::numerics::math::{dot3, norm3, scale3},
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
pub(crate) fn cell_centers(
    spec: &CoverageGridSpec,
    dimensions: CoverageGridDimensions,
) -> impl Iterator<Item = (f64, f64)> + '_ {
    let n_lat = dimensions.n_lat();
    let n_lon = dimensions.n_lon();
    (0..n_lat).flat_map(move |i| {
        let lat_deg = spec.lat_bounds_deg[0] + (i as f64 + 0.5) * spec.resolution_deg;
        (0..n_lon).map(move |j| {
            let lon_deg = spec.lon_bounds_deg[0] + (j as f64 + 0.5) * spec.resolution_deg;
            (lat_deg, lon_deg)
        })
    })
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

/// Reduce ordered, non-overlapping access intervals into one coverage cell.
pub(crate) fn cell_from_windows(
    lat_deg: f64,
    lon_deg: f64,
    windows: &[EphemerisInterval],
) -> CoverageCell {
    let num_passes = windows.len() as u32;
    let total_dwell_s = windows.iter().map(|window| window.duration_s()).sum();

    let mut gap_sum_s = 0.0_f64;
    let mut max_gap_s = 0.0_f64;
    let mut gap_count = 0_u32;
    for pair in windows.windows(2) {
        let gap_s = pair[1].start_epoch_et() - pair[0].end_epoch_et();
        if gap_s > 0.0 {
            gap_sum_s += gap_s;
            max_gap_s = max_gap_s.max(gap_s);
            gap_count += 1;
        }
    }

    CoverageCell {
        lat_deg,
        lon_deg,
        num_passes,
        total_dwell_s,
        mean_revisit_s: if gap_count == 0 {
            0.0
        } else {
            gap_sum_s / f64::from(gap_count)
        },
        max_gap_s,
    }
}

// ---------------------------------------------------------------------------
// Spatial culling
// ---------------------------------------------------------------------------

/// A spherical surface cap that has been proven to enclose a sensor footprint.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ConservativeSurfaceCap {
    sin_center_lat: f64,
    cos_center_lat: f64,
    sin_center_lon: f64,
    cos_center_lon: f64,
    cos_angular_radius: f64,
}

impl ConservativeSurfaceCap {
    /// Test a cell center against the conservative cap.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    #[inline]
    pub(crate) fn contains_trig(
        self,
        sin_lat: f64,
        cos_lat: f64,
        sin_lon: f64,
        cos_lon: f64,
    ) -> bool {
        inside_circular_cap(
            self.sin_center_lat,
            self.cos_center_lat,
            self.sin_center_lon,
            self.cos_center_lon,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
            // The angular bound is already inflated for roundoff. This final
            // tolerance prevents the cosine comparison from undoing it.
            self.cos_angular_radius - 64.0 * f64::EPSILON,
        )
    }
}

/// Derive a conservative surface cap from an actual boresight intercept.
///
/// `observer_bf` and `boresight_bf` are body-fixed vectors. The FOV must be
/// enclosed by the circular cone `fov_half_angle_rad`. The returned cap is
/// centered on the near-side boresight ray/sphere intersection.
///
/// The cap radius follows from a chord bound. Every FOV ray is at most `beta`
/// from boresight and has a near-side slant range between the extrema produced
/// by look angles `alpha ± beta`. For intercept slant ranges `rho` and `rho0`,
/// `|rho*d - rho0*d0|` is bounded by the radial-range difference plus
/// `2*sqrt(rho*rho0)*sin(beta/2)`. Converting that chord to a central angle
/// yields a spherical cap that cannot discard a physical near-side intercept.
///
/// Returns `None` when the proof prerequisites are unavailable (degenerate
/// axes, boresight misses the body, surface-level observer, or a bound spanning
/// the whole sphere). Callers must interpret `None` as "do not cull".
pub(crate) fn conservative_surface_cap(
    observer_bf: [f64; 3],
    boresight_bf: [f64; 3],
    fov_half_angle_rad: f64,
    body_radius_km: f64,
) -> Option<ConservativeSurfaceCap> {
    if !observer_bf.iter().all(|value| value.is_finite())
        || !boresight_bf.iter().all(|value| value.is_finite())
        || !fov_half_angle_rad.is_finite()
        || !(0.0..FRAC_PI_2).contains(&fov_half_angle_rad)
        || !body_radius_km.is_finite()
        || body_radius_km <= 0.0
    {
        return None;
    }

    let observer_radius = norm3(observer_bf);
    let boresight_norm = norm3(boresight_bf);
    if !observer_radius.is_finite()
        || observer_radius <= body_radius_km * (1.0 + 64.0 * f64::EPSILON)
        || !boresight_norm.is_finite()
        || boresight_norm <= 1e-15
    {
        return None;
    }

    let boresight = scale3(boresight_bf, 1.0 / boresight_norm);
    let nadir = scale3(observer_bf, -1.0 / observer_radius);
    let alpha = dot3(boresight, nadir).clamp(-1.0, 1.0).acos();
    let horizon_alpha = (body_radius_km / observer_radius).asin();

    let projection = dot3(observer_bf, boresight);
    let discriminant = projection * projection
        - (observer_radius * observer_radius - body_radius_km * body_radius_km);
    let discriminant_tolerance = 128.0 * f64::EPSILON * observer_radius * observer_radius;
    if alpha > horizon_alpha + 64.0 * f64::EPSILON || discriminant < -discriminant_tolerance {
        return None;
    }

    let rho0 = -projection - discriminant.max(0.0).sqrt();
    if !rho0.is_finite() || rho0 < 0.0 {
        return None;
    }
    let intercept = [
        observer_bf[0] + rho0 * boresight[0],
        observer_bf[1] + rho0 * boresight[1],
        observer_bf[2] + rho0 * boresight[2],
    ];
    let (center_lat_rad, center_lon_rad, intercept_radius) = sub_satellite_point(intercept);
    if !center_lat_rad.is_finite()
        || !center_lon_rad.is_finite()
        || !intercept_radius.is_finite()
        || intercept_radius <= 1e-15
    {
        return None;
    }

    let slant_range = |look_angle: f64| {
        let sin_angle = look_angle.sin();
        observer_radius * look_angle.cos()
            - (body_radius_km * body_radius_km
                - observer_radius * observer_radius * sin_angle * sin_angle)
                .max(0.0)
                .sqrt()
    };
    let alpha_min = (alpha - fov_half_angle_rad).max(0.0);
    let alpha_max = (alpha + fov_half_angle_rad).min(horizon_alpha);
    let rho_min = slant_range(alpha_min);
    let rho_max = slant_range(alpha_max);
    if !rho_min.is_finite() || !rho_max.is_finite() || rho_min < 0.0 || rho_max < rho_min {
        return None;
    }

    let radial_delta = (rho_min - rho0).abs().max((rho_max - rho0).abs());
    let angular_chord = 2.0 * (rho_max * rho0).max(0.0).sqrt() * (0.5 * fov_half_angle_rad).sin();
    let rounding_margin =
        256.0 * f64::EPSILON * (observer_radius + body_radius_km + rho0 + rho_max).max(1.0);
    let chord_bound = radial_delta + angular_chord + rounding_margin;
    if !chord_bound.is_finite() || chord_bound >= 2.0 * body_radius_km {
        return None;
    }

    let angular_radius_rad = 2.0
        * (chord_bound / (2.0 * body_radius_km))
            .clamp(0.0, 1.0)
            .asin()
        + 1e-12;
    if !angular_radius_rad.is_finite() || angular_radius_rad >= PI {
        return None;
    }

    let (sin_center_lat, cos_center_lat) = center_lat_rad.sin_cos();
    let (sin_center_lon, cos_center_lon) = center_lon_rad.sin_cos();
    Some(ConservativeSurfaceCap {
        sin_center_lat,
        cos_center_lat,
        sin_center_lon,
        cos_center_lon,
        cos_angular_radius: angular_radius_rad.cos(),
    })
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
    pub fn from_spec(spec: &CoverageGridSpec, dimensions: CoverageGridDimensions) -> Self {
        let n_lat = dimensions.n_lat();
        let n_lon = dimensions.n_lon();
        let n_cells = dimensions.n_cells();
        let mut sin_lat = Vec::with_capacity(n_cells);
        let mut cos_lat = Vec::with_capacity(n_cells);
        let mut sin_lon = Vec::with_capacity(n_cells);
        let mut cos_lon = Vec::with_capacity(n_cells);
        for (lat_deg, lon_deg) in cell_centers(spec, dimensions) {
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
        trig_to_ecef(
            self.sin_lat[idx],
            self.cos_lat[idx],
            self.sin_lon[idx],
            self.cos_lon[idx],
            body_radius_km,
        )
    }
}

// ---------------------------------------------------------------------------
// Cell ECEF geometry
// ---------------------------------------------------------------------------

/// Body-fixed ECEF position on a sphere of `body_radius_km` from precomputed
/// cell trig values.
///
/// `[r·cos(lat)·cos(lon), r·cos(lat)·sin(lon), r·sin(lat)]` — shared by the
/// SoA [`CellTrigCache`] (access engine) and the footprint engine's per-cell
/// scan so the two paths use byte-identical geometry.
#[inline]
pub(crate) fn trig_to_ecef(
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
    body_radius_km: f64,
) -> [f64; 3] {
    [
        body_radius_km * cos_lat * cos_lon,
        body_radius_km * cos_lat * sin_lon,
        body_radius_km * sin_lat,
    ]
}

// ---------------------------------------------------------------------------
// Cosine-distance cap test
// ---------------------------------------------------------------------------

/// Test whether a cell at `(sin_lat_c, cos_lat_c, sin_lon_c, cos_lon_c)` is
/// inside the spherical cap of half-angle `acos(cos_lambda)` centered at
/// `(sin_lat_s, cos_lat_s, sin_lon_s, cos_lon_s)`.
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
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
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
        let dimensions = spec.dimensions().unwrap();
        let centers: Vec<_> = cell_centers(&spec, dimensions).collect();
        assert_eq!(centers.len(), dimensions.n_cells());
        // First cell is at lat=-7.5, lon=-17.5
        assert!((centers[0].0 - (-7.5)).abs() < 1e-10);
        assert!((centers[0].1 - (-17.5)).abs() < 1e-10);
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
    fn conservative_cap_centers_on_off_nadir_boresight_intercept() {
        let body_radius = 6378.137;
        let observer = [body_radius + 500.0, 0.0, 0.0];
        let tilt = 20.0_f64.to_radians();
        let cap = conservative_surface_cap(
            observer,
            [-tilt.cos(), tilt.sin(), 0.0],
            5.0_f64.to_radians(),
            body_radius,
        )
        .expect("off-nadir boresight intersects the body");
        let direction = [-tilt.cos(), tilt.sin(), 0.0];
        let projection = dot3(observer, direction);
        let discriminant =
            projection * projection - (norm3(observer).powi(2) - body_radius * body_radius);
        let range = -projection - discriminant.sqrt();
        let intercept = [
            observer[0] + range * direction[0],
            observer[1] + range * direction[1],
            observer[2] + range * direction[2],
        ];
        let (lat, lon, _) = sub_satellite_point(intercept);
        assert!(lon > 0.0);
        let (sin_lat, cos_lat) = lat.sin_cos();
        let (sin_lon, cos_lon) = lon.sin_cos();
        assert!(cap.contains_trig(sin_lat, cos_lat, sin_lon, cos_lon));
    }

    #[test]
    fn conservative_cap_falls_back_when_boresight_misses_body() {
        let body_radius = 6378.137;
        let observer = [body_radius + 500.0, 0.0, 0.0];
        assert!(
            conservative_surface_cap(observer, [0.0, 1.0, 0.0], 5.0_f64.to_radians(), body_radius,)
                .is_none()
        );
    }

    #[test]
    fn conservative_cap_encloses_sampled_cone_intercepts_across_altitudes_and_tilts() {
        let body_radius = 1.0_f64;
        for observer_radius in [1.02_f64, 1.1, 1.5, 3.0] {
            let horizon = (body_radius / observer_radius).asin();
            for alpha in [0.0, 0.35 * horizon, 0.75 * horizon] {
                let beta = (0.2 * horizon).min(12.0_f64.to_radians());
                let observer = [observer_radius, 0.0, 0.0];
                let boresight = [-alpha.cos(), alpha.sin(), 0.0];
                let tangent = [alpha.sin(), alpha.cos(), 0.0];
                let cross = [0.0, 0.0, 1.0];
                let cap = conservative_surface_cap(observer, boresight, beta, body_radius)
                    .expect("sampled boresight must intersect");

                for radial_step in 0..=8 {
                    let delta = beta * radial_step as f64 / 8.0;
                    for azimuth_step in 0..72 {
                        let azimuth = TAU * azimuth_step as f64 / 72.0;
                        let direction = [
                            delta.cos() * boresight[0]
                                + delta.sin()
                                    * (azimuth.cos() * tangent[0] + azimuth.sin() * cross[0]),
                            delta.cos() * boresight[1]
                                + delta.sin()
                                    * (azimuth.cos() * tangent[1] + azimuth.sin() * cross[1]),
                            delta.cos() * boresight[2]
                                + delta.sin()
                                    * (azimuth.cos() * tangent[2] + azimuth.sin() * cross[2]),
                        ];
                        let projection = dot3(observer, direction);
                        let discriminant = projection * projection
                            - (observer_radius * observer_radius - body_radius * body_radius);
                        if discriminant < 0.0 {
                            continue;
                        }
                        let range = -projection - discriminant.sqrt();
                        if range < 0.0 {
                            continue;
                        }
                        let intercept = [
                            observer[0] + range * direction[0],
                            observer[1] + range * direction[1],
                            observer[2] + range * direction[2],
                        ];
                        let (lat, lon, _) = sub_satellite_point(intercept);
                        let (sin_lat, cos_lat) = lat.sin_cos();
                        let (sin_lon, cos_lon) = lon.sin_cos();
                        assert!(
                            cap.contains_trig(sin_lat, cos_lat, sin_lon, cos_lon),
                            "cap missed intercept at r={observer_radius}, alpha={alpha}, delta={delta}, azimuth={azimuth}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn cell_trig_cache_round_trips_to_ecef() {
        let spec = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 30.0);
        let dimensions = spec.dimensions().unwrap();
        let cache = CellTrigCache::from_spec(&spec, dimensions);
        assert_eq!(cache.n_cells, dimensions.n_cells());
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
    fn trig_to_ecef_matches_cell_trig_cache() {
        let (sl, cl) = 0.7_f64.sin_cos();
        let (sg, cg) = (-1.2_f64).sin_cos();
        let p = trig_to_ecef(sl, cl, sg, cg, 6378.137);
        assert!((norm3(p) - 6378.137).abs() < 1e-9);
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
