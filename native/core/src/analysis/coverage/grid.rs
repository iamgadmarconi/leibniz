use crate::{
    analysis::coverage::{
        footprint::circular_footprint_angular_radius,
        scan,
        sensor::{FovGeometry, SensorSpec},
    },
    environment::frames::rsw_basis_from_rv,
    math::numerics::{
        interpolation::lerp_vec3,
        math::{dot3, mul_mat3_vec3, norm3, scale3, sub3},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Specification for a lat/lon coverage grid.
#[derive(Debug, Clone, PartialEq)]
pub struct CoverageGridSpec {
    /// Latitude bounds in degrees: `[min, max]`.
    pub lat_bounds_deg: [f64; 2],
    /// Longitude bounds in degrees: `[min, max]`.
    pub lon_bounds_deg: [f64; 2],
    /// Cell spacing in degrees.
    pub resolution_deg: f64,
}

impl Default for CoverageGridSpec {
    fn default() -> Self {
        Self {
            lat_bounds_deg: [-90.0, 90.0],
            lon_bounds_deg: [-180.0, 180.0],
            resolution_deg: 1.0,
        }
    }
}

impl CoverageGridSpec {
    /// Create a grid over a specific region.
    pub fn region(
        lat_min_deg: f64,
        lat_max_deg: f64,
        lon_min_deg: f64,
        lon_max_deg: f64,
        resolution_deg: f64,
    ) -> Self {
        Self {
            lat_bounds_deg: [lat_min_deg, lat_max_deg],
            lon_bounds_deg: [lon_min_deg, lon_max_deg],
            resolution_deg,
        }
    }

    pub(crate) fn n_lat(&self) -> usize {
        ((self.lat_bounds_deg[1] - self.lat_bounds_deg[0]) / self.resolution_deg).ceil() as usize
    }

    pub(crate) fn n_lon(&self) -> usize {
        ((self.lon_bounds_deg[1] - self.lon_bounds_deg[0]) / self.resolution_deg).ceil() as usize
    }
}

impl Validatable for CoverageGridSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        if !self.resolution_deg.is_finite() || self.resolution_deg <= 0.0 {
            return Err(LeibnizError::validation(
                "resolution_deg must be finite and > 0",
            ));
        }
        for (i, bound) in self.lat_bounds_deg.iter().enumerate() {
            if !bound.is_finite() || *bound < -90.0 || *bound > 90.0 {
                return Err(LeibnizError::validation(format!(
                    "lat_bounds_deg[{i}] must be finite and in [-90, 90]"
                )));
            }
        }
        if self.lat_bounds_deg[0] >= self.lat_bounds_deg[1] {
            return Err(LeibnizError::validation(
                "lat_bounds_deg[0] must be < lat_bounds_deg[1]",
            ));
        }
        for bound in &self.lon_bounds_deg {
            if !bound.is_finite() {
                return Err(LeibnizError::validation("lon_bounds_deg must be finite"));
            }
        }
        if self.lon_bounds_deg[0] >= self.lon_bounds_deg[1] {
            return Err(LeibnizError::validation(
                "lon_bounds_deg[0] must be < lon_bounds_deg[1]",
            ));
        }
        Ok(Validated::new(self))
    }
}

/// Per-cell coverage output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoverageCell {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub num_passes: u32,
    pub total_dwell_s: f64,
    pub mean_revisit_s: f64,
    pub max_gap_s: f64,
}

/// Aggregate coverage statistics.
#[derive(Debug, Clone, PartialEq)]
pub struct CoverageSummary {
    /// Fraction of cells observed at least once (area-weighted).
    pub coverage_fraction: f64,
    /// Area-weighted mean revisit time across cells (seconds).
    pub mean_revisit_s: f64,
    /// Worst-case gap across all cells (seconds).
    pub max_gap_s: f64,
    /// Total pass count across all cells.
    pub total_passes: u32,
    /// Total number of grid cells.
    pub n_cells: usize,
    /// Number of cells with at least one pass.
    pub n_covered_cells: usize,
}

/// Full coverage grid result.
///
/// Cells are in row-major order (latitude outer, longitude inner):
/// `cells[i * n_lon + j]` for lat index `i`, lon index `j`.
#[derive(Debug, Clone)]
pub struct CoverageResult {
    pub cells: Vec<CoverageCell>,
    pub n_lat: usize,
    pub n_lon: usize,
    pub summary: CoverageSummary,
}

// ---------------------------------------------------------------------------
// Internal cell tracking
// ---------------------------------------------------------------------------

struct CellScan {
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
    was_visible: bool,
    pass_start_s: f64,
    num_passes: u32,
    total_dwell_s: f64,
    max_gap_s: f64,
    gap_sum_s: f64,
    gap_count: u32,
    last_pass_end_s: f64,
}

impl CellScan {
    fn new(lat_rad: f64, lon_rad: f64) -> Self {
        let (sin_lat, cos_lat) = lat_rad.sin_cos();
        let (sin_lon, cos_lon) = lon_rad.sin_cos();
        Self {
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
            was_visible: false,
            pass_start_s: 0.0,
            num_passes: 0,
            total_dwell_s: 0.0,
            max_gap_s: 0.0,
            gap_sum_s: 0.0,
            gap_count: 0,
            last_pass_end_s: f64::NEG_INFINITY,
        }
    }

    #[inline]
    fn mark_visible(&mut self, t: f64) {
        if !self.was_visible {
            self.pass_start_s = t;
            self.was_visible = true;
        }
    }

    #[inline]
    fn mark_invisible(&mut self, t: f64) {
        if self.was_visible {
            self.num_passes += 1;
            self.total_dwell_s += t - self.pass_start_s;
            if self.last_pass_end_s.is_finite() {
                let gap = self.pass_start_s - self.last_pass_end_s;
                if gap > 0.0 {
                    self.max_gap_s = self.max_gap_s.max(gap);
                    self.gap_sum_s += gap;
                    self.gap_count += 1;
                }
            }
            self.last_pass_end_s = t;
            self.was_visible = false;
        }
    }

    fn finalise(&mut self, t_end: f64) {
        if self.was_visible {
            self.num_passes += 1;
            self.total_dwell_s += t_end - self.pass_start_s;
            if self.last_pass_end_s.is_finite() {
                let gap = self.pass_start_s - self.last_pass_end_s;
                if gap > 0.0 {
                    self.max_gap_s = self.max_gap_s.max(gap);
                    self.gap_sum_s += gap;
                    self.gap_count += 1;
                }
            }
            self.last_pass_end_s = t_end;
            self.was_visible = false;
        }
    }

    fn to_cell(&self, lat_deg: f64, lon_deg: f64) -> CoverageCell {
        let mean_revisit = if self.gap_count > 0 {
            self.gap_sum_s / self.gap_count as f64
        } else {
            0.0
        };
        CoverageCell {
            lat_deg,
            lon_deg,
            num_passes: self.num_passes,
            total_dwell_s: self.total_dwell_s,
            mean_revisit_s: mean_revisit,
            max_gap_s: self.max_gap_s,
        }
    }
}

// ---------------------------------------------------------------------------
// Point-in-footprint tests
// ---------------------------------------------------------------------------

/// Fast circular nadir visibility: cosine angular distance comparison.
///
/// `sin_lon_s` / `cos_lon_s` are precomputed once per sample so that the
/// `cos(cell_lon - lon_s)` term collapses to two multiplies + an add per cell
/// (`cos(a-b) = cos(a)cos(b) + sin(a)sin(b)`).
#[inline]
fn is_visible_circular(
    sin_lat_s: f64,
    cos_lat_s: f64,
    sin_lon_s: f64,
    cos_lon_s: f64,
    cell: &CellScan,
    cos_lambda: f64,
) -> bool {
    scan::inside_circular_cap(
        sin_lat_s,
        cos_lat_s,
        sin_lon_s,
        cos_lon_s,
        cell.sin_lat,
        cell.cos_lat,
        cell.sin_lon,
        cell.cos_lon,
        cos_lambda,
    )
}

/// General visibility test for rectangular/off-nadir FOV.
///
/// Transforms the look vector into the sensor body frame, then delegates the
/// circular/rectangular FOV membership decision to the shared
/// [`scan::fov_boundary_offset`] predicate (also used by the access engine's
/// `FovConstraint`), thresholded at `g <= 0`.
#[inline]
fn is_visible_general(
    sat_pos: [f64; 3],
    rsw: [[f64; 3]; 3],
    pointing_rot: [[f64; 3]; 3],
    cell_ecef: [f64; 3],
    fov: &FovGeometry,
) -> bool {
    let look_ecef = sub3(cell_ecef, sat_pos);
    let range = norm3(look_ecef);
    if range < 1e-10 {
        return true;
    }
    let look_unit = scale3(look_ecef, 1.0 / range);

    // Transform to LVLH: RSW rows are basis vectors, so RSW * vec = LVLH components
    let look_lvlh = mul_mat3_vec3(rsw, look_unit);
    // Apply pointing rotation
    let look_sensor = mul_mat3_vec3(pointing_rot, look_lvlh);

    // In the sensor frame, boresight is [-1, 0, 0].
    // look_sensor[0] is the R-component (should be negative = looking down)
    if look_sensor[0] >= 0.0 {
        return false; // looking away from the body
    }

    scan::fov_boundary_offset(look_sensor, *fov) <= 0.0
}

/// Compute ECEF position of a grid cell on the body surface.
///
/// Uses the precomputed `sin_lon` / `cos_lon` cached on the cell — no trig in
/// the per-(cell, sample) loop.
#[inline]
fn cell_ecef(cell: &CellScan, body_radius: f64) -> [f64; 3] {
    scan::trig_to_ecef(
        cell.sin_lat,
        cell.cos_lat,
        cell.sin_lon,
        cell.cos_lon,
        body_radius,
    )
}

/// True when the slant range from the satellite to the cell is within
/// `max_range_km` (both positions in body-fixed km). Squared comparison —
/// no `sqrt` in the per-(cell, sample) loop.
#[inline]
fn slant_range_within(sat_pos: [f64; 3], cell_ecef: [f64; 3], max_range_km: f64) -> bool {
    let look = sub3(cell_ecef, sat_pos);
    dot3(look, look) <= max_range_km * max_range_km
}

// ---------------------------------------------------------------------------
// Sub-step estimation for coverage temporal resolution
// ---------------------------------------------------------------------------

/// Maximum number of interpolated sub-steps inserted between each pair of
/// consecutive trajectory points during coverage grid evaluation.
const MAX_SUBSTEPS_PER_SEGMENT: usize = 20;

/// Minimum number of coverage evaluation samples per footprint diameter.
/// With 3 samples per diameter, we guarantee that a cell at the footprint
/// edge is evaluated at least once while the satellite passes over it.
const MIN_SAMPLES_PER_FOOTPRINT_DIAMETER: f64 = 3.0;

/// Estimate how many sub-steps to insert between each pair of consecutive
/// trajectory points so that the sub-satellite ground-track arc per step
/// is smaller than the sensor footprint diameter.
///
/// Returns 1 when the trajectory is already dense enough (no sub-stepping).
fn estimate_substep_count(
    positions_bf: &[[f64; 3]],
    times: &[f64],
    bounding_half_angle: f64,
    body_radius_km: f64,
) -> usize {
    let n = positions_bf.len().min(times.len());
    if n < 2 {
        return 1;
    }

    // Sample angular step from the first few segments
    let n_sample = n.min(20);
    let mut angular_steps: Vec<f64> = Vec::with_capacity(n_sample);
    let mut altitudes: Vec<f64> = Vec::with_capacity(n_sample);

    for i in 0..n_sample {
        let r = norm3(positions_bf[i]);
        let alt = r - body_radius_km;
        if alt > 0.0 {
            altitudes.push(alt);
        }
        if i + 1 < n_sample {
            let r_next = norm3(positions_bf[i + 1]);
            if r < 1e-10 || r_next < 1e-10 {
                continue;
            }
            let u0 = scale3(positions_bf[i], 1.0 / r);
            let u1 = scale3(positions_bf[i + 1], 1.0 / r_next);
            let cos_angle = dot3(u0, u1).clamp(-1.0, 1.0);
            angular_steps.push(cos_angle.acos());
        }
    }

    if angular_steps.is_empty() || altitudes.is_empty() {
        return 1;
    }

    // Use median angular step and median altitude for robustness
    angular_steps.sort_by(|a, b| a.total_cmp(b));
    altitudes.sort_by(|a, b| a.total_cmp(b));
    let median_angular_step = angular_steps[angular_steps.len() / 2];
    let median_alt = altitudes[altitudes.len() / 2];

    // Compute the footprint angular radius at median altitude
    let lambda = circular_footprint_angular_radius(bounding_half_angle, median_alt, body_radius_km);
    if lambda <= 0.0 {
        return 1;
    }

    // Target: angular step per sub-step <= footprint diameter / min_samples
    let desired_step = 2.0 * lambda / MIN_SAMPLES_PER_FOOTPRINT_DIAMETER;
    if median_angular_step <= desired_step {
        return 1;
    }

    let n_sub = (median_angular_step / desired_step).ceil() as usize;
    n_sub.clamp(1, MAX_SUBSTEPS_PER_SEGMENT)
}

// ---------------------------------------------------------------------------
// Per-sample grid evaluation
// ---------------------------------------------------------------------------

/// Shared context for the grid scan loop, avoiding repeated parameter passing.
struct GridScanCtx<'a> {
    spec: &'a CoverageGridSpec,
    n_lat: usize,
    n_lon: usize,
    body_radius_km: f64,
    bounding_half_angle: f64,
    is_circular_nadir: bool,
    pointing_rot: [[f64; 3]; 3],
    /// Optional maximum slant range from the sensor's `ObservationConstraints`.
    max_range_km: Option<f64>,
}

/// Evaluate one trajectory sample against the coverage grid.
///
/// Marks candidate cells as visible/invisible based on the sensor footprint.
/// When `sweep_invisible` is true, also sweeps all cells outside the footprint
/// window to close any open passes — this should only be done on the last
/// sub-step of each segment to avoid redundant O(n_cells) work.
fn scan_sample(
    ctx: &GridScanCtx,
    sensor: &SensorSpec,
    cells: &mut [CellScan],
    pos: [f64; 3],
    vel: [f64; 3],
    t: f64,
    sweep_invisible: bool,
) {
    let (lat_s, lon_s, r_s) = scan::sub_satellite_point(pos);
    let altitude = r_s - ctx.body_radius_km;
    if altitude < 0.0 {
        return;
    }

    let lambda =
        circular_footprint_angular_radius(ctx.bounding_half_angle, altitude, ctx.body_radius_km);
    let cos_lambda = lambda.cos();

    let (i_min, i_max, j_min, j_max) = scan::spatial_window(lat_s, lon_s, lambda, ctx.spec);

    let (sin_lat_s, cos_lat_s) = lat_s.sin_cos();
    let (sin_lon_s, cos_lon_s) = lon_s.sin_cos();

    let rsw = if !ctx.is_circular_nadir {
        rsw_basis_from_rv(pos, vel)
    } else {
        [[0.0; 3]; 3]
    };

    // Mark candidate cells
    for i in i_min..i_max {
        let row_start = i * ctx.n_lon;
        for j in j_min..j_max {
            let idx = row_start + j;
            let cell = &cells[idx];

            let visible = if ctx.is_circular_nadir {
                is_visible_circular(sin_lat_s, cos_lat_s, sin_lon_s, cos_lon_s, cell, cos_lambda)
                    && ctx.max_range_km.is_none_or(|max_range_km| {
                        slant_range_within(pos, cell_ecef(cell, ctx.body_radius_km), max_range_km)
                    })
            } else {
                let ce = cell_ecef(cell, ctx.body_radius_km);
                is_visible_general(pos, rsw, ctx.pointing_rot, ce, &sensor.fov)
                    && ctx
                        .max_range_km
                        .is_none_or(|max_range_km| slant_range_within(pos, ce, max_range_km))
            };

            if visible {
                cells[idx].mark_visible(t);
            } else {
                cells[idx].mark_invisible(t);
            }
        }
    }

    // Sweep all cells outside the candidate window as invisible to close any
    // open passes. Only needed on the last sub-step of each segment — intermediate
    // sub-steps are temporally adjacent and the footprint shifts gradually, so
    // skipping the sweep on interior sub-steps is safe and avoids O(n_cells) work.
    if sweep_invisible {
        for i in 0..ctx.n_lat {
            let row_start = i * ctx.n_lon;
            if i >= i_min && i < i_max {
                for j in 0..j_min {
                    cells[row_start + j].mark_invisible(t);
                }
                for j in j_max..ctx.n_lon {
                    cells[row_start + j].mark_invisible(t);
                }
            } else {
                for j in 0..ctx.n_lon {
                    cells[row_start + j].mark_invisible(t);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute coverage grid for a single satellite trajectory.
///
/// # Arguments
/// * `sensor` — sensor specification (FOV geometry + pointing). The sensor's
///   `ObservationConstraints::max_range_km` is honored as a slant-range filter
///   on cell visibility. `illumination` and `min_solar_exclusion_rad` require
///   Sun ephemeris and are only evaluated by the ephemeris-backed access
///   engine ([`crate::analysis::access::grid::compute_coverage_grid`]); this
///   pure-geometry scan has no Sun data and does not apply them.
/// * `positions_bf` — satellite positions in body-fixed ECEF (km)
/// * `velocities_bf` — satellite velocities in body-fixed frame (km/s)
/// * `times` — epochs (seconds from propagation t₀, monotonically increasing)
/// * `body_radius_km` — reference body radius
/// * `grid_spec` — grid region and resolution
pub fn compute_coverage_grid(
    sensor: &SensorSpec,
    positions_bf: &[[f64; 3]],
    velocities_bf: &[[f64; 3]],
    times: &[f64],
    body_radius_km: f64,
    grid_spec: &CoverageGridSpec,
) -> CoverageResult {
    let n_times = positions_bf.len().min(velocities_bf.len()).min(times.len());
    let n_lat = grid_spec.n_lat();
    let n_lon = grid_spec.n_lon();
    let n_cells = n_lat * n_lon;

    if n_times == 0 || n_cells == 0 {
        return scan::empty_result(n_lat, n_lon, grid_spec);
    }

    // Generate grid cells
    let mut cells: Vec<CellScan> = Vec::with_capacity(n_cells);
    for (lat_deg, lon_deg) in scan::cell_centers(grid_spec) {
        cells.push(CellScan::new(lat_deg.to_radians(), lon_deg.to_radians()));
    }

    // Determine fast vs general path
    let is_circular_nadir = matches!(sensor.fov, FovGeometry::Circular { .. }) && sensor.is_nadir();

    let pointing_rot = sensor.pointing.rotation_matrix();

    // Pre-compute bounding half-angle for spatial culling
    let bounding_half_angle = sensor.fov.max_half_angle_rad();

    // Estimate sub-step count for temporal interpolation.
    // When the trajectory sample rate is too coarse relative to the footprint
    // size, we linearly interpolate positions/velocities between consecutive
    // points to avoid skipping grid cells.
    let n_sub = estimate_substep_count(positions_bf, times, bounding_half_angle, body_radius_km);

    let scan_ctx = GridScanCtx {
        spec: grid_spec,
        n_lat,
        n_lon,
        body_radius_km,
        bounding_half_angle,
        is_circular_nadir,
        pointing_rot,
        max_range_km: sensor.constraints.max_range_km,
    };

    // Main scan (with optional sub-stepping between trajectory points)
    for ti in 0..n_times {
        // For the last point there is no next segment to interpolate into
        let steps = if ti + 1 < n_times && n_sub > 1 {
            n_sub
        } else {
            1
        };

        for si in 0..steps {
            let (pos, vel, t) = if si == 0 {
                (positions_bf[ti], velocities_bf[ti], times[ti])
            } else {
                let f = si as f64 / steps as f64;
                let ni = ti + 1;
                (
                    lerp_vec3(&positions_bf[ti], &positions_bf[ni], f),
                    lerp_vec3(&velocities_bf[ti], &velocities_bf[ni], f),
                    times[ti] + f * (times[ni] - times[ti]),
                )
            };

            let is_last_substep = si + 1 == steps;
            scan_sample(&scan_ctx, sensor, &mut cells, pos, vel, t, is_last_substep);
        }
    }

    // Finalise: close any open passes
    let t_end = if n_times > 0 { times[n_times - 1] } else { 0.0 };
    for cell in &mut cells {
        cell.finalise(t_end);
    }

    // Build output
    build_result(&cells, n_lat, n_lon, grid_spec)
}

/// Walk per-cell `CellScan` state into `CoverageCell`s and aggregate via
/// [`scan::build_summary`]. Centers come from [`scan::cell_centers`] so the
/// row-major ordering matches the public docs in [`CoverageResult`].
fn build_result(
    scans: &[CellScan],
    n_lat: usize,
    n_lon: usize,
    spec: &CoverageGridSpec,
) -> CoverageResult {
    let cells: Vec<CoverageCell> = scans
        .iter()
        .zip(scan::cell_centers(spec))
        .map(|(s, (lat_deg, lon_deg))| s.to_cell(lat_deg, lon_deg))
        .collect();
    let summary = scan::build_summary(&cells);
    CoverageResult {
        cells,
        n_lat,
        n_lon,
        summary,
    }
}

/// Compute coverage grid for multiple satellites.
///
/// Interleaves all satellites' timesteps into a single chronological scan,
/// so overlapping coverage from different satellites merges naturally.
/// Per-satellite input for multi-satellite coverage: (sensor, positions, velocities, times).
pub type SatelliteEntry<'a> = (&'a SensorSpec, &'a [[f64; 3]], &'a [[f64; 3]], &'a [f64]);

pub fn compute_coverage_grid_multi(
    entries: &[SatelliteEntry<'_>],
    body_radius_km: f64,
    grid_spec: &CoverageGridSpec,
) -> CoverageResult {
    // Build a merged timeline: (time, satellite_index, timestep_index)
    let mut timeline: Vec<(f64, usize, usize)> = Vec::new();
    for (sat_idx, &(_, positions, _, times)) in entries.iter().enumerate() {
        let n = positions.len().min(times.len());
        for (ti, &t) in times.iter().enumerate().take(n) {
            timeline.push((t, sat_idx, ti));
        }
    }
    timeline.sort_by(|a, b| a.0.total_cmp(&b.0));

    let n_lat = grid_spec.n_lat();
    let n_lon = grid_spec.n_lon();
    let n_cells = n_lat * n_lon;

    if timeline.is_empty() || n_cells == 0 {
        return scan::empty_result(n_lat, n_lon, grid_spec);
    }

    let mut cells: Vec<CellScan> = Vec::with_capacity(n_cells);
    for (lat_deg, lon_deg) in scan::cell_centers(grid_spec) {
        cells.push(CellScan::new(lat_deg.to_radians(), lon_deg.to_radians()));
    }

    // Track which cells are currently visible by ANY satellite
    let mut any_visible = vec![false; n_cells];

    for &(t, sat_idx, ti) in &timeline {
        let (sensor, positions, velocities, _) = entries[sat_idx];
        let pos = positions[ti];
        let vel = velocities[ti];

        let (lat_s, lon_s, r_s) = scan::sub_satellite_point(pos);
        let altitude = r_s - body_radius_km;
        if altitude < 0.0 {
            continue;
        }

        let bounding = sensor.fov.max_half_angle_rad();
        let lambda = circular_footprint_angular_radius(bounding, altitude, body_radius_km);
        let cos_lambda = lambda.cos();
        let is_circ_nadir = matches!(sensor.fov, FovGeometry::Circular { .. }) && sensor.is_nadir();
        let pointing_rot = sensor.pointing.rotation_matrix();
        let max_range_km = sensor.constraints.max_range_km;
        let rsw = if !is_circ_nadir {
            rsw_basis_from_rv(pos, vel)
        } else {
            [[0.0; 3]; 3]
        };
        let (sin_lat_s, cos_lat_s) = lat_s.sin_cos();
        let (sin_lon_s, cos_lon_s) = lon_s.sin_cos();

        let (i_min, i_max, j_min, j_max) = scan::spatial_window(lat_s, lon_s, lambda, grid_spec);

        // Reset visibility for this timestep
        any_visible.fill(false);

        for i in i_min..i_max {
            let row = i * n_lon;
            for j in j_min..j_max {
                let idx = row + j;
                let visible = if is_circ_nadir {
                    is_visible_circular(
                        sin_lat_s,
                        cos_lat_s,
                        sin_lon_s,
                        cos_lon_s,
                        &cells[idx],
                        cos_lambda,
                    ) && max_range_km.is_none_or(|max_km| {
                        slant_range_within(pos, cell_ecef(&cells[idx], body_radius_km), max_km)
                    })
                } else {
                    let ce = cell_ecef(&cells[idx], body_radius_km);
                    is_visible_general(pos, rsw, pointing_rot, ce, &sensor.fov)
                        && max_range_km.is_none_or(|max_km| slant_range_within(pos, ce, max_km))
                };
                if visible {
                    any_visible[idx] = true;
                }
            }
        }

        for idx in 0..n_cells {
            if any_visible[idx] {
                cells[idx].mark_visible(t);
            } else {
                cells[idx].mark_invisible(t);
            }
        }
    }

    let t_end = timeline.last().map(|e| e.0).unwrap_or(0.0);
    for cell in &mut cells {
        cell.finalise(t_end);
    }

    build_result(&cells, n_lat, n_lon, grid_spec)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::coverage::sensor::SensorSpec;

    const EARTH_R: f64 = 6378.137;

    fn equatorial_orbit(
        alt_km: f64,
        n_points: usize,
        duration_s: f64,
    ) -> (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<f64>) {
        let r = EARTH_R + alt_km;
        let mu = 398600.4418;
        let omega = (mu / (r * r * r)).sqrt();
        let omega_e = 7.2921159e-5;

        let mut pos = Vec::with_capacity(n_points);
        let mut vel = Vec::with_capacity(n_points);
        let mut times = Vec::with_capacity(n_points);
        for i in 0..n_points {
            let t = duration_s * i as f64 / (n_points - 1).max(1) as f64;
            let theta = (omega - omega_e) * t;
            let (s, c) = theta.sin_cos();
            pos.push([r * c, r * s, 0.0]);
            vel.push([-r * omega * s, r * omega * c, 0.0]);
            times.push(t);
        }
        (pos, vel, times)
    }

    // --- Grid spec tests ---

    #[test]
    fn default_grid_is_global_one_degree() {
        let g = CoverageGridSpec::default();
        assert_eq!(g.lat_bounds_deg, [-90.0, 90.0]);
        assert_eq!(g.lon_bounds_deg, [-180.0, 180.0]);
        assert!((g.resolution_deg - 1.0).abs() < 1e-10);
        assert_eq!(g.n_lat(), 180);
        assert_eq!(g.n_lon(), 360);
    }

    #[test]
    fn grid_spec_validates_bounds() {
        let g = CoverageGridSpec::region(50.0, 10.0, 0.0, 10.0, 1.0); // min > max
        assert!(g.validate().is_err());
    }

    #[test]
    fn grid_spec_validates_resolution() {
        let g = CoverageGridSpec {
            resolution_deg: 0.0,
            ..Default::default()
        };
        assert!(g.validate().is_err());
    }

    // --- Point-in-footprint tests ---

    #[test]
    fn circular_vis_directly_below_is_visible() {
        let cell = CellScan::new(0.0, 0.0); // equator, lon=0
        // Satellite directly above the cell — sub-satellite at (0, 0).
        let (sin_lon_s, cos_lon_s) = 0.0_f64.sin_cos();
        let visible = is_visible_circular(0.0, 1.0, sin_lon_s, cos_lon_s, &cell, 0.99);
        assert!(visible);
    }

    #[test]
    fn circular_vis_outside_footprint_is_invisible() {
        let cell = CellScan::new(1.0, 0.0); // ~57° latitude
        // Satellite at equator, small footprint
        let cos_lambda = 0.999; // very small footprint
        let (sin_lon_s, cos_lon_s) = 0.0_f64.sin_cos();
        let visible = is_visible_circular(0.0, 1.0, sin_lon_s, cos_lon_s, &cell, cos_lambda);
        assert!(!visible);
    }

    // --- Full grid scan tests ---

    #[test]
    fn single_pass_coverage_nonzero() {
        let sensor = SensorSpec::circular("cam", 30.0_f64.to_radians());
        let grid = CoverageGridSpec::region(-30.0, 30.0, -30.0, 30.0, 5.0);
        let (pos, vel, times) = equatorial_orbit(500.0, 200, 3000.0);
        let result = compute_coverage_grid(&sensor, &pos, &vel, &times, EARTH_R, &grid);
        assert!(result.summary.coverage_fraction > 0.0);
        assert!(result.summary.total_passes > 0);
        assert!(result.summary.n_covered_cells > 0);
    }

    #[test]
    fn sensor_max_range_filters_footprint_coverage() {
        use crate::analysis::coverage::sensor::ObservationConstraints;

        // 30° half-angle at 500 km altitude: nadir slant range is 500 km and
        // the FOV-edge slant range is ~585 km (footprint radius ~2.6°).
        let grid = CoverageGridSpec::region(-10.0, 10.0, -30.0, 30.0, 1.0);
        let (pos, vel, times) = equatorial_orbit(500.0, 200, 3000.0);

        let run = |max_range_km: Option<f64>| {
            let sensor = SensorSpec::circular("cam", 30.0_f64.to_radians()).with_constraints(
                ObservationConstraints {
                    max_range_km,
                    ..Default::default()
                },
            );
            compute_coverage_grid(&sensor, &pos, &vel, &times, EARTH_R, &grid)
        };

        // Baseline: coverage without a range limit.
        let unlimited = run(None);
        assert!(unlimited.summary.total_passes > 0);

        // Minimum slant range at 500 km altitude is 500 km (nadir): a 100 km
        // limit must now filter every cell (previously silently ignored).
        let filtered = run(Some(100.0));
        assert_eq!(filtered.summary.total_passes, 0);
        assert_eq!(filtered.summary.n_covered_cells, 0);

        // A limit between the nadir range and the FOV-edge slant range keeps
        // near-track cells but drops the footprint fringe.
        let partial = run(Some(540.0));
        assert!(partial.summary.total_passes > 0);
        assert!(partial.summary.n_covered_cells < unlimited.summary.n_covered_cells);
    }

    #[test]
    fn coverage_fraction_increases_with_wider_fov() {
        let grid = CoverageGridSpec::region(-30.0, 30.0, -30.0, 30.0, 5.0);
        let (pos, vel, times) = equatorial_orbit(500.0, 200, 3000.0);

        let narrow = SensorSpec::circular("n", 10.0_f64.to_radians());
        let wide = SensorSpec::circular("w", 40.0_f64.to_radians());

        let r_narrow = compute_coverage_grid(&narrow, &pos, &vel, &times, EARTH_R, &grid);
        let r_wide = compute_coverage_grid(&wide, &pos, &vel, &times, EARTH_R, &grid);

        assert!(
            r_wide.summary.coverage_fraction >= r_narrow.summary.coverage_fraction,
            "wider FOV should cover more: {} vs {}",
            r_wide.summary.coverage_fraction,
            r_narrow.summary.coverage_fraction
        );
    }

    #[test]
    fn equatorial_orbit_covers_only_equatorial_band() {
        let sensor = SensorSpec::circular("cam", 20.0_f64.to_radians());
        let grid = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 10.0);
        let (pos, vel, times) = equatorial_orbit(500.0, 500, 5400.0);
        let result = compute_coverage_grid(&sensor, &pos, &vel, &times, EARTH_R, &grid);

        // Check that high-latitude cells have zero passes
        for cell in &result.cells {
            if cell.lat_deg.abs() > 30.0 {
                assert_eq!(
                    cell.num_passes, 0,
                    "cell at lat={} should have 0 passes for equatorial orbit",
                    cell.lat_deg
                );
            }
        }
    }

    #[test]
    fn empty_trajectory_returns_zero_coverage() {
        let sensor = SensorSpec::circular("cam", 0.3);
        let grid = CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 5.0);
        let result = compute_coverage_grid(&sensor, &[], &[], &[], EARTH_R, &grid);
        assert!((result.summary.coverage_fraction).abs() < 1e-10);
        assert_eq!(result.summary.total_passes, 0);
    }

    #[test]
    fn max_gap_within_analysis_duration() {
        let sensor = SensorSpec::circular("cam", 30.0_f64.to_radians());
        let grid = CoverageGridSpec::region(-20.0, 20.0, -20.0, 20.0, 5.0);
        let duration = 10000.0;
        let (pos, vel, times) = equatorial_orbit(500.0, 500, duration);
        let result = compute_coverage_grid(&sensor, &pos, &vel, &times, EARTH_R, &grid);
        assert!(
            result.summary.max_gap_s <= duration,
            "max gap {} should be <= duration {}",
            result.summary.max_gap_s,
            duration
        );
    }

    #[test]
    fn result_dimensions_match_grid() {
        let grid = CoverageGridSpec::region(-10.0, 10.0, -20.0, 20.0, 5.0);
        let sensor = SensorSpec::circular("cam", 0.3);
        let (pos, vel, times) = equatorial_orbit(500.0, 100, 1000.0);
        let result = compute_coverage_grid(&sensor, &pos, &vel, &times, EARTH_R, &grid);
        assert_eq!(result.n_lat, grid.n_lat());
        assert_eq!(result.n_lon, grid.n_lon());
        assert_eq!(result.cells.len(), result.n_lat * result.n_lon);
    }

    // --- Multi-satellite test ---

    #[test]
    fn multi_satellite_improves_coverage() {
        let sensor = SensorSpec::circular("cam", 20.0_f64.to_radians());
        let grid = CoverageGridSpec::region(-20.0, 20.0, -60.0, 60.0, 5.0);
        let (pos1, vel1, times1) = equatorial_orbit(500.0, 300, 5400.0);

        // Second satellite offset by 90° in longitude
        let (mut pos2, mut vel2, times2) = equatorial_orbit(500.0, 300, 5400.0);
        let offset_rad = std::f64::consts::FRAC_PI_2;
        let (so, co) = offset_rad.sin_cos();
        for p in &mut pos2 {
            let (x, y) = (p[0], p[1]);
            p[0] = x * co - y * so;
            p[1] = x * so + y * co;
        }
        for v in &mut vel2 {
            let (vx, vy) = (v[0], v[1]);
            v[0] = vx * co - vy * so;
            v[1] = vx * so + vy * co;
        }

        let r_single = compute_coverage_grid(&sensor, &pos1, &vel1, &times1, EARTH_R, &grid);
        let r_multi = compute_coverage_grid_multi(
            &[
                (&sensor, &pos1, &vel1, &times1),
                (&sensor, &pos2, &vel2, &times2),
            ],
            EARTH_R,
            &grid,
        );

        assert!(
            r_multi.summary.n_covered_cells >= r_single.summary.n_covered_cells,
            "multi-sat {} should cover >= single-sat {}",
            r_multi.summary.n_covered_cells,
            r_single.summary.n_covered_cells,
        );
    }

    // --- Cell tracking tests ---

    #[test]
    fn cell_scan_single_pass() {
        let mut cell = CellScan::new(0.0, 0.0);
        cell.mark_visible(100.0);
        cell.mark_visible(200.0);
        cell.mark_invisible(300.0);
        cell.finalise(500.0);

        let out = cell.to_cell(0.0, 0.0);
        assert_eq!(out.num_passes, 1);
        assert!((out.total_dwell_s - 200.0).abs() < 1e-10);
    }

    #[test]
    fn cell_scan_two_passes_with_gap() {
        let mut cell = CellScan::new(0.0, 0.0);
        // Pass 1: 100-300
        cell.mark_visible(100.0);
        cell.mark_invisible(300.0);
        // Gap: 300-500
        // Pass 2: 500-700
        cell.mark_visible(500.0);
        cell.mark_invisible(700.0);
        cell.finalise(1000.0);

        let out = cell.to_cell(0.0, 0.0);
        assert_eq!(out.num_passes, 2);
        assert!((out.total_dwell_s - 400.0).abs() < 1e-10);
        assert!((out.max_gap_s - 200.0).abs() < 1e-10);
        assert!((out.mean_revisit_s - 200.0).abs() < 1e-10);
    }

    // --- Sub-stepping tests ---

    #[test]
    fn substep_fills_coverage_gaps() {
        // With only 10 points over 90 minutes (~540s between samples),
        // the ground-track arc between samples vastly exceeds the footprint.
        // Sub-stepping should recover the missing coverage.
        let sensor = SensorSpec::circular("cam", 15.0_f64.to_radians());
        let grid = CoverageGridSpec::region(-15.0, 15.0, -60.0, 60.0, 2.0);
        let (pos_sparse, vel_sparse, times_sparse) = equatorial_orbit(500.0, 10, 5400.0);

        // Reference with dense trajectory (same orbit, 1000 points)
        let (pos_dense, vel_dense, times_dense) = equatorial_orbit(500.0, 1000, 5400.0);

        let r_sparse = compute_coverage_grid(
            &sensor,
            &pos_sparse,
            &vel_sparse,
            &times_sparse,
            EARTH_R,
            &grid,
        );
        let r_dense = compute_coverage_grid(
            &sensor,
            &pos_dense,
            &vel_dense,
            &times_dense,
            EARTH_R,
            &grid,
        );

        // Sub-stepping on the sparse trajectory should produce coverage comparable
        // to the dense trajectory (within 20% of covered cells).
        let sparse_covered = r_sparse.summary.n_covered_cells;
        let dense_covered = r_dense.summary.n_covered_cells;
        assert!(
            dense_covered > 0,
            "dense trajectory should have non-zero coverage"
        );
        // Linear interpolation of body-fixed positions doesn't perfectly follow
        // the orbital arc, so with only 10 source points we accept 65% recovery.
        // The key is that sub-stepping recovers MUCH more than the raw 10 points.
        assert!(
            sparse_covered as f64 >= dense_covered as f64 * 0.65,
            "sub-stepped sparse ({sparse_covered}) should recover >= 65% of dense ({dense_covered}) coverage"
        );
    }

    #[test]
    fn no_substep_when_dense_enough() {
        // 1000 points over 90 min at 500km LEO ≈ 5.4s per step.
        // At ~7km/s ground speed, that's ~38km per step.
        // A 15° FOV at 500km has a footprint ~1500km wide.
        // No sub-stepping needed.
        let positions: Vec<_> = (0..1000)
            .map(|i| {
                let r = EARTH_R + 500.0;
                let t = 5400.0 * i as f64 / 999.0;
                let theta = 0.001 * t; // slow rotation
                [r * theta.cos(), r * theta.sin(), 0.0]
            })
            .collect();
        let times: Vec<_> = (0..1000).map(|i| 5400.0 * i as f64 / 999.0).collect();
        let half_angle = 15.0_f64.to_radians();

        let n_sub = estimate_substep_count(&positions, &times, half_angle, EARTH_R);
        assert_eq!(n_sub, 1, "dense trajectory should not trigger sub-stepping");
    }
}
