use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Maximum samples in one analysis timeline or supplied sample series.
///
/// One million samples cover a 30-day search at a 10-second cadence
/// (259,201 samples) with more than 3.8x headroom while retaining a finite
/// pre-allocation ceiling.
pub const MAX_ANALYSIS_SAMPLES: usize = 1_000_000;
/// Maximum cells in one coverage grid.
pub const MAX_COVERAGE_CELLS: usize = 1_000_000;
/// Maximum checked sample-by-cell-by-constraint work units in one analysis.
///
/// The default admits the combined reference profile of a 30-day, 10-second
/// search over a global 0.5-degree grid for three assets. That profile costs
/// 403,109,395,200 conservative leaf-evaluation units before spatial culling.
pub const MAX_ANALYSIS_WORK: usize = 1_000_000_000_000;
/// Maximum access-constraint leaves accepted in one request.
///
/// This transport-shape ceiling is intentionally independent of the much
/// larger aggregate work budget so raising timeline or coverage capacity does
/// not also permit an unbounded constraint vector.
pub const MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE: usize = 4_000;
/// Maximum selected occluders retained by one access/comms request.
///
/// One leaf is reserved for the sibling link-closure constraint.
pub const MAX_OCCLUSION_BODIES: usize = MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE - 1;
/// Maximum iterations accepted for one access refinement control.
pub const MAX_ACCESS_REFINEMENT_ITERATIONS: usize = 10_000;
/// Maximum vertices generated for one instantaneous footprint boundary.
pub const MAX_FOOTPRINT_BOUNDARY_POINTS: usize = 4_096;
/// Maximum footprint vertices retained by one series or aggregate batch.
pub const MAX_FOOTPRINT_VERTICES: usize = 1_000_000;

/// Checked resource limits applied before an analysis allocates or invokes a
/// provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AnalysisBudget {
    max_samples: usize,
    max_cells: usize,
    max_total_work: usize,
    max_refinement_iterations: usize,
}

impl AnalysisBudget {
    /// Construct a nonzero set of analysis limits.
    pub fn new(
        max_samples: usize,
        max_cells: usize,
        max_total_work: usize,
        max_refinement_iterations: usize,
    ) -> LeibnizResult<Self> {
        for (label, value) in [
            ("max_samples", max_samples),
            ("max_cells", max_cells),
            ("max_total_work", max_total_work),
            ("max_refinement_iterations", max_refinement_iterations),
        ] {
            if value == 0 {
                return Err(LeibnizError::validation(format!(
                    "analysis budget {label} must be greater than zero"
                )));
            }
        }
        Ok(Self {
            max_samples,
            max_cells,
            max_total_work,
            max_refinement_iterations,
        })
    }

    pub const fn max_samples(self) -> usize {
        self.max_samples
    }

    pub const fn max_cells(self) -> usize {
        self.max_cells
    }

    pub const fn max_total_work(self) -> usize {
        self.max_total_work
    }

    pub const fn max_refinement_iterations(self) -> usize {
        self.max_refinement_iterations
    }

    /// Validate a supplied or derived sample count.
    pub fn validate_sample_count(self, sample_count: usize) -> LeibnizResult<()> {
        validate_bounded_nonzero_count("analysis sample count", sample_count, self.max_samples)
    }

    /// Validate a derived coverage-cell count.
    pub fn validate_cell_count(self, cell_count: usize) -> LeibnizResult<()> {
        validate_bounded_nonzero_count("coverage cell count", cell_count, self.max_cells)
    }

    /// Validate one access solver's iteration bound.
    pub fn validate_refinement_iterations(
        self,
        label: &str,
        iterations: usize,
    ) -> LeibnizResult<()> {
        validate_bounded_nonzero_count(label, iterations, self.max_refinement_iterations)
    }

    /// Validate one circular or rectangular footprint boundary cardinality.
    pub fn validate_footprint_boundary_count(
        self,
        label: &str,
        boundary_points: usize,
    ) -> LeibnizResult<()> {
        validate_bounded_nonzero_count(label, boundary_points, MAX_FOOTPRINT_BOUNDARY_POINTS)
    }

    /// Check the retained vertex count for one footprint series or batch.
    pub fn checked_footprint_vertices(
        self,
        output_rows: usize,
        boundary_points_per_row: usize,
    ) -> LeibnizResult<usize> {
        let vertices = output_rows
            .checked_mul(boundary_points_per_row)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "footprint vertex-count arithmetic overflow for {output_rows} rows and \
                     {boundary_points_per_row} boundary points per row"
                ))
            })?;
        self.validate_footprint_vertices(vertices)?;
        Ok(vertices)
    }

    /// Enforce the aggregate retained-vertex ceiling after checked summation.
    pub fn validate_footprint_vertices(self, vertices: usize) -> LeibnizResult<()> {
        if vertices > MAX_FOOTPRINT_VERTICES {
            return Err(LeibnizError::validation(format!(
                "footprint vertex count {vertices} exceeds the supported limit of \
                 {MAX_FOOTPRINT_VERTICES}"
            )));
        }
        Ok(())
    }

    /// Multiply work factors with checked arithmetic and enforce the total-work
    /// ceiling. This performs no allocation.
    pub fn checked_total_work(self, factors: &[(&str, usize)]) -> LeibnizResult<usize> {
        let mut total = 1usize;
        for &(label, factor) in factors {
            total = total.checked_mul(factor).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "analysis total-work arithmetic overflow while multiplying {label}={factor}"
                ))
            })?;
        }
        if total > self.max_total_work {
            return Err(LeibnizError::validation(format!(
                "analysis total work {total} exceeds the supported limit of {}",
                self.max_total_work
            )));
        }
        Ok(total)
    }
}

impl Default for AnalysisBudget {
    fn default() -> Self {
        Self {
            max_samples: MAX_ANALYSIS_SAMPLES,
            max_cells: MAX_COVERAGE_CELLS,
            max_total_work: MAX_ANALYSIS_WORK,
            max_refinement_iterations: MAX_ACCESS_REFINEMENT_ITERATIONS,
        }
    }
}

/// Validate an optional occluder vector before identities are cloned or
/// resolved. An empty vector is a valid explicit no-occlusion policy.
pub fn validate_occluder_count(count: usize) -> LeibnizResult<()> {
    if count > MAX_OCCLUSION_BODIES {
        return Err(LeibnizError::validation(format!(
            "occluder count {count} exceeds the supported limit of {MAX_OCCLUSION_BODIES}"
        )));
    }
    Ok(())
}

fn validate_bounded_nonzero_count(label: &str, value: usize, max: usize) -> LeibnizResult<()> {
    if value == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be greater than zero"
        )));
    }
    if value > max {
        return Err(LeibnizError::validation(format!(
            "{label} {value} exceeds the supported limit of {max}"
        )));
    }
    Ok(())
}

/// Validated, allocation-free description of a uniformly sampled analysis
/// interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SampleGrid {
    start_s: f64,
    end_s: f64,
    step_s: f64,
    sample_count: usize,
}

impl SampleGrid {
    pub fn new(time_span: (f64, f64), step_s: f64) -> LeibnizResult<Self> {
        Self::with_budget(time_span, step_s, AnalysisBudget::default())
    }

    pub fn with_budget(
        time_span: (f64, f64),
        step_s: f64,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        let (start_s, end_s) = time_span;
        if !start_s.is_finite() || !end_s.is_finite() || end_s <= start_s {
            return Err(LeibnizError::validation(
                "analysis time_span must contain finite values with end after start",
            ));
        }
        if !step_s.is_finite() || step_s <= 0.0 {
            return Err(LeibnizError::validation(
                "analysis sample step must be finite and greater than zero",
            ));
        }

        let raw_interval_count = ((end_s - start_s) / step_s).ceil();
        if !raw_interval_count.is_finite() || raw_interval_count < 1.0 {
            return Err(LeibnizError::validation(
                "analysis sample count is not finite and representable",
            ));
        }

        // A mathematically integral duration/step ratio can round just above
        // the integer (for example, 6.3 / 0.1). `ceil` would then add one
        // interval and `sample_time` would emit the endpoint twice. Normalize
        // that single excess interval by inspecting the would-be penultimate
        // sample before applying the resource bound.
        let mut interval_count_f64 = raw_interval_count;
        if raw_interval_count > 1.0 {
            let previous_interval_count = raw_interval_count - 1.0;
            let would_be_penultimate = start_s + previous_interval_count * step_s;
            if would_be_penultimate >= end_s {
                interval_count_f64 = previous_interval_count;
            }
        }
        let max_intervals = budget.max_samples().saturating_sub(1);
        if interval_count_f64 > max_intervals as f64 {
            return Err(LeibnizError::validation(format!(
                "analysis sample count {} exceeds the supported limit of {}",
                interval_count_f64 + 1.0,
                budget.max_samples()
            )));
        }
        let sample_count = (interval_count_f64 as usize)
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("analysis sample-count arithmetic overflow"))?;
        budget.validate_sample_count(sample_count)?;

        let grid = Self {
            start_s,
            end_s,
            step_s,
            sample_count,
        };
        let mut previous = start_s;
        for index in 1..sample_count {
            let current = grid.sample_time(index);
            if current <= previous {
                return Err(LeibnizError::validation(format!(
                    "analysis sample step {step_s} is below floating-point time resolution near epoch {previous}; samples {previous_index} and {index} would not be strictly increasing",
                    previous_index = index - 1
                )));
            }
            previous = current;
        }
        Ok(grid)
    }

    pub const fn start_s(self) -> f64 {
        self.start_s
    }

    pub const fn end_s(self) -> f64 {
        self.end_s
    }

    pub const fn step_s(self) -> f64 {
        self.step_s
    }

    pub const fn sample_count(self) -> usize {
        self.sample_count
    }

    pub fn time_at(self, index: usize) -> Option<f64> {
        (index < self.sample_count).then(|| self.sample_time(index))
    }

    fn sample_time(self, index: usize) -> f64 {
        if index + 1 == self.sample_count {
            self.end_s
        } else {
            self.start_s + index as f64 * self.step_s
        }
    }

    /// Materialize the already-validated grid.
    pub fn materialize(self) -> LeibnizResult<Vec<f64>> {
        let mut times = Vec::new();
        times
            .try_reserve_exact(self.sample_count)
            .map_err(|error| {
                LeibnizError::runtime(format!(
                    "failed to reserve {} validated analysis samples: {error}",
                    self.sample_count
                ))
            })?;
        times.extend((0..self.sample_count).map(|index| self.sample_time(index)));
        Ok(times)
    }
}

/// Validated row, column, and total-cell counts for one coverage grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoverageGridDimensions {
    n_lat: usize,
    n_lon: usize,
    n_cells: usize,
}

impl CoverageGridDimensions {
    pub fn new(n_lat: usize, n_lon: usize) -> LeibnizResult<Self> {
        Self::with_budget(n_lat, n_lon, AnalysisBudget::default())
    }

    pub fn with_budget(n_lat: usize, n_lon: usize, budget: AnalysisBudget) -> LeibnizResult<Self> {
        if n_lat == 0 || n_lon == 0 {
            return Err(LeibnizError::validation(
                "coverage grid dimensions must both be greater than zero",
            ));
        }
        let n_cells = n_lat.checked_mul(n_lon).ok_or_else(|| {
            LeibnizError::validation(format!(
                "coverage cell-count arithmetic overflow for {n_lat} latitude rows and {n_lon} longitude columns"
            ))
        })?;
        budget.validate_cell_count(n_cells)?;
        Ok(Self {
            n_lat,
            n_lon,
            n_cells,
        })
    }

    pub(crate) fn from_spans(
        lat_span_deg: f64,
        lon_span_deg: f64,
        resolution_deg: f64,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        let n_lat = axis_count(lat_span_deg, resolution_deg, "latitude", budget)?;
        let n_lon = axis_count(lon_span_deg, resolution_deg, "longitude", budget)?;
        Self::with_budget(n_lat, n_lon, budget)
    }

    pub const fn n_lat(self) -> usize {
        self.n_lat
    }

    pub const fn n_lon(self) -> usize {
        self.n_lon
    }

    pub const fn n_cells(self) -> usize {
        self.n_cells
    }
}

fn axis_count(
    span_deg: f64,
    resolution_deg: f64,
    label: &str,
    budget: AnalysisBudget,
) -> LeibnizResult<usize> {
    let count = (span_deg / resolution_deg).ceil();
    if !count.is_finite() || count < 1.0 || count > budget.max_cells() as f64 {
        return Err(LeibnizError::validation(format!(
            "coverage {label} dimension {count} is outside the supported range 1..={}",
            budget.max_cells()
        )));
    }
    Ok(count as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analysis_and_comms_share_the_same_sample_ceiling() {
        assert_eq!(
            MAX_ANALYSIS_SAMPLES,
            crate::comms::link::MAX_LINK_BUDGET_SAMPLES
        );
    }

    #[test]
    fn sample_grid_accepts_a_comms_request_above_the_old_ceiling() {
        let grid = SampleGrid::new((0.0, 250_000.0), 1.0).unwrap();

        assert_eq!(grid.sample_count(), 250_001);
    }
}
