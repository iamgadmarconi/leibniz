use crate::{
    analysis::budget::{AnalysisBudget, CoverageGridDimensions},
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

    /// Derive bounded row, column, and cell counts without allocating.
    pub fn dimensions(&self) -> LeibnizResult<CoverageGridDimensions> {
        self.dimensions_with_budget(AnalysisBudget::default())
    }

    pub fn dimensions_with_budget(
        &self,
        budget: AnalysisBudget,
    ) -> LeibnizResult<CoverageGridDimensions> {
        self.validate_geometry()?;
        CoverageGridDimensions::from_spans(
            self.lat_bounds_deg[1] - self.lat_bounds_deg[0],
            self.lon_bounds_deg[1] - self.lon_bounds_deg[0],
            self.resolution_deg,
            budget,
        )
    }

    /// Validate only the continuous grid geometry.
    ///
    /// Resource cardinality is deliberately checked separately by
    /// [`Self::dimensions_with_budget`] so transport adapters can defer the
    /// ceiling to the explicit budget supplied for the operation.
    pub fn validate_geometry(&self) -> LeibnizResult<()> {
        if !self.resolution_deg.is_finite() || self.resolution_deg <= 0.0 {
            return Err(LeibnizError::validation(
                "resolution_deg must be finite and > 0",
            ));
        }
        for (index, bound) in self.lat_bounds_deg.iter().enumerate() {
            if !bound.is_finite() || *bound < -90.0 || *bound > 90.0 {
                return Err(LeibnizError::validation(format!(
                    "lat_bounds_deg[{index}] must be finite and in [-90, 90]"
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
        Ok(())
    }

    /// Validate grid geometry and cardinality under an explicit budget.
    pub fn validate_with_budget(self, budget: AnalysisBudget) -> LeibnizResult<Validated<Self>> {
        self.validate_geometry()?;
        self.dimensions_with_budget(budget)?;
        Ok(Validated::new(self))
    }
}

impl Validatable for CoverageGridSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.validate_with_budget(AnalysisBudget::default())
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
#[derive(Debug, Clone, PartialEq)]
pub struct CoverageResult {
    pub cells: Vec<CoverageCell>,
    pub n_lat: usize,
    pub n_lon: usize,
    pub summary: CoverageSummary,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_grid_is_global_one_degree() {
        let dimensions = CoverageGridSpec::default().dimensions().unwrap();
        assert_eq!(dimensions.n_lat(), 180);
        assert_eq!(dimensions.n_lon(), 360);
        assert_eq!(dimensions.n_cells(), 64_800);
    }

    #[test]
    fn grid_spec_rejects_invalid_bounds_and_resolution() {
        for spec in [
            CoverageGridSpec::region(-91.0, 1.0, -1.0, 1.0, 1.0),
            CoverageGridSpec::region(-1.0, 91.0, -1.0, 1.0, 1.0),
            CoverageGridSpec::region(1.0, -1.0, -1.0, 1.0, 1.0),
            CoverageGridSpec::region(-1.0, 1.0, 1.0, -1.0, 1.0),
            CoverageGridSpec::region(-1.0, 1.0, -1.0, 1.0, 0.0),
            CoverageGridSpec::region(-1.0, 1.0, -1.0, 1.0, f64::NAN),
        ] {
            assert!(spec.dimensions().is_err());
        }
    }
}
