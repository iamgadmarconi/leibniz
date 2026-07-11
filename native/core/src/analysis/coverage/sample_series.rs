use crate::{
    analysis::budget::AnalysisBudget,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Allocation-free validated cardinality for one coverage sample series.
///
/// Language bindings use this before copying array payloads. The owned
/// [`CoverageSampleSeries`] performs the same check before value validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoverageSampleShape {
    sample_count: usize,
    has_ecliptic_projection: bool,
}

impl CoverageSampleShape {
    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn validate(
        position_count: usize,
        velocity_count: usize,
        time_count: usize,
        frame_basis_count: Option<usize>,
        body_center_count: Option<usize>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        budget.validate_sample_count(position_count)?;
        require_cardinality("velocities_bf", position_count, velocity_count)?;
        require_cardinality("times", position_count, time_count)?;

        let has_ecliptic_projection = match (frame_basis_count, body_center_count) {
            (None, None) => false,
            (Some(basis_count), Some(center_count)) => {
                require_cardinality("frame_basis", position_count, basis_count)?;
                require_cardinality("body_center_ecl", position_count, center_count)?;
                true
            }
            (Some(_), None) => {
                return Err(LeibnizError::validation(
                    "frame_basis and body_center_ecl must be supplied together",
                ));
            }
            (None, Some(_)) => {
                return Err(LeibnizError::validation(
                    "body_center_ecl and frame_basis must be supplied together",
                ));
            }
        };

        Ok(Self {
            sample_count: position_count,
            has_ecliptic_projection,
        })
    }

    pub const fn sample_count(self) -> usize {
        self.sample_count
    }

    pub const fn has_ecliptic_projection(self) -> bool {
        self.has_ecliptic_projection
    }
}

/// Valid-by-construction aligned inputs for sampled coverage analyses.
#[derive(Debug, Clone)]
pub struct CoverageSampleSeries {
    positions_bf: Vec<[f64; 3]>,
    velocities_bf: Vec<[f64; 3]>,
    times: Vec<f64>,
    frame_basis: Option<Vec<[[f64; 3]; 3]>>,
    body_center_ecl: Option<Vec<[f64; 3]>>,
}

impl CoverageSampleSeries {
    /// Validate and own one exactly aligned sample series.
    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn new(
        positions_bf: Vec<[f64; 3]>,
        velocities_bf: Vec<[f64; 3]>,
        times: Vec<f64>,
        frame_basis: Option<Vec<[[f64; 3]; 3]>>,
        body_center_ecl: Option<Vec<[f64; 3]>>,
    ) -> LeibnizResult<Self> {
        Self::new_with_budget(
            positions_bf,
            velocities_bf,
            times,
            frame_basis,
            body_center_ecl,
            AnalysisBudget::default(),
        )
    }

    /// Validate and own one exactly aligned sample series under an explicit
    /// checked resource budget.
    pub fn new_with_budget(
        positions_bf: Vec<[f64; 3]>,
        velocities_bf: Vec<[f64; 3]>,
        times: Vec<f64>,
        frame_basis: Option<Vec<[[f64; 3]; 3]>>,
        body_center_ecl: Option<Vec<[f64; 3]>>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        CoverageSampleShape::validate(
            positions_bf.len(),
            velocities_bf.len(),
            times.len(),
            frame_basis.as_ref().map(Vec::len),
            body_center_ecl.as_ref().map(Vec::len),
            budget,
        )?;

        require_finite_vec3_series("positions_bf", &positions_bf)?;
        require_finite_vec3_series("velocities_bf", &velocities_bf)?;
        require_strictly_increasing_times(&times)?;

        if let Some(bases) = &frame_basis {
            for (sample_index, basis) in bases.iter().enumerate() {
                for (row_index, row) in basis.iter().enumerate() {
                    if row.iter().any(|component| !component.is_finite()) {
                        return Err(LeibnizError::validation(format!(
                            "frame_basis[{sample_index}][{row_index}] must contain only finite values"
                        )));
                    }
                }
            }
        }
        if let Some(centers) = &body_center_ecl {
            require_finite_vec3_series("body_center_ecl", centers)?;
        }

        Ok(Self {
            positions_bf,
            velocities_bf,
            times,
            frame_basis,
            body_center_ecl,
        })
    }

    /// Validate an aligned series without optional projection inputs.
    pub fn without_projection(
        positions_bf: Vec<[f64; 3]>,
        velocities_bf: Vec<[f64; 3]>,
        times: Vec<f64>,
    ) -> LeibnizResult<Self> {
        Self::without_projection_with_budget(
            positions_bf,
            velocities_bf,
            times,
            AnalysisBudget::default(),
        )
    }

    /// Validate an aligned series without optional projection inputs under an
    /// explicit checked resource budget.
    pub fn without_projection_with_budget(
        positions_bf: Vec<[f64; 3]>,
        velocities_bf: Vec<[f64; 3]>,
        times: Vec<f64>,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        Self::new_with_budget(positions_bf, velocities_bf, times, None, None, budget)
    }

    pub fn len(&self) -> usize {
        self.times.len()
    }

    pub fn positions_bf(&self) -> &[[f64; 3]] {
        &self.positions_bf
    }

    pub fn velocities_bf(&self) -> &[[f64; 3]] {
        &self.velocities_bf
    }

    pub fn times(&self) -> &[f64] {
        &self.times
    }

    pub fn frame_basis(&self) -> Option<&[[[f64; 3]; 3]]> {
        self.frame_basis.as_deref()
    }

    pub fn body_center_ecl(&self) -> Option<&[[f64; 3]]> {
        self.body_center_ecl.as_deref()
    }

    pub(crate) fn ecliptic_projection_at(&self, index: usize) -> Option<([[f64; 3]; 3], [f64; 3])> {
        self.frame_basis
            .as_deref()?
            .get(index)
            .copied()
            .zip(self.body_center_ecl.as_deref()?.get(index).copied())
    }
}

fn require_cardinality(label: &str, expected: usize, actual: usize) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::dimension_mismatch(label, expected, actual));
    }
    Ok(())
}

fn require_finite_vec3_series(label: &str, values: &[[f64; 3]]) -> LeibnizResult<()> {
    if let Some((index, value)) = values
        .iter()
        .enumerate()
        .find(|(_, value)| value.iter().any(|component| !component.is_finite()))
    {
        return Err(LeibnizError::validation(format!(
            "{label}[{index}] must contain only finite values, got {value:?}"
        )));
    }
    Ok(())
}

fn require_strictly_increasing_times(times: &[f64]) -> LeibnizResult<()> {
    if let Some((index, time)) = times
        .iter()
        .copied()
        .enumerate()
        .find(|(_, time)| !time.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "times[{index}] must be finite, got {time}"
        )));
    }
    if let Some((index, pair)) = times
        .windows(2)
        .enumerate()
        .find(|(_, pair)| pair[1] <= pair[0])
    {
        return Err(LeibnizError::validation(format!(
            "coverage sample times must be strictly increasing; indices {index} and {} contain {} then {}",
            index + 1,
            pair[0],
            pair[1],
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::budget::MAX_ANALYSIS_SAMPLES;

    fn positions(count: usize) -> Vec<[f64; 3]> {
        (0..count)
            .map(|index| [7_000.0 + index as f64, 0.0, 0.0])
            .collect()
    }

    fn velocities(count: usize) -> Vec<[f64; 3]> {
        vec![[0.0, 7.5, 0.0]; count]
    }

    fn times(count: usize) -> Vec<f64> {
        (0..count).map(|index| index as f64).collect()
    }

    #[test]
    fn coverage_sample_shape_accepts_exact_limit_without_allocation() {
        let shape = CoverageSampleShape::validate(
            MAX_ANALYSIS_SAMPLES,
            MAX_ANALYSIS_SAMPLES,
            MAX_ANALYSIS_SAMPLES,
            None,
            None,
            AnalysisBudget::default(),
        )
        .unwrap();
        assert_eq!(shape.sample_count(), MAX_ANALYSIS_SAMPLES);
    }

    #[test]
    fn coverage_sample_shape_accepts_a_budget_raised_above_the_default() {
        let defaults = AnalysisBudget::default();
        let raised_limit = MAX_ANALYSIS_SAMPLES + 1;
        let raised = AnalysisBudget::new(
            raised_limit,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();

        let shape = CoverageSampleShape::validate(
            raised_limit,
            raised_limit,
            raised_limit,
            None,
            None,
            raised,
        )
        .expect("an explicit raised sample budget must replace the default ceiling");

        assert_eq!(shape.sample_count(), raised_limit);
    }

    #[test]
    fn coverage_sample_series_applies_an_explicit_lower_budget() {
        let defaults = AnalysisBudget::default();
        let lower = AnalysisBudget::new(
            1,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();

        let error = CoverageSampleSeries::without_projection_with_budget(
            positions(2),
            velocities(2),
            times(2),
            lower,
        )
        .expect_err("two samples must exceed an explicit one-sample budget");

        assert!(error.to_string().contains("supported limit of 1"));
    }

    #[test]
    fn coverage_sample_series_rejects_every_required_cardinality_mismatch() {
        for (position_count, velocity_count, time_count, label) in
            [(2, 1, 2, "velocities_bf"), (2, 2, 1, "times")]
        {
            let error = CoverageSampleSeries::without_projection(
                positions(position_count),
                velocities(velocity_count),
                times(time_count),
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains(label), "unexpected error: {error}");
        }
    }

    #[test]
    fn coverage_sample_series_rejects_nonfinite_and_nonmonotonic_values() {
        let mut bad_positions = positions(2);
        bad_positions[1][0] = f64::NAN;
        assert!(
            CoverageSampleSeries::without_projection(bad_positions, velocities(2), times(2),)
                .unwrap_err()
                .to_string()
                .contains("positions_bf[1]")
        );

        for bad_times in [vec![0.0, f64::INFINITY], vec![0.0, 0.0], vec![1.0, 0.0]] {
            assert!(
                CoverageSampleSeries::without_projection(positions(2), velocities(2), bad_times,)
                    .is_err()
            );
        }
    }

    #[test]
    fn optional_projection_inputs_are_all_or_none_and_exactly_aligned() {
        let bases = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]; 2];
        let centers = vec![[0.0; 3]; 2];
        assert!(
            CoverageSampleSeries::new(
                positions(2),
                velocities(2),
                times(2),
                Some(bases.clone()),
                Some(centers),
            )
            .is_ok()
        );
        assert!(
            CoverageSampleSeries::new(
                positions(2),
                velocities(2),
                times(2),
                Some(bases.clone()),
                None,
            )
            .unwrap_err()
            .to_string()
            .contains("supplied together")
        );
        assert!(
            CoverageSampleSeries::new(
                positions(2),
                velocities(2),
                times(2),
                Some(bases[..1].to_vec()),
                Some(vec![[0.0; 3]; 2]),
            )
            .unwrap_err()
            .to_string()
            .contains("frame_basis")
        );
    }
}
