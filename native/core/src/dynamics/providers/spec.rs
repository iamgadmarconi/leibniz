use std::sync::Arc;

use crate::{dynamics::sampled::SampledSeries, errors::LeibnizResult};

pub const MAX_PROVIDER_SAMPLE_POINTS: usize = 250_000;

#[derive(Debug, Clone)]
pub struct SampledVectorProviderSpec {
    series: SampledSeries,
}

#[derive(Debug, Clone)]
pub struct SampledRotationProviderSpec {
    series: SampledSeries,
}

impl SampledVectorProviderSpec {
    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self {
            series: SampledSeries::new(positions, times, 3),
        }
    }

    pub fn with_offset(mut self, offset: usize) -> Self {
        self.series = self.series.with_offset(offset);
        self
    }

    pub fn positions(&self) -> &Arc<[f64]> {
        self.series.values()
    }

    pub fn times(&self) -> &Arc<[f64]> {
        self.series.times()
    }

    pub fn offset(&self) -> usize {
        self.series.offset()
    }

    pub fn positions_slice(&self) -> LeibnizResult<&[f64]> {
        self.series.values_slice("vector provider")
    }

    pub fn validate(&self, name: &str) -> LeibnizResult<()> {
        self.series.validate(name, MAX_PROVIDER_SAMPLE_POINTS)
    }
}

impl SampledRotationProviderSpec {
    pub fn new(matrices: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self {
            series: SampledSeries::new(matrices, times, 9),
        }
    }

    pub fn matrices(&self) -> &Arc<[f64]> {
        self.series.values()
    }

    pub fn times(&self) -> &Arc<[f64]> {
        self.series.times()
    }

    pub fn validate(&self, name: &str) -> LeibnizResult<()> {
        self.series.validate(name, MAX_PROVIDER_SAMPLE_POINTS)
    }
}

#[cfg(test)]
mod tests {
    use super::MAX_PROVIDER_SAMPLE_POINTS;

    #[test]
    fn sample_limit_constant_is_stable() {
        assert_eq!(MAX_PROVIDER_SAMPLE_POINTS, 250_000);
    }
}
