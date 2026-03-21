use std::sync::Arc;

use super::PerturbationStepContext;
/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
use crate::dynamics::cache::TimeSampleCache;
use crate::{
    dynamics::{
        cache::{CachePolicy, CacheSnapshot, CacheStats},
        providers::SampledVectorProviderSpec,
        sampled::{
            interpolate_array, interpolation_segment, validate_sampled_series_len,
            validate_strictly_increasing_times,
        },
    },
    errors::LeibnizResult,
};

pub struct EphemerisProvider {
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
    offset: usize,
    cache: TimeSampleCache<[f64; 3]>,
}

impl EphemerisProvider {
    #[inline]
    fn values_slice(&self) -> &[f64] {
        &self.positions[self.offset..self.offset + self.n_samples * 3]
    }

    #[inline]
    fn interpolate_position(&self, t: f64) -> [f64; 3] {
        interpolate_array::<3>(self.values_slice(), interpolation_segment(&self.times, t))
    }

    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        Self::new_with_offset_and_policy(
            positions,
            times,
            0,
            CachePolicy::exact_time(
                "cache.providers.vector",
                crate::dynamics::cache::CacheScope::Propagation,
            ),
        )
    }

    pub fn new_with_offset(
        positions: Arc<[f64]>,
        times: Arc<[f64]>,
        offset: usize,
    ) -> LeibnizResult<Self> {
        Self::new_with_offset_and_policy(
            positions,
            times,
            offset,
            CachePolicy::exact_time(
                "cache.providers.vector",
                crate::dynamics::cache::CacheScope::Propagation,
            ),
        )
    }

    pub fn new_with_offset_and_policy(
        positions: Arc<[f64]>,
        times: Arc<[f64]>,
        offset: usize,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        let n_samples = times.len();
        if n_samples == 0 {
            return Err(crate::errors::LeibnizError::ValueError(
                "ephemeris provider requires at least one sample".into(),
            ));
        }
        if n_samples > 1 {
            validate_strictly_increasing_times(&times, "ephemeris provider")?;
        }
        let expected_len = n_samples * 3;
        if offset.saturating_add(expected_len) > positions.len() {
            validate_sampled_series_len(
                "positions",
                positions.len().saturating_sub(offset),
                expected_len,
            )?;
        }
        Ok(Self {
            positions,
            times,
            n_samples,
            offset,
            cache: TimeSampleCache::new(cache_policy),
        })
    }

    pub fn from_spec(
        spec: &SampledVectorProviderSpec,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        Self::new_with_offset_and_policy(
            spec.positions().clone(),
            spec.times().clone(),
            spec.offset(),
            cache_policy,
        )
    }

    #[inline]
    pub fn position_at(&self, t: f64) -> [f64; 3] {
        self.cache.get_or_update(t, || self.interpolate_position(t))
    }

    #[inline]
    pub fn position_at_in_step(&self, t: f64, step: &mut PerturbationStepContext) -> [f64; 3] {
        // Step-local memoization already deduplicates repeated stage-time lookups, so
        // bypass the provider cache here to avoid paying lock and telemetry overhead
        // on what are typically exact-time misses.
        step.vector_sample(self, || self.interpolate_position(t))
    }

    pub fn cache_stats(&self) -> CacheStats {
        self.cache.stats()
    }

    pub fn cache_snapshot(&self) -> CacheSnapshot {
        self.cache.snapshot()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::EphemerisProvider;
    use crate::dynamics::perturbations::PerturbationStepContext;

    #[test]
    fn in_step_sampling_reuses_step_context_without_provider_cache() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 2.0, 0.0, 0.0]),
            Arc::<[f64]>::from(vec![0.0, 1.0]),
        )
        .expect("provider should build");

        let mut step = PerturbationStepContext::default();
        let first = provider.position_at_in_step(0.5, &mut step);
        let second = provider.position_at_in_step(0.5, &mut step);

        assert_eq!(first, [1.0, 0.0, 0.0]);
        assert_eq!(second, first);
        assert_eq!(provider.cache_stats().hits, 0);
        assert_eq!(provider.cache_stats().misses, 0);
        assert_eq!(provider.cache_stats().evictions, 0);
    }
}
