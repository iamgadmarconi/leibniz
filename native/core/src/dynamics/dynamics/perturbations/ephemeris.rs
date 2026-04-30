use std::sync::Arc;

use super::PerturbationStepContext;
/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
use crate::dynamics::dynamics::cache::TimeSampleCache;
use crate::{
    dynamics::dynamics::{
        cache::{CachePolicy, CacheSnapshot, CacheStats},
        sampled::{
            interpolate_array, interpolation_segment, validate_sampled_series_len,
            validate_strictly_increasing_times,
        },
    },
    runtime::errors::LeibnizResult,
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

    #[inline]
    fn interpolate_velocity(&self, t: f64) -> [f64; 3] {
        if self.n_samples <= 1 {
            return [0.0; 3];
        }

        let segment = interpolation_segment(&self.times, t);
        let dt = self.times[segment.hi] - self.times[segment.lo];
        if dt.abs() <= f64::EPSILON {
            return [0.0; 3];
        }

        let values = self.values_slice();
        let start = segment.lo * 3;
        let end = segment.hi * 3;
        [
            (values[end] - values[start]) / dt,
            (values[end + 1] - values[start + 1]) / dt,
            (values[end + 2] - values[start + 2]) / dt,
        ]
    }

    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        Self::new_with_offset_and_policy(
            positions,
            times,
            0,
            CachePolicy::exact_time(
                "cache.providers.vector",
                crate::dynamics::dynamics::cache::CacheScope::Propagation,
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
                crate::dynamics::dynamics::cache::CacheScope::Propagation,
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
            return Err(crate::runtime::errors::LeibnizError::ValueError(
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

    #[inline]
    pub fn position_at(&self, t: f64) -> [f64; 3] {
        self.cache.get_or_update(t, || self.interpolate_position(t))
    }

    #[inline]
    pub fn velocity_at(&self, t: f64) -> [f64; 3] {
        self.interpolate_velocity(t)
    }

    #[inline]
    pub fn state_at(&self, t: f64) -> [f64; 6] {
        let position = self.position_at(t);
        let velocity = self.velocity_at(t);
        [
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ]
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
    use crate::dynamics::dynamics::perturbations::PerturbationStepContext;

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

    #[test]
    fn velocity_sampling_uses_segment_slope() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 4.0, 6.0, 8.0, 10.0, 18.0, 26.0]),
            Arc::<[f64]>::from(vec![0.0, 2.0, 5.0]),
        )
        .expect("provider should build");

        assert_eq!(provider.velocity_at(0.5), [2.0, 3.0, 4.0]);
        assert_eq!(provider.velocity_at(3.0), [2.0, 4.0, 6.0]);
    }

    #[test]
    fn state_sampling_combines_position_and_velocity() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 4.0, 6.0, 8.0]),
            Arc::<[f64]>::from(vec![0.0, 2.0]),
        )
        .expect("provider should build");

        assert_eq!(provider.state_at(1.0), [2.0, 3.0, 4.0, 2.0, 3.0, 4.0]);
    }
}
