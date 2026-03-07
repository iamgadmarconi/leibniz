use std::sync::Arc;

/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
use crate::dynamics::cache::TimeSampleCache;
use crate::dynamics::cache::{CachePolicy, CacheSnapshot, CacheStats};
use crate::dynamics::providers::SampledVectorProviderSpec;
use crate::dynamics::sampled::{
    interpolate_array, interpolation_segment, validate_sampled_series_len,
    validate_strictly_increasing_times,
};
use crate::errors::LeibnizResult;

use super::PerturbationStepContext;

pub struct EphemerisProvider {
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
    offset: usize,
    cache: TimeSampleCache<[f64; 3]>,
}

impl EphemerisProvider {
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
        let values = &self.positions[self.offset..self.offset + self.n_samples * 3];
        self.cache.get_or_update(t, || {
            interpolate_array::<3>(values, interpolation_segment(&self.times, t))
        })
    }

    #[inline]
    pub fn position_at_in_step(&self, t: f64, step: &mut PerturbationStepContext) -> [f64; 3] {
        step.vector_sample(self, || self.position_at(t))
    }

    pub fn cache_stats(&self) -> CacheStats {
        self.cache.stats()
    }

    pub fn cache_snapshot(&self) -> CacheSnapshot {
        self.cache.snapshot()
    }
}
