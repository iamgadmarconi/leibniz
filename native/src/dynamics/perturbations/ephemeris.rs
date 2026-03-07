use std::sync::{Arc, Mutex};

/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
use crate::dynamics::sampled::{
    interpolate_array, interpolation_segment, validate_sampled_series_len, validate_strictly_increasing_times,
};
use crate::errors::LeibnizResult;
use crate::dynamics::providers::SampledVectorProviderSpec;

pub struct EphemerisProvider {
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
    offset: usize,
    cache: Mutex<Option<CachedPosition>>,
}

#[derive(Clone, Copy)]
struct CachedPosition {
    t: f64,
    value: [f64; 3],
}

impl EphemerisProvider {
    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        Self::new_with_offset(positions, times, 0)
    }

    pub fn new_with_offset(
        positions: Arc<[f64]>,
        times: Arc<[f64]>,
        offset: usize,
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
            validate_sampled_series_len("positions", positions.len().saturating_sub(offset), expected_len)?;
        }
        Ok(Self {
            positions,
            times,
            n_samples,
            offset,
            cache: Mutex::new(None),
        })
    }

    pub fn from_spec(spec: &SampledVectorProviderSpec) -> LeibnizResult<Self> {
        Self::new_with_offset(spec.positions().clone(), spec.times().clone(), spec.offset())
    }

    #[inline]
    pub fn position_at(&self, t: f64) -> [f64; 3] {
        if let Ok(cache) = self.cache.lock() {
            if let Some(cached) = *cache {
                if cached.t == t {
                    return cached.value;
                }
            }
        }
        let values = &self.positions[self.offset..self.offset + self.n_samples * 3];
        let value = interpolate_array::<3>(values, interpolation_segment(&self.times, t));
        if let Ok(mut cache) = self.cache.lock() {
            *cache = Some(CachedPosition { t, value });
        }
        value
    }
}
