use std::sync::Arc;

/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
use crate::dynamics::sampled::{
    interpolation_segment, validate_sampled_series_len, validate_strictly_increasing_times,
};
use crate::errors::LeibnizResult;

pub struct EphemerisProvider {
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
}

impl EphemerisProvider {
    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        let n_samples = times.len();
        validate_strictly_increasing_times(&times, "ephemeris provider")?;
        validate_sampled_series_len("positions", positions.len(), n_samples * 3)?;
        Ok(Self {
            positions,
            times,
            n_samples,
        })
    }

    #[inline]
    pub fn position_at(&self, t: f64) -> [f64; 3] {
        let (lo, hi, frac) = interpolation_segment(&self.times, t);

        let b0 = lo * 3;
        let b1 = hi * 3;
        [
            self.positions[b0] + frac * (self.positions[b1] - self.positions[b0]),
            self.positions[b0 + 1] + frac * (self.positions[b1 + 1] - self.positions[b0 + 1]),
            self.positions[b0 + 2] + frac * (self.positions[b1 + 2] - self.positions[b0 + 2]),
        ]
    }
}
