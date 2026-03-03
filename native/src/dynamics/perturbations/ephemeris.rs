/// Pre-sampled body positions with linear interpolation.
///
/// Stores a flat `[x, y, z, x, y, z, ...]` array and a matching time grid.
/// Provides O(log n) lookup via binary search + lerp, identical to the
/// scheme used in `n_body.rs`.
pub struct EphemerisProvider {
    positions: Vec<f64>,
    times: Vec<f64>,
    n_samples: usize,
}

impl EphemerisProvider {
    pub fn new(positions: Vec<f64>, times: Vec<f64>) -> Result<Self, String> {
        let n_samples = times.len();
        if n_samples < 2 {
            return Err("ephemeris provider requires at least 2 samples".into());
        }
        if positions.len() != n_samples * 3 {
            return Err(format!(
                "positions length ({}) != n_samples * 3 ({})",
                positions.len(),
                n_samples * 3
            ));
        }
        Ok(Self {
            positions,
            times,
            n_samples,
        })
    }

    #[inline]
    pub fn position_at(&self, t: f64) -> [f64; 3] {
        let n = self.n_samples;
        let idx = self.times.partition_point(|&s| s < t).saturating_sub(1);
        let lo = idx.min(n - 2);
        let hi = lo + 1;

        let dt = self.times[hi] - self.times[lo];
        let frac = if dt > 0.0 {
            ((t - self.times[lo]) / dt).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let b0 = lo * 3;
        let b1 = hi * 3;
        [
            self.positions[b0] + frac * (self.positions[b1] - self.positions[b0]),
            self.positions[b0 + 1] + frac * (self.positions[b1 + 1] - self.positions[b0 + 1]),
            self.positions[b0 + 2] + frac * (self.positions[b1 + 2] - self.positions[b0 + 2]),
        ]
    }
}
