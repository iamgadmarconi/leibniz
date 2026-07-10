use std::sync::Arc;

use super::PerturbationStepContext;
/// Pre-sampled body states with state-consistent interpolation.
///
/// Stores flat position samples and, when supplied by the authoritative
/// provider, matching velocity samples. Authoritative states use cubic Hermite
/// interpolation so the returned velocity is the derivative of the returned
/// position. Position-only sources derive velocity from a segment only when at
/// least two samples exist. Configured physical
/// components use the fallible `try_*` accessors, which enforce the closed
/// sampled interval and never synthesize single-sample zero velocity. Lookup
/// is O(log n) via binary search plus interpolation shared with `n_body.rs`.
use crate::dynamics::dynamics::cache::TimeSampleCache;
use crate::{
    dynamics::dynamics::{
        cache::{CachePolicy, CacheSnapshot, CacheStats},
        sampled::{
            interpolate_array, interpolate_hermite_array, interpolation_segment,
            validate_sampled_series_len, validate_strictly_increasing_times,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub struct EphemerisProvider {
    positions: Arc<[f64]>,
    velocities: Option<Arc<[f64]>>,
    times: Arc<[f64]>,
    n_samples: usize,
    offset: usize,
    velocity_offset: usize,
    cache: TimeSampleCache<[f64; 3]>,
}

impl EphemerisProvider {
    #[inline]
    fn values_slice(&self) -> &[f64] {
        &self.positions[self.offset..self.offset + self.n_samples * 3]
    }

    #[inline]
    fn velocities_slice(&self) -> Option<&[f64]> {
        self.velocities.as_ref().map(|velocities| {
            &velocities[self.velocity_offset..self.velocity_offset + self.n_samples * 3]
        })
    }

    #[inline]
    fn interpolate_position(&self, t: f64) -> [f64; 3] {
        let segment = interpolation_segment(&self.times, t);
        if let Some(velocities) = self.velocities_slice()
            && self.n_samples > 1
        {
            return interpolate_hermite_array::<3>(
                self.values_slice(),
                velocities,
                &self.times,
                segment,
            )
            .0;
        }
        interpolate_array::<3>(self.values_slice(), segment)
    }

    #[inline]
    fn interpolate_velocity(&self, t: f64) -> [f64; 3] {
        if let Some(velocities) = self.velocities_slice() {
            if self.n_samples == 1 {
                return [velocities[0], velocities[1], velocities[2]];
            }
            return interpolate_hermite_array::<3>(
                self.values_slice(),
                velocities,
                &self.times,
                interpolation_segment(&self.times, t),
            )
            .1;
        }
        if self.n_samples <= 1 {
            return [0.0; 3];
        }

        let segment = interpolation_segment(&self.times, t);
        let dt = self.times[segment.hi] - self.times[segment.lo];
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
        Self::build(positions, None, times, offset, 0, cache_policy)
    }

    /// Build a provider from authoritative position and velocity samples.
    pub fn new_with_state_samples(
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        Self::new_with_state_samples_and_policy(
            positions,
            velocities,
            times,
            CachePolicy::exact_time(
                "cache.providers.vector",
                crate::dynamics::dynamics::cache::CacheScope::Propagation,
            ),
        )
    }

    pub(crate) fn new_with_state_samples_and_policy(
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        times: Arc<[f64]>,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        Self::build(positions, Some(velocities), times, 0, 0, cache_policy)
    }

    pub(crate) fn new_with_state_sample_offsets_and_policy(
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        times: Arc<[f64]>,
        position_offset: usize,
        velocity_offset: usize,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        Self::build(
            positions,
            Some(velocities),
            times,
            position_offset,
            velocity_offset,
            cache_policy,
        )
    }

    fn build(
        positions: Arc<[f64]>,
        velocities: Option<Arc<[f64]>>,
        times: Arc<[f64]>,
        offset: usize,
        velocity_offset: usize,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        let n_samples = times.len();
        if n_samples == 0 {
            return Err(crate::runtime::errors::LeibnizError::ValueError(
                "ephemeris provider requires at least one sample".into(),
            ));
        }
        if times.iter().any(|time| !time.is_finite()) {
            return Err(LeibnizError::validation(
                "ephemeris provider times must be finite",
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
        if let Some(velocities) = &velocities
            && velocity_offset.saturating_add(expected_len) > velocities.len()
        {
            validate_sampled_series_len(
                "velocities",
                velocities.len().saturating_sub(velocity_offset),
                expected_len,
            )?;
        }
        if positions[offset..offset + expected_len]
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(crate::runtime::errors::LeibnizError::ValueError(
                "ephemeris provider positions contain non-finite values".into(),
            ));
        }
        if velocities.as_ref().is_some_and(|velocities| {
            velocities[velocity_offset..velocity_offset + expected_len]
                .iter()
                .any(|value| !value.is_finite())
        }) {
            return Err(crate::runtime::errors::LeibnizError::ValueError(
                "ephemeris provider velocities contain non-finite values".into(),
            ));
        }
        Ok(Self {
            positions,
            velocities,
            times,
            n_samples,
            offset,
            velocity_offset,
            cache: TimeSampleCache::new(cache_policy),
        })
    }

    fn validate_query_time(&self, t: f64) -> LeibnizResult<()> {
        if !t.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "ephemeris query time must be finite, got {t}"
            )));
        }
        let start = self.times[0];
        let end = self.times[self.n_samples - 1];
        if t < start || t > end {
            return Err(LeibnizError::runtime(format!(
                "ephemeris query time {t} is outside closed sampled interval [{start}, {end}]"
            )));
        }
        Ok(())
    }

    fn validate_velocity_support(&self) -> LeibnizResult<()> {
        if self.velocities.is_none() && self.n_samples < 2 {
            return Err(LeibnizError::runtime(
                "ephemeris velocity requires authoritative velocity data or at least two position samples",
            ));
        }
        Ok(())
    }

    fn validate_finite_sample<const N: usize>(
        &self,
        label: &str,
        sample: [f64; N],
    ) -> LeibnizResult<[f64; N]> {
        if let Some((index, value)) = sample
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::runtime(format!(
                "ephemeris {label}[{index}] is non-finite: {value}"
            )));
        }
        Ok(sample)
    }

    /// Fallible, closed-interval position query.
    #[inline]
    pub fn try_position_at(&self, t: f64) -> LeibnizResult<[f64; 3]> {
        self.validate_query_time(t)?;
        self.validate_finite_sample(
            "position",
            self.cache.get_or_update(t, || self.interpolate_position(t)),
        )
    }

    /// Fallible velocity query. Position-only providers require at least two
    /// explicit samples so a single position cannot fabricate zero velocity.
    #[inline]
    pub fn try_velocity_at(&self, t: f64) -> LeibnizResult<[f64; 3]> {
        self.validate_query_time(t)?;
        self.validate_velocity_support()?;
        self.validate_finite_sample("velocity", self.interpolate_velocity(t))
    }

    /// Fallible, finite state query used by perturbation evaluation.
    #[inline]
    pub fn try_state_at(&self, t: f64) -> LeibnizResult<[f64; 6]> {
        let position = self.try_position_at(t)?;
        let velocity = self.try_velocity_at(t)?;
        Ok([
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ])
    }

    pub(crate) fn sample_times(&self) -> &[f64] {
        &self.times
    }

    #[inline]
    pub fn try_state_at_in_step(
        &self,
        t: f64,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<[f64; 6]> {
        self.validate_query_time(t)?;
        self.validate_velocity_support()?;
        let state = step.state_sample(self, || {
            let position = self.interpolate_position(t);
            let velocity = self.interpolate_velocity(t);
            [
                position[0],
                position[1],
                position[2],
                velocity[0],
                velocity[1],
                velocity[2],
            ]
        });
        self.validate_finite_sample("state", state)
    }

    #[inline]
    pub fn try_position_at_in_step(
        &self,
        t: f64,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<[f64; 3]> {
        self.validate_query_time(t)?;
        // Step-local memoization already deduplicates repeated stage-time lookups, so
        // bypass the provider cache here to avoid paying lock and telemetry overhead
        // on what are typically exact-time misses.
        let position = step.vector_sample(self, || self.interpolate_position(t));
        self.validate_finite_sample("position", position)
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
        let first = provider.try_position_at_in_step(0.5, &mut step).unwrap();
        let second = provider.try_position_at_in_step(0.5, &mut step).unwrap();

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

        assert_eq!(provider.try_velocity_at(0.5).unwrap(), [2.0, 3.0, 4.0]);
        assert_eq!(provider.try_velocity_at(3.0).unwrap(), [2.0, 4.0, 6.0]);
    }

    #[test]
    fn state_sampling_combines_position_and_velocity() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 4.0, 6.0, 8.0]),
            Arc::<[f64]>::from(vec![0.0, 2.0]),
        )
        .expect("provider should build");

        assert_eq!(
            provider.try_state_at(1.0).unwrap(),
            [2.0, 3.0, 4.0, 2.0, 3.0, 4.0]
        );
    }

    #[test]
    fn state_sampling_reuses_one_position_velocity_sample_in_step() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 4.0, 6.0, 8.0]),
            Arc::<[f64]>::from(vec![0.0, 2.0]),
        )
        .expect("provider should build");
        let mut step = PerturbationStepContext::default();

        let first = provider.try_state_at_in_step(1.0, &mut step).unwrap();
        let second = provider.try_state_at_in_step(1.0, &mut step).unwrap();

        assert_eq!(first, [2.0, 3.0, 4.0, 2.0, 3.0, 4.0]);
        assert_eq!(second, first);
    }

    #[test]
    fn authoritative_state_samples_define_one_hermite_state_curve() {
        let provider = EphemerisProvider::new_with_state_samples(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 100.0, 200.0, -50.0]),
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 20.0, 40.0, -10.0]),
            Arc::<[f64]>::from(vec![0.0, 10.0]),
        )
        .expect("state provider should build");

        assert_eq!(provider.try_position_at(5.0).unwrap(), [25.0, 50.0, -12.5]);
        assert_eq!(provider.try_velocity_at(5.0).unwrap(), [10.0, 20.0, -5.0]);
        assert_eq!(
            provider.try_state_at(5.0).unwrap(),
            [25.0, 50.0, -12.5, 10.0, 20.0, -5.0]
        );
    }

    #[test]
    fn fallible_queries_reject_out_of_coverage_or_fabricated_velocity() {
        let provider = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 4.0, 6.0, 8.0]),
            Arc::<[f64]>::from(vec![10.0, 12.0]),
        )
        .expect("provider should build");

        assert_eq!(
            provider
                .try_state_at(11.0)
                .expect("interior state query should succeed"),
            [2.0, 3.0, 4.0, 2.0, 3.0, 4.0]
        );
        for invalid_time in [9.999, 12.001, f64::NAN, f64::INFINITY] {
            assert!(provider.try_position_at(invalid_time).is_err());
            assert!(provider.try_state_at(invalid_time).is_err());
        }

        let position_only = EphemerisProvider::new(
            Arc::<[f64]>::from(vec![1.0, 2.0, 3.0]),
            Arc::<[f64]>::from(vec![10.0]),
        )
        .expect("one finite position sample should build");
        assert_eq!(
            position_only.try_position_at(10.0).unwrap(),
            [1.0, 2.0, 3.0]
        );
        assert!(position_only.try_velocity_at(10.0).is_err());
        assert!(position_only.try_state_at(10.0).is_err());

        let authoritative_state = EphemerisProvider::new_with_state_samples(
            Arc::<[f64]>::from(vec![1.0, 2.0, 3.0]),
            Arc::<[f64]>::from(vec![4.0, 5.0, 6.0]),
            Arc::<[f64]>::from(vec![10.0]),
        )
        .expect("one authoritative state sample should build");
        assert_eq!(
            authoritative_state.try_state_at(10.0).unwrap(),
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        );
    }

    #[test]
    fn single_sample_provider_rejects_nonfinite_epoch() {
        EphemerisProvider::new(
            Arc::<[f64]>::from(vec![1.0, 2.0, 3.0]),
            Arc::<[f64]>::from(vec![f64::NAN]),
        )
        .err()
        .expect("non-finite single-sample epoch must fail construction");
    }
}
