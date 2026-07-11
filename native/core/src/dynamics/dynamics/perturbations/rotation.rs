//! Time-dependent inertial <-> body-fixed rotation authority.
//!
//! This provider acts as a cached leaf in the orientation tree. SPICE supplies
//! proper inertial-to-fixed state transforms during preparation; the provider
//! validates their orientation and angular-velocity kinematics together,
//! stores a continuous chain of unit quaternions, and evaluates requested
//! epochs with shortest-arc spherical interpolation on SO(3) plus aligned
//! angular-velocity interpolation.
//!
//! Sampled queries are defined only on their closed prepared interval. They
//! never clamp to an endpoint, interpolate matrix components, or repair
//! degenerate matrices by substituting axes.

use std::sync::Arc;

use super::PerturbationStepContext;
use crate::{
    dynamics::dynamics::{
        cache::{CachePolicy, CacheScope, CacheSnapshot, CacheStats, TimeSampleCache},
        sampled::validate_sampled_series_len,
    },
    math::numerics::{
        math::{cross3, is_finite_vec3, mul_mat3_vec3, norm3, scale3, transpose3},
        quaternion::{Quat, quat_from_dcm, quat_slerp, quat_to_dcm},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy)]
struct RotationBracket {
    lo: usize,
    hi: usize,
    fraction: f64,
}

struct SampledRotations {
    quaternions: Arc<[Quat]>,
    angular_velocities_inertial_rad_s: Option<Arc<[f64]>>,
    times: Arc<[f64]>,
}

impl SampledRotations {
    fn new(
        matrices: Arc<[f64]>,
        angular_velocities_inertial_rad_s: Option<Arc<[f64]>>,
        times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        if times.is_empty() {
            return Err(LeibnizError::validation(
                "rotation provider requires at least one sample",
            ));
        }
        if times.iter().any(|time| !time.is_finite()) {
            return Err(LeibnizError::validation(
                "rotation provider times must contain only finite values",
            ));
        }
        if times.windows(2).any(|window| window[1] <= window[0]) {
            return Err(LeibnizError::validation(
                "rotation provider times must be strictly increasing",
            ));
        }
        if times
            .windows(2)
            .any(|window| !(window[1] - window[0]).is_finite())
        {
            return Err(LeibnizError::validation(
                "rotation provider adjacent time intervals must have finite widths",
            ));
        }
        let expected_matrix_values = times.len().checked_mul(9).ok_or_else(|| {
            LeibnizError::validation("rotation provider sample dimensions overflow usize")
        })?;
        validate_sampled_series_len("rotation matrices", matrices.len(), expected_matrix_values)?;
        let expected_angular_velocity_values = times.len().checked_mul(3).ok_or_else(|| {
            LeibnizError::validation("rotation provider angular-velocity dimensions overflow usize")
        })?;
        if let Some(angular_velocities) = &angular_velocities_inertial_rad_s {
            validate_sampled_series_len(
                "rotation angular velocities",
                angular_velocities.len(),
                expected_angular_velocity_values,
            )?;
            if angular_velocities.iter().any(|value| !value.is_finite()) {
                return Err(LeibnizError::validation(
                    "rotation provider angular velocities must contain only finite values",
                ));
            }
        }

        let mut quaternions: Vec<Quat> = Vec::with_capacity(times.len());
        for (sample_index, sample) in matrices.chunks_exact(9).enumerate() {
            let matrix = [
                [sample[0], sample[1], sample[2]],
                [sample[3], sample[4], sample[5]],
                [sample[6], sample[7], sample[8]],
            ];
            let mut quaternion = quat_from_dcm(matrix).map_err(|error| {
                LeibnizError::validation(format!(
                    "rotation provider sample {sample_index} is not a proper SO(3) rotation: {error}"
                ))
            })?;

            // Keep a sign-continuous stored chain. q and -q represent the
            // same rotation, but this choice prevents artificial antipodal
            // jumps at sample knots and complements shortest-arc slerp.
            if let Some(previous) = quaternions.last().copied() {
                let dot = previous[0] * quaternion[0]
                    + previous[1] * quaternion[1]
                    + previous[2] * quaternion[2]
                    + previous[3] * quaternion[3];
                if dot < 0.0 {
                    quaternion = [
                        -quaternion[0],
                        -quaternion[1],
                        -quaternion[2],
                        -quaternion[3],
                    ];
                }
            }
            quaternions.push(quaternion);
        }

        Ok(Self {
            quaternions: Arc::from(quaternions),
            angular_velocities_inertial_rad_s,
            times,
        })
    }

    fn bracket(&self, time: f64) -> LeibnizResult<RotationBracket> {
        if !time.is_finite() {
            return Err(LeibnizError::validation(format!(
                "rotation query time must be finite, got {time}"
            )));
        }
        let first = self.times[0];
        let last_index = self.times.len() - 1;
        let last = self.times[last_index];
        if time < first || time > last {
            return Err(LeibnizError::validation(format!(
                "rotation query time {time} lies outside closed sampled interval [{first}, {last}]"
            )));
        }
        if self.times.len() == 1 || time == last {
            return Ok(RotationBracket {
                lo: last_index,
                hi: last_index,
                fraction: 0.0,
            });
        }

        let hi = self
            .times
            .partition_point(|sample_time| *sample_time <= time);
        let lo = hi - 1;
        if self.times[lo] == time {
            return Ok(RotationBracket {
                lo,
                hi: lo,
                fraction: 0.0,
            });
        }
        let interval = self.times[hi] - self.times[lo];
        let fraction = (time - self.times[lo]) / interval;
        if !fraction.is_finite() || !(0.0..=1.0).contains(&fraction) {
            return Err(LeibnizError::runtime(format!(
                "validated rotation bracket produced invalid interpolation fraction {fraction}"
            )));
        }
        Ok(RotationBracket { lo, hi, fraction })
    }

    fn sample(&self, time: f64) -> LeibnizResult<RotationSnapshot> {
        let bracket = self.bracket(time)?;
        let quaternion = if bracket.lo == bracket.hi {
            self.quaternions[bracket.lo]
        } else {
            quat_slerp(
                self.quaternions[bracket.lo],
                self.quaternions[bracket.hi],
                bracket.fraction,
            )?
        };
        let angular_velocity = match &self.angular_velocities_inertial_rad_s {
            None => None,
            Some(_) if bracket.lo == bracket.hi => Some(self.angular_velocity(bracket.lo)?),
            Some(_) => {
                let lower = self.angular_velocity(bracket.lo)?;
                let upper = self.angular_velocity(bracket.hi)?;
                let interpolated = std::array::from_fn(|component| {
                    lower[component] + bracket.fraction * (upper[component] - lower[component])
                });
                if !is_finite_vec3(interpolated) {
                    return Err(LeibnizError::runtime(
                        "rotation interpolation produced non-finite angular velocity",
                    ));
                }
                Some(interpolated)
            }
        };
        Ok(RotationSnapshot::from_quaternion_and_angular_velocity(
            quaternion,
            angular_velocity,
        ))
    }

    fn angular_velocity(&self, sample_index: usize) -> LeibnizResult<[f64; 3]> {
        let values = self
            .angular_velocities_inertial_rad_s
            .as_ref()
            .ok_or_else(|| {
                LeibnizError::validation(
                    "sampled orientation provider does not supply angular-velocity kinematics",
                )
            })?;
        let offset = sample_index * 3;
        Ok([values[offset], values[offset + 1], values[offset + 2]])
    }
}

pub struct RotationProvider {
    kind: RotationProviderKind,
    cache: TimeSampleCache<RotationSnapshot>,
}

enum RotationProviderKind {
    Constant(RotationSnapshot),
    Sampled(SampledRotations),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct RotationSnapshot {
    inertial_to_fixed: [[f64; 3]; 3],
    fixed_to_inertial: [[f64; 3]; 3],
    angular_velocity_inertial_rad_s: Option<[f64; 3]>,
}

impl RotationSnapshot {
    fn from_quaternion(quaternion: Quat) -> Self {
        Self::from_quaternion_and_angular_velocity(quaternion, Some([0.0; 3]))
    }

    fn from_quaternion_and_angular_velocity(
        quaternion: Quat,
        angular_velocity_inertial_rad_s: Option<[f64; 3]>,
    ) -> Self {
        let inertial_to_fixed = quat_to_dcm(quaternion);
        Self {
            inertial_to_fixed,
            fixed_to_inertial: transpose3(inertial_to_fixed),
            angular_velocity_inertial_rad_s,
        }
    }

    fn require_angular_velocity(self) -> LeibnizResult<[f64; 3]> {
        let angular_velocity = self.angular_velocity_inertial_rad_s.ok_or_else(|| {
            LeibnizError::validation(
                "sampled orientation provider does not supply angular-velocity kinematics",
            )
        })?;
        if !is_finite_vec3(angular_velocity) {
            return Err(LeibnizError::runtime(
                "rotation query produced non-finite angular velocity",
            ));
        }
        Ok(angular_velocity)
    }
}

impl RotationProvider {
    /// Construct a constant proper rotation.
    pub fn new_constant(matrix_inertial_to_fixed: [[f64; 3]; 3]) -> LeibnizResult<Self> {
        let quaternion = quat_from_dcm(matrix_inertial_to_fixed).map_err(|error| {
            LeibnizError::validation(format!(
                "constant rotation provider requires a proper SO(3) matrix: {error}"
            ))
        })?;
        Ok(Self {
            kind: RotationProviderKind::Constant(RotationSnapshot::from_quaternion(quaternion)),
            cache: TimeSampleCache::new(CachePolicy::exact_time(
                "cache.providers.rotation",
                CacheScope::Propagation,
            )),
        })
    }

    /// Construct a constant pole-aligned frame for an axisymmetric field.
    pub(crate) fn from_pole_vector(pole_unit_inertial: [f64; 3]) -> LeibnizResult<Self> {
        if !is_finite_vec3(pole_unit_inertial) {
            return Err(LeibnizError::validation(
                "zonal-gravity pole vector must contain only finite values",
            ));
        }
        let pole_norm = norm3(pole_unit_inertial);
        if !pole_norm.is_finite() || pole_norm <= 1.0e-12 {
            return Err(LeibnizError::validation(
                "zonal-gravity pole vector must be non-zero",
            ));
        }
        let k = scale3(pole_unit_inertial, 1.0 / pole_norm);
        let reference_axis = if k[2].abs() > 0.9 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let i_raw = cross3(reference_axis, k);
        let i_norm = norm3(i_raw);
        if !i_norm.is_finite() || i_norm <= 1.0e-12 {
            return Err(LeibnizError::validation(
                "zonal-gravity pole vector could not define a transverse axis",
            ));
        }
        let i = scale3(i_raw, 1.0 / i_norm);
        let j = cross3(k, i);
        Self::new_constant([i, j, k])
    }

    pub fn new_sampled(matrices: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        Self::new_sampled_with_policy(
            matrices,
            times,
            CachePolicy::exact_time("cache.providers.rotation", CacheScope::Propagation),
        )
    }

    pub fn new_sampled_with_policy(
        matrices: Arc<[f64]>,
        times: Arc<[f64]>,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        Ok(Self {
            kind: RotationProviderKind::Sampled(SampledRotations::new(matrices, None, times)?),
            cache: TimeSampleCache::new(cache_policy),
        })
    }

    /// Construct a sampled orientation and angular-velocity authority.
    ///
    /// Both series must originate from the same frame state transform. This
    /// keeps body-fixed geometry and inertial atmospheric co-rotation on one
    /// time-dependent kinematic source.
    pub fn new_sampled_kinematics(
        matrices: Arc<[f64]>,
        angular_velocities_inertial_rad_s: Arc<[f64]>,
        times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        Self::new_sampled_kinematics_with_policy(
            matrices,
            angular_velocities_inertial_rad_s,
            times,
            CachePolicy::exact_time("cache.providers.rotation", CacheScope::Propagation),
        )
    }

    pub fn new_sampled_kinematics_with_policy(
        matrices: Arc<[f64]>,
        angular_velocities_inertial_rad_s: Arc<[f64]>,
        times: Arc<[f64]>,
        cache_policy: CachePolicy,
    ) -> LeibnizResult<Self> {
        Ok(Self {
            kind: RotationProviderKind::Sampled(SampledRotations::new(
                matrices,
                Some(angular_velocities_inertial_rad_s),
                times,
            )?),
            cache: TimeSampleCache::new(cache_policy),
        })
    }

    fn validate_vector_query(time: f64, vector: &[f64; 3]) -> LeibnizResult<()> {
        if !time.is_finite() {
            return Err(LeibnizError::validation(format!(
                "rotation query time must be finite, got {time}"
            )));
        }
        if !is_finite_vec3(*vector) {
            return Err(LeibnizError::validation(
                "rotation query vector must contain only finite components",
            ));
        }
        Ok(())
    }

    fn sampled_rotation(&self, time: f64) -> LeibnizResult<RotationSnapshot> {
        match &self.kind {
            RotationProviderKind::Constant(snapshot) => Ok(*snapshot),
            RotationProviderKind::Sampled(samples) => {
                self.cache.get_or_try_update(time, || samples.sample(time))
            }
        }
    }

    fn transform(
        &self,
        time: f64,
        vector: &[f64; 3],
        select_matrix: impl FnOnce(RotationSnapshot) -> [[f64; 3]; 3],
    ) -> LeibnizResult<[f64; 3]> {
        Self::validate_vector_query(time, vector)?;
        let transformed = mul_mat3_vec3(select_matrix(self.sampled_rotation(time)?), *vector);
        if !is_finite_vec3(transformed) {
            return Err(LeibnizError::runtime(
                "rotation query produced non-finite vector components",
            ));
        }
        Ok(transformed)
    }

    pub fn inertial_to_fixed(&self, time: f64, vector: &[f64; 3]) -> LeibnizResult<[f64; 3]> {
        self.transform(time, vector, |snapshot| snapshot.inertial_to_fixed)
    }

    pub fn fixed_to_inertial(&self, time: f64, vector: &[f64; 3]) -> LeibnizResult<[f64; 3]> {
        self.transform(time, vector, |snapshot| snapshot.fixed_to_inertial)
    }

    /// Body-frame angular velocity relative to inertial, expressed in the
    /// same inertial axes accepted by the vector transforms.
    pub fn angular_velocity_inertial(&self, time: f64) -> LeibnizResult<[f64; 3]> {
        self.sampled_rotation(time)?.require_angular_velocity()
    }

    fn rotation_in_step(
        &self,
        time: f64,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<RotationSnapshot> {
        match &self.kind {
            RotationProviderKind::Constant(snapshot) => Ok(*snapshot),
            RotationProviderKind::Sampled(samples) => {
                // Step-local memoization avoids duplicate stage-time samples;
                // only successful SO(3) evaluations enter the cache.
                step.rotation_sample(self, || samples.sample(time))
            }
        }
    }

    fn transform_in_step(
        &self,
        time: f64,
        vector: &[f64; 3],
        step: &mut PerturbationStepContext,
        select_matrix: impl FnOnce(RotationSnapshot) -> [[f64; 3]; 3],
    ) -> LeibnizResult<[f64; 3]> {
        Self::validate_vector_query(time, vector)?;
        let transformed = mul_mat3_vec3(select_matrix(self.rotation_in_step(time, step)?), *vector);
        if !is_finite_vec3(transformed) {
            return Err(LeibnizError::runtime(
                "rotation query produced non-finite vector components",
            ));
        }
        Ok(transformed)
    }

    pub fn inertial_to_fixed_in_step(
        &self,
        time: f64,
        vector: &[f64; 3],
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<[f64; 3]> {
        self.transform_in_step(time, vector, step, |snapshot| snapshot.inertial_to_fixed)
    }

    pub fn fixed_to_inertial_in_step(
        &self,
        time: f64,
        vector: &[f64; 3],
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<[f64; 3]> {
        self.transform_in_step(time, vector, step, |snapshot| snapshot.fixed_to_inertial)
    }

    pub fn angular_velocity_inertial_in_step(
        &self,
        time: f64,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<[f64; 3]> {
        if !time.is_finite() {
            return Err(LeibnizError::validation(format!(
                "rotation query time must be finite, got {time}"
            )));
        }
        self.rotation_in_step(time, step)?
            .require_angular_velocity()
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

    use super::RotationProvider;
    use crate::dynamics::dynamics::perturbations::PerturbationStepContext;

    fn rotation_z(angle: f64) -> [f64; 9] {
        let (sin_angle, cos_angle) = angle.sin_cos();
        [
            cos_angle, -sin_angle, 0.0, sin_angle, cos_angle, 0.0, 0.0, 0.0, 1.0,
        ]
    }

    fn two_sample_provider(end_angle: f64) -> RotationProvider {
        let matrices = rotation_z(0.0)
            .into_iter()
            .chain(rotation_z(end_angle))
            .collect::<Vec<_>>();
        RotationProvider::new_sampled(
            Arc::<[f64]>::from(matrices),
            Arc::<[f64]>::from(vec![0.0, 1.0]),
        )
        .expect("rotation provider should build")
    }

    #[test]
    fn in_step_rotation_sampling_bypasses_provider_cache() {
        let provider = two_sample_provider(std::f64::consts::FRAC_PI_2);

        let mut step = PerturbationStepContext::default();
        let vector = [1.0, 2.0, 3.0];
        let first = provider
            .inertial_to_fixed_in_step(0.5, &vector, &mut step)
            .expect("in-range rotation should evaluate");
        let second = provider
            .fixed_to_inertial_in_step(0.5, &first, &mut step)
            .expect("inverse in-range rotation should evaluate");

        assert!((second[0] - vector[0]).abs() < 1.0e-12);
        assert!((second[1] - vector[1]).abs() < 1.0e-12);
        assert!((second[2] - vector[2]).abs() < 1.0e-12);
        assert_eq!(provider.cache_stats().hits, 0);
        assert_eq!(provider.cache_stats().misses, 0);
        assert_eq!(provider.cache_stats().evictions, 0);
    }

    #[test]
    fn sampled_rotation_uses_continuous_so3_interpolation_without_axis_substitution() {
        let provider = two_sample_provider(std::f64::consts::PI);
        let vector = [1.0, 0.0, 0.0];

        let midpoint = provider
            .inertial_to_fixed(0.5, &vector)
            .expect("midpoint rotation should evaluate");
        assert!(midpoint[0].abs() < 1.0e-12);
        assert!((midpoint[1] - 1.0).abs() < 1.0e-12);
        assert!(midpoint[2].abs() < 1.0e-12);

        let recovered = provider
            .fixed_to_inertial(0.5, &midpoint)
            .expect("inverse midpoint rotation should evaluate");
        for component in 0..3 {
            assert!((recovered[component] - vector[component]).abs() < 1.0e-12);
        }

        let before = provider.inertial_to_fixed(0.5 - 1.0e-8, &vector).unwrap();
        let after = provider.inertial_to_fixed(0.5 + 1.0e-8, &vector).unwrap();
        let jump = before
            .iter()
            .zip(after)
            .map(|(lhs, rhs)| (lhs - rhs).powi(2))
            .sum::<f64>()
            .sqrt();
        assert!(jump < 1.0e-6, "SO(3) interpolation must be continuous");
    }

    #[test]
    fn sampled_kinematics_interpolates_orientation_and_angular_velocity_together() {
        let matrices = rotation_z(0.0)
            .into_iter()
            .chain(rotation_z(std::f64::consts::FRAC_PI_2))
            .collect::<Vec<_>>();
        let provider = RotationProvider::new_sampled_kinematics(
            Arc::from(matrices),
            Arc::from(vec![0.0, 0.0, 1.0, 0.0, 0.0, 3.0]),
            Arc::from(vec![0.0, 1.0]),
        )
        .expect("sampled rotation kinematics should build");

        let omega = provider
            .angular_velocity_inertial(0.5)
            .expect("interior angular velocity should evaluate");
        assert_eq!(omega, [0.0, 0.0, 2.0]);

        let rotated = provider
            .inertial_to_fixed(0.5, &[1.0, 0.0, 0.0])
            .expect("interior orientation should evaluate");
        assert!((rotated[0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!((rotated[1] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
    }

    #[test]
    fn orientation_only_samples_fail_closed_for_angular_velocity() {
        let provider = two_sample_provider(std::f64::consts::FRAC_PI_2);

        let direct_error = provider
            .angular_velocity_inertial(0.5)
            .expect_err("orientation-only samples must not invent zero spin");
        assert!(
            direct_error
                .to_string()
                .contains("does not supply angular-velocity")
        );

        let mut step = PerturbationStepContext::default();
        let step_error = provider
            .angular_velocity_inertial_in_step(0.5, &mut step)
            .expect_err("step-local queries must enforce the same kinematics contract");
        assert!(
            step_error
                .to_string()
                .contains("does not supply angular-velocity")
        );
    }

    #[test]
    fn sampled_rotation_rejects_out_of_coverage_queries() {
        let provider = two_sample_provider(std::f64::consts::FRAC_PI_2);
        let vector = [1.0, 0.0, 0.0];

        for time in [-1.0e-9, 1.0 + 1.0e-9, f64::NAN] {
            let error = provider
                .inertial_to_fixed(time, &vector)
                .expect_err("invalid or out-of-range time must fail");
            assert!(error.to_string().contains("outside") || error.to_string().contains("finite"));
        }
        assert!(provider.inertial_to_fixed(0.0, &vector).is_ok());
        assert!(provider.inertial_to_fixed(1.0, &vector).is_ok());
    }

    #[test]
    fn failed_step_rotation_sample_is_not_memoized() {
        let provider = two_sample_provider(std::f64::consts::FRAC_PI_2);
        let vector = [1.0, 0.0, 0.0];
        let mut step = PerturbationStepContext::default();

        let error = provider
            .inertial_to_fixed_in_step(2.0, &vector, &mut step)
            .expect_err("out-of-coverage step sample must fail");
        assert!(
            error
                .to_string()
                .contains("outside closed sampled interval")
        );

        let valid = provider
            .inertial_to_fixed_in_step(0.5, &vector, &mut step)
            .expect("failed step sample must not poison the memoized rotation");
        assert!((valid[0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!((valid[1] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!(valid[2].abs() < 1.0e-12);
    }

    #[test]
    fn sampled_rotation_rejects_incompatible_matrix() {
        let error = RotationProvider::new_sampled(
            Arc::<[f64]>::from(vec![
                2.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, //
                0.0, 0.0, 1.0,
            ]),
            Arc::<[f64]>::from(vec![0.0]),
        )
        .err()
        .expect("a scaling matrix must not be accepted as a rotation");

        assert!(error.to_string().contains("proper SO(3)"));
    }

    #[test]
    fn sampled_rotation_rejects_non_finite_matrix() {
        let error = RotationProvider::new_sampled(
            Arc::<[f64]>::from(vec![f64::NAN, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
            Arc::<[f64]>::from(vec![0.0]),
        )
        .err()
        .expect("a non-finite matrix must not be accepted as a rotation");

        assert!(error.to_string().contains("non-finite"));
    }

    #[test]
    fn sampled_rotation_requires_finite_strictly_increasing_aligned_times() {
        let identity = || rotation_z(0.0).to_vec();
        let two_identities = || {
            rotation_z(0.0)
                .into_iter()
                .chain(rotation_z(0.0))
                .collect::<Vec<_>>()
        };

        for (matrices, times) in [
            (Vec::new(), Vec::new()),
            (identity(), vec![f64::NAN]),
            (two_identities(), vec![0.0, 0.0]),
            (two_identities(), vec![1.0, 0.0]),
            (two_identities(), vec![-f64::MAX, f64::MAX]),
            (identity(), vec![0.0, 1.0]),
        ] {
            assert!(
                RotationProvider::new_sampled(Arc::from(matrices), Arc::from(times)).is_err(),
                "invalid sampled time grid or cardinality must fail construction",
            );
        }
    }

    #[test]
    fn constant_rotation_requires_proper_so3_matrix() {
        for matrix in [
            [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [[f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        ] {
            assert!(RotationProvider::new_constant(matrix).is_err());
        }
    }
}
