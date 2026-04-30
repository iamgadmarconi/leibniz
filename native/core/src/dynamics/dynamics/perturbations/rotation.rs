use std::sync::Arc;

use super::PerturbationStepContext;
/// Time-dependent inertial <-> body-fixed rotation provider.
///
/// This provider acts as a **cached leaf node** in the orientation tree.
/// The rotation matrices it stores are equivalent to what
/// `orientation::body_fixed_to_j2000` would return, but pre-sampled and
/// interpolated for propagation performance (millions of evaluations per
/// integration).
///
/// The matrices originate from SPICE `pxform` calls made during setup,
/// which is the same source the orientation module uses. The caching
/// layer here avoids per-step SPICE FFI overhead.
///
/// Matrices are inertial->fixed 3x3 transforms sampled over time and linearly
/// interpolated component-wise.
use crate::dynamics::dynamics::cache::TimeSampleCache;
use crate::{
    dynamics::dynamics::{
        cache::{CachePolicy, CacheScope, CacheSnapshot, CacheStats},
        sampled::{
            interpolate_array, interpolation_segment, validate_sampled_series_len,
            validate_strictly_increasing_times,
        },
    },
    math::numerics::math::{cross3, mul_mat3_vec3, normalize3, orthonormalize_rows, transpose3},
    runtime::errors::LeibnizResult,
};

pub struct RotationProvider {
    kind: RotationProviderKind,
    cache: TimeSampleCache<RotationSnapshot>,
}

enum RotationProviderKind {
    Constant {
        inertial_to_fixed: [[f64; 3]; 3],
        fixed_to_inertial: [[f64; 3]; 3],
    },
    Sampled {
        matrices: Arc<[f64]>,
        times: Arc<[f64]>,
    },
}

#[derive(Clone, Copy)]
pub(crate) struct RotationSnapshot {
    inertial_to_fixed: [[f64; 3]; 3],
    fixed_to_inertial: [[f64; 3]; 3],
}

impl RotationProvider {
    fn interpolate_sampled_rotation(&self, t: f64) -> RotationSnapshot {
        match &self.kind {
            RotationProviderKind::Constant {
                inertial_to_fixed,
                fixed_to_inertial,
            } => RotationSnapshot {
                inertial_to_fixed: *inertial_to_fixed,
                fixed_to_inertial: *fixed_to_inertial,
            },
            RotationProviderKind::Sampled { matrices, times } => {
                let flat = interpolate_array::<9>(matrices, interpolation_segment(times, t));
                let mut inertial_to_fixed = [[0.0; 3]; 3];
                for i in 0..3 {
                    for j in 0..3 {
                        inertial_to_fixed[i][j] = flat[i * 3 + j];
                    }
                }
                let inertial_to_fixed = orthonormalize_rows(inertial_to_fixed);
                RotationSnapshot {
                    inertial_to_fixed,
                    fixed_to_inertial: transpose3(inertial_to_fixed),
                }
            }
        }
    }

    pub fn new_constant(matrix_inertial_to_fixed: [[f64; 3]; 3]) -> Self {
        let fixed_to_inertial = transpose3(matrix_inertial_to_fixed);
        Self {
            kind: RotationProviderKind::Constant {
                inertial_to_fixed: matrix_inertial_to_fixed,
                fixed_to_inertial,
            },
            cache: TimeSampleCache::new(CachePolicy::exact_time(
                "cache.providers.rotation",
                CacheScope::Propagation,
            )),
        }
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
        let n_samples = times.len();
        if n_samples == 0 {
            return Err(crate::runtime::errors::LeibnizError::ValueError(
                "rotation provider requires at least one sample".into(),
            ));
        }
        if n_samples > 1 {
            validate_strictly_increasing_times(&times, "rotation provider")?;
        }
        validate_sampled_series_len("rotation matrices", matrices.len(), n_samples * 9)?;
        Ok(Self {
            kind: RotationProviderKind::Sampled { matrices, times },
            cache: TimeSampleCache::new(cache_policy),
        })
    }

    pub fn from_pole_ra_dec(pole_ra_deg: f64, pole_dec_deg: f64) -> Self {
        let ra = pole_ra_deg.to_radians();
        let dec = pole_dec_deg.to_radians();
        let k = [dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin()];
        let ref_axis = if k[2].abs() > 0.9 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let i = normalize3(cross3(ref_axis, k)).unwrap_or([1.0, 0.0, 0.0]);
        let j = normalize3(cross3(k, i)).unwrap_or([0.0, 1.0, 0.0]);
        let k_hat = normalize3(k).unwrap_or([0.0, 0.0, 1.0]);
        // Rows are fixed-frame basis vectors in inertial coordinates.
        Self::new_constant([i, j, k_hat])
    }

    pub fn inertial_to_fixed(&self, t: f64, v: &[f64; 3]) -> [f64; 3] {
        match &self.kind {
            RotationProviderKind::Constant {
                inertial_to_fixed, ..
            } => mul_mat3_vec3(*inertial_to_fixed, *v),
            RotationProviderKind::Sampled { .. } => {
                let r = self.sampled_rotation(t).inertial_to_fixed;
                mul_mat3_vec3(r, *v)
            }
        }
    }

    pub fn fixed_to_inertial(&self, t: f64, v: &[f64; 3]) -> [f64; 3] {
        match &self.kind {
            RotationProviderKind::Constant {
                fixed_to_inertial, ..
            } => mul_mat3_vec3(*fixed_to_inertial, *v),
            RotationProviderKind::Sampled { .. } => {
                let rt = self.sampled_rotation(t).fixed_to_inertial;
                mul_mat3_vec3(rt, *v)
            }
        }
    }

    fn sampled_rotation(&self, t: f64) -> RotationSnapshot {
        self.cache
            .get_or_update(t, || self.interpolate_sampled_rotation(t))
    }

    pub fn inertial_to_fixed_in_step(
        &self,
        t: f64,
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
    ) -> [f64; 3] {
        match &self.kind {
            RotationProviderKind::Constant {
                inertial_to_fixed, ..
            } => mul_mat3_vec3(*inertial_to_fixed, *v),
            RotationProviderKind::Sampled { .. } => {
                // Step-local memoization already avoids duplicate stage-time sampling,
                // so interpolate directly here instead of going through the provider cache.
                let snapshot = step.rotation_sample(self, || self.interpolate_sampled_rotation(t));
                mul_mat3_vec3(snapshot.inertial_to_fixed, *v)
            }
        }
    }

    pub fn fixed_to_inertial_in_step(
        &self,
        t: f64,
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
    ) -> [f64; 3] {
        match &self.kind {
            RotationProviderKind::Constant {
                fixed_to_inertial, ..
            } => mul_mat3_vec3(*fixed_to_inertial, *v),
            RotationProviderKind::Sampled { .. } => {
                let snapshot = step.rotation_sample(self, || self.interpolate_sampled_rotation(t));
                mul_mat3_vec3(snapshot.fixed_to_inertial, *v)
            }
        }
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

    #[test]
    fn in_step_rotation_sampling_bypasses_provider_cache() {
        let provider = RotationProvider::new_sampled(
            Arc::<[f64]>::from(vec![
                1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, //
                0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
            ]),
            Arc::<[f64]>::from(vec![0.0, 1.0]),
        )
        .expect("provider should build");

        let mut step = PerturbationStepContext::default();
        let vector = [1.0, 2.0, 3.0];
        let first = provider.inertial_to_fixed_in_step(0.5, &vector, &mut step);
        let second = provider.fixed_to_inertial_in_step(0.5, &first, &mut step);

        assert!((second[0] - vector[0]).abs() < 1.0e-12);
        assert!((second[1] - vector[1]).abs() < 1.0e-12);
        assert!((second[2] - vector[2]).abs() < 1.0e-12);
        assert_eq!(provider.cache_stats().hits, 0);
        assert_eq!(provider.cache_stats().misses, 0);
        assert_eq!(provider.cache_stats().evictions, 0);
    }
}
