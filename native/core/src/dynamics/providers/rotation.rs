use std::sync::Arc;

use crate::dynamics::cache::{CachePolicy, CacheScope};
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::errors::LeibnizResult;

use super::registry::{ProviderCapability, ProviderDescriptor, ProviderKey};
use super::runtime::RuntimeProvider;
use super::spec::{ProviderSpec, SampledRotationProviderSpec};

pub(super) const fn descriptor() -> ProviderDescriptor {
    ProviderDescriptor {
        key: ProviderKey::Rotation,
        id: "rotation",
        capability: ProviderCapability::RotationMatrixSeries,
        component_stride: 9,
        cache_id: "cache.providers.rotation",
        build_runtime,
    }
}

fn build_runtime(_key: ProviderKey, spec: &ProviderSpec) -> LeibnizResult<RuntimeProvider> {
    let ProviderSpec::Rotation(spec) = spec else {
        unreachable!("rotation provider descriptor received non-rotation spec")
    };
    build_rotation_runtime(spec)
}

fn build_rotation_runtime(spec: &SampledRotationProviderSpec) -> LeibnizResult<RuntimeProvider> {
    Ok(RuntimeProvider::Rotation(Arc::new(
        RotationProvider::from_spec(
            spec,
            CachePolicy::exact_time("cache.providers.rotation", CacheScope::Propagation),
        )?,
    )))
}
