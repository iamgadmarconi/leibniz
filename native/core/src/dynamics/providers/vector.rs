use std::sync::Arc;

use super::{
    registry::{ProviderCapability, ProviderDescriptor, ProviderKey},
    runtime::RuntimeProvider,
    spec::{ProviderSpec, SampledVectorProviderSpec},
};
use crate::{
    dynamics::{
        cache::{CachePolicy, CacheScope},
        perturbations::ephemeris::EphemerisProvider,
    },
    errors::LeibnizResult,
};

pub(super) const fn sun_descriptor() -> ProviderDescriptor {
    descriptor(ProviderKey::Sun, "sun", "cache.providers.sun")
}

pub(super) const fn central_body_descriptor() -> ProviderDescriptor {
    descriptor(
        ProviderKey::CentralBody,
        "central_body",
        "cache.providers.central_body",
    )
}

const fn descriptor(
    key: ProviderKey,
    id: &'static str,
    cache_id: &'static str,
) -> ProviderDescriptor {
    ProviderDescriptor {
        key,
        id,
        capability: ProviderCapability::VectorTrajectory,
        component_stride: 3,
        cache_id,
        build_runtime,
    }
}

fn build_runtime(key: ProviderKey, spec: &ProviderSpec) -> LeibnizResult<RuntimeProvider> {
    let ProviderSpec::Vector(spec) = spec else {
        unreachable!("vector provider descriptor received non-vector spec")
    };
    build_vector_runtime(key, spec)
}

fn build_vector_runtime(
    key: ProviderKey,
    spec: &SampledVectorProviderSpec,
) -> LeibnizResult<RuntimeProvider> {
    Ok(RuntimeProvider::Vector(Arc::new(
        EphemerisProvider::from_spec(
            spec,
            CachePolicy::exact_time(key.descriptor().cache_id, CacheScope::Propagation),
        )?,
    )))
}
