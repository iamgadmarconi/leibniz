use std::collections::HashMap;

use crate::dynamics::cache::{CacheRegistry, CacheSnapshot, CacheStats};
use crate::errors::LeibnizResult;

use super::registry::{ProviderKey, supported_provider_descriptors};
use super::spec::ProviderBundleSpec;
use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::rotation::RotationProvider;
use std::sync::Arc;

/// Concrete providers shared across perturbations within a single propagation.
#[derive(Clone)]
pub enum RuntimeProvider {
    Vector(Arc<EphemerisProvider>),
    Rotation(Arc<RotationProvider>),
}

#[derive(Default)]
pub struct ProviderRuntimeSet {
    providers: HashMap<ProviderKey, RuntimeProvider>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ProviderCacheStats {
    pub sun: Option<CacheStats>,
    pub central_body: Option<CacheStats>,
    pub rotation: Option<CacheStats>,
}

impl ProviderRuntimeSet {
    pub fn insert(&mut self, key: ProviderKey, provider: RuntimeProvider) {
        self.providers.insert(key, provider);
    }

    pub fn contains(&self, key: ProviderKey) -> bool {
        self.providers.contains_key(&key)
    }

    pub fn vector(&self, key: ProviderKey) -> Option<Arc<EphemerisProvider>> {
        match self.providers.get(&key) {
            Some(RuntimeProvider::Vector(provider)) => Some(provider.clone()),
            _ => None,
        }
    }

    pub fn rotation(&self) -> Option<Arc<RotationProvider>> {
        match self.providers.get(&ProviderKey::Rotation) {
            Some(RuntimeProvider::Rotation(provider)) => Some(provider.clone()),
            _ => None,
        }
    }

    pub fn cache_stats(&self) -> ProviderCacheStats {
        let registry = self.cache_registry();
        ProviderCacheStats {
            sun: registry
                .snapshot(ProviderKey::Sun.descriptor().cache_id)
                .map(|snapshot| snapshot.stats),
            central_body: registry
                .snapshot(ProviderKey::CentralBody.descriptor().cache_id)
                .map(|snapshot| snapshot.stats),
            rotation: registry
                .snapshot(ProviderKey::Rotation.descriptor().cache_id)
                .map(|snapshot| snapshot.stats),
        }
    }

    pub fn cache_registry(&self) -> CacheRegistry {
        let mut registry = CacheRegistry::default();
        registry.extend(self.providers.values().map(RuntimeProvider::cache_snapshot));
        registry
    }

    pub fn from_bundle(specs: &ProviderBundleSpec) -> LeibnizResult<Self> {
        build_runtime_set(specs)
    }
}

pub fn build_runtime_set(specs: &ProviderBundleSpec) -> LeibnizResult<ProviderRuntimeSet> {
    let mut providers = ProviderRuntimeSet::default();
    for descriptor in supported_provider_descriptors() {
        if let Some(spec) = specs.spec(descriptor.key) {
            descriptor.validate_spec(spec)?;
            providers.insert(
                descriptor.key,
                (descriptor.build_runtime)(descriptor.key, spec)?,
            );
        }
    }
    Ok(providers)
}

impl RuntimeProvider {
    fn cache_snapshot(&self) -> CacheSnapshot {
        match self {
            Self::Vector(provider) => provider.cache_snapshot(),
            Self::Rotation(provider) => provider.cache_snapshot(),
        }
    }
}
