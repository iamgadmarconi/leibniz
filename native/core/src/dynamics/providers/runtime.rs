use std::collections::HashMap;
use std::sync::Arc;

use crate::dynamics::cache::CacheStats;
use crate::errors::LeibnizResult;

use super::registry::{ProviderKey, supported_provider_descriptors};
use super::spec::{ProviderBundleSpec, ProviderSpec};
use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::rotation::RotationProvider;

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
        ProviderCacheStats {
            sun: self
                .providers
                .get(&ProviderKey::Sun)
                .and_then(|provider| match provider {
                    RuntimeProvider::Vector(provider) => Some(provider.cache_stats()),
                    RuntimeProvider::Rotation(_) => None,
                }),
            central_body: self
                .providers
                .get(&ProviderKey::CentralBody)
                .and_then(|provider| match provider {
                    RuntimeProvider::Vector(provider) => Some(provider.cache_stats()),
                    RuntimeProvider::Rotation(_) => None,
                }),
            rotation: self.providers.get(&ProviderKey::Rotation).and_then(
                |provider| match provider {
                    RuntimeProvider::Rotation(provider) => Some(provider.cache_stats()),
                    RuntimeProvider::Vector(_) => None,
                },
            ),
        }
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
            providers.insert(descriptor.key, build_runtime(spec)?);
        }
    }
    Ok(providers)
}

fn build_runtime(spec: &ProviderSpec) -> LeibnizResult<RuntimeProvider> {
    match spec {
        ProviderSpec::Vector(spec) => Ok(RuntimeProvider::Vector(Arc::new(
            EphemerisProvider::from_spec(spec)?,
        ))),
        ProviderSpec::Rotation(spec) => Ok(RuntimeProvider::Rotation(Arc::new(
            RotationProvider::from_spec(spec)?,
        ))),
    }
}
