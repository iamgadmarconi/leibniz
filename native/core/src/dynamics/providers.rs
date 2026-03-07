use std::collections::HashMap;
use std::sync::Arc;

use crate::dynamics::cache::CacheStats;
use crate::errors::LeibnizResult;

use super::perturbations::ephemeris::EphemerisProvider;
use super::perturbations::rotation::RotationProvider;
use super::sampled::SampledSeries;

pub const MAX_PROVIDER_SAMPLE_POINTS: usize = 250_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProviderCapability {
    VectorTrajectory,
    RotationMatrixSeries,
}

#[derive(Debug, Clone, Copy)]
pub struct ProviderDescriptor {
    pub key: ProviderKey,
    pub id: &'static str,
    pub capability: ProviderCapability,
    pub component_stride: usize,
    pub build_runtime: fn(&ProviderSpec) -> LeibnizResult<RuntimeProvider>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ProviderKey {
    Sun,
    CentralBody,
    Rotation,
}

const PROVIDER_DESCRIPTORS: [ProviderDescriptor; 3] = [
    ProviderDescriptor {
        key: ProviderKey::Sun,
        id: "sun",
        capability: ProviderCapability::VectorTrajectory,
        component_stride: 3,
        build_runtime: build_vector_runtime,
    },
    ProviderDescriptor {
        key: ProviderKey::CentralBody,
        id: "central_body",
        capability: ProviderCapability::VectorTrajectory,
        component_stride: 3,
        build_runtime: build_vector_runtime,
    },
    ProviderDescriptor {
        key: ProviderKey::Rotation,
        id: "rotation",
        capability: ProviderCapability::RotationMatrixSeries,
        component_stride: 9,
        build_runtime: build_rotation_runtime,
    },
];

impl ProviderKey {
    pub fn as_str(self) -> &'static str {
        self.descriptor().id
    }

    pub fn descriptor(self) -> &'static ProviderDescriptor {
        supported_provider_descriptors()
            .iter()
            .find(|descriptor| descriptor.key == self)
            .expect("provider descriptor must exist for every provider key")
    }

    pub fn supported() -> [Self; 3] {
        [Self::Sun, Self::CentralBody, Self::Rotation]
    }
}

#[derive(Debug, Clone)]
pub struct SampledVectorProviderSpec {
    series: SampledSeries,
}

#[derive(Debug, Clone)]
pub struct SampledRotationProviderSpec {
    series: SampledSeries,
}

impl SampledVectorProviderSpec {
    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self {
            series: SampledSeries::new(positions, times, 3),
        }
    }

    pub fn with_offset(mut self, offset: usize) -> Self {
        self.series = self.series.with_offset(offset);
        self
    }

    pub fn positions(&self) -> &Arc<[f64]> {
        self.series.values()
    }

    pub fn times(&self) -> &Arc<[f64]> {
        self.series.times()
    }

    pub fn offset(&self) -> usize {
        self.series.offset()
    }

    pub fn positions_slice(&self) -> LeibnizResult<&[f64]> {
        self.series.values_slice("vector provider")
    }

    pub fn validate(&self, name: &str) -> LeibnizResult<()> {
        self.series.validate(name, MAX_PROVIDER_SAMPLE_POINTS)
    }
}

impl SampledRotationProviderSpec {
    pub fn new(matrices: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self {
            series: SampledSeries::new(matrices, times, 9),
        }
    }

    pub fn matrices(&self) -> &Arc<[f64]> {
        self.series.values()
    }

    pub fn times(&self) -> &Arc<[f64]> {
        self.series.times()
    }

    pub fn validate(&self, name: &str) -> LeibnizResult<()> {
        self.series.validate(name, MAX_PROVIDER_SAMPLE_POINTS)
    }
}

pub fn supported_provider_descriptors() -> &'static [ProviderDescriptor] {
    &PROVIDER_DESCRIPTORS
}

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
}

#[derive(Debug, Clone)]
pub enum ProviderSpec {
    Vector(SampledVectorProviderSpec),
    Rotation(SampledRotationProviderSpec),
}

impl ProviderSpec {
    fn capability(&self) -> ProviderCapability {
        match self {
            Self::Vector(_) => ProviderCapability::VectorTrajectory,
            Self::Rotation(_) => ProviderCapability::RotationMatrixSeries,
        }
    }
}

impl ProviderDescriptor {
    fn validate_spec(&self, spec: &ProviderSpec) -> LeibnizResult<()> {
        if spec.capability() != self.capability {
            return Err(crate::errors::LeibnizError::validation(format!(
                "provider '{}' expects {:?}, got {:?}",
                self.id,
                self.capability,
                spec.capability()
            )));
        }
        match spec {
            ProviderSpec::Vector(spec) => spec.validate(self.id),
            ProviderSpec::Rotation(spec) => spec.validate(self.id),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ProviderBundleSpec {
    specs: HashMap<ProviderKey, ProviderSpec>,
}

impl ProviderBundleSpec {
    pub fn insert(&mut self, key: ProviderKey, spec: ProviderSpec) {
        self.specs.insert(key, spec);
    }

    pub fn insert_vector(&mut self, key: ProviderKey, spec: SampledVectorProviderSpec) {
        self.insert(key, ProviderSpec::Vector(spec));
    }

    pub fn insert_rotation(&mut self, spec: SampledRotationProviderSpec) {
        self.insert(ProviderKey::Rotation, ProviderSpec::Rotation(spec));
    }

    pub fn spec(&self, key: ProviderKey) -> Option<&ProviderSpec> {
        self.specs.get(&key)
    }

    pub fn vector(&self, key: ProviderKey) -> Option<&SampledVectorProviderSpec> {
        match self.spec(key) {
            Some(ProviderSpec::Vector(spec)) => Some(spec),
            _ => None,
        }
    }

    pub fn rotation(&self) -> Option<&SampledRotationProviderSpec> {
        match self.spec(ProviderKey::Rotation) {
            Some(ProviderSpec::Rotation(spec)) => Some(spec),
            _ => None,
        }
    }

    pub fn contains(&self, key: ProviderKey) -> bool {
        self.specs.contains_key(&key)
    }

    pub fn len(&self) -> usize {
        self.specs.len()
    }

    pub fn vector_count(&self) -> usize {
        self.specs
            .values()
            .filter(|spec| matches!(spec, ProviderSpec::Vector(_)))
            .count()
    }

    pub fn has_rotation(&self) -> bool {
        self.rotation().is_some()
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        for (key, spec) in &self.specs {
            key.descriptor().validate_spec(spec)?;
        }
        Ok(())
    }

    pub fn build_runtime(&self) -> LeibnizResult<ProviderRuntimeSet> {
        let mut providers = ProviderRuntimeSet::default();
        for descriptor in supported_provider_descriptors() {
            if let Some(spec) = self.spec(descriptor.key) {
                descriptor.validate_spec(spec)?;
                providers.insert(descriptor.key, (descriptor.build_runtime)(spec)?);
            }
        }
        Ok(providers)
    }
}

fn build_vector_runtime(spec: &ProviderSpec) -> LeibnizResult<RuntimeProvider> {
    match spec {
        ProviderSpec::Vector(spec) => Ok(RuntimeProvider::Vector(Arc::new(
            EphemerisProvider::from_spec(spec)?,
        ))),
        ProviderSpec::Rotation(_) => {
            unreachable!("descriptor validation should reject capability mismatch")
        }
    }
}

fn build_rotation_runtime(spec: &ProviderSpec) -> LeibnizResult<RuntimeProvider> {
    match spec {
        ProviderSpec::Rotation(spec) => Ok(RuntimeProvider::Rotation(Arc::new(
            RotationProvider::from_spec(spec)?,
        ))),
        ProviderSpec::Vector(_) => {
            unreachable!("descriptor validation should reject capability mismatch")
        }
    }
}
