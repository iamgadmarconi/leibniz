use std::{collections::HashMap, sync::Arc};

use super::{
    registry::{ProviderCapability, ProviderKey},
    runtime::{ProviderRuntimeSet, build_runtime_set},
};
use crate::{dynamics::sampled::SampledSeries, errors::LeibnizResult};

pub const MAX_PROVIDER_SAMPLE_POINTS: usize = 250_000;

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

#[derive(Debug, Clone)]
pub enum ProviderSpec {
    Vector(SampledVectorProviderSpec),
    Rotation(SampledRotationProviderSpec),
}

impl ProviderSpec {
    pub(crate) fn capability(&self) -> ProviderCapability {
        match self {
            Self::Vector(_) => ProviderCapability::VectorTrajectory,
            Self::Rotation(_) => ProviderCapability::RotationMatrixSeries,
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

    pub fn is_empty(&self) -> bool {
        self.specs.is_empty()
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
        build_runtime_set(self)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        MAX_PROVIDER_SAMPLE_POINTS, ProviderBundleSpec, ProviderKey, SampledVectorProviderSpec,
    };

    #[test]
    fn vector_bundle_validation_uses_descriptor_constraints() {
        let mut bundle = ProviderBundleSpec::default();
        bundle.insert_vector(
            ProviderKey::Sun,
            SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(vec![0.0, 1.0, 2.0]),
                Arc::<[f64]>::from(vec![0.0]),
            ),
        );
        bundle
            .validate()
            .expect("valid vector provider should pass");
    }

    #[test]
    fn sample_limit_constant_is_stable() {
        assert_eq!(MAX_PROVIDER_SAMPLE_POINTS, 250_000);
    }
}
