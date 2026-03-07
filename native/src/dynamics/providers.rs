use std::collections::HashMap;
use std::sync::Arc;

use crate::errors::LeibnizResult;

use super::perturbations::ephemeris::EphemerisProvider;
use super::perturbations::factory::PerturbationProviders;
use super::perturbations::rotation::RotationProvider;
use super::sampled::SampledSeries;

pub const MAX_PROVIDER_SAMPLE_POINTS: usize = 250_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProviderCapability {
    VectorTrajectory,
    RotationMatrixSeries,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProviderDescriptor {
    pub id: &'static str,
    pub capability: ProviderCapability,
    pub component_stride: usize,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum VectorProviderRole {
    Sun,
    CentralBody,
}

impl VectorProviderRole {
    pub fn as_str(self) -> &'static str {
        self.descriptor().id
    }

    pub fn descriptor(self) -> ProviderDescriptor {
        match self {
            Self::Sun => ProviderDescriptor {
                id: "sun",
                capability: ProviderCapability::VectorTrajectory,
                component_stride: 3,
            },
            Self::CentralBody => ProviderDescriptor {
                id: "central_body",
                capability: ProviderCapability::VectorTrajectory,
                component_stride: 3,
            },
        }
    }
}

pub const ROTATION_PROVIDER_DESCRIPTOR: ProviderDescriptor = ProviderDescriptor {
    id: "rotation",
    capability: ProviderCapability::RotationMatrixSeries,
    component_stride: 9,
};

pub fn supported_provider_descriptors() -> [ProviderDescriptor; 3] {
    [
        VectorProviderRole::Sun.descriptor(),
        VectorProviderRole::CentralBody.descriptor(),
        ROTATION_PROVIDER_DESCRIPTOR,
    ]
}

#[derive(Debug, Clone, Default)]
pub struct ProviderBundleSpec {
    pub vectors: HashMap<VectorProviderRole, SampledVectorProviderSpec>,
    pub rotation: Option<SampledRotationProviderSpec>,
}

impl ProviderBundleSpec {
    pub fn insert_vector(&mut self, role: VectorProviderRole, spec: SampledVectorProviderSpec) {
        self.vectors.insert(role, spec);
    }

    pub fn vector(&self, role: VectorProviderRole) -> Option<&SampledVectorProviderSpec> {
        self.vectors.get(&role)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        for (role, spec) in &self.vectors {
            spec.validate(role.as_str())?;
        }
        if let Some(rotation) = &self.rotation {
            rotation.validate("rotation")?;
        }
        Ok(())
    }

    pub fn materialize(&self) -> LeibnizResult<PerturbationProviders> {
        Ok(PerturbationProviders {
            sun: self
                .vector(VectorProviderRole::Sun)
                .map(EphemerisProvider::from_spec)
                .transpose()?
                .map(Arc::new),
            central_body: self
                .vector(VectorProviderRole::CentralBody)
                .map(EphemerisProvider::from_spec)
                .transpose()?
                .map(Arc::new),
            rotation: self
                .rotation
                .as_ref()
                .map(RotationProvider::from_spec)
                .transpose()?
                .map(Arc::new),
        })
    }
}

