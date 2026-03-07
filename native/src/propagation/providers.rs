use std::collections::HashMap;
use std::sync::Arc;

use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::factory::PerturbationProviders;
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::errors::{LeibnizError, LeibnizResult};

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
    pub positions: Arc<[f64]>,
    pub times: Arc<[f64]>,
    pub offset: usize,
}

#[derive(Debug, Clone)]
pub struct SampledRotationProviderSpec {
    pub matrices: Arc<[f64]>,
    pub times: Arc<[f64]>,
}

impl SampledVectorProviderSpec {
    pub fn new(positions: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self {
            positions,
            times,
            offset: 0,
        }
    }

    pub fn with_offset(mut self, offset: usize) -> Self {
        self.offset = offset;
        self
    }

    pub fn positions_slice(&self) -> LeibnizResult<&[f64]> {
        let len = self.times.len() * 3;
        let end = self.offset.saturating_add(len);
        self.positions.get(self.offset..end).ok_or_else(|| {
            LeibnizError::provider_config(format!(
                "vector provider positions slice [{}, {}) is out of bounds for backing array length {}",
                self.offset,
                end,
                self.positions.len()
            ))
        })
    }
}

impl SampledRotationProviderSpec {
    pub fn new(matrices: Arc<[f64]>, times: Arc<[f64]>) -> Self {
        Self { matrices, times }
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
            validate_sampled_vector_spec(role.as_str(), spec)?;
        }
        if let Some(rotation) = &self.rotation {
            validate_sampled_rotation_spec("rotation", rotation)?;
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

fn validate_sampled_vector_spec(
    name: &str,
    spec: &SampledVectorProviderSpec,
) -> LeibnizResult<()> {
    validate_provider_times(name, &spec.times)?;
    let stride = supported_provider_descriptors()
        .into_iter()
        .find(|descriptor| descriptor.id == name)
        .map(|descriptor| descriptor.component_stride)
        .unwrap_or(3);
    let expected_len = spec.times.len() * stride;
    let end = spec.offset.saturating_add(expected_len);
    if (spec.offset == 0 && spec.positions.len() != expected_len) || end > spec.positions.len() {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider positions length ({}) with offset {} must cover times length * {} ({})",
            spec.positions.len(),
            spec.offset,
            stride,
            expected_len
        )));
    }
    if spec.positions_slice()?.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider positions must contain only finite values"
        )));
    }
    Ok(())
}

fn validate_sampled_rotation_spec(
    name: &str,
    spec: &SampledRotationProviderSpec,
) -> LeibnizResult<()> {
    validate_provider_times(name, &spec.times)?;
    if spec.matrices.len() != spec.times.len() * ROTATION_PROVIDER_DESCRIPTOR.component_stride {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider matrices length ({}) must equal times length * {} ({})",
            spec.matrices.len(),
            ROTATION_PROVIDER_DESCRIPTOR.component_stride,
            spec.times.len() * ROTATION_PROVIDER_DESCRIPTOR.component_stride
        )));
    }
    if spec.matrices.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider matrices must contain only finite values"
        )));
    }
    Ok(())
}

fn validate_provider_times(name: &str, times: &[f64]) -> LeibnizResult<()> {
    if times.is_empty() {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times must be non-empty"
        )));
    }
    if times.len() > MAX_PROVIDER_SAMPLE_POINTS {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times length ({}) exceeds the supported limit of {}",
            times.len(),
            MAX_PROVIDER_SAMPLE_POINTS
        )));
    }
    if times.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::provider_config(format!(
            "{name} provider times must contain only finite values"
        )));
    }
    for window in times.windows(2) {
        if window[1] <= window[0] {
            return Err(LeibnizError::provider_config(format!(
                "{name} provider times must be strictly increasing"
            )));
        }
    }
    Ok(())
}
