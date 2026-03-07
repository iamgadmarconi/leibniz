use crate::errors::{LeibnizError, LeibnizResult};

use super::spec::ProviderSpec;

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
    },
    ProviderDescriptor {
        key: ProviderKey::CentralBody,
        id: "central_body",
        capability: ProviderCapability::VectorTrajectory,
        component_stride: 3,
    },
    ProviderDescriptor {
        key: ProviderKey::Rotation,
        id: "rotation",
        capability: ProviderCapability::RotationMatrixSeries,
        component_stride: 9,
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

pub fn supported_provider_descriptors() -> &'static [ProviderDescriptor] {
    &PROVIDER_DESCRIPTORS
}

impl ProviderDescriptor {
    pub(crate) fn validate_spec(&self, spec: &ProviderSpec) -> LeibnizResult<()> {
        if spec.capability() != self.capability {
            return Err(LeibnizError::validation(format!(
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
