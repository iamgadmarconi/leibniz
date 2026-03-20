use crate::dynamics::providers::ProviderKey;
use crate::dynamics::providers::ProviderRuntimeSet;
use crate::errors::LeibnizResult;

use super::config::{PerturbationConfig, PerturbationKind};
use super::{Perturbation, drag, gravity, gravity_egm2008, srp};

pub(crate) struct PerturbationDescriptor {
    pub kind: PerturbationKind,
    pub id: &'static str,
    pub required_providers: &'static [ProviderKey],
    pub build: fn(PerturbationConfig, &ProviderRuntimeSet) -> LeibnizResult<Box<dyn Perturbation>>,
}

const PERTURBATION_DESCRIPTORS: [PerturbationDescriptor; 4] = [
    gravity::zonal_harmonics_descriptor(),
    gravity_egm2008::descriptor(),
    drag::descriptor(),
    srp::descriptor(),
];

pub(crate) fn descriptors() -> &'static [PerturbationDescriptor] {
    &PERTURBATION_DESCRIPTORS
}

pub(crate) fn descriptor(kind: PerturbationKind) -> &'static PerturbationDescriptor {
    descriptors()
        .iter()
        .find(|descriptor| descriptor.kind == kind)
        .expect("perturbation descriptor must exist for every kind")
}

pub(crate) fn supported_ids() -> Vec<&'static str> {
    descriptors()
        .iter()
        .map(|descriptor| descriptor.id)
        .collect()
}

pub(crate) fn parse_kind(value: &str) -> Option<PerturbationKind> {
    let normalized = value.trim().to_ascii_lowercase();
    descriptors()
        .iter()
        .find(|descriptor| descriptor.id == normalized)
        .map(|descriptor| descriptor.kind)
}

pub(crate) fn required_providers(
    configs: &[super::config::PerturbationConfig],
) -> Vec<ProviderKey> {
    let mut required = Vec::new();
    for config in configs {
        for key in descriptor(config.kind()).required_providers {
            if !required.contains(key) {
                required.push(*key);
            }
        }
    }
    required
}

#[cfg(test)]
mod tests {
    use super::{descriptors, required_providers, supported_ids};
    use crate::dynamics::perturbations::PerturbationConfig;
    use crate::dynamics::perturbations::srp::EclipseModel;
    use crate::dynamics::providers::ProviderKey;
    use crate::units::{AreaM2, BodyRadiusKm, GravParam, MassKg};

    #[test]
    fn required_providers_deduplicates_keys_across_configs() {
        let configs = vec![
            PerturbationConfig::Srp {
                cr: 1.0,
                area_m2: AreaM2::new(1.0),
                mass_kg: MassKg::new(1.0),
                occulting_body_radius_km: BodyRadiusKm::new(6378.0),
                sun_radius_km: BodyRadiusKm::new(695700.0),
                eclipse_model: EclipseModel::Conical,
            },
            PerturbationConfig::Egm2008 {
                body_mu: GravParam::new(398600.0),
                body_radius: BodyRadiusKm::new(6378.0),
                coeff_path: "earth.egm".into(),
                degree: 2,
                order: 2,
            },
            PerturbationConfig::Srp {
                cr: 1.0,
                area_m2: AreaM2::new(2.0),
                mass_kg: MassKg::new(3.0),
                occulting_body_radius_km: BodyRadiusKm::new(6378.0),
                sun_radius_km: BodyRadiusKm::new(695700.0),
                eclipse_model: EclipseModel::Conical,
            },
        ];

        assert_eq!(
            required_providers(&configs),
            vec![ProviderKey::Sun, ProviderKey::Rotation]
        );
    }

    #[test]
    fn supported_ids_are_descriptor_driven() {
        assert_eq!(
            descriptors()
                .iter()
                .map(|descriptor| descriptor.id)
                .collect::<Vec<_>>(),
            supported_ids()
        );
    }
}
