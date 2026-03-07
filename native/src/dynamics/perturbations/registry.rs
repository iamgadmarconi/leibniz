use crate::dynamics::providers::ProviderKey;
use crate::errors::LeibnizError;
use crate::errors::LeibnizResult;

use super::Perturbation;
use super::builder::{build_drag, build_egm2008, build_srp, build_zonal_harmonics};
use super::config::{PerturbationConfig, PerturbationKind, PerturbationProviders};

type BuildFn =
    fn(PerturbationConfig, &PerturbationProviders) -> LeibnizResult<Box<dyn Perturbation>>;

pub(crate) struct PerturbationDescriptor {
    pub kind: PerturbationKind,
    pub required_providers: &'static [ProviderKey],
    pub build: BuildFn,
}

const PERTURBATION_DESCRIPTORS: [PerturbationDescriptor; 4] = [
    PerturbationDescriptor {
        kind: PerturbationKind::ZonalHarmonics,
        required_providers: &[],
        build: build_zonal_harmonics,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Egm2008,
        required_providers: &[ProviderKey::Rotation],
        build: build_egm2008,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Drag,
        required_providers: &[],
        build: build_drag,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Srp,
        required_providers: &[ProviderKey::Sun],
        build: build_srp,
    },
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

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let descriptor = descriptor(config.kind());
    if let Some(missing) = descriptor
        .required_providers
        .iter()
        .copied()
        .find(|key| !providers.contains(*key))
    {
        return Err(LeibnizError::ValueError(format!(
            "{} perturbation requires '{}' provider",
            descriptor.kind.as_str(),
            missing.as_str()
        )));
    }
    (descriptor.build)(config, providers)
}

pub(crate) fn kinds() -> impl Iterator<Item = PerturbationKind> + 'static {
    descriptors().iter().map(|descriptor| descriptor.kind)
}

pub(crate) fn supported_ids() -> Vec<&'static str> {
    kinds().map(PerturbationKind::as_str).collect()
}

pub(crate) fn parse_kind(value: &str) -> Option<PerturbationKind> {
    let normalized = value.trim().to_ascii_lowercase();
    kinds().find(|kind| kind.as_str() == normalized)
}

pub(crate) fn required_providers(configs: &[PerturbationConfig]) -> Vec<ProviderKey> {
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
    use super::required_providers;
    use crate::dynamics::perturbations::PerturbationConfig;
    use crate::dynamics::perturbations::srp::EclipseModel;
    use crate::dynamics::providers::ProviderKey;

    #[test]
    fn required_providers_deduplicates_keys_across_configs() {
        let configs = vec![
            PerturbationConfig::Srp {
                cr: 1.0,
                area_m2: 1.0,
                mass_kg: 1.0,
                occulting_body_radius_km: 6378.0,
                sun_radius_km: 695700.0,
                eclipse_model: EclipseModel::Conical,
            },
            PerturbationConfig::Egm2008 {
                body_mu: 398600.0,
                body_radius: 6378.0,
                coeff_path: "earth.egm".into(),
                degree: 2,
                order: 2,
            },
            PerturbationConfig::Srp {
                cr: 1.0,
                area_m2: 2.0,
                mass_kg: 3.0,
                occulting_body_radius_km: 6378.0,
                sun_radius_km: 695700.0,
                eclipse_model: EclipseModel::Conical,
            },
        ];

        assert_eq!(
            required_providers(&configs),
            vec![ProviderKey::Sun, ProviderKey::Rotation]
        );
    }
}
