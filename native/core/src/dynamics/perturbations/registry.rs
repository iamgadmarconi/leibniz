use std::sync::Arc;

use crate::atmosphere::build_atmosphere;
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

use super::config::PerturbationKind;
use super::drag::DragWithAtmosphereModel;
use super::egm_loader::load_egm_coefficients;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008::Egm2008FieldModel;
use super::rotation::RotationProvider;
use super::srp::SolarRadiationPressure;
use super::{Perturbation, PerturbationConfig};

type PerturbationBuildFn =
    fn(PerturbationConfig, &ProviderRuntimeSet) -> LeibnizResult<Box<dyn Perturbation>>;

pub(crate) struct PerturbationDescriptor {
    pub kind: PerturbationKind,
    pub id: &'static str,
    pub required_providers: &'static [ProviderKey],
    pub build: PerturbationBuildFn,
}

const PERTURBATION_DESCRIPTORS: [PerturbationDescriptor; 4] = [
    PerturbationDescriptor {
        kind: PerturbationKind::ZonalHarmonics,
        id: "zonal_harmonics",
        required_providers: &[],
        build: build_zonal_harmonics,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Egm2008,
        id: "egm2008",
        required_providers: &[ProviderKey::Rotation],
        build: build_egm2008,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Drag,
        id: "drag",
        required_providers: &[],
        build: build_drag,
    },
    PerturbationDescriptor {
        kind: PerturbationKind::Srp,
        id: "srp",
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

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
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
            descriptor.id,
            missing.as_str()
        )));
    }
    (descriptor.build)(config, providers)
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

fn build_zonal_harmonics(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::ZonalHarmonics {
        body_mu,
        body_radius,
        j_coeffs,
        pole_ra,
        pole_dec,
    } = config
    else {
        unreachable!("descriptor build function must match perturbation config kind");
    };
    let field = Box::new(ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
    let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
    Ok(Box::new(GravityModelPerturbation::new(
        field,
        providers.vector(ProviderKey::CentralBody),
        Some(pole_rotation),
        "gravity.zonal",
    )))
}

fn build_egm2008(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Egm2008 {
        body_mu,
        body_radius,
        coeff_path,
        degree,
        order,
    } = config
    else {
        unreachable!("descriptor build function must match perturbation config kind");
    };
    if coeff_path.trim().is_empty() {
        return Err(LeibnizError::ValueError(
            "egm2008 perturbation requires non-empty 'coeff_path'".into(),
        ));
    }
    let coeffs = load_egm_coefficients(&coeff_path, degree, order.min(degree))
        .map_err(LeibnizError::provider_config)?;
    let field = Egm2008FieldModel::new(body_mu, body_radius, coeffs)
        .map_err(LeibnizError::provider_config)?;
    let rot = providers.rotation().ok_or_else(|| {
        LeibnizError::ValueError(
            "egm2008 perturbation requires sampled body-fixed rotation matrices".into(),
        )
    })?;
    Ok(Box::new(GravityModelPerturbation::new(
        Box::new(field),
        providers.vector(ProviderKey::CentralBody),
        Some(rot),
        "gravity.egm2008",
    )))
}

fn build_drag(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Drag { drag, atmosphere } = config else {
        unreachable!("descriptor build function must match perturbation config kind");
    };
    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        providers.vector(ProviderKey::CentralBody),
        providers.rotation(),
        build_atmosphere(atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

fn build_srp(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Srp {
        cr,
        area_m2,
        mass_kg,
        occulting_body_radius_km,
        sun_radius_km,
        eclipse_model,
    } = config
    else {
        unreachable!("descriptor build function must match perturbation config kind");
    };
    let sp = providers.vector(ProviderKey::Sun).ok_or_else(|| {
        LeibnizError::ValueError("SRP requires sun ephemeris (sun_positions_flat)".into())
    })?;
    Ok(Box::new(SolarRadiationPressure::new(
        cr,
        area_m2,
        mass_kg,
        sp,
        eclipse_model,
        sun_radius_km,
        occulting_body_radius_km,
        providers.vector(ProviderKey::CentralBody),
    )))
}

#[cfg(test)]
mod tests {
    use super::{descriptors, required_providers, supported_ids};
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
