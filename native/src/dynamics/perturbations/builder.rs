use std::sync::Arc;

use crate::atmosphere::{AtmosphereConfig, build_atmosphere};
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

use super::Perturbation;
use super::drag::{DragParameters, DragWithAtmosphereModel};
use super::egm_loader::load_egm_coefficients;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008::Egm2008FieldModel;
use super::rotation::RotationProvider;
use super::srp::{EclipseModel, SolarRadiationPressure};

pub(crate) fn build_zonal_harmonics(
    body_mu: f64,
    body_radius: f64,
    j_coeffs: Vec<f64>,
    pole_ra: f64,
    pole_dec: f64,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let field = Box::new(ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
    let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
    Ok(Box::new(GravityModelPerturbation::new(
        field,
        providers.vector(ProviderKey::CentralBody),
        Some(pole_rotation),
        "gravity.zonal",
    )))
}

pub(crate) fn build_egm2008(
    body_mu: f64,
    body_radius: f64,
    coeff_path: String,
    degree: usize,
    order: usize,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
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

pub(crate) fn build_drag(
    drag: DragParameters,
    atmosphere: AtmosphereConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        providers.vector(ProviderKey::CentralBody),
        providers.rotation(),
        build_atmosphere(atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

pub(crate) fn build_srp(
    cr: f64,
    area_m2: f64,
    mass_kg: f64,
    occulting_body_radius_km: f64,
    sun_radius_km: f64,
    eclipse_model: EclipseModel,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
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
    use std::sync::Arc;

    use crate::dynamics::perturbations::PerturbationConfig;
    use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet, RuntimeProvider};

    #[test]
    fn srp_requires_sun_provider() {
        let err = PerturbationConfig::Srp {
            cr: 1.2,
            area_m2: 1.0,
            mass_kg: 1.0,
            occulting_body_radius_km: 6378.0,
            sun_radius_km: 695700.0,
            eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
        }
        .build(&ProviderRuntimeSet::default())
        .err()
        .expect("missing sun provider should fail");
        assert!(err.to_string().contains("requires 'sun' provider"));
    }

    #[test]
    fn egm2008_requires_non_empty_coeff_path() {
        let mut providers = ProviderRuntimeSet::default();
        providers.insert(
            ProviderKey::Rotation,
            RuntimeProvider::Rotation(Arc::new(
                super::super::rotation::RotationProvider::new_constant([
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                ]),
            )),
        );
        let err = PerturbationConfig::Egm2008 {
            body_mu: 398600.0,
            body_radius: 6378.0,
            coeff_path: String::new(),
            degree: 2,
            order: 2,
        }
        .build(&providers)
        .err()
        .expect("empty coeff path should fail");
        assert!(err.to_string().contains("non-empty 'coeff_path'"));
    }

    #[test]
    fn zonal_harmonics_build_without_external_providers() {
        let perturbation = PerturbationConfig::ZonalHarmonics {
            body_mu: 398600.0,
            body_radius: 6378.0,
            j_coeffs: vec![1.08263e-3],
            pole_ra: 0.0,
            pole_dec: 90.0,
        }
        .build(&ProviderRuntimeSet::default())
        .expect("zonal harmonics should build");
        assert_eq!(perturbation.term_id(), "gravity.zonal");
    }

    #[test]
    fn providers_are_looked_up_by_key() {
        let mut providers = ProviderRuntimeSet::default();
        providers.insert(
            ProviderKey::Sun,
            RuntimeProvider::Vector(Arc::new(
                super::super::ephemeris::EphemerisProvider::new(
                    Arc::<[f64]>::from(vec![1.0, 0.0, 0.0]),
                    Arc::<[f64]>::from(vec![0.0]),
                )
                .expect("provider should build"),
            )),
        );
        assert!(providers.vector(ProviderKey::Sun).is_some());
        assert!(providers.vector(ProviderKey::CentralBody).is_none());
    }
}
