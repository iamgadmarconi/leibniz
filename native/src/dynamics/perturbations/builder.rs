use std::sync::Arc;

use crate::atmosphere::build_atmosphere;
use crate::dynamics::providers::ProviderKey;
use crate::errors::{LeibnizError, LeibnizResult};

use super::Perturbation;
use super::config::{PerturbationConfig, PerturbationProviders};
use super::drag::DragWithAtmosphereModel;
use super::egm_loader::load_egm_coefficients;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008::Egm2008FieldModel;
use super::registry;
use super::rotation::RotationProvider;
use super::srp::SolarRadiationPressure;

/// Build a concrete perturbation from a config and shared providers.
pub fn build(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    registry::build(config, providers)
}

pub(crate) fn build_zonal_harmonics(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::ZonalHarmonics {
        body_mu,
        body_radius,
        j_coeffs,
        pole_ra,
        pole_dec,
    } = config
    else {
        unreachable!("zonal harmonics builder received mismatched config")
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

pub(crate) fn build_egm2008(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Egm2008 {
        body_mu,
        body_radius,
        coeff_path,
        degree,
        order,
    } = config
    else {
        unreachable!("egm2008 builder received mismatched config")
    };

    if coeff_path.trim().is_empty() {
        return Err(LeibnizError::ValueError(
            "egm2008 perturbation requires non-empty 'coeff_path'".into(),
        ));
    }
    let coeffs = load_egm_coefficients(&coeff_path, degree, order.min(degree))
        .map_err(LeibnizError::provider_config)?;
    let field =
        Egm2008FieldModel::new(body_mu, body_radius, coeffs).map_err(LeibnizError::provider_config)?;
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
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Drag { drag, atmosphere } = config else {
        unreachable!("drag builder received mismatched config")
    };

    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        providers.vector(ProviderKey::CentralBody),
        providers.rotation(),
        build_atmosphere(atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

pub(crate) fn build_srp(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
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
        unreachable!("srp builder received mismatched config")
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
    use std::sync::Arc;

    use super::super::config::{PerturbationConfig, PerturbationProvider, PerturbationProviders};
    use super::build;
    use crate::dynamics::providers::ProviderKey;

    #[test]
    fn srp_requires_sun_provider() {
        let err = build(
            PerturbationConfig::Srp {
                cr: 1.2,
                area_m2: 1.0,
                mass_kg: 1.0,
                occulting_body_radius_km: 6378.0,
                sun_radius_km: 695700.0,
                eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
            },
            &PerturbationProviders::default(),
        )
        .err()
        .expect("missing sun provider should fail");
        assert!(err.to_string().contains("requires 'sun' provider"));
    }

    #[test]
    fn egm2008_requires_non_empty_coeff_path() {
        let mut providers = PerturbationProviders::default();
        providers.insert(
            ProviderKey::Rotation,
            PerturbationProvider::Rotation(Arc::new(
                super::super::rotation::RotationProvider::new_constant([
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                ]),
            )),
        );
        let err = build(
            PerturbationConfig::Egm2008 {
                body_mu: 398600.0,
                body_radius: 6378.0,
                coeff_path: String::new(),
                degree: 2,
                order: 2,
            },
            &providers,
        )
        .err()
        .expect("empty coeff path should fail");
        assert!(err.to_string().contains("non-empty 'coeff_path'"));
    }

    #[test]
    fn zonal_harmonics_build_without_external_providers() {
        let perturbation = build(
            PerturbationConfig::ZonalHarmonics {
                body_mu: 398600.0,
                body_radius: 6378.0,
                j_coeffs: vec![1.08263e-3],
                pole_ra: 0.0,
                pole_dec: 90.0,
            },
            &PerturbationProviders::default(),
        )
        .expect("zonal harmonics should build");
        assert_eq!(perturbation.term_id(), "gravity.zonal");
    }

    #[test]
    fn providers_are_looked_up_by_key() {
        let mut providers = PerturbationProviders::default();
        providers.insert(
            ProviderKey::Sun,
            PerturbationProvider::Vector(
                Arc::new(
                    super::super::ephemeris::EphemerisProvider::new(
                        Arc::<[f64]>::from(vec![1.0, 0.0, 0.0]),
                        Arc::<[f64]>::from(vec![0.0]),
                    )
                    .expect("provider should build"),
                ),
            ),
        );
        assert!(providers.vector(ProviderKey::Sun).is_some());
        assert!(providers.vector(ProviderKey::CentralBody).is_none());
    }
}
