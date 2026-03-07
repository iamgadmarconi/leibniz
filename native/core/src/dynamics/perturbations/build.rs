use std::sync::Arc;

use crate::atmosphere::AtmosphereService;
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

use super::config::PerturbationConfig;
use super::drag::DragWithAtmosphereModel;
use super::egm_service::EgmCoefficientService;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008::Egm2008FieldModel;
use super::rotation::RotationProvider;
use super::srp::SolarRadiationPressure;
use super::{Perturbation, registry};

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let descriptor = registry::descriptor(config.kind());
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

    match config {
        PerturbationConfig::ZonalHarmonics {
            body_mu,
            body_radius,
            j_coeffs,
            pole_ra,
            pole_dec,
        } => build_zonal_harmonics(body_mu, body_radius, j_coeffs, pole_ra, pole_dec, providers),
        PerturbationConfig::Egm2008 {
            body_mu,
            body_radius,
            coeff_path,
            degree,
            order,
        } => build_egm2008(body_mu, body_radius, coeff_path, degree, order, providers),
        PerturbationConfig::Drag { drag, atmosphere } => build_drag(drag, atmosphere, providers),
        PerturbationConfig::Srp {
            cr,
            area_m2,
            mass_kg,
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
        } => build_srp(
            cr,
            area_m2,
            mass_kg,
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
            providers,
        ),
    }
}

pub(crate) fn build_many(
    configs: &[PerturbationConfig],
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Vec<Box<dyn Perturbation>>> {
    configs
        .iter()
        .cloned()
        .map(|config| build(config, providers))
        .collect()
}

fn build_zonal_harmonics(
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

fn build_egm2008(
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
    let coeffs = EgmCoefficientService::load(&coeff_path, degree, order.min(degree))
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
    drag: super::drag::DragParameters,
    atmosphere: crate::atmosphere::AtmosphereConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        providers.vector(ProviderKey::CentralBody),
        providers.rotation(),
        AtmosphereService::build(atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

fn build_srp(
    cr: f64,
    area_m2: f64,
    mass_kg: f64,
    occulting_body_radius_km: f64,
    sun_radius_km: f64,
    eclipse_model: super::srp::EclipseModel,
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
