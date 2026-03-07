use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};

use super::Perturbation;
use super::drag::DragWithAtmosphereModel;
use super::ephemeris::EphemerisProvider;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008;
use super::rotation::RotationProvider;
use super::srp::{EclipseModel, SolarRadiationPressure};

/// Providers shared across perturbations within a single propagation.
pub struct PerturbationProviders {
    pub sun: Option<Arc<EphemerisProvider>>,
    pub central_body: Option<Arc<EphemerisProvider>>,
    pub rotation: Option<Arc<RotationProvider>>,
}

/// Pure-data description of a perturbation, free of any Python/FFI types.
#[derive(Debug, Clone)]
pub enum PerturbationConfig {
    ZonalHarmonics {
        body_mu: f64,
        body_radius: f64,
        j_coeffs: Vec<f64>,
        pole_ra: f64,
        pole_dec: f64,
    },
    Egm2008 {
        body_mu: f64,
        body_radius: f64,
        coeff_path: String,
        degree: usize,
        order: usize,
    },
    DragExponential {
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
        body_radius_km: f64,
        rho0: f64,
        h0: f64,
        scale_height: f64,
        omega: [f64; 3],
    },
    DragNrlmsis21 {
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
        body_radius_km: f64,
        omega: [f64; 3],
        f107: f64,
        f107a: f64,
        ap: f64,
        ap_history: Option<[f64; 7]>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather_sample_times: Option<Vec<f64>>,
        f107_series: Option<Vec<f64>>,
        f107a_series: Option<Vec<f64>>,
        ap_series_flat: Option<Vec<f64>>,
        allow_fallback: bool,
        fallback_rho0: f64,
        fallback_h0: f64,
        fallback_scale_height: f64,
    },
    Srp {
        cr: f64,
        area_m2: f64,
        mass_kg: f64,
        occulting_body_radius_km: f64,
        sun_radius_km: f64,
        eclipse_model: EclipseModel,
    },
}

/// Build a concrete perturbation from a config and shared providers.
pub fn build(
    config: PerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    match config {
        PerturbationConfig::ZonalHarmonics {
            body_mu,
            body_radius,
            j_coeffs,
            pole_ra,
            pole_dec,
        } => {
            let field = Box::new(ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
            let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
            Ok(Box::new(GravityModelPerturbation::new(
                field,
                providers.central_body.clone(),
                Some(pole_rotation),
                "gravity.zonal",
            )))
        }
        PerturbationConfig::Egm2008 {
            body_mu,
            body_radius,
            coeff_path,
            degree,
            order,
        } => {
            if coeff_path.trim().is_empty() {
                return Err(LeibnizError::ValueError(
                    "egm2008 perturbation requires non-empty 'coeff_path'".into(),
                ));
            }
            let field = gravity_egm2008::Egm2008FieldModel::from_file(
                body_mu,
                body_radius,
                &coeff_path,
                degree,
                order,
            )?;
            let rot = providers.rotation.clone().ok_or_else(|| {
                LeibnizError::ValueError(
                    "egm2008 perturbation requires sampled body-fixed rotation matrices".into(),
                )
            })?;
            Ok(Box::new(GravityModelPerturbation::new(
                Box::new(field),
                providers.central_body.clone(),
                Some(rot),
                "gravity.egm2008",
            )))
        }
        PerturbationConfig::DragExponential {
            cd,
            area_m2,
            mass_kg,
            body_radius_km,
            rho0,
            h0,
            scale_height,
            omega,
        } => Ok(Box::new(DragWithAtmosphereModel::new_exponential(
            cd,
            area_m2,
            mass_kg,
            body_radius_km,
            rho0,
            h0,
            scale_height,
            omega,
            providers.central_body.clone(),
            providers.rotation.clone(),
        ))),
        PerturbationConfig::DragNrlmsis21 {
            cd,
            area_m2,
            mass_kg,
            body_radius_km,
            omega,
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            weather_sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
            fallback_rho0,
            fallback_h0,
            fallback_scale_height,
        } => Ok(Box::new(DragWithAtmosphereModel::new_nrlmsis21(
            cd,
            area_m2,
            mass_kg,
            body_radius_km,
            omega,
            providers.central_body.clone(),
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            weather_sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
            fallback_rho0,
            fallback_h0,
            fallback_scale_height,
            providers.rotation.clone(),
        ))),
        PerturbationConfig::Srp {
            cr,
            area_m2,
            mass_kg,
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
        } => {
            let sp = providers.sun.clone().ok_or_else(|| {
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
                providers.central_body.clone(),
            )))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{PerturbationConfig, PerturbationProviders, build};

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
            &PerturbationProviders {
                sun: None,
                central_body: None,
                rotation: None,
            },
        )
        .err()
        .expect("missing sun provider should fail");
        assert!(err.to_string().contains("SRP requires sun ephemeris"));
    }

    #[test]
    fn egm2008_requires_non_empty_coeff_path() {
        let err = build(
            PerturbationConfig::Egm2008 {
                body_mu: 398600.0,
                body_radius: 6378.0,
                coeff_path: String::new(),
                degree: 2,
                order: 2,
            },
            &PerturbationProviders {
                sun: None,
                central_body: None,
                rotation: None,
            },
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
            &PerturbationProviders {
                sun: None,
                central_body: None,
                rotation: None,
            },
        )
        .expect("zonal harmonics should build");
        assert_eq!(perturbation.term_id(), "gravity.zonal");
    }
}
