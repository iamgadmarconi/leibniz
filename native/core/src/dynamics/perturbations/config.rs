use std::sync::Arc;

use crate::atmosphere::build_atmosphere;
pub use crate::atmosphere::{AtmosphereConfig, normalize_atmosphere_name, validate_weather_series};
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

pub use super::drag::DragParameters as DragConfig;
use super::drag::DragWithAtmosphereModel;
use super::egm_loader::load_egm_coefficients;
use super::gravity::{GravityModelPerturbation, ZonalFieldModel};
use super::gravity_egm2008::Egm2008FieldModel;
use super::rotation::RotationProvider;
use super::srp::EclipseModel;
use super::srp::SolarRadiationPressure;
use super::Perturbation;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PerturbationKind {
    ZonalHarmonics,
    Egm2008,
    Drag,
    Srp,
}

impl PerturbationKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ZonalHarmonics => "zonal_harmonics",
            Self::Egm2008 => "egm2008",
            Self::Drag => "drag",
            Self::Srp => "srp",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        super::registry::parse_kind(value)
    }

    pub fn supported_ids() -> Vec<&'static str> {
        super::registry::supported_ids()
    }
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
    Drag {
        drag: DragConfig,
        atmosphere: AtmosphereConfig,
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

impl PerturbationConfig {
    pub fn kind(&self) -> PerturbationKind {
        match self {
            Self::ZonalHarmonics { .. } => PerturbationKind::ZonalHarmonics,
            Self::Egm2008 { .. } => PerturbationKind::Egm2008,
            Self::Drag { .. } => PerturbationKind::Drag,
            Self::Srp { .. } => PerturbationKind::Srp,
        }
    }

    pub fn required_providers(&self) -> &'static [ProviderKey] {
        match self {
            Self::ZonalHarmonics { .. } | Self::Drag { .. } => &[],
            Self::Egm2008 { .. } => &[ProviderKey::Rotation],
            Self::Srp { .. } => &[ProviderKey::Sun],
        }
    }

    pub fn build(self, providers: &ProviderRuntimeSet) -> LeibnizResult<Box<dyn Perturbation>> {
        if let Some(missing) = self
            .required_providers()
            .iter()
            .copied()
            .find(|key| !providers.contains(*key))
        {
            return Err(LeibnizError::ValueError(format!(
                "{} perturbation requires '{}' provider",
                self.kind().as_str(),
                missing.as_str()
            )));
        }

        match self {
            Self::ZonalHarmonics {
                body_mu,
                body_radius,
                j_coeffs,
                pole_ra,
                pole_dec,
            } => {
                let field = Box::new(ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
                let pole_rotation =
                    Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
                Ok(Box::new(GravityModelPerturbation::new(
                    field,
                    providers.vector(ProviderKey::CentralBody),
                    Some(pole_rotation),
                    "gravity.zonal",
                )))
            }
            Self::Egm2008 {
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
            Self::Drag { drag, atmosphere } => Ok(Box::new(DragWithAtmosphereModel::new(
                drag,
                providers.vector(ProviderKey::CentralBody),
                providers.rotation(),
                build_atmosphere(atmosphere).map_err(LeibnizError::provider_config)?,
            ))),
            Self::Srp {
                cr,
                area_m2,
                mass_kg,
                occulting_body_radius_km,
                sun_radius_km,
                eclipse_model,
            } => {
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
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::atmosphere::WEATHER_AP_STRIDE;

    use super::{PerturbationKind, normalize_atmosphere_name, validate_weather_series};

    #[test]
    fn supported_ids_cover_all_registry_kinds() {
        let ids = PerturbationKind::supported_ids();
        assert_eq!(ids, vec!["zonal_harmonics", "egm2008", "drag", "srp"]);
    }

    #[test]
    fn normalizes_canonical_nrlmsis_name() {
        assert_eq!(normalize_atmosphere_name("NRLMSIS21"), "nrlmsis21");
    }

    #[test]
    fn weather_series_validation_rejects_stride_mismatch() {
        let err = validate_weather_series(
            &[0.0, 1.0],
            &[1.0, 1.0],
            &[1.0, 1.0],
            &[0.0; WEATHER_AP_STRIDE],
            10,
        )
        .expect_err("ap stride mismatch should fail");
        assert!(err.to_string().contains("ap_series_flat length"));
    }
}
