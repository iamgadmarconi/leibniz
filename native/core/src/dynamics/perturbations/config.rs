pub use crate::atmosphere::{AtmosphereConfig, normalize_atmosphere_name, validate_weather_series};
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::LeibnizResult;

use super::Perturbation;
pub use super::drag::DragParameters as DragConfig;
use super::srp::EclipseModel;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PerturbationKind {
    ZonalHarmonics,
    Egm2008,
    Drag,
    Srp,
}

impl PerturbationKind {
    pub fn as_str(self) -> &'static str {
        super::registry::descriptor(self).id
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
        super::registry::descriptor(self.kind()).required_providers
    }

    pub fn build(self, providers: &ProviderRuntimeSet) -> LeibnizResult<Box<dyn Perturbation>> {
        super::registry::build(self, providers)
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
