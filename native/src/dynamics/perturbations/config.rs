use std::collections::HashMap;
use std::sync::Arc;

pub use crate::atmosphere::{AtmosphereConfig, ExponentialAtmosphereConfig, Nrlmsis21Config};
use crate::dynamics::providers::ProviderKey;
use crate::errors::LeibnizError;

pub use super::drag::DragParameters as DragConfig;
use super::ephemeris::EphemerisProvider;
use super::rotation::RotationProvider;
use super::srp::EclipseModel;

pub const WEATHER_AP_STRIDE: usize = 7;

/// Providers shared across perturbations within a single propagation.
#[derive(Clone)]
pub enum PerturbationProvider {
    Vector(Arc<EphemerisProvider>),
    Rotation(Arc<RotationProvider>),
}

#[derive(Default)]
pub struct PerturbationProviders {
    providers: HashMap<ProviderKey, PerturbationProvider>,
}

impl PerturbationProviders {
    pub fn insert(&mut self, key: ProviderKey, provider: PerturbationProvider) {
        self.providers.insert(key, provider);
    }

    pub fn contains(&self, key: ProviderKey) -> bool {
        self.providers.contains_key(&key)
    }

    pub fn vector(&self, key: ProviderKey) -> Option<Arc<EphemerisProvider>> {
        match self.providers.get(&key) {
            Some(PerturbationProvider::Vector(provider)) => Some(provider.clone()),
            _ => None,
        }
    }

    pub fn rotation(&self) -> Option<Arc<RotationProvider>> {
        match self.providers.get(&ProviderKey::Rotation) {
            Some(PerturbationProvider::Rotation(provider)) => Some(provider.clone()),
            _ => None,
        }
    }
}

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
}

pub fn normalize_atmosphere_name(name: &str) -> String {
    name.trim().to_ascii_lowercase()
}

pub fn validate_weather_series(
    sample_times: &[f64],
    f107: &[f64],
    f107a: &[f64],
    ap_flat: &[f64],
    max_points: usize,
) -> Result<(), LeibnizError> {
    if sample_times.len() > max_points {
        return Err(LeibnizError::validation(format!(
            "weather_sample_times length {} exceeds the supported limit of {}",
            sample_times.len(),
            max_points
        )));
    }
    if f107.len() != sample_times.len() {
        return Err(LeibnizError::validation(format!(
            "f107_series length ({}) must equal weather_sample_times length ({})",
            f107.len(),
            sample_times.len()
        )));
    }
    if f107a.len() != sample_times.len() {
        return Err(LeibnizError::validation(format!(
            "f107a_series length ({}) must equal weather_sample_times length ({})",
            f107a.len(),
            sample_times.len()
        )));
    }
    let expected_ap_len = sample_times.len() * WEATHER_AP_STRIDE;
    if ap_flat.len() != expected_ap_len {
        return Err(LeibnizError::validation(format!(
            "ap_series_flat length ({}) must equal weather_sample_times length * {} ({})",
            ap_flat.len(),
            WEATHER_AP_STRIDE,
            expected_ap_len
        )));
    }
    if sample_times.windows(2).any(|window| window[1] <= window[0]) {
        return Err(LeibnizError::validation(
            "weather_sample_times must be strictly increasing",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{
        PerturbationKind, WEATHER_AP_STRIDE, normalize_atmosphere_name, validate_weather_series,
    };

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
