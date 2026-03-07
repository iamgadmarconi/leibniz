use std::sync::Arc;

pub use crate::atmosphere::{AtmosphereConfig, ExponentialAtmosphereConfig, Nrlmsis21Config};

use super::ephemeris::EphemerisProvider;
use super::rotation::RotationProvider;
pub use super::drag::DragParameters as DragConfig;
use super::srp::EclipseModel;

/// Providers shared across perturbations within a single propagation.
pub struct PerturbationProviders {
    pub sun: Option<Arc<EphemerisProvider>>,
    pub central_body: Option<Arc<EphemerisProvider>>,
    pub rotation: Option<Arc<RotationProvider>>,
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
        match value.trim().to_ascii_lowercase().as_str() {
            "zonal_harmonics" => Some(Self::ZonalHarmonics),
            "egm2008" => Some(Self::Egm2008),
            "drag" => Some(Self::Drag),
            "srp" => Some(Self::Srp),
            _ => None,
        }
    }

    pub fn supported_ids() -> Vec<&'static str> {
        vec![
            Self::ZonalHarmonics.as_str(),
            Self::Egm2008.as_str(),
            Self::Drag.as_str(),
            Self::Srp.as_str(),
        ]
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
