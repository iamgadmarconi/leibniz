use super::{
    models::{AtmosphereConfig, AtmosphereModel, ExponentialAtmosphereConfig},
    registry::AtmosphereDescriptor,
};

pub struct ExponentialAtmosphere {
    config: ExponentialAtmosphereConfig,
}

impl ExponentialAtmosphere {
    pub fn new(config: ExponentialAtmosphereConfig) -> Self {
        Self { config }
    }
}

pub(crate) const fn descriptor() -> AtmosphereDescriptor {
    AtmosphereDescriptor {
        id: "exponential",
        matches: supports,
        build,
    }
}

fn supports(config: &AtmosphereConfig) -> bool {
    matches!(config, AtmosphereConfig::Exponential(_))
}

fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
    let AtmosphereConfig::Exponential(config) = config else {
        unreachable!("exponential descriptor received non-exponential config")
    };
    Ok(Box::new(ExponentialAtmosphere::new(config)))
}

impl AtmosphereModel for ExponentialAtmosphere {
    fn density_kg_m3(&self, _t: f64, altitude_km: f64, _lat_rad: f64, _lon_rad: f64) -> f64 {
        if self.config.scale_height <= 0.0 || altitude_km < 0.0 {
            return 0.0;
        }
        self.config.rho0 * (-(altitude_km - self.config.h0) / self.config.scale_height).exp()
    }
}
