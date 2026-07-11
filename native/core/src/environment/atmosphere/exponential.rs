use super::{
    models::{
        AtmosphereConfig, AtmosphereError, AtmosphereModel, DensitySample, DensitySource,
        ExponentialAtmosphereConfig,
    },
    registry::AtmosphereDescriptor,
};

pub struct ExponentialAtmosphere {
    config: ExponentialAtmosphereConfig,
}

impl ExponentialAtmosphere {
    pub fn try_new(config: ExponentialAtmosphereConfig) -> Result<Self, AtmosphereError> {
        if !config.rho0.is_finite() || config.rho0 < 0.0 {
            return Err(AtmosphereError::InvalidConfiguration(format!(
                "exponential rho0 must be finite and non-negative (got {})",
                config.rho0
            )));
        }
        if !config.h0.is_finite() {
            return Err(AtmosphereError::InvalidConfiguration(format!(
                "exponential h0 must be finite (got {})",
                config.h0
            )));
        }
        if !config.scale_height.is_finite() || config.scale_height <= 0.0 {
            return Err(AtmosphereError::InvalidConfiguration(format!(
                "exponential scale_height must be finite and positive (got {})",
                config.scale_height
            )));
        }
        Ok(Self { config })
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

fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, AtmosphereError> {
    let AtmosphereConfig::Exponential(config) = config else {
        unreachable!("exponential descriptor received non-exponential config")
    };
    Ok(Box::new(ExponentialAtmosphere::try_new(config)?))
}

impl AtmosphereModel for ExponentialAtmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Exponential
    }

    fn density_sample(
        &self,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        for (field, value) in [
            ("t", t),
            ("altitude_km", altitude_km),
            ("lat_rad", lat_rad),
            ("lon_rad", lon_rad),
        ] {
            if !value.is_finite() {
                return Err(AtmosphereError::InvalidInput { field, value });
            }
        }
        let density =
            self.config.rho0 * (-(altitude_km - self.config.h0) / self.config.scale_height).exp();
        DensitySample::primary(density, DensitySource::Exponential)
    }
}
