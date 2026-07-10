use super::{
    fallback::FallbackAtmosphere,
    models::{
        AtmosphereConfig, AtmosphereError, AtmosphereModel, DensitySample, DensitySource,
        Nrlmsis21Config,
    },
    registry::AtmosphereDescriptor,
};
use crate::environment::atmosphere::nrlmsis21_ffi::Nrlmsis21Backend;

pub(crate) const fn descriptor() -> AtmosphereDescriptor {
    AtmosphereDescriptor {
        id: "nrlmsis21",
        matches: supports,
        build,
    }
}

fn supports(config: &AtmosphereConfig) -> bool {
    matches!(config, AtmosphereConfig::Nrlmsis21(_))
}

fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, AtmosphereError> {
    let AtmosphereConfig::Nrlmsis21(config) = config else {
        unreachable!("nrlmsis21 descriptor received non-nrlmsis21 config")
    };
    Ok(Box::new(Nrlmsis21Atmosphere::from_config(config)?))
}

struct Nrlmsis21PrimaryAtmosphere {
    backend: Nrlmsis21Backend,
}

impl AtmosphereModel for Nrlmsis21PrimaryAtmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Nrlmsis21
    }

    fn density_sample(
        &self,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        let lat_deg = lat_rad.to_degrees();
        let lon_deg = lon_rad.to_degrees();
        let density = self
            .backend
            .density_kg_m3(t, altitude_km, lat_deg, lon_deg)
            .map_err(|error| AtmosphereError::model_failure(DensitySource::Nrlmsis21, error))?;
        DensitySample::primary(density, DensitySource::Nrlmsis21)
    }
}

pub struct Nrlmsis21Atmosphere {
    inner: FallbackAtmosphere,
}

impl Nrlmsis21Atmosphere {
    pub fn from_config(config: Nrlmsis21Config) -> Result<Self, AtmosphereError> {
        let policy = config.fallback_policy().clone();
        let primary = Self::build_primary(&config)
            .map(|primary| Box::new(primary) as Box<dyn AtmosphereModel>)
            .map_err(|error| AtmosphereError::model_failure(DensitySource::Nrlmsis21, error));
        Ok(Self {
            inner: FallbackAtmosphere::new(DensitySource::Nrlmsis21, primary, policy)?,
        })
    }

    fn build_primary(config: &Nrlmsis21Config) -> Result<Nrlmsis21PrimaryAtmosphere, String> {
        Ok(Nrlmsis21PrimaryAtmosphere {
            backend: Nrlmsis21Backend::new(config)?,
        })
    }
}

impl AtmosphereModel for Nrlmsis21Atmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Nrlmsis21
    }

    fn density_sample(
        &self,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        self.inner.density_sample(t, altitude_km, lat_rad, lon_rad)
    }
}

#[cfg(test)]
mod tests {
    use super::{Nrlmsis21Atmosphere, Nrlmsis21Config};
    use crate::environment::atmosphere::{
        AtmosphereFallbackPolicy, AtmosphereModel, Nrlmsis21Config as CoreNrlmsis21Config,
    };

    fn sample_config() -> Nrlmsis21Config {
        CoreNrlmsis21Config::from_inputs(
            150.0,
            150.0,
            4.0,
            None,
            1.0,
            0.0,
            None,
            None,
            None,
            None,
            AtmosphereFallbackPolicy::Forbidden,
        )
        .expect("sample weather should be valid")
    }

    #[test]
    fn nrlmsis_instances_do_not_share_weather_state() {
        let atmosphere_a = match Nrlmsis21Atmosphere::from_config(sample_config()) {
            Ok(atmosphere) => atmosphere,
            Err(err) if err.to_string().contains("msis21.parm") => return,
            Err(err) => panic!("backend should initialize: {err}"),
        };
        let config_b = CoreNrlmsis21Config::from_inputs(
            220.0,
            215.0,
            20.0,
            None,
            1.0,
            0.0,
            None,
            None,
            None,
            None,
            AtmosphereFallbackPolicy::Forbidden,
        )
        .expect("second sample weather should be valid");
        let atmosphere_b = match Nrlmsis21Atmosphere::from_config(config_b) {
            Ok(atmosphere) => atmosphere,
            Err(err) if err.to_string().contains("msis21.parm") => return,
            Err(err) => panic!("backend should initialize with distinct weather: {err}"),
        };

        let first_a = atmosphere_a
            .density_sample(60.0, 400.0, 0.2, -0.4)
            .expect("first density sample should succeed")
            .density_kg_m3();
        let _ = atmosphere_b.density_sample(60.0, 400.0, 0.2, -0.4);
        let second_a = atmosphere_a
            .density_sample(60.0, 400.0, 0.2, -0.4)
            .expect("second density sample should succeed")
            .density_kg_m3();

        assert!((first_a - second_a).abs() < 1e-12);
    }
}
