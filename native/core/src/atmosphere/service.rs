use crate::atmosphere::nrlmsis21_ffi::Nrlmsis21Backend;

use super::models::{AtmosphereConfig, AtmosphereModel, ExponentialAtmosphere, Nrlmsis21Config};

pub struct AtmosphereService;

impl AtmosphereService {
    pub fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
        match config {
            AtmosphereConfig::Exponential(config) => {
                Ok(Box::new(ExponentialAtmosphere::new(config)))
            }
            AtmosphereConfig::Nrlmsis21(config) => Self::build_nrlmsis21(config),
        }
    }

    fn build_nrlmsis21(config: Nrlmsis21Config) -> Result<Box<dyn AtmosphereModel>, String> {
        Ok(Box::new(Nrlmsis21Atmosphere::from_config(config)?))
    }
}

pub fn build_atmosphere(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
    AtmosphereService::build(config)
}

struct Nrlmsis21PrimaryAtmosphere {
    backend: Nrlmsis21Backend,
}

impl AtmosphereModel for Nrlmsis21PrimaryAtmosphere {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64 {
        let lat_deg = lat_rad.to_degrees();
        let lon_deg = lon_rad.to_degrees();
        self.backend
            .density_kg_m3(t, altitude_km, lat_deg, lon_deg)
            .ok()
            .filter(|value| value.is_finite() && *value >= 0.0)
            .unwrap_or(0.0)
    }
}

pub struct Nrlmsis21Atmosphere {
    primary: Option<Nrlmsis21PrimaryAtmosphere>,
    allow_fallback: bool,
    fallback: ExponentialAtmosphere,
}

impl Nrlmsis21Atmosphere {
    pub fn from_config(config: Nrlmsis21Config) -> Result<Self, String> {
        let primary = match Self::build_primary(&config) {
            Ok(primary) => Some(primary),
            Err(_) if config.allow_fallback => None,
            Err(err) => return Err(err),
        };
        Ok(Self {
            primary,
            allow_fallback: config.allow_fallback,
            fallback: ExponentialAtmosphere::new(config.fallback),
        })
    }

    fn build_primary(config: &Nrlmsis21Config) -> Result<Nrlmsis21PrimaryAtmosphere, String> {
        Ok(Nrlmsis21PrimaryAtmosphere {
            backend: Nrlmsis21Backend::new(config)?,
        })
    }
}

impl AtmosphereModel for Nrlmsis21Atmosphere {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64 {
        if let Some(primary) = &self.primary {
            let value = primary.density_kg_m3(t, altitude_km, lat_rad, lon_rad);
            if value.is_finite() && value > 0.0 {
                return value;
            }
        }
        if self.allow_fallback || self.primary.is_none() {
            self.fallback
                .density_kg_m3(t, altitude_km, lat_rad, lon_rad)
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Nrlmsis21Atmosphere, Nrlmsis21Config};
    use crate::atmosphere::{AtmosphereModel, ExponentialAtmosphereConfig};

    fn sample_config() -> Nrlmsis21Config {
        Nrlmsis21Config {
            f107: 150.0,
            f107a: 150.0,
            ap: 4.0,
            ap_history: None,
            epoch_day: 1.0,
            epoch_utsec: 0.0,
            weather_sample_times: None,
            f107_series: None,
            f107a_series: None,
            ap_series_flat: None,
            allow_fallback: false,
            fallback: ExponentialAtmosphereConfig {
                rho0: 1.225,
                h0: 0.0,
                scale_height: 8.5,
            },
        }
    }

    #[test]
    fn nrlmsis_instances_do_not_share_weather_state() {
        let atmosphere_a =
            Nrlmsis21Atmosphere::from_config(sample_config()).expect("backend should initialize");
        let mut config_b = sample_config();
        config_b.f107 = 220.0;
        config_b.f107a = 215.0;
        config_b.ap = 20.0;
        let atmosphere_b = Nrlmsis21Atmosphere::from_config(config_b)
            .expect("backend should initialize with distinct weather");

        let first_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let _ = atmosphere_b.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let second_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);

        assert!((first_a - second_a).abs() < 1e-12);
    }
}
