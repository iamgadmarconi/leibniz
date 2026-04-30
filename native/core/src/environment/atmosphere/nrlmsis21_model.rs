use super::{
    exponential::ExponentialAtmosphere,
    models::{AtmosphereConfig, AtmosphereModel, Nrlmsis21Config},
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

fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
    let AtmosphereConfig::Nrlmsis21(config) = config else {
        unreachable!("nrlmsis21 descriptor received non-nrlmsis21 config")
    };
    Ok(Box::new(Nrlmsis21Atmosphere::from_config(config)?))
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
    use crate::environment::atmosphere::{AtmosphereModel, ExponentialAtmosphereConfig};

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
        let atmosphere_a = match Nrlmsis21Atmosphere::from_config(sample_config()) {
            Ok(atmosphere) => atmosphere,
            Err(err) if err.contains("msis21.parm") => return,
            Err(err) => panic!("backend should initialize: {err}"),
        };
        let mut config_b = sample_config();
        config_b.f107 = 220.0;
        config_b.f107a = 215.0;
        config_b.ap = 20.0;
        let atmosphere_b = match Nrlmsis21Atmosphere::from_config(config_b) {
            Ok(atmosphere) => atmosphere,
            Err(err) if err.contains("msis21.parm") => return,
            Err(err) => panic!("backend should initialize with distinct weather: {err}"),
        };

        let first_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let _ = atmosphere_b.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let second_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);

        assert!((first_a - second_a).abs() < 1e-12);
    }
}
