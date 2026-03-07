use crate::atmosphere::nrlmsis21_ffi::Nrlmsis21Backend;

pub trait AtmosphereModel: Send + Sync {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64;
}

#[derive(Debug, Clone, Copy)]
pub struct ExponentialAtmosphereConfig {
    pub rho0: f64,
    pub h0: f64,
    pub scale_height: f64,
}

pub struct ExponentialAtmosphere {
    config: ExponentialAtmosphereConfig,
}

impl ExponentialAtmosphere {
    pub fn new(config: ExponentialAtmosphereConfig) -> Self {
        Self { config }
    }
}

impl AtmosphereModel for ExponentialAtmosphere {
    fn density_kg_m3(&self, _t: f64, altitude_km: f64, _lat_rad: f64, _lon_rad: f64) -> f64 {
        if self.config.scale_height <= 0.0 || altitude_km < 0.0 {
            return 0.0;
        }
        self.config.rho0 * (-(altitude_km - self.config.h0) / self.config.scale_height).exp()
    }
}

#[derive(Debug, Clone)]
pub struct Nrlmsis21Config {
    pub f107: f64,
    pub f107a: f64,
    pub ap: f64,
    pub ap_history: Option<[f64; 7]>,
    pub epoch_day: f64,
    pub epoch_utsec: f64,
    pub weather_sample_times: Option<Vec<f64>>,
    pub f107_series: Option<Vec<f64>>,
    pub f107a_series: Option<Vec<f64>>,
    pub ap_series_flat: Option<Vec<f64>>,
    pub allow_fallback: bool,
    pub fallback: ExponentialAtmosphereConfig,
}

#[derive(Debug, Clone)]
pub enum AtmosphereConfig {
    Exponential(ExponentialAtmosphereConfig),
    Nrlmsis21(Nrlmsis21Config),
}

pub struct Nrlmsis21Atmosphere {
    backend: Option<Nrlmsis21Backend>,
    allow_fallback: bool,
    fallback: ExponentialAtmosphere,
}

impl Nrlmsis21Atmosphere {
    pub fn new(config: Nrlmsis21Config) -> Result<Self, String> {
        let backend = match Nrlmsis21Backend::new(&config) {
            Ok(backend) => Some(backend),
            Err(err) if config.allow_fallback => None,
            Err(err) => return Err(err),
        };
        Ok(Self {
            backend,
            allow_fallback: config.allow_fallback,
            fallback: ExponentialAtmosphere::new(config.fallback),
        })
    }
}

impl AtmosphereModel for Nrlmsis21Atmosphere {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64 {
        let lat_deg = lat_rad.to_degrees();
        let lon_deg = lon_rad.to_degrees();
        let result = self
            .backend
            .as_ref()
            .map(|backend| backend.density_kg_m3(t, altitude_km, lat_deg, lon_deg))
            .transpose();

        match result {
            Ok(Some(value)) if value.is_finite() && value >= 0.0 => value,
            Ok(None) | Err(_) | Ok(Some(_)) if self.allow_fallback => {
                self.fallback
                    .density_kg_m3(t, altitude_km, lat_rad, lon_rad)
            }
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{AtmosphereModel, ExponentialAtmosphereConfig, Nrlmsis21Atmosphere, Nrlmsis21Config};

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
        let atmosphere_a = Nrlmsis21Atmosphere::new(sample_config()).expect("backend should initialize");
        let mut config_b = sample_config();
        config_b.f107 = 220.0;
        config_b.f107a = 215.0;
        config_b.ap = 20.0;
        let atmosphere_b =
            Nrlmsis21Atmosphere::new(config_b).expect("backend should initialize with distinct weather");

        let first_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let _ = atmosphere_b.density_kg_m3(60.0, 400.0, 0.2, -0.4);
        let second_a = atmosphere_a.density_kg_m3(60.0, 400.0, 0.2, -0.4);

        assert!((first_a - second_a).abs() < 1e-12);
    }
}
