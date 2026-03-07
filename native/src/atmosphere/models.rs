use std::sync::Arc;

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
    pub weather_sample_times: Option<Arc<[f64]>>,
    pub f107_series: Option<Arc<[f64]>>,
    pub f107a_series: Option<Arc<[f64]>>,
    pub ap_series_flat: Option<Arc<[f64]>>,
    pub allow_fallback: bool,
    pub fallback: ExponentialAtmosphereConfig,
}

#[derive(Debug, Clone)]
pub enum AtmosphereConfig {
    Exponential(ExponentialAtmosphereConfig),
    Nrlmsis21(Nrlmsis21Config),
}
