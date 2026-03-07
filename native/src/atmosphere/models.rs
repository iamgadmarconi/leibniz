use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};

pub trait AtmosphereModel: Send + Sync {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64;
}

pub const WEATHER_AP_STRIDE: usize = 7;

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

pub fn normalize_atmosphere_name(name: &str) -> String {
    name.trim().to_ascii_lowercase()
}

pub fn validate_weather_series(
    sample_times: &[f64],
    f107: &[f64],
    f107a: &[f64],
    ap_flat: &[f64],
    max_points: usize,
) -> LeibnizResult<()> {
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

impl Nrlmsis21Config {
    #[allow(clippy::too_many_arguments)]
    pub fn from_inputs(
        f107: f64,
        f107a: f64,
        ap: f64,
        ap_history: Option<[f64; 7]>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather_sample_times: Option<Arc<[f64]>>,
        f107_series: Option<Arc<[f64]>>,
        f107a_series: Option<Arc<[f64]>>,
        ap_series_flat: Option<Arc<[f64]>>,
        allow_fallback: bool,
        fallback: ExponentialAtmosphereConfig,
        max_points: usize,
    ) -> LeibnizResult<Self> {
        match (
            weather_sample_times.as_deref(),
            f107_series.as_deref(),
            f107a_series.as_deref(),
            ap_series_flat.as_deref(),
        ) {
            (Some(sample_times), Some(f107_series), Some(f107a_series), Some(ap_series_flat)) => {
                validate_weather_series(
                    sample_times,
                    f107_series,
                    f107a_series,
                    ap_series_flat,
                    max_points,
                )?;
            }
            (None, None, None, None) => {}
            _ => {
                return Err(LeibnizError::validation(
                    "weather_sample_times, f107_series, f107a_series, and ap_series_flat must all be provided together",
                ));
            }
        }

        Ok(Self {
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            weather_sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
            fallback,
        })
    }
}

#[derive(Debug, Clone)]
pub enum AtmosphereConfig {
    Exponential(ExponentialAtmosphereConfig),
    Nrlmsis21(Nrlmsis21Config),
}

impl AtmosphereConfig {
    pub fn exponential(rho0: f64, h0: f64, scale_height: f64) -> Self {
        Self::Exponential(ExponentialAtmosphereConfig {
            rho0,
            h0,
            scale_height,
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn nrlmsis21_from_inputs(
        f107: f64,
        f107a: f64,
        ap: f64,
        ap_history: Option<[f64; 7]>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather_sample_times: Option<Arc<[f64]>>,
        f107_series: Option<Arc<[f64]>>,
        f107a_series: Option<Arc<[f64]>>,
        ap_series_flat: Option<Arc<[f64]>>,
        allow_fallback: bool,
        fallback: ExponentialAtmosphereConfig,
        max_points: usize,
    ) -> LeibnizResult<Self> {
        Ok(Self::Nrlmsis21(Nrlmsis21Config::from_inputs(
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            weather_sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
            fallback,
            max_points,
        )?))
    }
}
