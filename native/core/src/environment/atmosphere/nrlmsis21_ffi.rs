use std::sync::Mutex;

use crate::{
    dynamics::dynamics::cache::{CacheSnapshot, CacheStats},
    environment::atmosphere::{
        models::Nrlmsis21Config,
        nrlmsis21::{MsisModel, SpaceWeather},
    },
};

pub struct Nrlmsis21Backend {
    model: Mutex<MsisModel>,
}

impl Nrlmsis21Backend {
    pub fn new(config: &Nrlmsis21Config) -> Result<Self, String> {
        let weather = match (
            config.weather_sample_times.as_ref(),
            config.f107_series.as_ref(),
            config.f107a_series.as_ref(),
            config.ap_series_flat.as_ref(),
        ) {
            (Some(sample_times), Some(f107), Some(f107a), Some(ap_flat)) => {
                SpaceWeather::TimeSeries {
                    sample_times: sample_times.clone(),
                    f107: f107.clone(),
                    f107a: f107a.clone(),
                    ap_flat: ap_flat.clone(),
                }
            }
            _ => SpaceWeather::Constant {
                f107: config.f107,
                f107a: config.f107a,
                ap: config.ap_history.unwrap_or([config.ap; 7]),
            },
        };
        let model = MsisModel::new(None, config.epoch_day, config.epoch_utsec, weather)
            .map_err(|e| e.to_string())?;
        Ok(Self {
            model: Mutex::new(model),
        })
    }

    pub fn density_kg_m3(
        &self,
        seconds_from_epoch: f64,
        altitude_km: f64,
        lat_deg: f64,
        lon_deg: f64,
    ) -> Result<f64, String> {
        let mut model = self
            .model
            .lock()
            .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
        let value = model
            .density_kg_m3(seconds_from_epoch, altitude_km, lat_deg, lon_deg)
            .map_err(|e| e.to_string())?;
        if value.is_finite() && value >= 0.0 {
            Ok(value)
        } else {
            Err("NRLMSIS2.1 backend returned non-finite density".into())
        }
    }

    pub fn cache_stats(&self) -> Result<CacheStats, String> {
        let model = self
            .model
            .lock()
            .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
        Ok(model.cache_stats())
    }

    pub fn cache_snapshot(&self) -> Result<CacheSnapshot, String> {
        let model = self
            .model
            .lock()
            .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
        Ok(model.cache_snapshot())
    }
}
