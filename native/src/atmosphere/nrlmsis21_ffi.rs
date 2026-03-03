use std::sync::{Mutex, OnceLock};

use crate::atmosphere::nrlmsis2_1::{MsisModel, SpaceWeather};

fn shared_model() -> Result<&'static Mutex<MsisModel>, String> {
    static MODEL: OnceLock<Result<Mutex<MsisModel>, String>> = OnceLock::new();
    MODEL
        .get_or_init(|| {
            MsisModel::new_constant_weather(None, 1.0, 0.0, 150.0, 150.0, 4.0).map(Mutex::new)
        })
        .as_ref()
        .map_err(|e| e.clone())
}

#[allow(clippy::too_many_arguments)]
pub fn density_kg_m3(
    seconds_from_epoch: f64,
    altitude_km: f64,
    lat_deg: f64,
    lon_deg: f64,
    f107: f64,
    f107a: f64,
    ap: f64,
) -> Result<f64, String> {
    let model_mutex = shared_model()?;
    let mut model = model_mutex
        .lock()
        .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
    model.weather = SpaceWeather::constant_from_daily_ap(f107, f107a, ap);
    let value = model.density_kg_m3(
        seconds_from_epoch,
        altitude_km,
        lat_deg,
        lon_deg,
    )?;
    if value.is_finite() && value >= 0.0 {
        Ok(value)
    } else {
        Err("NRLMSIS2.1 backend returned non-finite density".into())
    }
}

#[allow(clippy::too_many_arguments)]
pub fn density_kg_m3_with_context(
    seconds_from_epoch: f64,
    altitude_km: f64,
    lat_deg: f64,
    lon_deg: f64,
    epoch_day: f64,
    epoch_utsec: f64,
    f107: f64,
    f107a: f64,
    ap7: [f64; 7],
) -> Result<f64, String> {
    let model_mutex = shared_model()?;
    let mut model = model_mutex
        .lock()
        .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
    model.epoch_day = epoch_day;
    model.epoch_utsec = epoch_utsec;
    model.weather = SpaceWeather::Constant {
        f107,
        f107a,
        ap: ap7,
    };
    let value = model.density_kg_m3(
        seconds_from_epoch,
        altitude_km,
        lat_deg,
        lon_deg,
    )?;
    if value.is_finite() && value >= 0.0 {
        Ok(value)
    } else {
        Err("NRLMSIS2.1 backend returned non-finite density".into())
    }
}

#[allow(clippy::too_many_arguments)]
pub fn density_kg_m3_series(
    seconds_from_epoch: f64,
    altitude_km: f64,
    lat_deg: f64,
    lon_deg: f64,
    epoch_day: f64,
    epoch_utsec: f64,
    sample_times: &[f64],
    f107_series: &[f64],
    f107a_series: &[f64],
    ap_flat: &[f64],
) -> Result<f64, String> {
    let model_mutex = shared_model()?;
    let mut model = model_mutex
        .lock()
        .map_err(|_| "NRLMSIS2.1 model mutex poisoned".to_string())?;
    model.epoch_day = epoch_day;
    model.epoch_utsec = epoch_utsec;
    model.weather = SpaceWeather::TimeSeries {
        sample_times: sample_times.to_vec(),
        f107: f107_series.to_vec(),
        f107a: f107a_series.to_vec(),
        ap_flat: ap_flat.to_vec(),
    };
    let value = model.density_kg_m3(
        seconds_from_epoch,
        altitude_km,
        lat_deg,
        lon_deg,
    )?;
    if value.is_finite() && value >= 0.0 {
        Ok(value)
    } else {
        Err("NRLMSIS2.1 backend returned non-finite density".into())
    }
}

