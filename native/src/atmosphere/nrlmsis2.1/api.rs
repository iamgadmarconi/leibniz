use std::path::PathBuf;

use crate::atmosphere::nrlmsis2_1::calc::{MsisCalcCache, MsisCalcInput, MsisCalcOutput, msiscalc};
use crate::atmosphere::nrlmsis2_1::gfn::GfnCache;
use crate::atmosphere::nrlmsis2_1::state::{MsisInitOptions, MsisState};

#[derive(Clone)]
pub enum SpaceWeather {
    Constant {
        f107: f64,
        f107a: f64,
        ap: [f64; 7],
    },
    TimeSeries {
        sample_times: Vec<f64>, // seconds from model epoch
        f107: Vec<f64>,
        f107a: Vec<f64>,
        ap_flat: Vec<f64>, // flattened N*7
    },
}

impl SpaceWeather {
    pub fn constant_from_daily_ap(f107: f64, f107a: f64, ap_daily: f64) -> Self {
        Self::Constant {
            f107,
            f107a,
            ap: [ap_daily; 7],
        }
    }

    pub fn sample(&self, t_seconds: f64) -> (f64, f64, [f64; 7]) {
        match self {
            SpaceWeather::Constant { f107, f107a, ap } => (*f107, *f107a, *ap),
            SpaceWeather::TimeSeries {
                sample_times,
                f107,
                f107a,
                ap_flat,
            } => {
                if sample_times.is_empty()
                    || f107.is_empty()
                    || f107a.is_empty()
                    || ap_flat.len() < 7
                    || sample_times.len() != f107.len()
                    || sample_times.len() != f107a.len()
                    || ap_flat.len() / 7 != sample_times.len()
                {
                    return (150.0, 150.0, [4.0; 7]);
                }
                let n = sample_times.len();
                if n == 1 || t_seconds <= sample_times[0] {
                    let mut ap = [0.0; 7];
                    ap.copy_from_slice(&ap_flat[0..7]);
                    return (f107[0], f107a[0], ap);
                }
                if t_seconds >= sample_times[n - 1] {
                    let mut ap = [0.0; 7];
                    let base = (n - 1) * 7;
                    ap.copy_from_slice(&ap_flat[base..base + 7]);
                    return (f107[n - 1], f107a[n - 1], ap);
                }

                let mut hi = 1usize;
                while hi < n && sample_times[hi] < t_seconds {
                    hi += 1;
                }
                let lo = hi - 1;
                let t0 = sample_times[lo];
                let t1 = sample_times[hi];
                let alpha = if t1 > t0 {
                    (t_seconds - t0) / (t1 - t0)
                } else {
                    0.0
                };
                let mut ap = [0.0; 7];
                for i in 0..7 {
                    let a0 = ap_flat[lo * 7 + i];
                    let a1 = ap_flat[hi * 7 + i];
                    ap[i] = a0 + alpha * (a1 - a0);
                }
                (
                    f107[lo] + alpha * (f107[hi] - f107[lo]),
                    f107a[lo] + alpha * (f107a[hi] - f107a[lo]),
                    ap,
                )
            }
        }
    }
}

#[derive(Clone, Copy)]
pub struct MsisInput {
    pub seconds_from_epoch: f64,
    pub altitude_km: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
}

#[derive(Clone, Copy)]
pub struct MsisOutput {
    pub density_kg_m3: f64,
    pub temperature_k: f64,
    pub exospheric_temperature_k: f64,
}

pub struct MsisModel {
    pub state: MsisState,
    pub gcache: GfnCache,
    pub cache: MsisCalcCache,
    pub epoch_day: f64,
    pub epoch_utsec: f64,
    pub weather: SpaceWeather,
}

impl MsisModel {
    pub fn new(
        parameter_file: Option<PathBuf>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather: SpaceWeather,
    ) -> Result<Self, String> {
        let mut state = MsisState::new();
        let init = MsisInitOptions {
            parameter_file,
            ..MsisInitOptions::default()
        };
        state.msisinit(init)?;
        Ok(Self {
            state,
            gcache: GfnCache::new(),
            cache: MsisCalcCache::new(),
            epoch_day,
            epoch_utsec,
            weather,
        })
    }

    pub fn new_constant_weather(
        parameter_file: Option<PathBuf>,
        epoch_day: f64,
        epoch_utsec: f64,
        f107: f64,
        f107a: f64,
        ap_daily: f64,
    ) -> Result<Self, String> {
        Self::new(
            parameter_file,
            epoch_day,
            epoch_utsec,
            SpaceWeather::constant_from_daily_ap(f107, f107a, ap_daily),
        )
    }

    pub fn msiscalc(
        &mut self,
        day: f64,
        utsec: f64,
        z: f64,
        lat: f64,
        lon: f64,
        sfluxavg: f64,
        sflux: f64,
        ap: [f64; 7],
    ) -> Result<MsisCalcOutput, String> {
        let input = MsisCalcInput {
            day,
            utsec,
            z,
            lat,
            lon,
            sfluxavg,
            sflux,
            ap,
        };
        msiscalc(&mut self.state, &mut self.gcache, &mut self.cache, input)
    }

    pub fn evaluate(&mut self, input: MsisInput) -> Result<MsisOutput, String> {
        let (day, utsec) =
            normalize_day_ut(self.epoch_day, self.epoch_utsec + input.seconds_from_epoch);
        let (f107, f107a, ap) = self.weather.sample(input.seconds_from_epoch);
        let out = self.msiscalc(
            day,
            utsec,
            input.altitude_km,
            input.lat_deg,
            input.lon_deg,
            f107a,
            f107,
            ap,
        )?;
        Ok(MsisOutput {
            density_kg_m3: out.dn[1],
            temperature_k: out.tn,
            exospheric_temperature_k: out.tex,
        })
    }

    pub fn density_kg_m3(
        &mut self,
        seconds_from_epoch: f64,
        altitude_km: f64,
        lat_deg: f64,
        lon_deg: f64,
    ) -> Result<f64, String> {
        let out = self.evaluate(MsisInput {
            seconds_from_epoch,
            altitude_km,
            lat_deg,
            lon_deg,
        })?;
        Ok(out.density_kg_m3)
    }
}

fn normalize_day_ut(epoch_day: f64, epoch_utsec: f64) -> (f64, f64) {
    let mut day = epoch_day;
    let mut ut = epoch_utsec;
    while ut >= 86400.0 {
        ut -= 86400.0;
        day += 1.0;
    }
    while ut < 0.0 {
        ut += 86400.0;
        day -= 1.0;
    }
    while day > 366.0 {
        day -= 365.0;
    }
    while day < 1.0 {
        day += 365.0;
    }
    (day, ut)
}
