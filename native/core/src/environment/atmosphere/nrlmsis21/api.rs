use std::{path::PathBuf, sync::Arc};

use crate::{
    dynamics::dynamics::{
        cache::{CacheSnapshot, CacheStats},
        providers::MAX_PROVIDER_SAMPLE_POINTS,
        sampled::{interpolate_array, interpolate_scalar, interpolation_segment},
    },
    environment::atmosphere::nrlmsis21::{
        calc::{MsisCalcCache, MsisCalcInput, MsisCalcOutput, msiscalc},
        error::Nrlmsis21Error,
        gfn::GfnCache,
        state::{MsisInitOptions, MsisState},
    },
};

#[derive(Debug, Clone)]
pub struct SpaceWeather {
    source: SpaceWeatherSource,
}

#[derive(Debug, Clone)]
enum SpaceWeatherSource {
    Constant {
        f107: f64,
        f107a: f64,
        ap: [f64; 7],
    },
    TimeSeries {
        sample_times: Arc<[f64]>, // seconds from model epoch
        f107: Arc<[f64]>,
        f107a: Arc<[f64]>,
        ap_flat: Arc<[f64]>, // flattened N*7
    },
}

impl SpaceWeather {
    pub fn constant_from_daily_ap(
        f107: f64,
        f107a: f64,
        ap_daily: f64,
    ) -> Result<Self, Nrlmsis21Error> {
        Self::constant(f107, f107a, [ap_daily; 7])
    }

    pub fn constant(f107: f64, f107a: f64, ap: [f64; 7]) -> Result<Self, Nrlmsis21Error> {
        validate_weather_sample("f107", f107)?;
        validate_weather_sample("f107a", f107a)?;
        validate_weather_slice("ap", &ap)?;
        Ok(Self {
            source: SpaceWeatherSource::Constant { f107, f107a, ap },
        })
    }

    pub fn time_series(
        sample_times: Arc<[f64]>,
        f107: Arc<[f64]>,
        f107a: Arc<[f64]>,
        ap_flat: Arc<[f64]>,
    ) -> Result<Self, Nrlmsis21Error> {
        if sample_times.is_empty() {
            return Err(invalid_weather(
                "weather time series must contain at least one sample",
            ));
        }
        if sample_times.len() > MAX_PROVIDER_SAMPLE_POINTS {
            return Err(invalid_weather(format!(
                "weather time series has {} samples, exceeding the supported limit of {MAX_PROVIDER_SAMPLE_POINTS}",
                sample_times.len()
            )));
        }
        if f107.len() != sample_times.len() {
            return Err(invalid_weather(format!(
                "f107_series length {} must equal weather_sample_times length {}",
                f107.len(),
                sample_times.len()
            )));
        }
        if f107a.len() != sample_times.len() {
            return Err(invalid_weather(format!(
                "f107a_series length {} must equal weather_sample_times length {}",
                f107a.len(),
                sample_times.len()
            )));
        }
        let expected_ap_len = sample_times.len().checked_mul(7).ok_or_else(|| {
            invalid_weather("weather AP sample count overflowed its flattened length")
        })?;
        if ap_flat.len() != expected_ap_len {
            return Err(invalid_weather(format!(
                "ap_series_flat length {} must equal weather_sample_times length * 7 ({expected_ap_len})",
                ap_flat.len()
            )));
        }
        validate_weather_slice("sample_times", &sample_times)?;
        for pair in sample_times.windows(2) {
            if pair[1] <= pair[0] {
                return Err(invalid_weather(
                    "weather sample times must be strictly increasing",
                ));
            }
        }
        validate_weather_slice("f107", &f107)?;
        validate_weather_slice("f107a", &f107a)?;
        validate_weather_slice("ap", &ap_flat)?;

        Ok(Self {
            source: SpaceWeatherSource::TimeSeries {
                sample_times,
                f107,
                f107a,
                ap_flat,
            },
        })
    }

    pub fn sample(&self, t_seconds: f64) -> Result<(f64, f64, [f64; 7]), Nrlmsis21Error> {
        if !t_seconds.is_finite() {
            return Err(invalid_weather(format!(
                "weather query epoch must be finite (got {t_seconds})"
            )));
        }
        match &self.source {
            SpaceWeatherSource::Constant { f107, f107a, ap } => Ok((*f107, *f107a, *ap)),
            SpaceWeatherSource::TimeSeries {
                sample_times,
                f107,
                f107a,
                ap_flat,
            } => {
                let n = sample_times.len();
                let start = sample_times[0];
                let end = sample_times[n - 1];
                if t_seconds < start || t_seconds > end {
                    return Err(invalid_weather(format!(
                        "weather query epoch {t_seconds} is outside the closed sample interval [{start}, {end}]"
                    )));
                }
                if n == 1 || t_seconds <= start {
                    let mut ap = [0.0; 7];
                    ap.copy_from_slice(&ap_flat[0..7]);
                    return Ok((f107[0], f107a[0], ap));
                }
                if t_seconds >= end {
                    let mut ap = [0.0; 7];
                    let base = (n - 1) * 7;
                    ap.copy_from_slice(&ap_flat[base..base + 7]);
                    return Ok((f107[n - 1], f107a[n - 1], ap));
                }

                let segment = interpolation_segment(sample_times, t_seconds);
                Ok((
                    interpolate_scalar(f107, segment),
                    interpolate_scalar(f107a, segment),
                    interpolate_array::<7>(ap_flat, segment),
                ))
            }
        }
    }

    pub(crate) fn structurally_eq(&self, other: &Self) -> bool {
        fn eq_f64(lhs: f64, rhs: f64) -> bool {
            lhs.to_bits() == rhs.to_bits()
        }
        fn eq_slice(lhs: &[f64], rhs: &[f64]) -> bool {
            lhs.len() == rhs.len() && lhs.iter().zip(rhs).all(|(lhs, rhs)| eq_f64(*lhs, *rhs))
        }

        match (&self.source, &other.source) {
            (
                SpaceWeatherSource::Constant {
                    f107: lhs_f107,
                    f107a: lhs_f107a,
                    ap: lhs_ap,
                },
                SpaceWeatherSource::Constant {
                    f107: rhs_f107,
                    f107a: rhs_f107a,
                    ap: rhs_ap,
                },
            ) => {
                eq_f64(*lhs_f107, *rhs_f107)
                    && eq_f64(*lhs_f107a, *rhs_f107a)
                    && eq_slice(lhs_ap, rhs_ap)
            }
            (
                SpaceWeatherSource::TimeSeries {
                    sample_times: lhs_times,
                    f107: lhs_f107,
                    f107a: lhs_f107a,
                    ap_flat: lhs_ap,
                },
                SpaceWeatherSource::TimeSeries {
                    sample_times: rhs_times,
                    f107: rhs_f107,
                    f107a: rhs_f107a,
                    ap_flat: rhs_ap,
                },
            ) => {
                eq_slice(lhs_times, rhs_times)
                    && eq_slice(lhs_f107, rhs_f107)
                    && eq_slice(lhs_f107a, rhs_f107a)
                    && eq_slice(lhs_ap, rhs_ap)
            }
            _ => false,
        }
    }
}

fn invalid_weather(message: impl Into<String>) -> Nrlmsis21Error {
    Nrlmsis21Error::InvalidSpaceWeather(message.into())
}

fn validate_weather_sample(name: &str, value: f64) -> Result<(), Nrlmsis21Error> {
    if !value.is_finite() {
        return Err(invalid_weather(format!(
            "{name} weather value must be finite (got {value})"
        )));
    }
    Ok(())
}

fn validate_weather_slice(name: &str, values: &[f64]) -> Result<(), Nrlmsis21Error> {
    for (index, value) in values.iter().copied().enumerate() {
        if !value.is_finite() {
            return Err(invalid_weather(format!(
                "{name}[{index}] must be finite (got {value})"
            )));
        }
    }
    Ok(())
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
    state: MsisState,
    gcache: GfnCache,
    cache: MsisCalcCache,
    epoch_day: f64,
    epoch_utsec: f64,
    weather: SpaceWeather,
}

impl MsisModel {
    pub fn new(
        parameter_file: Option<PathBuf>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather: SpaceWeather,
    ) -> Result<Self, Nrlmsis21Error> {
        if !epoch_day.is_finite() || !(1.0..=366.0).contains(&epoch_day) {
            return Err(Nrlmsis21Error::InvalidConfiguration(format!(
                "epoch day must be finite and in [1, 366] (got {epoch_day})"
            )));
        }
        if !epoch_utsec.is_finite() || !(0.0..86_400.0).contains(&epoch_utsec) {
            return Err(Nrlmsis21Error::InvalidConfiguration(format!(
                "epoch seconds must be finite and in [0, 86400) (got {epoch_utsec})"
            )));
        }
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
    ) -> Result<Self, Nrlmsis21Error> {
        Self::new(
            parameter_file,
            epoch_day,
            epoch_utsec,
            SpaceWeather::constant_from_daily_ap(f107, f107a, ap_daily)?,
        )
    }

    fn msiscalc(
        &mut self,
        day: f64,
        utsec: f64,
        z: f64,
        lat: f64,
        lon: f64,
        sfluxavg: f64,
        sflux: f64,
        ap: [f64; 7],
    ) -> Result<MsisCalcOutput, Nrlmsis21Error> {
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

    pub fn evaluate(&mut self, input: MsisInput) -> Result<MsisOutput, Nrlmsis21Error> {
        for (field, value) in [
            ("seconds_from_epoch", input.seconds_from_epoch),
            ("altitude_km", input.altitude_km),
            ("lat_deg", input.lat_deg),
            ("lon_deg", input.lon_deg),
        ] {
            if !value.is_finite() {
                return Err(Nrlmsis21Error::InvalidInput { field, value });
            }
        }
        let (f107, f107a, ap) = self.weather.sample(input.seconds_from_epoch)?;
        let query_utsec = self.epoch_utsec + input.seconds_from_epoch;
        if !query_utsec.is_finite() {
            return Err(Nrlmsis21Error::Evaluation(
                "epoch plus query time overflowed".to_string(),
            ));
        }
        let (day, utsec) = normalize_day_ut(self.epoch_day, query_utsec);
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
    ) -> Result<f64, Nrlmsis21Error> {
        let out = self.evaluate(MsisInput {
            seconds_from_epoch,
            altitude_km,
            lat_deg,
            lon_deg,
        })?;
        Ok(out.density_kg_m3)
    }

    pub fn cache_stats(&self) -> CacheStats {
        self.cache.stats()
    }

    pub fn cache_snapshot(&self) -> CacheSnapshot {
        self.cache.snapshot()
    }
}

fn normalize_day_ut(epoch_day: f64, epoch_utsec: f64) -> (f64, f64) {
    let day_offset = (epoch_utsec / 86_400.0).floor();
    let ut = epoch_utsec.rem_euclid(86_400.0);
    let mut day = epoch_day + day_offset;
    if day > 366.0 {
        day = (day - 2.0).rem_euclid(365.0) + 2.0;
    } else if day < 1.0 {
        day = day.rem_euclid(365.0);
        if day == 0.0 {
            day = 365.0;
        }
    }
    (day, ut)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::SpaceWeather;

    #[test]
    fn space_weather_series_is_validated_and_out_of_coverage_is_error() {
        let weather = SpaceWeather::time_series(
            Arc::from([0.0, 10.0]),
            Arc::from([100.0, 200.0]),
            Arc::from([120.0, 220.0]),
            Arc::from([
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0, 17.0,
            ]),
        )
        .expect("aligned finite weather should build");

        let (f107, f107a, ap) = weather.sample(5.0).expect("interior sample");
        assert_eq!(f107, 150.0);
        assert_eq!(f107a, 170.0);
        assert_eq!(ap, [6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0]);
        assert!(weather.sample(-f64::EPSILON).is_err());
        assert!(
            weather
                .sample(f64::from_bits(10.0f64.to_bits() + 1))
                .is_err()
        );
        assert!(weather.sample(f64::NAN).is_err());

        assert!(
            SpaceWeather::time_series(Arc::from([]), Arc::from([]), Arc::from([]), Arc::from([]),)
                .is_err()
        );
        assert!(
            SpaceWeather::time_series(
                Arc::from([0.0, 0.0]),
                Arc::from([100.0, 100.0]),
                Arc::from([100.0, 100.0]),
                Arc::from([4.0; 14]),
            )
            .is_err()
        );
        assert!(
            SpaceWeather::time_series(
                Arc::from([0.0]),
                Arc::from([f64::NAN]),
                Arc::from([100.0]),
                Arc::from([4.0; 7]),
            )
            .is_err()
        );
    }
}
