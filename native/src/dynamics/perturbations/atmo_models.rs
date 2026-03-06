use crate::atmosphere::nrlmsis21_ffi;

pub trait AtmosphereModel: Send + Sync {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64;
}

pub struct ExponentialAtmosphere {
    rho0: f64,
    h0_km: f64,
    scale_height_km: f64,
}

impl ExponentialAtmosphere {
    pub fn new(rho0: f64, h0_km: f64, scale_height_km: f64) -> Self {
        Self {
            rho0,
            h0_km,
            scale_height_km,
        }
    }
}

impl AtmosphereModel for ExponentialAtmosphere {
    fn density_kg_m3(&self, _t: f64, altitude_km: f64, _lat_rad: f64, _lon_rad: f64) -> f64 {
        if self.scale_height_km <= 0.0 || altitude_km < 0.0 {
            return 0.0;
        }
        self.rho0 * (-(altitude_km - self.h0_km) / self.scale_height_km).exp()
    }
}

pub struct Nrlmsis21Atmosphere {
    f107: f64,
    f107a: f64,
    ap: f64,
    ap_history: Option<[f64; 7]>,
    epoch_day: f64,
    epoch_utsec: f64,
    sample_times: Option<Vec<f64>>,
    f107_series: Option<Vec<f64>>,
    f107a_series: Option<Vec<f64>>,
    ap_series_flat: Option<Vec<f64>>,
    allow_fallback: bool,
    fallback: ExponentialAtmosphere,
}

impl Nrlmsis21Atmosphere {
    pub fn new(
        f107: f64,
        f107a: f64,
        ap: f64,
        ap_history: Option<[f64; 7]>,
        epoch_day: f64,
        epoch_utsec: f64,
        sample_times: Option<Vec<f64>>,
        f107_series: Option<Vec<f64>>,
        f107a_series: Option<Vec<f64>>,
        ap_series_flat: Option<Vec<f64>>,
        allow_fallback: bool,
        fallback_rho0: f64,
        fallback_h0_km: f64,
        fallback_scale_height_km: f64,
    ) -> Self {
        Self {
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
            fallback: ExponentialAtmosphere::new(
                fallback_rho0,
                fallback_h0_km,
                fallback_scale_height_km,
            ),
        }
    }
}

impl AtmosphereModel for Nrlmsis21Atmosphere {
    fn density_kg_m3(&self, t: f64, altitude_km: f64, lat_rad: f64, lon_rad: f64) -> f64 {
        let lat_deg = lat_rad.to_degrees();
        let lon_deg = lon_rad.to_degrees();
        let result = if let (Some(times), Some(f107s), Some(f107as), Some(aps)) = (
            self.sample_times.as_ref(),
            self.f107_series.as_ref(),
            self.f107a_series.as_ref(),
            self.ap_series_flat.as_ref(),
        ) {
            nrlmsis21_ffi::density_kg_m3_series(
                t,
                altitude_km,
                lat_deg,
                lon_deg,
                self.epoch_day,
                self.epoch_utsec,
                times,
                f107s,
                f107as,
                aps,
            )
        } else {
            let ap7 = self.ap_history.unwrap_or([self.ap; 7]);
            nrlmsis21_ffi::density_kg_m3_with_context(
                t,
                altitude_km,
                lat_deg,
                lon_deg,
                self.epoch_day,
                self.epoch_utsec,
                self.f107,
                self.f107a,
                ap7,
            )
        };
        match result {
            Ok(v) if v.is_finite() && v >= 0.0 => v,
            Err(_) if self.allow_fallback => {
                self.fallback
                    .density_kg_m3(t, altitude_km, lat_rad, lon_rad)
            }
            Err(e) => panic!("NRLMSIS2.1 evaluation failed: {e}"),
            _ => {
                if self.allow_fallback {
                    self.fallback
                        .density_kg_m3(t, altitude_km, lat_rad, lon_rad)
                } else {
                    panic!("NRLMSIS2.1 returned invalid density")
                }
            }
        }
    }
}
