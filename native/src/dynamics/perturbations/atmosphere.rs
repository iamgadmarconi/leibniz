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
    fallback: ExponentialAtmosphere,
}

impl Nrlmsis21Atmosphere {
    pub fn new(
        f107: f64,
        f107a: f64,
        ap: f64,
        fallback_rho0: f64,
        fallback_h0_km: f64,
        fallback_scale_height_km: f64,
    ) -> Self {
        Self {
            f107,
            f107a,
            ap,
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
        match nrlmsis21_ffi::density_kg_m3(
            t,
            altitude_km,
            lat_deg,
            lon_deg,
            self.f107,
            self.f107a,
            self.ap,
        ) {
            Ok(v) if v.is_finite() && v >= 0.0 => v,
            _ => self
                .fallback
                .density_kg_m3(t, altitude_km, lat_rad, lon_rad),
        }
    }
}
