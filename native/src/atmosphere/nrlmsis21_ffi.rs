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
    #[cfg(leibniz_nrlmsis_enabled)]
    unsafe {
        let value = leibniz_nrlmsis21_density(
            seconds_from_epoch,
            altitude_km,
            lat_deg,
            lon_deg,
            f107,
            f107a,
            ap,
        );
        if value.is_finite() && value >= 0.0 {
            return Ok(value);
        }
        return Err("NRLMSIS2.1 backend returned non-finite density".into());
    }

    #[cfg(not(leibniz_nrlmsis_enabled))]
    {
        let _ = (
            seconds_from_epoch,
            altitude_km,
            lat_deg,
            lon_deg,
            f107,
            f107a,
            ap,
        );
        Err(
            "NRLMSIS2.1 native backend is not enabled. Set LEIBNIZ_ENABLE_NRLMSIS=1 and provide a Fortran toolchain."
                .into(),
        )
    }
}

#[cfg(leibniz_nrlmsis_enabled)]
unsafe extern "C" {
    fn leibniz_nrlmsis21_density(
        seconds_from_epoch: f64,
        altitude_km: f64,
        lat_deg: f64,
        lon_deg: f64,
        f107: f64,
        f107a: f64,
        ap: f64,
    ) -> f64;
}
