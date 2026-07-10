use super::{
    AtmosphereError, AtmosphereFallbackPolicy, AtmosphereModel, DensityProvenance, DensitySample,
    DensitySource, exponential::ExponentialAtmosphere,
};

/// Policy adapter that turns primary model failures into either typed errors
/// or explicitly observable fallback samples.
pub struct FallbackAtmosphere {
    requested: DensitySource,
    primary: Option<Box<dyn AtmosphereModel>>,
    primary_initialization_failure: Option<String>,
    fallback: Option<Box<dyn AtmosphereModel>>,
}

impl FallbackAtmosphere {
    pub fn new(
        requested: DensitySource,
        primary: Result<Box<dyn AtmosphereModel>, AtmosphereError>,
        policy: AtmosphereFallbackPolicy,
    ) -> Result<Self, AtmosphereError> {
        let (primary, primary_initialization_failure) = match primary {
            Ok(primary) => (Some(primary), None),
            Err(error) if matches!(&policy, AtmosphereFallbackPolicy::Forbidden) => {
                return Err(AtmosphereError::FallbackForbidden {
                    requested,
                    message: error.to_string(),
                });
            }
            Err(error) => (None, Some(error.to_string())),
        };

        let fallback: Option<Box<dyn AtmosphereModel>> = match policy {
            AtmosphereFallbackPolicy::Forbidden => None,
            AtmosphereFallbackPolicy::UseExponential(config) => {
                Some(Box::new(ExponentialAtmosphere::try_new(config)?))
            }
        };

        Ok(Self {
            requested,
            primary,
            primary_initialization_failure,
            fallback,
        })
    }

    fn fallback_sample(
        &self,
        reason: String,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        let Some(fallback) = &self.fallback else {
            return Err(AtmosphereError::FallbackForbidden {
                requested: self.requested,
                message: reason,
            });
        };
        let sample = fallback.density_sample(t, altitude_km, lat_rad, lon_rad)?;
        DensitySample::with_provenance(
            sample.density_kg_m3(),
            DensityProvenance::Fallback {
                requested: self.requested,
                source: sample.provenance().source(),
                reason,
            },
        )
    }
}

impl AtmosphereModel for FallbackAtmosphere {
    fn source(&self) -> DensitySource {
        self.requested
    }

    fn density_sample(
        &self,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        if let Some(primary) = &self.primary {
            match primary.density_sample(t, altitude_km, lat_rad, lon_rad) {
                Ok(sample) => return Ok(sample),
                Err(error) => {
                    return self.fallback_sample(
                        error.to_string(),
                        t,
                        altitude_km,
                        lat_rad,
                        lon_rad,
                    );
                }
            }
        }

        self.fallback_sample(
            self.primary_initialization_failure
                .clone()
                .unwrap_or_else(|| {
                    format!("primary atmosphere '{}' is unavailable", self.requested)
                }),
            t,
            altitude_km,
            lat_rad,
            lon_rad,
        )
    }
}
