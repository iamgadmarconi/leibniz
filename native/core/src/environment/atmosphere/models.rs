use std::sync::Arc;

use crate::{
    environment::atmosphere::nrlmsis21::SpaceWeather,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum UTF-8 bytes retained in one density-fallback provenance reason.
/// Diagnostic histories repeat this value per sampled force/torque term, so
/// the source boundary must cap it before histories are built.
pub const MAX_DENSITY_PROVENANCE_REASON_BYTES: usize = 512;

/// Stable identifier for the model that produced an atmospheric density.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DensitySource {
    Exponential,
    Nrlmsis21,
    Other(&'static str),
}

impl DensitySource {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Exponential => "exponential",
            Self::Nrlmsis21 => "nrlmsis21",
            Self::Other(id) => id,
        }
    }
}

impl std::fmt::Display for DensitySource {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// Records whether a density came from the requested model or an explicitly
/// selected fallback.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DensityProvenance {
    Primary {
        source: DensitySource,
    },
    Fallback {
        requested: DensitySource,
        source: DensitySource,
        reason: String,
    },
}

impl DensityProvenance {
    pub const fn source(&self) -> DensitySource {
        match self {
            Self::Primary { source } | Self::Fallback { source, .. } => *source,
        }
    }

    pub const fn is_fallback(&self) -> bool {
        matches!(self, Self::Fallback { .. })
    }

    /// Normalize owned fallback text to the canonical retained byte ceiling.
    pub fn into_bounded(self) -> Self {
        match self {
            Self::Fallback {
                requested,
                source,
                mut reason,
            } => {
                if reason.len() > MAX_DENSITY_PROVENANCE_REASON_BYTES {
                    let mut boundary = MAX_DENSITY_PROVENANCE_REASON_BYTES;
                    while !reason.is_char_boundary(boundary) {
                        boundary -= 1;
                    }
                    reason.truncate(boundary);
                }
                Self::Fallback {
                    requested,
                    source,
                    reason,
                }
            }
            primary => primary,
        }
    }
}

impl std::fmt::Display for DensityProvenance {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Primary { source } => write!(formatter, "primary:{source}"),
            Self::Fallback {
                requested,
                source,
                reason,
            } => write!(formatter, "fallback:{requested}->{source}: {reason}"),
        }
    }
}

/// Validated atmospheric density and its production provenance.
///
/// Zero is valid: model failure is represented by [`AtmosphereError`], never
/// by a sentinel density.
#[derive(Debug, Clone, PartialEq)]
pub struct DensitySample {
    density_kg_m3: f64,
    provenance: DensityProvenance,
}

impl DensitySample {
    pub fn primary(density_kg_m3: f64, source: DensitySource) -> Result<Self, AtmosphereError> {
        Self::with_provenance(density_kg_m3, DensityProvenance::Primary { source })
    }

    pub fn with_provenance(
        density_kg_m3: f64,
        provenance: DensityProvenance,
    ) -> Result<Self, AtmosphereError> {
        if !density_kg_m3.is_finite() || density_kg_m3 < 0.0 {
            return Err(AtmosphereError::InvalidDensity {
                model: provenance.source(),
                density_kg_m3,
            });
        }
        Ok(Self {
            density_kg_m3,
            provenance: provenance.into_bounded(),
        })
    }

    pub const fn density_kg_m3(&self) -> f64 {
        self.density_kg_m3
    }

    pub const fn provenance(&self) -> &DensityProvenance {
        &self.provenance
    }
}

/// Typed atmosphere failure; a valid vacuum sample is never represented by
/// this error.
#[derive(Debug, thiserror::Error)]
pub enum AtmosphereError {
    #[error("atmosphere configuration is invalid: {0}")]
    InvalidConfiguration(String),
    #[error("atmosphere input '{field}' must be finite (got {value})")]
    InvalidInput { field: &'static str, value: f64 },
    #[error("atmosphere model '{model}' returned invalid density {density_kg_m3}")]
    InvalidDensity {
        model: DensitySource,
        density_kg_m3: f64,
    },
    #[error("atmosphere model '{model}' failed: {message}")]
    ModelFailure {
        model: DensitySource,
        message: String,
    },
    #[error("atmosphere fallback for '{requested}' is forbidden: {message}")]
    FallbackForbidden {
        requested: DensitySource,
        message: String,
    },
}

impl AtmosphereError {
    pub fn model_failure(source: DensitySource, message: impl Into<String>) -> Self {
        Self::ModelFailure {
            model: source,
            message: message.into(),
        }
    }
}

pub trait AtmosphereModel: Send + Sync {
    fn source(&self) -> DensitySource;

    fn density_sample(
        &self,
        t: f64,
        altitude_km: f64,
        lat_rad: f64,
        lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError>;
}

pub const WEATHER_AP_STRIDE: usize = 7;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExponentialAtmosphereConfig {
    pub rho0: f64,
    pub h0: f64,
    pub scale_height: f64,
}

/// Runtime fallback decision selected by the application boundary.
#[derive(Debug, Clone, PartialEq)]
pub enum AtmosphereFallbackPolicy {
    Forbidden,
    UseExponential(ExponentialAtmosphereConfig),
}

#[derive(Debug, Clone)]
pub struct Nrlmsis21Config {
    epoch_day: f64,
    epoch_utsec: f64,
    weather: SpaceWeather,
    fallback_policy: AtmosphereFallbackPolicy,
}

pub fn normalize_atmosphere_name(name: &str) -> String {
    name.trim().to_ascii_lowercase()
}

pub fn validate_weather_series(
    sample_times: &[f64],
    f107: &[f64],
    f107a: &[f64],
    ap_flat: &[f64],
) -> LeibnizResult<()> {
    SpaceWeather::time_series(
        Arc::from(sample_times),
        Arc::from(f107),
        Arc::from(f107a),
        Arc::from(ap_flat),
    )
    .map(|_| ())
    .map_err(|error| LeibnizError::validation(error.to_string()))
}

impl Nrlmsis21Config {
    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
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
        fallback_policy: AtmosphereFallbackPolicy,
    ) -> LeibnizResult<Self> {
        if !epoch_day.is_finite() || !(1.0..=366.0).contains(&epoch_day) {
            return Err(LeibnizError::validation(format!(
                "NRLMSIS epoch_day must be finite and in [1, 366] (got {epoch_day})"
            )));
        }
        if !epoch_utsec.is_finite() || !(0.0..86_400.0).contains(&epoch_utsec) {
            return Err(LeibnizError::validation(format!(
                "NRLMSIS epoch_utsec must be finite and in [0, 86400) (got {epoch_utsec})"
            )));
        }

        let constant_weather =
            SpaceWeather::constant(f107, f107a, ap_history.unwrap_or([ap; WEATHER_AP_STRIDE]))
                .map_err(|error| LeibnizError::validation(error.to_string()))?;
        let weather = match (
            weather_sample_times.as_deref(),
            f107_series.as_deref(),
            f107a_series.as_deref(),
            ap_series_flat.as_deref(),
        ) {
            (Some(sample_times), Some(f107_series), Some(f107a_series), Some(ap_series_flat)) => {
                SpaceWeather::time_series(
                    Arc::from(sample_times),
                    Arc::from(f107_series),
                    Arc::from(f107a_series),
                    Arc::from(ap_series_flat),
                )
                .map_err(|error| LeibnizError::validation(error.to_string()))?
            }
            (None, None, None, None) => constant_weather,
            _ => {
                return Err(LeibnizError::validation(
                    "weather_sample_times, f107_series, f107a_series, and ap_series_flat must all be provided together",
                ));
            }
        };

        Ok(Self {
            epoch_day,
            epoch_utsec,
            weather,
            fallback_policy,
        })
    }

    pub const fn epoch_day(&self) -> f64 {
        self.epoch_day
    }

    pub const fn epoch_utsec(&self) -> f64 {
        self.epoch_utsec
    }

    pub const fn weather(&self) -> &SpaceWeather {
        &self.weather
    }

    pub const fn fallback_policy(&self) -> &AtmosphereFallbackPolicy {
        &self.fallback_policy
    }

    pub(crate) fn structurally_eq(&self, other: &Self) -> bool {
        self.epoch_day.to_bits() == other.epoch_day.to_bits()
            && self.epoch_utsec.to_bits() == other.epoch_utsec.to_bits()
            && self.weather.structurally_eq(&other.weather)
            && self.fallback_policy == other.fallback_policy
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

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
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
        fallback_policy: AtmosphereFallbackPolicy,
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
            fallback_policy,
        )?))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        AtmosphereFallbackPolicy, DensityProvenance, DensitySample, DensitySource,
        MAX_DENSITY_PROVENANCE_REASON_BYTES, Nrlmsis21Config,
    };

    #[test]
    fn density_provenance_reason_is_bounded_on_the_sample_boundary() {
        let reason = format!("{}é", "x".repeat(MAX_DENSITY_PROVENANCE_REASON_BYTES));
        let sample = DensitySample::with_provenance(
            1.0,
            DensityProvenance::Fallback {
                requested: DensitySource::Nrlmsis21,
                source: DensitySource::Exponential,
                reason,
            },
        )
        .expect("finite density should produce a bounded provenance sample");
        let DensityProvenance::Fallback { reason, .. } = sample.provenance() else {
            panic!("expected fallback provenance");
        };
        assert_eq!(reason.len(), MAX_DENSITY_PROVENANCE_REASON_BYTES);
        assert!(reason.is_char_boundary(reason.len()));
    }

    #[test]
    fn nrlmsis_config_cannot_bypass_weather_invariants() {
        let invalid_constant = Nrlmsis21Config::from_inputs(
            f64::NAN,
            150.0,
            4.0,
            None,
            1.0,
            0.0,
            None,
            None,
            None,
            None,
            AtmosphereFallbackPolicy::Forbidden,
        );
        assert!(invalid_constant.is_err());

        let incomplete_series = Nrlmsis21Config::from_inputs(
            150.0,
            150.0,
            4.0,
            None,
            1.0,
            0.0,
            Some(Arc::from([0.0, 1.0])),
            Some(Arc::from([150.0, 151.0])),
            None,
            Some(Arc::from([4.0; 14])),
            AtmosphereFallbackPolicy::Forbidden,
        );
        assert!(incomplete_series.is_err());

        let invalid_series = Nrlmsis21Config::from_inputs(
            150.0,
            150.0,
            4.0,
            None,
            1.0,
            0.0,
            Some(Arc::from([0.0, 1.0])),
            Some(Arc::from([150.0, f64::INFINITY])),
            Some(Arc::from([150.0, 151.0])),
            Some(Arc::from([4.0; 14])),
            AtmosphereFallbackPolicy::Forbidden,
        );
        assert!(invalid_series.is_err());

        let production = include_str!("models.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production source");
        for mutable_field in [
            "pub f107:",
            "pub f107a:",
            "pub ap:",
            "pub weather_sample_times:",
            "pub f107_series:",
            "pub f107a_series:",
            "pub ap_series_flat:",
        ] {
            assert!(
                !production.contains(mutable_field),
                "NRLMSIS weather state must remain private: {mutable_field}"
            );
        }
    }
}
