pub mod exponential;
mod fallback;
pub mod models;
pub mod nrlmsis21;
pub mod nrlmsis21_ffi;
mod nrlmsis21_model;
mod registry;

pub use fallback::FallbackAtmosphere;
pub use models::{
    AtmosphereConfig, AtmosphereError, AtmosphereFallbackPolicy, AtmosphereModel,
    DensityProvenance, DensitySample, DensitySource, ExponentialAtmosphereConfig,
    MAX_DENSITY_PROVENANCE_REASON_BYTES, Nrlmsis21Config, WEATHER_AP_STRIDE,
    normalize_atmosphere_name, validate_weather_series,
};
pub use registry::build_atmosphere;
