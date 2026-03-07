pub mod models;
pub mod nrlmsis21;
pub mod nrlmsis21_ffi;
pub mod service;

pub use models::{
    AtmosphereConfig, AtmosphereModel, ExponentialAtmosphereConfig, Nrlmsis21Config,
    WEATHER_AP_STRIDE, normalize_atmosphere_name, validate_weather_series,
};
pub use service::{AtmosphereService, build_atmosphere};
