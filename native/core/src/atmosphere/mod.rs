pub mod factory;
pub mod models;
pub mod nrlmsis21;
pub mod nrlmsis21_ffi;

pub use factory::build_atmosphere;
pub use models::{
    AtmosphereConfig, AtmosphereModel, ExponentialAtmosphereConfig, Nrlmsis21Config,
    WEATHER_AP_STRIDE, normalize_atmosphere_name, validate_weather_series,
};
