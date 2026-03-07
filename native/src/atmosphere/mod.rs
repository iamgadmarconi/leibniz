pub mod factory;
pub mod models;
pub mod nrlmsis21_ffi;
pub mod nrlmsis21;

pub use factory::{Nrlmsis21Atmosphere, build_atmosphere};
pub use models::{
    AtmosphereConfig, AtmosphereModel, ExponentialAtmosphere, ExponentialAtmosphereConfig, Nrlmsis21Config,
};
