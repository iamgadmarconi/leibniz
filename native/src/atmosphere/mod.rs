pub mod factory;
pub mod models;
pub mod nrlmsis21_ffi;
#[path = "nrlmsis2.1/mod.rs"]
pub mod nrlmsis21;
pub use nrlmsis21 as nrlmsis2_1;

pub use factory::{Nrlmsis21Atmosphere, build_atmosphere};
pub use models::{
    AtmosphereConfig, AtmosphereModel, ExponentialAtmosphere, ExponentialAtmosphereConfig, Nrlmsis21Config,
};
