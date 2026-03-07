pub mod models;
pub mod nrlmsis21_ffi;
#[path = "nrlmsis2.1/mod.rs"]
pub mod nrlmsis21;
pub use nrlmsis21 as nrlmsis2_1;

pub use models::{
    AtmosphereConfig, AtmosphereModel, ExponentialAtmosphere, ExponentialAtmosphereConfig,
    Nrlmsis21Atmosphere, Nrlmsis21Config,
};
