use super::models::{AtmosphereConfig, AtmosphereModel};
use super::registry;

pub struct AtmosphereService;

impl AtmosphereService {
    pub fn build(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
        registry::build(config)
    }
}

pub fn build_atmosphere(config: AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, String> {
    AtmosphereService::build(config)
}
