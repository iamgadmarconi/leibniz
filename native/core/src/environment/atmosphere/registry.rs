use super::{
    exponential,
    models::{AtmosphereConfig, AtmosphereError, AtmosphereModel},
    nrlmsis21_model,
};

pub(crate) struct AtmosphereDescriptor {
    pub id: &'static str,
    pub matches: fn(&AtmosphereConfig) -> bool,
    pub build: fn(AtmosphereConfig) -> Result<Box<dyn AtmosphereModel>, AtmosphereError>,
}

const ATMOSPHERE_DESCRIPTORS: [AtmosphereDescriptor; 2] =
    [exponential::descriptor(), nrlmsis21_model::descriptor()];

pub(crate) fn supported_ids() -> Vec<&'static str> {
    ATMOSPHERE_DESCRIPTORS
        .iter()
        .map(|descriptor| descriptor.id)
        .collect()
}

pub(crate) fn descriptor_for(config: &AtmosphereConfig) -> Option<&'static AtmosphereDescriptor> {
    ATMOSPHERE_DESCRIPTORS
        .iter()
        .find(|descriptor| (descriptor.matches)(config))
}

pub fn build_atmosphere(
    config: AtmosphereConfig,
) -> Result<Box<dyn AtmosphereModel>, AtmosphereError> {
    let descriptor = descriptor_for(&config).ok_or_else(|| {
        AtmosphereError::InvalidConfiguration(format!(
            "no registered atmosphere descriptor matched config: {config:?}; registered ids: {}",
            supported_ids().join(", ")
        ))
    })?;
    (descriptor.build)(config)
}

#[cfg(test)]
mod tests {
    use super::descriptor_for;
    use crate::environment::atmosphere::AtmosphereConfig;

    #[test]
    fn exponential_config_resolves_to_descriptor() {
        let config = AtmosphereConfig::exponential(1.225, 0.0, 8.5);
        let descriptor = descriptor_for(&config).expect("exponential descriptor should resolve");
        assert_eq!(descriptor.id, "exponential");
    }
}
