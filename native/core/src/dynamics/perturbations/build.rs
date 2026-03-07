use crate::dynamics::providers::ProviderRuntimeSet;
use crate::errors::{LeibnizError, LeibnizResult};

use super::config::PerturbationConfig;
use super::{Perturbation, registry};

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let descriptor = registry::descriptor(config.kind());
    if let Some(missing) = descriptor
        .required_providers
        .iter()
        .copied()
        .find(|key| !providers.contains(*key))
    {
        return Err(LeibnizError::ValueError(format!(
            "{} perturbation requires '{}' provider",
            descriptor.id,
            missing.as_str()
        )));
    }

    (descriptor.build)(config, providers)
}

pub(crate) fn build_many(
    configs: &[PerturbationConfig],
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Vec<Box<dyn Perturbation>>> {
    configs
        .iter()
        .cloned()
        .map(|config| build(config, providers))
        .collect()
}
