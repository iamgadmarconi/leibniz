use super::{Perturbation, config::PerturbationConfig, registry};
use crate::{dynamics::providers::ResolvedEnvironment, errors::LeibnizResult};

pub(crate) fn build(
    config: PerturbationConfig,
    env: &ResolvedEnvironment,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let descriptor = registry::descriptor(config.kind());
    (descriptor.build)(config, env)
}

pub(crate) fn build_many(
    configs: &[PerturbationConfig],
    env: &ResolvedEnvironment,
) -> LeibnizResult<Vec<Box<dyn Perturbation>>> {
    configs
        .iter()
        .cloned()
        .map(|config| build(config, env))
        .collect()
}
