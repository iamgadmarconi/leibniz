use super::{
    Perturbation,
    config::{PerturbationConfig, PerturbationKind},
    drag, gravity, gravity_egm2008, srp,
};
use crate::{dynamics::dynamics::providers::ResolvedEnvironment, runtime::errors::LeibnizResult};

pub(crate) struct PerturbationDescriptor {
    pub kind: PerturbationKind,
    pub id: &'static str,
    pub build: fn(PerturbationConfig, &ResolvedEnvironment) -> LeibnizResult<Box<dyn Perturbation>>,
}

const PERTURBATION_DESCRIPTORS: [PerturbationDescriptor; 4] = [
    gravity::zonal_harmonics_descriptor(),
    gravity_egm2008::descriptor(),
    drag::descriptor(),
    srp::descriptor(),
];

pub(crate) fn descriptors() -> &'static [PerturbationDescriptor] {
    &PERTURBATION_DESCRIPTORS
}

pub(crate) fn descriptor(kind: PerturbationKind) -> &'static PerturbationDescriptor {
    descriptors()
        .iter()
        .find(|descriptor| descriptor.kind == kind)
        .expect("perturbation descriptor must exist for every kind")
}

pub(crate) fn supported_ids() -> Vec<&'static str> {
    descriptors()
        .iter()
        .map(|descriptor| descriptor.id)
        .collect()
}

pub(crate) fn parse_kind(value: &str) -> Option<PerturbationKind> {
    let normalized = value.trim().to_ascii_lowercase();
    descriptors()
        .iter()
        .find(|descriptor| descriptor.id == normalized)
        .map(|descriptor| descriptor.kind)
}

#[cfg(test)]
mod tests {
    use super::{descriptors, supported_ids};
    use crate::{
        dynamics::dynamics::{
            perturbations::{Perturbation, config::PerturbationConfig},
            providers::ResolvedEnvironment,
        },
        runtime::errors::LeibnizResult,
    };

    fn assert_resolved_environment_builder(
        build: fn(PerturbationConfig, &ResolvedEnvironment) -> LeibnizResult<Box<dyn Perturbation>>,
    ) {
        let _ = build;
    }

    #[test]
    fn supported_ids_are_descriptor_driven() {
        assert_eq!(
            descriptors()
                .iter()
                .map(|descriptor| descriptor.id)
                .collect::<Vec<_>>(),
            supported_ids()
        );
    }

    #[test]
    fn descriptor_builders_consume_resolved_environment() {
        for descriptor in descriptors() {
            assert_resolved_environment_builder(descriptor.build);
        }
    }
}
