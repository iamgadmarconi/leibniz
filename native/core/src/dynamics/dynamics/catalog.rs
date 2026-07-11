use std::sync::Arc;

use crate::{
    dynamics::dynamics::{
        Cr3bpScaling, TypedDynamicsAdapter, cr3bp, hamiltonian, n_body, two_body,
    },
    runtime::{
        errors::LeibnizResult,
        units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
    },
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelId {
    TwoBody,
    Cr3bp,
    NBody,
    Hamiltonian,
}

impl ModelId {
    pub fn as_str(self) -> &'static str {
        self.as_registered_str()
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "two_body" => Some(Self::TwoBody),
            "cr3bp" => Some(Self::Cr3bp),
            "n_body" => Some(Self::NBody),
            "hamiltonian" => Some(Self::Hamiltonian),
            _ => None,
        }
    }

    const fn as_registered_str(self) -> &'static str {
        match self {
            Self::TwoBody => "two_body",
            Self::Cr3bp => "cr3bp",
            Self::NBody => "n_body",
            Self::Hamiltonian => "hamiltonian",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ModelDescriptor {
    pub id: ModelId,
    pub display_name: &'static str,
    pub dim: usize,
    pub param_names: &'static [&'static str],
    pub state_names: &'static [&'static str],
    pub description: &'static str,
    pub input_kind: ModelInputKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelInputKind {
    ScalarParams,
    SampledEphemeris,
    HamiltonianPolynomial,
}

impl ModelInputKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ScalarParams => "scalar_params",
            Self::SampledEphemeris => "sampled_ephemeris",
            Self::HamiltonianPolynomial => "hamiltonian_polynomial",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum ModelSpec {
    TwoBody {
        mu: GravitationalParameterKm3S2,
    },
    Cr3bp {
        mu: Cr3bpMassRatio,
        scaling: Option<Cr3bpScaling>,
    },
    Cr3bpVariational {
        mu: Cr3bpMassRatio,
    },
    NBody {
        central_mu: f64,
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        sample_times: Arc<[f64]>,
    },
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
}

enum BuiltRuntimeModel {
    TwoBody(two_body::TwoBody),
    Cr3bp(cr3bp::Cr3bp),
    Cr3bpVariational(cr3bp::Cr3bpVariational),
    NBody(n_body::NBody),
    Hamiltonian(hamiltonian::HamiltonianModel),
}

impl BuiltRuntimeModel {
    fn into_runtime(self) -> Box<dyn super::PropagationDynamics> {
        match self {
            Self::TwoBody(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Cr3bp(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Cr3bpVariational(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::NBody(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Hamiltonian(model) => Box::new(TypedDynamicsAdapter::new(model)),
        }
    }

    fn into_runtime_sync(self) -> Box<dyn super::PropagationDynamics + Sync> {
        match self {
            Self::TwoBody(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Cr3bp(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Cr3bpVariational(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::NBody(model) => Box::new(TypedDynamicsAdapter::new(model)),
            Self::Hamiltonian(model) => Box::new(TypedDynamicsAdapter::new(model)),
        }
    }
}

fn build_registered_model(spec: &ModelSpec) -> LeibnizResult<BuiltRuntimeModel> {
    match spec {
        ModelSpec::TwoBody { .. } => Ok(BuiltRuntimeModel::TwoBody(two_body::from_spec(spec)?)),
        ModelSpec::Cr3bp { .. } => Ok(BuiltRuntimeModel::Cr3bp(cr3bp::from_spec(spec)?)),
        ModelSpec::Cr3bpVariational { .. } => Ok(BuiltRuntimeModel::Cr3bpVariational(
            cr3bp::variational_from_spec(spec)?,
        )),
        ModelSpec::NBody { .. } => Ok(BuiltRuntimeModel::NBody(n_body::from_spec(spec)?)),
        ModelSpec::Hamiltonian { .. } => Ok(BuiltRuntimeModel::Hamiltonian(
            hamiltonian::from_spec(spec)?,
        )),
    }
}

pub struct ModelFactory;

impl ModelFactory {
    fn registry() -> &'static [ModelDescriptor] {
        const MODEL_DESCRIPTORS: [ModelDescriptor; 4] = [
            two_body::descriptor(),
            cr3bp::descriptor(),
            n_body::descriptor(),
            hamiltonian::descriptor(),
        ];
        &MODEL_DESCRIPTORS
    }

    pub fn descriptors() -> &'static [ModelDescriptor] {
        Self::registry()
    }

    pub fn descriptor(id: ModelId) -> &'static ModelDescriptor {
        Self::descriptors()
            .iter()
            .find(|desc| desc.id == id)
            .expect("descriptor must exist for known model id")
    }

    pub(crate) fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
        Ok(build_registered_model(spec)?.into_runtime())
    }

    pub(crate) fn build_sync(
        spec: &ModelSpec,
    ) -> LeibnizResult<Box<dyn super::PropagationDynamics + Sync>> {
        Ok(build_registered_model(spec)?.into_runtime_sync())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{ModelFactory, ModelId, ModelInputKind, ModelSpec};
    use crate::{
        dynamics::dynamics::registered_model_spec,
        math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        runtime::units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    #[test]
    fn descriptors_cover_only_first_class_public_model_families() {
        let descriptors = ModelFactory::descriptors();
        let ids = descriptors
            .iter()
            .map(|desc| desc.id.as_str())
            .collect::<Vec<_>>();
        assert_eq!(ids, vec!["two_body", "cr3bp", "n_body", "hamiltonian"]);
        assert_eq!(ModelFactory::descriptor(ModelId::NBody).dim, 6);
        assert_eq!(
            ModelFactory::descriptor(ModelId::NBody).input_kind,
            ModelInputKind::SampledEphemeris
        );
        assert_eq!(
            ModelFactory::descriptor(ModelId::Hamiltonian).input_kind,
            ModelInputKind::HamiltonianPolynomial
        );
        assert_eq!(
            descriptors
                .iter()
                .find(|desc| desc.id == ModelId::Cr3bp)
                .expect("cr3bp descriptor should exist")
                .input_kind,
            ModelInputKind::ScalarParams
        );
        assert_eq!(ModelId::parse("cr3bp_variational"), None);
    }

    #[test]
    fn builds_all_constructible_model_specs() {
        let (jac_h, clmo) = harmonic_oscillator_system().into_runtime_parts();
        let specs = [
            (
                ModelSpec::TwoBody {
                    mu: grav(398600.4418),
                },
                6,
            ),
            (
                ModelSpec::Cr3bp {
                    mu: ratio(0.0121505856),
                    scaling: None,
                },
                6,
            ),
            (
                ModelSpec::Cr3bpVariational {
                    mu: ratio(0.0121505856),
                },
                42,
            ),
            (ModelSpec::Hamiltonian { jac_h, clmo }, 6),
        ];
        for (spec, expected_dim) in specs {
            let model = ModelFactory::build(&spec).expect("model should build");
            assert_eq!(model.dim(), expected_dim);
        }
    }

    #[test]
    fn build_sync_supports_first_class_and_internal_model_specs() {
        let (jac_h, clmo) = harmonic_oscillator_system().into_runtime_parts();
        let specs = [
            (
                ModelSpec::TwoBody {
                    mu: grav(398600.4418),
                },
                6,
            ),
            (
                ModelSpec::Cr3bp {
                    mu: ratio(0.0121505856),
                    scaling: None,
                },
                6,
            ),
            (
                ModelSpec::Cr3bpVariational {
                    mu: ratio(0.0121505856),
                },
                42,
            ),
            (ModelSpec::Hamiltonian { jac_h, clmo }, 6),
        ];

        for (spec, expected_dim) in specs {
            let model = ModelFactory::build_sync(&spec).expect("sync model should build");
            assert_eq!(model.dim(), expected_dim);
        }
    }

    #[test]
    fn nbody_is_first_class_model_spec() {
        let model = ModelFactory::build(&ModelSpec::NBody {
            central_mu: 398600.4418,
            mus: vec![4902.8],
            positions: Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 385000.0, 1000.0, 0.0]),
            velocities: Arc::<[f64]>::from(vec![600.0, 1000.0, 0.0, 600.0, 1000.0, 0.0]),
            sample_times: Arc::<[f64]>::from(vec![0.0, 1.0]),
        })
        .expect("n-body spec should build");
        assert_eq!(model.dim(), 6);
    }

    #[test]
    fn factory_built_adapter_preserves_registered_model_identity() {
        let spec = ModelSpec::TwoBody {
            mu: grav(398600.4418),
        };
        let model = ModelFactory::build_sync(&spec).expect("registered model should build");
        let registered = registered_model_spec(model.as_ref())
            .expect("factory adapter should retain its first-class model identity");
        assert!(matches!(registered, ModelSpec::TwoBody { .. }));
    }

    fn harmonic_oscillator_system() -> PolynomialSystem {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        PolynomialSystem::from_poly(&h, &tables, 1e-12).expect("runtime system should be valid")
    }
}
