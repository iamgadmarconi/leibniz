use std::{collections::HashMap, sync::Arc};

use crate::{
    dynamics::{TypedDynamicsAdapter, context::Cr3bpScaling, cr3bp, hamiltonian, n_body, two_body},
    errors::LeibnizResult,
    units::GravParam,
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
        ModelFactory::descriptor(self).id.as_registered_str()
    }

    pub fn parse(value: &str) -> Option<Self> {
        ModelFactory::descriptors()
            .iter()
            .find(|descriptor| descriptor.id.as_registered_str() == value)
            .map(|descriptor| descriptor.id)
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
    pub(crate) build: fn(&ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>>,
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

#[derive(Debug, Clone)]
pub(crate) enum ModelSpec {
    TwoBody {
        mu: GravParam,
    },
    Cr3bp {
        mu: GravParam,
        scaling: Option<Cr3bpScaling>,
    },
    NBody {
        central_mu: f64,
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
    },
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
    Custom {
        equations: Vec<String>,
        constants: HashMap<String, f64>,
    },
}

impl ModelSpec {
    pub fn id(&self) -> ModelId {
        match self {
            Self::TwoBody { .. } => ModelId::TwoBody,
            Self::Cr3bp { .. } => ModelId::Cr3bp,
            Self::NBody { .. } => ModelId::NBody,
            Self::Hamiltonian { .. } => ModelId::Hamiltonian,
            Self::Custom { .. } => {
                panic!("custom model specs do not have a registered model id")
            }
        }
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
        Self::registry()
            .iter()
            .find(|desc| desc.id == id)
            .expect("descriptor must exist for known model id")
    }

    pub(crate) fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
        match spec {
            ModelSpec::TwoBody { .. } => Ok(Box::new(TypedDynamicsAdapter::new(
                two_body::from_spec(spec)?,
            ))),
            ModelSpec::Cr3bp { .. } => {
                Ok(Box::new(TypedDynamicsAdapter::new(cr3bp::from_spec(spec)?)))
            }
            ModelSpec::NBody { .. } => Ok(Box::new(TypedDynamicsAdapter::new(n_body::from_spec(
                spec,
            )?))),
            ModelSpec::Custom { .. } => Err(crate::errors::LeibnizError::model_config(
                "custom model specs must be prepared through native dynamics preparation",
            )),
            ModelSpec::Hamiltonian { .. } => (Self::descriptor(spec.id()).build)(spec),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{ModelFactory, ModelId, ModelInputKind, ModelSpec};
    use crate::{
        polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        units::GravParam,
    };

    #[test]
    fn descriptors_cover_all_model_variants() {
        let descriptors = ModelFactory::descriptors();
        let ids = descriptors.iter().map(|desc| desc.id).collect::<Vec<_>>();
        assert!(ids.contains(&ModelId::TwoBody));
        assert!(ids.contains(&ModelId::Cr3bp));
        assert!(ids.contains(&ModelId::NBody));
        assert!(ids.contains(&ModelId::Hamiltonian));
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
    }

    #[test]
    fn builds_all_constructible_model_specs() {
        let specs = [
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            ModelSpec::Cr3bp {
                mu: GravParam::new(0.0121505856),
                scaling: None,
            },
            ModelSpec::Hamiltonian {
                jac_h: harmonic_oscillator_system().jac_h,
                clmo: harmonic_oscillator_system().clmo,
            },
        ];
        for spec in specs {
            let model = ModelFactory::build(&spec).expect("model should build");
            assert_eq!(model.dim(), 6);
        }
    }

    #[test]
    fn nbody_is_first_class_model_spec() {
        let model = ModelFactory::build(&ModelSpec::NBody {
            central_mu: 398600.4418,
            mus: vec![4902.8],
            positions: Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 385000.0, 1000.0, 0.0]),
            sample_times: Arc::<[f64]>::from(vec![0.0, 1.0]),
        })
        .expect("n-body spec should build");
        assert_eq!(model.dim(), 6);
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
