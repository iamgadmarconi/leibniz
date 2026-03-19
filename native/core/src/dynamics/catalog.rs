use std::sync::Arc;

use crate::errors::LeibnizResult;
use crate::units::GravParam;

use crate::dynamics::context::Cr3bpScaling;
use crate::dynamics::{cr3bp, hamiltonian, n_body, two_body};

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
    pub parse_scalar_params:
        fn(&std::collections::HashMap<String, f64>) -> LeibnizResult<ModelSpec>,
    pub build: fn(&ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>>,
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
pub enum ModelSpec {
    TwoBody {
        mu: GravParam,
    },
    Cr3bp {
        mu: GravParam,
        scaling: Option<Cr3bpScaling>,
    },
    NBody {
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
    },
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
}

impl ModelSpec {
    pub fn id(&self) -> ModelId {
        match self {
            Self::TwoBody { .. } => ModelId::TwoBody,
            Self::Cr3bp { .. } => ModelId::Cr3bp,
            Self::NBody { .. } => ModelId::NBody,
            Self::Hamiltonian { .. } => ModelId::Hamiltonian,
        }
    }

    pub fn expected_dim(&self) -> usize {
        ModelFactory::descriptor(self.id()).dim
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

    pub fn from_id_and_params(
        model_id: &str,
        params: &std::collections::HashMap<String, f64>,
    ) -> LeibnizResult<ModelSpec> {
        let id = ModelId::parse(model_id).ok_or_else(|| {
            crate::errors::LeibnizError::model_config(format!("unknown model id: '{model_id}'"))
        })?;
        (Self::descriptor(id).parse_scalar_params)(params)
    }

    pub fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
        (Self::descriptor(spec.id()).build)(spec)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{ModelFactory, ModelId, ModelInputKind, ModelSpec};
    use crate::polynomial::algebra::C64;
    use crate::polynomial::{IndexTables, PolynomialSystem, ops};
    use crate::units::GravParam;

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
            ModelSpec::TwoBody { mu: GravParam::new(398600.4418) },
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
            mus: vec![1.0, 0.1],
            positions: Arc::<[f64]>::from(vec![
                0.0, 0.0, 0.0, 1.0, 0.0, 0.0, //
                1.0, 0.0, 0.0, 2.0, 0.0, 0.0,
            ]),
            sample_times: Arc::<[f64]>::from(vec![0.0, 1.0]),
        })
        .expect("n-body spec should build");
        assert_eq!(model.dim(), 6);
    }

    #[test]
    fn scalar_param_factory_parses_optional_cr3bp_scaling() {
        let params = std::collections::HashMap::from([
            ("mu".to_string(), 0.0121505856),
            ("l_star".to_string(), 384400.0),
            ("t_star".to_string(), 375200.0),
        ]);
        let spec = ModelFactory::from_id_and_params("cr3bp", &params).expect("spec should parse");
        match spec {
            ModelSpec::Cr3bp {
                scaling: Some(scale),
                ..
            } => {
                assert_eq!(scale.l_star, 384400.0);
                assert_eq!(scale.t_star, 375200.0);
            }
            _ => panic!("expected cr3bp scaling"),
        }
    }

    #[test]
    fn hamiltonian_scalar_param_factory_rejects_scalar_construction() {
        let err =
            ModelFactory::from_id_and_params("hamiltonian", &std::collections::HashMap::new())
                .expect_err("hamiltonian scalar parse should fail");
        assert!(err.to_string().contains("typed polynomial Jacobian inputs"));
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
