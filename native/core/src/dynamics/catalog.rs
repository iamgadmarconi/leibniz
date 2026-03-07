use std::sync::Arc;

use crate::errors::LeibnizResult;

use crate::dynamics::context::Cr3bpScaling;
use crate::dynamics::{cr3bp, n_body, two_body};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelId {
    TwoBody,
    Cr3bp,
    NBody,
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
}

impl ModelInputKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ScalarParams => "scalar_params",
            Self::SampledEphemeris => "sampled_ephemeris",
        }
    }
}

#[derive(Debug, Clone)]
pub enum ModelSpec {
    TwoBody {
        mu: f64,
    },
    Cr3bp {
        mu: f64,
        scaling: Option<Cr3bpScaling>,
    },
    NBody {
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
    },
}

impl ModelSpec {
    pub fn id(&self) -> ModelId {
        match self {
            Self::TwoBody { .. } => ModelId::TwoBody,
            Self::Cr3bp { .. } => ModelId::Cr3bp,
            Self::NBody { .. } => ModelId::NBody,
        }
    }

    pub fn expected_dim(&self) -> usize {
        ModelFactory::descriptor(self.id()).dim
    }
}

pub struct ModelFactory;

impl ModelFactory {
    fn registry() -> &'static [ModelDescriptor] {
        const MODEL_DESCRIPTORS: [ModelDescriptor; 3] = [
            two_body::descriptor(),
            cr3bp::descriptor(),
            n_body::descriptor(),
        ];
        &MODEL_DESCRIPTORS
    }

    pub fn descriptors() -> Vec<ModelDescriptor> {
        Self::registry().to_vec()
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

    #[test]
    fn descriptors_cover_all_model_variants() {
        let descriptors = ModelFactory::descriptors();
        let ids = descriptors.iter().map(|desc| desc.id).collect::<Vec<_>>();
        assert!(ids.contains(&ModelId::TwoBody));
        assert!(ids.contains(&ModelId::Cr3bp));
        assert!(ids.contains(&ModelId::NBody));
        assert_eq!(ModelFactory::descriptor(ModelId::NBody).dim, 6);
        assert_eq!(
            ModelFactory::descriptor(ModelId::NBody).input_kind,
            ModelInputKind::SampledEphemeris
        );
        assert_eq!(
            descriptors
                .into_iter()
                .find(|desc| desc.id == ModelId::Cr3bp)
                .expect("cr3bp descriptor should exist")
                .input_kind,
            ModelInputKind::ScalarParams
        );
    }

    #[test]
    fn builds_all_constructible_model_specs() {
        let specs = [
            ModelSpec::TwoBody { mu: 398600.4418 },
            ModelSpec::Cr3bp {
                mu: 0.0121505856,
                scaling: None,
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
}
