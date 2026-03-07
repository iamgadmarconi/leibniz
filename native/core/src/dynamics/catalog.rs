use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};

use super::{PropagationDynamics, cr3bp, n_body, two_body};
use crate::dynamics::context::Cr3bpScaling;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelId {
    TwoBody,
    Cr3bp,
    NBody,
}

impl ModelId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::TwoBody => "two_body",
            Self::Cr3bp => "cr3bp",
            Self::NBody => "n_body",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "two_body" => Some(Self::TwoBody),
            "cr3bp" => Some(Self::Cr3bp),
            "n_body" => Some(Self::NBody),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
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

    pub fn from_scalar_params(
        model_id: &str,
        params: &std::collections::HashMap<String, f64>,
    ) -> LeibnizResult<Self> {
        match ModelId::parse(model_id) {
            Some(ModelId::TwoBody) => {
                let mu = *params
                    .get("mu")
                    .ok_or_else(|| LeibnizError::model_config("missing required parameter 'mu'"))?;
                Ok(Self::TwoBody { mu })
            }
            Some(ModelId::Cr3bp) => {
                let mu = *params
                    .get("mu")
                    .ok_or_else(|| LeibnizError::model_config("missing required parameter 'mu'"))?;
                let scaling = match (params.get("l_star"), params.get("t_star")) {
                    (Some(&l_star), Some(&t_star)) => {
                        Some(Cr3bpScaling { l_star, t_star }.validate()?)
                    }
                    (None, None) => None,
                    _ => {
                        return Err(LeibnizError::model_config(
                            "cr3bp scaling requires both 'l_star' and 't_star' when provided",
                        ));
                    }
                };
                Ok(Self::Cr3bp { mu, scaling })
            }
            Some(ModelId::NBody) => Err(LeibnizError::model_config(
                "n_body requires sampled ephemeris arrays and must be constructed from typed inputs",
            )),
            None => Err(LeibnizError::model_config(format!(
                "unknown model id: '{model_id}'"
            ))),
        }
    }

    pub fn from_n_body_inputs(
        mus: Vec<f64>,
        positions: Arc<[f64]>,
        sample_times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        if mus.is_empty() {
            return Err(LeibnizError::model_config(
                "n_body requires at least one body mass parameter",
            ));
        }
        if sample_times.is_empty() {
            return Err(LeibnizError::model_config(
                "n_body sample_times must be non-empty",
            ));
        }
        let expected_len = mus.len() * sample_times.len() * 3;
        if positions.len() != expected_len {
            return Err(LeibnizError::model_config(format!(
                "n_body positions length ({}) != n_bodies * n_samples * 3 ({expected_len})",
                positions.len()
            )));
        }
        Ok(Self::NBody {
            mus,
            positions,
            sample_times,
        })
    }
}

pub struct ModelFactory;

impl ModelFactory {
    fn registry() -> Vec<ModelDescriptor> {
        vec![
            ModelDescriptor {
                id: ModelId::TwoBody,
                display_name: "Two-Body Problem",
                dim: 6,
                param_names: &["mu"],
                state_names: &["x", "y", "z", "vx", "vy", "vz"],
                description: "Keplerian two-body dynamics with gravitational parameter mu",
                input_kind: ModelInputKind::ScalarParams,
            },
            ModelDescriptor {
                id: ModelId::Cr3bp,
                display_name: "Circular Restricted Three-Body Problem",
                dim: 6,
                param_names: &["mu", "l_star", "t_star"],
                state_names: &["x", "y", "z", "vx", "vy", "vz"],
                description: "CR3BP in the rotating frame with optional dimensional scaling for perturbation compatibility",
                input_kind: ModelInputKind::ScalarParams,
            },
            ModelDescriptor {
                id: ModelId::NBody,
                display_name: "N-Body Problem",
                dim: 6,
                param_names: &["body_mus", "body_positions_flat", "sample_times"],
                state_names: &["x", "y", "z", "vx", "vy", "vz"],
                description: "N-body dynamics with interpolated ephemeris.",
                input_kind: ModelInputKind::SampledEphemeris,
            },
        ]
    }

    pub fn descriptors() -> Vec<ModelDescriptor> {
        Self::registry()
    }

    pub fn descriptor(id: ModelId) -> ModelDescriptor {
        Self::registry()
            .into_iter()
            .find(|desc| desc.id == id)
            .expect("descriptor must exist for known model id")
    }

    pub fn from_id_and_params(
        model_id: &str,
        params: &std::collections::HashMap<String, f64>,
    ) -> LeibnizResult<ModelSpec> {
        ModelSpec::from_scalar_params(model_id, params)
    }

    pub fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        match spec {
            ModelSpec::TwoBody { mu } => {
                if !mu.is_finite() || *mu <= 0.0 {
                    return Err(LeibnizError::ValueError(
                        "mu must be finite and positive".into(),
                    ));
                }
                Ok(Box::new(two_body::TwoBody::new(*mu)))
            }
            ModelSpec::Cr3bp { mu, scaling } => {
                if !mu.is_finite() || *mu <= 0.0 || *mu >= 1.0 {
                    return Err(LeibnizError::ValueError(
                        "mu must be in the open interval (0, 1)".into(),
                    ));
                }
                let scaling = scaling.map(Cr3bpScaling::validate).transpose()?;
                Ok(Box::new(cr3bp::Cr3bp::new(*mu, scaling)))
            }
            ModelSpec::NBody {
                mus,
                positions,
                sample_times,
            } => Ok(Box::new(n_body::NBody::new(
                mus.clone(),
                positions.clone(),
                sample_times.clone(),
            )?)),
        }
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
