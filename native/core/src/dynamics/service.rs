use super::{
    PropagationDynamics,
    catalog::{ModelFactory, ModelSpec},
    perturbations::{build_many, compose_dynamics},
    providers::ResolvedEnvironment,
    request::DynamicsRequest,
};
use crate::{errors::LeibnizResult, observability::run_observed, validation::Validated};

pub struct DynamicsService;

pub struct PreparedDynamics {
    pub model: Box<dyn PropagationDynamics>,
    pub environment: ResolvedEnvironment,
}

impl DynamicsService {
    pub fn run(validated: Validated<DynamicsRequest>) -> LeibnizResult<PreparedDynamics> {
        Self::prepare(validated)
    }

    pub fn prepare(validated: Validated<DynamicsRequest>) -> LeibnizResult<PreparedDynamics> {
        run_observed("dynamics.prepare", || {
            let request = validated.into_inner();
            let base = Self::build_model(&request.model)?;
            let perturbations = build_many(&request.perturbations, &request.environment)?;
            let model = compose_dynamics(base, perturbations)?;
            Ok(PreparedDynamics {
                model,
                environment: request.environment,
            })
        })
    }

    pub fn build_model(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        ModelFactory::build(spec)
    }
}
