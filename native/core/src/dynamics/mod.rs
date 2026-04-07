pub mod cache;
pub mod catalog;
pub mod context;
pub mod cr3bp;
pub mod hamiltonian;
pub mod n_body;
pub mod nbody_builder;
pub mod perturbations;
pub mod providers;
pub mod request;
pub mod sampled;
pub mod service;
pub mod two_body;
pub mod variational;

use std::collections::HashMap;

pub use catalog::{ModelDescriptor, ModelFactory, ModelId, ModelInputKind, ModelSpec};
pub use context::{Cr3bpScaling, DynamicsContext, PerturbationTransform, StateLayout};
pub use hamiltonian::HamiltonianModel;
pub use nbody_builder::{
    NBodyBodySpec, NBodyEphemerisData, build_nbody_ephemeris, build_nbody_ephemeris_from_registry,
};
use perturbations::AccelTermSample;
pub use request::{
    DynamicsRequest, build_hamiltonian_model_spec, build_n_body_model_spec, parse_model_spec,
};
pub use service::{DynamicsService, PreparedDynamics};
pub use variational::{
    StmPropagationOptions, StmPropagationResult, VariationalDynamics, propagate_stm,
};

use crate::errors::LeibnizResult;

pub trait DynamicsModel: Send {
    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext {
        DynamicsContext::arbitrary()
    }
}

pub trait AccelDiagnosticsProvider: DynamicsModel + Send {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        out.push("base.total".to_string());
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        let dim = self.dim();
        if dim < 6 || y.len() < dim {
            return;
        }
        let mut dy = vec![0.0_f64; dim];
        if self.rhs(t, y, &mut dy).is_err() {
            return;
        }
        if dy[3].is_finite() && dy[4].is_finite() && dy[5].is_finite() {
            out.push(AccelTermSample::new("base.total", [dy[3], dy[4], dy[5]]));
        }
    }
}

pub trait PropagationDynamics: DynamicsModel + AccelDiagnosticsProvider {}

impl<T> PropagationDynamics for T where T: DynamicsModel + AccelDiagnosticsProvider {}

pub fn list_models() -> &'static [ModelDescriptor] {
    ModelFactory::descriptors()
}

/// Create a dynamics model from its ID and scalar parameters.
///
/// Models that require non-scalar data (e.g. `n_body`, which needs
/// pre-sampled body ephemeris arrays) cannot be constructed through this
/// factory; they are built directly via the Python bindings layer.
pub fn create_model(
    model_id: &str,
    params: &HashMap<String, f64>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    let spec = parse_model_spec(model_id, params)?;
    DynamicsService::build_model(&spec)
}
