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
pub mod state;
pub mod two_body;
pub mod variational;

pub(crate) use catalog::ModelSpec;
pub use catalog::{ModelDescriptor, ModelFactory, ModelId, ModelInputKind};
pub use context::{Cr3bpScaling, DynamicsContext, PerturbationTransform, StateLayout};
pub use hamiltonian::HamiltonianModel;
pub use nbody_builder::{NBodyBodySpec, NBodyEphemerisData, build_nbody_ephemeris_from_registry};
use perturbations::AccelTermSample;
pub(crate) use request::{DynamicsRequest, ManeuverForceSpec, build_n_body_model_spec};
pub(crate) use service::{PreparedDynamics, prepare_dynamics};
pub use state::{
    DynamicsState, TranslationalMassState7, TranslationalState6, TypedDynamics,
    TypedDynamicsAdapter, VariationalState42,
};
pub use variational::{StmPropagationOptions, StmPropagationResult, propagate_stm};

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

#[cfg(test)]
mod tests {
    #[test]
    fn source_avoids_reserved_builder_naming_for_dynamics_preparation() {
        let reserved = ["Dynamics", "Builder"].concat();

        for source in [
            include_str!("mod.rs"),
            include_str!("service.rs"),
            include_str!("request.rs"),
            include_str!("catalog.rs"),
        ] {
            assert!(
                !source.contains(&reserved),
                "dynamics preparation should not use the reserved builder name",
            );
        }
    }
}
