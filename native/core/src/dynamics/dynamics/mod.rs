use std::any::Any;

pub mod cache;
pub mod catalog;
pub mod context;
pub(crate) mod cr3bp;
pub(crate) mod hamiltonian;
pub(crate) mod n_body;
pub mod nbody_builder;
pub mod perturbations;
pub mod providers;
pub mod request;
pub mod sampled;
pub mod service;
pub mod state;
pub(crate) mod two_body;
pub mod variational;

pub(crate) use catalog::ModelSpec;
pub use catalog::{ModelDescriptor, ModelFactory, ModelId, ModelInputKind};
pub use context::{Cr3bpScaling, DynamicsContext, PerturbationTransform, StateLayout};
pub use nbody_builder::{NBodyBodySpec, NBodyEphemerisData, build_nbody_ephemeris_from_registry};
use perturbations::AccelTermSample;
pub(crate) use request::{DynamicsRequest, ManeuverForceSpec, build_n_body_model_spec};
pub(crate) use service::{PreparedDynamics, prepare_dynamics};
pub use state::{
    DynamicsState, HamiltonianState6, TranslationalMassState7, TranslationalState6, TypedDynamics,
    TypedDynamicsAdapter, VariationalState42,
};
pub use variational::{StmPropagationOptions, StmPropagationResult};

use crate::runtime::errors::LeibnizResult;

pub trait DynamicsModel: Send {
    fn as_any(&self) -> &dyn Any;

    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext;

    /// Returns the model specification for this dynamics model, if available.
    ///
    /// Default implementation returns `None`. Concrete model types override
    /// this to return their specific `ModelSpec` variant, eliminating the
    /// need for runtime downcasting in `registered_model_spec()`.
    fn model_spec(&self) -> Option<ModelSpec> {
        None
    }
}

/// Generic time-reversal wrapper for any `DynamicsModel`.
///
/// Negates ALL derivatives unconditionally. Only correct for autonomous
/// conservative systems (e.g., CR3BP, two-body, N-body without drag or
/// thrust). For time-dependent, dissipative, or thrust models, blanket
/// negation produces incorrect results.
pub struct TimeReversal<M: DynamicsModel> {
    inner: M,
}

impl<M: DynamicsModel> TimeReversal<M> {
    pub fn new(inner: M) -> Self {
        Self { inner }
    }

    pub fn inner(&self) -> &M {
        &self.inner
    }
}

impl<M: DynamicsModel + 'static> DynamicsModel for TimeReversal<M> {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn name(&self) -> &'static str {
        self.inner.name()
    }

    fn dim(&self) -> usize {
        self.inner.dim()
    }

    fn context(&self) -> DynamicsContext {
        self.inner.context()
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        self.inner.model_spec()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.inner.rhs(t, y, dy)?;
        for d in dy.iter_mut() {
            *d = -*d;
        }
        Ok(())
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

pub(crate) fn registered_model_spec(model: &dyn DynamicsModel) -> Option<ModelSpec> {
    if let Some(two_body) = model.as_any().downcast_ref::<two_body::TwoBody>() {
        return Some(two_body.model_spec());
    }
    if let Some(cr3bp) = model.as_any().downcast_ref::<cr3bp::Cr3bp>() {
        return Some(cr3bp.model_spec());
    }
    if let Some(variational) = model.as_any().downcast_ref::<cr3bp::Cr3bpVariational>() {
        return Some(variational.model_spec());
    }
    if let Some(n_body) = model.as_any().downcast_ref::<n_body::NBody>() {
        return Some(n_body.model_spec());
    }
    model
        .as_any()
        .downcast_ref::<hamiltonian::HamiltonianModel>()
        .map(hamiltonian::HamiltonianModel::model_spec)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::list_models;
    use crate::{
        dynamics::dynamics::{Cr3bpScaling, ModelFactory, ModelSpec},
        math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        runtime::units::GravParam,
    };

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

    #[test]
    fn source_keeps_hamiltonian_runtime_model_internal_to_dynamics() {
        let source = include_str!("mod.rs");
        let non_test_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            non_test_source.contains("pub(crate) mod hamiltonian;"),
            "hamiltonian runtime module should stay crate-internal to dynamics",
        );
        assert!(
            !non_test_source.contains("pub use hamiltonian::HamiltonianModel;"),
            "hamiltonian runtime model should not be re-exported as a public dynamics seam",
        );
    }

    #[test]
    fn source_keeps_concrete_runtime_family_modules_internal_to_dynamics() {
        let source = include_str!("mod.rs");
        let non_test_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        for public_module in ["pub mod cr3bp;", "pub mod n_body;", "pub mod two_body;"] {
            assert!(
                !non_test_source.contains(public_module),
                "concrete runtime family module should not remain on the public dynamics surface: {public_module}",
            );
        }

        for internal_module in [
            "pub(crate) mod cr3bp;",
            "pub(crate) mod n_body;",
            "pub(crate) mod two_body;",
        ] {
            assert!(
                non_test_source.contains(internal_module),
                "concrete runtime family module should stay crate-internal: {internal_module}",
            );
        }
    }

    #[test]
    fn dynamics_model_trait_does_not_default_context_to_internal_arbitrary_metadata() {
        let source = include_str!("mod.rs");
        let non_test_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !non_test_source.contains("DynamicsContext::arbitrary()"),
            "public dynamics traits should require explicit runtime context instead of defaulting to internal arbitrary metadata",
        );
    }

    #[test]
    fn public_model_list_exposes_only_first_class_dynamics_families() {
        let ids = list_models()
            .iter()
            .map(|descriptor| descriptor.id.as_str())
            .collect::<Vec<_>>();

        assert_eq!(ids, vec!["two_body", "cr3bp", "n_body", "hamiltonian"]);
    }

    #[test]
    fn public_model_list_uses_the_model_factory_registry() {
        let descriptors = ModelFactory::descriptors();

        assert_eq!(list_models().len(), descriptors.len());
        assert_eq!(list_models().as_ptr(), descriptors.as_ptr());
    }

    #[test]
    fn dynamics_module_does_not_define_a_parallel_sync_runtime_builder() {
        let source = include_str!("mod.rs");
        let needle = ["fn build_runtime_", "model_sync("].concat();

        assert!(
            !source.contains(&needle),
            "sync runtime construction should live on the canonical ModelFactory seam",
        );
    }

    #[test]
    fn model_factory_build_sync_constructs_first_class_runtime_models() {
        let specs = [
            (
                ModelSpec::TwoBody {
                    mu: GravParam::new(398600.4418),
                },
                6,
            ),
            (
                ModelSpec::Cr3bp {
                    mu: GravParam::new(0.0121505856),
                    scaling: Some(Cr3bpScaling {
                        l_star: 384400.0,
                        t_star: 375200.0,
                    }),
                },
                6,
            ),
            (
                ModelSpec::NBody {
                    central_mu: 398600.4418,
                    mus: vec![4902.8],
                    positions: Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 384410.0, 10.0, 0.0]),
                    sample_times: Arc::<[f64]>::from(vec![0.0, 60.0]),
                },
                6,
            ),
            (
                ModelSpec::Hamiltonian {
                    jac_h: harmonic_oscillator_system().jac_h,
                    clmo: harmonic_oscillator_system().clmo,
                },
                6,
            ),
        ];

        for (spec, expected_dim) in specs {
            let model = ModelFactory::build_sync(&spec).expect("model should build");
            assert_eq!(model.dim(), expected_dim);
        }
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
