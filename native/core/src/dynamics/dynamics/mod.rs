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
pub(crate) use service::{PreparedDynamics, prepare_attitude_only_dynamics, prepare_dynamics};
pub use state::{
    DynamicsState, HamiltonianState6, TranslationalMassState7, TranslationalState6, TypedDynamics,
    TypedDynamicsAdapter, VariationalState42,
};
pub use variational::{StmPropagationOptions, StmPropagationResult};

use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub(crate) trait DynamicsModel: Send {
    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;

    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext;

    /// Return the canonical `ModelSpec` that can rebuild this model.
    ///
    /// The default returns `None` for models that are not first-class
    /// registered families. Concrete models override this.
    fn model_spec(&self) -> Option<ModelSpec> {
        None
    }
}

/// Generic time-reversal wrapper: negates every derivative produced by an
/// inner `DynamicsModel`.
///
/// Use `TimeReversal::new(model)` instead of defining ad-hoc reversed
/// structs for individual dynamics families.
///
/// # Safety
///
/// Only correct for autonomous conservative systems (CR3BP, two-body,
/// N-body without drag/thrust).
#[derive(Debug, Clone)]
pub(crate) struct TimeReversal<M> {
    inner: M,
}

impl<M> TimeReversal<M> {
    pub(crate) fn new(inner: M) -> Self {
        Self { inner }
    }
}

impl<M: DynamicsModel + 'static> DynamicsModel for TimeReversal<M> {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn name(&self) -> &'static str {
        self.inner.name()
    }

    fn dim(&self) -> usize {
        self.inner.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.inner.rhs(t, y, dy)?;
        for value in dy.iter_mut() {
            *value = -*value;
        }
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        self.inner.context()
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        self.inner.model_spec()
    }
}

impl<M: DynamicsModel + 'static> AccelDiagnosticsProvider for TimeReversal<M> {}

pub(crate) trait AccelDiagnosticsProvider: DynamicsModel + Send {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        Ok(vec!["base.total".to_string()])
    }

    fn accel_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
        let dim = self.dim();
        super::dynamics::perturbations::diagnostics::validate_diagnostic_query(
            "acceleration",
            t,
            y,
            dim,
        )?;
        if dim < 6 {
            return Err(LeibnizError::validation(format!(
                "acceleration diagnostics require a dynamics dimension of at least 6, got {dim}"
            )));
        }
        let mut dy = vec![0.0_f64; dim];
        self.rhs(t, y, &mut dy).map_err(|error| {
            LeibnizError::runtime(format!(
                "acceleration diagnostic term 'base.total' failed at time {t}: {error}"
            ))
        })?;
        let accel = [dy[3], dy[4], dy[5]];
        super::dynamics::perturbations::diagnostics::validate_diagnostic_vector(
            "acceleration",
            "base.total",
            t,
            accel,
        )?;
        Ok(vec![AccelTermSample::new("base.total", accel)])
    }
}

pub(crate) trait PropagationDynamics: DynamicsModel + AccelDiagnosticsProvider {}

impl<T> PropagationDynamics for T where T: DynamicsModel + AccelDiagnosticsProvider {}

pub fn list_models() -> &'static [ModelDescriptor] {
    ModelFactory::descriptors()
}

pub(crate) fn registered_model_spec(model: &dyn DynamicsModel) -> Option<ModelSpec> {
    model.model_spec()
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{DynamicsContext, DynamicsModel, TimeReversal, list_models};
    use crate::{
        dynamics::dynamics::{Cr3bpScaling, ModelFactory, ModelSpec},
        math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        runtime::{
            errors::LeibnizResult,
            units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
        },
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
    fn time_reversal_negates_every_derivative_component() {
        #[derive(Clone)]
        struct TestModel;

        impl DynamicsModel for TestModel {
            fn as_any(&self) -> &dyn std::any::Any {
                self
            }

            fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
                self
            }

            fn name(&self) -> &'static str {
                "test"
            }

            fn dim(&self) -> usize {
                3
            }

            fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
                dy[..3].copy_from_slice(&[1.0, -2.0, 3.5]);
                Ok(())
            }

            fn context(&self) -> DynamicsContext {
                DynamicsContext::arbitrary()
            }
        }

        let model = TimeReversal::new(TestModel);
        let mut dy = [0.0; 3];
        model.rhs(0.0, &[], &mut dy).unwrap();
        assert_eq!(dy, [-1.0, 2.0, -3.5]);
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
        let (jac_h, clmo) = harmonic_oscillator_system().into_runtime_parts();
        let specs = [
            (
                ModelSpec::TwoBody {
                    mu: GravitationalParameterKm3S2::new(398600.4418)
                        .expect("test gravitational parameter should be valid"),
                },
                6,
            ),
            (
                ModelSpec::Cr3bp {
                    mu: Cr3bpMassRatio::new(0.0121505856)
                        .expect("test CR3BP mass ratio should be valid"),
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
                    velocities: Arc::<[f64]>::from(vec![
                        1.0 / 6.0,
                        1.0 / 6.0,
                        0.0,
                        1.0 / 6.0,
                        1.0 / 6.0,
                        0.0,
                    ]),
                    sample_times: Arc::<[f64]>::from(vec![0.0, 60.0]),
                },
                6,
            ),
            (ModelSpec::Hamiltonian { jac_h, clmo }, 6),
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
