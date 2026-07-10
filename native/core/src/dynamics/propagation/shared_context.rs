use std::sync::Arc;

use crate::{
    dynamics::dynamics::{
        DynamicsModel, ModelSpec,
        providers::{EnvironmentQuery, EnvironmentResolutionRequirements, ProviderWorldQuery},
        registered_model_spec,
    },
    mission::scenario::{DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Canonical crate-internal seam for propagation paths with resolved runtime
/// world state.
#[derive(Clone)]
pub(crate) struct SharedPropagationContext {
    model_spec: ModelSpec,
    environment: Arc<dyn EnvironmentQuery>,
}

impl std::fmt::Debug for SharedPropagationContext {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SharedPropagationContext")
            .field("model_spec", &self.model_spec)
            .field("environment", &"EnvironmentQuery(..)")
            .finish()
    }
}

impl SharedPropagationContext {
    pub(crate) fn from_resolved(
        environment: Arc<dyn EnvironmentQuery>,
        model_spec: ModelSpec,
    ) -> Self {
        Self {
            model_spec,
            environment,
        }
    }

    pub(crate) fn from_scenario_with_requirements(
        scenario: &ScenarioSpec,
        t_eval: &[f64],
        ctx: Context<'_>,
        requirements: &EnvironmentResolutionRequirements,
    ) -> LeibnizResult<Self> {
        let environment =
            ctx.resolve_environment_with_requirements(scenario, t_eval, requirements)?;
        let model_spec = match scenario.dynamics() {
            DynamicsSpec::Hamiltonian { .. } => scenario.to_model_spec()?,
            _ => environment.dynamics().to_model_spec()?,
        };
        Ok(Self {
            model_spec,
            environment: Arc::new(environment),
        })
    }

    pub(crate) fn model_spec(&self) -> &ModelSpec {
        &self.model_spec
    }

    pub(crate) fn environment_arc(&self) -> Arc<dyn EnvironmentQuery> {
        Arc::clone(&self.environment)
    }

    /// Project the full force world to its provider/body-only contract
    /// without rebuilding or copying resolved state.
    pub(crate) fn provider_world_arc(&self) -> Arc<dyn ProviderWorldQuery> {
        let environment = Arc::clone(&self.environment);
        environment
    }

    pub(crate) fn is_compatible_with_model(
        &self,
        model: &dyn DynamicsModel,
    ) -> LeibnizResult<bool> {
        let expected = registered_model_spec(model).ok_or_else(|| {
            LeibnizError::validation(
                "shared propagation context requires a registered first-class dynamics family",
            )
        })?;
        Ok(expected == *self.model_spec())
    }
}

#[cfg(test)]
mod tests {
    use super::SharedPropagationContext;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        runtime::{context::Context, errors::LeibnizError},
    };

    #[derive(Clone, Copy)]
    struct NullSpice;

    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> crate::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> crate::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            let parse = |value: &str| -> Result<f64, LeibnizError> {
                value
                    .parse::<i32>()
                    .map(|parsed| parsed as f64)
                    .map_err(|_| LeibnizError::validation("null spice requires numeric NAIF ids"))
            };
            let target = parse(target)?;
            let observer = parse(observer)?;
            let delta = target - observer;
            Ok([
                delta * 10.0 + et * 1.0e-3,
                delta * -5.0,
                delta * 2.5,
                1.0e-3,
                0.0,
                0.0,
            ])
        }
    }

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(NullSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    #[test]
    fn production_shared_propagation_context_always_carries_resolved_environment() {
        let source = include_str!("shared_context.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("struct SharedPropagationContext")
                && production_surface.contains("environment: Arc<dyn EnvironmentQuery>"),
            "shared propagation context must carry a resolved environment invariant"
        );
        assert!(
            !production_surface.contains("ModelOnly")
                && !production_surface.contains("from_registered_model"),
            "environmentless shared propagation construction must be absent"
        );
        assert!(
            production_surface.contains("fn environment_arc(&self) -> Arc<dyn EnvironmentQuery>"),
            "resolved environment access must be non-optional"
        );
        assert!(
            production_surface
                .contains("fn provider_world_arc(&self) -> Arc<dyn ProviderWorldQuery>"),
            "full environments must project a narrow provider view without another resolution"
        );
    }

    #[test]
    fn scenario_context_keeps_environment_and_declared_model_spec() {
        use crate::dynamics::dynamics::providers::EnvironmentResolutionRequirements;

        let ctx = test_context();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("two-body scenario should build");
        let shared_context = SharedPropagationContext::from_scenario_with_requirements(
            &scenario,
            &[0.0, 60.0],
            ctx,
            &EnvironmentResolutionRequirements::default(),
        )
        .expect("scenario-backed context should resolve");

        assert!(matches!(
            shared_context.environment_arc().dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody { .. }
        ));
    }

    #[test]
    fn model_compatibility_rejects_same_family_with_different_parameters() {
        use crate::{
            dynamics::dynamics::two_body::TwoBody, runtime::units::GravitationalParameterKm3S2,
        };

        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::from_static("earth")),
            vec![BodyRegistryKey::from_static("earth")],
            Vec::new(),
        )
        .expect("two-body scenario should build");
        let shared_context = SharedPropagationContext::from_scenario_with_requirements(
            &scenario,
            &[0.0, 60.0],
            test_context(),
            &crate::dynamics::dynamics::providers::EnvironmentResolutionRequirements::default(),
        )
        .expect("scenario-backed context should resolve");
        let mismatched = TwoBody::new(
            GravitationalParameterKm3S2::new(42.0)
                .expect("positive test gravitational parameter should validate"),
        );

        assert!(
            !shared_context
                .is_compatible_with_model(&mismatched)
                .expect("registered two-body model should be inspectable"),
            "matching only the model family would silently pair a force model with the wrong world"
        );
    }
}
