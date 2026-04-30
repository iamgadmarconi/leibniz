use std::sync::Arc;

use crate::{
    dynamics::dynamics::{
        DynamicsModel, ModelSpec,
        providers::{EnvironmentQuery, EnvironmentResolutionRequirements},
        registered_model_spec,
    },
    mission::scenario::{DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Canonical crate-internal seam for propagation paths that either already own
/// resolved runtime world state or intentionally operate without it.
#[derive(Clone)]
pub(crate) enum SharedPropagationContext {
    ScenarioResolved {
        model_spec: ModelSpec,
        environment: Arc<dyn EnvironmentQuery>,
    },
    ModelOnly {
        model_spec: ModelSpec,
    },
}

impl std::fmt::Debug for SharedPropagationContext {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ScenarioResolved { model_spec, .. } => f
                .debug_struct("ScenarioResolved")
                .field("model_spec", model_spec)
                .finish_non_exhaustive(),
            Self::ModelOnly { model_spec } => f
                .debug_struct("ModelOnly")
                .field("model_spec", model_spec)
                .finish(),
        }
    }
}

impl SharedPropagationContext {
    pub(crate) fn from_resolved(
        environment: Arc<dyn EnvironmentQuery>,
        model_spec: ModelSpec,
    ) -> Self {
        Self::ScenarioResolved {
            model_spec,
            environment,
        }
    }

    pub(crate) fn from_registered_model(model: &dyn DynamicsModel) -> LeibnizResult<Self> {
        let model_spec = registered_model_spec(model).ok_or_else(|| {
            LeibnizError::validation(
                "shared propagation context requires a registered first-class dynamics family",
            )
        })?;
        Ok(Self::ModelOnly { model_spec })
    }

    pub(crate) fn from_scenario(
        scenario: &ScenarioSpec,
        t_eval: &[f64],
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        Self::from_scenario_with_requirements(
            scenario,
            t_eval,
            ctx,
            &EnvironmentResolutionRequirements::default(),
        )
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
        Ok(Self::ScenarioResolved {
            model_spec,
            environment: Arc::new(environment),
        })
    }

    pub(crate) fn model_spec(&self) -> &ModelSpec {
        match self {
            Self::ScenarioResolved { model_spec, .. } | Self::ModelOnly { model_spec } => {
                model_spec
            }
        }
    }

    pub(crate) fn environment(&self) -> Option<&Arc<dyn EnvironmentQuery>> {
        match self {
            Self::ScenarioResolved { environment, .. } => Some(environment),
            Self::ModelOnly { .. } => None,
        }
    }

    pub(crate) fn environment_arc(&self) -> Option<Arc<dyn EnvironmentQuery>> {
        match self {
            Self::ScenarioResolved { environment, .. } => Some(Arc::clone(environment)),
            Self::ModelOnly { .. } => None,
        }
    }

    pub(crate) fn require_environment(
        &self,
        reason: &str,
    ) -> LeibnizResult<&Arc<dyn EnvironmentQuery>> {
        self.environment()
            .ok_or_else(|| LeibnizError::validation(reason))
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
        Ok(std::mem::discriminant(&expected) == std::mem::discriminant(self.model_spec()))
    }
}

#[cfg(test)]
mod tests {
    use super::SharedPropagationContext;
    use crate::{
        dynamics::dynamics::two_body::TwoBody,
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::{BodyId, DynamicsSpec, ScenarioSpec},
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
    fn shared_context_uses_explicit_scenario_and_model_only_variants() {
        let source = include_str!("shared_context.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("enum SharedPropagationContext"),
            "shared propagation context should be modeled as an explicit enum seam"
        );
        assert!(
            production_surface.contains("ScenarioResolved"),
            "shared propagation context should expose a scenario-resolved variant"
        );
        assert!(
            production_surface.contains("ModelOnly"),
            "shared propagation context should expose a model-only variant"
        );
        assert!(
            !production_surface.contains("struct SharedPropagationContext"),
            "legacy struct-based shared propagation context should be removed"
        );
        assert!(
            production_surface.contains("fn from_registered_model("),
            "shared propagation context should provide a model-only constructor"
        );
        assert!(
            production_surface.contains("fn require_environment("),
            "shared propagation context should provide an explicit environment gate"
        );
        assert!(
            production_surface
                .contains("fn environment(&self) -> Option<&Arc<dyn EnvironmentQuery>>"),
            "shared propagation context should expose the stored environment handle by variant"
        );
        assert!(
            !production_surface.contains("fn require_environment(&self, reason: &str) -> LeibnizResult<&dyn EnvironmentQuery>"),
            "shared propagation context should not expose borrowed dyn-environment signatures"
        );
    }

    #[test]
    fn registered_model_context_is_model_only_until_a_service_supplies_runtime_world_state() {
        let model = TwoBody::new(398600.4418);
        let shared_context = SharedPropagationContext::from_registered_model(&model)
            .expect("registered two-body model should create a shared propagation context");

        assert!(shared_context.environment().is_none());
        let err = shared_context
            .require_environment("registered-model analysis requires runtime world state")
            .expect_err("model-only shared context should reject environment access");
        assert!(
            err.to_string()
                .contains("registered-model analysis requires runtime world state")
        );
    }

    #[test]
    fn scenario_context_keeps_environment_and_declared_model_spec() {
        let ctx = test_context();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("two-body scenario should build");
        let shared_context = SharedPropagationContext::from_scenario(&scenario, &[0.0, 60.0], ctx)
            .expect("scenario-backed context should resolve");

        assert!(shared_context.environment().is_some());
        assert!(matches!(
            shared_context
                .require_environment("scenario-backed context should expose an environment")
                .expect("scenario-backed context should expose an environment")
                .dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody { .. }
        ));
    }
}
