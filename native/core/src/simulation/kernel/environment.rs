//! Run-scoped environment resolution for the unified simulation kernel.

use std::sync::Arc;

use crate::{
    dynamics::{
        dynamics::providers::{
            EnvironmentResolutionRequirements, ProviderRequirements, ProviderWorldQuery,
            ProviderWorldSpec, resolve_provider_world, validate_environment_body_sample_work,
            validate_provider_world_work,
        },
        propagation::{EnvironmentDemand, ForceWorldDemand, SharedPropagationContext},
    },
    mission::scenario::ScenarioSpec,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
};

/// Deferred union of already-validated lane environment demands.
pub(in crate::simulation::kernel) struct SimulationEnvironmentPlan<'ctx> {
    scenario: Arc<Validated<ScenarioSpec>>,
    t_eval: Arc<[f64]>,
    context: Context<'ctx>,
    provider_requirements: ProviderRequirements,
    needs_full_scenario: bool,
}

impl<'ctx> SimulationEnvironmentPlan<'ctx> {
    pub(in crate::simulation::kernel) fn new<'a>(
        scenario: Arc<Validated<ScenarioSpec>>,
        t_eval: Arc<[f64]>,
        context: Context<'ctx>,
        demands: impl IntoIterator<Item = &'a EnvironmentDemand>,
    ) -> Self {
        let mut provider_requirements = ProviderRequirements::default();
        let mut needs_full_scenario = false;
        for demand in demands {
            provider_requirements.extend(demand.providers());
            needs_full_scenario |= demand.force_world() == ForceWorldDemand::Scenario;
        }
        Self {
            scenario,
            t_eval,
            context,
            provider_requirements,
            needs_full_scenario,
        }
    }

    /// Validate the exact run-scoped provider work that execution will
    /// resolve. Demands are already unioned, so shared providers are charged
    /// once rather than once per lane.
    pub(in crate::simulation::kernel) fn validate_work(&self) -> LeibnizResult<()> {
        if self.needs_full_scenario {
            let requirements = EnvironmentResolutionRequirements::from_provider_requirements(
                self.provider_requirements.clone(),
            );
            validate_environment_body_sample_work(
                self.scenario.as_ref(),
                &self.t_eval,
                &requirements,
            )?;
        } else if !self.provider_requirements.is_empty() {
            let spec = ProviderWorldSpec::from_scenario(
                self.scenario.as_ref(),
                Arc::clone(&self.t_eval),
                self.provider_requirements.clone(),
            )?;
            validate_provider_world_work(&spec)?;
        }
        Ok(())
    }

    /// Resolve one coherent run world for executable validation or execution,
    /// before any component runtime initializes.
    pub(in crate::simulation::kernel) fn resolve(
        self,
    ) -> LeibnizResult<ResolvedSimulationEnvironment> {
        if self.needs_full_scenario {
            let requirements = EnvironmentResolutionRequirements::from_provider_requirements(
                self.provider_requirements,
            );
            let full = SharedPropagationContext::from_scenario_with_requirements(
                self.scenario.as_ref(),
                &self.t_eval,
                self.context,
                &requirements,
            )?;
            let providers = full.provider_world_arc();
            return Ok(ResolvedSimulationEnvironment {
                full: Some(full),
                providers: Some(providers),
            });
        }

        let providers = if self.provider_requirements.is_empty() {
            None
        } else {
            let spec = ProviderWorldSpec::from_scenario(
                self.scenario.as_ref(),
                self.t_eval,
                self.provider_requirements,
            )?;
            Some(Arc::new(resolve_provider_world(&spec, &self.context)?)
                as Arc<dyn ProviderWorldQuery>)
        };
        Ok(ResolvedSimulationEnvironment {
            full: None,
            providers,
        })
    }
}

/// Exact execution facets supplied to one trajectory lane.
pub(in crate::simulation) struct LaneExecutionEnvironment {
    pub(in crate::simulation) force: Option<SharedPropagationContext>,
    pub(in crate::simulation) providers: Option<Arc<dyn ProviderWorldQuery>>,
}

/// Immutable run world shared by every lane initializer.
pub(crate) struct ResolvedSimulationEnvironment {
    full: Option<SharedPropagationContext>,
    providers: Option<Arc<dyn ProviderWorldQuery>>,
}

impl ResolvedSimulationEnvironment {
    pub(in crate::simulation) fn context_for(
        &self,
        demand: &EnvironmentDemand,
    ) -> LeibnizResult<LaneExecutionEnvironment> {
        let force = match demand.force_world() {
            ForceWorldDemand::Scenario => Some(self.full.clone().ok_or_else(|| {
                LeibnizError::runtime(
                    "simulation execution lost its run-scoped scenario force world",
                )
            })?),
            ForceWorldDemand::Detached => None,
        };
        let providers = if demand.needs_provider_world()
            || demand.force_world() == ForceWorldDemand::Scenario
        {
            Some(self.providers.clone().ok_or_else(|| {
                LeibnizError::runtime("simulation execution lost its run-scoped provider world")
            })?)
        } else {
            None
        };
        Ok(LaneExecutionEnvironment { force, providers })
    }

    #[cfg(test)]
    pub(in crate::simulation::kernel) fn empty() -> Self {
        Self {
            full: None,
            providers: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::SimulationEnvironmentPlan;
    use crate::{
        dynamics::{
            dynamics::providers::{
                EnvironmentResolutionRequirements, validate_environment_body_sample_work,
            },
            maneuvers::types::ManeuverPlan,
            propagation::{EnvironmentDemand, ForceWorldDemand},
        },
        environment::{
            bodies::BodyRegistry,
            spice::{SpiceBackend, SpiceCapabilities},
        },
        mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec, ScenarioWorkBudget},
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct UnavailableSpice;

    impl SpiceBackend for UnavailableSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::NONE
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            unreachable!("static environment-work validation must not call the backend")
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            unreachable!("static environment-work validation must not call the backend")
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            unreachable!("static environment-work validation must not call the backend")
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            unreachable!("static environment-work validation must not call the backend")
        }
    }

    #[test]
    fn shared_environment_provider_work_is_charged_once_per_run() {
        let bodies = (0..900)
            .map(|index| {
                BodyRegistryKey::new(format!("body_{index}"))
                    .expect("generated body identity should validate")
            })
            .collect::<Vec<_>>();
        let scenario = Arc::new(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(bodies[0].clone()),
                bodies,
                Vec::new(),
            )
            .expect("bounded N-body scenario should validate"),
        );
        let sample_grid = Arc::<[f64]>::from([0.0, 1.0]);
        let demand = EnvironmentDemand::derive(
            scenario.as_ref(),
            ForceWorldDemand::Scenario,
            &ManeuverPlan::default(),
            None,
        )
        .expect("empty maneuver demand should derive");

        let single_run_work = validate_environment_body_sample_work(
            scenario.as_ref(),
            &sample_grid,
            &EnvironmentResolutionRequirements::default(),
        )
        .expect("one run-scoped environment should fit");
        assert!(
            ScenarioWorkBudget
                .validate_body_sample_work([(single_run_work, 1, 2)])
                .is_err(),
            "the fixture must expose the old per-lane double charge"
        );

        let spice = UnavailableSpice;
        let registry = BodyRegistry::default_solar_system();
        let plan = SimulationEnvironmentPlan::new(
            scenario,
            sample_grid,
            Context::new(&spice, &registry),
            [&demand, &demand],
        );

        plan.validate_work()
            .expect("two lanes sharing one world must be charged once");
    }
}
