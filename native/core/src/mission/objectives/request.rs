use super::types::{
    ManeuverObjective, ObjectiveConstraints, ObjectiveTreeBudget, PreparedPlanningContext,
    SolverStrategy, StepResult,
};
use crate::{
    dynamics::maneuvers::types::ManeuverPlan,
    mission::{
        objectives::{
            PlanningService, planner::validate_complete_plan_limits, service::ObjectivePlanner,
            types::PlanningResult,
        },
        recipes::types::RecipeInfo,
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validated},
};

/// Typed request boundary for objective-based maneuver planning.
#[derive(Debug, Clone)]
pub struct PlanningRequest {
    objective: ManeuverObjective,
    context: PreparedPlanningContext,
    constraints: ObjectiveConstraints,
    strategy: SolverStrategy,
    prior_plan: ManeuverPlan,
    scenario: Validated<ScenarioSpec>,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
}

impl PlanningRequest {
    fn new(
        objective: ManeuverObjective,
        context: PreparedPlanningContext,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
        prior_plan: ManeuverPlan,
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
    ) -> Self {
        Self {
            objective,
            context,
            constraints,
            strategy,
            prior_plan,
            scenario,
            spacecraft,
            initial_state,
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn from_scenario_spec_with_spacecraft_state(
        objective: ManeuverObjective,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        prior_plan: ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        ObjectiveTreeBudget::for_objective_with_strategy(&objective, strategy)?;
        objective.validate()?;
        constraints.validate()?;
        spacecraft.validate()?;
        initial_state.validate()?;

        let context = PlanningService::prepare(
            &objective,
            &constraints,
            &scenario,
            &spacecraft,
            &initial_state,
            &prior_plan,
            ctx,
        )?;

        Ok(Self::new(
            objective,
            context,
            constraints,
            strategy,
            prior_plan,
            scenario,
            spacecraft,
            initial_state,
        ))
    }

    pub(crate) fn plan(&self) -> LeibnizResult<PlanningResult> {
        let context = self.execution_context()?;
        let result = ObjectivePlanner::new().plan(
            &self.objective,
            &self.constraints,
            self.strategy,
            &context,
        )?;
        let result = prepend_prior_plan(result, &self.prior_plan, &context)?;
        validate_complete_plan_limits(&result.plan, &self.constraints)?;
        Ok(result)
    }

    pub(crate) fn list_available_recipes(&self) -> LeibnizResult<Vec<RecipeInfo>> {
        let context = self.execution_context()?;
        ObjectivePlanner::new().list_available(&self.objective, &context)
    }

    fn execution_context(&self) -> LeibnizResult<PreparedPlanningContext> {
        PlanningService::execution_context(
            &self.context,
            &self.scenario,
            &self.spacecraft,
            &self.initial_state,
            &self.prior_plan,
        )
    }
}

fn prepend_prior_plan(
    mut result: PlanningResult,
    prior_plan: &ManeuverPlan,
    post_prior_context: &PreparedPlanningContext,
) -> LeibnizResult<PlanningResult> {
    if prior_plan.is_empty() {
        return Ok(result);
    }

    let commands = prior_plan
        .commands()
        .iter()
        .cloned()
        .chain(result.plan.commands().iter().cloned())
        .collect();
    result.plan = ManeuverPlan::new(commands)?.into_inner();
    result.report.steps_completed.insert(
        0,
        StepResult::from_plan(
            "Supplied maneuver commands",
            prior_plan.clone(),
            post_prior_context.state,
            post_prior_context.epoch,
            None,
        ),
    );
    Ok(result)
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use crate::{
        dynamics::{
            maneuvers::types::{
                BurnFrame, EventBodyRef, EventCondition, EventTrigger, FrameOriginRef,
                ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan,
            },
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
                PropagationRequest, PropagationResponse, PropagationService,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::{
            objectives::{
                CircularizeLocation, ManeuverObjective, ObjectiveConstraints, PlanningRequest,
                SolverStrategy, TimeWindow, WaitCondition,
            },
            scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    #[test]
    fn planning_request_keeps_execution_methods_off_the_public_surface() {
        let source = include_str!("request.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_surface.contains("pub fn plan(&self)"),
            "PlanningRequest should not expose planning execution as a public duplicate seam"
        );
        assert!(
            !production_surface.contains("pub fn list_available_recipes(&self)"),
            "PlanningRequest should not expose recipe listing as a public duplicate seam"
        );
        assert!(
            !production_surface.contains("pub context:"),
            "PlanningRequest should not expose prepared runtime context on the public request surface"
        );
    }

    #[derive(Clone, Copy)]
    struct StubSpice;

    impl StubSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                crate::runtime::errors::LeibnizError::validation(format!(
                    "stub spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + naif_id * 1.0e-3 * et,
                naif_id * -5.0 + naif_id * 2.0e-3 * et,
                naif_id * 2.5 - naif_id * 5.0e-4 * et,
                naif_id * 1.0e-3,
                naif_id * 2.0e-3,
                -naif_id * 5.0e-4,
            ])
        }
    }

    impl SpiceBackend for StubSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    #[derive(Clone)]
    struct CountingSpice {
        spkezr_batch_calls: Arc<AtomicUsize>,
        exact_transfer_grid_calls: Arc<AtomicUsize>,
        reject_exact_transfer_grid: bool,
    }

    impl SpiceBackend for CountingSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = StubSpice::absolute_state(target, et)?;
            let observer_state = StubSpice::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            frame: &str,
            abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            self.spkezr_batch_calls.fetch_add(1, Ordering::SeqCst);
            if ets.len() == crate::dynamics::transfers::scan::PLANNING_TRANSFER_GRID_POINTS {
                self.exact_transfer_grid_calls
                    .fetch_add(1, Ordering::SeqCst);
                if self.reject_exact_transfer_grid {
                    return Err(crate::runtime::errors::LeibnizError::validation(
                        "exact transfer ephemeris is out of coverage",
                    ));
                }
            }
            ets.iter()
                .map(|&et| self.spkezr(target, et, frame, abcorr, observer))
                .collect()
        }
    }

    fn context() -> Context<'static> {
        let spice: &'static StubSpice = Box::leak(Box::new(StubSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn counting_context() -> (Context<'static>, Arc<AtomicUsize>, Arc<AtomicUsize>) {
        let spkezr_batch_calls = Arc::new(AtomicUsize::new(0));
        let exact_transfer_grid_calls = Arc::new(AtomicUsize::new(0));
        let spice: &'static CountingSpice = Box::leak(Box::new(CountingSpice {
            spkezr_batch_calls: spkezr_batch_calls.clone(),
            exact_transfer_grid_calls: exact_transfer_grid_calls.clone(),
            reject_exact_transfer_grid: false,
        }));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        (
            Context::new(spice, bodies),
            spkezr_batch_calls,
            exact_transfer_grid_calls,
        )
    }

    fn rejecting_exact_transfer_grid_context() -> Context<'static> {
        let spice: &'static CountingSpice = Box::leak(Box::new(CountingSpice {
            spkezr_batch_calls: Arc::new(AtomicUsize::new(0)),
            exact_transfer_grid_calls: Arc::new(AtomicUsize::new(0)),
            reject_exact_transfer_grid: true,
        }));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    /// Test-side equivalent of the deleted prepared-context forwarder: sample a
    /// prepared body ephemeris at an absolute epoch through the erased
    /// environment, applying the context time-origin conversion.
    fn body_state(
        ctx: &crate::mission::objectives::types::PreparedPlanningContext,
        name: &str,
        epoch_et: f64,
    ) -> Option<[f64; 6]> {
        let key = BodyRegistryKey::new(name).ok()?;
        ctx.environment().body_provider(&key).and_then(|provider| {
            provider
                .try_state_at(epoch_et - ctx.time_origin_epoch())
                .ok()
        })
    }

    fn spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn state() -> SpacecraftState {
        state_at_epoch(0.0)
    }

    fn state_at_epoch(epoch_et: f64) -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(epoch_et),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build")
    }

    fn eccentric_state() -> SpacecraftState {
        let radius_km: f64 = 7000.0;
        let circular_speed_km_s = (398600.4418 / radius_km).sqrt();
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![radius_km, 0.0, 0.0, 0.0, circular_speed_km_s * 1.3, 0.0],
        )
        .expect("eccentric state should build")
    }

    fn two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        two_body_scenario_at(0.0)
    }

    fn two_body_scenario_at(epoch_et: f64) -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(epoch_et),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![],
        )
        .expect("scenario should build")
    }

    fn nbody_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
                BodyRegistryKey::new("sun").expect("body id should build"),
            ],
            vec![],
        )
        .expect("scenario should build")
    }

    fn propagation_options(t_eval: Vec<f64>) -> PropagationOptions {
        PropagationOptions::new(
            t_eval,
            crate::dynamics::integrators::IntegratorConfig {
                method: crate::dynamics::integrators::IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: f64::INFINITY,
                min_step: 1.0e-15,
                max_steps: 100_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("propagation options should build")
    }

    fn assert_state_close(actual: [f64; 6], expected: [f64; 6]) {
        for (index, (actual_component, expected_component)) in
            actual.iter().zip(expected.iter()).enumerate()
        {
            assert!(
                (actual_component - expected_component).abs() < 1.0e-6,
                "state component {index} mismatch: expected {expected_component}, got {actual_component}"
            );
        }
    }

    fn assert_epoch_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1.0e-6,
            "epoch mismatch: expected {expected}, got {actual}"
        );
    }

    fn expected_impulsive_replay(
        scenario: crate::runtime::validation::Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        prior_plan: ManeuverPlan,
        t_eval: Vec<f64>,
    ) -> ([f64; 6], f64) {
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario.clone(),
            spacecraft.clone(),
            initial_state.clone(),
            propagation_options(t_eval),
            prior_plan.clone(),
        )
        .expect("propagation replay request should build");
        let discovery = PropagationService::propagate(request, context())
            .expect("canonical replay should succeed");
        let replay_epoch = discovery
            .maneuver_report
            .as_ref()
            .and_then(|report| report.outcomes.last())
            .and_then(|outcome| outcome.completed_epoch_et)
            .expect("impulsive replay should resolve an execution epoch");
        let materialize_end = replay_epoch + 1.0e-6;
        let materialized = PropagationService::propagate(
            PropagationRequest::from_scenario_spec_with_spacecraft_state(
                scenario,
                spacecraft,
                initial_state,
                propagation_options(vec![0.0, replay_epoch, materialize_end]),
                prior_plan,
            )
            .expect("materialized replay request should build"),
            context(),
        )
        .expect("materialized replay should succeed");
        let materialized_epoch = replay_epoch;

        (
            propagation_state_at_epoch(&materialized, materialized_epoch),
            materialized_epoch,
        )
    }

    fn propagation_state_at_epoch(response: &PropagationResponse, epoch: f64) -> [f64; 6] {
        const REPLAY_EPOCH_TOL_S: f64 = 1.0e-6;

        let state_index = response
            .trajectory
            .times()
            .iter()
            .position(|time| (*time - epoch).abs() <= REPLAY_EPOCH_TOL_S)
            .expect("propagation response should preserve the replay epoch on the requested grid");
        let state = response
            .trajectory
            .typed_state_at_index(state_index)
            .expect("replay epoch should materialize a typed spacecraft state");
        let (position, velocity) = state
            .translational_components()
            .expect("planning replay should remain translational");

        [
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ]
    }

    #[test]
    fn planning_request_builds_context_from_typed_scenario_and_spacecraft() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert_eq!(request.context.state, [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);
        assert_eq!(request.context.epoch, 0.0);
        assert!(
            (request.context.mu()
                - context()
                    .bodies()
                    .get("earth")
                    .expect("earth should exist in the default registry")
                    .mu_km3_s2)
                .abs()
                < 1.0e-12
        );
        assert!(request.context.central_body_radius().is_some());
    }

    #[test]
    fn planning_request_execution_context_advances_through_prior_burns() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan.clone(),
            context(),
        )
        .expect("typed planning request should build");
        let execution_context = request
            .execution_context()
            .expect("prior-plan-aware execution context should build");

        let (expected_state, expected_epoch) = expected_impulsive_replay(
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            vec![0.0, 120.0],
        );

        assert_eq!(request.context.epoch, 0.0);
        assert_eq!(request.context.state, [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);
        assert_epoch_close(execution_context.epoch, expected_epoch);
        assert_state_close(execution_context.state, expected_state);
    }

    #[test]
    fn planning_request_execution_context_keeps_nonzero_epoch_absolute() {
        let scenario_epoch = 8.0e8;
        let burn_epoch = scenario_epoch + 10.0;
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(burn_epoch, [0.0, 0.1, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario_at(scenario_epoch),
            spacecraft(),
            state_at_epoch(scenario_epoch),
            prior_plan,
            context(),
        )
        .expect("anchored planning request should build");

        let execution_context = request
            .execution_context()
            .expect("anchored prior-plan execution should materialize");

        assert_epoch_close(execution_context.epoch, burn_epoch);
    }

    #[test]
    fn planning_request_returns_prior_commands_before_generated_commands() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan.clone(),
            context(),
        )
        .expect("prior-plan-aware request should build");

        let result = request
            .plan()
            .expect("objective planning should return a complete plan");
        let reported_commands = result
            .report
            .steps_completed
            .iter()
            .flat_map(|step| step.plan.commands().iter())
            .collect::<Vec<_>>();

        assert_eq!(result.report.steps_completed[0].plan, prior_plan);
        assert_eq!(
            result.plan.commands().first(),
            prior_plan.commands().first()
        );
        assert_eq!(
            result.plan.commands(),
            reported_commands.into_iter().cloned().collect::<Vec<_>>()
        );
    }

    #[test]
    fn planning_request_applies_max_burns_to_complete_plan() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.01, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints {
                max_burns: Some(1),
                ..ObjectiveConstraints::default()
            },
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect("prior-plan-aware request should build");

        let error = request
            .plan()
            .expect_err("the complete two-command plan must exceed max_burns=1");

        assert!(error.to_string().contains("exceeding max_burns 1"));
    }

    #[test]
    fn planning_request_applies_max_delta_v_to_complete_plan() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(10.0, [0.01, 0.0, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints {
                max_total_dv_km_s: Some(0.012),
                ..ObjectiveConstraints::default()
            },
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect("prior-plan-aware request should build");

        let error = request
            .plan()
            .expect_err("the complete plan must exceed the total delta-v constraint");

        assert!(
            error
                .to_string()
                .contains("exceeds max_total_dv_km_s 0.012")
        );
    }

    #[test]
    fn planning_request_execution_context_replays_body_origin_prior_burns_with_propagation_parity()
    {
        let mut burn = ImpulsiveBurnSpec::with_frame(10.0, [0.05, 0.0, 0.0], BurnFrame::Vnb);
        burn.frame.origin = FrameOriginRef::Body("moon".into());
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(burn)])
            .expect("prior plan should build")
            .into_inner();

        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            prior_plan.clone(),
            context(),
        )
        .expect("body-origin prior plan should replay");
        let execution_context = request
            .execution_context()
            .expect("body-origin prior-plan execution context should build");

        let (expected_state, expected_epoch) = expected_impulsive_replay(
            nbody_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            vec![0.0, 120.0],
        );

        assert_epoch_close(execution_context.epoch, expected_epoch);
        assert_state_close(execution_context.state, expected_state);
    }

    #[test]
    fn planning_request_extends_prepared_body_access_through_prior_plan_window() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(100_000.0, [0.0, 0.1, 0.0]),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect("prior-plan-aware typed planning request should build");
        let execution_context = request
            .execution_context()
            .expect("prior-plan-aware execution context should build");

        assert!(
            request.context.planning_window.latest >= 100_000.0,
            "prior maneuver timing should expand the prepared planning window"
        );
        assert_eq!(
            request.context.epoch, 0.0,
            "prepare should not replay prior maneuvers into the stored planning context"
        );
        assert!(
            execution_context.epoch >= 100_000.0,
            "prior maneuver execution should advance the materialized execution epoch"
        );
        assert!(
            body_state(&execution_context, "moon", request.context.epoch).is_some(),
            "prepared body access should span the prior-plan execution epoch"
        );
        assert_ne!(
            body_state(&execution_context, "moon", 0.0),
            body_state(&execution_context, "moon", execution_context.epoch),
            "prior-plan-aware execution must keep body motion available through replay"
        );
    }

    #[test]
    fn planning_request_execution_context_replays_event_triggered_prior_burns_with_propagation_parity()
     {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: Some([0.0, 50_000.0]),
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("prior plan should build")
        .into_inner();

        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            eccentric_state(),
            prior_plan.clone(),
            context(),
        )
        .expect("event-triggered prior plan should replay");
        let execution_context = request
            .execution_context()
            .expect("event-triggered prior-plan execution context should build");

        let (expected_state, expected_epoch) = expected_impulsive_replay(
            two_body_scenario(),
            spacecraft(),
            eccentric_state(),
            prior_plan,
            vec![0.0, 50_000.0],
        );

        assert_epoch_close(execution_context.epoch, expected_epoch);
        assert_state_close(execution_context.state, expected_state);
    }

    #[test]
    fn planning_request_derives_provider_backed_body_access_for_nbody_scenarios() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(body_state(&request.context, "moon", 0.0).is_some());
    }

    #[test]
    fn planning_request_prepares_time_varying_body_access_for_rendezvous_windows() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Rendezvous {
                body: "moon".into(),
                window: TimeWindow {
                    earliest: 3_600.0,
                    latest: 86_400.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(
            body_state(&request.context, "moon", 0.0).is_some(),
            "prepared body access should include the request epoch"
        );
        assert!(
            body_state(&request.context, "moon", 86_400.0).is_some(),
            "prepared body access should span the objective window"
        );
        assert_ne!(
            body_state(&request.context, "moon", 0.0),
            body_state(&request.context, "moon", 86_400.0),
            "body motion over the planning horizon must remain time-varying"
        );
    }

    #[test]
    fn planning_request_resolves_scenario_once_for_prepared_context() {
        let (ctx, spkezr_batch_calls, exact_transfer_grid_calls) = counting_context();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Rendezvous {
                body: "moon".into(),
                window: TimeWindow {
                    earliest: 3_600.0,
                    latest: 86_400.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            ctx,
        )
        .expect("typed planning request should build");

        assert!(
            body_state(&request.context, "moon", 86_400.0).is_some(),
            "prepared body access should still span the planning window",
        );
        assert_eq!(
            spkezr_batch_calls.load(Ordering::SeqCst),
            3,
            "planning preparation should resolve the scenario once and query the transfer target exactly at the arrival grid",
        );
        assert_eq!(
            exact_transfer_grid_calls.load(Ordering::SeqCst),
            1,
            "the transfer target must be queried once at all 501 declared arrival epochs",
        );
    }

    #[test]
    fn planning_request_rejects_out_of_coverage_exact_transfer_ephemeris() {
        let error = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Rendezvous {
                body: "moon".into(),
                window: TimeWindow {
                    earliest: 3_600.0,
                    latest: 86_400.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            rejecting_exact_transfer_grid_context(),
        )
        .expect_err("an unavailable exact arrival grid must not fall back to interpolation");

        assert!(
            error
                .to_string()
                .contains("exact transfer ephemeris is out of coverage")
        );
    }

    #[test]
    fn planning_request_execution_context_reuses_prepared_environment_for_prior_plan_advance() {
        let (ctx, spkezr_batch_calls, exact_transfer_grid_calls) = counting_context();
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::with_frame(10.0, [0.05, 0.0, 0.0], BurnFrame::Vnb),
        )])
        .expect("prior plan should build")
        .into_inner();
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            ctx,
        )
        .expect("typed planning request should build");

        let _ = request
            .execution_context()
            .expect("execution context should reuse the prepared environment");

        assert_eq!(
            spkezr_batch_calls.load(Ordering::SeqCst),
            2,
            "prior-plan execution should reuse the prepared environment instead of resolving again",
        );
        assert_eq!(
            exact_transfer_grid_calls.load(Ordering::SeqCst),
            0,
            "non-transfer objectives must not prepare a transfer ephemeris grid",
        );
    }

    #[test]
    fn planning_request_prepares_time_varying_body_access_for_flyby_windows() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Flyby {
                body: "moon".into(),
                periapsis_km: 100.0,
                window: TimeWindow {
                    earliest: 7_200.0,
                    latest: 43_200.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(
            body_state(&request.context, "moon", 7_200.0).is_some(),
            "flyby planning should prepare body access at the window start"
        );
        assert!(
            body_state(&request.context, "moon", 43_200.0).is_some(),
            "flyby planning should prepare body access through the arrival window"
        );
        assert_ne!(
            body_state(&request.context, "moon", 7_200.0),
            body_state(&request.context, "moon", 43_200.0),
            "flyby planning must not freeze body state at the request epoch"
        );
    }

    #[test]
    fn planning_request_prepares_time_varying_body_access_for_soi_waits() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::WaitFor {
                condition: WaitCondition::Event {
                    event: EventCondition::SoiEntry {
                        body: EventBodyRef::name("moon"),
                    },
                    occurrence: 1,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(
            body_state(&request.context, "moon", 0.0).is_some(),
            "event-oriented planning should prepare body access at the request epoch"
        );
        assert_ne!(
            body_state(&request.context, "moon", 0.0),
            body_state(
                &request.context,
                "moon",
                request.context.planning_window.latest
            ),
            "SOI searches must see body motion over the prepared planning horizon"
        );
    }

    #[test]
    fn planning_request_enriches_body_access_for_wait_events_outside_scenario_body_ids() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::WaitFor {
                condition: WaitCondition::Event {
                    event: EventCondition::SoiEntry {
                        body: EventBodyRef::name("moon"),
                    },
                    occurrence: 1,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(
            body_state(&request.context, "moon", 0.0).is_some(),
            "planning preparation should pre-resolve event bodies even when they are outside scenario body_ids"
        );
        assert_ne!(
            body_state(&request.context, "moon", 0.0),
            body_state(
                &request.context,
                "moon",
                request.context.planning_window.latest
            ),
            "prepared planning body access must stay time-varying across the planning horizon"
        );
    }

    #[test]
    fn planning_request_execution_context_enriches_prior_plan_body_requirements() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive({
            let mut burn = ImpulsiveBurnSpec::with_frame(10.0, [0.0, 0.1, 0.0], BurnFrame::Vnb);
            burn.frame.origin = FrameOriginRef::Body("moon".into());
            burn
        })])
        .expect("prior plan should build")
        .into_inner();

        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect("planning request should build");
        let execution_context = request.execution_context().expect(
            "execution-context materialization should pre-resolve named-body prior-plan requirements",
        );

        assert!(body_state(&execution_context, "moon", execution_context.epoch).is_some());
    }

    #[test]
    fn planning_request_rejects_unresolved_event_triggered_prior_command() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: Some([0.0, 10.0]),
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("prior plan should build")
        .into_inner();

        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect("planning request should still prepare a resolved runtime context");
        let err = request.execution_context().expect_err(
            "unresolved prior commands should fail during execution-context materialization",
        );

        assert!(err.to_string().contains("unresolved"));
    }
}
