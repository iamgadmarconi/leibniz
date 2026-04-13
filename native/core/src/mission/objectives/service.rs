use super::{
    planner::{execute_steps, merge_steps, refine_with_primer},
    request::PlanningRequest,
    types::{
        BurnTimingHint, DynamicsMode, ManeuverObjective, ObjectiveConstraints, PlanningContext,
        PlanningReport, PlanningResult, PreparedPlanningContext, SolverStrategy, TimeWindow,
        WaitCondition,
    },
};
use crate::mission::recipes::{
    RecipeRegistry,
    types::{RecipeInfo, StepKind},
};
/// ObjectivePlanner: stateful entry point for objective-based maneuver planning.
use crate::{
    dynamics::dynamics::providers::{
        DynamicsQuery, EnvironmentResolutionRequirements, ResolvedDynamicsData,
    },
    dynamics::integrators::{IntegratorConfig, IntegratorMethod},
    dynamics::maneuvers::types::{BurnTrigger, FiniteBurnDuration, ManeuverCommand, ManeuverPlan},
    dynamics::propagation::{
        DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
        PropagationRequest, PropagationService, SharedPropagationContext,
    },
    mission::scenario::{DynamicsSpec, ScenarioSpec},
    mission::spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    runtime::context::Context,
    runtime::errors::{LeibnizError, LeibnizResult},
    runtime::validation::{Validatable, Validated},
};

const DEFAULT_EVENT_SEARCH_WINDOW_S: f64 = 86_400.0;
const MIN_PREPARED_PLANNING_SPAN_S: f64 = 1.0;
const DEFAULT_PLANNING_MAX_BURNS: u32 = 2;

pub struct PlanningService;

impl PlanningService {
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn prepare(
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        scenario: &Validated<ScenarioSpec>,
        _spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        prior_plan: &ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPlanningContext> {
        let state_epoch = Some(initial_state_epoch(initial_state));
        let state = initial_state
            .to_state_vector()
            .try_into()
            .expect("translational planning state must have six elements");
        if let (Some(scenario_epoch), Some(spacecraft_epoch)) = (scenario.epoch_et(), state_epoch)
            && (scenario_epoch - spacecraft_epoch).abs() > f64::EPSILON
        {
            return Err(LeibnizError::validation(
                "scenario epoch_et must match spacecraft state epoch when both are provided",
            ));
        }
        if !scenario
            .frame()
            .eq_ignore_ascii_case(initial_state.frame().name())
        {
            return Err(LeibnizError::validation(
                "scenario frame must match spacecraft state frame",
            ));
        }

        let epoch = state_epoch.or(scenario.epoch_et()).unwrap_or(0.0);
        let time_origin_epoch = scenario.epoch_et().unwrap_or(epoch);
        let planning_window = derive_planning_window(objective, constraints, prior_plan, epoch);
        let resolve_times = planning_window_bounds(&planning_window);
        let requirements = planning_environment_requirements(objective, constraints, prior_plan)?;
        let environment =
            ctx.resolve_environment_with_requirements(scenario, &resolve_times, &requirements)?;
        let (mu, dynamics_mode) = planning_dynamics_mode(scenario.dynamics(), &environment)?;
        let model_spec = match scenario.dynamics() {
            DynamicsSpec::Hamiltonian { .. } => scenario.as_ref().to_model_spec()?,
            _ => environment.dynamics().to_model_spec()?,
        };

        Ok(PreparedPlanningContext {
            state,
            epoch,
            mu,
            dynamics_mode,
            integrator: planning_integrator(),
            planning_window,
            model_spec,
            time_origin_epoch,
            environment: std::sync::Arc::new(environment),
        })
    }

    pub(crate) fn execution_context(
        base_context: &PreparedPlanningContext,
        scenario: &Validated<ScenarioSpec>,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        prior_plan: &ManeuverPlan,
    ) -> LeibnizResult<PreparedPlanningContext> {
        if prior_plan.is_empty() {
            return Ok(base_context.clone());
        }

        prior_plan.clone().validate()?;
        let (executed_state, executed_epoch) = materialize_prior_plan_state(
            base_context,
            scenario,
            spacecraft,
            initial_state,
            prior_plan,
        )?;

        let mut context = base_context.clone();
        context.state = executed_state;
        context.epoch = executed_epoch;
        Ok(context)
    }

    pub fn plan(request: &PlanningRequest) -> LeibnizResult<PlanningResult> {
        request.plan()
    }

    pub fn list_available_recipes(request: &PlanningRequest) -> LeibnizResult<Vec<RecipeInfo>> {
        request.list_available_recipes()
    }
}

fn planning_dynamics_mode<E: DynamicsQuery + ?Sized>(
    scenario_dynamics: &DynamicsSpec,
    environment: &E,
) -> LeibnizResult<(f64, DynamicsMode)> {
    match (scenario_dynamics, environment.dynamics()) {
        (DynamicsSpec::TwoBody, ResolvedDynamicsData::TwoBody { mu }) => {
            Ok((*mu, DynamicsMode::TwoBody { mu: *mu }))
        }
        (DynamicsSpec::Cr3bp { .. }, ResolvedDynamicsData::Cr3bp { mass_ratio, .. }) => Ok((
            *mass_ratio,
            DynamicsMode::Cr3bp {
                mu_star: *mass_ratio,
            },
        )),
        (DynamicsSpec::NBody, ResolvedDynamicsData::NBody(data)) => {
            Ok((data.central_mu, DynamicsMode::NBody))
        }
        (DynamicsSpec::Hamiltonian { .. }, _) => Err(LeibnizError::validation(
            "objective planning does not support hamiltonian scenario dynamics",
        )),
        _ => Err(LeibnizError::runtime(
            "scenario-backed planner context could not resolve dynamics metadata",
        )),
    }
}

fn planning_environment_requirements(
    objective: &ManeuverObjective,
    constraints: &ObjectiveConstraints,
    prior_plan: &ManeuverPlan,
) -> LeibnizResult<EnvironmentResolutionRequirements> {
    let mut requirements = EnvironmentResolutionRequirements::default();
    for body_id in objective.referenced_body_ids()? {
        requirements = requirements.with_vector_body(&body_id);
    }
    for body_id in constraints.referenced_body_ids()? {
        requirements = requirements.with_vector_body(&body_id);
    }
    for body_id in prior_plan.referenced_body_ids()? {
        requirements = requirements.with_vector_body(&body_id);
    }
    Ok(requirements)
}

fn planning_integrator() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 0,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: f64::INFINITY,
        min_step: 1.0e-15,
        max_steps: 100_000,
    }
}

fn initial_state_epoch(initial_state: &SpacecraftState) -> f64 {
    match initial_state.time() {
        TimeTag::EphemerisTime(epoch)
        | TimeTag::RelativeSeconds(epoch)
        | TimeTag::Nondimensional(epoch) => *epoch,
    }
}

fn materialize_prior_plan_state(
    base_context: &PreparedPlanningContext,
    scenario: &Validated<ScenarioSpec>,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    prior_plan: &ManeuverPlan,
) -> LeibnizResult<([f64; 6], f64)> {
    let start_epoch = initial_state_epoch(initial_state);
    let execution_end = base_context
        .planning_window
        .latest
        .max(start_epoch + MIN_PREPARED_PLANNING_SPAN_S)
        .max(start_epoch);
    let request = prior_plan_execution_request(
        base_context,
        scenario,
        spacecraft,
        initial_state,
        prior_plan,
        vec![start_epoch, execution_end],
    )?;
    let response = propagate_prior_plan_with_shared_context(
        request,
        base_context.shared_propagation_context(),
    )?;
    let report = response.maneuver_report.as_ref().ok_or_else(|| {
        LeibnizError::runtime("prior maneuver execution did not return a maneuver execution report")
    })?;
    if report
        .outcomes
        .iter()
        .any(|outcome| outcome.completed_epoch_et.is_none())
    {
        return Err(LeibnizError::validation(format!(
            "prior maneuver execution left unresolved commands: {:?}",
            report
                .outcomes
                .iter()
                .filter(|outcome| outcome.completed_epoch_et.is_none())
                .map(|outcome| outcome.command_index)
                .collect::<Vec<_>>()
        )));
    }

    let executed_epoch = report
        .outcomes
        .iter()
        .filter_map(|outcome| outcome.completed_epoch_et)
        .max_by(|left, right| left.total_cmp(right))
        .ok_or_else(|| {
            LeibnizError::validation(
                "prior maneuver execution did not execute any commands within the prepared planning window",
            )
        })?;
    let executed_state = extract_executed_state(&response, executed_epoch)?;

    Ok((executed_state, executed_epoch))
}

fn prior_plan_execution_request(
    base_context: &PreparedPlanningContext,
    scenario: &Validated<ScenarioSpec>,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    prior_plan: &ManeuverPlan,
    t_eval: Vec<f64>,
) -> LeibnizResult<PropagationRequest> {
    let mut integrator = base_context.integrator;
    let execution_span = (t_eval[t_eval.len() - 1] - t_eval[0]).max(MIN_PREPARED_PLANNING_SPAN_S);
    let recommended_max_step = (execution_span / 200.0).max(1.0).min(120.0);
    if !integrator.max_step.is_finite() || integrator.max_step > recommended_max_step {
        integrator.max_step = recommended_max_step;
    }
    let options = PropagationOptions::new(
        t_eval,
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?
    .with_output_sampling(crate::dynamics::propagation::OutputSampling::RuntimeAcceptedSteps);

    PropagationRequest::from_scenario_spec_with_spacecraft_state(
        scenario.clone(),
        spacecraft.clone(),
        initial_state.clone(),
        options,
        prior_plan.clone(),
    )
}

fn propagate_prior_plan_with_shared_context(
    request: PropagationRequest,
    shared_context: SharedPropagationContext,
) -> LeibnizResult<crate::dynamics::propagation::PropagationResponse> {
    PropagationService::prepare_with_shared_context(request, shared_context)
        .and_then(PropagationService::run)
}

fn extract_executed_state(
    response: &crate::dynamics::propagation::PropagationResponse,
    executed_epoch: f64,
) -> LeibnizResult<[f64; 6]> {
    const EXECUTED_EPOCH_TOL_S: f64 = 1.0e-6;

    let state_index = response
        .trajectory
        .times()
        .iter()
        .position(|time| (*time - executed_epoch).abs() <= EXECUTED_EPOCH_TOL_S)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "prior maneuver execution did not preserve a trajectory sample at epoch {executed_epoch}"
            ))
        })?;
    let state = response.trajectory.typed_state_at_index(state_index)?;
    let (position, velocity) = state.translational_components()?;

    Ok([
        position[0],
        position[1],
        position[2],
        velocity[0],
        velocity[1],
        velocity[2],
    ])
}

fn derive_planning_window(
    objective: &ManeuverObjective,
    constraints: &ObjectiveConstraints,
    prior_plan: &ManeuverPlan,
    epoch: f64,
) -> TimeWindow {
    let base_horizon = default_planning_horizon(constraints.max_burns);
    let mut earliest = epoch;
    let mut latest = epoch + base_horizon;

    extend_window_for_constraints(constraints, epoch, base_horizon, &mut earliest, &mut latest);
    extend_window_for_objective(objective, epoch, base_horizon, &mut earliest, &mut latest);
    extend_window_for_prior_plan(prior_plan, epoch, base_horizon, &mut earliest, &mut latest);

    if !latest.is_finite() || latest <= earliest {
        latest = earliest + MIN_PREPARED_PLANNING_SPAN_S;
    }

    TimeWindow { earliest, latest }
}

fn extend_window_for_prior_plan(
    prior_plan: &ManeuverPlan,
    epoch: f64,
    base_horizon: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    for command in prior_plan.commands() {
        match command {
            ManeuverCommand::Impulsive(burn) => {
                extend_window_for_trigger(&burn.trigger, epoch, 0.0, earliest, latest);
            }
            ManeuverCommand::Finite(finite_burn) => {
                let extra_duration = match &finite_burn.duration {
                    FiniteBurnDuration::FixedSeconds(seconds) => *seconds,
                    FiniteBurnDuration::UntilEvent(_) => DEFAULT_EVENT_SEARCH_WINDOW_S,
                    FiniteBurnDuration::UntilDepletion => base_horizon,
                };
                extend_window_for_trigger(
                    &finite_burn.trigger,
                    epoch,
                    extra_duration,
                    earliest,
                    latest,
                );
            }
        }
    }
}

fn extend_window_for_trigger(
    trigger: &BurnTrigger,
    epoch: f64,
    extra_duration: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    match trigger {
        BurnTrigger::Epoch(trigger_epoch) => {
            *earliest = earliest.min(*trigger_epoch);
            *latest = latest.max(*trigger_epoch + extra_duration.max(0.0));
        }
        BurnTrigger::Event(trigger) => {
            let window_start = trigger.window.map(|window| window[0]).unwrap_or(epoch);
            let default_window_end =
                epoch + DEFAULT_EVENT_SEARCH_WINDOW_S * (trigger.occurrence.max(1) as f64 + 1.0);
            let window_end = trigger
                .window
                .map(|window| window[1])
                .unwrap_or(default_window_end);
            *earliest = earliest.min(window_start + trigger.offset.min(0.0));
            *latest = latest.max(window_end + trigger.offset.max(0.0) + extra_duration.max(0.0));
        }
    }
}

fn extend_window_for_constraints(
    constraints: &ObjectiveConstraints,
    epoch: f64,
    base_horizon: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    if let Some(window) = constraints.time_window {
        *earliest = earliest.min(window.earliest);
        *latest = latest.max(window.latest);
    }

    match &constraints.burn_timing {
        BurnTimingHint::Free => {}
        BurnTimingHint::AtEvent(_event) => {
            *latest = latest.max(epoch + base_horizon);
        }
        BurnTimingHint::NearEpoch { epoch, tolerance_s } => {
            *earliest = earliest.min(epoch - tolerance_s);
            *latest = latest.max(epoch + tolerance_s);
        }
        BurnTimingHint::WithinWindow(window) => {
            *earliest = earliest.min(window.earliest);
            *latest = latest.max(window.latest);
        }
    }
}

fn extend_window_for_objective(
    objective: &ManeuverObjective,
    epoch: f64,
    base_horizon: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    match objective {
        ManeuverObjective::MatchElement { epoch_ref, .. }
        | ManeuverObjective::MatchPlane { epoch_ref, .. }
        | ManeuverObjective::CoplanarTransfer { epoch_ref, .. } => match epoch_ref {
            crate::mission::objectives::types::EpochRef::Fixed(reference_epoch) => {
                *earliest = earliest.min(*reference_epoch);
                *latest = latest.max(*reference_epoch);
            }
            crate::mission::objectives::types::EpochRef::AtManeuver => {
                *latest = latest.max(epoch + base_horizon);
            }
        },
        ManeuverObjective::Rendezvous { window, .. }
        | ManeuverObjective::Flyby { window, .. }
        | ManeuverObjective::OrbitInsertion { window, .. } => {
            *earliest = earliest.min(window.earliest);
            *latest = latest.max(window.latest + base_horizon);
        }
        ManeuverObjective::WaitFor { condition } => match condition {
            WaitCondition::Duration(dt) => {
                *latest = latest.max(epoch + dt.max(0.0));
            }
            WaitCondition::Epoch(target_epoch) => {
                *earliest = earliest.min(*target_epoch);
                *latest = latest.max(*target_epoch);
            }
            WaitCondition::Event { occurrence, .. } => {
                *latest = latest.max(
                    epoch + DEFAULT_EVENT_SEARCH_WINDOW_S * ((*occurrence).max(1) as f64 + 1.0),
                );
            }
        },
        ManeuverObjective::Sequence { objectives } => {
            for sub_objective in objectives {
                extend_window_for_objective(sub_objective, epoch, base_horizon, earliest, latest);
            }
        }
        ManeuverObjective::MultiBodyTour { legs } => {
            for leg in legs {
                *earliest = earliest.min(leg.window.earliest);
                *latest = latest.max(leg.window.latest + base_horizon);
            }
        }
        _ => {}
    }
}

fn default_planning_horizon(max_burns: Option<u32>) -> f64 {
    let command_limit = max_burns.unwrap_or(DEFAULT_PLANNING_MAX_BURNS).max(1) as f64;
    DEFAULT_EVENT_SEARCH_WINDOW_S * command_limit
}

fn planning_window_bounds(planning_window: &TimeWindow) -> [f64; 2] {
    let start = planning_window.earliest;
    let end = planning_window
        .latest
        .max(planning_window.earliest + MIN_PREPARED_PLANNING_SPAN_S);
    [start, end]
}

pub(crate) struct ObjectivePlanner {
    registry: RecipeRegistry,
}

impl ObjectivePlanner {
    pub fn new() -> Self {
        Self {
            registry: RecipeRegistry::new(),
        }
    }

    /// Plan a maneuver to achieve the given objective.
    pub fn plan(
        &self,
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        strategy: SolverStrategy,
        context: &PlanningContext,
    ) -> LeibnizResult<PlanningResult> {
        // Handle Sequence objectives by recursively planning each sub-objective
        if let ManeuverObjective::Sequence { objectives } = objective {
            return self.plan_sequence(objectives, constraints, strategy, context);
        }

        // Resolve the best recipe
        let (recipe, _score) = self.registry.resolve(objective, context).ok_or_else(|| {
            LeibnizError::validation(format!("no recipe found for objective: {objective:?}"))
        })?;

        let recipe_name = recipe.name().to_string();
        // Decompose objective into steps
        let steps = recipe.decompose(objective, context)?;

        if steps.is_empty() {
            return Ok(PlanningResult {
                plan: crate::dynamics::maneuvers::types::ManeuverPlan::default(),
                report: PlanningReport {
                    converged: true,
                    recipe_used: recipe_name,
                    steps_completed: vec![],
                    diagnostics: None,
                    primer_refined: false,
                    element_targets: None,
                    capture_body: None,
                },
            });
        }

        // Execute steps
        let step_results = execute_steps(&steps, context, context.integrator, strategy)?;

        // Merge into final result
        let mut result = merge_steps(step_results, &recipe_name)?;

        // Extract capture body name from recipe steps for VNB frame resolution
        result.report.capture_body = steps.iter().find_map(|s| {
            if let StepKind::Capture { body: Some(b), .. } = &s.kind {
                Some(b.clone())
            } else {
                None
            }
        });

        // Attach element targets for primer-in-the-loop re-optimization
        let element_targets: Vec<_> = steps
            .iter()
            .filter_map(|step| {
                if let StepKind::ElementTarget { targets, .. } = &step.kind {
                    Some(targets.clone())
                } else {
                    None
                }
            })
            .flatten()
            .collect();
        if !element_targets.is_empty() {
            result.report.element_targets = Some(element_targets);
        }

        // Primer vector refinement (optional, requires ≥2 burns)
        if constraints.primer_refine {
            result = refine_with_primer(&result, context, context.integrator);
        }

        // Apply constraints: filter out burns exceeding budget
        if let Some(max_dv) = constraints.max_total_dv_km_s
            && result.plan.impulsive_delta_v_sum_km_s() > max_dv
        {
            result.report.converged = false;
        }
        if let Some(max_burns) = constraints.max_burns
            && result.plan.impulsive_burns().count() > max_burns as usize
        {
            let mut kept_impulsive = 0usize;
            let commands = result
                .plan
                .commands()
                .iter()
                .cloned()
                .take_while(|command| match command {
                    ManeuverCommand::Impulsive(_) => {
                        if kept_impulsive >= max_burns as usize {
                            false
                        } else {
                            kept_impulsive += 1;
                            true
                        }
                    }
                    ManeuverCommand::Finite(_) => true,
                })
                .collect();
            result.plan =
                crate::dynamics::maneuvers::types::ManeuverPlan::new(commands)?.into_inner();
        }

        Ok(result)
    }

    /// Plan a sequence of sub-objectives, threading state between them.
    fn plan_sequence(
        &self,
        objectives: &[ManeuverObjective],
        constraints: &ObjectiveConstraints,
        strategy: SolverStrategy,
        context: &PlanningContext,
    ) -> LeibnizResult<PlanningResult> {
        let mut all_step_results = Vec::new();
        let mut all_commands = Vec::new();
        let mut current_ctx = context.clone();
        let mut recipe_names = Vec::new();

        for sub_objective in objectives {
            let sub_result = self.plan(sub_objective, constraints, strategy, &current_ctx)?;

            // Update context for next sub-objective
            if let Some(last_step) = sub_result.report.steps_completed.last() {
                current_ctx.state = last_step.final_state;
                current_ctx.epoch = last_step.final_epoch;
            }

            recipe_names.push(sub_result.report.recipe_used);
            all_commands.extend(sub_result.plan.commands().iter().cloned());
            all_step_results.extend(sub_result.report.steps_completed);
        }

        let mut result = PlanningResult {
            plan: crate::dynamics::maneuvers::types::ManeuverPlan::new(all_commands)?.into_inner(),
            report: PlanningReport {
                converged: true,
                recipe_used: format!("Sequence({})", recipe_names.join(", ")),
                steps_completed: all_step_results,
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            },
        };

        // Primer vector refinement on the merged sequence result.
        if constraints.primer_refine {
            result = refine_with_primer(&result, context, context.integrator);
        }

        Ok(result)
    }

    /// List all recipes applicable to the given objective and context.
    pub fn list_available(
        &self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> Vec<RecipeInfo> {
        self.registry.list_applicable(objective, context)
    }
}

impl Default for ObjectivePlanner {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod architecture_tests {
    #[test]
    fn production_surface_uses_dynamics_facet_without_resolved_environment_signatures() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("DynamicsQuery + ?Sized"),
            "planning service should narrow dynamics preparation to the dynamics facet",
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "planning service production surface should not depend on ResolvedEnvironment",
        );
    }
}
