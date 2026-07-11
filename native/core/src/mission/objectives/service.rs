use super::{
    planner::{execute_steps, finalize_planning_result, merge_steps, refine_with_primer},
    request::PlanningRequest,
    types::{
        BurnTimingHint, DynamicsMode, ManeuverObjective, ObjectiveConstraints, ObjectiveTreeBudget,
        PlanningResult, PreparedPlanningContext, SolverStrategy, TimeWindow, WaitCondition,
    },
};
use crate::mission::recipes::{
    RecipeRegistry,
    types::{BallisticEncounterCompletion, RecipeInfo, StepKind},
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
    dynamics::transfers::scan::{PreparedBodyEphemeris, planning_transfer_arrival_epochs},
    mission::scenario::{DynamicsSpec, ScenarioSpec},
    mission::spacecraft::{Spacecraft, SpacecraftState},
    runtime::context::Context,
    runtime::errors::{LeibnizError, LeibnizResult},
    runtime::validation::{Validatable, Validated},
};

const DEFAULT_EVENT_SEARCH_WINDOW_S: f64 = 86_400.0;
const MIN_PREPARED_PLANNING_SPAN_S: f64 = 1.0;
const DEFAULT_PLANNING_MAX_BURNS: u32 = 2;

pub struct PlanningService;

impl PlanningService {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub(crate) fn prepare(
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        scenario: &Validated<ScenarioSpec>,
        _spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        prior_plan: &ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPlanningContext> {
        objective.validate()?;
        constraints.validate()?;
        let epoch = initial_state_epoch(initial_state, scenario.epoch_et())?;
        let state: [f64; 6] = initial_state.to_state_vector().try_into().map_err(|_| {
            LeibnizError::validation(
                "objective planning requires a six-element translational spacecraft state",
            )
        })?;
        if !scenario
            .frame()
            .eq_ignore_ascii_case(initial_state.frame().name())
        {
            return Err(LeibnizError::validation(
                "scenario frame must match spacecraft state frame",
            ));
        }

        let time_origin_epoch = scenario.epoch_et().unwrap_or(epoch);
        let planning_window = derive_planning_window(objective, constraints, prior_plan, epoch);
        let mut resolve_times = planning_window_bounds(&planning_window);
        for t in resolve_times.iter_mut() {
            *t -= time_origin_epoch;
        }
        let requirements = planning_environment_requirements(objective, constraints, prior_plan)?;
        let environment =
            ctx.resolve_environment_with_requirements(scenario, &resolve_times, &requirements)?;
        let _ = planning_dynamics_mode(scenario.dynamics(), &environment)?;
        let model_spec = match scenario.dynamics() {
            DynamicsSpec::Hamiltonian { .. } => scenario.as_ref().to_model_spec()?,
            _ => environment.dynamics().to_model_spec()?,
        };

        let context = PreparedPlanningContext::new(
            state,
            epoch,
            planning_integrator(),
            planning_window,
            model_spec,
            time_origin_epoch,
            std::sync::Arc::new(environment),
        )?;
        let body_transfer_ephemerides =
            prepare_body_transfer_ephemerides(objective, scenario, &ctx)?;
        Ok(context.with_body_transfer_ephemerides(body_transfer_ephemerides))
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

#[derive(Debug, Clone, PartialEq)]
struct BodyTransferEphemerisRequest {
    body: crate::environment::bodies::BodyRegistryKey,
    earliest_epoch: f64,
    latest_epoch: f64,
}

fn prepare_body_transfer_ephemerides(
    objective: &ManeuverObjective,
    scenario: &Validated<ScenarioSpec>,
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<PreparedBodyEphemeris>> {
    let mut requests = Vec::new();
    collect_body_transfer_ephemeris_requests(objective, &mut requests);
    if requests.is_empty() {
        return Ok(Vec::new());
    }

    let central_body_key = scenario.central_body().ok_or_else(|| {
        LeibnizError::validation("body-transfer planning requires a scenario central-body identity")
    })?;
    let central_body = ctx.bodies().get_by_key(central_body_key).ok_or_else(|| {
        LeibnizError::validation(format!(
            "body-transfer planning central body '{central_body_key}' is not registered"
        ))
    })?;

    requests
        .into_iter()
        .map(|request| {
            let target_body = ctx.bodies().get_by_key(&request.body).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "body-transfer planning target '{}' is not registered",
                    request.body
                ))
            })?;
            let epochs =
                planning_transfer_arrival_epochs(request.earliest_epoch, request.latest_epoch)?;
            let states = target_body.states_at(&epochs, central_body, scenario.frame(), ctx)?;
            PreparedBodyEphemeris::new(
                request.body,
                central_body_key.clone(),
                scenario.frame().to_string(),
                request.earliest_epoch,
                request.latest_epoch,
                epochs,
                states,
            )
        })
        .collect()
}

fn collect_body_transfer_ephemeris_requests(
    objective: &ManeuverObjective,
    requests: &mut Vec<BodyTransferEphemerisRequest>,
) {
    let mut pending = vec![objective];
    while let Some(objective) = pending.pop() {
        let candidate = match objective {
            ManeuverObjective::Rendezvous { body, window }
            | ManeuverObjective::Flyby { body, window, .. }
            | ManeuverObjective::OrbitInsertion { body, window, .. } => {
                Some(BodyTransferEphemerisRequest {
                    body: body.clone(),
                    earliest_epoch: window.earliest,
                    latest_epoch: window.latest,
                })
            }
            ManeuverObjective::Sequence { objectives } => {
                pending.extend(objectives.iter().rev());
                None
            }
            _ => None,
        };

        if let Some(candidate) = candidate
            && !requests.iter().any(|existing| {
                existing.body == candidate.body
                    && existing.earliest_epoch.to_bits() == candidate.earliest_epoch.to_bits()
                    && existing.latest_epoch.to_bits() == candidate.latest_epoch.to_bits()
            })
        {
            requests.push(candidate);
        }
    }
}

fn planning_dynamics_mode<E: DynamicsQuery + ?Sized>(
    scenario_dynamics: &DynamicsSpec,
    environment: &E,
) -> LeibnizResult<(f64, DynamicsMode)> {
    match (scenario_dynamics, environment.dynamics()) {
        (DynamicsSpec::TwoBody, ResolvedDynamicsData::TwoBody { mu }) => {
            Ok((mu.raw(), DynamicsMode::TwoBody { mu: mu.raw() }))
        }
        (DynamicsSpec::Cr3bp { .. }, ResolvedDynamicsData::Cr3bp { mass_ratio, .. }) => Ok((
            mass_ratio.raw(),
            DynamicsMode::Cr3bp {
                mu_star: mass_ratio.raw(),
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

fn initial_state_epoch(
    initial_state: &SpacecraftState,
    scenario_epoch: Option<f64>,
) -> LeibnizResult<f64> {
    initial_state
        .time()
        .physical_request_epoch(scenario_epoch, "objective planning")
}

fn materialize_prior_plan_state(
    base_context: &PreparedPlanningContext,
    scenario: &Validated<ScenarioSpec>,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    prior_plan: &ManeuverPlan,
) -> LeibnizResult<([f64; 6], f64)> {
    let start_epoch = initial_state_epoch(initial_state, scenario.epoch_et())?;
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

    let trajectory_epoch = response.trajectory.metadata().epoch_et.unwrap_or(0.0);
    let executed_time = executed_epoch - trajectory_epoch;
    if !executed_time.is_finite() {
        return Err(LeibnizError::validation(
            "prior maneuver execution produced a non-finite trajectory-relative time",
        ));
    }

    let state_index = response
        .trajectory
        .times()
        .iter()
        .position(|time| (*time - executed_time).abs() <= EXECUTED_EPOCH_TOL_S)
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
                epoch + DEFAULT_EVENT_SEARCH_WINDOW_S * (trigger.occurrence as f64 + 1.0);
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
    let mut pending = vec![objective];
    while let Some(objective) = pending.pop() {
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
                    *latest = latest
                        .max(epoch + DEFAULT_EVENT_SEARCH_WINDOW_S * (*occurrence as f64 + 1.0));
                }
            },
            ManeuverObjective::Sequence { objectives } => {
                pending.extend(objectives.iter().rev());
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
        context: &PreparedPlanningContext,
    ) -> LeibnizResult<PlanningResult> {
        ObjectiveTreeBudget::for_objective_with_strategy(objective, strategy)?;
        objective.validate()?;
        constraints.validate()?;
        // Resolve the best recipe
        let (recipe, _score) = self.registry.resolve(objective, context).ok_or_else(|| {
            LeibnizError::validation(format!("no recipe found for objective: {objective:?}"))
        })?;

        let recipe_name = recipe.name().to_string();
        // Decompose objective into steps
        let steps = recipe.decompose(objective, context)?;

        // Execute steps
        let step_results = execute_steps(
            self,
            &steps,
            constraints,
            context,
            context.integrator,
            strategy,
        )?;

        // Merge into final result
        let mut result = merge_steps(step_results, &recipe_name)?;

        // Extract capture body name from recipe steps for VNB frame resolution
        result.report.capture_body = steps.iter().find_map(|s| match &s.kind {
            StepKind::Capture { encounter, .. } => Some(encounter.body().clone()),
            StepKind::BallisticEncounter {
                selected_encounter,
                completion: BallisticEncounterCompletion::OrbitInsertion { .. },
            } => Some(selected_encounter.intent().body().clone()),
            _ => None,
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
            return refine_with_primer(&result, context, context.integrator, constraints);
        }

        finalize_planning_result(result, context, constraints)
    }

    /// List all recipes applicable to the given objective and context.
    pub fn list_available(
        &self,
        objective: &ManeuverObjective,
        context: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeInfo>> {
        objective.validate()?;
        Ok(self.registry.list_applicable(objective, context))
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

    #[test]
    fn objective_planner_plan_does_not_special_case_sequence_objectives() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);
        let sequence_branch = concat!(
            "if let ManeuverObjective::Sequence ",
            "{ objectives } = objective"
        );

        assert!(
            !production_surface.contains(sequence_branch),
            "sequence planning should flow through recipe decomposition, not a planner branch",
        );
        assert!(
            !production_surface.contains("fn plan_sequence("),
            "sequence planning helper should no longer exist on the planner boundary",
        );
    }
}
