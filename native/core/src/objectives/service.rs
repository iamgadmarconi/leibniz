use std::sync::Arc;

use super::{
    planner::{execute_steps, merge_steps, refine_with_primer},
    types::{
        BurnTimingHint, DynamicsMode, ManeuverObjective, ObjectiveConstraints, PlanningContext,
        PlanningReport, PlanningResult, PreparedPlanningContext, SolverStrategy, TimeWindow,
        WaitCondition,
    },
};
use crate::recipes::{
    RecipeRegistry,
    types::{RecipeInfo, StepKind},
};
/// ObjectivePlanner: stateful entry point for objective-based maneuver planning.
use crate::{
    context::Context,
    dynamics::providers::{ResolvedDynamicsData, ResolvedEnvironment},
    errors::{LeibnizError, LeibnizResult},
    integrators::{IntegratorConfig, IntegratorMethod},
    maneuvers::types::{
        BurnTrigger, FiniteBurnDuration, ManeuverCommand, ManeuverPlan, ManeuverTrajectory,
    },
    numerics::math::{orbital_period, split_pos_vel},
    propagation::{
        DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
        PropagationRequest, PropagationService,
    },
    scenario::{DynamicsSpec, ScenarioSpec},
    spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    transfers::kepler::ic2par_ta,
    transfers::mga::BodyEphemerisTable,
    validation::{Validatable, Validated},
};

const DEFAULT_EVENT_SEARCH_WINDOW_S: f64 = 86_400.0;
const MIN_PREPARED_PLANNING_SPAN_S: f64 = 1.0;
const DEFAULT_PLANNING_MAX_BURNS: u32 = 2;
const PRIOR_PLAN_REPLAY_POST_COMMAND_EPS_S: f64 = 1.0e-6;
const PLANNING_EPHEMERIS_SAMPLES: usize = 200;
const MIN_PLANNING_EPHEMERIS_SPAN_S: f64 = 1.0;

pub struct PlanningService;

impl PlanningService {
    #[expect(clippy::too_many_arguments)]
    pub fn prepare(
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        scenario: &Validated<ScenarioSpec>,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        prior_plan: &ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPlanningContext> {
        let state_epoch = Some(initial_state_epoch(initial_state));
        let state = initial_state
            .to_state_vector()
            .try_into()
            .expect("translational planning state must have six elements");
        if let (Some(scenario_epoch), Some(spacecraft_epoch)) = (scenario.epoch_et, state_epoch)
            && (scenario_epoch - spacecraft_epoch).abs() > f64::EPSILON
        {
            return Err(LeibnizError::validation(
                "scenario epoch_et must match spacecraft state epoch when both are provided",
            ));
        }
        if !scenario
            .frame
            .eq_ignore_ascii_case(&initial_state.frame.name)
        {
            return Err(LeibnizError::validation(
                "scenario frame must match spacecraft state frame",
            ));
        }

        let epoch = state_epoch.or(scenario.epoch_et).unwrap_or(0.0);
        let planning_mu = seed_mu_for_planning_window(scenario, ctx)?;
        let planning_window = derive_planning_window(
            objective,
            constraints,
            prior_plan,
            state,
            epoch,
            planning_mu,
        );
        let resolve_times = planning_window_bounds(&planning_window);
        let environment = ctx.resolve_environment(scenario, &resolve_times)?;
        let (mu, dynamics_mode) = planning_dynamics_mode(&scenario.dynamics, &environment)?;

        let integrator = planning_integrator();
        let mut context = PreparedPlanningContext {
            state,
            epoch,
            mu,
            dynamics_mode,
            integrator: integrator.clone(),
            planning_window,
            body_ephemerides: prepare_planning_body_access(
                &environment,
                &scenario.frame,
                planning_window,
                ctx,
            )?,
            central_body_radius: environment.central_body().map(|body| body.radius_km),
        };

        if !prior_plan.is_empty() {
            prior_plan.clone().validate()?;
            let (replayed_state, replayed_epoch) = replay_prior_plan(
                scenario,
                spacecraft,
                initial_state,
                prior_plan,
                planning_window,
                &integrator,
                ctx,
            )?;
            context.state = replayed_state;
            context.epoch = replayed_epoch;
        }

        Ok(context)
    }
}

fn planning_dynamics_mode(
    scenario_dynamics: &DynamicsSpec,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<(f64, DynamicsMode)> {
    match (scenario_dynamics, environment.dynamics()) {
        (DynamicsSpec::TwoBody { .. }, ResolvedDynamicsData::TwoBody { mu }) => {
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
        (DynamicsSpec::Custom { .. }, _) => Err(LeibnizError::validation(
            "objective planning does not support custom scenario dynamics",
        )),
        _ => Err(LeibnizError::runtime(
            "scenario-backed planner context could not resolve dynamics metadata",
        )),
    }
}

fn seed_mu_for_planning_window(scenario: &ScenarioSpec, ctx: Context<'_>) -> LeibnizResult<f64> {
    match &scenario.dynamics {
        DynamicsSpec::TwoBody { mu } => Ok(mu.raw()),
        DynamicsSpec::Cr3bp { system, mu, .. } => {
            if let Some(mu) = mu {
                Ok(mu.raw())
            } else if let Some(system_id) = system {
                Ok(crate::cr3bp::named_system(system_id)?.mu)
            } else {
                Err(LeibnizError::validation(
                    "cr3bp dynamics requires a system or mu",
                ))
            }
        }
        DynamicsSpec::NBody => {
            let central_body = scenario
                .central_body
                .as_ref()
                .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?;
            ctx.bodies()
                .get(central_body.as_str())
                .map(|body| body.mu_km3_s2)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "unknown central body '{}'",
                        central_body.as_str()
                    ))
                })
        }
        DynamicsSpec::Hamiltonian { .. } => Err(LeibnizError::validation(
            "objective planning does not support hamiltonian scenario dynamics",
        )),
        DynamicsSpec::Custom { .. } => Err(LeibnizError::validation(
            "objective planning does not support custom scenario dynamics",
        )),
    }
}

fn prepare_planning_body_access(
    environment: &ResolvedEnvironment,
    frame: &str,
    planning_window: TimeWindow,
    ctx: Context<'_>,
) -> LeibnizResult<Option<Arc<Vec<BodyEphemerisTable>>>> {
    if environment.body_order().is_empty() {
        return Ok(None);
    }
    let observer = environment
        .central_body()
        .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?;
    let observer_id = observer.naif_id.to_string();
    let sample_times = planning_sample_times(planning_window);
    let mut tables = Vec::with_capacity(environment.body_order().len());

    for body_id in environment.body_order() {
        let body = environment.resolved_body(body_id).ok_or_else(|| {
            LeibnizError::runtime(format!(
                "planning preparation requires resolved body metadata for '{}'",
                body_id.as_str()
            ))
        })?;
        let (positions, velocities) = if body.naif_id == observer.naif_id {
            (
                vec![0.0; sample_times.len() * 3],
                vec![0.0; sample_times.len() * 3],
            )
        } else {
            let states = ctx.spice().spkezr_batch(
                &body.naif_id.to_string(),
                &sample_times,
                frame,
                "NONE",
                &observer_id,
            )?;
            let mut positions = Vec::with_capacity(states.len() * 3);
            let mut velocities = Vec::with_capacity(states.len() * 3);
            for state in &states {
                positions.extend_from_slice(&state[..3]);
                velocities.extend_from_slice(&state[3..]);
            }
            (positions, velocities)
        };

        tables.push(BodyEphemerisTable {
            body_id: body.key.clone(),
            mu: body.mu_km3_s2,
            radius_km: body.radius_km,
            soi_radius_km: environment.soi_radius_km(body_id).ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "planning preparation requires SOI metadata for '{}'",
                    body_id.as_str()
                ))
            })?,
            min_flyby_altitude_km: body.physical.min_flyby_altitude_km,
            times: sample_times.clone(),
            positions,
            velocities,
        });
    }

    Ok(Some(Arc::new(tables)))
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
    match initial_state.time {
        TimeTag::EphemerisTime(epoch)
        | TimeTag::RelativeSeconds(epoch)
        | TimeTag::Nondimensional(epoch) => epoch,
    }
}

fn replay_prior_plan(
    scenario: &Validated<ScenarioSpec>,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    prior_plan: &ManeuverPlan,
    planning_window: TimeWindow,
    integrator: &IntegratorConfig,
    ctx: Context<'_>,
) -> LeibnizResult<([f64; 6], f64)> {
    let start_epoch = initial_state_epoch(initial_state);
    let has_event_trigger = prior_plan.commands().iter().any(|command| match command {
        ManeuverCommand::Impulsive(burn) => matches!(burn.trigger, BurnTrigger::Event(_)),
        ManeuverCommand::Finite(finite_burn) => {
            matches!(finite_burn.trigger, BurnTrigger::Event(_))
        }
    });
    let discovery_end = planning_window
        .latest
        .max(start_epoch + MIN_PREPARED_PLANNING_SPAN_S)
        .max(
            has_event_trigger
                .then_some(start_epoch + DEFAULT_EVENT_SEARCH_WINDOW_S)
                .unwrap_or(start_epoch),
        );
    let discovery = PropagationService::propagate(
        prior_plan_replay_request(
            scenario,
            spacecraft,
            initial_state,
            prior_plan,
            vec![start_epoch, discovery_end],
            integrator.clone(),
        )?,
        ctx,
    )?;
    let discovery_report = discovery.maneuver_report.as_ref().ok_or_else(|| {
        LeibnizError::runtime("prior maneuver replay did not return a maneuver execution report")
    })?;
    if discovery_report
        .outcomes
        .iter()
        .any(|outcome| outcome.executed_epoch_et.is_none())
    {
        return Err(LeibnizError::validation(format!(
            "prior maneuver replay left unresolved commands: {:?}",
            discovery_report
                .outcomes
                .iter()
                .filter(|outcome| outcome.executed_epoch_et.is_none())
                .map(|outcome| outcome.command_index)
                .collect::<Vec<_>>()
        )));
    }

    let replay_epoch = discovery_report
        .outcomes
        .iter()
        .filter_map(|outcome| outcome.executed_epoch_et)
        .max_by(|left, right| left.total_cmp(right))
        .ok_or_else(|| {
            LeibnizError::validation(
                "prior maneuver replay did not execute any commands within the prepared planning window",
            )
        })?;
    let materialize_end = replay_epoch + PRIOR_PLAN_REPLAY_POST_COMMAND_EPS_S;
    let materialized = PropagationService::propagate_maneuver_plan(
        prior_plan_replay_request(
            scenario,
            spacecraft,
            initial_state,
            prior_plan,
            vec![start_epoch, materialize_end],
            integrator.clone(),
        )?,
        ctx,
    )?;
    let materialized_epoch = materialized
        .burn_epochs
        .iter()
        .copied()
        .filter(|epoch| epoch.is_finite())
        .max_by(|left, right| left.total_cmp(right))
        .or_else(|| {
            materialized
                .finite_burns
                .iter()
                .map(|burn| burn.end_time)
                .filter(|epoch| epoch.is_finite())
                .max_by(|left, right| left.total_cmp(right))
        })
        .unwrap_or(replay_epoch);
    let replayed_state =
        extract_replayed_state(&materialized, materialized_epoch, materialize_end)?;

    Ok((replayed_state, materialized_epoch))
}

fn prior_plan_replay_request(
    scenario: &Validated<ScenarioSpec>,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    prior_plan: &ManeuverPlan,
    t_eval: Vec<f64>,
    integrator: IntegratorConfig,
) -> LeibnizResult<PropagationRequest> {
    let mut replay_integrator = integrator;
    let replay_span =
        (t_eval[t_eval.len() - 1] - t_eval[0]).max(PRIOR_PLAN_REPLAY_POST_COMMAND_EPS_S);
    let recommended_max_step = (replay_span / 200.0).max(1.0).min(120.0);
    if !replay_integrator.max_step.is_finite() || replay_integrator.max_step > recommended_max_step
    {
        replay_integrator.max_step = recommended_max_step;
    }
    let options = PropagationOptions::new(
        t_eval,
        replay_integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?;

    PropagationRequest::from_scenario_spec_with_spacecraft_state(
        scenario.clone(),
        spacecraft.clone(),
        initial_state.clone(),
        options,
        prior_plan.clone(),
    )
}

fn translational_state_prefix(state: &[f64]) -> LeibnizResult<[f64; 6]> {
    state
        .get(..6)
        .ok_or_else(|| {
            LeibnizError::validation(
                "prior maneuver replay requires a translational state with at least six components",
            )
        })?
        .try_into()
        .map_err(|_| {
            LeibnizError::validation(
                "prior maneuver replay requires a translational state with exactly six prefix components",
            )
        })
}

fn extract_replayed_state(
    trajectory: &ManeuverTrajectory,
    replay_epoch: f64,
    replay_end: f64,
) -> LeibnizResult<[f64; 6]> {
    const REPLAY_EPOCH_TOL_S: f64 = 1.0e-6;

    for leg in &trajectory.legs {
        let Some(first_time) = leg.times.first().copied() else {
            continue;
        };
        if (first_time - replay_epoch).abs() <= REPLAY_EPOCH_TOL_S {
            let dim = leg.states_flat.len() / leg.times.len();
            return translational_state_prefix(&leg.states_flat[..dim]);
        }
    }

    if (replay_end - replay_epoch).abs() <= REPLAY_EPOCH_TOL_S {
        return translational_state_prefix(&trajectory.final_state);
    }

    for leg in &trajectory.legs {
        let Some(last_time) = leg.times.last().copied() else {
            continue;
        };
        if (last_time - replay_epoch).abs() <= REPLAY_EPOCH_TOL_S {
            let dim = leg.states_flat.len() / leg.times.len();
            let start = leg.states_flat.len() - dim;
            return translational_state_prefix(&leg.states_flat[start..]);
        }
    }

    Err(LeibnizError::validation(format!(
        "prior maneuver replay could not materialize the replayed state at epoch {replay_epoch}"
    )))
}

fn derive_planning_window(
    objective: &ManeuverObjective,
    constraints: &ObjectiveConstraints,
    prior_plan: &ManeuverPlan,
    state: [f64; 6],
    epoch: f64,
    mu: f64,
) -> TimeWindow {
    let base_horizon = default_planning_horizon(state, mu, constraints.max_burns);
    let mut earliest = epoch;
    let mut latest = epoch + base_horizon;

    extend_window_for_constraints(constraints, state, epoch, mu, &mut earliest, &mut latest);
    extend_window_for_objective(
        objective,
        state,
        epoch,
        mu,
        base_horizon,
        &mut earliest,
        &mut latest,
    );
    extend_window_for_prior_plan(
        prior_plan,
        state,
        epoch,
        mu,
        base_horizon,
        &mut earliest,
        &mut latest,
    );

    if !latest.is_finite() || latest <= earliest {
        latest = earliest + MIN_PREPARED_PLANNING_SPAN_S;
    }

    TimeWindow { earliest, latest }
}

fn extend_window_for_prior_plan(
    prior_plan: &ManeuverPlan,
    state: [f64; 6],
    epoch: f64,
    mu: f64,
    base_horizon: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    for command in prior_plan.commands() {
        match command {
            ManeuverCommand::Impulsive(burn) => {
                extend_window_for_trigger(&burn.trigger, state, epoch, mu, 0.0, earliest, latest);
            }
            ManeuverCommand::Finite(finite_burn) => {
                let extra_duration = match &finite_burn.duration {
                    FiniteBurnDuration::FixedSeconds(seconds) => *seconds,
                    FiniteBurnDuration::UntilEvent(_) => event_search_horizon(state, mu, 1),
                    FiniteBurnDuration::UntilDepletion => base_horizon,
                };
                extend_window_for_trigger(
                    &finite_burn.trigger,
                    state,
                    epoch,
                    mu,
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
    state: [f64; 6],
    epoch: f64,
    mu: f64,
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
            let window_end = trigger
                .window
                .map(|window| window[1])
                .unwrap_or_else(|| epoch + event_search_horizon(state, mu, trigger.occurrence));
            *earliest = earliest.min(window_start + trigger.offset.min(0.0));
            *latest = latest.max(window_end + trigger.offset.max(0.0) + extra_duration.max(0.0));
        }
    }
}

fn extend_window_for_constraints(
    constraints: &ObjectiveConstraints,
    state: [f64; 6],
    epoch: f64,
    mu: f64,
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
            *latest = latest.max(epoch + event_search_horizon(state, mu, 1));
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
    state: [f64; 6],
    epoch: f64,
    mu: f64,
    base_horizon: f64,
    earliest: &mut f64,
    latest: &mut f64,
) {
    match objective {
        ManeuverObjective::MatchElement { epoch_ref, .. }
        | ManeuverObjective::MatchPlane { epoch_ref, .. }
        | ManeuverObjective::CoplanarTransfer { epoch_ref, .. } => match epoch_ref {
            crate::objectives::types::EpochRef::Fixed(reference_epoch) => {
                *earliest = earliest.min(*reference_epoch);
                *latest = latest.max(*reference_epoch);
            }
            crate::objectives::types::EpochRef::AtManeuver => {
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
                *latest = latest.max(epoch + event_search_horizon(state, mu, *occurrence));
            }
        },
        ManeuverObjective::Sequence { objectives } => {
            for sub_objective in objectives {
                extend_window_for_objective(
                    sub_objective,
                    state,
                    epoch,
                    mu,
                    base_horizon,
                    earliest,
                    latest,
                );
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

fn default_planning_horizon(state: [f64; 6], mu: f64, max_burns: Option<u32>) -> f64 {
    let period = orbital_period_from_state(state, mu).unwrap_or(DEFAULT_EVENT_SEARCH_WINDOW_S);
    let burn_count = max_burns.unwrap_or(DEFAULT_PLANNING_MAX_BURNS) as f64;
    let horizon = period * (burn_count + 2.0);
    if horizon.is_finite() && horizon > 0.0 {
        horizon
    } else {
        DEFAULT_EVENT_SEARCH_WINDOW_S
    }
}

fn event_search_horizon(state: [f64; 6], mu: f64, occurrence: u32) -> f64 {
    let period = orbital_period_from_state(state, mu).unwrap_or(DEFAULT_EVENT_SEARCH_WINDOW_S);
    let horizon = period * (occurrence.max(1) as f64 + 1.0);
    if horizon.is_finite() && horizon > 0.0 {
        horizon
    } else {
        DEFAULT_EVENT_SEARCH_WINDOW_S
    }
}

fn orbital_period_from_state(state: [f64; 6], mu: f64) -> Option<f64> {
    if !mu.is_finite() || mu <= 0.0 {
        return None;
    }

    let (r, v) = split_pos_vel(&state);
    let elements = ic2par_ta(r, v, mu);
    let sma = elements[0];
    if sma.is_finite() && sma > 0.0 {
        Some(orbital_period(sma.abs(), mu))
    } else {
        None
    }
}

fn planning_window_bounds(planning_window: &TimeWindow) -> [f64; 2] {
    let start = planning_window.earliest;
    let end = planning_window
        .latest
        .max(planning_window.earliest + MIN_PREPARED_PLANNING_SPAN_S);
    [start, end]
}

fn planning_sample_times(planning_window: TimeWindow) -> Vec<f64> {
    let start = planning_window.earliest;
    let end = planning_window
        .latest
        .max(planning_window.earliest + MIN_PLANNING_EPHEMERIS_SPAN_S);

    if PLANNING_EPHEMERIS_SAMPLES <= 1 {
        return vec![start];
    }

    (0..PLANNING_EPHEMERIS_SAMPLES)
        .map(|index| {
            start + (end - start) * (index as f64) / ((PLANNING_EPHEMERIS_SAMPLES - 1) as f64)
        })
        .collect()
}

pub struct ObjectivePlanner {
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
                plan: crate::maneuvers::types::ManeuverPlan::default(),
                report: PlanningReport {
                    total_delta_v: 0.0,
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
            && result.report.total_delta_v > max_dv
        {
            result.report.converged = false;
        }
        if let Some(max_burns) = constraints.max_burns
            && result.plan.impulsive_burns().count() > max_burns as usize
        {
            let burns: Vec<_> = result
                .plan
                .impulsive_burns()
                .take(max_burns as usize)
                .cloned()
                .collect();
            result.plan = crate::maneuvers::types::ManeuverPlan::new(
                burns.into_iter().map(ManeuverCommand::Impulsive).collect(),
            )?
            .into_inner();
            result.report.total_delta_v = result.plan.total_delta_v();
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
        let mut all_burns = Vec::new();
        let mut total_dv = 0.0;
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
            total_dv += sub_result.report.total_delta_v;
            all_burns.extend(sub_result.plan.impulsive_burns().cloned());
            all_step_results.extend(sub_result.report.steps_completed);
        }

        let mut result = PlanningResult {
            plan: crate::maneuvers::types::ManeuverPlan::new(
                all_burns
                    .into_iter()
                    .map(ManeuverCommand::Impulsive)
                    .collect(),
            )?
            .into_inner(),
            report: PlanningReport {
                total_delta_v: total_dv,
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

    /// Get mutable access to the recipe registry for adding custom recipes.
    pub fn registry_mut(&mut self) -> &mut RecipeRegistry {
        &mut self.registry
    }
}

impl Default for ObjectivePlanner {
    fn default() -> Self {
        Self::new()
    }
}
