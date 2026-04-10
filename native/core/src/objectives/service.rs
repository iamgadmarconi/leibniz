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
    errors::{LeibnizError, LeibnizResult},
    integrators::{IntegratorConfig, IntegratorMethod},
    maneuvers::types::ManeuverPlan,
    numerics::math::{orbital_period, split_pos_vel},
    scenario::{DynamicsSpec, ScenarioSpec},
    transfers::kepler::ic2par_ta,
    validation::Validatable,
};

const DEFAULT_EVENT_SEARCH_WINDOW_S: f64 = 86_400.0;
const MIN_PREPARED_PLANNING_SPAN_S: f64 = 1.0;
const DEFAULT_PLANNING_MAX_BURNS: u32 = 2;

pub struct PlanningService;

impl PlanningService {
    #[expect(clippy::too_many_arguments)]
    pub fn prepare(
        objective: &ManeuverObjective,
        constraints: &ObjectiveConstraints,
        scenario: &ScenarioSpec,
        state: [f64; 6],
        state_epoch: Option<f64>,
        prior_plan: &ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPlanningContext> {
        if let (Some(scenario_epoch), Some(spacecraft_epoch)) = (scenario.epoch_et, state_epoch)
            && (scenario_epoch - spacecraft_epoch).abs() > f64::EPSILON
        {
            return Err(LeibnizError::validation(
                "scenario epoch_et must match spacecraft state epoch when both are provided",
            ));
        }

        let epoch = state_epoch.or(scenario.epoch_et).unwrap_or(0.0);
        let planning_mu = planning_reference_mu(scenario, ctx)?;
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

        let (mu, dynamics_mode) = match (&scenario.dynamics, environment.dynamics()) {
            (
                DynamicsSpec::TwoBody { .. },
                crate::dynamics::providers::ResolvedDynamicsData::TwoBody { mu },
            ) => (*mu, DynamicsMode::TwoBody { mu: *mu }),
            (
                DynamicsSpec::Cr3bp { .. },
                crate::dynamics::providers::ResolvedDynamicsData::Cr3bp { mass_ratio, .. },
            ) => (
                *mass_ratio,
                DynamicsMode::Cr3bp {
                    mu_star: *mass_ratio,
                },
            ),
            (
                DynamicsSpec::NBody,
                crate::dynamics::providers::ResolvedDynamicsData::NBody(data),
            ) => (data.central_mu, DynamicsMode::NBody),
            (DynamicsSpec::Hamiltonian { .. }, _) => {
                return Err(LeibnizError::validation(
                    "objective planning does not support hamiltonian scenario dynamics",
                ));
            }
            (DynamicsSpec::Custom { .. }, _) => {
                return Err(LeibnizError::validation(
                    "objective planning does not support custom scenario dynamics",
                ));
            }
            _ => {
                return Err(LeibnizError::runtime(
                    "scenario-backed planner context could not resolve dynamics metadata",
                ));
            }
        };

        let mut context = PreparedPlanningContext {
            state,
            epoch,
            mu,
            dynamics_mode,
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: f64::INFINITY,
                min_step: 1.0e-15,
                max_steps: 100_000,
            },
            planning_window,
            body_ephemerides: planner_body_ephemerides(scenario, planning_window, ctx)?,
            central_body_radius: environment.central_body().map(|body| body.radius_km),
        };

        if !prior_plan.is_empty() {
            prior_plan.clone().validate()?;
            context.advance_through_plan(prior_plan)?;
        }

        Ok(context)
    }
}

fn planner_body_ephemerides(
    scenario: &ScenarioSpec,
    planning_window: TimeWindow,
    ctx: Context<'_>,
) -> LeibnizResult<Option<Arc<Vec<crate::transfers::mga::BodyEphemerisTable>>>> {
    if scenario.body_ids.is_empty() {
        return Ok(None);
    }
    crate::transfers::scenario::scenario_body_ephemerides(scenario, planning_window, ctx).map(Some)
}

fn planning_reference_mu(scenario: &ScenarioSpec, ctx: Context<'_>) -> LeibnizResult<f64> {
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

    for burn in prior_plan.impulsive_burns() {
        if let Some(burn_epoch) = burn.epoch() {
            earliest = earliest.min(burn_epoch);
            latest = latest.max(burn_epoch);
        }
    }

    if !latest.is_finite() || latest <= earliest {
        latest = earliest + MIN_PREPARED_PLANNING_SPAN_S;
    }

    TimeWindow { earliest, latest }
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
        let mut result = merge_steps(step_results, &recipe_name);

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
            let burns = result
                .plan
                .impulsive_burns()
                .take(max_burns as usize)
                .cloned()
                .collect();
            result.plan = crate::maneuvers::types::ManeuverPlan::from_burns(burns);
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
            plan: crate::maneuvers::types::ManeuverPlan::from_burns(all_burns),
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
