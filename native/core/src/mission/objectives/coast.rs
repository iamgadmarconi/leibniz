/// Coast-to-event logic extracted from the planner.
///
/// Provides `coast_to_event` which propagates a spacecraft until the Nth
/// occurrence of an orbital event through the canonical prepared-runtime
/// dynamics instead of planner-local Kepler-only helpers.
use crate::{
    dynamics::dynamics::n_body,
    runtime::errors::{LeibnizError, LeibnizResult},
    dynamics::maneuvers::{
        EventCondition, event_conditions::prepare_event_condition, event_search::find_nth_event,
    },
    mission::objectives::{
        planner::build_dynamics_model,
        types::{PlanningContext, StepResult},
    },
};

/// Coast to the Nth occurrence of an orbital event.
///
/// Uses the same prepared event-condition path as maneuver execution and the
/// same family-specific dynamics chosen by the planning context.
pub(super) fn coast_to_event(
    _r: [f64; 3],
    _v: [f64; 3],
    ctx: &PlanningContext,
    event: &EventCondition,
    occurrence: u32,
) -> LeibnizResult<StepResult> {
    let condition = prepare_event_condition(event, ctx.environment.as_ref())?;
    let search_end = ctx
        .planning_window
        .latest
        .max(ctx.epoch + 1.0e-6)
        .max(ctx.epoch);
    let result = match ctx.dynamics_mode {
        crate::mission::objectives::types::DynamicsMode::NBody => {
            let spec = ctx.environment.dynamics().to_model_spec()?;
            let model = n_body::from_spec(&spec)?;
            find_nth_event(
                &model,
                &ctx.state,
                ctx.epoch,
                search_end,
                &condition,
                occurrence.max(1),
                ctx.integrator,
                2_000,
            )?
        }
        _ => {
            let model = build_dynamics_model(ctx)?;
            find_nth_event(
                model.as_ref(),
                &ctx.state,
                ctx.epoch,
                search_end,
                &condition,
                occurrence.max(1),
                ctx.integrator,
                2_000,
            )?
        }
    };
    let Some((event_time, event_state)) = result else {
        return Ok(StepResult {
            label: format!("Coast to {event:?}"),
            plan: crate::dynamics::maneuvers::types::ManeuverPlan::default(),
            delta_v: 0.0,
            final_state: ctx.state,
            final_epoch: ctx.epoch,
            metadata: None,
        });
    };

    let final_state: [f64; 6] = event_state
        .get(..6)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "event search for {event:?} did not return a translational state"
            ))
        })?
        .try_into()
        .map_err(|_| {
            LeibnizError::validation(format!(
                "event search for {event:?} did not preserve six translational components"
            ))
        })?;

    Ok(StepResult {
        label: format!("Coast to {event:?}"),
        plan: crate::dynamics::maneuvers::types::ManeuverPlan::default(),
        delta_v: 0.0,
        final_state,
        final_epoch: event_time,
        metadata: None,
    })
}
