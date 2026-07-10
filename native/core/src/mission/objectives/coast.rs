/// Coast-to-event logic extracted from the planner.
///
/// Provides `coast_to_event` which propagates a spacecraft until the Nth
/// occurrence of an orbital event through the canonical prepared-runtime
/// dynamics instead of planner-local Kepler-only helpers.
use crate::{
    dynamics::maneuvers::{EventCondition, event_search::find_nth_event},
    mission::objectives::{
        planner::build_dynamics_model,
        problems::transfer::nbody::validate_nbody_model_coverage,
        types::{PreparedPlanningContext, StepResult},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Coast to the Nth occurrence of an orbital event.
///
/// Uses the same prepared event-condition path as maneuver execution and the
/// same family-specific dynamics chosen by the planning context.
pub(super) fn coast_to_event(
    _r: [f64; 3],
    _v: [f64; 3],
    ctx: &PreparedPlanningContext,
    event: &EventCondition,
    occurrence: u32,
) -> LeibnizResult<StepResult> {
    let condition = event.prepare(ctx.environment())?;
    let search_end = ctx
        .planning_window
        .latest
        .max(ctx.epoch + 1.0e-6)
        .max(ctx.epoch);
    if matches!(
        ctx.dynamics_mode(),
        crate::mission::objectives::types::DynamicsMode::NBody
    ) {
        validate_nbody_model_coverage(ctx, ctx.epoch, search_end, "n-body event coast")?;
    }
    let model = build_dynamics_model(ctx)?;
    let time_origin_epoch = ctx.time_origin_epoch();
    let result = find_nth_event(
        model.as_ref(),
        &ctx.state,
        ctx.epoch - time_origin_epoch,
        search_end - time_origin_epoch,
        &condition,
        occurrence,
        ctx.integrator,
        2_000,
    )?;
    let Some(event_hit) = result else {
        return Err(LeibnizError::runtime(format!(
            "unsatisfied WaitFor objective: occurrence {occurrence} of {event:?} was not found in planning window [{}, {}]",
            ctx.epoch, search_end,
        )));
    };

    let final_state: [f64; 6] = event_hit
        .state()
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
        final_epoch: event_hit.epoch() + time_origin_epoch,
        metadata: None,
    })
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use crate::{
        dynamics::{
            dynamics::{
                perturbations::ephemeris::EphemerisProvider, providers::ResolvedEnvironment,
            },
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{CrossingDirection, EventCondition},
        },
        environment::bodies::BodyRegistryKey,
        mission::objectives::{
            service::ObjectivePlanner,
            types::{
                ManeuverObjective, ObjectiveConstraints, PreparedPlanningContext, SolverStrategy,
                TimeWindow, WaitCondition,
            },
        },
    };

    fn event_context() -> PreparedPlanningContext {
        let earth = BodyRegistryKey::from_static("earth");
        let sample_times = Arc::<[f64]>::from(vec![0.0, 1.0]);
        let environment = ResolvedEnvironment::from_two_body_ephemerides_for_test(
            earth.clone(),
            vec![(
                earth,
                Arc::new(
                    EphemerisProvider::new_with_state_samples(
                        Arc::from(vec![0.0; 6]),
                        Arc::from(vec![0.0; 6]),
                        sample_times,
                    )
                    .expect("stationary Earth ephemeris should build"),
                ),
            )],
        )
        .expect("two-body event environment should resolve");
        let model_spec = environment
            .dynamics()
            .to_model_spec()
            .expect("resolved environment should expose its two-body model");

        PreparedPlanningContext::new(
            [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 0,
                rtol: 1.0e-10,
                atol: 1.0e-12,
                max_step: 1.0,
                min_step: 1.0e-8,
                max_steps: 10_000,
            },
            TimeWindow::new(0.0, 1.0).unwrap(),
            model_spec,
            0.0,
            Arc::new(environment),
        )
        .expect("event planning context should be consistent")
    }

    #[test]
    fn unmet_wait_event_is_unsatisfied_and_stops_sequence() {
        let objective = ManeuverObjective::Sequence {
            objectives: vec![
                ManeuverObjective::WaitFor {
                    condition: WaitCondition::Event {
                        event: EventCondition::Radius {
                            radius_km: 1.0,
                            direction: CrossingDirection::Either,
                        },
                        occurrence: 1,
                    },
                },
                ManeuverObjective::WaitFor {
                    condition: WaitCondition::Duration(10.0),
                },
            ],
        };

        let error = ObjectivePlanner::new()
            .plan(
                &objective,
                &ObjectiveConstraints::default(),
                SolverStrategy::Auto,
                &event_context(),
            )
            .expect_err("an absent event must terminate sequence planning");

        assert!(error.to_string().contains("unsatisfied WaitFor objective"));
    }
}
