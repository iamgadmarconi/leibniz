use super::{
    event_conditions::{BuiltEventFn, PreparedEventCondition, build_event_fn},
    segment::linspace,
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        integrators::{self, EventFn, IntegratorConfig},
        propagation::EventOptions,
    },
    runtime::errors::LeibnizResult,
};

/// Wraps an infallible `BuiltEventFn` into the `LeibnizResult`-returning
/// closure that `EventFn::Custom` expects.
fn wrap_event_fn(built: &BuiltEventFn) -> Box<dyn FnMut(f64, &[f64]) -> LeibnizResult<f64> + '_> {
    let f = &built.func;
    Box::new(move |t, y| Ok(f(t, y)))
}

pub(crate) fn find_nth_event(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_start: f64,
    t_end: f64,
    condition: &PreparedEventCondition,
    occurrence: u32,
    integrator: IntegratorConfig,
    steps: usize,
) -> LeibnizResult<Option<(f64, Vec<f64>)>> {
    if t_end - t_start < 1.0e-14 || occurrence == 0 {
        return Ok(None);
    }

    let t_eval = linspace(t_start, t_end, steps.max(10));
    let no_event_options = EventOptions {
        direction: 0,
        terminal: false,
        xtol: 1.0e-12,
        gtol: 1.0e-12,
    };
    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        &t_eval,
        true,
        None,
        &no_event_options,
    )?;

    let dim = model.dim();
    let step_times = result.internal_times.as_ref().unwrap_or(&result.times);
    let step_states = result
        .internal_states_flat
        .as_ref()
        .unwrap_or(&result.states_flat);

    if step_times.len() < 2 {
        return Ok(None);
    }

    let built = build_event_fn(condition);
    let direction = built.direction;
    let func = &built.func;

    let mut g_prev = func(step_times[0], &step_states[0..dim]);
    let mut count = 0u32;

    for step_index in 1..step_times.len() {
        let t_step_end = step_times[step_index];
        let state_step_end = &step_states[step_index * dim..(step_index + 1) * dim];
        let g_new = func(t_step_end, state_step_end);

        let crossed = if direction == 0 {
            (g_prev < 0.0 && g_new >= 0.0) || (g_prev > 0.0 && g_new <= 0.0)
        } else if direction > 0 {
            g_prev < 0.0 && g_new >= 0.0
        } else {
            g_prev > 0.0 && g_new <= 0.0
        };

        if crossed {
            count += 1;
            if count == occurrence {
                let t_step_start = step_times[step_index - 1];
                let state_step_start = &step_states[(step_index - 1) * dim..step_index * dim];
                let refine_built = build_event_fn(condition);
                let mut refine_func = wrap_event_fn(&refine_built);
                let mut event_fn = EventFn::Custom(&mut *refine_func);
                let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
                let refine_eval = linspace(t_step_start, t_step_end, 5);
                let refine_result = integrators::dispatch(
                    integrator,
                    &mut rhs_cb,
                    state_step_start,
                    &refine_eval,
                    false,
                    Some(&mut event_fn),
                    &EventOptions {
                        direction: refine_built.direction,
                        terminal: true,
                        xtol: 1.0e-12,
                        gtol: 1.0e-12,
                    },
                )?;

                if refine_result.event_hit {
                    let t_event = refine_result.event_time.unwrap_or(f64::NAN);
                    let state_event = refine_result.event_state.unwrap_or_else(|| {
                        let n = refine_result.times.len();
                        refine_result.states_flat[(n - 1) * dim..n * dim].to_vec()
                    });
                    return Ok(Some((t_event, state_event)));
                }
                return Ok(None);
            }
        }

        g_prev = g_new;
    }

    Ok(None)
}

#[cfg(test)]
mod tests {
    use std::any::Any;

    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsContext, DynamicsModel},
        integrators::IntegratorMethod,
        maneuvers::{
            EventCondition,
            event_conditions::{PreparedEventConditionData, PreparedFrameResolver},
        },
    };

    struct LinearRadiusModel;

    impl DynamicsModel for LinearRadiusModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "linear_radius"
        }

        fn dim(&self) -> usize {
            6
        }

        fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = 1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::inertial_translational()
        }
    }

    fn test_integrator() -> IntegratorConfig {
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

    #[test]
    fn find_nth_event_locates_radius_crossing() {
        let model = LinearRadiusModel;
        let condition = PreparedEventCondition::new(
            EventCondition::Radius {
                radius_km: 5.0,
                direction: crate::dynamics::maneuvers::CrossingDirection::Ascending,
            },
            PreparedEventConditionData::Radius {
                frame: PreparedFrameResolver::Fixed([0.0; 6]),
                radius_km: 5.0,
                direction: 1,
            },
        );

        let (event_time, event_state) = find_nth_event(
            &model,
            &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            0.0,
            10.0,
            &condition,
            1,
            test_integrator(),
            200,
        )
        .expect("event search should succeed")
        .expect("radius crossing should be found");

        assert!((event_time - 5.0).abs() < 1.0e-6);
        assert!((event_state[0] - 5.0).abs() < 1.0e-6);
    }

    #[test]
    fn event_search_routes_build_dispatch_through_event_condition_boundary() {
        let source = include_str!("event_search.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("build_event_fn(condition)")
                || production_source.contains("event_conditions::build_event_fn"),
            "event search should delegate event-function construction through the EventCondition boundary"
        );
        assert!(
            !production_source.contains("condition.build_fn()?"),
            "event search should not dispatch directly from PreparedEventCondition"
        );
    }
}
