use super::{
    event_conditions::{PreparedEventCondition, build_event_fn},
    segment::linspace,
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        events::event_crossed,
        integrators::{self, EventFn, IntegrationResult, IntegratorConfig, RefinedEventHit},
        propagation::EventOptions,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Result of scanning one bounded execution interval for an event occurrence.
///
/// `observed_occurrences` lets a resumable caller carry an occurrence count
/// across scheduler ticks without integrating beyond the current tick.
pub(crate) struct EventSearchProgress {
    pub(crate) hit: Option<RefinedEventHit>,
    pub(crate) observed_occurrences: u32,
    /// The one integration that supplied the search history, committed only
    /// through the refined hit (or through the scan end when there was no hit).
    /// Maneuver-trigger metadata is deliberately not exposed as a propagation
    /// event on this result.
    pub(crate) integrated_span: IntegrationResult,
    /// Scan plus optional refinement steps charged to the caller's run-wide
    /// integration pool.
    pub(crate) step_work: usize,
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
) -> LeibnizResult<Option<RefinedEventHit>> {
    let t_eval = linspace(t_start, t_end, steps.max(10));
    Ok(find_nth_event_progress(
        model, y0, t_start, t_end, condition, occurrence, integrator, &t_eval,
    )?
    .hit)
}

/// Scan no farther than `t_end`, returning both the requested hit and the
/// number of crossings observed when the requested occurrence is not yet
/// reached. This is the event-search continuation boundary used by the
/// incremental maneuver executor.
#[allow(
    clippy::too_many_arguments,
    reason = "The event-search domain operation keeps its validated numerical inputs explicit."
)]
pub(crate) fn find_nth_event_progress(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_start: f64,
    t_end: f64,
    condition: &PreparedEventCondition,
    occurrence: u32,
    integrator: IntegratorConfig,
    t_eval: &[f64],
) -> LeibnizResult<EventSearchProgress> {
    if t_end - t_start < 1.0e-14 || occurrence == 0 {
        return Err(LeibnizError::validation(
            "event search requires a positive span and a non-zero occurrence",
        ));
    }
    let dim = model.dim();
    if dim < 6 {
        return Err(LeibnizError::validation(format!(
            "event search requires a translational state with at least 6 components, \
             but model '{}' has dimension {dim}",
            model.name()
        )));
    }
    if t_eval.first().copied() != Some(t_start) || t_eval.last().copied() != Some(t_end) {
        return Err(LeibnizError::validation(format!(
            "event search grid must span exactly [{t_start}, {t_end}]"
        )));
    }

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
        t_eval,
        true,
        None,
        &no_event_options,
    )?;
    let scan_step_work = result
        .accepted_steps
        .checked_add(result.rejected_steps)
        .ok_or_else(|| LeibnizError::integration("event search step accounting overflowed"))?;

    let step_times = result.internal_times.as_ref().unwrap_or(&result.times);
    let step_states = result
        .internal_states_flat
        .as_ref()
        .unwrap_or(&result.states_flat);

    if step_times.len() < 2 {
        return Err(LeibnizError::integration(
            "event search integration produced fewer than two history rows",
        ));
    }
    let expected_step_values = step_times
        .len()
        .checked_mul(dim)
        .ok_or_else(|| LeibnizError::integration("event search step history size overflow"))?;
    if step_states.len() != expected_step_values {
        return Err(LeibnizError::integration(format!(
            "event search step history has {} states for {} times and dimension {dim}",
            step_states.len(),
            step_times.len()
        )));
    }

    let mut built = build_event_fn(condition);
    let direction = built.direction;
    let func = &mut built.func;

    let mut g_prev = func(step_times[0], &step_states[0..dim])?;
    let mut count = 0u32;

    let mut hit = None;
    let mut refinement_step_work = 0usize;
    for step_index in 1..step_times.len() {
        let t_step_end = step_times[step_index];
        let state_step_end = &step_states[step_index * dim..(step_index + 1) * dim];
        let g_new = func(t_step_end, state_step_end)?;

        let crossed = event_crossed(g_prev, g_new, direction);

        if crossed {
            count += 1;
            if count == occurrence {
                let t_step_start = step_times[step_index - 1];
                let state_step_start = &step_states[(step_index - 1) * dim..step_index * dim];
                let mut refine_built = build_event_fn(condition);
                let mut event_fn = EventFn::Custom(&mut *refine_built.func);
                let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
                let refine_eval = linspace(t_step_start, t_step_end, 5);
                let refinement_integrator = if integrator.method.is_fixed_step() {
                    integrator
                } else {
                    let remaining_steps = integrator
                        .max_steps
                        .checked_sub(scan_step_work)
                        .ok_or_else(|| {
                            LeibnizError::integration("run-wide integration step budget exhausted")
                        })?;
                    if remaining_steps == 0 {
                        return Err(LeibnizError::integration(
                            "run-wide integration step budget exhausted before event refinement",
                        ));
                    }
                    IntegratorConfig {
                        max_steps: remaining_steps,
                        ..integrator
                    }
                };
                let refine_result = integrators::dispatch(
                    refinement_integrator,
                    &mut rhs_cb,
                    state_step_start,
                    &refine_eval,
                    false,
                    Some(&mut event_fn),
                    &EventOptions {
                        direction: refine_built.direction.as_i32(),
                        terminal: true,
                        xtol: 1.0e-12,
                        gtol: 1.0e-12,
                    },
                )?;
                refinement_step_work = refine_result
                    .accepted_steps
                    .checked_add(refine_result.rejected_steps)
                    .ok_or_else(|| {
                        LeibnizError::integration("event refinement step accounting overflowed")
                    })?;

                let event = refine_result.event().cloned().ok_or_else(|| {
                    LeibnizError::integration(format!(
                        "event refinement reported no hit inside detected bracket [{t_step_start}, {t_step_end}]"
                    ))
                })?;
                hit = Some(event);
                break;
            }
        }

        g_prev = g_new;
    }

    let integrated_span = commit_integrated_span(model, result, hit.as_ref())?;
    Ok(EventSearchProgress {
        hit,
        observed_occurrences: count,
        integrated_span,
        step_work: scan_step_work
            .checked_add(refinement_step_work)
            .ok_or_else(|| {
                LeibnizError::integration("event search total step accounting overflowed")
            })?,
    })
}

fn commit_integrated_span(
    model: &dyn DynamicsModel,
    result: IntegrationResult,
    hit: Option<&RefinedEventHit>,
) -> LeibnizResult<IntegrationResult> {
    let dim = model.dim();
    let expected_values = result
        .times
        .len()
        .checked_mul(dim)
        .ok_or_else(|| LeibnizError::integration("event search history size overflow"))?;
    if result.dim != dim
        || result.states_flat.len() != expected_values
        || result.derivatives_flat.len() != expected_values
    {
        return Err(LeibnizError::integration(format!(
            "event search history has inconsistent cardinality: {} times, {} states, {} derivatives, dimension {dim}",
            result.times.len(),
            result.states_flat.len(),
            result.derivatives_flat.len(),
        )));
    }

    let Some(hit) = hit else {
        return Ok(IntegrationResult {
            dim,
            times: result.times,
            states_flat: result.states_flat,
            derivatives_flat: result.derivatives_flat,
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
            event: None,
        });
    };

    let retained_rows = result
        .times
        .partition_point(|time| *time < hit.epoch() - 1.0e-12);
    let mut times = result.times[..retained_rows].to_vec();
    let mut states_flat = result.states_flat[..retained_rows * dim].to_vec();
    let mut derivatives_flat = result.derivatives_flat[..retained_rows * dim].to_vec();
    let mut hit_derivative = vec![0.0; dim];
    model.rhs(hit.epoch(), hit.state(), &mut hit_derivative)?;
    if hit_derivative
        .iter()
        .any(|component| !component.is_finite())
    {
        return Err(LeibnizError::integration(
            "event search refined-state derivative must be finite",
        ));
    }
    times.push(hit.epoch());
    states_flat.extend_from_slice(hit.state());
    derivatives_flat.extend_from_slice(&hit_derivative);

    Ok(IntegrationResult {
        dim,
        times,
        states_flat,
        derivatives_flat,
        internal_times: None,
        internal_states_flat: None,
        accepted_steps: result.accepted_steps,
        rejected_steps: result.rejected_steps,
        event: None,
    })
}

#[cfg(test)]
mod tests {
    use std::any::Any;

    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsContext, DynamicsModel},
        events::EventEdge,
        integrators::IntegratorMethod,
        maneuvers::event_conditions::{PreparedEventConditionData, PreparedOrbitalEventFrame},
    };

    struct LinearRadiusModel;

    impl DynamicsModel for LinearRadiusModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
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
            DynamicsContext::inertial_translational(crate::environment::frames::InertialAxes::J2000)
        }
    }

    struct LinearRigidBodyRadiusModel;

    impl DynamicsModel for LinearRigidBodyRadiusModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "linear_rigid_body_radius"
        }

        fn dim(&self) -> usize {
            20
        }

        fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = 1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::arbitrary()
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
        let condition = PreparedEventCondition::new(PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], 398_600.441_8),
            radius_km: 5.0,
            direction: crate::dynamics::events::CrossingDirection::Ascending,
        });

        let progress = find_nth_event_progress(
            &model,
            &[1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            0.0,
            10.0,
            &condition,
            1,
            test_integrator(),
            &linspace(0.0, 10.0, 200),
        )
        .expect("event search should succeed");
        let event = progress.hit.expect("radius crossing should be found");

        assert!((event.epoch() - 4.0).abs() < 1.0e-6);
        assert!((event.state()[0] - 5.0).abs() < 1.0e-6);
        assert_eq!(progress.integrated_span.times.last(), Some(&event.epoch()));
        let terminal_row =
            progress.integrated_span.states_flat.len() - progress.integrated_span.dim;
        assert_eq!(
            &progress.integrated_span.states_flat[terminal_row..],
            event.state(),
            "the committed trajectory must end at the exact refined event state"
        );
    }

    #[test]
    fn event_search_commits_requested_rows_without_internal_step_history() {
        let model = LinearRadiusModel;
        let condition = PreparedEventCondition::new(PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], 398_600.441_8),
            radius_km: 5.0,
            direction: crate::dynamics::events::CrossingDirection::Ascending,
        });
        let integrator = IntegratorConfig {
            max_step: 0.01,
            ..test_integrator()
        };

        let progress = find_nth_event_progress(
            &model,
            &[1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            0.0,
            10.0,
            &condition,
            1,
            integrator,
            &linspace(0.0, 10.0, 10),
        )
        .expect("event search should retain only its requested scan rows");

        assert!(progress.integrated_span.internal_times.is_none());
        assert!(progress.integrated_span.internal_states_flat.is_none());
        assert!(progress.integrated_span.accepted_steps > progress.integrated_span.times.len());
    }

    #[test]
    fn default_integrator_runs_rigid_body_width_event_search() {
        let model = LinearRigidBodyRadiusModel;
        let condition = PreparedEventCondition::new(PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], 398_600.4418),
            radius_km: 5.0,
            direction: crate::dynamics::events::CrossingDirection::Ascending,
        });
        let mut state = vec![0.0; 20];
        state[0] = 1.0;
        state[3] = 1.0;

        let progress = find_nth_event_progress(
            &model,
            &state,
            0.0,
            10.0,
            &condition,
            1,
            IntegratorConfig::default(),
            &linspace(0.0, 10.0, 200),
        )
        .expect("default rigid-body-width event search must pass and run");

        assert!((progress.hit.unwrap().epoch() - 4.0).abs() < 1.0e-6);
    }

    #[test]
    fn event_hit_without_complete_finite_metadata_is_error() {
        let cases = [
            RefinedEventHit::new(6, f64::NAN, vec![0.0; 6], EventEdge::AtSurface, 0.0),
            RefinedEventHit::new(6, 1.0, vec![0.0; 5], EventEdge::AtSurface, 0.0),
            RefinedEventHit::new(
                6,
                1.0,
                vec![0.0, 0.0, f64::INFINITY, 0.0, 0.0, 0.0],
                EventEdge::AtSurface,
                0.0,
            ),
            RefinedEventHit::new(6, 1.0, vec![0.0; 6], EventEdge::AtSurface, f64::NAN),
        ];

        assert!(cases.into_iter().all(|result| result.is_err()));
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
