use super::{
    event_conditions::{PreparedFrameResolver, resolve_frame_origin},
    types::{BurnFrame, FrameReference},
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        integrators::{self, EventFn, IntegratorConfig, RefinedEventHit},
        propagation::{EventOptions, OutputSampling},
        trajectory::sample_history_carrying_derivatives,
    },
    environment::frames::LocalOrbitalBasis,
    runtime::errors::LeibnizResult,
};

pub(crate) struct SegmentResult {
    pub(crate) times: Vec<f64>,
    pub(crate) states_flat: Vec<f64>,
    pub(crate) derivatives_flat: Vec<f64>,
    pub(crate) final_state: Vec<f64>,
    pub(crate) accepted_steps: usize,
    pub(crate) rejected_steps: usize,
    pub(crate) event: Option<RefinedEventHit>,
}

pub(crate) fn propagate_segment(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_eval: &[f64],
    integrator: IntegratorConfig,
    event: Option<&mut EventFn<'_>>,
    event_options: &EventOptions,
    output_sampling: OutputSampling,
) -> LeibnizResult<SegmentResult> {
    let dim = model.dim();
    let event_armed = event.is_some();

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let mut result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        t_eval,
        false,
        event,
        event_options,
    )?;

    if event_armed && output_sampling == OutputSampling::RequestedGrid {
        compact_event_history_to_requested_grid(&mut result, t_eval)?;
    }

    let n_states = result.times.len();
    let final_state = if event_options.terminal {
        result
            .event()
            .map(|event| event.state().to_vec())
            .unwrap_or_else(|| result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec())
    } else {
        result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec()
    };

    Ok(SegmentResult {
        times: result.times,
        states_flat: result.states_flat,
        derivatives_flat: result.derivatives_flat,
        final_state,
        accepted_steps: result.accepted_steps,
        rejected_steps: result.rejected_steps,
        event: result.event,
    })
}

const OUTPUT_GRID_MATCH_TOL_S: f64 = 1.0e-9;

/// Clip a requested output grid to an integrated span and retain its exact
/// terminal epoch. Event refinement can terminate between requested samples.
pub(crate) fn requested_grid_within_span(
    requested: &[f64],
    start_time_s: f64,
    end_time_s: f64,
) -> Vec<f64> {
    let mut output: Vec<f64> = requested
        .iter()
        .copied()
        .filter(|time_s| {
            *time_s >= start_time_s - OUTPUT_GRID_MATCH_TOL_S
                && *time_s <= end_time_s + OUTPUT_GRID_MATCH_TOL_S
        })
        .collect();
    if let Some(last) = output.last_mut()
        && (*last - end_time_s).abs() <= OUTPUT_GRID_MATCH_TOL_S
    {
        *last = end_time_s;
    } else {
        output.push(end_time_s);
    }
    while output.len() >= 2 && output[output.len() - 2] >= end_time_s {
        let index = output.len() - 2;
        output.remove(index);
    }
    output
}

fn compact_event_history_to_requested_grid(
    result: &mut integrators::IntegrationResult,
    requested: &[f64],
) -> LeibnizResult<()> {
    let (&start_time_s, &end_time_s) =
        result
            .times
            .first()
            .zip(result.times.last())
            .ok_or_else(|| {
                crate::runtime::errors::LeibnizError::integration(
                    "event-armed integration returned an empty history",
                )
            })?;
    let target_times = requested_grid_within_span(requested, start_time_s, end_time_s);
    if result.times == target_times {
        return Ok(());
    }

    let (mut states_flat, mut derivatives_flat) = sample_history_carrying_derivatives(
        &result.times,
        &result.states_flat,
        &result.derivatives_flat,
        result.dim,
        &target_times,
    )?;

    let source_final_offset = (result.times.len() - 1) * result.dim;
    let target_final_index = target_times.len() - 1;
    copy_row(
        &mut states_flat,
        target_final_index,
        result.dim,
        &result.states_flat[source_final_offset..source_final_offset + result.dim],
    )?;
    copy_row(
        &mut derivatives_flat,
        target_final_index,
        result.dim,
        &result.derivatives_flat[source_final_offset..source_final_offset + result.dim],
    )?;

    result.times = target_times;
    result.states_flat = states_flat;
    result.derivatives_flat = derivatives_flat;
    Ok(())
}

fn copy_row(
    target: &mut [f64],
    target_index: usize,
    dimension: usize,
    source: &[f64],
) -> LeibnizResult<()> {
    if source.len() != dimension {
        return Err(crate::runtime::errors::LeibnizError::dimension_mismatch(
            "event-history exact row",
            dimension,
            source.len(),
        ));
    }
    let start = target_index.checked_mul(dimension).ok_or_else(|| {
        crate::runtime::errors::LeibnizError::integration(
            "event-history exact-row offset arithmetic overflowed",
        )
    })?;
    let end = start.checked_add(dimension).ok_or_else(|| {
        crate::runtime::errors::LeibnizError::integration(
            "event-history exact-row end arithmetic overflowed",
        )
    })?;
    let row = target.get_mut(start..end).ok_or_else(|| {
        crate::runtime::errors::LeibnizError::integration(
            "event-history exact row was outside the compacted output",
        )
    })?;
    row.copy_from_slice(source);
    Ok(())
}

/// Determine the frame origin for a burn in n-body mode.
///
/// Priority:
/// 1. If the burn's event condition references a specific body, use that body.
/// 2. Otherwise, use the frame resolver frozen when the command was prepared.
pub(crate) fn resolve_burn_origin(
    resolver: &PreparedFrameResolver,
    state: &[f64],
    t: f64,
    _frame: &FrameReference,
) -> LeibnizResult<[f64; 6]> {
    resolve_frame_origin(resolver, state, t)
}

/// Rotate delta-V from the specified burn frame into the inertial frame.
pub(crate) fn resolve_dv(
    state: &[f64],
    dv: &[f64; 3],
    frame: &FrameReference,
    frame_origin: &[f64; 6],
) -> LeibnizResult<[f64; 3]> {
    match frame.basis {
        BurnFrame::Inertial => Ok(*dv),
        BurnFrame::Lvlh => {
            let r = [
                state[0] - frame_origin[0],
                state[1] - frame_origin[1],
                state[2] - frame_origin[2],
            ];
            let v = [
                state[3] - frame_origin[3],
                state[4] - frame_origin[4],
                state[5] - frame_origin[5],
            ];
            Ok(LocalOrbitalBasis::rsw(r, v)?.local_to_source(*dv))
        }
        BurnFrame::Vnb => {
            let r = [
                state[0] - frame_origin[0],
                state[1] - frame_origin[1],
                state[2] - frame_origin[2],
            ];
            let v = [
                state[3] - frame_origin[3],
                state[4] - frame_origin[4],
                state[5] - frame_origin[5],
            ];
            Ok(LocalOrbitalBasis::vnb(r, v)?.local_to_source(*dv))
        }
    }
}

pub(crate) fn apply_dv(state: &mut [f64], dv: &[f64; 3]) {
    state[3] += dv[0];
    state[4] += dv[1];
    state[5] += dv[2];
}

pub(crate) fn linspace(start: f64, end: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let step = (end - start) / (n - 1) as f64;
    (0..n)
        .map(|i| {
            if i == 0 {
                start
            } else if i + 1 == n {
                end
            } else {
                start + i as f64 * step
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::any::Any;

    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsContext, DynamicsModel},
        integrators::IntegratorMethod,
    };

    struct UnitRateModel;

    impl DynamicsModel for UnitRateModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "unit-rate-event-history-test"
        }

        fn dim(&self) -> usize {
            1
        }

        fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy[0] = 1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::arbitrary()
        }
    }

    fn event_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 5,
            rtol: 1.0e-12,
            atol: 1.0e-12,
            max_step: 0.025,
            min_step: 1.0e-15,
            max_steps: 10_000,
        }
    }

    fn run_event_segment(output_sampling: OutputSampling, terminal: bool) -> SegmentResult {
        let mut event_callback = |time_s: f64, _state: &[f64]| Ok(time_s - 0.6);
        let mut event = EventFn::Custom(&mut event_callback);
        propagate_segment(
            &UnitRateModel,
            &[0.0],
            &[0.0, 0.25, 0.75, 1.0],
            event_integrator(),
            Some(&mut event),
            &EventOptions {
                direction: 0,
                terminal,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
            output_sampling,
        )
        .expect("event segment should integrate")
    }

    #[test]
    fn requested_grid_compacts_event_history_and_keeps_exact_terminal_row() {
        let result = run_event_segment(OutputSampling::RequestedGrid, true);
        let event = result
            .event
            .as_ref()
            .expect("terminal event should be retained");

        assert_eq!(result.times, vec![0.0, 0.25, event.epoch()]);
        assert_eq!(result.states_flat.last(), event.state().last());
    }

    #[test]
    fn requested_grid_keeps_nonterminal_hit_in_metadata_without_extra_row() {
        let result = run_event_segment(OutputSampling::RequestedGrid, false);
        assert!(
            result.event.is_some(),
            "nonterminal event metadata should remain"
        );

        assert_eq!(result.times, vec![0.0, 0.25, 0.75, 1.0]);
    }

    #[test]
    fn runtime_accepted_steps_preserves_event_history_and_step_counters() {
        let requested = run_event_segment(OutputSampling::RequestedGrid, true);
        let runtime = run_event_segment(OutputSampling::RuntimeAcceptedSteps, true);

        assert!(runtime.times.len() > requested.times.len());
        assert_eq!(runtime.accepted_steps, requested.accepted_steps);
        assert_eq!(runtime.rejected_steps, requested.rejected_steps);
        assert_eq!(runtime.event, requested.event);
    }

    #[test]
    fn requested_grid_compacts_event_armed_history_without_a_hit() {
        let mut event_callback = |_time_s: f64, _state: &[f64]| Ok(1.0);
        let mut event = EventFn::Custom(&mut event_callback);
        let requested = [0.0, 0.25, 0.75, 1.0];
        let result = propagate_segment(
            &UnitRateModel,
            &[0.0],
            &requested,
            event_integrator(),
            Some(&mut event),
            &EventOptions::default(),
            OutputSampling::RequestedGrid,
        )
        .expect("no-hit event segment should integrate");

        assert_eq!(result.times, requested);
    }
}
