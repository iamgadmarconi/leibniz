use super::{
    event_conditions::{PreparedFrameResolver, resolve_frame_origin},
    types::{BurnFrame, FrameReference},
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        integrators::{self, EventFn, IntegratorConfig, RefinedEventHit},
        propagation::EventOptions,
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
) -> LeibnizResult<SegmentResult> {
    let dim = model.dim();

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        t_eval,
        false,
        event,
        event_options,
    )?;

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
