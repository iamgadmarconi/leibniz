use super::types::BurnFrame;
use crate::{
    dynamics::DynamicsModel,
    errors::LeibnizResult,
    frames::{rsw_basis_from_rv, vnb_basis_from_rv},
    integrators::{self, EventFn, IntegratorConfig},
    numerics::math::{mul_mat3_vec3, transpose3},
    propagation::EventOptions,
};

pub(super) struct SegmentResult {
    pub(super) times: Vec<f64>,
    pub(super) states_flat: Vec<f64>,
    pub(super) final_state: Vec<f64>,
    pub(super) event_hit: bool,
    pub(super) event_time: Option<f64>,
    pub(super) event_state: Option<Vec<f64>>,
    pub(super) event_edge: Option<crate::events::EventEdge>,
    pub(super) event_value: Option<f64>,
}

pub(super) fn propagate_segment(
    model: &dyn DynamicsModel,
    y0: &[f64],
    t_start: f64,
    t_end: f64,
    integrator: IntegratorConfig,
    steps: usize,
    event: Option<&mut EventFn<'_>>,
    event_options: &EventOptions,
) -> LeibnizResult<SegmentResult> {
    let dim = model.dim();
    let t_eval = linspace(t_start, t_end, steps);

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs_cb,
        y0,
        &t_eval,
        false,
        event,
        event_options,
    )?;

    let n_states = result.times.len();
    let final_state = if result.event_hit {
        result
            .event_state
            .clone()
            .unwrap_or_else(|| result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec())
    } else {
        result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec()
    };

    Ok(SegmentResult {
        times: result.times,
        states_flat: result.states_flat,
        final_state,
        event_hit: result.event_hit,
        event_time: result.event_time,
        event_state: result.event_state,
        event_edge: result.event_edge,
        event_value: result.event_value,
    })
}

/// Determine the frame origin for a burn in n-body mode.
///
/// Priority:
/// 1. If the burn's event condition references a specific body, use that body.
/// 2. Otherwise, use `resolve_frame_origin` (dominant SOI → central body → static).
pub(super) fn compute_burn_origin(
    sc_state: &[f64],
    t: f64,
    event_condition: Option<&super::types::EventCondition>,
    ctx: &super::event_conditions::EventContext,
) -> [f64; 6] {
    // Priority 1: event's target body
    if let Some(cond) = event_condition
        && let Some(bi) = cond.target_body_index()
    {
        return super::event_conditions::origin_for_body(ctx, bi, t);
    }

    // Priority 2+3: dominant body or central body or static
    super::event_conditions::resolve_frame_origin(ctx, sc_state, t)
}

/// Rotate delta-V from the specified burn frame into the inertial frame.
pub(super) fn resolve_dv(
    state: &[f64],
    dv: &[f64; 3],
    frame: BurnFrame,
    frame_origin: &[f64; 6],
) -> [f64; 3] {
    match frame {
        BurnFrame::Inertial => *dv,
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
            // basis rows are [R, S, W] in inertial coords (inertial→LOF).
            // Transpose to get LOF→inertial for rotating dv into inertial.
            let dcm = transpose3(rsw_basis_from_rv(r, v));
            mul_mat3_vec3(dcm, *dv)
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
            // basis rows are [V, N, B] in inertial coords (inertial→LOF).
            // Transpose to get LOF→inertial for rotating dv into inertial.
            let dcm = transpose3(vnb_basis_from_rv(r, v));
            mul_mat3_vec3(dcm, *dv)
        }
    }
}

pub(super) fn apply_dv(state: &mut [f64], dv: &[f64; 3]) {
    state[3] += dv[0];
    state[4] += dv[1];
    state[5] += dv[2];
}

pub(super) fn linspace(start: f64, end: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let step = (end - start) / (n - 1) as f64;
    (0..n).map(|i| start + i as f64 * step).collect()
}
