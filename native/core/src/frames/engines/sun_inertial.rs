use super::{FrameTransformResult, clone_trajectory_states};
use crate::{context::Context, errors::LeibnizResult, frames::FrameContext};

pub(crate) fn transform(
    _ctx: Option<&Context<'_>>,
    _frame: &crate::frames::Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        frame_ctx.body_ephemeris.clone(),
        clone_trajectory_states(frame_ctx.trajectory_states),
    ))
}
