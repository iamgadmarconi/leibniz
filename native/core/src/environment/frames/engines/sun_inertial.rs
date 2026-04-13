use super::{FrameTransformResult, clone_trajectory_states};
use crate::{runtime::context::Context, runtime::errors::LeibnizResult, environment::frames::FrameContext};

pub(crate) fn transform(
    _ctx: &Context<'_>,
    _frame: &crate::environment::frames::Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        frame_ctx.body_ephemeris.clone(),
        clone_trajectory_states(frame_ctx.trajectory.trajectory_states),
    ))
}
