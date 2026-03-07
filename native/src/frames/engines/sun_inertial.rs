use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameSpec};

use super::{FrameTransformResult, clone_trajectory_states};

pub(crate) fn transform(
    _spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        ctx.body_ephemeris.clone(),
        clone_trajectory_states(ctx.trajectory_states),
    ))
}
