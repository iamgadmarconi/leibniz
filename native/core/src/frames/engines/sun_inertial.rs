use super::{FrameTransformResult, clone_trajectory_states};
use crate::{
    errors::LeibnizResult,
    frames::FrameContext,
    spice::SpiceBackend,
};

pub(crate) fn transform(
    _spice: Option<&dyn SpiceBackend>,
    _frame: &crate::frames::Frame,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        ctx.body_ephemeris.clone(),
        clone_trajectory_states(ctx.trajectory_states),
    ))
}
