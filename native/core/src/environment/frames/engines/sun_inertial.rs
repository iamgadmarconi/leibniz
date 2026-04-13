use super::{FrameEngine, FrameTransformResult, clone_trajectory_states};
use crate::{
    runtime::context::Context,
    runtime::errors::LeibnizResult,
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    },
};

pub(crate) struct SunInertialEngine;

impl FrameEngine for SunInertialEngine {
    fn matches(&self, frame: &Frame) -> bool {
        matches!(
            (&frame.origin, &frame.axes),
            (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000))
        )
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        transform(ctx, frame, frame_ctx)
    }
}

pub(crate) fn transform(
    _ctx: &Context<'_>,
    _frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        frame_ctx.body_ephemeris.clone(),
        clone_trajectory_states(frame_ctx.trajectory.trajectory_states),
    ))
}
