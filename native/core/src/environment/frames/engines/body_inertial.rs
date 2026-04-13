// Pure translation: subtracts reference body position. Equivalent to
// tree::translate_between for the CentralBody->CentralBody case but
// operates on pre-fetched position arrays for batch performance.

use super::{FrameEngine, FrameTransformResult, require_reference_positions, transform_relative_frame};
use crate::{
    runtime::context::Context,
    runtime::errors::LeibnizResult,
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    },
};

pub(super) struct BodyInertialEngine;

impl FrameEngine for BodyInertialEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        // Matches any inertial axes EXCEPT Sun+J2000 (handled by SunInertialEngine).
        matches!(&frame.axes, FrameAxes::Inertial(_))
            && !matches!(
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
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) = require_reference_positions("body_inertial", frame, frame_ctx)?;
    transform_relative_frame(frame_ctx, ref_positions, |position, reference| {
        [
            position[0] - reference[0],
            position[1] - reference[1],
            position[2] - reference[2],
        ]
    })
}
