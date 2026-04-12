// Pure translation: subtracts reference body position. Equivalent to
// tree::translate_between for the CentralBody->CentralBody case but
// operates on pre-fetched position arrays for batch performance.

use super::{FrameTransformResult, require_reference_positions, transform_relative_frame};
use crate::{runtime::context::Context, runtime::errors::LeibnizResult, environment::frames::FrameContext};

pub(crate) fn transform(
    _ctx: &Context<'_>,
    frame: &crate::environment::frames::Frame,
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
