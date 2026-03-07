use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameSpec};

use super::{FrameTransformResult, require_reference_positions, transform_relative_frame};

pub(crate) fn transform(
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) = require_reference_positions("body_inertial", spec, ctx)?;
    transform_relative_frame(ctx, ref_positions, |position, reference| {
        [
            position[0] - reference[0],
            position[1] - reference[1],
            position[2] - reference[2],
        ]
    })
}
