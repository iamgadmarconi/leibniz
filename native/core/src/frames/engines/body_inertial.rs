// Pure translation: subtracts reference body position. Equivalent to
// tree::translate_between for the CentralBody->CentralBody case but
// operates on pre-fetched position arrays for batch performance.

use super::{FrameTransformResult, require_reference_positions, transform_relative_frame};
use crate::{errors::LeibnizResult, frames::FrameContext, spice::SpiceBackend};

pub(crate) fn transform(
    _spice: Option<&dyn SpiceBackend>,
    frame: &crate::frames::Frame,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) = require_reference_positions("body_inertial", frame, ctx)?;
    transform_relative_frame(ctx, ref_positions, |position, reference| {
        [
            position[0] - reference[0],
            position[1] - reference[1],
            position[2] - reference[2],
        ]
    })
}
