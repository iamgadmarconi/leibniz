use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameSpec};
use crate::spice::SpiceBackend;

use super::{
    FrameEngine, FrameTransformResult, require_reference_positions, transform_relative_frame,
};

pub(crate) struct BodyInertialEngine;

impl FrameEngine for BodyInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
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
}
